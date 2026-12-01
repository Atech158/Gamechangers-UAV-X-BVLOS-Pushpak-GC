"""
Phase 2F-1b: multi-UAV flight-safety policies (pure logic, no I/O; the orchestrator executes the decisions).

* AltitudePlan      per-vehicle cruise / transit / return layers, keyed by VERIFIED identity (manifest name + sysid)
* plan_launch       deterministic launch waves over each vehicle's own pad, horizontal release rule
* LandingScheduler  staggered recovery: one protected descent at a time, zones released only when landed AND disarmed
* fleet_preflight   the checks that must all pass before any takeoff command (fails closed)

Vertical layering is ONE barrier, not a collision-avoidance system: the launch and landing rules below keep vehicles
out of each other's climb and descent columns, and horizontal transits happen only at a vehicle's own layer. Nothing
here senses or avoids an intruder; live behaviour (altitude-hold error, overshoot) is unmeasured until Phase 2F-1c.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

XY = Tuple[float, float]


# =============================================================================
# Configuration
# =============================================================================

@dataclass
class FleetSafetyConfig:
    """All distances in metres. Defaults are a PROPOSED starting point; the error budget is checked by validate()."""
    base_layer_alt_m: float = 20.0         # lowest layer; existing return altitude (trees reach about 6.5 m)
    layer_spacing_m: float = 5.0           # documented proposal; must cover required_vertical_separation_m
    max_layer_alt_m: float = 60.0          # never above min(this, geofence ceiling, backend ceiling)
    min_layer_alt_m: float = 15.0          # floor for any override (tree clearance plus margin)
    altitude_overrides: Dict[str, float] = field(default_factory=dict)  # manifest name or sysid -> altitude
    # Vertical error budget: two vehicles' altitude-hold errors + one airframe height + downwash/overshoot margin.
    altitude_hold_error_m: float = 1.0     # ASSUMED per vehicle (SITL EKF/baro hold); measure live in 2F-1c
    airframe_height_m: float = 0.4         # ASSUMED (iris class)
    vertical_margin_m: float = 1.5         # ASSUMED (downwash and climb overshoot)
    # Horizontal budget: two footprint radii + two position errors + margin.
    footprint_radius_m: float = 0.35       # manifest capabilities.platform.footprint_radius_m
    position_error_m: float = 1.0          # ASSUMED per vehicle (SITL GPS/EKF)
    horizontal_margin_m: float = 1.5       # ASSUMED
    layer_tolerance_m: float = 1.5         # "at layer" when |alt - layer| <= this
    climb_timeout_wall_s: float = 240.0    # per vehicle, wall seconds (RTF about 0.3-0.6)
    recovery_timeout_wall_s: float = 900.0 # per vehicle return + descent, wall seconds
    recovery_tier_base_m: float = 15.0
    recovery_tier_step_m: float = 25.0
    recovery_cycle_sim_s: float = 30.0  # predictive serial-slot estimate
    recovery_stall_timeout_s: float = 120.0
    min_takeoff_battery_pct: float = 60.0
    max_concurrent_descents: int = 1
    # Phase 1.1 first-flight gates. Off by default (earlier profiles unchanged); ON in config/first_flight_*.yaml.
    staged_departure: bool = False        # PROVISIONAL — pending organizer written confirmation
    # PROVISIONAL — pending organizer written confirmation. Which route a staged departure flies to its
    # holding point: "staged_holds" (default) is the existing serial one-mover-at-a-time fan; "fanout" plans
    # concurrent straight/left/right/custom candidate trajectories (flight/fanout_launch.py) instead.
    departure: str = "staged_holds"
    holding_points: Dict[str, Tuple[float, float]] = field(default_factory=dict)
    # PROVISIONAL — pending organizer written confirmation. Values must be measured.
    a_min_mps2: Optional[float] = None
    processing_delay_s: Optional[float] = None
    command_response_latency_s: Optional[float] = None
    position_uncertainty_m: Optional[float] = None
    tracking_error_m: Optional[float] = None
    telemetry_age_max_s: Optional[float] = None  # measured stopping-budget age
    telemetry_freshness_max_s: float = 1.0  # PROVISIONAL live sample window
    hold_drift_m: Optional[float] = None
    hold_speed_max_mps: float = 0.5
    descent_land_handover_alt_m: float = 3.0  # PROVISIONAL — pending organizer written confirmation
    sourced_from: str = ""
    strict_prearm: bool = False            # fresh link, position at own pad, GPS fix, known battery, manifest ready
    prearm_enforce_min_separation: bool = True  # independently gate the pre-arm route check
    abort_on_pre_takeoff_telemetry_stale: bool = True  # fail after the initial telemetry wait
    enforce_min_separation: bool = False   # safety.min_separation_m: pads and legs before takeoff, then every tick
    prearm_enforce_min_separation: bool = True  # independently gate the pre-arm route check
    abort_on_pre_takeoff_telemetry_stale: bool = True  # fail after the initial telemetry wait
    require_link_failsafe: bool = False    # autopilot must LAND on loss of THIS process's heartbeat (overlay loaded)
    link_failsafe_drill: bool = True       # with require_link_failsafe: disarmed drill on every vehicle before arming
    require_flight_pins: bool = False      # --flight-pins must match commit, files, running binaries and SITL's last overlay
    min_prearm_rtf: float = 0.0            # 0 = off; measured over prearm_rtf_window_s on every vehicle's own clock
    prearm_rtf_window_s: float = 15.0      # wall seconds
    prearm_link_wait_wall_s: float = 90.0  # startup allowance for fresh position and heartbeat
    max_pad_offset_m: float = 5.0          # strict_prearm: live position vs manifest pad (stale manifest, wrong vehicle)

    @classmethod
    def from_dict(cls, raw: Optional[Mapping[str, Any]]) -> "FleetSafetyConfig":
        cfg = cls()
        for key, value in (raw or {}).items():
            if not hasattr(cfg, key):
                raise ValueError(f"Unknown fleet_safety setting {key!r}")
            if key in ("sourced_from", "departure"):
                if not isinstance(value, str):
                    raise ValueError(f"fleet_safety.{key} must be a string")
                if key == "departure" and value not in ("fanout", "staged_holds"):
                    raise ValueError(f"fleet_safety.departure {value!r}: fanout or staged_holds")
            elif key in ("a_min_mps2", "processing_delay_s", "command_response_latency_s", "position_uncertainty_m", "tracking_error_m", "telemetry_age_max_s", "hold_drift_m"):
                value = None if value is None else float(value)
                if value is not None and (not math.isfinite(value) or value < 0 or (key == "a_min_mps2" and value == 0)):
                    raise ValueError(f"fleet_safety.{key} is not usable")
            elif key == "holding_points":
                value = {str(k): tuple(map(float, v)) for k, v in (value or {}).items()}
                if any(len(v) != 2 or not all(math.isfinite(x) for x in v) for v in value.values()):
                    raise ValueError("fleet_safety.holding_points must contain finite XY pairs")
            elif key == "altitude_overrides":
                value = {str(k): float(v) for k, v in (value or {}).items()}
            elif key == "max_concurrent_descents":
                value = int(value)
            elif isinstance(getattr(cfg, key), bool):
                if not isinstance(value, bool):
                    raise ValueError(f"fleet_safety.{key} must be true or false, got {value!r}")
            else:
                value = float(value)
            setattr(cfg, key, value)
        for key in ("min_prearm_rtf", "prearm_rtf_window_s", "prearm_link_wait_wall_s", "max_pad_offset_m", "telemetry_freshness_max_s"):
            v = getattr(cfg, key)
            if not math.isfinite(v) or v < 0 or (v == 0 and key not in ("min_prearm_rtf", "prearm_link_wait_wall_s")):
                raise ValueError(f"fleet_safety.{key} is not usable: {v}")
        for key in ('recovery_tier_base_m', 'recovery_tier_step_m', 'recovery_stall_timeout_s', 'recovery_cycle_sim_s'):
            if not math.isfinite(getattr(cfg, key)) or getattr(cfg, key) <= 0:
                raise ValueError(f'fleet_safety.{key} must be positive and finite')
        if cfg.recovery_tier_step_m < 25:
            raise ValueError('fleet_safety.recovery_tier_step_m must be at least 25 m')
        if not math.isfinite(cfg.hold_speed_max_mps) or cfg.hold_speed_max_mps <= 0:
            raise ValueError('fleet_safety.hold_speed_max_mps must be positive and finite')
        if not math.isfinite(cfg.descent_land_handover_alt_m) or cfg.descent_land_handover_alt_m <= 0:
            raise ValueError('fleet_safety.descent_land_handover_alt_m must be positive and finite')
        return cfg

    @property
    def required_vertical_separation_m(self) -> float:
        return 2.0 * self.altitude_hold_error_m + self.airframe_height_m + self.vertical_margin_m

    @property
    def required_horizontal_separation_m(self) -> float:
        return 2.0 * self.footprint_radius_m + 2.0 * self.position_error_m + self.horizontal_margin_m

    @property
    def min_pad_distance_m(self) -> float:
        """Hard floor between any two pads (no margin): closer than this, even a sequenced climb is unsafe."""
        return 2.0 * self.footprint_radius_m + 2.0 * self.position_error_m


@dataclass(frozen=True)
class VehicleIdentity:
    """Verified identity: from the manifest, re-checked against the bound MAVLink sysid at connect (2F-1a)."""
    name: str
    sysid: int
    pad: XY
    camera_topic: Optional[str] = None


def identities_from_vehicles(vehicles: Iterable[Any]) -> List[VehicleIdentity]:
    # 2G-1 fix: the manifest parser stores the topic as UAVSimVehicle.camera_ros_topic; reading only `camera_topic` gave
    # None for every real manifest vehicle, so a camera-enabled fleet preflight could never pass.
    return [VehicleIdentity(v.name, int(v.sysid), (float(v.spawn_enu[0]), float(v.spawn_enu[1])),
                            getattr(v, "camera_topic", None) or getattr(v, "camera_ros_topic", None)) for v in vehicles]


def _dist(a: XY, b: XY) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _segment_distance(p1: XY, p2: XY, q1: XY, q2: XY) -> float:
    """Minimum distance between two 2-D segments."""
    def point_seg(p, a, b):
        ax, ay, bx, by = a[0], a[1], b[0], b[1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
        return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))

    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    o1, o2, o3, o4 = orient(p1, p2, q1), orient(p1, p2, q2), orient(q1, q2, p1), orient(q1, q2, p2)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(point_seg(p1, q1, q2), point_seg(p2, q1, q2), point_seg(q1, p1, p2), point_seg(q2, p1, p2))


def paths_conflict(a: Tuple[XY, XY, float, float], b: Tuple[XY, XY, float, float], cfg: FleetSafetyConfig) -> bool:
    """
    Each path = (start_xy, end_xy, alt_low_m, alt_high_m): a horizontal leg (low == high) or a vertical column
    (start == end). Conflict when the altitude bands come within the vertical budget AND the ground tracks come within
    the horizontal budget. Conservative: ignores timing, so it flags paths that might never be flown together.
    """
    (a1, a2, alo, ahi), (b1, b2, blo, bhi) = a, b
    vertical_gap = max(0.0, max(alo, blo) - min(ahi, bhi))
    if vertical_gap >= cfg.required_vertical_separation_m:
        return False
    return _segment_distance(a1, a2, b1, b2) < cfg.required_horizontal_separation_m


def min_separation_problems(legs: Mapping[str, Tuple[XY, XY]], min_separation_m: float, cfg: FleetSafetyConfig
                            ) -> List[str]:
    """
    Phase 1.1: every pair's whole ground track (pad -> target, flown back the same way) must stay at least
    min_separation_m plus both position errors apart HORIZONTALLY. Altitude layers are not counted: all vehicles pass
    through the same altitudes while climbing and descending.
    """
    need = float(min_separation_m) + 2.0 * cfg.position_error_m
    names = sorted(legs)
    out = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            d = _segment_distance(*legs[a], *legs[b])
            if not d >= need:
                out.append(f"{a!r} and {b!r}: tracks {d:.1f} m apart, {need:.1f} m needed "
                           f"({min_separation_m:.0f} m minimum separation plus position error)")
    return out


# =============================================================================
# Task 1: altitude layers
# =============================================================================

class AltitudePlanError(ValueError):
    pass


class AltitudePlan:
    """
    Unique per-vehicle layers. Vehicles are ranked by VERIFIED sysid (never by name pattern), so any subset and any
    naming scheme works, and the same fleet always gets the same layers. Overrides (by name or sysid) are honoured
    and validated. Once a vehicle is locked (takeoff commanded) its altitude can never change; reassignment after a
    pre-takeoff removal only moves unlocked vehicles, into slots clear of every locked one.
    """

    def __init__(self, cfg: FleetSafetyConfig, vehicles: Sequence[VehicleIdentity], ceiling_m: float):
        self.cfg = cfg
        self._shared_altitude = None
        self.ceiling_m = min(float(ceiling_m), cfg.max_layer_alt_m)
        self._vehicles: Dict[str, VehicleIdentity] = {}
        for v in vehicles:
            if v.name in self._vehicles:
                raise AltitudePlanError(f"Duplicate vehicle {v.name!r} in altitude plan")
            self._vehicles[v.name] = v
        self.altitudes: Dict[str, float] = {}
        self.locked: Dict[str, float] = {}
        self._assign()

    @classmethod
    def shared(cls, cfg: FleetSafetyConfig, vehicles: Sequence[VehicleIdentity],
               ceiling_m: float, altitude_m: float) -> "AltitudePlan":
        """Build a shared layer for a separately validated horizontal transition plan."""
        obj = cls.__new__(cls)
        obj.cfg = cfg
        obj.ceiling_m = min(float(ceiling_m), cfg.max_layer_alt_m)
        obj._shared_altitude = float(altitude_m)
        obj._vehicles = {}
        for v in vehicles:
            if v.name in obj._vehicles:
                raise AltitudePlanError(f"Duplicate vehicle {v.name!r} in altitude plan")
            obj._vehicles[v.name] = v
        obj.altitudes = {}
        obj.locked = {}
        obj._assign()
        return obj

    # -- assignment -------------------------------------------------------------
    def _override_for(self, v: VehicleIdentity) -> Optional[float]:
        o = self.cfg.altitude_overrides
        hits = [o[k] for k in (v.name, str(v.sysid)) if k in o]
        if len(hits) == 2 and hits[0] != hits[1]:
            raise AltitudePlanError(f"Conflicting overrides for {v.name!r} (name and sysid): {hits}")
        return hits[0] if hits else None

    def _assign(self) -> None:
        if self._shared_altitude is not None:
            for v in self._vehicles.values():
                override = self._override_for(v)
                if override is not None and override != self._shared_altitude:
                    raise AltitudePlanError(f"Altitude override for {v.name!r} conflicts with shared altitude")
            known = {v.name for v in self._vehicles.values()} | {str(v.sysid) for v in self._vehicles.values()}
            unknown = sorted(k for k in self.cfg.altitude_overrides if k not in known)
            if unknown:
                raise AltitudePlanError(f"Altitude override for vehicle(s) not in the fleet: {unknown}")
            self.altitudes = {name: self._shared_altitude for name in self._vehicles}
            self.validate()
            return
        known = {v.name for v in self._vehicles.values()} | {str(v.sysid) for v in self._vehicles.values()}
        unknown = sorted(k for k in self.cfg.altitude_overrides if k not in known)
        if unknown:
            raise AltitudePlanError(f"Altitude override for vehicle(s) not in the fleet: {unknown}")
        sep = self.cfg.required_vertical_separation_m
        if self.cfg.layer_spacing_m < sep:
            raise AltitudePlanError(f"layer_spacing_m {self.cfg.layer_spacing_m} is below the required vertical "
                                    f"separation {sep:.2f} m (error budget)")
        taken: Dict[str, float] = dict(self.locked)
        pending = sorted((v for n, v in self._vehicles.items() if n not in self.locked), key=lambda v: v.sysid)
        for v in pending:  # explicit overrides first, so automatic layers flow around them
            alt = self._override_for(v)
            if alt is not None:
                taken[v.name] = float(alt)
        k = 0
        for v in pending:
            if v.name in taken:
                continue
            while True:
                alt = self.cfg.base_layer_alt_m + k * self.cfg.layer_spacing_m
                k += 1
                if all(abs(alt - other) >= sep for other in taken.values()):
                    break
                if alt > self.ceiling_m:
                    break
            taken[v.name] = alt
        self.altitudes = taken
        self.validate()

    def remove_before_takeoff(self, name: str) -> None:
        """A vehicle dropped before takeoff: recompute the layers of the vehicles not yet airborne."""
        if name in self.locked:
            raise AltitudePlanError(f"{name!r} is airborne (locked at {self.locked[name]} m); it cannot be removed "
                                    "from the plan, only retired")
        self._vehicles.pop(name, None)
        self._assign()

    def lock(self, name: str) -> float:
        """Called when the takeoff command is sent. From then on the altitude is fixed."""
        alt = self.altitude(name)
        self.locked[name] = alt
        return alt

    # -- queries ----------------------------------------------------------------
    def altitude(self, name: str) -> float:
        if name not in self.altitudes:
            raise AltitudePlanError(f"No altitude assigned to {name!r}")
        return self.altitudes[name]

    def validate(self) -> None:
        sep = self.cfg.required_vertical_separation_m
        for name in self._vehicles:
            if name not in self.altitudes:
                raise AltitudePlanError(f"Missing altitude for {name!r}")
        items = sorted(self.altitudes.items(), key=lambda kv: kv[1])
        for name, alt in items:
            if not math.isfinite(alt):
                raise AltitudePlanError(f"Non-finite altitude for {name!r}")
            if alt < self.cfg.min_layer_alt_m or alt > self.ceiling_m:
                raise AltitudePlanError(f"Altitude {alt} m for {name!r} outside [{self.cfg.min_layer_alt_m}, "
                                        f"{self.ceiling_m}] m")
        if self._shared_altitude is not None:
            return
        for (n1, a1), (n2, a2) in zip(items, items[1:]):
            if a2 - a1 < sep:
                raise AltitudePlanError(f"Altitudes of {n1!r} ({a1} m) and {n2!r} ({a2} m) are closer than the "
                                        f"required {sep:.2f} m")


# =============================================================================
# Task 2: launch sequencing
# =============================================================================

@dataclass
class LaunchPlan:
    waves: List[List[str]]
    problems: List[str]

    @property
    def ok(self) -> bool:
        return not self.problems


def plan_launch(fleet: Sequence[VehicleIdentity], plan: AltitudePlan, cfg: FleetSafetyConfig,
                parked: Sequence[VehicleIdentity] = (), *, min_separation_m: float = 20.0) -> LaunchPlan:
    """
    Deterministic waves (ordered by sysid). A vehicle joins the earliest wave in which its pad is at least the full
    airborne separation budget from every pad already there. The executor must also clear earlier aircraft
    away from the next wave before starting it. Any two pads, including deselected (parked) vehicles',
    closer than the hard floor min_pad_distance_m block takeoff instead of being sequenced around.
    """
    problems: List[str] = []
    if not math.isfinite(min_separation_m) or min_separation_m <= 0:
        raise ValueError("invalid airborne separation")
    h = max(cfg.required_horizontal_separation_m, min_separation_m + 2 * cfg.position_error_m)
    floor = cfg.min_pad_distance_m
    everyone = list(fleet) + list(parked)
    for i, a in enumerate(fleet):
        for b in everyone[i + 1:]:
            d = _dist(a.pad, b.pad)
            if d < floor:
                problems.append(f"Pads of {a.name!r} and {b.name!r} are {d:.2f} m apart (< hard floor {floor:.2f} m)")
    waves: List[List[str]] = []
    pads = {v.name: v.pad for v in fleet}
    for v in sorted(fleet, key=lambda v: v.sysid):
        for wave in waves:
            if all(_dist(v.pad, pads[o]) >= h for o in wave):
                wave.append(v.name)
                break
        else:
            waves.append([v.name])
    for v in fleet:
        try:
            plan.altitude(v.name)
        except AltitudePlanError as exc:
            problems.append(str(exc))
    return LaunchPlan(waves, problems)


def horizontal_release(states: Mapping[str, Tuple[float, bool]], plan: AltitudePlan, cfg: FleetSafetyConfig,
                       retired: Iterable[str] = ()) -> Tuple[bool, List[str]]:
    """
    Horizontal movement may start only when EVERY launching vehicle is at its layer (within tolerance) or retired and
    on the ground. states: name -> (relative altitude m, armed). Returns (released, names still blocking).
    """
    retired = set(retired)
    blocking = []
    for name, (alt, armed) in states.items():
        if name in retired:
            if armed or alt > 0.5:
                blocking.append(name)  # a failed climber still in the air blocks everyone's transits
            continue
        if abs(alt - plan.altitude(name)) > cfg.layer_tolerance_m:
            blocking.append(name)
    return (not blocking, blocking)


# =============================================================================
# Task 4: staggered landing
# =============================================================================

class BatteryLevel(str, Enum):
    """Phase 2F-1c-C: one vehicle's battery as evidence. UNKNOWN is never treated as healthy."""
    NORMAL = "NORMAL"
    LOW = "LOW"
    CRITICAL = "CRITICAL"
    UNKNOWN = "UNKNOWN"


# Release priority: known-critical first, then unknown energy (never assumed healthy), then low, then normal.
BATTERY_PRIORITY_TIER = {BatteryLevel.CRITICAL: 0, BatteryLevel.UNKNOWN: 1, BatteryLevel.LOW: 2, BatteryLevel.NORMAL: 3}
URGENT_BATTERY = (BatteryLevel.CRITICAL, BatteryLevel.UNKNOWN)


@dataclass(frozen=True)
class BatteryAssessment:
    level: BatteryLevel
    pct: Optional[float]          # the value assessed (None when there is none); never reused without age/validity
    age_s: Optional[float]        # wall seconds since this vehicle's own last battery message; None = never received
    valid: bool
    reason: str

    def as_dict(self) -> Dict[str, Any]:
        return {"level": self.level.value, "pct": self.pct, "age_s": self.age_s, "valid": self.valid,
                "reason": self.reason}


def assess_battery(pct: Any, raw: Any, age_s: Any, *, low_pct: float = 20.0, critical_pct: float = 10.0,
                   stale_s: float = 30.0) -> BatteryAssessment:
    """
    One vehicle's OWN battery telemetry -> level. Fails closed: no message, a stale message, an autopilot "unknown"
    (SYS_STATUS.battery_remaining == -1) or an impossible value are all UNKNOWN, never NORMAL.
    """
    def num(v: Any) -> Optional[float]:
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return None
        return float(v)

    age = num(age_s)
    value = num(pct)
    if num(raw) == -1:
        return BatteryAssessment(BatteryLevel.UNKNOWN, value, age, False, "AUTOPILOT_UNKNOWN(-1)")
    if age is None:
        return BatteryAssessment(BatteryLevel.UNKNOWN, None, None, False, "NO_BATTERY_MESSAGE")
    if not math.isfinite(age) or age < 0 or age > stale_s:
        return BatteryAssessment(BatteryLevel.UNKNOWN, value, age, False, f"STALE(age {age} s > {stale_s} s)")
    if value is None or not math.isfinite(value) or value < 0.0 or value > 100.0:
        return BatteryAssessment(BatteryLevel.UNKNOWN, value, age, False, f"INVALID_VALUE({pct!r})")
    if value <= critical_pct:
        return BatteryAssessment(BatteryLevel.CRITICAL, value, age, True, f"<= {critical_pct}%")
    if value <= low_pct:
        return BatteryAssessment(BatteryLevel.LOW, value, age, True, f"<= {low_pct}%")
    return BatteryAssessment(BatteryLevel.NORMAL, value, age, True, "OK")


class RecoveryState(str, Enum):
    QUEUED = "QUEUED"
    RECOVERING = "RECOVERING"       # returning at its own layer, then descending over its own pad
    LANDED = "LANDED"               # landed AND disarmed: zone released
    BLOCKED = "BLOCKED"             # timeout / comms loss / unreachable pad: zone stays protected
    EMERGENCY = "EMERGENCY"         # emergency landing outside the queue: zone at its position protected


# Phase 2F-1c-E: every recovery transition is explicit. Anything else is refused and recorded (never applied silently).
ALLOWED_TRANSITIONS: Dict[RecoveryState, frozenset] = {
    RecoveryState.QUEUED: frozenset({RecoveryState.RECOVERING, RecoveryState.BLOCKED, RecoveryState.EMERGENCY}),
    RecoveryState.RECOVERING: frozenset({RecoveryState.LANDED, RecoveryState.BLOCKED, RecoveryState.QUEUED,
                                         RecoveryState.EMERGENCY}),
    RecoveryState.BLOCKED: frozenset({RecoveryState.BLOCKED, RecoveryState.EMERGENCY}),
    RecoveryState.EMERGENCY: frozenset({RecoveryState.EMERGENCY}),
    RecoveryState.LANDED: frozenset(),            # terminal: a landed+disarmed vehicle is never re-entered
}


@dataclass
class _Rec:
    identity: VehicleIdentity
    layer: float
    state: RecoveryState = RecoveryState.QUEUED
    zone: Optional[XY] = None       # protected zone centre while recovering, blocked or in emergency
    reason: str = ""
    landed_off_pad: bool = False


class LandingScheduler:
    """
    Deterministic staggered recovery: lowest layer first (it descends through no other vehicle's layer), then sysid.
    A vehicle is released only when (a) fewer than max_concurrent_descents are recovering, (b) its pad is clear of
    every protected zone, and (c) no other airborne vehicle is inside its descent column below its layer. A zone is
    freed only by mark_landed(…, disarmed=True). Failures lock the zone and the queue moves on, so one unavailable
    vehicle cannot deadlock the others; vehicles whose pad stays blocked are reported for emergency handling.
    """

    def __init__(self, fleet: Sequence[VehicleIdentity], plan: AltitudePlan, cfg: FleetSafetyConfig):
        self.cfg = cfg
        self.recs: Dict[str, _Rec] = {v.name: _Rec(v, plan.altitude(v.name)) for v in fleet}
        self.order = [r.identity.name for r in sorted(self.recs.values(), key=lambda r: (r.layer, r.identity.sysid))]
        # Phase 2F-1c-C: every release decision and every situation that needs a human, with its reason.
        self.decisions: List[Dict[str, Any]] = []
        self.operator_interventions: Dict[str, List[str]] = {}
        self._last_decision: Dict[str, str] = {}
        self.paused: Dict[str, str] = {}     # 2F-1c-D: queued vehicles waiting for an emergency descent, with reason
        self.history: List[Dict[str, Any]] = []          # 2F-1c-E: every applied transition
        self.violations: List[Dict[str, Any]] = []       # 2F-1c-E: every refused transition

    def _transition(self, name: str, new: RecoveryState, reason: str = "", zone: Any = "keep") -> bool:
        """Apply one recovery transition if ALLOWED_TRANSITIONS permits it; otherwise refuse, record, require a human."""
        rec = self.recs[name]
        old = rec.state
        if new not in ALLOWED_TRANSITIONS[old]:
            self.violations.append({"uav": name, "from": old.value, "to": new.value, "reason": reason})
            self.require_operator(name, f"ILLEGAL_RECOVERY_TRANSITION {old.value}->{new.value} ({reason})")
            return False
        rec.state = new
        if zone != "keep":
            rec.zone = zone
        if reason:
            rec.reason = reason
        self.history.append({"uav": name, "from": old.value, "to": new.value, "reason": reason})
        return True

    # ------------------------------------------------------------------ Phase 2F-1c-C records
    def _decide(self, name: str, kind: str, detail: str = "") -> None:
        key = f"{kind}|{detail}"
        if self._last_decision.get(name) == key:
            return                       # repeated identical evaluation: recorded once
        self._last_decision[name] = key
        self.decisions.append({"uav": name, "decision": kind, "detail": detail})

    def require_operator(self, name: str, reason: str) -> None:
        """Record (once per reason) that a human must act. Never a command; recovery is not reported successful."""
        reasons = self.operator_interventions.setdefault(name, [])
        if reason not in reasons:
            reasons.append(reason)

    def active_descents(self, positions: Mapping[str, Tuple[float, float, float]]) -> List[str]:
        """
        Descents this scheduler has released and not yet closed (at most one). Emergency / failsafe landings are
        outside the queue (existing design): they are protected by their zone, they do not block the queue, because
        one that never completes would otherwise starve every other vehicle's recovery.
        """
        return [n for n, r in self.recs.items() if r.state == RecoveryState.RECOVERING]

    def priority_change_safe(self, name: str, positions: Mapping[str, Tuple[float, float, float]],
                             fresh: Optional[Mapping[str, bool]]) -> Tuple[bool, str]:
        """
        May `name` be released ahead of the default order? Only when every position is present and fresh and its whole
        recovery path (vertical move to its layer at its position, transit at its layer to its pad, descent over its
        pad) conflicts with no other non-landed vehicle's current position, and its pad is in no protected zone.
        """
        rec = self.recs[name]
        if name not in positions or (fresh is not None and not fresh.get(name, False)):
            return False, f"own position of {name!r} not fresh"
        mine = self.recovery_path(name, positions)
        for other, o in self.recs.items():
            if other == name or o.state == RecoveryState.LANDED:
                continue
            if other not in positions or (fresh is not None and not fresh.get(other, False)):
                return False, f"position of {other!r} not fresh: separation cannot be verified"
            x, y, alt = positions[other]
            if alt <= 0.5:
                continue
            here = ((x, y), (x, y), alt, alt)
            if any(paths_conflict(seg, here, self.cfg) for seg in mine):
                return False, f"recovery path crosses {other!r} at ({x:.1f}, {y:.1f}, {alt:.1f} m)"
        clear, why = self.column_clear(name, positions)
        if not clear:
            return False, why
        return True, ""

    def recovery_path(self, name: str, positions: Mapping[str, Tuple[float, float, float]]) -> List[Tuple[XY, XY, float, float]]:
        """The whole scheduled recovery of `name`: vertical move to its layer, transit at its layer, descent over its pad."""
        rec = self.recs[name]
        cx, cy, calt = positions[name]
        lo, hi = min(calt, rec.layer), max(calt, rec.layer)
        return [((cx, cy), (cx, cy), lo, hi), ((cx, cy), rec.identity.pad, rec.layer, rec.layer),
                (rec.identity.pad, rec.identity.pad, 0.0, rec.layer)]

    def emergency_conflict(self, name: str, positions: Mapping[str, Tuple[float, float, float]],
                           fresh: Optional[Mapping[str, bool]] = None) -> Tuple[bool, str]:
        """
        Phase 2F-1c-D. (True, why) unless `name`'s ENTIRE scheduled recovery path is positively verified clear of the
        whole remaining descent of every airborne EMERGENCY vehicle (a column from its current position to the ground:
        LAND descends in place), with the 4.2 m / 3.9 m limits of paths_conflict. A missing or stale position of either
        vehicle is a conflict: separation that cannot be verified is not assumed. Emergency landings have priority, so
        the scheduled descent is the one that waits.
        """
        emergencies = [n for n, r in self.recs.items() if n != name and r.state == RecoveryState.EMERGENCY]
        if not emergencies:
            return False, ""
        if name not in positions or (fresh is not None and not fresh.get(name, False)):
            return True, f"own position of {name!r} not fresh: separation from emergency {emergencies} unverified"
        mine = self.recovery_path(name, positions)
        for other in emergencies:
            if other not in positions or (fresh is not None and not fresh.get(other, False)):
                return True, f"emergency vehicle {other!r} position not fresh: separation unverified"
            x, y, alt = positions[other]
            if alt <= 0.5:
                continue                                   # on the ground: its zone is still protected (column_clear)
            column = ((x, y), (x, y), 0.0, alt)
            if any(paths_conflict(seg, column, self.cfg) for seg in mine):
                return True, f"path crosses the emergency descent of {other!r} at ({x:.1f}, {y:.1f}, 0-{alt:.1f} m)"
        return False, ""

    def in_place_descent_conflict(self, name: str, positions: Mapping[str, Tuple[float, float, float]],
                                  fresh: Optional[Mapping[str, bool]] = None) -> Tuple[bool, str]:
        """
        2F-1c-D. A landing in place (pad blocked) descends the column under `name`. (True, why) unless that column is
        positively clear of every other airborne vehicle (4.2 m / 3.9 m via paths_conflict); missing or stale
        positions are a conflict.
        """
        if name not in positions or (fresh is not None and not fresh.get(name, False)):
            return True, f"own position of {name!r} not fresh"
        x, y, alt = positions[name]
        column = ((x, y), (x, y), 0.0, alt)
        for other, o in self.recs.items():
            if other == name or o.state == RecoveryState.LANDED:
                continue
            if other not in positions or (fresh is not None and not fresh.get(other, False)):
                return True, f"position of {other!r} not fresh: separation unverified"
            ox, oy, oalt = positions[other]
            if oalt > 0.5 and paths_conflict(column, ((ox, oy), (ox, oy), oalt, oalt), self.cfg):
                return True, f"{other!r} at ({ox:.1f}, {oy:.1f}, {oalt:.1f} m) is in the descent column"
        return False, ""

    def requeue(self, name: str, reason: str) -> None:
        """A released vehicle whose return could not be dispatched (nothing was sent): back to the queue, zone freed."""
        rec = self.recs[name]
        if rec.state == RecoveryState.RECOVERING and self._transition(name, RecoveryState.QUEUED, "", zone=None):
            self._decide(name, "RELEASE_WITHDRAWN", reason)

    def _zones(self, exclude: str) -> List[XY]:
        return [r.zone for n, r in self.recs.items()
                if n != exclude and r.zone is not None and r.state in (RecoveryState.RECOVERING, RecoveryState.BLOCKED,
                                                                         RecoveryState.EMERGENCY)]

    def column_clear(self, name: str, positions: Mapping[str, Tuple[float, float, float]]) -> Tuple[bool, str]:
        rec = self.recs[name]
        # Airborne traffic near the pad must keep the full mission R_SAFE + both
        # position errors (22 m at the official defaults). Grounded/disarmed
        # vehicles stay exempt (LANDED is skipped below). Never lower R_SAFE.
        h = max(self.cfg.required_horizontal_separation_m,
                20.0 + 2.0 * self.cfg.position_error_m)
        for other, blocked in self.recs.items():
            z = blocked.zone
            if other == name or z is None or blocked.state not in (RecoveryState.RECOVERING, RecoveryState.BLOCKED, RecoveryState.EMERGENCY):
                continue
            if _dist(z, rec.identity.pad) < h:
                return False, f"pad inside protected zone at ({z[0]:.1f}, {z[1]:.1f})"
            if blocked.landed_off_pad:
                if name not in positions:
                    return False, "approach position unavailable for landed off-pad vehicle"
                start = positions[name][:2]
                if _segment_distance(start, rec.identity.pad, z, z) < h:
                    return False, f"approach inside protected zone at ({z[0]:.1f}, {z[1]:.1f})"
        for other, (x, y, alt) in positions.items():
            o = self.recs.get(other)
            if other == name or (o is not None and o.state == RecoveryState.LANDED):
                continue
            if alt > 0.5 and alt < rec.layer + self.cfg.required_vertical_separation_m \
                    and _dist((x, y), rec.identity.pad) < h:
                return False, f"{other!r} is inside the descent column"
        return True, ""

    def next_release(self, positions: Mapping[str, Tuple[float, float, float]],
                     batteries: Optional[Mapping[str, BatteryAssessment]] = None,
                     links: Optional[Mapping[str, Tuple[bool, str]]] = None,
                     fresh: Optional[Mapping[str, bool]] = None) -> Optional[str]:
        """
        Release at most ONE vehicle, and only when no other descent is active (never two simultaneous descents,
        whatever max_concurrent_descents says). Default order: lowest layer first, then sysid. With battery evidence
        (2F-1c-C), CRITICAL then UNKNOWN then LOW vehicles are considered first; releasing one ahead of a releasable
        vehicle earlier in the default order is a PRIORITY CHANGE and needs priority_change_safe(). A vehicle whose link
        or identity is not confirmed (links) is never released: it gets no command.
        """
        if self.active_descents(positions):
            return None
        queued = [n for n in self.order if self.recs[n].state == RecoveryState.QUEUED]
        if batteries is not None:
            def tier(n: str) -> int:
                b = batteries.get(n)
                return BATTERY_PRIORITY_TIER[b.level if b is not None else BatteryLevel.UNKNOWN]
            candidates = sorted(queued, key=lambda n: (tier(n), self.order.index(n)))
        else:
            candidates = list(queued)

        def releasable(n: str) -> Tuple[bool, str]:
            if links is not None and not links.get(n, (False, "no link evidence"))[0]:
                return False, f"NOT_COMMANDABLE: {links.get(n, (False, 'no link evidence'))[1]}"
            clear, why = self.column_clear(n, positions)
            if not clear:
                return False, f"COLUMN_NOT_CLEAR: {why}"
            conflict, why = self.emergency_conflict(n, positions, fresh)       # 2F-1c-D: emergency has priority
            return (False, f"PAUSED_FOR_EMERGENCY: {why}") if conflict else (True, "")

        for name in candidates:
            b = batteries.get(name) if batteries is not None else None
            urgent = (batteries is not None and b is None) or (b is not None and b.level in URGENT_BATTERY)
            ok, why = releasable(name)
            if why.startswith("PAUSED_FOR_EMERGENCY"):
                self.paused[name] = why
            else:
                self.paused.pop(name, None)
            if not ok:
                self._decide(name, "NOT_RELEASED", why)
                if urgent:
                    self.require_operator(name, f"URGENT_BATTERY_NOT_RELEASABLE ({why})")
                continue
            bypassed = [n for n in queued if self.order.index(n) < self.order.index(name) and releasable(n)[0]]
            if bypassed:
                safe, why = self.priority_change_safe(name, positions, fresh)
                if not safe:
                    self._decide(name, "PRIORITY_CHANGE_REFUSED", why)
                    self.require_operator(name, f"PRIORITY_CHANGE_REFUSED ({why})")
                    continue
                self._decide(name, "PRIORITY_CHANGE",
                             f"ahead of {bypassed} (battery {b.level.value if b else 'UNKNOWN'}, {b.reason if b else ''})")
            rec = self.recs[name]
            if not self._transition(name, RecoveryState.RECOVERING, "", zone=rec.identity.pad):
                continue
            self._decide(name, "RELEASED", f"battery {b.level.value} ({b.reason})" if b is not None else "")
            return name
        return None

    def review_waiting(self, batteries: Mapping[str, BatteryAssessment],
                       positions: Mapping[str, Tuple[float, float, float]]) -> None:
        """
        While a descent is active, a queued vehicle whose battery is urgent cannot be released (that would be a second
        descent or a conflicting command). It keeps holding; the situation is recorded and a human is required.
        """
        active = self.active_descents(positions)
        if not active:
            return
        for n in self.order:
            b = batteries.get(n)
            if self.recs[n].state == RecoveryState.QUEUED and (b is None or b.level in URGENT_BATTERY):
                level = b.level.value if b is not None else "UNKNOWN"
                self._decide(n, "URGENT_BATTERY_WAITING", f"{level}; active descent {active}")
                self.require_operator(n, f"{level}_BATTERY_WAITING_FOR_ACTIVE_DESCENT")

    def mark_landed(self, name: str, disarmed: bool) -> None:
        if not disarmed:
            raise ValueError(f"{name!r}: a zone is released only after landing AND disarming")
        self._transition(name, RecoveryState.LANDED, "LANDED_DISARMED", zone=None)

    def mark_blocked(self, name: str, reason: str, position: Optional[XY] = None,
                     landed_off_pad: bool = False) -> None:
        """Timeout, comms loss during descent, cannot reach pad: protect where it is (or its pad) and move on."""
        rec = self.recs[name]
        rec.landed_off_pad = landed_off_pad and position is not None
        self._transition(name, RecoveryState.BLOCKED, reason,
                         zone=position if position is not None else (rec.zone or rec.identity.pad))

    def declare_emergency(self, name: str, position: XY, reason: str) -> None:
        """Outside the normal queue: takes effect at once, protects the vehicle's current position."""
        rec = self.recs[name]
        if rec.state == RecoveryState.LANDED:
            return
        self._transition(name, RecoveryState.EMERGENCY, reason, zone=position)

    def stuck(self, positions: Mapping[str, Tuple[float, float, float]]) -> List[str]:
        """Queued vehicles that can never be released (pad inside a permanent zone): need emergency handling."""
        if any(r.state == RecoveryState.RECOVERING for r in self.recs.values()):
            return []
        return [n for n in self.order if self.recs[n].state == RecoveryState.QUEUED
                and not self.column_clear(n, positions)[0]]

    @property
    def done(self) -> bool:
        return all(r.state != RecoveryState.QUEUED and r.state != RecoveryState.RECOVERING for r in self.recs.values())

    def summary(self) -> Dict[str, Dict[str, Any]]:
        return {n: {"state": r.state.value, "layer_m": r.layer, "reason": r.reason,
                    "operator_intervention": list(self.operator_interventions.get(n, []))} for n, r in self.recs.items()}


# =============================================================================
# Task 5: preflight
# =============================================================================

def fleet_preflight(*, connection_verified: bool, fleet: Sequence[VehicleIdentity], bound_sysids: Mapping[str, Any],
                    plan: Optional[AltitudePlan], launch: Optional[LaunchPlan], cfg: FleetSafetyConfig,
                    geofence: Any, ceiling_m: float, states: Mapping[str, Any], homes: Mapping[str, XY],
                    camera_required: bool) -> List[str]:
    """Every check that must pass before a takeoff command. Returns the failures (empty = clear to launch)."""
    f: List[str] = []
    if not connection_verified:
        f.append("fleet connection check has not passed")
    names = [v.name for v in fleet]
    if len(set(names)) != len(names) or len({v.sysid for v in fleet}) != len(fleet):
        f.append("duplicate vehicle identity in fleet")
    for v in fleet:
        if bound_sysids.get(v.name) != v.sysid:
            f.append(f"{v.name}: bound sysid {bound_sysids.get(v.name)} != manifest sysid {v.sysid}")
        st = states.get(v.name)
        if st is None:
            f.append(f"{v.name}: no telemetry state")
        else:
            batt = getattr(st, "battery_percentage", None)
            if batt is None or not math.isfinite(batt) or batt < cfg.min_takeoff_battery_pct:
                f.append(f"{v.name}: battery {batt} below {cfg.min_takeoff_battery_pct}%")
            if getattr(st, "armed", False) or getattr(st, "in_air", False):
                f.append(f"{v.name}: already armed or airborne before the launch sequence")
        home = homes.get(v.name)
        if home is None or _dist(home, v.pad) > 0.5:
            f.append(f"{v.name}: recovery destination {home} is not its own pad {v.pad}")
        if not (geofence.min_x_m <= v.pad[0] <= geofence.max_x_m and geofence.min_y_m <= v.pad[1] <= geofence.max_y_m):
            f.append(f"{v.name}: pad {v.pad} outside the geofence")
    if camera_required:
        topics = [v.camera_topic for v in fleet]
        for v in fleet:
            if not v.camera_topic or v.name not in v.camera_topic:
                f.append(f"{v.name}: camera topic {v.camera_topic!r} not attributable to this vehicle")
        if len(set(topics)) != len(topics):
            f.append("two vehicles share a camera topic")
    if plan is None:
        f.append("no altitude plan")
    else:
        try:
            plan.validate()
        except AltitudePlanError as exc:
            f.append(f"altitude plan invalid: {exc}")
        for v in fleet:
            alt = plan.altitudes.get(v.name)
            if alt is None or alt > min(ceiling_m, geofence.max_alt_m):
                f.append(f"{v.name}: layer {alt} m above the ceiling")
    if launch is None:
        f.append("no launch plan")
    else:
        f.extend(f"launch: {p}" for p in launch.problems)
    return f


# =============================================================================
# Phase 2F-1b2: minimal multi-UAV short-hop test profile
# =============================================================================

@dataclass
class ShortHop:
    """
    takeoff (launch waves) -> hold hold_sim_s at the own layer -> each vehicle flies ONE straight leg from its own pad
    by (leg_east_m, leg_north_m) at its own layer -> dwell dwell_sim_s -> staggered recovery to its own pad.
    Times are SIMULATED seconds (mission clock); each wait also has a wall-clock limit.
    """
    hold_sim_s: float = 10.0
    leg_east_m: float = 40.0
    leg_north_m: float = 0.0
    dwell_sim_s: float = 20.0
    max_leg_m: float = 60.0
    arrive_tolerance_m: float = 2.0
    leg_timeout_wall_s: float = 240.0
    wait_timeout_wall_s: float = 300.0
    # Phase 2F-1c0: whole-mission wall deadline (from process start unless --deadline-epoch gives T0 + this),
    # in-flight safety tick period, and how long shutdown waits to confirm every vehicle landed and disarmed.
    deadline_wall_s: float = 720.0
    safety_tick_wall_s: float = 0.5
    recovery_confirm_wall_s: float = 120.0
    # Phase 1.2: "guided" = the existing guarded return to the pad (every fleet); "rtl" = ArduCopter's own RTL after
    # verifying home is the pad, single vehicle only, guarded return if that cannot be verified
    return_mode: str = "guided"
    rtl_pad_tolerance_m: float = 2.0
    # Phase 1.2: the flight is accepted only if the vehicle's own camera stream (manifest topic, identity-checked by
    # FleetCameraRouter) delivered frames with no recorded gap from HOLD to recovery. Evidence only: a camera
    # problem never changes a flight command; it turns a completed flight into SHORT_HOP_CAMERA_NOT_VERIFIED.
    require_camera: bool = False
    # Phase 1.2: RTF acceptance (the Webots RC1 rtf_gate: below 0.50 for 15 s is a violation). 0 = off. Evidence only:
    # measured on the mission clock (3 s windows) from HOLD to confirmed landing; a sustained low RTF never changes a
    # flight command; it turns a completed flight into SHORT_HOP_RTF_NOT_VERIFIED.
    min_rtf: float = 0.0
    low_rtf_hold_wall_s: float = 15.0

    @classmethod
    def from_dict(cls, raw: Optional[Mapping[str, Any]]) -> "ShortHop":
        hop = cls()
        for key, value in (raw or {}).items():
            if not hasattr(hop, key):
                raise ValueError(f"Unknown short_hop setting {key!r}")
            if key == "return_mode":
                if value not in ("guided", "rtl"):
                    raise ValueError(f"short_hop.return_mode {value!r}: guided or rtl")
                hop.return_mode = value
                continue
            if key == "require_camera":
                if not isinstance(value, bool):
                    raise ValueError(f"short_hop.require_camera {value!r}: true or false")
                hop.require_camera = value
                continue
            setattr(hop, key, float(value))
        if not 0.5 <= hop.rtl_pad_tolerance_m <= 5.0:
            raise ValueError(f"short_hop.rtl_pad_tolerance_m {hop.rtl_pad_tolerance_m} outside 0.5 to 5 m")
        if math.hypot(hop.leg_east_m, hop.leg_north_m) > hop.max_leg_m:
            raise ValueError(f"short_hop leg {math.hypot(hop.leg_east_m, hop.leg_north_m):.1f} m exceeds "
                             f"max_leg_m {hop.max_leg_m}")
        if min(hop.hold_sim_s, hop.dwell_sim_s) < 0:
            raise ValueError("short_hop hold and dwell must be non-negative")
        if not (math.isfinite(hop.min_rtf) and 0.0 <= hop.min_rtf <= 1.0):
            raise ValueError(f"short_hop.min_rtf {hop.min_rtf}: 0 (off) to 1")
        if not (math.isfinite(hop.low_rtf_hold_wall_s) and hop.low_rtf_hold_wall_s > 0):
            raise ValueError(f"short_hop.low_rtf_hold_wall_s {hop.low_rtf_hold_wall_s}: must be positive")
        if hop.deadline_wall_s <= 0 or hop.safety_tick_wall_s <= 0 or hop.recovery_confirm_wall_s < 0:
            raise ValueError("short_hop deadline and safety tick must be positive, recovery confirmation non-negative")
        return hop

    def targets(self, fleet: Sequence[VehicleIdentity], plan: AltitudePlan) -> Dict[str, Tuple[float, float, float]]:
        return {v.name: (v.pad[0] + self.leg_east_m, v.pad[1] + self.leg_north_m, plan.altitude(v.name)) for v in fleet}

    def conflicts(self, fleet: Sequence[VehicleIdentity], plan: AltitudePlan, cfg: FleetSafetyConfig,
                  geofence: Any) -> List[str]:
        """Static check of every leg (and its end point) against every other leg, plus geofence."""
        t = self.targets(fleet, plan)
        legs = {v.name: (v.pad, t[v.name][:2], t[v.name][2], t[v.name][2]) for v in fleet}
        problems = []
        names = [v.name for v in fleet]
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                if paths_conflict(legs[a], legs[b], cfg):
                    problems.append(f"legs of {a!r} and {b!r} conflict")
        for n, (x, y, _) in t.items():
            if not (geofence.min_x_m <= x <= geofence.max_x_m and geofence.min_y_m <= y <= geofence.max_y_m):
                problems.append(f"{n}: leg end ({x:.1f}, {y:.1f}) outside the geofence")
        return problems
