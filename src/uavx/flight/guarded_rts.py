"""
Guarded explicit return-to-spawn for one UAVSim ArduPilot vehicle (Phase 2C).

Replaces the adapter's legacy return_to_spawn() for the async backend. The legacy routine
forces GUIDED, budgets in wall-clock seconds, and on a transit timeout lands wherever the
vehicle is (possibly over the forest). This procedure:

* budgets in AUTOPILOT time (MAVLink time_boot_ms, which follows the lock-stepped simulation),
  with wall-clock hard caps, so a sub-real-time simulation does not trip timeouts;
* never switches into GUIDED and never commands RTL; any mode change it did not make
  (operator `mode land`, a failsafe) ends the procedure without further commands;
* climbs to the transit altitude in place before the horizontal leg;
* on a failed or timed-out transit lands in place ONLY when confirmed telemetry puts the vehicle
  inside the manifest-derived open-ground zone; over unknown or forest terrain it holds for a
  bounded window (skipped when the battery is low), then tries one short escape leg to the
  nearest open ground, and otherwise reports HOLDING_UNSAFE_TERRAIN and leaves the vehicle
  holding in GUIDED for the operator;
* on lost telemetry only re-sends the current (non-landing) target, and gives up after a
  bounded window without landing;
* never disarms in the air; a landing is confirmed by the autopilot reporting disarmed;
* with an endurance figure (RtsPolicy.endurance_s) it never starts or continues a leg the battery
  cannot finish: it diverts to the nearest open ground it can reach, otherwise it descends in place.
  A vehicle holding over unsafe terrain does the same at the critical threshold: a controlled
  descent is the only outcome better than a fall when the battery empties.

Blocking: runs on the backend's MAVLink worker thread; every sleep goes through the adapter's
abortable _sleep(), so cancellation stops it within one tick.
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable, Optional, Tuple

logger = logging.getLogger(__name__)


class RtsOutcome(str, Enum):
    LANDED_AT_SPAWN = "LANDED_AT_SPAWN"
    LANDED_OFF_PAD = "LANDED_OFF_PAD"                  # landed after arriving, outside pad tolerance
    LANDED_SAFE_ZONE = "LANDED_SAFE_ZONE"              # fallback landing on confirmed open ground
    LANDED_EMERGENCY = "LANDED_EMERGENCY"              # forced descent; terrain NOT confirmed safe
    NOT_AIRBORNE = "NOT_AIRBORNE"
    OPERATOR_OVERRIDE = "OPERATOR_OVERRIDE"            # mode/arming changed by someone else; we stopped
    TELEMETRY_LOST = "TELEMETRY_LOST"
    HOLDING_UNSAFE_TERRAIN = "HOLDING_UNSAFE_TERRAIN"  # could not reach open ground; operator required
    LANDING_UNCONFIRMED = "LANDING_UNCONFIRMED"


@dataclass(frozen=True)
class SafeLandingZone:
    """Axis-aligned ENU rectangle where landing in place is acceptable (open ground / apron)."""
    min_x: float
    max_x: float
    min_y: float
    max_y: float

    def contains(self, x: float, y: float) -> bool:
        return self.min_x <= x <= self.max_x and self.min_y <= y <= self.max_y

    def nearest_inside(self, x: float, y: float, inset_m: float = 5.0) -> Tuple[float, float]:
        lo_x, hi_x = self.min_x + inset_m, self.max_x - inset_m
        lo_y, hi_y = self.min_y + inset_m, self.max_y - inset_m
        return min(max(x, lo_x), hi_x), min(max(y, lo_y), hi_y)


def safe_zone_from_manifest(manifest: Any, forest_margin_m: float = 10.0) -> Optional[SafeLandingZone]:
    """
    Open ground between the GCS and the forest (UAVSim manual §1: apron, then 100 m of open
    ground, then the forest = the manifest ROI). Only built when the GCS lies west of the ROI,
    the documented layout; otherwise None, and no off-pad landing is ever allowed.
    """
    extent = (getattr(manifest, "roi", None) or {}).get("mission_extent_enu")
    pose = (getattr(manifest, "gcs", None) or {}).get("pose_enu")
    if not (isinstance(extent, (list, tuple)) and len(extent) == 4 and isinstance(pose, (list, tuple)) and pose):
        return None
    xmin, _xmax, ymin, ymax = (float(v) for v in extent)
    gcs_x = float(pose[0])
    if gcs_x >= xmin - forest_margin_m:
        return None
    return SafeLandingZone(min_x=gcs_x, max_x=xmin - forest_margin_m, min_y=ymin, max_y=ymax)


@dataclass
class RtsPolicy:
    pad_tolerance_m: float = 2.0             # horizontal arrival / landing accuracy at the pad
    alt_tolerance_m: float = 2.0
    land_start_tolerance_m: float = 1.0
    reposition_attempts: int = 3
    reposition_timeout_s: float = 20.0
    transit_speed_floor_mps: float = 2.5     # budget assumes at least this ground speed
    climb_rate_floor_mps: float = 1.0
    leg_margin_s: float = 30.0               # autopilot seconds added to every leg budget
    progress_window_s: float = 30.0          # autopilot seconds without >= progress_min_m -> NAV failed
    progress_min_m: float = 1.0
    telemetry_stale_s: float = 5.0           # wall seconds without a position update
    telemetry_recover_s: float = 30.0        # wall seconds of blind target re-sends before giving up
    operator_hold_s: float = 30.0            # autopilot seconds of hold-and-alert over unsafe terrain
    battery_floor_pct: float = 20.0          # below this the hold window is skipped
    land_speed_mps: float = 0.5              # ArduCopter LAND_SPD_MS default
    land_margin_s: float = 30.0
    ground_alt_m: float = 0.5
    disarm_grace_s: float = 15.0             # on-ground autopilot seconds before one normal disarm
    resend_period_s: float = 1.0             # wall seconds between setpoint re-sends
    tick_s: float = 0.2
    rtf_floor: float = 0.05                  # wall cap per leg = budget / rtf_floor
    # Energy checks are off unless endurance_s is set. The figures are a time-based estimate (timebase.py).
    endurance_s: Optional[float] = None      # autopilot seconds for 100% of the battery
    cruise_speed_mps: float = 4.8
    critical_battery_pct: float = 10.0       # a vehicle holding over unsafe terrain must descend at this level
    energy_reserve_pct: float = 2.0
    predictive_warn: bool = False


@dataclass
class RtsResult:
    outcome: RtsOutcome
    detail: str = ""

    @property
    def ok(self) -> bool:
        return self.outcome == RtsOutcome.LANDED_AT_SPAWN


class _LegEnd(str, Enum):
    ARRIVED = "ARRIVED"
    NO_PROGRESS = "NO_PROGRESS"
    TIMEOUT = "TIMEOUT"
    OVERRIDE = "OVERRIDE"
    TELEMETRY_LOST = "TELEMETRY_LOST"
    LOW_ENERGY = "LOW_ENERGY"


class GuardedReturnToSpawn:
    """One return-to-spawn attempt. `iface` is an ArduPilotFlightInterface (or a test double)."""

    def __init__(
        self,
        iface: Any,
        spawn_enu: Tuple[float, float, float],
        return_alt_m: float,
        safe_zone: Optional[SafeLandingZone] = None,
        policy: Optional[RtsPolicy] = None,
        wall_clock: Callable[[], float] = time.monotonic,
        epoch_clock: Callable[[], float] = time.time,   # the adapter stamps telemetry with time.time()
    ):
        self.iface = iface
        self.spawn = (float(spawn_enu[0]), float(spawn_enu[1]), float(spawn_enu[2]))
        self.return_alt_m = float(return_alt_m)
        self.safe_zone = safe_zone
        self.p = policy or RtsPolicy()
        self._wall = wall_clock
        self._epoch = epoch_clock
        self.events: list = []  # (phase, message) for evidence and tests
        self._last_send = -math.inf

    # ------------------------------------------------------------------ helpers
    @property
    def t(self):
        return self.iface.telemetry

    def _event(self, phase: str, msg: str, level: int = logging.INFO) -> None:
        self.events.append((phase, msg))
        logger.log(level, "[%s] RTS %s: %s", getattr(self.iface, "uav_id", "?"), phase, msg)

    def _sim_now(self) -> float:
        """Autopilot time (follows the simulation); wall clock when the link carries none."""
        ap = getattr(self.iface, "autopilot_time_s", None)
        return float(ap) if ap is not None else self._wall()

    def _fresh(self) -> bool:
        if not self.iface.position_received or not all(math.isfinite(c) for c in self._pos()):
            return False
        return (self._epoch() - self.t.last_position_update_s) <= self.p.telemetry_stale_s

    def _pos(self) -> Tuple[float, float, float]:
        return self.t.local_x_m, self.t.local_y_m, self.t.local_z_m

    def _battery_pct(self) -> float:
        """Autopilot report, capped by the backend's simulation-time endurance model when present."""
        model = getattr(self.iface, "modelled_battery_pct", None)
        reported = self.t.battery_percentage
        return reported if model is None else min(reported, model)

    def energy_required_pct(self, goal_x: float, goal_y: float) -> float:
        """Battery needed to fly from here to (goal_x, goal_y) at transit altitude and land, plus the reserve."""
        x, y, z = self._pos()
        seconds = (math.hypot(goal_x - x, goal_y - y) / self.p.cruise_speed_mps
                   + max(0.0, self.return_alt_m - z) / self.p.climb_rate_floor_mps
                   + max(z, self.return_alt_m) / self.p.land_speed_mps)
        return 100.0 * seconds / self.p.endurance_s + self.p.energy_reserve_pct

    def _energy_short(self, goal_x: float, goal_y: float) -> bool:
        if self.p.endurance_s is None or self._battery_pct() > self.p.battery_floor_pct:
            return False
        short = self._battery_pct() < self.energy_required_pct(goal_x, goal_y)
        if short and self.p.predictive_warn:
            self._event("energy", "predicted battery shortfall; continuing to pad", logging.WARNING)
            return False
        return short

    def _send(self, target: Tuple[float, float, float], force: bool = False) -> None:
        now = self._wall()
        if force or now - self._last_send >= self.p.resend_period_s:
            self.iface.send_position_target_enu(target[0], target[1], target[2], None)
            self._last_send = now

    def _poll(self) -> None:
        self.iface.poll_telemetry(timeout_s=self.p.tick_s)

    def _wait_for_telemetry(self, target: Optional[Tuple[float, float, float]]) -> bool:
        """Telemetry is stale: re-send `target` blindly (never a landing) until it recovers or the window ends."""
        self._event("telemetry", f"no position update for > {self.p.telemetry_stale_s:.0f}s wall; "
                    f"waiting up to {self.p.telemetry_recover_s:.0f}s", logging.ERROR)
        deadline = self._wall() + self.p.telemetry_recover_s
        while self._wall() < deadline:
            if target is not None:
                self._send(target)
            self._poll()
            if self._fresh():
                self._event("telemetry", "position telemetry recovered")
                return True
            self.iface._sleep(self.p.tick_s)
        return False

    def _overridden(self, expected_mode: str) -> Optional[str]:
        if self.t.flight_mode != expected_mode:
            return f"mode is {self.t.flight_mode}, expected {expected_mode}"
        if not self.t.armed:
            return "vehicle disarmed outside the procedure"
        return None

    # --------------------------------------------------------------------- legs
    def _fly_leg(self, name: str, target: Tuple[float, float, float], budget_s: float,
                 energy_goal: Optional[Tuple[float, float]] = None,
                 horizontal_tolerance_m: Optional[float] = None) -> _LegEnd:
        self._event(name, f"target ENU ({target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f}), "
                    f"budget {budget_s:.0f}s autopilot time")
        sim0, wall0 = self._sim_now(), self._wall()
        wall_cap = budget_s / self.p.rtf_floor
        best = math.inf
        best_sim = sim0
        self._send(target, force=True)
        while True:
            self._poll()
            if not self._fresh():
                if not self._wait_for_telemetry(target):
                    return _LegEnd.TELEMETRY_LOST
                continue
            why = self._overridden("GUIDED")
            if why:
                self._event(name, f"stopped: {why}", logging.WARNING)
                return _LegEnd.OVERRIDE
            x, y, z = self._pos()
            horiz = math.hypot(x - target[0], y - target[1])
            vert = abs(z - target[2])
            if horiz <= (self.p.pad_tolerance_m if horizontal_tolerance_m is None else horizontal_tolerance_m) and vert <= self.p.alt_tolerance_m:
                self._event(name, f"arrived (horizontal {horiz:.2f} m, vertical {vert:.2f} m)")
                return _LegEnd.ARRIVED
            if energy_goal is not None and self._energy_short(*energy_goal):
                self._event(name, f"battery {self._battery_pct():.1f}% cannot finish this leg "
                            f"(needs {self.energy_required_pct(*energy_goal):.1f}%)", logging.CRITICAL)
                return _LegEnd.LOW_ENERGY
            now = self._sim_now()
            dist = math.hypot(horiz, vert)
            if dist < best - self.p.progress_min_m:
                best, best_sim = dist, now
            elif now - best_sim > self.p.progress_window_s:
                self._event(name, f"no progress for {self.p.progress_window_s:.0f}s (remaining {dist:.1f} m)",
                            logging.ERROR)
                return _LegEnd.NO_PROGRESS
            if now - sim0 > budget_s or self._wall() - wall0 > wall_cap:
                self._event(name, f"timed out (remaining {dist:.1f} m)", logging.ERROR)
                return _LegEnd.TIMEOUT
            self._send(target)
            self.iface._sleep(self.p.tick_s)

    def _hold_for_operator(self, hold_at: Tuple[float, float, float]) -> Optional[RtsResult]:
        """Bounded hold over unsafe terrain. Returns a result if the operator/link ended the procedure."""
        if self._battery_pct() < self.p.battery_floor_pct:
            self._event("hold", f"battery {self._battery_pct():.0f}% < {self.p.battery_floor_pct:.0f}%: "
                        "skipping the operator hold window", logging.ERROR)
            return None
        self._event("hold", f"OPERATOR ATTENTION: transit failed over unsafe terrain at "
                    f"({hold_at[0]:.1f}, {hold_at[1]:.1f}); holding {self.p.operator_hold_s:.0f}s "
                    "(MAVProxy `mode land` remains available)", logging.ERROR)
        sim0, wall0 = self._sim_now(), self._wall()
        self._send(hold_at, force=True)
        while self._sim_now() - sim0 < self.p.operator_hold_s and \
                self._wall() - wall0 < self.p.operator_hold_s / self.p.rtf_floor:
            self._poll()
            if not self._fresh() and not self._wait_for_telemetry(hold_at):
                return RtsResult(RtsOutcome.TELEMETRY_LOST, "telemetry lost while holding over unsafe terrain")
            why = self._overridden("GUIDED")
            if why:
                self._event("hold", f"operator took over: {why}", logging.WARNING)
                return RtsResult(RtsOutcome.OPERATOR_OVERRIDE, why)
            if self._battery_pct() < self.p.battery_floor_pct:
                self._event("hold", "battery fell below floor; ending hold", logging.ERROR)
                return None
            self._send(hold_at)
            self.iface._sleep(self.p.tick_s)
        return None

    def _align_land_heading(self) -> None:
        """Best-effort pad alignment; never extend a critical or autopilot-owned landing."""
        target = getattr(self.iface, "land_heading_deg", None)
        if not isinstance(target, (int, float)) or not math.isfinite(target):
            return
        target %= 360.0
        start = getattr(self.iface, "autopilot_time_s", None)
        wall = self._wall()
        achieved = None
        error = None
        try:
            if start is not None and self.t.flight_mode == "GUIDED" and self._fresh() and not self._energy_short(*self.spawn[:2]) and self._battery_pct() > self.p.critical_battery_pct:
                x, y, z = self._pos()
                self.iface.send_position_target_enu(x, y, z, target)
                while self._wall() - wall < 20.0 / self.p.rtf_floor:
                    self._poll()
                    now = getattr(self.iface, "autopilot_time_s", None)
                    yaw = getattr(self.iface, "attitude_yaw_deg", None)
                    age = self.iface.rx_age_s("attitude")
                    if isinstance(yaw, (int, float)) and math.isfinite(yaw) and age is not None and 0 <= age <= self.p.telemetry_stale_s:
                        achieved = yaw % 360.0
                        error = abs((achieved - target + 180.0) % 360.0 - 180.0)
                        if error <= 5.0:
                            break
                    if (now is None or now - start >= 20.0 or now < start or not self._fresh()
                            or self.t.flight_mode != "GUIDED" or not self.t.armed
                            or self._battery_pct() <= self.p.critical_battery_pct
                            or self._energy_short(*self.spawn[:2])):
                        break
                    self.iface._sleep(self.p.tick_s)
        except Exception as exc:
            from uavx.flight.ardupilot_interface import FlightOperationAborted
            if isinstance(exc, FlightOperationAborted):
                raise
            self._event("heading", f"alignment failed: {exc!r}", logging.WARNING)
        finally:
            now = getattr(self.iface, "autopilot_time_s", None)
            elapsed = now - start if now is not None and start is not None else None
            logger.info("[%s] LAND-HEADING target=%s achieved=%s err=%s sim_s=%s", getattr(self.iface, "uav_id", "?"), target, achieved, error, elapsed)

    def _land_and_confirm(self, at_pad: bool, emergency: bool = False) -> RtsResult:
        x, y, z = self._pos()
        self._event("land", f"commanding LAND at ({x:.1f}, {y:.1f}, {z:.1f}); "
                    f"horizontal error {math.hypot(x - self.spawn[0], y - self.spawn[1]):.2f} m")
        if not self.iface.set_mode("LAND", timeout_s=8.0) and not self.iface.set_mode("LAND", timeout_s=8.0):
            return RtsResult(RtsOutcome.LANDING_UNCONFIRMED, "LAND mode not confirmed; vehicle left holding in GUIDED")
        budget = max(z, 0.0) / self.p.land_speed_mps + self.p.land_margin_s
        sim0, wall0 = self._sim_now(), self._wall()
        on_ground_since: Optional[float] = None
        disarm_sent = False
        while True:
            self._poll()
            if not self._fresh():
                if not self._wait_for_telemetry(None):
                    return RtsResult(RtsOutcome.TELEMETRY_LOST, "telemetry lost during landing (LAND mode continues)")
                continue
            x, y, z = self._pos()
            if not self.t.armed:
                d = math.hypot(x - self.spawn[0], y - self.spawn[1])
                if emergency:
                    return RtsResult(RtsOutcome.LANDED_EMERGENCY, f"forced descent ended at ({x:.1f}, {y:.1f}), "
                                     f"{d:.1f} m from spawn; terrain not confirmed")
                if not at_pad:
                    return RtsResult(RtsOutcome.LANDED_SAFE_ZONE, f"landed on open ground {d:.1f} m from spawn")
                if d <= self.p.pad_tolerance_m:
                    return RtsResult(RtsOutcome.LANDED_AT_SPAWN, f"landed {d:.2f} m from spawn")
                return RtsResult(RtsOutcome.LANDED_OFF_PAD, f"landed {d:.2f} m from spawn")
            if self.t.flight_mode != "LAND":
                self._event("land", f"operator took over: mode is {self.t.flight_mode}", logging.WARNING)
                return RtsResult(RtsOutcome.OPERATOR_OVERRIDE, f"mode changed to {self.t.flight_mode} during landing")
            now = self._sim_now()
            if z - self.spawn[2] <= self.p.ground_alt_m:
                on_ground_since = on_ground_since if on_ground_since is not None else now
                if not disarm_sent and now - on_ground_since > self.p.disarm_grace_s:
                    self._event("land", "on the ground but still armed; sending one normal (non-forced) disarm")
                    self.iface.disarm(force=False)
                    disarm_sent = True
            else:
                on_ground_since = None
            if now - sim0 > budget or self._wall() - wall0 > budget / self.p.rtf_floor:
                self._event("land", f"disarm not confirmed within {budget:.0f}s (alt {z:.2f} m); "
                            "staying in LAND, no in-air disarm", logging.ERROR)
                return RtsResult(RtsOutcome.LANDING_UNCONFIRMED, f"no disarm within {budget:.0f}s, alt {z:.2f} m")
            self.iface._sleep(self.p.tick_s)

    # ---------------------------------------------------------------------- run
    def run(self) -> RtsResult:
        self._poll()
        if not self._fresh() and not self._wait_for_telemetry(None):
            return RtsResult(RtsOutcome.TELEMETRY_LOST, "no position telemetry at start; no command sent")
        if not self.t.armed:
            x, y, _ = self._pos()
            return RtsResult(RtsOutcome.NOT_AIRBORNE,
                             f"disarmed at ({x:.1f}, {y:.1f}), {math.hypot(x - self.spawn[0], y - self.spawn[1]):.1f} m from spawn")
        if self.t.flight_mode != "GUIDED":
            # Never switch into GUIDED: whoever chose this mode (operator, failsafe) keeps authority.
            return RtsResult(RtsOutcome.OPERATOR_OVERRIDE, f"vehicle in {self.t.flight_mode}; return-to-spawn not started")

        x, y, z = self._pos()
        sx, sy, _ = self.spawn
        alt = self.return_alt_m
        if self._energy_short(sx, sy):
            self._event("energy", f"battery {self._battery_pct():.1f}% cannot reach the pad "
                        f"(needs {self.energy_required_pct(sx, sy):.1f}%); return not started", logging.CRITICAL)
            return self._energy_fallback()
        if z < alt - self.p.alt_tolerance_m:
            end = self._fly_leg("climb", (x, y, alt), (alt - z) / self.p.climb_rate_floor_mps + self.p.leg_margin_s,
                                energy_goal=(sx, sy))
            if end == _LegEnd.LOW_ENERGY:
                return self._energy_fallback()
            if end in (_LegEnd.OVERRIDE, _LegEnd.TELEMETRY_LOST):
                return self._ended(end, "climb")
            x, y, z = self._pos()
        dist = math.hypot(x - sx, y - sy)
        end = self._fly_leg("transit", (sx, sy, alt), dist / self.p.transit_speed_floor_mps
                            + abs(alt - z) / self.p.climb_rate_floor_mps + self.p.leg_margin_s,
                            energy_goal=(sx, sy))
        if end == _LegEnd.ARRIVED:
            start = self._sim_now()
            wall_start = self._wall()
            for attempt in range(max(0, self.p.reposition_attempts)):
                x, y, z = self._pos()
                if math.hypot(x - sx, y - sy) <= self.p.land_start_tolerance_m:
                    break
                remaining = min(self.p.reposition_timeout_s - (self._sim_now() - start),
                                self.p.reposition_timeout_s - (self._wall() - wall_start) * self.p.rtf_floor)
                if remaining <= 0 or self._energy_short(sx, sy) or self._battery_pct() <= self.p.battery_floor_pct:
                    break
                self._event("reposition", f"attempt {attempt + 1}/{self.p.reposition_attempts}; horizontal error "
                            f"{math.hypot(x - sx, y - sy):.2f} m")
                end = self._fly_leg("reposition", (sx, sy, alt), remaining / (self.p.reposition_attempts - attempt),
                                    energy_goal=(sx, sy), horizontal_tolerance_m=self.p.land_start_tolerance_m)
                if end in (_LegEnd.OVERRIDE, _LegEnd.TELEMETRY_LOST):
                    return self._ended(end, "reposition")
                if end == _LegEnd.LOW_ENERGY:
                    return self._energy_fallback()
            if not self._fresh() and not self._wait_for_telemetry((sx, sy, alt)):
                return RtsResult(RtsOutcome.TELEMETRY_LOST, "telemetry lost before landing")
            x, y, z = self._pos()
            if math.hypot(x - sx, y - sy) > self.p.pad_tolerance_m or abs(z - alt) > self.p.alt_tolerance_m:
                return self._fallback(_LegEnd.TIMEOUT)
            self._align_land_heading()
            if self.t.flight_mode != "GUIDED" or not self.t.armed:
                return RtsResult(RtsOutcome.OPERATOR_OVERRIDE, "mode or arming changed during pad alignment")
            if not self._fresh() and not self._wait_for_telemetry((sx, sy, alt)):
                return RtsResult(RtsOutcome.TELEMETRY_LOST, "telemetry lost during pad alignment")
            x, y, z = self._pos()
            if math.hypot(x - sx, y - sy) > self.p.pad_tolerance_m or abs(z - alt) > self.p.alt_tolerance_m:
                return self._fallback(_LegEnd.TIMEOUT)
            return self._land_and_confirm(at_pad=True)
        if end == _LegEnd.LOW_ENERGY:
            return self._energy_fallback()
        if end in (_LegEnd.OVERRIDE, _LegEnd.TELEMETRY_LOST):
            return self._ended(end, "transit")
        return self._fallback(end)

    def _ended(self, end: _LegEnd, leg: str) -> RtsResult:
        if end == _LegEnd.OVERRIDE:
            return RtsResult(RtsOutcome.OPERATOR_OVERRIDE, f"{leg}: {self.t.flight_mode}, armed={self.t.armed}")
        return RtsResult(RtsOutcome.TELEMETRY_LOST, f"{leg}: telemetry did not recover; last target re-sent, no landing")

    def _forced_descent(self, why: str) -> RtsResult:
        x, y, z = self._pos()
        self._event("forced_descent", f"{why}. Controlled descent at ({x:.1f}, {y:.1f}, {z:.1f}); "
                    "terrain not confirmed. OPERATOR ATTENTION", logging.CRITICAL)
        return self._land_and_confirm(at_pad=False, emergency=True)

    def _energy_fallback(self) -> RtsResult:
        """The pad is out of reach: nearest open ground if the battery can get there, otherwise descend here."""
        x, y, z = self._pos()
        zone = self.safe_zone
        if zone is not None and zone.contains(x, y):
            self._event("energy", f"position ({x:.1f}, {y:.1f}) is open ground: landing in place", logging.ERROR)
            return self._land_and_confirm(at_pad=False)
        if zone is not None:
            ex, ey = zone.nearest_inside(x, y)
            if not self._energy_short(ex, ey):
                leg = self._fly_leg("energy_divert", (ex, ey, max(z, self.return_alt_m)),
                                    math.hypot(ex - x, ey - y) / self.p.transit_speed_floor_mps + self.p.leg_margin_s,
                                    energy_goal=(ex, ey))
                if leg == _LegEnd.ARRIVED:
                    return self._land_and_confirm(at_pad=False)
                if leg in (_LegEnd.OVERRIDE, _LegEnd.TELEMETRY_LOST):
                    return self._ended(leg, "energy_divert")
        return self._forced_descent("no open ground within battery reach")

    def _hold_until_critical(self, hold_at: Tuple[float, float, float]) -> Optional[RtsResult]:
        """
        The last hold over unsafe terrain, still watched: it ends in a controlled descent at the critical
        battery level, so it cannot be indefinite. Only runs with an endurance figure, which falls in
        autopilot time. Returns None only if the wall-clock cap expires (simulation not advancing).
        """
        wall0 = self._wall()
        wall_cap = self.p.endurance_s / self.p.rtf_floor
        while self._wall() - wall0 < wall_cap:
            self._poll()
            if not self._fresh() and not self._wait_for_telemetry(hold_at):
                return RtsResult(RtsOutcome.TELEMETRY_LOST, "telemetry lost while holding over unsafe terrain")
            why = self._overridden("GUIDED")
            if why:
                self._event("hold", f"operator took over: {why}", logging.WARNING)
                return RtsResult(RtsOutcome.OPERATOR_OVERRIDE, why)
            if self._battery_pct() <= self.p.critical_battery_pct:
                return self._forced_descent(f"battery {self._battery_pct():.1f}% is critical while holding")
            self._send(hold_at)
            self.iface._sleep(self.p.tick_s)
        return None

    def _fallback(self, end: _LegEnd) -> RtsResult:
        x, y, z = self._pos()
        zone = self.safe_zone
        if self.p.predictive_warn:
            self._event("fallback", f"transit {end.value}; continuing toward own pad", logging.WARNING)
            self._send((self.spawn[0], self.spawn[1], max(z, self.return_alt_m)), force=True)
            return RtsResult(RtsOutcome.HOLDING_UNSAFE_TERRAIN, "return did not complete; own-pad target re-sent")
        if zone is not None and zone.contains(x, y):
            self._event("fallback", f"transit {end.value}; confirmed position ({x:.1f}, {y:.1f}) is open ground: "
                        "landing in place", logging.ERROR)
            return self._land_and_confirm(at_pad=False)

        hold_at = (x, y, max(z, self.return_alt_m))
        ended = self._hold_for_operator(hold_at)
        if ended:
            return ended
        if zone is not None:
            ex, ey = zone.nearest_inside(x, y)
            leg = self._fly_leg("escape", (ex, ey, self.return_alt_m),
                                math.hypot(ex - x, ey - y) / self.p.transit_speed_floor_mps + self.p.leg_margin_s,
                                energy_goal=(ex, ey))
            if leg == _LegEnd.ARRIVED:
                return self._land_and_confirm(at_pad=False)
            if leg == _LegEnd.LOW_ENERGY:
                return self._forced_descent("escape leg is beyond the battery")
            if leg in (_LegEnd.OVERRIDE, _LegEnd.TELEMETRY_LOST):
                return self._ended(leg, "escape")
            x, y, z = self._pos()
            hold_at = (x, y, max(z, self.return_alt_m))
        self._send(hold_at, force=True)
        self._event("fallback", f"OPERATOR ACTION REQUIRED: holding in GUIDED at ({hold_at[0]:.1f}, {hold_at[1]:.1f}, "
                    f"{hold_at[2]:.1f}); no safe landing site reachable", logging.CRITICAL)
        if self.p.endurance_s is not None:
            ended = self._hold_until_critical(hold_at)
            if ended:
                return ended
        return RtsResult(RtsOutcome.HOLDING_UNSAFE_TERRAIN, f"holding at ({hold_at[0]:.1f}, {hold_at[1]:.1f})")
