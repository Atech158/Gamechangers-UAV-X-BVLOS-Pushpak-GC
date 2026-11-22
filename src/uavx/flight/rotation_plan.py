"""
K15 / Phase 2H-2: battery-aware rotation of search and relay slots over the whole mission (pure logic; no simulator,
MAVLink or asyncio). STATUS: IMPLEMENTED / UNTESTED (development-only mode, 2026-11-22).

Rules this is built on (primary sources, see phase_reports/phase_2H/STEP_2H_2_BATTERY_ROTATION_REPORT.md):
  * UAVSim MANUAL §1: sites appear between 30 s and 30 min of sim time; the LAST ONE ALWAYS APPEARS AT EXACTLY 30 MIN.
  * test/params.yaml: T_MAX_BATTERY 20 min, R_COMM 50 m, R_SAFE 20 m, and "we will modify these at evaluation".
    UPDATE 2026-11-22 (organizer clarifications, user-reported): radio range 100 m; recharging permitted (never
    instant); POI spawning ends at 30 min and the mission does NOT end then. Multi-sortie missions: mission_campaign.py.
    competition.apply_evaluation_params() writes them into the mission config; this module takes the endurance as an
    input and never reads a constant.
  * NOT stated anywhere available: the mission end time, whether a landed UAV may be recharged or swapped, and when.
    Hence: horizon = last_site_s + late_target_window_s (explicit setting), and replenish = "none" by default
    (one sortie per vehicle). "recharge" must be enabled explicitly with a stated full-recharge duration.

Two parts:
  plan_rotation()      offline/CHECK-phase schedule: who flies which slot when, with handover overlap, and an honest
                       feasibility verdict (coverage gaps are reported, never hidden).
  RotationSupervisor   runtime decisions from live telemetry: launch reliefs, withdraw an incumbent only after its
                       relief is on station, never let a vehicle fly into its reserve, replace a failed relief, and
                       gate simultaneous planned withdrawals. It returns actions; it never commands anything itself.

Energy model (conservative): usable time = endurance x (1 - reserve_fraction) - landing_reserve, less what was already
flown; when battery telemetry is fresh, the smaller of that and (battery% x endurance x derate - reserve - landing).
A vehicle is only given a sortie it can complete: climb allowance + transit out + minimum useful time on station +
transit back must fit its usable time.
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass, field, replace
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

XY = Tuple[float, float]


# ----------------------------------------------------------------------------------------------- configuration
@dataclass(frozen=True)
class RotationConfig:
    endurance_s: float = 1200.0             # T_MAX_BATTERY in seconds: pass the mission's value, not this default
    reserve_fraction: float = 0.25          # energy never planned for use (same meaning as SearchSweep)
    landing_reserve_s: float = 60.0
    takeoff_allowance_s: float = 30.0
    cruise_mps: float = 5.0
    last_site_s: float = 1800.0             # MANUAL §1: the last site appears at exactly 30 min
    late_target_window_s: float = 120.0     # search kept on after the last site appears (official end time UNKNOWN)
    handover_overlap_s: float = 30.0        # relief on station this long before the incumbent leaves
    min_useful_on_station_s: float = 60.0   # a sortie shorter than this on station is not worth a launch
    replenish: str = "none"                 # "none": one sortie per vehicle; "recharge": explicit opt-in only
    recharge_full_s: float = 0.0            # required (> 0) with replenish = recharge; e.g. a real LiPo ~3600 s
    turnaround_s: float = 120.0             # landed -> ready again (on top of the recharge)
    battery_derate: float = 0.9             # fresh telemetry is trusted to this fraction only
    telemetry_stale_s: float = 5.0
    withdrawal_spacing_s: float = 30.0      # planned withdrawals (landings) at least this far apart
    max_concurrent_withdrawals: int = 1     # planned withdrawals in progress at once (forced ones always allowed)
    return_margin_s: float = 20.0           # extra time kept when deciding a forced return

    @property
    def horizon_s(self) -> float:
        return self.last_site_s + self.late_target_window_s

    @property
    def sortie_usable_s(self) -> float:
        """Usable airtime of a fresh vehicle before the reserve and the landing allowance."""
        return self.endurance_s * (1.0 - self.reserve_fraction) - self.landing_reserve_s

    @classmethod
    def from_dict(cls, raw: Optional[Mapping[str, Any]]) -> "RotationConfig":
        c = cls()
        kw: Dict[str, Any] = {}
        for k, v in (raw or {}).items():
            if not hasattr(c, k) or k in ("horizon_s", "sortie_usable_s"):
                raise ValueError(f"Unknown rotation setting {k!r}")
            kw[k] = v if k == "replenish" else (int(v) if k == "max_concurrent_withdrawals" else float(v))
        c = replace(c, **kw)
        problems = []
        if c.endurance_s <= 0 or c.cruise_mps <= 0:
            problems.append("endurance_s and cruise_mps must be positive")
        if not 0.0 <= c.reserve_fraction < 1.0 or not 0.0 < c.battery_derate <= 1.0:
            problems.append("reserve_fraction must be in [0, 1) and battery_derate in (0, 1]")
        if min(c.landing_reserve_s, c.takeoff_allowance_s, c.late_target_window_s, c.handover_overlap_s,
               c.min_useful_on_station_s, c.turnaround_s, c.withdrawal_spacing_s, c.return_margin_s,
               c.last_site_s) < 0:
            problems.append("rotation times must be non-negative")
        if c.replenish not in ("none", "recharge"):
            problems.append("replenish must be 'none' or 'recharge'")
        if c.replenish == "recharge" and c.recharge_full_s <= 0:
            problems.append("replenish 'recharge' needs an explicit recharge_full_s > 0 (no instant recharge)")
        if c.max_concurrent_withdrawals < 1:
            problems.append("max_concurrent_withdrawals must be at least 1")
        if c.sortie_usable_s <= 0:
            problems.append("endurance less reserve and landing allowance leaves no usable airtime")
        if problems:
            raise ValueError("; ".join(problems))
        return c


# ----------------------------------------------------------------------------------------------- energy model
def usable_remaining_s(cfg: RotationConfig, flown_s: float, battery_pct: Optional[float] = None,
                       battery_age_s: Optional[float] = None) -> float:
    """Conservative usable airtime left before the reserve. Stale or missing telemetry falls back to the time model."""
    time_model = cfg.sortie_usable_s - max(0.0, flown_s)
    if battery_pct is not None and battery_age_s is not None and battery_age_s <= cfg.telemetry_stale_s:
        tel = (max(0.0, min(100.0, battery_pct)) / 100.0) * cfg.endurance_s * cfg.battery_derate \
            - cfg.reserve_fraction * cfg.endurance_s - cfg.landing_reserve_s
        return max(0.0, min(time_model, tel))
    return max(0.0, time_model)


def transit_s(cfg: RotationConfig, a: XY, b: XY) -> float:
    return math.dist(a, b) / cfg.cruise_mps


# ----------------------------------------------------------------------------------------------- planning
@dataclass(frozen=True)
class Slot:
    slot_id: str
    role: str                     # "relay" or "search"
    anchor: XY                    # relay station, or the search sector's entry point
    priority: int = 0             # lower = planned first. Relays (inner chain first) before searchers
    required: bool = True         # a gap in a required slot makes the plan INFEASIBLE


@dataclass
class Vehicle:
    name: str
    sysid: int
    pad: XY
    available_from_s: float = 0.0
    flown_s: float = 0.0
    battery_pct: Optional[float] = None
    battery_age_s: Optional[float] = None
    usable: bool = True           # False: unavailable (failed preflight, lost, damaged)


@dataclass
class Sortie:
    vehicle: str
    slot_id: str
    launch_s: float
    on_station_s: float
    depart_s: float               # leaves the slot (after the handover overlap, if relieved)
    land_s: float
    energy_needed_s: float
    energy_available_s: float


@dataclass
class SlotCoverage:
    slot_id: str
    role: str
    first_on_station_s: Optional[float]
    covered_until_s: float
    gaps: List[Tuple[float, float]] = field(default_factory=list)
    sorties: int = 0
    late_window_covered: bool = False


@dataclass
class RotationPlan:
    sorties: List[Sortie]
    coverage: Dict[str, SlotCoverage]
    verdict: str                  # FEASIBLE | INFEASIBLE
    problems: List[str]
    withdrawal_conflicts: List[Tuple[str, str, float]]
    vehicles_needed_estimate: int
    vehicles_available: int
    horizon_s: float


def sorties_needed_per_slot(cfg: RotationConfig, out_s: float, back_s: float) -> int:
    """Closed-form count of sorties to cover one slot from its first on-station time to the horizon (fresh vehicles)."""
    per = cfg.sortie_usable_s - cfg.takeoff_allowance_s - out_s - back_s
    if per < cfg.min_useful_on_station_s:
        return 10 ** 6                                   # cannot be held at all
    first_on = cfg.takeoff_allowance_s + out_s
    need = cfg.horizon_s - first_on
    if need <= per:
        return 1
    effective = per - cfg.handover_overlap_s
    if effective <= 0:
        return 10 ** 6
    return 1 + math.ceil((need - per) / effective)


def plan_rotation(cfg: RotationConfig, slots: Sequence[Slot], vehicles: Sequence[Vehicle]) -> RotationPlan:
    """
    Greedy schedule, slots in priority order. Each slot is covered from its first possible on-station time to the
    horizon; a relief is planned to arrive handover_overlap_s before the incumbent departs. A vehicle is only chosen
    if it can complete the whole sortie (climb, transit out, >= min_useful_on_station_s on station, transit back)
    within its usable airtime. With replenish = none a vehicle flies once; with recharge it becomes available again
    after landing + turnaround + recharge_full_s. Anything that cannot be covered is reported as a gap.
    """
    pool: Dict[str, Vehicle] = {v.name: replace(v) for v in vehicles if v.usable}
    n_usable = len(pool)
    sorties: List[Sortie] = []
    coverage: Dict[str, SlotCoverage] = {}
    problems: List[str] = []
    seen = set()
    for s in slots:
        if s.slot_id in seen:
            problems.append(f"duplicate slot id {s.slot_id!r}")
        seen.add(s.slot_id)
        if s.role not in ("relay", "search"):
            problems.append(f"slot {s.slot_id}: role must be relay or search")
    if problems:
        return RotationPlan([], {}, "INFEASIBLE", problems, [], 0, len(pool), cfg.horizon_s)

    def candidate_window(v: Vehicle, slot: Slot, need_on_station_s: float):
        out = transit_s(cfg, v.pad, slot.anchor)
        back = out
        launch = max(v.available_from_s, need_on_station_s - out - cfg.takeoff_allowance_s, 0.0)
        on = launch + cfg.takeoff_allowance_s + out
        avail = usable_remaining_s(cfg, v.flown_s, v.battery_pct, v.battery_age_s)
        hold = avail - cfg.takeoff_allowance_s - out - back
        return launch, on, hold, out, back, avail

    for slot in sorted(slots, key=lambda s: (s.priority, s.slot_id)):
        cov = SlotCoverage(slot.slot_id, slot.role, None, 0.0)
        coverage[slot.slot_id] = cov
        need = 0.0                                              # first sortie: as early as possible
        while True:
            if cov.first_on_station_s is not None and cov.covered_until_s >= cfg.horizon_s:
                break
            best = None
            for v in pool.values():
                launch, on, hold, out, back, avail = candidate_window(v, slot, need)
                if hold < cfg.min_useful_on_station_s or on >= cfg.horizon_s:
                    continue                                    # cannot complete a useful sortie: never accepted
                if cov.first_on_station_s is not None and on + hold <= cov.covered_until_s:
                    continue                                    # would end before current coverage: no progress
                key = (max(0.0, on - max(need, cov.covered_until_s)), -hold, v.sysid)
                if best is None or key < best[0]:
                    best = (key, v, launch, on, hold, out, back, avail)
            if best is None:
                start = cov.covered_until_s if cov.first_on_station_s is not None else 0.0
                if start < cfg.horizon_s:
                    cov.gaps.append((round(start, 1), round(cfg.horizon_s, 1)))
                break
            _, v, launch, on, hold, out, back, avail = best
            if cov.first_on_station_s is None:
                cov.first_on_station_s = on
            elif on > cov.covered_until_s:
                cov.gaps.append((round(cov.covered_until_s, 1), round(on, 1)))
            end = min(on + hold, cfg.horizon_s)
            land = end + back
            sorties.append(Sortie(v.name, slot.slot_id, round(launch, 1), round(on, 1), round(end, 1), round(land, 1),
                                  round(cfg.takeoff_allowance_s + out + (end - on) + back, 1), round(avail, 1)))
            cov.sorties += 1
            cov.covered_until_s = max(cov.covered_until_s, end)
            if cfg.replenish == "recharge":
                v.available_from_s = land + cfg.turnaround_s + cfg.recharge_full_s
                v.flown_s, v.battery_pct, v.battery_age_s = 0.0, None, None
            else:
                del pool[v.name]
            need = end - cfg.handover_overlap_s                 # relief on station before the incumbent leaves
        cov.late_window_covered = (cov.first_on_station_s is not None
                                   and cov.first_on_station_s <= cfg.last_site_s
                                   and not any(a < cfg.horizon_s and b > cfg.last_site_s for a, b in cov.gaps)
                                   and cov.covered_until_s >= cfg.horizon_s)

    # Planned withdrawals too close together (concurrent landings): reported, enforced at runtime by the supervisor.
    conflicts = []
    deps = sorted((s.depart_s, s.vehicle) for s in sorties if s.depart_s < cfg.horizon_s)
    for (t1, a), (t2, b) in zip(deps, deps[1:]):
        if t2 - t1 < cfg.withdrawal_spacing_s:
            conflicts.append((a, b, round(t2 - t1, 1)))

    est = 0
    for slot in slots:
        dists = [transit_s(cfg, v.pad, slot.anchor) for v in vehicles] or [0.0]
        t = min(dists)
        est += sorties_needed_per_slot(cfg, t, t) if cfg.replenish == "none" else 1
    for slot in slots:
        c = coverage.get(slot.slot_id)
        if slot.required and c is not None and (c.gaps or c.first_on_station_s is None):
            problems.append(f"slot {slot.slot_id} ({slot.role}) not covered over {c.gaps or 'the whole horizon'}")
    verdict = "FEASIBLE" if not problems else "INFEASIBLE"
    return RotationPlan(sorties, coverage, verdict, problems, conflicts, est, n_usable, cfg.horizon_s)


def slots_from_search_plan(relay_plan: Any, searcher_plans: Mapping[str, Mapping[str, Any]],
                           required_search: bool = True) -> List[Slot]:
    """
    Slots from the Step 2H-1b CHECK-phase plan: one relay slot per relay station (inner chain first, so it is planned
    and protected first) and one search slot per searcher strip (anchored at the strip's first waypoint). The relay
    geometry and the strips themselves are unchanged; only WHO holds each slot over time is decided here.
    """
    slots: List[Slot] = []
    if relay_plan is not None:
        for st in relay_plan.stations:
            slots.append(Slot(f"relay_{st.index}", "relay", (st.position[0], st.position[1]), priority=st.index))
    base = len(slots)
    for k, (name, p) in enumerate(sorted(searcher_plans.items(), key=lambda kv: kv[1].get("strip_index", 0))):
        wps = p.get("waypoints") or []
        anchor = tuple(wps[0]) if wps else tuple(p["pad"])
        slots.append(Slot(f"search_{p.get('strip_index', k)}", "search", anchor, priority=base + k,
                          required=required_search))
    return slots


# ----------------------------------------------------------------------------------------------- runtime
class Phase(enum.Enum):
    READY = "READY"               # on the ground, may be assigned
    LAUNCHING = "LAUNCHING"       # launch requested, not yet on station
    ON_STATION = "ON_STATION"
    WITHDRAWING = "WITHDRAWING"   # returning to its pad
    LANDED = "LANDED"             # back; READY again only with recharge
    FAILED = "FAILED"             # could not launch, lost link, or otherwise unusable


@dataclass
class LiveVehicle:
    name: str
    sysid: int
    pad: XY
    phase: Phase = Phase.READY
    slot_id: Optional[str] = None
    flown_s: float = 0.0
    battery_pct: Optional[float] = None
    battery_age_s: Optional[float] = None
    link_ok: bool = True
    ready_at_s: float = 0.0
    position: Optional[XY] = None


@dataclass
class Action:
    kind: str                     # LAUNCH | WITHDRAW | FORCED_WITHDRAW | RELIEF_FAILED | GAP | HOLD_EXTENDED
    vehicle: Optional[str]
    slot_id: Optional[str]
    reason: str
    at_s: float


@dataclass
class SlotState:
    slot: Slot
    incumbent: Optional[str] = None
    incoming: Optional[str] = None
    progress: Dict[str, Any] = field(default_factory=dict)    # search: next lane index etc., handed to the relief
    gap_since_s: Optional[float] = None
    hold_extended: bool = False
    gap_reported: bool = False


class RotationSupervisor:
    """
    Runtime rotation decisions. Feed it telemetry with update(); call tick(now) once per supervision cycle; execute the
    returned actions through the existing command gate (it commands nothing itself) and report back with
    mark_launched / mark_on_station / mark_landed / mark_failed.

    Invariants (each has a deferred test, reports/DEFERRED_TESTS.md DT-11x):
      * a vehicle holds at most one slot; a slot has at most one incumbent and one incoming relief;
      * an incumbent is withdrawn for rotation ONLY after its relief reports ON_STATION;
      * a vehicle whose usable airtime no longer covers its return (+ margin) is withdrawn regardless (FORCED);
      * a vehicle is only launched if it can complete a useful sortie on that slot;
      * planned (non-forced) withdrawals in progress never exceed max_concurrent_withdrawals;
      * a relief that fails to launch, loses its link or lacks energy is replaced by the next candidate; when none is
        left the incumbent is held as long as its energy allows (HOLD_EXTENDED), then a GAP is declared.
    """

    def __init__(self, cfg: RotationConfig, slots: Sequence[Slot], vehicles: Sequence[LiveVehicle]):
        self.cfg = cfg
        self.slots: Dict[str, SlotState] = {s.slot_id: SlotState(s) for s in sorted(slots, key=lambda s: (s.priority, s.slot_id))}
        self.vehicles: Dict[str, LiveVehicle] = {v.name: v for v in vehicles}
        self.log: List[Action] = []

    # ------------------------------------------------------------------ inputs
    def update(self, name: str, *, flown_s: Optional[float] = None, battery_pct: Optional[float] = None,
               battery_age_s: Optional[float] = None, link_ok: Optional[bool] = None,
               position: Optional[XY] = None) -> None:
        v = self.vehicles[name]
        if flown_s is not None:
            v.flown_s = flown_s
        if battery_pct is not None:
            v.battery_pct = battery_pct
        if battery_age_s is not None:
            v.battery_age_s = battery_age_s
        if link_ok is not None:
            v.link_ok = link_ok
        if position is not None:
            v.position = position

    def report_progress(self, slot_id: str, **progress: Any) -> None:
        self.slots[slot_id].progress.update(progress)

    def handover_state(self, slot_id: str) -> Dict[str, Any]:
        """What a relieving searcher needs to continue the sector (lane progress), not restart it."""
        return dict(self.slots[slot_id].progress)

    def mark_launched(self, name: str) -> None:
        self.vehicles[name].phase = Phase.LAUNCHING

    def mark_on_station(self, name: str, now_s: float) -> None:
        v = self.vehicles[name]
        st = self.slots[v.slot_id]
        v.phase = Phase.ON_STATION
        if st.incumbent is None:
            st.incumbent, st.incoming = name, None
            if st.gap_since_s is not None:
                self._act("GAP_CLOSED", name, st.slot.slot_id, f"gap since {st.gap_since_s:.0f} s closed", now_s)
            st.gap_since_s, st.gap_reported = None, False

    def mark_landed(self, name: str, now_s: float) -> None:
        v = self.vehicles[name]
        v.phase = Phase.LANDED
        v.slot_id = None
        if self.cfg.replenish == "recharge":
            v.ready_at_s = now_s + self.cfg.turnaround_s + self.cfg.recharge_full_s
            v.flown_s, v.battery_pct, v.battery_age_s = 0.0, None, None

    def mark_failed(self, name: str, now_s: float, reason: str) -> None:
        v = self.vehicles[name]
        slot_id = v.slot_id
        v.phase = Phase.FAILED
        v.slot_id = None
        if slot_id is not None:
            st = self.slots[slot_id]
            if st.incoming == name:
                st.incoming = None
                self._act("RELIEF_FAILED", name, slot_id, reason, now_s)
            if st.incumbent == name:
                st.incumbent = None
                st.gap_since_s, st.gap_reported = now_s, True
                self._act("GAP", name, slot_id, f"incumbent failed: {reason}", now_s)

    # ------------------------------------------------------------------ decisions
    def _act(self, kind: str, vehicle: Optional[str], slot_id: Optional[str], reason: str, now_s: float) -> Action:
        a = Action(kind, vehicle, slot_id, reason, round(now_s, 1))
        self.log.append(a)
        return a

    def _remaining(self, v: LiveVehicle) -> float:
        return usable_remaining_s(self.cfg, v.flown_s, v.battery_pct, v.battery_age_s)

    def _return_need_s(self, v: LiveVehicle) -> float:
        here = v.position if v.position is not None else v.pad
        return transit_s(self.cfg, here, v.pad) + self.cfg.return_margin_s

    def _can_serve(self, v: LiveVehicle, slot: Slot) -> bool:
        reusable = v.phase == Phase.LANDED and self.cfg.replenish == "recharge"
        if not (v.phase == Phase.READY or reusable) or not v.link_ok:
            return False
        out = transit_s(self.cfg, v.pad, slot.anchor)
        need = self.cfg.takeoff_allowance_s + 2 * out + self.cfg.min_useful_on_station_s
        return self._remaining(v) >= need

    def _pick_relief(self, slot: Slot, now_s: float) -> Optional[LiveVehicle]:
        cands = [v for v in self.vehicles.values() if v.slot_id is None and v.ready_at_s <= now_s
                 and self._can_serve(v, slot)]
        if not cands:
            return None
        return min(cands, key=lambda v: (transit_s(self.cfg, v.pad, slot.anchor), -self._remaining(v), v.sysid))

    def _launch_lead_s(self, v_pad: XY, slot: Slot) -> float:
        return self.cfg.takeoff_allowance_s + transit_s(self.cfg, v_pad, slot.anchor) + self.cfg.handover_overlap_s

    def tick(self, now_s: float) -> List[Action]:
        cfg, out = self.cfg, []
        withdrawing = sum(1 for v in self.vehicles.values() if v.phase == Phase.WITHDRAWING)
        horizon_over = now_s >= cfg.horizon_s

        # 1. Safety first: anyone airborne whose energy no longer covers the return goes home now (always allowed).
        for v in self.vehicles.values():
            if v.phase in (Phase.LAUNCHING, Phase.ON_STATION) and self._remaining(v) <= self._return_need_s(v):
                slot_id = v.slot_id
                self._release(v, now_s)
                v.phase = Phase.WITHDRAWING
                withdrawing += 1                                 # forced: never blocked, but planned ones now wait
                out.append(self._act("FORCED_WITHDRAW", v.name, slot_id, "usable energy at the return threshold", now_s))
            elif v.phase in (Phase.LAUNCHING, Phase.ON_STATION) and not v.link_ok and v.slot_id is not None:
                # A relief or incumbent with no link cannot be relied on: free its slot role, let others cover.
                self.mark_failed(v.name, now_s, "link lost")
                out.append(self.log[-1])

        if horizon_over:
            for v in self.vehicles.values():
                if v.phase in (Phase.LAUNCHING, Phase.ON_STATION):
                    if withdrawing >= cfg.max_concurrent_withdrawals:
                        break
                    slot_id = v.slot_id
                    self._release(v, now_s)
                    v.phase = Phase.WITHDRAWING
                    withdrawing += 1
                    out.append(self._act("WITHDRAW", v.name, slot_id, "mission horizon reached", now_s))
            return out

        for st in self.slots.values():
            slot = st.slot
            inc = self.vehicles.get(st.incumbent) if st.incumbent else None
            # 2. Uncovered slot (start, or a gap): launch the best vehicle now.
            if inc is None and st.incoming is None:
                v = self._pick_relief(slot, now_s)
                if v is None:
                    if st.gap_since_s is None:
                        st.gap_since_s = now_s
                    if not st.gap_reported:
                        st.gap_reported = True
                        out.append(self._act("GAP", None, slot.slot_id, "no vehicle able to complete a sortie", now_s))
                    continue
                self._assign_incoming(st, v)
                out.append(self._act("LAUNCH", v.name, slot.slot_id, "slot uncovered", now_s))
                continue
            if inc is None:
                continue
            # 3. Plan the relief early enough to arrive handover_overlap_s before the incumbent must leave.
            leave_in = self._remaining(inc) - self._return_need_s(inc)
            if st.incoming is None and now_s + leave_in < cfg.horizon_s:
                v = self._pick_relief(slot, now_s)
                if v is not None and leave_in <= self._launch_lead_s(v.pad, slot):
                    self._assign_incoming(st, v)
                    st.hold_extended = False
                    out.append(self._act("LAUNCH", v.name, slot.slot_id, f"relief for {inc.name}", now_s))
                elif v is None and not st.hold_extended and leave_in <= self._launch_lead_s(inc.pad, slot):
                    st.hold_extended = True
                    out.append(self._act("HOLD_EXTENDED", inc.name, slot.slot_id,
                                         "no relief available: incumbent holds until its return threshold", now_s))
            # 4. Rotation withdrawal: only once the relief is on station, and only within the withdrawal gate.
            if st.incoming is not None and self.vehicles[st.incoming].phase == Phase.ON_STATION:
                if withdrawing >= cfg.max_concurrent_withdrawals:
                    continue                                 # wait: overlap continues, both on station
                relief = self.vehicles[st.incoming]
                self._release(inc, now_s)
                inc.phase = Phase.WITHDRAWING
                withdrawing += 1
                st.incumbent, st.incoming = relief.name, None
                out.append(self._act("WITHDRAW", inc.name, slot.slot_id, f"relieved by {relief.name}", now_s))
        return out

    def _assign_incoming(self, st: SlotState, v: LiveVehicle) -> None:
        v.slot_id = st.slot.slot_id
        v.phase = Phase.LAUNCHING
        st.incoming = v.name

    def _release(self, v: LiveVehicle, now_s: float) -> None:
        if v.slot_id is None:
            return
        st = self.slots[v.slot_id]
        if st.incumbent == v.name:
            st.incumbent = None
            if st.incoming is None or self.vehicles[st.incoming].phase != Phase.ON_STATION:
                if st.gap_since_s is None:
                    st.gap_since_s = now_s
            else:
                st.incumbent, st.incoming = st.incoming, None
        if st.incoming == v.name:
            st.incoming = None
        v.slot_id = None

    def assignments(self) -> Dict[str, Tuple[Optional[str], Optional[str]]]:
        return {k: (s.incumbent, s.incoming) for k, s in self.slots.items()}


# ----------------------------------------------------------------------------------------------- mission wiring
def rotation_config_for_mission(raw: Optional[Mapping[str, Any]], sweep: Any, mission_endurance_s: float) -> RotationConfig:
    """
    RotationConfig consistent with the search profile and the mission: endurance is the mission's
    safety.battery.uav_max_flight_time_s (set from T_MAX_BATTERY by competition.apply_evaluation_params) or the
    sweep's endurance_sim_s; reserve, landing reserve, climb allowance and cruise speed come from the sweep, so the
    rotation and the sweep never disagree. A rotation block may tighten endurance but never extend it.
    """
    raw = dict(raw or {})
    base_end = float(getattr(sweep, "endurance_sim_s", 0.0) or mission_endurance_s)
    if "endurance_s" in raw and float(raw["endurance_s"]) > base_end:
        raise ValueError(f"rotation endurance_s {raw['endurance_s']} exceeds the mission endurance {base_end} s")
    merged = {"endurance_s": base_end,
              "reserve_fraction": float(getattr(sweep, "endurance_reserve_fraction", 0.25)),
              "landing_reserve_s": float(getattr(sweep, "landing_reserve_sim_s", 60.0)),
              "takeoff_allowance_s": float(getattr(sweep, "takeoff_allowance_sim_s", 30.0)),
              "cruise_mps": float(getattr(sweep, "cruise_mps", 5.0))}
    for k in ("reserve_fraction", "landing_reserve_s"):
        if k in raw and float(raw[k]) < merged[k]:
            raise ValueError(f"rotation {k} {raw[k]} is looser than the search profile's {merged[k]}")
    merged.update(raw)
    return RotationConfig.from_dict(merged)


def max_continuous_slots(cfg: RotationConfig, n_vehicles: int, out_s: float, back_s: float) -> int:
    """How many slots n fresh vehicles can hold continuously to the horizon (replenish none). 0 = not even one."""
    per = sorties_needed_per_slot(cfg, out_s, back_s)
    if cfg.replenish != "none":
        return n_vehicles                         # depends on the recharge schedule: use plan_rotation instead
    return n_vehicles // per if per < 10 ** 6 else 0


def rotation_report(cfg: RotationConfig, plan: RotationPlan) -> Dict[str, Any]:
    """JSON-safe summary for the mission record (search.rotation)."""
    return {"status": "PLANNED_ONLY (no mid-mission launch is actuated yet)",
            "verdict": plan.verdict, "problems": list(plan.problems), "horizon_s": plan.horizon_s,
            "last_site_s": cfg.last_site_s, "replenish": cfg.replenish, "endurance_s": cfg.endurance_s,
            "sortie_usable_s": cfg.sortie_usable_s, "vehicles_available": plan.vehicles_available,
            "vehicles_needed_estimate": plan.vehicles_needed_estimate,
            "coverage": {k: {"role": c.role, "first_on_station_s": c.first_on_station_s,
                             "covered_until_s": round(c.covered_until_s, 1), "gaps": c.gaps, "sorties": c.sorties,
                             "late_window_covered": c.late_window_covered} for k, c in plan.coverage.items()},
            "sorties": [s.__dict__ for s in plan.sorties],
            "withdrawal_conflicts": plan.withdrawal_conflicts}
