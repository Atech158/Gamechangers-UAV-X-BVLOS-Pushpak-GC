"""
Phase 2H-4: multi-wave mission campaign. STATUS: IMPLEMENTED / UNTESTED (development-only mode, 2026-11-22).

Why (phase_reports/phase_2H/STEP_2H_4_MISSION_CAMPAIGN_REPORT.md): POIs keep spawning until 30 simulated minutes and
the mission does NOT end there (organizer clarification, user-reported 2026-11-22), but one hardened search run is one
sortie: about 840 s usable airtime with every vehicle launched at t = 0. Nothing would be airborne after about 900 s,
so POIs spawning between about 900 s and 1800 s would never be searched for. A campaign flies the mission as a
sequence of WAVES. Each wave is one complete, existing, safety-gated SwarmOrchestrator run (take-off gate, layers,
sweep, revisits, confirmed recovery); nothing about a single run changes.

Carried between waves:
  * markers the GCS already holds with verified evidence (registry state GCS_CONFIRMED or LATE): passed to the next
    wave as known_reported_marker_ids, so they are never reported twice. A marker only detected, or whose report is
    still being carried, is NOT carried: the next wave may find and report it.
  * per-vehicle energy: flown time since its last full charge, and when it is ready again.
  * a lower bound on world sim time: the largest autopilot time_boot seen (boot offsets only make it smaller), so
    "all POIs have spawned" is never concluded early.

Completion: every expected marker delivered AND world sim time >= last_poi_spawn_s (all POIs exist by then).
Hard stops (no further launch): a wave whose recovery is not CONFIRMED_LANDED_DISARMED; an operator stop; a wave
that raised. Bounded: max_waves, max_campaign_sim_s (a TEAM safety bound: no official end time exists).
Energy: recharge is permitted after confirmed landing/disarm. A vehicle is ready after
turnaround_s + recharge_full_s of SIM time from landing; zero permits immediate recharge (fly while energy
lasts). The runner and the sim-time source are injected, so this module never touches a simulator itself.
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from typing import Any, Awaitable, Callable, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from uavx.coverage_history import CoverageHistory, CoverageHistoryError
from uavx.flight.search_sweep import footprint_m

logger = logging.getLogger(__name__)

RECORD_SCHEMA = 2                              # 2: adds coverage history, unresolved detections (Phase 2H-5)
SAFE_RECOVERY = "CONFIRMED_LANDED_DISARMED"
STOP_TERMINATIONS_PREFIX = ("OPERATOR_",)       # SIGINT/SIGTERM during a wave: the operator wants it over
DELIVERED_STATES = ("GCS_CONFIRMED", "LATE")    # the GCS holds the report AND verified evidence


@dataclass(frozen=True)
class CampaignConfig:
    marker_ids: Tuple[int, ...] = tuple(range(10))   # UAVSim MANUAL §1: ArUco ids 0-9, one per site
    last_poi_spawn_s: float = 1800.0                 # organizer clarification: spawning ends at 30 min
    max_campaign_sim_s: float = 3600.0               # TEAM safety bound; no official end time exists
    max_waves: int = 6
    wave_size: int = 2                               # vehicles per wave (each wave uses the hardened fleet path)
    endurance_s: float = 1200.0                      # pass the mission's value (T_MAX_BATTERY), not this default
    reserve_fraction: float = 0.25
    landing_reserve_s: float = 60.0
    min_sortie_usable_s: float = 300.0               # a vehicle with less usable airtime than this is not launched
    recharge_full_s: float = 0.0                     # full-charge duration in sim seconds; zero is instant
    turnaround_s: float = 120.0                      # landed -> chargeable/ready overhead (sim s)
    max_wait_sim_s: float = 7200.0                   # longest wait for a vehicle to become ready before giving up
    wait_poll_wall_s: float = 5.0
    coverage_cell_m: float = 25.0                    # Phase 2H-5 coverage grid cell
    clock_tolerance_s: float = 5.0                   # allowed backwards jitter of the sim-time lower bound

    @classmethod
    def from_dict(cls, raw: Optional[Mapping[str, Any]]) -> "CampaignConfig":
        c = cls()
        kw: Dict[str, Any] = {}
        for k, v in (raw or {}).items():
            if not hasattr(c, k):
                raise ValueError(f"Unknown campaign setting {k!r}")
            if k == "marker_ids":
                kw[k] = tuple(int(x) for x in v)
            elif k in ("max_waves", "wave_size"):
                kw[k] = int(v)
            else:
                kw[k] = float(v)
        c = replace(c, **kw)
        problems = []
        if not c.marker_ids or len(set(c.marker_ids)) != len(c.marker_ids):
            problems.append("marker_ids must be a non-empty list of distinct ids")
        if c.max_waves < 1 or c.wave_size < 1:
            problems.append("max_waves and wave_size must be at least 1")
        if c.max_campaign_sim_s < c.last_poi_spawn_s:
            problems.append("max_campaign_sim_s must not end the campaign before the last POI can spawn")
        if not 0.0 <= c.reserve_fraction < 1.0:
            problems.append("reserve_fraction must be in [0, 1)")
        if min(c.endurance_s, c.min_sortie_usable_s, c.coverage_cell_m) <= 0 or min(
                c.landing_reserve_s, c.recharge_full_s, c.turnaround_s, c.max_wait_sim_s, c.clock_tolerance_s) < 0:
            problems.append("endurance and minimum sortie must be positive; times non-negative")
        if not math.isfinite(c.wait_poll_wall_s) or c.wait_poll_wall_s <= 0:
            problems.append("wait_poll_wall_s must be finite and positive")
        if c.usable_per_charge_s < c.min_sortie_usable_s:
            problems.append("a full charge does not even give one minimum sortie")
        if problems:
            raise ValueError("; ".join(problems))
        return c

    @property
    def usable_per_charge_s(self) -> float:
        return self.endurance_s * (1.0 - self.reserve_fraction) - self.landing_reserve_s

    @property
    def recharge_enabled(self) -> bool:
        """Recharge is available after confirmed recovery, including with zero delay."""
        return True


@dataclass
class CampaignVehicle:
    name: str
    sysid: int
    flown_since_charge_s: float = 0.0
    ready_at_sim_s: float = 0.0
    sorties: int = 0
    retired: Optional[str] = None                   # reason it may not fly again in this campaign
    launch_heading_deg: Optional[float] = None


@dataclass
class WaveRequest:
    index: int
    vehicles: List[str]
    known_reported_marker_ids: List[int]
    sim_now_s: float
    coverage_history: Optional[Dict[str, Any]] = None    # Phase 2H-5: CoverageHistory.to_dict() for lane ordering
    launch_headings: Dict[str, float] = field(default_factory=dict)
    unverified_candidates: List[Dict[str, Any]] = field(default_factory=list)


@dataclass
class WaveResult:
    termination_reason: str
    recovery_status: Optional[str]
    delivered_marker_ids: List[int]                 # GCS holds report + verified evidence
    detected_marker_ids: List[int]                  # any state, this wave
    sim_end_s: Optional[float]                      # lower bound on world sim time at the end of the wave
    flown_s: Dict[str, float]                       # per vehicle airtime this wave (sim s), best estimate
    vehicle_outcomes: Dict[str, str] = field(default_factory=dict)   # non-ACTIVE outcomes (isolated, etc.)
    observed_lanes: List[Dict[str, Any]] = field(default_factory=list)   # lanes that passed the imaging rule (2H-5)
    unresolved: List[Dict[str, Any]] = field(default_factory=list)       # detected, NOT delivered: id, position, time
    unverified_candidates: List[Dict[str, Any]] = field(default_factory=list)
    # Phase 1.9 campaign fix: requested (in WaveRequest.vehicles) but dropped before flight because no search lane
    # survived the endurance budget without them (see SwarmOrchestrator._plan_fleet_frame_routes). Never armed or
    # launched this wave: apply_wave must not charge them a sortie, flown time, or a turnaround/recharge wait.
    not_launched: List[str] = field(default_factory=list)
    launch_headings: Dict[str, float] = field(default_factory=dict)


@dataclass
class CampaignState:
    vehicles: Dict[str, CampaignVehicle]
    delivered: List[int] = field(default_factory=list)
    sim_now_s: float = 0.0
    waves: List[Dict[str, Any]] = field(default_factory=list)
    verdict: Optional[str] = None
    detail: str = ""
    coverage: Optional[CoverageHistory] = None
    unresolved: Dict[int, Dict[str, Any]] = field(default_factory=dict)  # marker id -> last estimate, never forgotten
    unverified_candidates: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    in_flight: List[str] = field(default_factory=list)  # unconfirmed until the wave returns


# ----------------------------------------------------------------------------------------------- pure decisions
def usable_left_s(cfg: CampaignConfig, v: CampaignVehicle) -> float:
    return max(0.0, cfg.usable_per_charge_s - v.flown_since_charge_s)


def refresh_charge(cfg: CampaignConfig, v: CampaignVehicle, now_s: float) -> None:
    """A vehicle that has waited out turnaround + full recharge since landing is full again (never sooner)."""
    if cfg.recharge_enabled and v.sorties > 0 and v.flown_since_charge_s > 0 and now_s >= v.ready_at_sim_s:
        v.flown_since_charge_s = 0.0


def eligible(cfg: CampaignConfig, v: CampaignVehicle, now_s: float) -> bool:
    return v.retired is None and now_s >= v.ready_at_sim_s and usable_left_s(cfg, v) >= cfg.min_sortie_usable_s


def choose_wave(cfg: CampaignConfig, state: CampaignState) -> List[str]:
    """Up to wave_size eligible vehicles: most usable energy first, then fewest sorties, then sysid."""
    for v in state.vehicles.values():
        if v.name not in state.in_flight:
            refresh_charge(cfg, v, state.sim_now_s)
    ready = [v for v in state.vehicles.values() if v.name not in state.in_flight and eligible(cfg, v, state.sim_now_s)]
    ready.sort(key=lambda v: (-usable_left_s(cfg, v), v.sorties, v.sysid))
    return [v.name for v in ready[:cfg.wave_size]]


def next_ready_time(cfg: CampaignConfig, state: CampaignState) -> Optional[float]:
    """Earliest sim time at which some non-retired vehicle could fly a minimum sortie, or None if never."""
    best = None
    for v in state.vehicles.values():
        if v.retired is not None:
            continue
        if usable_left_s(cfg, v) >= cfg.min_sortie_usable_s:
            t = v.ready_at_sim_s
        elif cfg.recharge_enabled:
            t = v.ready_at_sim_s                     # ready_at already includes turnaround + recharge
        else:
            continue
        best = t if best is None else min(best, t)
    return best


def evaluate(cfg: CampaignConfig, state: CampaignState) -> Tuple[str, str]:
    """CONTINUE | WAIT | COMPLETE | BUDGET_EXHAUSTED | FLEET_EXHAUSTED, with a reason."""
    missing = sorted(set(cfg.marker_ids) - set(state.delivered))
    if state.sim_now_s >= cfg.max_campaign_sim_s:
        return "BUDGET_EXHAUSTED", f"max_campaign_sim_s {cfg.max_campaign_sim_s:.0f} reached; missing {missing}"
    unused = [v.name for v in state.vehicles.values() if v.sorties == 0]
    if not missing and not unused and state.sim_now_s >= cfg.last_poi_spawn_s:
        return "COMPLETE", "every marker delivered and POI spawning is over"
    if len(state.waves) >= cfg.max_waves:
        return "BUDGET_EXHAUSTED", f"max_waves {cfg.max_waves} reached; missing {missing}"
    if state.sim_now_s >= cfg.max_campaign_sim_s:
        return "BUDGET_EXHAUSTED", f"max_campaign_sim_s {cfg.max_campaign_sim_s:.0f} reached; missing {missing}"
    if choose_wave(cfg, state):
        return "CONTINUE", f"missing {missing}" if missing else "waiting for POI spawning to end"
    t = next_ready_time(cfg, state)
    if t is None:
        return "FLEET_EXHAUSTED", f"no vehicle can fly another minimum sortie; missing {missing}"
    if t - state.sim_now_s > cfg.max_wait_sim_s or t >= cfg.max_campaign_sim_s:
        return "FLEET_EXHAUSTED", f"next vehicle ready only at {t:.0f} s; missing {missing}"
    return "WAIT", f"next vehicle ready at {t:.0f} s"


def apply_wave(cfg: CampaignConfig, state: CampaignState, req: WaveRequest, res: WaveResult) -> Optional[str]:
    """Fold a wave into the campaign. Returns a hard-stop reason, or None to go on."""
    before = state.sim_now_s
    clock_problem = None
    if res.sim_end_s is not None:
        if not math.isfinite(float(res.sim_end_s)) or float(res.sim_end_s) < before - cfg.clock_tolerance_s:
            clock_problem = (f"wave {req.index} sim end {res.sim_end_s} is before the campaign's {before:.1f} s "
                             "(simulator restart or clock fault): coverage not merged")
        else:
            state.sim_now_s = max(state.sim_now_s, float(res.sim_end_s))
    for m in res.delivered_marker_ids:
        if int(m) in cfg.marker_ids and int(m) not in state.delivered:
            state.delivered.append(int(m))
    state.delivered.sort()
    # Airtime per vehicle is not recorded by a run; the wave's sim span (end bound - start bound) can only OVER-count it
    # (it includes ground time before take-off), so it is the conservative estimate. Without a span: a full charge.
    span = (float(res.sim_end_s) - float(req.sim_now_s)) if res.sim_end_s is not None else None
    for name in req.vehicles:
        if name in res.not_launched:
            continue   # dropped pre-flight (no search lane survived the budget): untouched, eligible next wave
        v = state.vehicles[name]
        heading = res.launch_headings.get(name)
        if v.launch_heading_deg is None and isinstance(heading, (int, float)) and math.isfinite(heading):
            v.launch_heading_deg = float(heading) % 360.0
        v.sorties += 1
        if name in res.flown_s:
            flown = max(0.0, float(res.flown_s[name]))
        elif span is not None and span > 0 and req.sim_now_s > 0:
            flown = min(span, cfg.usable_per_charge_s)
        else:
            flown = cfg.usable_per_charge_s                 # unknown -> assume the whole usable charge was used
        v.flown_since_charge_s += flown
        v.ready_at_sim_s = state.sim_now_s + cfg.turnaround_s + cfg.recharge_full_s
        if res.recovery_status != SAFE_RECOVERY:
            v.retired = f"wave {req.index}: recovery unconfirmed"
        outcome = res.vehicle_outcomes.get(name)
        if outcome and outcome != "ACTIVE":
            v.retired = f"wave {req.index}: {outcome}"     # isolated/failed vehicles never fly again here
    merged = rejected = 0
    if state.coverage is not None and clock_problem is None:
        hi = state.sim_now_s + cfg.clock_tolerance_s
        lo = before - cfg.clock_tolerance_s
        for lane in res.observed_lanes:
            try:
                t0, t1 = float(lane["t_start_abs"]), float(lane["t_end_abs"])
                ok = (lane.get("uav") in req.vehicles and math.isfinite(t0) and math.isfinite(t1) and t0 <= t1
                      and lo <= t0 and (res.sim_end_s is None or t1 <= hi) and float(lane["alt"]) > 0)
            except (KeyError, TypeError, ValueError):
                ok = False
            if not ok:
                rejected += 1
                continue
            hw = min(footprint_m(float(lane["alt"]))) / 2.0
            # credit with the lane's START time: the conservative (older) end of the observation
            try:
                x0 = float(lane["x"])
                a = (x0, float(lane["y0"]))
                b = (float(lane.get("x1", x0)), float(lane["y1"]))
                if lane.get("coverage_kind") == "MARKER_ONLY":
                    for cell in state.coverage.segment_cells(a, b, hw):
                        state.coverage.unresolved[cell] = max(state.coverage.unresolved.get(cell, 0.0), t0)
                elif state.coverage.credit_segment(a, b, hw, t0):
                    merged += 1
            except (KeyError, TypeError, ValueError, CoverageHistoryError):
                rejected += 1
    for u in res.unresolved:
        try:
            m = int(u["marker_id"])
        except (KeyError, TypeError, ValueError):
            continue
        if m in state.delivered:
            continue
        state.unresolved[m] = {"position": u.get("position"), "last_wave": req.index,
                               "detected_at_s": u.get("detected_at_s")}
        if state.coverage is not None and u.get("position") is not None and clock_problem is None:
            state.coverage.mark_unresolved(tuple(u["position"]), state.sim_now_s)
    for c in res.unverified_candidates:
        try:
            marker, xy = int(c["marker_id"]), c["enu"]
            if marker in cfg.marker_ids and len(xy) == 2 and all(math.isfinite(float(v)) for v in xy):
                state.unverified_candidates[marker] = {"marker_id": marker, "enu": [float(v) for v in xy]}
        except (KeyError, TypeError, ValueError):
            continue
    for m in state.delivered:
        state.unverified_candidates.pop(m, None)
    for m in list(state.unresolved):
        if m in state.delivered:
            del state.unresolved[m]               # delivered later: resolved
    state.waves.append({"index": req.index, "vehicles": list(req.vehicles), "known_in": list(req.known_reported_marker_ids),
                        "coverage_lanes_merged": merged, "coverage_lanes_rejected": rejected,
                        "marker_only_lanes": [dict(l) for l in res.observed_lanes if l.get("coverage_kind") == "MARKER_ONLY"],
                        "termination": res.termination_reason, "recovery": res.recovery_status,
                        "delivered": list(res.delivered_marker_ids), "detected": list(res.detected_marker_ids),
                        "sim_end_s": res.sim_end_s, "flown_s": dict(res.flown_s),
                        "not_launched": list(res.not_launched),
                        "unverified_candidates": list(state.unverified_candidates.values())})
    if res.recovery_status != SAFE_RECOVERY:
        return f"wave {req.index} recovery {res.recovery_status!r}: no further launch (operator per runbook)"
    if clock_problem is not None:
        return "CLOCK_INCONSISTENT: " + clock_problem
    if any(res.termination_reason.startswith(p) for p in STOP_TERMINATIONS_PREFIX):
        return f"wave {req.index} ended by {res.termination_reason}"
    return None


# ----------------------------------------------------------------------------------------------- summary adapter
def wave_result_from_summary(summary: Any, vehicles: Sequence[str]) -> WaveResult:
    """
    Read a SwarmMetricsSummary (or its dict) into a WaveResult. Conservative where data is missing: an unknown
    recovery status is not SAFE (stops the campaign); unknown airtime is treated as a full charge used.
    """
    d = asdict(summary) if hasattr(summary, "__dataclass_fields__") else dict(summary)
    fd = d.get("fleet_diagnostics") or {}
    tl = fd.get("safety_timeline") or {}
    det = d.get("detection_to_gcs") or {}
    targets = ((det.get("targets") or {}).get("targets")) or []
    delivered = sorted({int(t["marker_id"]) for t in targets if t.get("reporting_state") in DELIVERED_STATES})
    detected = sorted({int(t["marker_id"]) for t in targets})
    times = [t for t in (fd.get("autopilot_time_boot_end_s") or {}).values() if isinstance(t, (int, float))]
    world = det.get("clock_now_s")
    candidates = [float(x) for x in times + ([world] if isinstance(world, (int, float)) else [])]
    sim_end = max(candidates) if candidates else None
    outcomes = {u: (rec or {}).get("outcome", "ACTIVE") for u, rec in (fd.get("vehicles") or {}).items()}
    search = fd.get("search") or {}
    observed = [dict(l) for l in (search.get("observed_lanes") or []) if isinstance(l, Mapping)]
    unresolved = [{"marker_id": int(t["marker_id"]), "position": t.get("estimated_enu"),
                   "detected_at_s": t.get("detected_at_s")}
                  for t in targets if t.get("reporting_state") not in DELIVERED_STATES]
    unverified = [{"marker_id": m, "enu": c.get("enu")}
                  for c in ((det.get("candidates") or {}).get("items") or [])
                  if c.get("state") != "VERIFIED" for m in c.get("marker_ids", [])]
    not_launched = [str(u) for u in (fd.get("not_launched") or [])]
    return WaveResult(termination_reason=str(d.get("termination_reason") or "UNKNOWN"),
                      recovery_status=tl.get("recovery_status"), delivered_marker_ids=delivered,
                      detected_marker_ids=detected, sim_end_s=sim_end,
                      flown_s={},          # not recorded per vehicle: apply_wave uses the wave's sim span instead
                      vehicle_outcomes={u: o for u, o in outcomes.items() if o != "ACTIVE"},
                      observed_lanes=observed, unresolved=unresolved, not_launched=not_launched,
                      launch_headings=dict(fd.get("launch_headings") or {}), unverified_candidates=unverified)


# ----------------------------------------------------------------------------------------------- runner
RunWave = Callable[[WaveRequest], Awaitable[WaveResult]]
SimNow = Callable[[], Awaitable[Optional[float]]]


class MissionCampaign:
    """
    Runs waves one after another until COMPLETE, a budget, fleet exhaustion or a hard stop. Never runs two waves at once.
    `run_wave` must fly ONE complete hardened mission with exactly the requested vehicles and the known markers.
    `sim_now` returns a lower bound on world sim time while no wave is flying (used only to wait for recharge).
    The campaign record is written to `record_path` after every wave (resume and audit).
    """

    def __init__(self, cfg: CampaignConfig, fleet: Sequence[Tuple[str, int]], run_wave: RunWave,
                 sim_now: Optional[SimNow] = None, record_path: Optional[Path] = None,
                 sleep: Callable[[float], Awaitable[Any]] = asyncio.sleep,
                 search_extent: Optional[Tuple[float, float, float, float]] = None):
        names = [n for n, _ in fleet]
        if len(set(names)) != len(names) or len({s for _, s in fleet}) != len(fleet):
            raise ValueError("campaign fleet names and sysids must be unique")
        self.cfg = cfg
        self.state = CampaignState({n: CampaignVehicle(n, int(s)) for n, s in fleet})
        self.search_extent = tuple(float(v) for v in search_extent) if search_extent is not None else None
        if self.search_extent is not None:                       # Phase 2H-5: persistent coverage across waves
            self.state.coverage = CoverageHistory(self.search_extent, cfg.coverage_cell_m)
        self.run_wave, self.sim_now, self.record_path, self.sleep = run_wave, sim_now, record_path, sleep

    def record(self) -> Dict[str, Any]:
        s = self.state
        return {"schema": RECORD_SCHEMA, "status": "IMPLEMENTED/UNTESTED campaign", "verdict": s.verdict,
                "detail": s.detail, "search_extent": list(self.search_extent) if self.search_extent else None,
                "coverage": s.coverage.to_dict() if s.coverage is not None else None,
                "coverage_stats": s.coverage.stats(s.sim_now_s) if s.coverage is not None else None,
                "unresolved": {str(k): v for k, v in sorted(s.unresolved.items())},
                "unverified_candidates": list(s.unverified_candidates.values()),
                "config": {**asdict(self.cfg), "marker_ids": list(self.cfg.marker_ids)},
                "delivered_marker_ids": list(s.delivered),
                "missing_marker_ids": sorted(set(self.cfg.marker_ids) - set(s.delivered)),
                "sim_now_s": s.sim_now_s, "waves": s.waves, "in_flight_unconfirmed": list(s.in_flight),
                "vehicles": {n: asdict(v) for n, v in s.vehicles.items()}}

    def _save(self) -> None:
        if self.record_path is not None:
            self.record_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.record_path.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.record(), indent=1, default=str))
            tmp.replace(self.record_path)

    async def _wait_until(self, t_s: float) -> bool:
        """Wait for sim time to reach t_s (recharge). False if no sim clock is available or it stops advancing."""
        if self.sim_now is None:
            return False
        if not math.isfinite(self.cfg.wait_poll_wall_s) or self.cfg.wait_poll_wall_s <= 0:
            return False
        waited_polls = 0
        while True:
            now = await self.sim_now()
            if now is not None:
                try:
                    now = float(now)
                except (TypeError, ValueError, OverflowError):
                    return False
                if not math.isfinite(now):
                    return False
            if now is not None and now > self.state.sim_now_s:
                self.state.sim_now_s = now
                waited_polls = 0
            else:
                waited_polls += 1
                if waited_polls * self.cfg.wait_poll_wall_s > 120.0:     # sim clock frozen for 2 min of wall time
                    return False
            if self.state.sim_now_s >= t_s:
                return True
            await self.sleep(self.cfg.wait_poll_wall_s)

    async def run(self) -> Dict[str, Any]:
        cfg, s = self.cfg, self.state
        index = len(s.waves)                                   # resume continues the wave numbering
        while True:
            verdict, why = evaluate(cfg, s)
            if verdict == "WAIT":
                t = next_ready_time(cfg, s)
                logger.info("Campaign waiting for recharge: %s", why)
                if t is None or not await self._wait_until(t):
                    reason = "no simulation clock supplied" if self.sim_now is None else "simulation clock unavailable or stalled"
                    s.verdict, s.detail = "FLEET_EXHAUSTED", f"could not wait for readiness: {reason} ({why})"
                    break
                continue
            if verdict != "CONTINUE":
                s.verdict, s.detail = verdict, why
                break
            vehicles = choose_wave(cfg, s)
            req = WaveRequest(index, vehicles, list(s.delivered), s.sim_now_s,
                              s.coverage.to_dict() if s.coverage is not None else None,
                              {n: v.launch_heading_deg for n, v in s.vehicles.items() if v.launch_heading_deg is not None},
                              list(s.unverified_candidates.values()))
            logger.info("Campaign wave %d: %s (known delivered %s, sim >= %.0f s; %s)", index, vehicles, s.delivered,
                        s.sim_now_s, why)
            s.in_flight = list(vehicles)
            self._save()  # durable before launching: process death cannot confirm recovery
            try:
                res = await self.run_wave(req)
            except Exception as exc:                                    # a crashed wave is a hard stop
                s.waves.append({"index": index, "vehicles": vehicles, "error": repr(exc)})
                s.verdict, s.detail = "STOPPED_UNSAFE", f"wave {index} raised {exc!r}: no further launch"
                break
            if res.recovery_status == SAFE_RECOVERY:
                s.in_flight = []
            stop = apply_wave(cfg, s, req, res)
            self._save()
            if stop is not None:
                s.verdict = ("STOPPED_INCONSISTENT" if stop.startswith("CLOCK_INCONSISTENT")
                             else "STOPPED_UNSAFE" if "recovery" in stop else "STOPPED")
                s.detail = stop
                break
            index += 1
        self._save()
        logger.info("Campaign %s: %s; delivered %s", s.verdict, s.detail, s.delivered)
        return self.record()


# ----------------------------------------------------------------------------------------------- restart recovery
UNSAFE_VERDICTS = ("STOPPED_UNSAFE", "STOPPED_INCONSISTENT")


def resume_campaign(record_path: Path, cfg: CampaignConfig, fleet: Sequence[Tuple[str, int]], run_wave: RunWave,
                    search_extent: Optional[Tuple[float, float, float, float]] = None,
                    gcs_received_marker_ids: Iterable[int] = (), recovery_confirmed: bool = False,
                    **kw: Any) -> MissionCampaign:
    """
    Rebuild a campaign from its record after an orchestrator/process restart. EXPLICIT only (the runner's --resume):
    nothing resumes flight by itself. Refused (CampaignResumeError) when the record is corrupt, of another schema, ended
    unsafe or inconsistent, its last wave did not recover safely or raised, its fleet differs, its delivered markers are
    unknown, its wave clock runs backwards, or its coverage history fails validation.
    """
    try:
        rec = json.loads(Path(record_path).read_text())
    except (OSError, ValueError) as exc:
        raise CampaignResumeError(f"unreadable campaign record: {exc!r}") from exc
    problems: List[str] = []
    if rec.get("schema") != RECORD_SCHEMA:
        problems.append(f"record schema {rec.get('schema')!r} != {RECORD_SCHEMA}")
    if rec.get("verdict") in UNSAFE_VERDICTS and not (recovery_confirmed and rec.get("verdict") == "STOPPED_UNSAFE" and (rec.get("waves") or [{}])[-1].get("error")):
        problems.append(f"record ended {rec.get('verdict')}: {rec.get('detail')} (operator review required)")
    if rec.get("in_flight_unconfirmed") and not recovery_confirmed:
        problems.append(f"unconfirmed vehicles require recovery: {rec['in_flight_unconfirmed']}")
    waves = rec.get("waves") or []
    if waves and (waves[-1].get("error") or waves[-1].get("recovery") != SAFE_RECOVERY) and not (recovery_confirmed and waves[-1].get("error")):
        problems.append(f"last wave {waves[-1].get('index')} did not recover safely: {waves[-1].get('recovery')!r}")
    ends = [w.get("sim_end_s") for w in waves if isinstance(w.get("sim_end_s"), (int, float))]
    if any(b < a - cfg.clock_tolerance_s for a, b in zip(ends, ends[1:])):
        problems.append("wave sim end times run backwards")
    saved_now = rec.get("sim_now_s")
    if (not isinstance(saved_now, (int, float)) or not math.isfinite(saved_now) or saved_now < 0
            or (ends and saved_now < max(ends) - cfg.clock_tolerance_s)):
        problems.append("campaign clock is invalid or behind a completed wave")
    names = sorted(n for n, _ in fleet)
    if sorted((rec.get("vehicles") or {}).keys()) != names:
        problems.append("record fleet differs from this fleet")
    delivered = list(set(rec.get("delivered_marker_ids") or []) | set(gcs_received_marker_ids))
    if not set(delivered) <= set(cfg.marker_ids):
        problems.append(f"delivered markers {delivered} not in {list(cfg.marker_ids)}")
    extent = tuple(float(v) for v in search_extent) if search_extent is not None else None
    if extent is not None and rec.get("search_extent") and tuple(rec["search_extent"]) != extent:
        problems.append("record search extent differs from this mission's")
    coverage = None
    if rec.get("coverage") is not None:
        try:
            coverage = CoverageHistory.from_dict(rec["coverage"], expect_extent=extent,
                                                 now_upper_bound_s=float(rec.get("sim_now_s") or 0.0))
        except CoverageHistoryError as exc:
            problems.append(f"coverage history invalid: {exc}")
    if problems:
        raise CampaignResumeError("; ".join(problems))
    c = MissionCampaign(cfg, fleet, run_wave, search_extent=extent, record_path=Path(record_path), **kw)
    s = c.state
    s.delivered = sorted(int(m) for m in delivered)
    s.sim_now_s = float(rec.get("sim_now_s") or 0.0)
    s.waves = list(waves)
    if coverage is not None:
        s.coverage = coverage
    s.unresolved = {int(k): v for k, v in (rec.get("unresolved") or {}).items()
                    if int(k) not in s.delivered}
    s.unverified_candidates = {int(c["marker_id"]): c for c in rec.get("unverified_candidates", [])}
    for n, v in (rec.get("vehicles") or {}).items():
        cv = s.vehicles[n]
        cv.flown_since_charge_s = float(v.get("flown_since_charge_s", cfg.usable_per_charge_s))
        cv.ready_at_sim_s = float(v.get("ready_at_sim_s", 0.0))
        cv.sorties = int(v.get("sorties", 0))
        cv.retired = v.get("retired")
        heading = v.get("launch_heading_deg")
        if isinstance(heading, (int, float)) and math.isfinite(heading):
            cv.launch_heading_deg = float(heading) % 360.0
    return c


class CampaignResumeError(ValueError):
    pass
