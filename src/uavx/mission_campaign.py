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
Energy: recharge is permitted by the organizers, but never instant: a vehicle is ready again only after
turnaround_s + recharge_full_s of SIM time from landing. recharge_full_s = 0 means "no recharge" (fly while energy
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

logger = logging.getLogger(__name__)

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
    recharge_full_s: float = 0.0                     # 0: no recharge; > 0: realistic full-charge duration (sim s)
    turnaround_s: float = 120.0                      # landed -> chargeable/ready overhead (sim s)
    max_wait_sim_s: float = 7200.0                   # longest wait for a vehicle to become ready before giving up
    wait_poll_wall_s: float = 5.0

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
        if min(c.endurance_s, c.min_sortie_usable_s) <= 0 or min(c.landing_reserve_s, c.recharge_full_s,
                                                                    c.turnaround_s, c.max_wait_sim_s) < 0:
            problems.append("endurance and minimum sortie must be positive; times non-negative")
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
        return self.recharge_full_s > 0


@dataclass
class CampaignVehicle:
    name: str
    sysid: int
    flown_since_charge_s: float = 0.0
    ready_at_sim_s: float = 0.0
    sorties: int = 0
    retired: Optional[str] = None                   # reason it may not fly again in this campaign


@dataclass
class WaveRequest:
    index: int
    vehicles: List[str]
    known_reported_marker_ids: List[int]
    sim_now_s: float


@dataclass
class WaveResult:
    termination_reason: str
    recovery_status: Optional[str]
    delivered_marker_ids: List[int]                 # GCS holds report + verified evidence
    detected_marker_ids: List[int]                  # any state, this wave
    sim_end_s: Optional[float]                      # lower bound on world sim time at the end of the wave
    flown_s: Dict[str, float]                       # per vehicle airtime this wave (sim s), best estimate
    vehicle_outcomes: Dict[str, str] = field(default_factory=dict)   # non-ACTIVE outcomes (isolated, etc.)


@dataclass
class CampaignState:
    vehicles: Dict[str, CampaignVehicle]
    delivered: List[int] = field(default_factory=list)
    sim_now_s: float = 0.0
    waves: List[Dict[str, Any]] = field(default_factory=list)
    verdict: Optional[str] = None
    detail: str = ""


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
        refresh_charge(cfg, v, state.sim_now_s)
    ready = [v for v in state.vehicles.values() if eligible(cfg, v, state.sim_now_s)]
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
    if not missing and state.sim_now_s >= cfg.last_poi_spawn_s:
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
    if res.sim_end_s is not None:
        state.sim_now_s = max(state.sim_now_s, float(res.sim_end_s))
    for m in res.delivered_marker_ids:
        if int(m) in cfg.marker_ids and int(m) not in state.delivered:
            state.delivered.append(int(m))
    state.delivered.sort()
    # Airtime per vehicle is not recorded by a run; the wave's sim span (end bound - start bound) can only OVER-count it
    # (it includes ground time before take-off), so it is the conservative estimate. Without a span: a full charge.
    span = (float(res.sim_end_s) - float(req.sim_now_s)) if res.sim_end_s is not None else None
    for name in req.vehicles:
        v = state.vehicles[name]
        v.sorties += 1
        if name in res.flown_s:
            flown = max(0.0, float(res.flown_s[name]))
        elif span is not None and span > 0 and req.sim_now_s > 0:
            flown = min(span, cfg.usable_per_charge_s)
        else:
            flown = cfg.usable_per_charge_s                 # unknown -> assume the whole usable charge was used
        v.flown_since_charge_s += flown
        v.ready_at_sim_s = state.sim_now_s + (cfg.turnaround_s + cfg.recharge_full_s if cfg.recharge_enabled
                                              else cfg.turnaround_s)
        outcome = res.vehicle_outcomes.get(name)
        if outcome and outcome != "ACTIVE":
            v.retired = f"wave {req.index}: {outcome}"     # isolated/failed vehicles never fly again here
    state.waves.append({"index": req.index, "vehicles": list(req.vehicles), "known_in": list(req.known_reported_marker_ids),
                        "termination": res.termination_reason, "recovery": res.recovery_status,
                        "delivered": list(res.delivered_marker_ids), "detected": list(res.detected_marker_ids),
                        "sim_end_s": res.sim_end_s, "flown_s": dict(res.flown_s)})
    if res.recovery_status != SAFE_RECOVERY:
        return f"wave {req.index} recovery {res.recovery_status!r}: no further launch (operator per runbook)"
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
    return WaveResult(termination_reason=str(d.get("termination_reason") or "UNKNOWN"),
                      recovery_status=tl.get("recovery_status"), delivered_marker_ids=delivered,
                      detected_marker_ids=detected, sim_end_s=sim_end,
                      flown_s={},          # not recorded per vehicle: apply_wave uses the wave's sim span instead
                      vehicle_outcomes={u: o for u, o in outcomes.items() if o != "ACTIVE"})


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
                 sleep: Callable[[float], Awaitable[Any]] = asyncio.sleep):
        names = [n for n, _ in fleet]
        if len(set(names)) != len(names) or len({s for _, s in fleet}) != len(fleet):
            raise ValueError("campaign fleet names and sysids must be unique")
        self.cfg = cfg
        self.state = CampaignState({n: CampaignVehicle(n, int(s)) for n, s in fleet})
        self.run_wave, self.sim_now, self.record_path, self.sleep = run_wave, sim_now, record_path, sleep

    def record(self) -> Dict[str, Any]:
        s = self.state
        return {"status": "IMPLEMENTED/UNTESTED campaign", "verdict": s.verdict, "detail": s.detail,
                "config": {**asdict(self.cfg), "marker_ids": list(self.cfg.marker_ids)},
                "delivered_marker_ids": list(s.delivered),
                "missing_marker_ids": sorted(set(self.cfg.marker_ids) - set(s.delivered)),
                "sim_now_s": s.sim_now_s, "waves": s.waves,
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
        waited_polls, last = 0, None
        while True:
            now = await self.sim_now()
            if now is not None:
                self.state.sim_now_s = max(self.state.sim_now_s, float(now))
            if self.state.sim_now_s >= t_s:
                return True
            if now is not None and last is not None and now <= last:
                waited_polls += 1
                if waited_polls * self.cfg.wait_poll_wall_s > 120.0:     # sim clock frozen for 2 min of wall time
                    return False
            else:
                waited_polls = 0
            last = now
            await self.sleep(self.cfg.wait_poll_wall_s)

    async def run(self) -> Dict[str, Any]:
        cfg, s = self.cfg, self.state
        index = 0
        while True:
            verdict, why = evaluate(cfg, s)
            if verdict == "WAIT":
                t = next_ready_time(cfg, s)
                logger.info("Campaign waiting for recharge: %s", why)
                if t is None or not await self._wait_until(t):
                    s.verdict, s.detail = "FLEET_EXHAUSTED", f"could not wait for recharge ({why})"
                    break
                continue
            if verdict != "CONTINUE":
                s.verdict, s.detail = verdict, why
                break
            vehicles = choose_wave(cfg, s)
            req = WaveRequest(index, vehicles, list(s.delivered), s.sim_now_s)
            logger.info("Campaign wave %d: %s (known delivered %s, sim >= %.0f s; %s)", index, vehicles, s.delivered,
                        s.sim_now_s, why)
            try:
                res = await self.run_wave(req)
            except Exception as exc:                                    # a crashed wave is a hard stop
                s.waves.append({"index": index, "vehicles": vehicles, "error": repr(exc)})
                s.verdict, s.detail = "STOPPED_UNSAFE", f"wave {index} raised {exc!r}: no further launch"
                break
            stop = apply_wave(cfg, s, req, res)
            self._save()
            if stop is not None:
                s.verdict, s.detail = "STOPPED_UNSAFE" if "recovery" in stop else "STOPPED", stop
                break
            index += 1
        self._save()
        logger.info("Campaign %s: %s; delivered %s", s.verdict, s.detail, s.delivered)
        return self.record()
