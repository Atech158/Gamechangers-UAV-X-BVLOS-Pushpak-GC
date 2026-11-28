"""
Phase 2H-1: communication relay stations for the hardened search sweep (pure geometry; no simulator, MAVLink or asyncio).

Why: the official search area lies 115-295 m from the GCS while the radio range is 50 m (official params.yaml) or 100 m
(brief). A lone searcher therefore holds its reports (store and carry, reporting/link.py) and delivers them late
(2G-3 finding). With two or more vehicles, some can hover as relays so the multi-hop link reaches the searchers.

Model (the same one ReportLink enforces, so a plan judged "connected" here is connected there):
  * A link exists between two nodes when their 3-D distance is <= the radio range. Planning uses
    safe_range = range x safety_margin so that position error and altitude tolerance cannot break a planned link.
  * Relay stations form a chain from the GCS toward the area's centroid, or toward an area edge when the GCS is
    already at the centroid. Station k is placed so that its 3-D distance to the previous chain node is
    exactly safe_range (or less at the target). A chain is valid only if every consecutive
    pair is within safe_range in 3-D; this is asserted, not assumed.
  * Roles: the `relays` vehicles whose pads are nearest the GCS become relays (ties: sysid), the rest search. Searchers
    get the existing SearchSweep strips over the whole area, so coverage is unchanged; relays only extend connectivity.
  * Connectivity analysis samples a searcher's planned path every `step_m` and reports the connected fraction by
    length, the longest disconnected stretch and the worst-case carry delay: the flight time from any disconnected point
    to the next connected point on the remaining path (or to the pad, which is near the GCS, if none). That bound is
    what decides whether the 10 s detection-to-GCS requirement can hold; it is reported, never hidden.

Hidden target positions are never an input. Deterministic: no clocks or randomness.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

XY = Tuple[float, float]
XYZ = Tuple[float, float, float]
Area = Tuple[float, float, float, float]   # xmin, xmax, ymin, ymax


@dataclass(frozen=True)
class RelayStation:
    index: int
    position: XYZ
    distance_to_previous_m: float        # 3-D, to the GCS for index 0


@dataclass
class ConnectivityProfile:
    connected_fraction: float            # by path length
    longest_disconnected_m: float
    worst_carry_s: float                 # worst-case delay before a report made on this path can start moving
    samples: int
    disconnected_samples: int
    never_reconnects: bool = False       # some disconnected stretch only ends at the pad


@dataclass
class RelayPlan:
    safe_range_m: float
    gcs_safe_range_m: float = 0.0        # the (tighter) safe range for the GCS-facing hop; = safe_range_m if unset
    stations: List[RelayStation] = field(default_factory=list)
    relay_of: Dict[str, int] = field(default_factory=dict)        # vehicle name -> station index
    searchers: List[str] = field(default_factory=list)
    problems: List[str] = field(default_factory=list)


def horizontal_reach_m(safe_range_m: float, dz_m: float) -> float:
    """Largest horizontal distance at which two nodes `dz_m` apart vertically are still within safe range."""
    if abs(dz_m) >= safe_range_m:
        return 0.0
    return math.sqrt(safe_range_m ** 2 - dz_m ** 2)


def nearest_point_in_area(p: XY, area: Area) -> XY:
    xmin, xmax, ymin, ymax = area
    return min(max(p[0], xmin), xmax), min(max(p[1], ymin), ymax)


def chain_stations(gcs: XYZ, area: Area, altitudes_m: Sequence[float], safe_range_m: float,
                   gcs_safe_range_m: Optional[float] = None) -> Tuple[List[RelayStation], List[str]]:
    """
    One relay station per entry of `altitudes_m` (chain order; each relay keeps its own altitude layer), from the GCS
    toward the area's centroid, each at most safe_range_m (3-D) from the previous node - except the first hop
    (GCS -> station 0), which is held to `gcs_safe_range_m` instead: the reporting layer (reporting/link.py,
    ReportLinkConfig.gcs_range_m) gates any hop that touches the GCS by the direct-GCS radius, not R_COMM, and a
    station placed within R_COMM but outside that tighter radius would be a planning/execution mismatch, not a
    connected relay. `gcs_safe_range_m=None` keeps the old single-cutoff behaviour (same as safe_range_m), for
    callers that have not configured a separate GCS value.
    Normally the chain stops at the centroid. If the GCS is already there, extend toward the positive edge of the
    longer area axis instead; a central GCS alone need not cover a large search area.
    """
    problems: List[str] = []
    n = len(altitudes_m)
    if n <= 0:
        return [], problems
    if safe_range_m <= 0:
        return [], ["relay safe range must be positive"]
    gcs_safe = safe_range_m if gcs_safe_range_m is None else gcs_safe_range_m
    if gcs_safe <= 0:
        return [], ["relay GCS safe range must be positive"]
    xmin, xmax, ymin, ymax = area
    target = ((xmin + xmax) / 2.0, (ymin + ymax) / 2.0)
    dx, dy = target[0] - gcs[0], target[1] - gcs[1]
    total = math.hypot(dx, dy)
    if total < 1e-6:
        target = (xmax, target[1]) if xmax - xmin >= ymax - ymin else (target[0], ymax)
        dx, dy = target[0] - gcs[0], target[1] - gcs[1]
        total = math.hypot(dx, dy)
        if total < 1e-6:
            return [], ["search area has no extent for relay placement"]
    ux, uy = dx / total, dy / total
    stations: List[RelayStation] = []
    prev: XYZ = gcs
    travelled = 0.0
    for k, altitude_m in enumerate(altitudes_m):
        altitude_m = float(altitude_m)
        limit = gcs_safe if k == 0 else safe_range_m        # hop 0 touches the GCS; later hops are UAV-UAV
        reach = horizontal_reach_m(limit, altitude_m - prev[2])
        if reach <= 0:
            problems.append(f"relay altitude {altitude_m:.1f} m cannot reach the previous node within {limit:.1f} m")
            break
        step = min(reach, total - travelled)
        if step <= 1e-6:
            problems.append(f"relay {k}: chain already reaches the centroid or area target; extra relay not placed")
            break
        travelled += step
        pos = (gcs[0] + ux * travelled, gcs[1] + uy * travelled, altitude_m)
        d = math.dist(prev, pos)
        if d > limit + 1e-6:                 # assert the invariant, do not assume it
            problems.append(f"relay {k}: {d:.1f} m from previous node exceeds safe range {limit:.1f} m")
            break
        stations.append(RelayStation(k, pos, round(d, 2)))
        prev = pos
    return stations, problems


def assign_roles(fleet: Sequence[Any], n_relays: int, gcs: XY) -> Tuple[List[Any], List[Any]]:
    """Relays = the n vehicles whose pads are nearest the GCS (ties: sysid); the rest search, in their original order."""
    ranked = sorted(fleet, key=lambda v: (math.dist((float(v.pad[0]), float(v.pad[1])), gcs), int(v.sysid)))
    relays = ranked[:max(0, n_relays)]
    names = {v.name for v in relays}
    return relays, [v for v in fleet if v.name not in names]


def connected(point: XYZ, gcs: XYZ, stations: Sequence[RelayStation], safe_range_m: float,
             gcs_safe_range_m: Optional[float] = None) -> bool:
    """True if `point` can reach the GCS directly or through the chain (the chain itself is connected by construction).
    A direct link to the GCS is gated by `gcs_safe_range_m` (None = same as safe_range_m); a hop to a relay station
    is a UAV-UAV hop and always uses safe_range_m, matching reporting/link.py's ReportLink."""
    if math.dist(point, gcs) <= (safe_range_m if gcs_safe_range_m is None else gcs_safe_range_m):
        return True
    return any(math.dist(point, s.position) <= safe_range_m for s in stations)


def connectivity_profile(start: XY, waypoints: Sequence[XY], altitude_m: float, gcs: XYZ,
                         stations: Sequence[RelayStation], safe_range_m: float, cruise_mps: float,
                         pad: Optional[XY] = None, step_m: float = 5.0,
                         gcs_safe_range_m: Optional[float] = None) -> ConnectivityProfile:
    """Sample the path start -> waypoints (-> pad) every step_m and measure connectivity along it."""
    if cruise_mps <= 0 or step_m <= 0:
        raise ValueError("cruise_mps and step_m must be positive")
    pts = [start] + list(waypoints) + ([pad] if pad is not None else [])
    samples: List[Tuple[float, bool]] = []            # (distance along path, connected)
    along = 0.0
    for a, b in zip(pts, pts[1:]):
        seg = math.dist(a, b)
        n = max(1, int(math.ceil(seg / step_m)))
        for i in range(n):
            t = i / n
            p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, altitude_m)
            samples.append((along + seg * t, connected(p, gcs, stations, safe_range_m, gcs_safe_range_m)))
        along += seg
    end = (pts[-1][0], pts[-1][1], altitude_m)
    samples.append((along, connected(end, gcs, stations, safe_range_m, gcs_safe_range_m)))
    if along <= 0:
        ok = samples[-1][1]
        return ConnectivityProfile(1.0 if ok else 0.0, 0.0, 0.0 if ok else math.inf, len(samples), 0 if ok else 1, not ok)
    conn_len = longest = run = 0.0
    for (d0, c0), (d1, _) in zip(samples, samples[1:]):
        if c0:
            conn_len += d1 - d0
            run = 0.0
        else:
            run += d1 - d0
            longest = max(longest, run)
    # Worst carry: from each disconnected sample, path distance to the next connected sample.
    worst, never, next_conn = 0.0, False, None
    for d, c in reversed(samples):
        if c:
            next_conn = d
        else:
            if next_conn is None:
                never = True
                worst = math.inf
            elif worst != math.inf:
                worst = max(worst, (next_conn - d) / cruise_mps)
    disc = sum(1 for _, c in samples if not c)
    return ConnectivityProfile(round(conn_len / along, 4), round(longest, 1), worst if worst == math.inf else round(worst, 1),
                               len(samples), disc, never)


def plan_relays(fleet: Sequence[Any], n_relays: int, gcs: XYZ, area: Area, altitude_of: Dict[str, float],
                comm_range_m: float, safety_margin: float, geofence: Any, geofence_margin_m: float,
                gcs_comm_range_m: Optional[float] = None) -> RelayPlan:
    """Roles, stations and checks. Any entry in `problems` means the relay plan must not be flown.
    `gcs_comm_range_m` (raw, like comm_range_m) is the direct-GCS radius (mission.gcs.comm_range_m) that the
    reporting layer enforces on any hop touching the GCS; it gates only the first station (nearest the GCS).
    None keeps the old single-cutoff behaviour, for callers that have not configured it separately."""
    safe = comm_range_m * safety_margin
    gcs_safe = safe if gcs_comm_range_m is None else gcs_comm_range_m * safety_margin
    plan = RelayPlan(safe_range_m=round(safe, 2), gcs_safe_range_m=round(gcs_safe, 2))
    if n_relays <= 0:
        plan.searchers = [v.name for v in fleet]
        return plan
    if not 0.0 < safety_margin <= 1.0:
        plan.problems.append("relay safety margin must be in (0, 1]")
        return plan
    if n_relays >= len(fleet):
        plan.problems.append(f"{n_relays} relay(s) need at least {n_relays + 1} vehicles; fleet has {len(fleet)}")
        return plan
    relays, searchers = assign_roles(fleet, n_relays, (gcs[0], gcs[1]))
    plan.searchers = [v.name for v in searchers]
    stations, problems = chain_stations(gcs, area, [float(altitude_of[v.name]) for v in relays], safe, gcs_safe)
    plan.problems += problems
    m = geofence_margin_m
    for v, st in zip(relays, stations):
        x, y, _ = st.position
        if not (geofence.min_x_m + m <= x <= geofence.max_x_m - m and geofence.min_y_m + m <= y <= geofence.max_y_m - m):
            plan.problems.append(f"{v.name}: station ({x:.1f}, {y:.1f}) is outside the geofence less {m:.0f} m")
        plan.relay_of[v.name] = st.index
    if len(stations) < n_relays and not plan.problems:
        plan.problems.append(f"only {len(stations)} of {n_relays} relay stations could be placed")
    plan.stations = stations
    return plan


def _finite(d: Dict[str, Any]) -> Dict[str, Any]:
    """JSON-safe copy: an unbounded carry (inf) becomes None; `never_reconnects` keeps the meaning."""
    return {k: (None if isinstance(v, float) and math.isinf(v) else v) for k, v in d.items()}


def plan_search_with_relays(sweep: Any, fleet: Sequence[Any], altitude_of: Dict[str, float], roi: Any, geofence: Any,
                            gcs: XYZ, comm_range_m: float, endurance_sim_s: float, lane_last_seen: Any = None, *,
                            enforce_plan_budget: bool = True, gcs_comm_range_m: Optional[float] = None
                            ) -> Tuple[Dict[str, Dict[str, Any]], Optional[RelayPlan], List[str], Dict[str, Any]]:
    """
    The whole CHECK-phase plan of a search sweep, with or without relays. Shared by SwarmOrchestrator._run_search_sweep
    and scripts/search_plan_check.py so the pre-flight check plans exactly what the mission flies.

    `gcs_comm_range_m` is the mission's direct-GCS radius (mission.gcs.comm_range_m); callers must pass it rather
    than leave it None (which falls back to comm_range_m, the old single-cutoff behaviour) so the relay nearest the
    GCS is placed within the radius the reporting layer actually enforces on that hop.

    Returns (searcher plans, relay plan or None, problems, connectivity per searcher). Any problem = do not fly.
    With sweep.relays == 0 this is exactly sweep.plan(fleet, ...) and an empty connectivity dict.
    """
    if not sweep.relays:
        plans, problems = sweep.plan(fleet, altitude_of, roi, geofence, lane_last_seen)
        return plans, None, problems, {}
    try:
        area = sweep.area(roi)
    except ValueError as exc:
        return {}, None, [str(exc)], {}
    relay = plan_relays(fleet, int(sweep.relays), gcs, area, altitude_of, comm_range_m, sweep.relay_safety_margin,
                        geofence, sweep.geofence_margin_m, gcs_comm_range_m)
    problems = list(relay.problems)
    searchers = [v for v in fleet if v.name in relay.searchers]
    # A relay hovers for the whole search: its flight must fit the endurance like a searcher's revisits do.
    usable = endurance_sim_s * (1.0 - sweep.endurance_reserve_fraction) - sweep.landing_reserve_sim_s
    for v in fleet:
        idx = relay.relay_of.get(v.name)
        if idx is None or idx >= len(relay.stations):
            continue
        st = relay.stations[idx]
        transit = math.dist((float(v.pad[0]), float(v.pad[1])), st.position[:2]) / sweep.cruise_mps
        need = sweep.takeoff_allowance_sim_s + sweep.hold_sim_s + 2.0 * transit + sweep.max_search_sim_s
        if enforce_plan_budget and need > usable:
            problems.append(f"{v.name}: relay flight needs about {need:.0f} sim-s, more than the usable endurance "
                            f"{usable:.0f} sim-s; lower max_search_sim_s")
    plans, sweep_problems = sweep.plan(searchers, altitude_of, roi, geofence, lane_last_seen)
    problems += sweep_problems
    connectivity: Dict[str, Any] = {}
    if not problems:
        for name, p in plans.items():
            with_r = connectivity_profile(p["pad"], p["waypoints"], p["altitude_m"], gcs, relay.stations,
                                          relay.safe_range_m, sweep.cruise_mps, pad=p["pad"],
                                          gcs_safe_range_m=relay.gcs_safe_range_m)
            without = connectivity_profile(p["pad"], p["waypoints"], p["altitude_m"], gcs, [],
                                           relay.safe_range_m, sweep.cruise_mps, pad=p["pad"],
                                           gcs_safe_range_m=relay.gcs_safe_range_m)
            connectivity[name] = {"with_relays": _finite(with_r.__dict__), "without_relays": _finite(without.__dict__)}
    return plans, relay, problems, connectivity


def relay_summary(relay: RelayPlan, connectivity: Dict[str, Any]) -> Dict[str, Any]:
    """The `search.relay` block of the mission summary (JSON-safe)."""
    return {"safe_range_m": relay.safe_range_m, "gcs_safe_range_m": relay.gcs_safe_range_m, "searchers": list(relay.searchers),
            "stations": {u: {"index": i, "position": [round(c, 1) for c in relay.stations[i].position],
                             "distance_to_previous_m": relay.stations[i].distance_to_previous_m}
                         for u, i in relay.relay_of.items() if i < len(relay.stations)},
            "connectivity": connectivity, "legs": {}}
