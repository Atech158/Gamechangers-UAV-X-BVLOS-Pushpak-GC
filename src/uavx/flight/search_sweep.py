"""
Phase 2G-1: autonomous ROI search profile for the hardened fleet path (single UAV first, fleet-ready).

Pure geometry and configuration; no simulator, MAVLink or asyncio here, so it is unit-testable and simulator-independent.
The orchestrator (`SwarmOrchestrator._run_search_sweep`) flies the plan through the existing command gate, in-flight
safety tick, wall deadline and staggered recovery, exactly like the 2F short hop.

Plan:
  * Search area = `extent` from the profile, else the manifest's public `roi.mission_extent_enu` (xmin, xmax, ymin, ymax).
    Hidden rescue-site positions are never an input.
  * With N vehicles the area is split into N equal east-west strips (fleet order = sorted by pad x, then sysid), one per
    vehicle. Each vehicle sweeps only its own strip at its own altitude layer, so vertical layer separation (validated by
    AltitudePlan) still holds when transits cross another strip.
  * Lanes run north-south. Lane spacing comes from the camera ground footprint at the vehicle's layer altitude:
    the SHORTER footprint side (orientation-independent, because the nadir camera's image axes relative to the heading
    are not assumed) times (1 - overlap). Camera model: UAVSim gimbal camera, 640 x 480, 2.0 rad horizontal FOV
    (perception/camera_pipeline.py, manual section 5.2).
  * The sweep starts at the strip's corner nearest to the vehicle's pad and alternates direction (boustrophedon).
  * Every waypoint must lie inside the geofence (x/y) with `geofence_margin_m`, otherwise the plan is rejected before
    any movement.

Phase 2G-2, dynamic targets (rescue sites can appear up to t = 1800 s, after a lane was already searched):
  * `CoverageTracker` records, per lane of a vehicle's strip, the SIMULATED time it was last flown end to end.
  * After the first full pass, `plan_revisit` picks lanes whose last visit is at least `min_revisit_interval_sim_s` old
    (no pointless repeats), oldest first, and keeps a lane only if the whole round plus the return to the pad still fits
    BOTH the remaining search budget and the endurance less its reserve and a landing reserve. The chosen lanes are flown
    nearest-first, entering each at its nearer end. Only lanes of the vehicle's own, already geofence-validated strip are
    used, at its own layer, so geofence and altitude separation are preserved by construction.
  * Deterministic: ties break on lane index; no clocks or randomness inside. Lanes carry a stable `lane_id`
    (strip index, lane index) so a future allocator can move lanes between vehicles.
  * Hidden target positions are never an input; a re-seen marker is not re-reported (camera_pipeline keeps detected ids).
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

logger = logging.getLogger(__name__)

XY = Tuple[float, float]
# Phase 2H-5: (lane x, y0, y1, layer altitude) -> stalest confirmed observation of that lane (sim s), None = never/flagged
LaneLastSeen = Callable[[float, float, float, float], Optional[float]]
CAMERA_HFOV_RAD = 2.0
CAMERA_ASPECT = 480.0 / 640.0          # height / width


def footprint_m(altitude_m: float, hfov_rad: float = CAMERA_HFOV_RAD, aspect: float = CAMERA_ASPECT) -> Tuple[float, float]:
    """Ground footprint (width, height) in metres of a nadir pinhole camera at `altitude_m` above flat ground."""
    if altitude_m <= 0:
        raise ValueError("altitude must be positive")
    half_w = math.tan(hfov_rad / 2.0)
    return 2.0 * altitude_m * half_w, 2.0 * altitude_m * half_w * aspect


@dataclass
class SearchSweep:
    """Configuration of the sweep profile. Times are SIMULATED seconds unless the name says wall."""
    overlap: float = 0.2                    # fraction of the footprint shared by neighbouring lanes
    cruise_mps: float = 5.0                 # planning speed only (the autopilot speed limit is set at takeoff)
    max_search_sim_s: float = 900.0         # sweep budget; recovery follows when it is used up
    hold_sim_s: float = 5.0                 # settle at the layer before the first transit
    arrive_tolerance_m: float = 3.0
    min_leg_timeout_wall_s: float = 60.0
    leg_timeout_rtf_floor: float = 0.25     # a leg may take dist / (cruise * this) wall seconds before LEG_TIMEOUT
    wait_timeout_wall_s: float = 300.0
    geofence_margin_m: float = 10.0
    max_lanes: float = 40.0
    extent: Optional[Tuple[float, float, float, float]] = None   # xmin, xmax, ymin, ymax; None -> manifest ROI
    # Shared with ShortHop (same meaning, used by the same orchestrator machinery):
    # Phase 2G-2: revisits after the first full pass (off unless enabled)
    revisit: float = 0.0                    # 1 = plan revisit rounds after the first pass, 0 = end after one pass
    min_revisit_interval_sim_s: float = 120.0
    endurance_sim_s: float = 0.0            # 0 = use safety.battery.uav_max_flight_time_s from the mission config
    endurance_reserve_fraction: float = 0.25
    landing_reserve_sim_s: float = 60.0
    takeoff_allowance_sim_s: float = 30.0   # flight time spent before the search clock starts (climb)
    max_revisit_rounds: float = 20.0
    # Phase 2H-1: communication relays (flight/relay_plan.py). 0 relays = every vehicle searches (2G behaviour)
    relays: float = 0.0                     # vehicles that hover on relay stations instead of searching
    relay_comm_range_m: float = 0.0         # 0 = the mission's comms.max_range_m (the range ReportLink enforces)
    relay_safety_margin: float = 0.9        # stations are planned at range x margin
    deadline_wall_s: float = 2400.0
    safety_tick_wall_s: float = 0.5
    report_carry_timeout_s: float = 120.0
    report_carry_timeout_wall_s: float = 120.0
    recovery_confirm_wall_s: float = 120.0
    # Phase 1.9 campaign fix: 0 (default) = unchanged single-mission behaviour, where a searcher the endurance
    # budget trims to zero lanes still launches and lands with everyone else (a single mission has no next wave
    # to give it a lane later, so this keeps every harness/acceptance invariant about the full requested fleet
    # participating). 1 = a multi-wave campaign may instead drop such a
    # searcher from THIS wave before flight and re-plan without it, so the budget is not spent recovering a
    # vehicle that would fly no search lane; the campaign keeps it eligible for the next wave. Campaign waves
    # with coverage history also enable this behavior without changing the default.
    drop_laneless_searchers: float = 0.0

    @classmethod
    def from_dict(cls, raw: Optional[Mapping[str, Any]]) -> "SearchSweep":
        s = cls()
        for key, value in (raw or {}).items():
            if not hasattr(s, key):
                raise ValueError(f"Unknown search_sweep setting {key!r}")
            if key == "extent":
                if value is not None:
                    ext = tuple(float(v) for v in value)
                    if len(ext) != 4 or not (ext[0] < ext[1] and ext[2] < ext[3]):
                        raise ValueError(f"search_sweep extent must be [xmin, xmax, ymin, ymax], got {value!r}")
                    s.extent = ext
                continue
            setattr(s, key, float(value))
        if not 0.0 <= s.overlap < 0.9:
            raise ValueError("search_sweep overlap must be in [0, 0.9)")
        if min(s.cruise_mps, s.max_search_sim_s, s.arrive_tolerance_m, s.min_leg_timeout_wall_s,
               s.leg_timeout_rtf_floor, s.wait_timeout_wall_s, s.deadline_wall_s, s.safety_tick_wall_s, s.max_lanes,
               s.report_carry_timeout_s, s.report_carry_timeout_wall_s) <= 0:
            raise ValueError("search_sweep speeds, budgets, tolerances, timeouts and max_lanes must be positive")
        if not 0.0 <= s.endurance_reserve_fraction < 1.0 or s.revisit not in (0.0, 1.0):
            raise ValueError("search_sweep endurance_reserve_fraction must be in [0, 1) and revisit 0 or 1")
        if min(s.min_revisit_interval_sim_s, s.endurance_sim_s, s.landing_reserve_sim_s, s.takeoff_allowance_sim_s,
               s.max_revisit_rounds) < 0:
            raise ValueError("search_sweep revisit settings must be non-negative")
        if s.relays < 0 or s.relays != int(s.relays) or s.relay_comm_range_m < 0 or not 0.0 < s.relay_safety_margin <= 1.0:
            raise ValueError("search_sweep relays must be a non-negative integer, relay_comm_range_m >= 0 and "
                             "relay_safety_margin in (0, 1]")
        if s.hold_sim_s < 0 or s.recovery_confirm_wall_s < 0 or s.geofence_margin_m < 0:
            raise ValueError("search_sweep hold, recovery confirmation and geofence margin must be non-negative")
        if s.drop_laneless_searchers not in (0.0, 1.0):
            raise ValueError("search_sweep drop_laneless_searchers must be 0 or 1")
        return s

    # ------------------------------------------------------------------ geometry
    def area(self, manifest_roi: Optional[Mapping[str, Any]]) -> Tuple[float, float, float, float]:
        if self.extent is not None:
            return self.extent
        ext = (manifest_roi or {}).get("mission_extent_enu")
        if not ext or len(ext) != 4:
            raise ValueError("no search area: set search_sweep.extent or provide manifest roi.mission_extent_enu")
        xmin, xmax, ymin, ymax = (float(v) for v in ext)
        if not (xmin < xmax and ymin < ymax):
            raise ValueError(f"manifest roi.mission_extent_enu is degenerate: {ext!r}")
        return xmin, xmax, ymin, ymax

    def lane_spacing_m(self, altitude_m: float) -> float:
        return min(footprint_m(altitude_m)) * (1.0 - self.overlap)

    def fleet_frame_plan(self, fleet, altitude_m, manifest_roi, geofence, hfov_rad, vfov_rad,
                         min_separation_m, position_error_m, uncovered=(), *, allow_predictive_fallback=False):
        """Build a conservative shared-altitude lane/route candidate.

        The caller must arrange an executor and recovery consistent with the
        validated routes before authorizing flight.
        """
        from uavx.flight.fleet_search_plan import make_search_routes
        pads = {v.name: (float(v.pad[0]), float(v.pad[1])) for v in fleet}
        if len(pads) != len(fleet):
            raise ValueError('duplicate vehicle name')
        lanes, routes = make_search_routes(self.area(manifest_roi), pads, altitude_m, hfov_rad,
                                           vfov_rad, self.overlap, min_separation_m,
                                           position_error_m, uncovered, allow_predictive_fallback=allow_predictive_fallback)
        m = self.geofence_margin_m
        for name, route in routes.items():
            if len(lanes[name]) > self.max_lanes:
                if not allow_predictive_fallback:
                    raise ValueError(f'{name}: max_lanes exceeded')
                logger.warning('%s: predicted max_lanes exceeded; keeping nominal plan', name)
            for x, y in route:
                if not (geofence.min_x_m + m <= x <= geofence.max_x_m - m and
                        geofence.min_y_m + m <= y <= geofence.max_y_m - m):
                    if not allow_predictive_fallback:
                        raise ValueError(f'{name}: route outside geofence margin')
                    logger.warning('%s: predicted route outside geofence margin; keeping nominal plan', name)
        return lanes, routes

    @staticmethod
    def strips(area: Tuple[float, float, float, float], n: int) -> List[Tuple[float, float, float, float]]:
        xmin, xmax, ymin, ymax = area
        w = (xmax - xmin) / n
        return [(xmin + i * w, xmin + (i + 1) * w, ymin, ymax) for i in range(n)]

    def lanes(self, strip: Tuple[float, float, float, float], altitude_m: float, pad: XY,
              lane_last_seen: Optional[LaneLastSeen] = None) -> List[XY]:
        """
        Boustrophedon waypoints over one strip, starting at the corner nearest the pad.

        Phase 2H-5: with `lane_last_seen` (the stalest confirmed observation of a lane, None = never observed or
        flagged by an unresolved detection), the SAME lanes are flown in staleness order: never-observed first, then
        oldest, ties in the boustrophedon order. Each lane is entered at the end nearest the current position.
        Coverage of the strip is unchanged; only the order is. Without it, behaviour is exactly as before.
        """
        xmin, xmax, ymin, ymax = strip
        spacing = self.lane_spacing_m(altitude_m)
        width = xmax - xmin
        n = max(1, math.ceil(width / spacing))
        if n > self.max_lanes:
            raise ValueError(f"{n} lanes needed (spacing {spacing:.1f} m over {width:.1f} m) exceeds max_lanes "
                             f"{self.max_lanes:.0f}: raise the layer altitude or narrow the area")
        step = width / n                     # n lanes evenly spread; step <= spacing, so coverage is complete
        xs = [xmin + step * (k + 0.5) for k in range(n)]
        if abs(pad[0] - xmax) < abs(pad[0] - xmin):
            xs.reverse()                     # start on the side nearest the pad
        y_first, y_last = (ymin, ymax) if abs(pad[1] - ymin) <= abs(pad[1] - ymax) else (ymax, ymin)
        pts: List[XY] = []
        if lane_last_seen is not None:
            seen = [lane_last_seen(x, ymin, ymax, altitude_m) for x in xs]
            order = sorted(range(len(xs)), key=lambda k: (-math.inf if seen[k] is None else seen[k], k))
            pos = pad
            for k in order:
                a, b = (xs[k], ymin), (xs[k], ymax)
                entry, exit_ = (a, b) if math.dist(pos, a) <= math.dist(pos, b) else (b, a)
                pts += [entry, exit_]
                pos = exit_
            return pts
        for k, x in enumerate(xs):
            a, b = (y_first, y_last) if k % 2 == 0 else (y_last, y_first)
            pts += [(x, a), (x, b)]
        return pts

    def plan(self, fleet: Sequence[Any], altitude_of: Mapping[str, float], manifest_roi: Optional[Mapping[str, Any]],
             geofence: Any, lane_last_seen: Optional[LaneLastSeen] = None) -> Tuple[Dict[str, Dict[str, Any]], List[str]]:
        """
        Per vehicle: strip, altitude, lane spacing, waypoints, path length and estimated sweep time.
        Returns (plans, problems). Any problem means the sweep must not start.
        """
        problems: List[str] = []
        plans: Dict[str, Dict[str, Any]] = {}
        if not fleet:
            return plans, ["no vehicle to search with"]
        try:
            area = self.area(manifest_roi)
        except ValueError as exc:
            return plans, [str(exc)]
        order = sorted(fleet, key=lambda v: (float(v.pad[0]), int(v.sysid)))
        for strip_index, (v, strip) in enumerate(zip(order, self.strips(area, len(order)))):
            alt = float(altitude_of[v.name])
            try:
                wps = self.lanes(strip, alt, (float(v.pad[0]), float(v.pad[1])), lane_last_seen)
            except ValueError as exc:
                problems.append(f"{v.name}: {exc}")
                continue
            length = 0.0
            prev = (float(v.pad[0]), float(v.pad[1]))
            for p in wps:
                length += math.dist(prev, p)
                prev = p
            m = self.geofence_margin_m
            for (x, y) in wps:
                if not (geofence.min_x_m + m <= x <= geofence.max_x_m - m and geofence.min_y_m + m <= y <= geofence.max_y_m - m):
                    problems.append(f"{v.name}: waypoint ({x:.1f}, {y:.1f}) is outside the geofence less {m:.0f} m")
                    break
            plans[v.name] = {"strip": strip, "strip_index": strip_index, "pad": (float(v.pad[0]), float(v.pad[1])),
                             "altitude_m": alt, "lane_spacing_m": round(self.lane_spacing_m(alt), 2),
                             "footprint_m": tuple(round(f, 2) for f in footprint_m(alt)), "waypoints": wps,
                             "path_m": round(length, 1), "est_sim_s": round(length / self.cruise_mps, 1)}
        return plans, problems

    def leg_timeout_wall_s(self, distance_m: float) -> float:
        return max(self.min_leg_timeout_wall_s, distance_m / (self.cruise_mps * self.leg_timeout_rtf_floor))

    @staticmethod
    def coverage_fraction(waypoints: Sequence[XY], reached: int) -> float:
        """Fraction of LANE length flown, counting a lane only when both of its ends were reached."""
        lanes = len(waypoints) // 2
        if lanes == 0:
            return 0.0
        return min(lanes, reached // 2) / lanes


# ---------------------------------------------------------------------------------------- Phase 2G-2: revisits
@dataclass
class Lane:
    lane_id: Tuple[int, int]                 # (strip index, lane index): stable across reassignment
    a: XY
    b: XY
    last_visit_sim_s: Optional[float] = None
    visits: int = 0

    @property
    def length_m(self) -> float:
        return math.dist(self.a, self.b)


@dataclass
class RevisitPlan:
    route: List[Tuple[Tuple[int, int], XY, XY]]   # (lane_id, entry point, exit point), in flying order
    est_sim_s: float                              # route plus return to the pad
    reason: str                                   # PLANNED, NONE_DUE, INSUFFICIENT_TIME, INSUFFICIENT_ENDURANCE, NO_LANES
    budget_sim_s: float = 0.0
    candidates: int = 0


class CoverageTracker:
    """Last-visit record of one vehicle's lanes (pairs of consecutive sweep waypoints)."""

    def __init__(self, waypoints: Sequence[XY], strip_index: int = 0):
        pts = list(waypoints)
        if len(pts) % 2:
            raise ValueError("sweep waypoints must come in lane pairs")
        self.lanes: List[Lane] = [Lane((strip_index, k), pts[2 * k], pts[2 * k + 1]) for k in range(len(pts) // 2)]

    def mark(self, lane_index: int, sim_s: float) -> None:
        lane = self.lanes[lane_index]
        lane.last_visit_sim_s = float(sim_s)
        lane.visits += 1

    def mark_by_id(self, lane_id: Tuple[int, int], sim_s: float) -> None:
        for k, lane in enumerate(self.lanes):
            if lane.lane_id == lane_id:
                self.mark(k, sim_s)
                return
        raise KeyError(lane_id)

    def all_visited(self) -> bool:
        return bool(self.lanes) and all(l.last_visit_sim_s is not None for l in self.lanes)

    def oldest_age_s(self, now_s: float) -> Optional[float]:
        ages = [now_s - l.last_visit_sim_s for l in self.lanes if l.last_visit_sim_s is not None]
        return max(ages) if ages else None

    @staticmethod
    def _route_cost_s(order: Sequence[Lane], start: XY, pad: XY, cruise: float) -> Tuple[float, List[Tuple[Tuple[int, int], XY, XY]]]:
        pos, dist, legs = start, 0.0, []
        for lane in order:
            entry, exit_ = (lane.a, lane.b) if math.dist(pos, lane.a) <= math.dist(pos, lane.b) else (lane.b, lane.a)
            dist += math.dist(pos, entry) + lane.length_m
            legs.append((lane.lane_id, entry, exit_))
            pos = exit_
        dist += math.dist(pos, pad)
        return dist / cruise, legs

    @staticmethod
    def _nearest_first(lanes: Sequence[Lane], start: XY) -> List[Lane]:
        left, order, pos = list(lanes), [], start
        while left:
            nxt = min(left, key=lambda l: (min(math.dist(pos, l.a), math.dist(pos, l.b)), l.lane_id))
            order.append(nxt)
            left.remove(nxt)
            pos = nxt.b if math.dist(pos, nxt.a) <= math.dist(pos, nxt.b) else nxt.a
        return order

    def plan_revisit(self, cfg: "SearchSweep", now_s: float, position: XY, pad: XY, search_elapsed_s: float,
                     flight_elapsed_s: float, endurance_s: float, *, predictive_warn: bool = False) -> RevisitPlan:
        """
        Choose the next revisit round. Time budget = min(remaining search budget,
        endurance x (1 - reserve) - flight time already used - landing reserve). The round INCLUDING the flight back
        to the pad must fit it. Lanes become candidates only when their last visit is >= min_revisit_interval_sim_s
        old; candidates are taken oldest first and a lane is skipped if adding it would exceed the budget.
        """
        if not self.lanes:
            return RevisitPlan([], 0.0, "NO_LANES")
        time_left = cfg.max_search_sim_s - search_elapsed_s
        endurance_left = endurance_s * (1.0 - cfg.endurance_reserve_fraction) - flight_elapsed_s - cfg.landing_reserve_sim_s
        budget = min(time_left, endurance_left)
        if predictive_warn and endurance_left < time_left:
            logger.warning("Predictive revisit endurance budget %.1f s is advisory", endurance_left)
            budget = time_left
        # A lane never imaged (e.g. flown inside a camera gap, 2G-3) is due at once and comes first.
        due = sorted((l for l in self.lanes if l.last_visit_sim_s is None
                      or now_s - l.last_visit_sim_s >= cfg.min_revisit_interval_sim_s),
                     key=lambda l: (-math.inf if l.last_visit_sim_s is None else l.last_visit_sim_s, l.lane_id))
        if not due:
            return RevisitPlan([], 0.0, "NONE_DUE", budget, 0)
        chosen: List[Lane] = []
        cost, legs = 0.0, []
        for lane in due:
            trial = self._nearest_first(chosen + [lane], position)
            c, l = self._route_cost_s(trial, position, pad, cfg.cruise_mps)
            if c <= budget:
                chosen, cost, legs = chosen + [lane], c, l
        if not chosen:
            reason = "INSUFFICIENT_ENDURANCE" if endurance_left <= time_left else "INSUFFICIENT_TIME"
            return RevisitPlan([], 0.0, reason, budget, len(due))
        return RevisitPlan(legs, round(cost, 1), "PLANNED", round(budget, 1), len(due))
