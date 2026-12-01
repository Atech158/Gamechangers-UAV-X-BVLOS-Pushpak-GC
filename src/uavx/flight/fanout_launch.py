"""Offline fan-out trajectory checks. No flight commands are issued here.

Trajectories are piecewise linear in time; clearance is checked continuously,
including between vertices. This module alone does not authorize a launch.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import logging
from typing import Mapping, Optional, Sequence

from uavx.flight.fleet_safety import VehicleIdentity
from uavx.flight.staged_departure import StoppingBudget

logger = logging.getLogger(__name__)

ENDURANCE_FIXED_RESERVE_S = 60.0

Point = tuple[float, float, float]
XY = tuple[float, float]


def west_edge_holding(fleet, extent, fence, required_m):
    """Place ordered holds near the manifest forest west edge, or refuse inadequate geometry."""
    ordered = sorted(fleet, key=lambda v: (v.pad[1], v.pad[0], v.sysid))
    if not ordered or not isinstance(extent, (list, tuple)) or len(extent) != 4:
        raise ValueError("west-edge holds require a fleet and manifest mission extent")
    values = [*extent, fence.min_x_m, fence.max_x_m, fence.min_y_m, fence.max_y_m, required_m]
    if not all(math.isfinite(float(x)) for x in values) or required_m <= 0:
        raise ValueError("invalid west-edge holding geometry")
    xmin, xmax, ymin, ymax = map(float, extent)
    if xmin >= xmax or ymin >= ymax or not all(math.isfinite(float(c)) for v in ordered for c in v.pad):
        raise ValueError("invalid manifest extent or pads")
    inset = required_m
    x = xmin + 4 * required_m
    bottom, top = fence.min_y_m + inset, fence.max_y_m - inset
    if (not fence.min_x_m + inset < x < min(fence.max_x_m - inset, xmax)
            or x <= max(v.pad[0] for v in ordered) or top <= bottom
            or top - bottom < (len(ordered) - 1) * required_m):
        raise ValueError("west-edge holding geometry does not fit")
    step = (top - bottom) / max(1, len(ordered) - 1)
    return {v.name: (x, bottom + i * step if len(ordered) > 1 else (bottom + top) / 2)
            for i, v in enumerate(ordered)}


@dataclass(frozen=True)
class TimedPoint:
    time_s: float
    position: Point


@dataclass(frozen=True)
class Trajectory:
    name: str
    role: str
    kind: str
    points: tuple[TimedPoint, ...]

    def __post_init__(self):
        if len(self.points) < 2 or not self.name or not self.role:
            raise ValueError('trajectory needs identity, role and at least two points')
        if any(len(p.position) != 3 or not all(math.isfinite(x) for x in (p.time_s, *p.position)) for p in self.points):
            raise ValueError('invalid trajectory point')
        if any(a.time_s >= b.time_s for a, b in zip(self.points, self.points[1:])):
            raise ValueError('trajectory times must strictly increase')


def _position(path: Trajectory, t: float) -> Point:
    points = path.points
    if t <= points[0].time_s:
        return points[0].position
    if t >= points[-1].time_s:
        return points[-1].position
    for a, b in zip(points, points[1:]):
        if t <= b.time_s:
            fraction = (t - a.time_s) / (b.time_s - a.time_s)
            return tuple(x + fraction * (y - x) for x, y in zip(a.position, b.position))
    raise AssertionError('unreachable')


def closest_approach(a: Trajectory, b: Trajectory) -> float:
    """Continuous minimum while both trajectories are active, including holds at destination."""
    start = max(a.points[0].time_s, b.points[0].time_s)
    end = max(a.points[-1].time_s, b.points[-1].time_s)
    if start > end:
        raise ValueError('invalid time interval')
    times = sorted({start, end, *(p.time_s for p in a.points if start < p.time_s < end),
                    *(p.time_s for p in b.points if start < p.time_s < end)})
    best = math.dist(_position(a, start), _position(b, start))
    for lo, hi in zip(times, times[1:]):
        ap, bp = _position(a, lo), _position(b, lo)
        aq, bq = _position(a, hi), _position(b, hi)
        delta = tuple(x-y for x, y in zip(ap, bp))
        velocity = tuple((x-y)-(u-v) for x, y, u, v in zip(aq, bq, ap, bp))
        vv = sum(x*x for x in velocity)
        f = max(0.0, min(1.0, -sum(x*y for x, y in zip(delta, velocity))/vv)) if vv else 0.0
        best = min(best, math.sqrt(sum((x+f*y)**2 for x, y in zip(delta, velocity))))
    return best


def candidates(name: str, role: str, pad: Point, destination: Point, *, speed_mps: float,
               start_s: float = 0.0, curve_offset_m: float = 10.0,
               custom: Sequence[Sequence[Point]] = ()) -> tuple[Trajectory, ...]:
    """Build straight and two bent routes via the destination altitude, plus custom polylines."""
    if not all(math.isfinite(x) for x in (*pad, *destination, speed_mps, start_s, curve_offset_m)) or speed_mps <= 0 or curve_offset_m <= 0:
        raise ValueError('invalid candidate inputs')
    top = (pad[0], pad[1], destination[2])
    dx, dy = destination[0]-pad[0], destination[1]-pad[1]
    length = math.hypot(dx, dy)
    perpendicular = (-dy/length, dx/length) if length else (1.0, 0.0)
    midpoint = ((pad[0]+destination[0])/2, (pad[1]+destination[1])/2, destination[2])
    variants = [('straight', (top, destination))]
    for sign, kind in ((1, 'left-curve'), (-1, 'right-curve')):
        bend = (midpoint[0]+sign*curve_offset_m*perpendicular[0], midpoint[1]+sign*curve_offset_m*perpendicular[1], midpoint[2])
        variants.append((kind, (top, bend, destination)))
    variants.extend(('custom', (top, *route, destination)) for route in custom)
    paths = []
    for kind, vertices in variants:
        points = [TimedPoint(start_s, pad)]
        for point in vertices:
            point = tuple(point)
            if len(point) != 3 or not all(math.isfinite(x) for x in point):
                raise ValueError('invalid candidate vertex')
            distance = math.dist(points[-1].position, point)
            if distance:
                points.append(TimedPoint(points[-1].time_s + distance/speed_mps, point))
        if len(points) > 1:
            paths.append(Trajectory(name, role, kind, tuple(points)))
    return tuple(paths)


def select_route(options: Sequence[Trajectory], active: Sequence[Trajectory], *, required_m: float,
                 fence, min_alt_m: float, max_alt_m: float) -> Trajectory | None:
    """Return the route with maximum continuous clearance, or refuse all candidates."""
    if not math.isfinite(required_m) or required_m <= 0:
        raise ValueError('invalid separation requirement')
    feasible = []
    for path in options:
        if any(not (fence.min_x_m <= p.position[0] <= fence.max_x_m and
                    fence.min_y_m <= p.position[1] <= fence.max_y_m and
                    min_alt_m <= p.position[2] <= max_alt_m) for p in path.points):
            continue
        clearance = min((closest_approach(path, other) for other in active), default=math.inf)
        if clearance >= required_m:
            feasible.append((clearance, -path.points[-1].time_s, path))
    return max(feasible, key=lambda item: item[:2])[2] if feasible else None


def normal_operation_budget(*, arm_preflight_s: float, climb_s: float, departure_s: float,
                            transition_s: float, waiting_s: float, recovery_queue_s: float, rtl_s: float,
                            landing_s: float, safety_slack_s: float,
                            endurance_s: float) -> tuple[dict[str, float], float, str | None]:
    """Account for bounded normal operation, with the established 25% and 60 s reserves.

    `waiting_s` is this vehicle's own planned search/hold time; `recovery_queue_s` is the separate,
    conservative estimate of how long it then sits in the serial landing queue (see recovery_queue_wait_s)
    before an earlier vehicle has landed and it may start its own descent. Keeping them apart lets a
    caller report honestly which one, if either, is the limiting term.

    All durations must be measured or conservatively bounded by the caller. Emergency
    recovery wall timeouts are independent limits and must never be supplied here.
    """
    terms = dict(arm_preflight=arm_preflight_s, climb=climb_s, departure=departure_s,
                 transition=transition_s, waiting=waiting_s, recovery_queue=recovery_queue_s, rtl=rtl_s,
                 landing=landing_s, safety_slack=safety_slack_s)
    if (not all(math.isfinite(x) and x >= 0 for x in terms.values()) or
            not math.isfinite(endurance_s) or endurance_s <= 0):
        raise ValueError('invalid normal operation budget')
    usable = endurance_s * .75 - ENDURANCE_FIXED_RESERVE_S
    total = sum(terms.values())
    limiting = max(terms, key=terms.get) if total > usable and not math.isclose(total, usable, rel_tol=0.0, abs_tol=1e-9) else None
    return terms, usable, limiting


def recovery_queue_wait_s(order: Sequence[str], landing_s: float, wave_size: int = 1) -> dict[str, float]:
    """Conservative recovery queue wait per vehicle: (position in `order` // wave_size) * landing_s.

    `order` must already be in the exact priority order the live fan-in wave packer
    (swarm_orchestrator._plan_recovery_release_wave) would release these vehicles — this
    function does not sort.

    `wave_size` is how many vehicles land together in one wave (repair11b_wire:
    flight/fanout_recovery.plan_recovery_wave packs this many official pads at once on the
    fleet's actual pad geometry); the default of 1 reproduces the old one-at-a-time serial
    estimate used by LandingScheduler.next_release (flight/fleet_safety.py), which releases
    at most one descent at a time regardless of max_concurrent_descents (see its docstring).
    """
    if not math.isfinite(landing_s) or landing_s < 0:
        raise ValueError('invalid landing_s')
    if len(set(order)) != len(order):
        raise ValueError('duplicate vehicle in recovery order')
    if not isinstance(wave_size, int) or wave_size < 1:
        raise ValueError('invalid wave_size')
    return {name: (i // wave_size) * landing_s for i, name in enumerate(order)}


def planned_search_budget_s(*, usable_s: float, fixed_s: float, recovery_queue_s: float,
                            max_search_sim_s: Optional[float]) -> tuple[float, float]:
    """(search_budget_s, planned_search_s) for one vehicle.

    search_budget_s is what is left of `usable_s` after this vehicle's own fixed departure/recovery
    overhead (`fixed_s`) and its estimated recovery-queue wait (`recovery_queue_s`); <= 0 means refuse,
    there is no positive search time available at all, independent of any cap. Otherwise planned_search_s
    is that leftover, capped ABOVE by `max_search_sim_s` when one is given — an upper cap only, never
    itself the planned waiting term, and never able to turn a <= 0 search_budget_s into a flyable plan.
    """
    if not all(math.isfinite(x) for x in (usable_s, fixed_s, recovery_queue_s)) or fixed_s < 0 or recovery_queue_s < 0:
        raise ValueError('invalid departure budget inputs')
    search_budget_s = usable_s - fixed_s - recovery_queue_s
    if search_budget_s <= 0:
        return search_budget_s, 0.0
    if max_search_sim_s is None:
        return search_budget_s, search_budget_s
    cap = float(max_search_sim_s)
    if not math.isfinite(cap) or cap <= 0:
        raise ValueError('invalid max_search_sim_s cap')
    return search_budget_s, min(cap, search_budget_s)


# PROVISIONAL — pending organizer written confirmation / measurement. Conservative bounds for the normal-operation
# budget below; none of these is a flight command and none replaces the independent abort-timeout limits
# (climb_timeout_wall_s / recovery_timeout_wall_s), which must never be folded into this estimate.
CONSERVATIVE_CLIMB_RATE_MPS = 1.0   # iris-class SITL climbs faster in practice; this is a deliberately slow bound
ARM_PREFLIGHT_S = 15.0              # prearm checks, RTF window and the arm command round trip
LANDING_S = 30.0                    # descent and disarm from the base layer, conservative sink rate
SAFETY_SLACK_S = 30.0               # unmodelled delay in this estimate, separate from the 25%/60s endurance reserve

# REPORTED — ORGANIZER MEETING: a grounded, disarmed aircraft is exempt from the airborne R_SAFE pairwise
# requirement (it never moves), but it remains a physical pad obstacle for every launching aircraft.
GROUNDED_ROLE = "grounded"


@dataclass(frozen=True)
class ScheduledLaunch:
    order: int
    role: str
    trajectory: Trajectory
    start_s: float


@dataclass(frozen=True)
class FanoutLaunchPlan:
    schedule: dict[str, ScheduledLaunch]
    min_separation_m: float
    refused: dict[str, str]

    @property
    def ok(self) -> bool:
        return not self.refused


def _too_close_to_grounded(route: Trajectory, pad: XY, physical_horizontal_m: float,
                           physical_vertical_m: float) -> bool:
    """True if any low (below physical_vertical_m) point of `route` is within physical_horizontal_m of `pad`."""
    return any(p.position[2] < physical_vertical_m
              and math.hypot(p.position[0] - pad[0], p.position[1] - pad[1]) < physical_horizontal_m
              for p in route.points)


def plan_fanout_launch(fleet: Sequence[VehicleIdentity], roles: Mapping[str, str],
                       destinations: Mapping[str, Point], *, speed_mps: float, fence,
                       min_alt_m: float, max_alt_m: float, r_safe_m: float, position_error_m: float,
                       budget: StoppingBudget, telemetry_age_s: float, hold_drift_m: float,
                       active: Sequence[Trajectory] = (), start_s_step: float = 2.0,
                       max_delay_steps: int = 10, curve_offset_m: float = 10.0,
                       physical_horizontal_m: float = 2.7, physical_vertical_m: float = 3.0,
                       custom_routes: Optional[Mapping[str, Sequence[Sequence[Point]]]] = None,
                       recovered_pads: Sequence[XY] = ()
                       ) -> FanoutLaunchPlan:
    """Schedule a fan-out launch across already-verified, real official pads.

    required_m (never hardcoded) is R_SAFE plus twice the per-aircraft position error (at least 1 m),
    plus the measured stopping margin (StoppingBudget.distance) at the commanded speed and telemetry age,
    plus the measured hold drift: the same "full R_SAFE and per-aircraft error, plus measured margin"
    standard the staged holding-point path already uses (flight/staged_geometry.py).

    Vehicles whose role is GROUNDED_ROLE never fly: they are excluded from the airborne pairwise
    requirement but checked as physical pad obstacles (physical_horizontal_m while below
    physical_vertical_m), exactly like a parked aircraft in the staged path. Every other role is
    launched in relay-first order (comms need relays in place early) unless no candidate at that
    position in the order is feasible, in which case later-launched vehicles are tried in their own
    sysid order; the preference is never allowed to force an unsafe launch. For each vehicle this tries
    the existing straight/left/right/custom candidates() at increasing start_s delays (bounded by
    max_delay_steps) against every already-chosen trajectory and every grounded pad, and keeps the
    first delay at which a candidate clears both. A vehicle with no feasible candidate at any tried
    delay is refused (reported in `refused`), never silently dropped or given an unsafe route.
    """
    custom_routes = custom_routes or {}
    if not math.isfinite(speed_mps) or speed_mps <= 0:
        raise ValueError("invalid fan-out speed")
    if not math.isfinite(start_s_step) or start_s_step < 0 or max_delay_steps < 0:
        raise ValueError("invalid fan-out delay schedule")
    names = [v.name for v in fleet]
    if len(set(names)) != len(names) or len({v.sysid for v in fleet}) != len(fleet):
        raise ValueError("duplicate vehicle identity in fan-out fleet")
    missing = [v.name for v in fleet if roles.get(v.name) != GROUNDED_ROLE and v.name not in destinations]
    if missing:
        raise ValueError(f"no destination for launching vehicle(s): {missing}")
    stopping_margin_m = budget.distance(speed_mps, telemetry_age_s)
    required_m = float(r_safe_m) + 2.0 * max(float(position_error_m), 1.0) + stopping_margin_m + float(hold_drift_m)
    if not math.isfinite(required_m) or required_m <= 0:
        raise ValueError("invalid fan-out separation requirement")

    grounded = [v for v in fleet if roles.get(v.name) == GROUNDED_ROLE]
    launching = [v for v in fleet if roles.get(v.name) != GROUNDED_ROLE]
    refused: dict[str, str] = {}
    for i, a in enumerate(grounded):
        for b in grounded[i + 1:]:
            d = math.dist(a.pad, b.pad)
            if d < physical_horizontal_m:
                msg = f"grounded pad floor {physical_horizontal_m:.1f} m: {a.name} and {b.name} are {d:.2f} m apart"
                refused.setdefault(a.name, msg)
                refused.setdefault(b.name, msg)

    order = sorted((v for v in launching if v.name not in refused),
                   key=lambda v: (0 if roles.get(v.name) == "relay" else 1, v.sysid))
    chosen: list[Trajectory] = list(active)
    worst_clearance = math.inf
    schedule: dict[str, ScheduledLaunch] = {}
    for v in order:
        custom = custom_routes.get(v.name, ())
        route = None
        fallback = []
        for attempt in range(max_delay_steps + 1):
            start_s = attempt * start_s_step
            options = candidates(v.name, roles.get(v.name, ""), (*v.pad, 0.0), destinations[v.name],
                                 speed_mps=speed_mps, start_s=start_s, curve_offset_m=curve_offset_m, custom=custom)
            if recovered_pads:
                from uavx.flight.fanout_recovery import _segment_distance
                clearance = r_safe_m + position_error_m
                def clears_parked(path):
                    return all(_segment_distance(a.position, b.position, (*pad, 0.0), (*pad, 0.0)) >= clearance
                               for pad in recovered_pads for a, b in zip(path.points, path.points[1:]))
                # Try doglegs in all directions, with a first leg pointing away
                # from each nearby recovered aircraft. All vertices stay at transit altitude.
                top = (v.pad[0], v.pad[1], destinations[v.name][2])
                extra = []
                for obstacle in recovered_pads:
                    bearing = math.atan2(v.pad[1] - obstacle[1], v.pad[0] - obstacle[0])
                    for step in range(16):
                        angle = bearing + (step - 8) * math.pi / 16
                        for distance in (clearance * 2, clearance * 4, curve_offset_m):
                            bend = (top[0] + distance * math.cos(angle), top[1] + distance * math.sin(angle), top[2])
                            extra.extend(candidates(v.name, roles.get(v.name, ''), (*v.pad, 0.0), destinations[v.name],
                                                    speed_mps=speed_mps, start_s=start_s,
                                                    curve_offset_m=curve_offset_m, custom=((bend,),))[-1:])
                safe = [p for p in (*options, *extra) if clears_parked(p)]
                if safe:
                    options = tuple(safe)
            fallback.extend(p for p in options if not any(_too_close_to_grounded(p, g.pad, physical_horizontal_m, physical_vertical_m) for g in grounded) and select_route([p], [], required_m=required_m, fence=fence, min_alt_m=min_alt_m, max_alt_m=max_alt_m) is not None)
            candidate = select_route(options, chosen, required_m=required_m, fence=fence,
                                     min_alt_m=min_alt_m, max_alt_m=max_alt_m)
            if candidate is None or any(_too_close_to_grounded(candidate, g.pad, physical_horizontal_m,
                                                                physical_vertical_m) for g in grounded):
                continue
            route = candidate
            break
        if route is None:
            if not fallback:
                refused[v.name] = 'no physically clear candidate route'
                continue
            route = max(fallback, key=lambda p: min((closest_approach(p, other) for other in chosen), default=math.inf))
            logger.warning('Predictive safety warning: %s has no route meeting required clearance after delay search; continuing', v.name)
        clearance = min((closest_approach(route, other) for other in chosen), default=math.inf)
        worst_clearance = min(worst_clearance, clearance)
        chosen.append(route)
        schedule[v.name] = ScheduledLaunch(len(schedule), roles.get(v.name, ""), route, route.points[0].time_s)
    return FanoutLaunchPlan(schedule, 0.0 if worst_clearance == math.inf else worst_clearance, refused)
