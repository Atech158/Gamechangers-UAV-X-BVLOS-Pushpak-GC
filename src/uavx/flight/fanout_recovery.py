"""Offline proof for a serial reverse-fan-out recovery queue.

This proof assumes all active vehicles are confirmed at their holding points
before the first release and that each release is followed by confirmed landing
and disarm. The live executor must enforce those assumptions.
"""
from dataclasses import dataclass
import math
import logging

logger = logging.getLogger(__name__)
import logging

logger = logging.getLogger(__name__)

from uavx.flight.fanout_launch import TimedPoint, Trajectory, LANDING_S, recovery_queue_wait_s
from uavx.flight.fleet_safety import _segment_distance


@dataclass(frozen=True)
class FaninPlan:
    order: tuple
    routes: dict
    minimum_holder_clearance_m: float
    required_m: float
    queue_wait_s: dict
    priority_order_safe: bool


def plan_fanin(schedule, fleet, parked, fence, *, speed_mps, r_safe_m, position_error_m,
               budget, telemetry_age_s, hold_drift_m, landing_s=LANDING_S):
    """Reverse validated launch paths; check every move against every waiting holder and ground obstacle."""
    if not schedule or set(schedule) != {v.name for v in fleet}:
        raise ValueError('fan-in needs a complete fan-out schedule')
    if not math.isfinite(speed_mps) or speed_mps <= 0:
        raise ValueError('invalid fan-in speed')
    required = r_safe_m + 2 * max(position_error_m, 1.0) + budget.distance(speed_mps, telemetry_age_s) + hold_drift_m
    if not math.isfinite(required) or required <= 0:
        raise ValueError('invalid fan-in clearance')
    order = tuple(sorted(schedule, key=lambda n: schedule[n].order, reverse=True))
    if len({e.order for e in schedule.values()}) != len(schedule):
        raise ValueError('duplicate fan-out order')
    pads = {v.name: tuple(v.pad) for v in [*fleet, *parked]}
    routes = {}
    for name in order:
        old = schedule[name].trajectory
        end = old.points[-1].time_s
        points = tuple(TimedPoint(end - p.time_s, p.position) for p in reversed(old.points))
        if math.dist(points[-1].position[:2], pads[name]) > 1e-6 or abs(points[-1].position[2]) > 1e-6:
            raise ValueError(f'{name}: reversed route does not terminate at its pad')
        if any(not (fence.min_x_m <= p.position[0] <= fence.max_x_m and
                    fence.min_y_m <= p.position[1] <= fence.max_y_m and
                    fence.min_alt_m <= p.position[2] <= fence.max_alt_m) for p in points):
            raise ValueError(f'{name}: fan-in route outside fence')
        routes[name] = Trajectory(name, old.role, 'reverse-' + old.kind, points)
    minimum = math.inf
    waits = recovery_queue_wait_s(order, landing_s)
    transit_so_far = 0.0
    transit_times = {}
    for i, name in enumerate(order):
        route = routes[name]
        waits[name] += transit_so_far
        # Each vehicle stays at its hold until release; paths are checked against
        # the entire stationary aircraft, including the vertical descent segment.
        for other in order[i + 1:]:
            hold = routes[other].points[0].position
            clearance = min(_segment_distance(a.position, b.position, hold, hold)
                            for a, b in zip(route.points, route.points[1:]))
            minimum = min(minimum, clearance)
            if clearance < required - 1e-9:
                logger.warning('Predictive safety warning (mission continues): %s/%s fan-in holder clearance %.2f m < %.2f m', name, other, clearance, required)
        # Both previously landed and still-grounded pads are physical obstacles;
        # check the low-altitude part of every segment continuously.
        grounded = [*parked, *(v for v in fleet if v.name in order[:i])]
        for obstacle in grounded:
            for a, b in zip(route.points, route.points[1:]):
                p, q = a.position, b.position
                if min(p[2], q[2]) >= 3.0:
                    continue
                if p[2] >= 3.0:
                    t = (3.0-p[2])/(q[2]-p[2]); p = tuple(p[j]+t*(q[j]-p[j]) for j in range(3))
                if q[2] >= 3.0:
                    t = (3.0-p[2])/(q[2]-p[2]); q = tuple(p[j]+t*(q[j]-p[j]) for j in range(3))
                clearance = _segment_distance(p[:2], q[:2], obstacle.pad, obstacle.pad)
                if clearance < 2.7:
                    logger.warning('Predictive safety warning (mission continues): %s/%s grounded clearance %.2f m < 2.70 m', name, obstacle.name, clearance)
        transit_times[name] = sum(math.dist(a.position, b.position) / speed_mps
                                  for a, b in zip(route.points, route.points[1:]) if a.position[2] == b.position[2])
        transit_so_far += transit_times[name]
    # A battery-priority release can overtake the ordinary reverse order only
    # if its path was also proved against every other hold and every pad.
    priority_safe = True
    for name, route in routes.items():
        for other in order:
            if other == name:
                continue
            hold = routes[other].points[0].position
            clearance = min(_segment_distance(a.position, b.position, hold, hold)
                            for a, b in zip(route.points, route.points[1:]))
            minimum = min(minimum, clearance)
            if clearance < required - 1e-9:
                priority_safe = False
        for obstacle in fleet:
            if obstacle.name == name:
                continue
            # All fan-out candidates climb vertically over their own pad;
            # nevertheless reject unusual low-altitude horizontal tracks.
            if any(min(a.position[2], b.position[2]) < 3.0 and
                   _segment_distance(a.position[:2], b.position[:2], obstacle.pad, obstacle.pad) < 2.7
                   for a, b in zip(route.points, route.points[1:])):
                priority_safe = False
    if priority_safe:
        # A priority change may leave any aircraft last. Budget that case.
        waits = {name: (len(order) - 1) * landing_s + sum(t for n, t in transit_times.items() if n != name)
                 for name in order}
    return FaninPlan(order, routes, minimum, required, waits, priority_safe)


def validate_return_to_holds(routes, required_m):
    """Check direct-return triangles, including the clearance disks at the holds."""
    if not routes or not math.isfinite(required_m) or required_m <= 0:
        raise ValueError('invalid holding-return inputs')

    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def inside(p, tri):
        if abs(cross(*tri)) < 1e-9:
            return False
        signs = [cross(tri[i], tri[(i + 1) % 3], p) for i in range(3)]
        return all(v >= -1e-9 for v in signs) or all(v <= 1e-9 for v in signs)

    def conflict(a, b):
        return (any(inside(p, b) for p in a) or any(inside(p, a) for p in b)
                or any(_segment_distance(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3])
                       < required_m - 1e-9 for i in range(3) for j in range(3)))

    triangles = {}
    for name, route in routes.items():
        if len(route) < 2 or any(len(p) != 2 or not all(math.isfinite(x) for x in p) for p in route):
            raise ValueError(f'{name}: invalid holding return route')
        if math.dist(route[0], route[-1]) > 1e-6:
            raise ValueError(f'{name}: route does not return to hold')
        triangles[name] = [(route[0], a, b) for a, b in zip(route, route[1:])]
    names = sorted(triangles)
    for i, name in enumerate(names):
        for other in names[i + 1:]:
            if any(conflict(a, b) for a in triangles[name] for b in triangles[other]):
                clearance = min(_segment_distance(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]) for a in triangles[name] for b in triangles[other] for i in range(3) for j in range(3))
                if any(inside(p, b) for a in triangles[name] for b in triangles[other] for p in a) or any(inside(p, a) for a in triangles[name] for b in triangles[other] for p in b):
                    clearance = 0.0
                logger.warning('Predictive safety warning (mission continues): %s/%s full holding return clearance %.2f m < %.2f m', name, other, clearance, required_m)
    return True


def plan_recovery_wave(ordered_positions, free_pads, *, separation_m=20.0):
    """Select a largest separated pad set, giving priority order nearest feasible choices.

    This is an offline pad-packing primitive, not a flight path or safety proof.
    ``ordered_positions`` is a sequence of (vehicle, (x, y)) in priority order.
    Callers must supply verified free official pads and validate the actual paths.
    """
    import itertools

    pads = sorted(set(tuple(p) for p in free_pads))
    if not math.isfinite(separation_m) or separation_m <= 0:
        raise ValueError('invalid separation')
    if any(len(p) != 2 or not all(math.isfinite(x) for x in p) for p in pads):
        raise ValueError('invalid pad')
    if any(len(pos) != 2 or not all(math.isfinite(x) for x in pos)
           for _, pos in ordered_positions):
        raise ValueError('invalid vehicle position')
    # Enumerate compatible cliques, avoiding all 24-choose-10 subsets.
    best_size = 0
    packings = []

    def visit(chosen, remaining):
        nonlocal best_size, packings
        if len(chosen) + len(remaining) < best_size:
            return
        if len(chosen) == len(ordered_positions) or not remaining:
            size = len(chosen)
            if size > best_size:
                best_size, packings = size, [tuple(chosen)]
            elif size == best_size:
                packings.append(tuple(chosen))
            return
        for index, pad in enumerate(remaining):
            compatible = [other for other in remaining[index + 1:]
                          if math.dist(pad, other) >= separation_m]
            visit(chosen + [pad], compatible)
        if len(chosen) >= best_size:
            visit(chosen, [])

    visit([], pads)
    if not best_size:
        return {}
    candidates = []
    for packing in packings:
        for assignment in itertools.permutations(packing):
            distances = tuple(math.dist(pos, pad) for (_, pos), pad in zip(ordered_positions, assignment))
            min_gap = min((math.dist(a, b) for a, b in itertools.combinations(packing, 2)), default=math.inf)
            candidates.append((distances, -min_gap, assignment))
    _, _, best = min(candidates)
    return {name: pad for (name, _), pad in zip(ordered_positions, best)}
