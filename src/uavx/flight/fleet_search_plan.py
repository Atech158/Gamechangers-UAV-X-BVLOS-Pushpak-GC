"""Conservative geometry for shared-altitude fleet searches.

This is a planning primitive, not a flight authorization. Every pair of complete
tracks is checked for arbitrary holds, including the planned return to the pad.
The executor must still enforce the same routes and live safety gates.
"""
import math

from uavx.flight.fleet_safety import _segment_distance
from uavx.search.frame_coverage import plan_lanes


def validate_routes(routes, min_separation_m, position_error_m):
    """Refuse routes whose swept segments can approach under arbitrary timing."""
    if (not math.isfinite(min_separation_m) or min_separation_m <= 0 or
            not math.isfinite(position_error_m) or position_error_m < 0):
        raise ValueError('invalid separation or position error')
    if not routes:
        raise ValueError('empty fleet')
    tracks = {}
    for name, route in routes.items():
        if not name or len(route) < 2 or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in route):
            raise ValueError('invalid route')
        # A recovery can be requested from any point along a segment. Checking
        # the direct-to-pad segments from endpoints alone does not cover those
        # interior positions, so this primitive only validates planned RTL.
        tracks[name] = list(zip(route, route[1:]))
    need = min_separation_m + 2 * position_error_m
    names = sorted(tracks)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if any(_segment_distance(p, q, r, s) < need - 1e-9
                   for p, q in tracks[a] for r, s in tracks[b]):
                raise ValueError(f'{a}/{b}: routes violate separation {need:g} m')
    return True


def validate_interrupted_returns(routes, min_separation_m, position_error_m):
    """Check direct return from every point on each route against all traffic.

    A return from a segment sweeps the triangle formed by its endpoints and
    the pad. Compare all such triangles, including containment, so the check
    is independent of the order and timing of interrupted returns.
    """
    validate_routes(routes, min_separation_m, position_error_m)
    need = min_separation_m + 2 * position_error_m

    def inside(p, tri):
        def cross(a, b, c):
            return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
        area = cross(*tri)
        if abs(area) < 1e-9:
            return False  # degenerate triangles are covered by edge distances
        signs = [cross(tri[i], tri[(i+1) % 3], p) for i in range(3)]
        return all(v >= -1e-9 for v in signs) or all(v <= 1e-9 for v in signs)

    def conflict(a, b):
        if any(inside(p, b) for p in a) or any(inside(p, a) for p in b):
            return True
        return any(_segment_distance(a[i], a[(i+1) % 3], b[j], b[(j+1) % 3]) < need - 1e-9
                   for i in range(3) for j in range(3))

    names = sorted(routes)
    for i, name in enumerate(names):
        a = routes[name]
        for other in names[i+1:]:
            b = routes[other]
            if any(conflict((a[0], p, q), (b[0], r, s))
                   for p, q in zip(a, a[1:]) for r, s in zip(b, b[1:])):
                raise ValueError(f'{name}/{other}: interrupted returns violate separation {need:g} m')
    return True


def order_routes_by_history(routes, history, half_width, min_separation_m, position_error_m):
    """Reorder complete lanes by oldest observation, then validate every return envelope."""
    ordered = {}
    for name, route in routes.items():
        if len(route) < 2 or (len(route) - 2) % 2:
            raise ValueError(f'{name}: malformed lane route')
        pairs = list(zip(route[1:-1:2], route[2:-1:2]))
        def priority(pair):
            seen = history.segment_last_seen(pair[0], pair[1], half_width)
            return -math.inf if seen is None else seen
        pairs.sort(key=priority)  # stable ties retain the original, validated order
        ordered[name] = [route[0]] + [p for pair in pairs for p in pair] + [route[-1]]
    validate_interrupted_returns(ordered, min_separation_m, position_error_m)
    return ordered


def make_search_routes(extent, pads, altitude_m, hfov_rad, vfov_rad, overlap,
                       min_separation_m, position_error_m, uncovered=()):
    """Produce pad, contiguous lane block, uncovered cell visits, and pad routes.

    Revisits are allocated to the closest lane block. This function raises if
    any complete routes cannot safely execute at arbitrary relative speeds.
    """
    if (not math.isfinite(hfov_rad) or not 0 < hfov_rad < math.pi or
            not math.isfinite(vfov_rad) or not 0 < vfov_rad < math.pi or
            not math.isfinite(position_error_m) or position_error_m < 0):
        raise ValueError('invalid FOV or position error')
    names = sorted(pads, key=lambda n: (pads[n][0], n))
    aspect = math.tan(vfov_rad / 2) / math.tan(hfov_rad / 2)
    lanes = plan_lanes(extent, names, altitude_m, hfov_rad, aspect, overlap,
                       min_separation_m + 2 * position_error_m)
    routes = {}
    for name in names:
        points = [tuple(pads[name])]
        for index, (a, b) in enumerate(lanes[name]):
            points.extend((a, b) if index % 2 == 0 else (b, a))
        routes[name] = points
    if not uncovered:
        # Harness finding 2: pads inside the area (e.g. a pad column at the GCS) make direct returns from the far
        # x-blocks sweep across the near ones. Keep the x-block plan when it holds; otherwise use pad bands.
        try:
            validate_interrupted_returns({n: r + [r[0]] for n, r in routes.items()}, min_separation_m,
                                         position_error_m)
        except ValueError as first:
            for axis in sorted((0, 1), key=lambda k: -(max(p[k] for p in pads.values())
                                                        - min(p[k] for p in pads.values()))):
                try:
                    band_lanes = plan_pad_bands(extent, pads, altitude_m, hfov_rad, aspect, overlap,
                                                min_separation_m + 2 * position_error_m, axis)
                    band_routes = {n: _boustrophedon(pads[n], band_lanes[n]) + [tuple(pads[n])] for n in names}
                    validate_interrupted_returns(band_routes, min_separation_m, position_error_m)
                except ValueError:
                    continue
                return band_lanes, band_routes
            raise first
    for cell in uncovered:
        if (len(cell) != 2 or not all(math.isfinite(v) for v in cell) or
                not extent[0] <= cell[0] <= extent[1] or not extent[2] <= cell[1] <= extent[3]):
            raise ValueError('invalid revisit cell')
        name = min(names, key=lambda n: (min(abs(cell[0] - lane[0][0]) for lane in lanes[n]), n))
        routes[name].append(tuple(cell))
    for name in names:
        routes[name].append(tuple(pads[name]))
    validate_routes(routes, min_separation_m, position_error_m)
    return lanes, routes


def plan_gap_revisits(routes, lanes, cells, min_separation_m, position_error_m, *, merge_m, max_cells,
                      inside=lambda x, y: True):
    """Assign frame-coverage gap cells to the vehicle whose own lane block contains them.

    routes: validated name -> [pad, lane points..., pad]; lanes: name -> [(a, b), ...]. A cell is merged onto a
    merge_m grid, kept only inside its owner's lane block (+- merge_m / 2) and the caller's fence test, and visited
    nearest-first after the vehicle's last lane point, at most max_cells per vehicle. The whole new route set,
    including direct interrupted returns to the pad, must validate; otherwise ValueError (no revisit is flown).
    Returns (name -> [cells], unassigned cells).
    """
    if not math.isfinite(merge_m) or merge_m <= 0 or int(max_cells) < 0:
        raise ValueError('invalid revisit settings')
    merged = sorted({((math.floor(x / merge_m) + .5) * merge_m, (math.floor(y / merge_m) + .5) * merge_m)
                     for x, y in cells})
    h = merge_m / 2
    blocks = {n: tuple((min(min(a[k], b[k]) for a, b in ls) - h, max(max(a[k], b[k]) for a, b in ls) + h)
                       for k in (0, 1)) for n, ls in lanes.items() if ls}
    owned, unassigned = {n: [] for n in routes}, []
    for c in merged:
        owners = [n for n, box in blocks.items() if n in routes
                  and all(lo <= c[k] <= hi for k, (lo, hi) in enumerate(box))]
        if len(owners) == 1 and inside(*c):
            owned[owners[0]].append(c)
        else:
            unassigned.append(c)
    visits, new_routes = {}, {}
    for name, route in routes.items():
        here, todo, order = route[-2], list(owned[name]), []
        while todo and len(order) < int(max_cells):
            nxt = min(todo, key=lambda c: (math.dist(here, c), c))
            todo.remove(nxt)
            order.append(nxt)
            here = nxt
        unassigned.extend(todo)
        visits[name] = order
        new_routes[name] = list(route[:-1]) + order + [route[-1]]
    validate_interrupted_returns(new_routes, min_separation_m, position_error_m)
    return visits, unassigned


def _boustrophedon(pad, lanes):
    """pad followed by the lanes, nearest lane end first, alternating direction."""
    lanes = list(lanes)
    if not lanes:
        return [tuple(pad)]
    if math.dist(pad, lanes[-1][0]) < math.dist(pad, lanes[0][0]) - 1e-9:
        lanes.reverse()
    a, b = lanes[0]
    flip = math.dist(pad, b) < math.dist(pad, a) - 1e-9
    points = [tuple(pad)]
    for index, (a, b) in enumerate(lanes):
        points.extend((b, a) if (index % 2 == 0) == flip else (a, b))
    return points


def plan_pad_bands(extent, pads, altitude_m, hfov_rad, aspect, overlap, need_m, axis):
    """One band per vehicle across `axis` (0: x-bands, lanes along y; 1: y-bands, lanes along x).

    Each band is a rectangle that CONTAINS its own pad, so the pad, every lane and every direct return from any
    point of the route lie inside that convex band; adjacent bands are need_m (R_SAFE + 2 x position error) apart.
    Lanes are placed on both edges of a band that borders a buffer (the 1-overlap footprint then images the
    buffer from both sides when footprint >= need_m) and evenly in between. Raises when pads are outside the area
    along the band axis or closer than need_m along it. The caller validates the routes.
    """
    vals = tuple(map(float, extent)) + (altitude_m, hfov_rad, aspect, overlap, need_m)
    if (not all(math.isfinite(v) for v in vals) or not pads or altitude_m <= 0 or not 0 < hfov_rad < math.pi
            or aspect <= 0 or not 0 <= overlap < 1 or need_m <= 0 or axis not in (0, 1)):
        raise ValueError('invalid band parameters')
    lo_u, hi_u = float(extent[2 * axis]), float(extent[2 * axis + 1])
    lo_v, hi_v = float(extent[2 * (1 - axis)]), float(extent[2 * (1 - axis) + 1])
    names = sorted(pads, key=lambda n: (pads[n][axis], n))
    us = [float(pads[n][axis]) for n in names]
    if not all(lo_v <= float(pads[n][1 - axis]) <= hi_v for n in names):
        raise ValueError('pad outside the search area across the lanes: no band can contain it')
    area_lo, area_hi = lo_u, hi_u
    lo_u, hi_u = min(lo_u, us[0]), max(hi_u, us[-1])   # an end band reaches out to a pad beyond the area
    if any(b - a < need_m - 1e-9 for a, b in zip(us, us[1:])):
        raise ValueError(f'pads closer than {need_m:g} m along the band axis')
    spacing = 2 * altitude_m * math.tan(hfov_rad / 2) * min(1, aspect) * (1 - overlap)
    n, width = len(names), hi_u - lo_u
    cuts = []   # buffer k lies between pad k and pad k+1, as near the equal-width cut as the pads allow
    for k in range(1, n):
        g = min(max(lo_u + k * width / n - need_m / 2, us[k - 1]), us[k] - need_m)
        cuts.append((g, g + need_m))
    edges = [lo_u] + [c for g in cuts for c in g] + [hi_u]
    result = {}
    for k, name in enumerate(names):
        lo, hi = edges[2 * k], edges[2 * k + 1]
        # outer area edges are inset half a lane spacing (no imaging outside the area); buffer edges are not
        lo_a, hi_a = max(lo, area_lo), min(hi, area_hi)   # lanes image the area only
        if hi_a < lo_a:
            # A pad outside the ROI can own a band entirely outside it. Keep
            # the vehicle at its pad; route validation still checks it against
            # every other route and interrupted return.
            result[name] = []
            continue
        a = lo_a + (min(spacing / 2, (hi_a - lo_a) / 2) if lo_a == area_lo else 0.0)
        b = hi_a - (min(spacing / 2, (hi_a - lo_a) / 2) if hi_a == area_hi else 0.0)
        m = max(1, math.ceil((b - a) / spacing)) if b - a > 1e-6 else 0
        positions = [a + i * (b - a) / m for i in range(m + 1)] if m else [a]
        mk = (lambda u, v: (u, v)) if axis == 0 else (lambda u, v: (v, u))
        result[name] = [(mk(u, lo_v), mk(u, hi_v)) for u in positions]
    return result


def recovery_queue_cost_s(routes, recovery_order, *, cruise_mps, land_speed_mps, altitude_m, landing_allowance_s):
    """Per vehicle: its own worst-case direct return (from ANY point on its route, covering an interrupted
    return too) and landing, plus the same for every vehicle recovering before it (serial recovery: one vehicle
    lands at a time). A conservative, route-geometry-only bound on the time from "recovery starts now" to this
    vehicle finally being on the ground - independent of how much of the route it has actually flown.
    """
    returns = {n: max(math.dist(r[0], p) for p in r) / cruise_mps for n, r in routes.items()}
    landing = max(altitude_m / land_speed_mps, landing_allowance_s)
    ahead = 0.0
    result = {}
    for n in recovery_order:
        result[n] = ahead + returns[n] + landing
        ahead += returns[n] + landing
    return result


def endurance_breakdown(routes, recovery_order, *, endurance_s, reserve_fraction, cruise_mps,
                        land_speed_mps, altitude_m, takeoff_allowance_s, hold_s, landing_allowance_s,
                        minimum_shared_s=0):
    """Nominal conservative serial-queue estimate, split into parts.

    `launch` and `queue_s` (recovery-queue position, return and landing) are bounds on route geometry alone, so
    they hold regardless of how the flight actually unfolds. `shared_s` is the only nominal (not live-enforceable)
    part: a planning estimate of search/transit duration. A live deadline check can swap it for real elapsed time
    while keeping the other parts, which stay valid worst-case bounds. This is a planning estimate, not itself a
    bound on stalls or authorization to fly.
    """
    vals = (endurance_s, cruise_mps, land_speed_mps, altitude_m, takeoff_allowance_s, hold_s,
            landing_allowance_s, reserve_fraction, minimum_shared_s)
    if (not all(math.isfinite(v) for v in vals) or min(endurance_s, cruise_mps, land_speed_mps) <= 0
            or min(altitude_m, takeoff_allowance_s, hold_s, landing_allowance_s, minimum_shared_s) < 0
            or not 0 <= reserve_fraction < 1 or set(recovery_order) != set(routes)
            or len(recovery_order) != len(routes)):
        raise ValueError('invalid endurance budgeting parameters')
    search = {n: sum(math.dist(a, b) for a, b in zip(r[:-2], r[1:-1])) / cruise_mps
              for n, r in routes.items()}
    queue_s = recovery_queue_cost_s(routes, recovery_order, cruise_mps=cruise_mps, land_speed_mps=land_speed_mps,
                                    altitude_m=altitude_m, landing_allowance_s=landing_allowance_s)
    # All launch sequentially, in reverse recovery order. Account for the
    # remaining takeoffs/transits after each vehicle launches.
    launch_order = list(reversed(recovery_order))
    launch = {n: takeoff_allowance_s + sum(takeoff_allowance_s + math.dist(routes[x][0], routes[x][1]) / cruise_mps
                                           for x in launch_order[i + 1:])
              for i, n in enumerate(launch_order)}
    shared_s = max(max(search.values(), default=0), minimum_shared_s) + hold_s
    return {"launch": launch, "shared_s": shared_s, "queue_s": queue_s, "reserve_s": endurance_s * reserve_fraction}


def endurance_costs(routes, recovery_order, **kwargs):
    """Nominal conservative serial-queue estimates, in simulation seconds.

    Every aircraft waits for the slowest search route. Earlier recoveries are
    charged at their farthest route point, covering an interrupted return too.
    This is a planning estimate, not a bound on stalls or authorization to fly.
    """
    b = endurance_breakdown(routes, recovery_order, **kwargs)
    return {n: b["launch"][n] + b["shared_s"] + b["queue_s"][n] + b["reserve_s"] for n in recovery_order}


def budget_search_routes(lanes, routes, recovery_order, *, min_separation_m, position_error_m, fixed_names=(), **budget):
    """Trim whole route-tail lanes until all estimated costs fit; expose every removed lane."""
    kept = {n: list(ls) for n, ls in lanes.items()}
    paths = {n: list(r) for n, r in routes.items()}
    trimmed = {n: [] for n in routes}
    def costs(rs):
        return endurance_costs(rs, recovery_order, **budget)
    while True:
        current = costs(paths)
        excess = max(current.values()) - budget['endurance_s']
        if excess <= 1e-9:
            break
        candidates = []
        for n, route in paths.items():
            if n in fixed_names or len(route) <= 2:
                continue
            trial = dict(paths)
            trial[n] = route[:-3] + [route[-1]]
            score = max(costs(trial).values())
            candidates.append((score, n, trial[n]))
        if not candidates:
            raise ValueError('fleet endurance budget cannot accommodate launch and serial recovery')
        _, name, shorter = min(candidates, key=lambda c: (c[0], c[1]))
        removed = paths[name][-3:-1]
        lane = next((lane for lane in kept[name] if set(lane) == set(removed)), None)
        if lane is None:
            raise ValueError('route tail does not match a lane')
        kept[name].remove(lane)
        trimmed[name].append(lane)
        paths[name] = shorter
    validate_interrupted_returns(paths, min_separation_m, position_error_m)
    return kept, paths, trimmed, current
