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
    blocks = {n: (min(min(a[0], b[0]) for a, b in ls) - merge_m / 2, max(max(a[0], b[0]) for a, b in ls) + merge_m / 2)
              for n, ls in lanes.items() if ls}
    owned, unassigned = {n: [] for n in routes}, []
    for c in merged:
        owners = [n for n, (lo, hi) in blocks.items() if lo <= c[0] <= hi and n in routes]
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
