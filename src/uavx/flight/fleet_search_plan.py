"""Conservative geometry for shared-altitude fleet searches.

This is a planning primitive, not a flight authorization. Every pair of complete
tracks is checked for arbitrary holds, including the planned return to the pad.
The executor must still enforce the same routes and live safety gates.
"""
import math

from uavx.flight.fleet_safety import _segment_distance
from uavx.search.frame_coverage import plan_lanes


def _pad_of(name, route, pads):
    if pads and name in pads:
        return tuple(pads[name])
    return tuple(route[0])


def _outside_segments(p, q, pad, radius):
    """Sub-segments of pq that lie outside the clearance disk around pad."""
    def dist(a):
        return math.hypot(a[0] - pad[0], a[1] - pad[1])

    dx, dy = q[0] - p[0], q[1] - p[1]
    length2 = dx * dx + dy * dy
    if length2 < 1e-18:
        return [] if dist(p) < radius - 1e-9 else [(p, q)]
    fx, fy = p[0] - pad[0], p[1] - pad[1]
    a = length2
    b = 2 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - radius * radius
    disc = b * b - 4 * a * c
    ts = []
    if disc >= 0:
        root = math.sqrt(disc)
        for t in ((-b - root) / (2 * a), (-b + root) / (2 * a)):
            if 1e-12 < t < 1 - 1e-12:
                ts.append(t)
    ts.sort()
    points = [p] + [(p[0] + t * dx, p[1] + t * dy) for t in ts] + [q]
    out = []
    for u, v in zip(points, points[1:]):
        mid = ((u[0] + v[0]) / 2, (u[1] + v[1]) / 2)
        if dist(mid) >= radius - 1e-9:
            out.append((u, v))
    return out


def _airborne_segments(route, pad, radius):
    segs = []
    for p, q in zip(route, route[1:]):
        segs.extend(_outside_segments(p, q, pad, radius))
    return segs


def _standoff(pad, point, radius):
    dx, dy = point[0] - pad[0], point[1] - pad[1]
    d = math.hypot(dx, dy)
    if d <= radius + 1e-9:
        return None
    t = radius / d
    return (pad[0] + t * dx, pad[1] + t * dy)


def validate_routes(routes, min_separation_m, position_error_m, pads=None):
    """Refuse airborne tracks whose swept segments can approach under arbitrary timing.

    Grounded / pad-cluster segments (inside the clearance disk of radius
    min_separation_m + 2*position_error_m around each vehicle's own pad) are
    exempt: the organizer rule is that grounded or disarmed UAVs, and the
    serialized climb/descent at the pad, are not separation peers. Concurrent
    airborne segments still have to clear that same full radius. Do not lower R_SAFE.
    """
    if (not math.isfinite(min_separation_m) or min_separation_m <= 0 or
            not math.isfinite(position_error_m) or position_error_m < 0):
        raise ValueError('invalid separation or position error')
    if not routes:
        raise ValueError('empty fleet')
    need = min_separation_m + 2 * position_error_m
    tracks = {}
    for name, route in routes.items():
        if not name or len(route) < 2 or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in route):
            raise ValueError('invalid route')
        pad = _pad_of(name, route, pads)
        tracks[name] = _airborne_segments(route, pad, need)
    pads_of = {name: _pad_of(name, routes[name], pads) for name in tracks}
    names = sorted(tracks)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            # An airborne track may not enter another vehicle's clearance disk:
            # the in-disk stub of that vehicle is exempt from pairwise segment
            # checks, so without this the path could thread the pad itself.
            for p, q in tracks[a]:
                if _segment_distance(p, q, pads_of[b], pads_of[b]) < need - 1e-9:
                    raise ValueError(f'{a}/{b}: routes violate separation {need:g} m')
            for r, s in tracks[b]:
                if _segment_distance(r, s, pads_of[a], pads_of[a]) < need - 1e-9:
                    raise ValueError(f'{a}/{b}: routes violate separation {need:g} m')
            if not tracks[a] or not tracks[b]:
                continue
            if any(_segment_distance(p, q, r, s) < need - 1e-9
                   for p, q in tracks[a] for r, s in tracks[b]):
                raise ValueError(f'{a}/{b}: routes violate separation {need:g} m')
    return True



def _pads_closer_than_need(routes, pads, need):
    pos = {n: _pad_of(n, routes[n], pads) for n in routes}
    names = sorted(pos)
    return any(math.hypot(pos[a][0] - pos[b][0], pos[a][1] - pos[b][1]) < need - 1e-9
               for i, a in enumerate(names) for b in names[i + 1:])


def _infer_return_corridor(route, pad, need):
    """Gate plus the longest planned axis-aligned edge used to enter the search box."""
    gate = next((p for p in route if math.hypot(p[0] - pad[0], p[1] - pad[1]) >= need - 1e-9), None)
    if gate is None:
        return None
    xs = [p[0] for p in route]
    ys = [p[1] for p in route]
    xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
    best = None
    for a, b in zip(route, route[1:]):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        if length < need:
            continue
        if abs(a[1] - b[1]) <= 1e-6:
            y = a[1]
            if abs(y - ymin) <= 1e-6:
                cand = (gate, "south", ymin, length)
            elif abs(y - ymax) <= 1e-6:
                cand = (gate, "north", ymax, length)
            else:
                continue
        elif abs(a[0] - b[0]) <= 1e-6:
            x = a[0]
            if abs(x - xmin) <= 1e-6:
                cand = (gate, "west", xmin, length)
            elif abs(x - xmax) <= 1e-6:
                cand = (gate, "east", xmax, length)
            else:
                continue
        else:
            continue
        if best is None or cand[3] > best[3]:
            best = cand
    if best is None:
        return None
    return best[0], best[1], best[2]


def _corridor_return(point, pad, gate, side, edge):
    if side in ("south", "north"):
        path = [point, (point[0], edge), (gate[0], edge), gate, pad]
    else:
        path = [point, (edge, point[1]), (edge, gate[1]), gate, pad]
    return _dedupe_path(path)


def _validate_corridor_returns(routes, pads, need, corridors):
    """Check planned tracks plus along-corridor interrupted returns (not straight-to-pad triangles)."""
    segs = {}
    pad_of = {}
    for name, route in routes.items():
        pad = _pad_of(name, route, pads)
        pad_of[name] = pad
        items = list(_airborne_segments(route, pad, need))
        corridor = corridors.get(name)
        if corridor is not None:
            gate, side, edge = corridor
            points = {p for seg in items for p in seg}
            for point in points:
                items.extend(_airborne_segments(_corridor_return(point, pad, gate, side, edge), pad, need))
        segs[name] = items
    names = sorted(segs)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            for p, q in segs[a]:
                if _segment_distance(p, q, pad_of[b], pad_of[b]) < need - 1e-9:
                    raise ValueError(f"{a}/{b}: interrupted returns violate separation {need:g} m")
            for r, s in segs[b]:
                if _segment_distance(r, s, pad_of[a], pad_of[a]) < need - 1e-9:
                    raise ValueError(f"{a}/{b}: interrupted returns violate separation {need:g} m")
            if not segs[a] or not segs[b]:
                continue
            if any(_segment_distance(p, q, r, s) < need - 1e-9
                   for p, q in segs[a] for r, s in segs[b]):
                raise ValueError(f"{a}/{b}: interrupted returns violate separation {need:g} m")
    return True


def validate_interrupted_returns(routes, min_separation_m, position_error_m, pads=None):
    """Check direct return from every airborne point against all traffic.

    A return from an airborne segment sweeps the triangle formed by its
    endpoints and the clearance standoff (the 22 m disk around the pad), not
    the pad itself. Final approach inside that disk is serialized and exempt.
    """
    validate_routes(routes, min_separation_m, position_error_m, pads=pads)
    need = min_separation_m + 2 * position_error_m

    # Close pads cannot use a straight return triangle: it would sweep a teammate's
    # swath. Interrupted returns follow the planned perimeter corridor instead.
    if _pads_closer_than_need(routes, pads, need):
        corridors = {}
        usable = True
        for name, route in routes.items():
            pad = _pad_of(name, route, pads)
            inferred = _infer_return_corridor(route, pad, need)
            if inferred is None and _airborne_segments(route, pad, need):
                usable = False
                break
            corridors[name] = inferred
        if usable:
            return _validate_corridor_returns(routes, pads, need, corridors)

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
    def airborne_triangles(name, route):
        pad = _pad_of(name, route, pads)
        tris = []
        for p, q in _airborne_segments(route, pad, need):
            stand = _standoff(pad, ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2), need)
            if stand is None:
                stand = _standoff(pad, p, need) or _standoff(pad, q, need)
            if stand is None:
                continue
            tris.append((stand, p, q))
        return tris

    for i, name in enumerate(names):
        a_tris = airborne_triangles(name, routes[name])
        for other in names[i+1:]:
            b_tris = airborne_triangles(other, routes[other])
            if any(conflict(ta, tb) for ta in a_tris for tb in b_tris):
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
        need = min_separation_m + 2 * position_error_m
        try:
            validate_interrupted_returns({n: r + [r[0]] for n, r in routes.items()}, min_separation_m,
                                         position_error_m, pads=pads)
        except ValueError as first:
            for axis in sorted((0, 1), key=lambda k: -(max(p[k] for p in pads.values())
                                                        - min(p[k] for p in pads.values()))):
                try:
                    band_lanes = plan_pad_bands(extent, pads, altitude_m, hfov_rad, aspect, overlap,
                                                need, axis)
                    band_routes = {n: _boustrophedon(pads[n], band_lanes[n]) + [tuple(pads[n])] for n in names}
                    validate_interrupted_returns(band_routes, min_separation_m, position_error_m, pads=pads)
                except ValueError:
                    continue
                return band_lanes, band_routes
            try:
                gated_lanes, gated_routes = _gated_perimeter_plan(extent, pads, lanes, need)
                validate_interrupted_returns(gated_routes, min_separation_m, position_error_m, pads=pads)
                return gated_lanes, gated_routes
            except ValueError:
                raise first
    for cell in uncovered:
        if (len(cell) != 2 or not all(math.isfinite(v) for v in cell) or
                not extent[0] <= cell[0] <= extent[1] or not extent[2] <= cell[1] <= extent[3]):
            raise ValueError('invalid revisit cell')
        name = min(names, key=lambda n: (min(abs(cell[0] - lane[0][0]) for lane in lanes[n]), n))
        routes[name].append(tuple(cell))
    for name in names:
        routes[name].append(tuple(pads[name]))
    validate_routes(routes, min_separation_m, position_error_m, pads=pads)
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


def _dedupe_path(points):
    out = []
    for p in points:
        q = (float(p[0]), float(p[1]))
        if not out or math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > 1e-9:
            out.append(q)
    return out


def _gate_points(pads, need):
    """Clearance gates for pads closer than `need`.

    Each gate lies along the ray from the cluster centroid through its pad
    (away from the other close pads), at least `need` from every pad and every
    other gate. That keeps the pad-to-gate stubs diverging, so their airborne
    parts (just outside the clearance disks) stay a full `need` apart.
    """
    names = sorted(pads, key=lambda n: (pads[n][1], pads[n][0], n))
    pts = {n: (float(pads[n][0]), float(pads[n][1])) for n in names}
    if len(pts) < 2:
        return None
    if all(math.hypot(pts[a][0] - pts[b][0], pts[a][1] - pts[b][1]) >= need - 1e-9
           for i, a in enumerate(names) for b in names[i + 1:]):
        return None
    cx = sum(p[0] for p in pts.values()) / len(pts)
    cy = sum(p[1] for p in pts.values()) / len(pts)
    xs = [p[0] for p in pts.values()]
    ys = [p[1] for p in pts.values()]
    # Fallback direction for a pad at the centroid: perpendicular to the cluster axis.
    if (max(xs) - min(xs)) <= (max(ys) - min(ys)):
        fx, fy = (-1.0 if cx <= 0 else 1.0), 0.0
    else:
        fx, fy = 0.0, (-1.0 if cy <= 0 else 1.0)
    gates = {}
    for name in names:
        dx, dy = pts[name][0] - cx, pts[name][1] - cy
        length = math.hypot(dx, dy)
        ux, uy = (dx / length, dy / length) if length > 1e-9 else (fx, fy)
        gx = pts[name][0] + ux * need
        gy = pts[name][1] + uy * need
        for _ in range(64):
            clear_pads = all(math.hypot(gx - pts[n][0], gy - pts[n][1]) >= need - 1e-9 for n in names)
            clear_gates = all(math.hypot(gx - g[0], gy - g[1]) >= need - 1e-9 for g in gates.values())
            if clear_pads and clear_gates:
                break
            gx += ux
            gy += uy
        else:
            raise ValueError("cannot place clearance gates at the configured separation")
        gates[name] = (gx, gy)
    return gates


def _perimeter_via(start, goal, extent, side):
    xmin, xmax, ymin, ymax = (float(v) for v in extent)
    if side == "south":
        mid = [(start[0], ymin), (goal[0], ymin)]
    elif side == "north":
        mid = [(start[0], ymax), (goal[0], ymax)]
    elif side == "west":
        mid = [(xmin, start[1]), (xmin, goal[1])]
    else:
        mid = [(xmax, start[1]), (xmax, goal[1])]
    return _dedupe_path([start] + mid + [goal])


def _clip_lane(a, b, y_lo, y_hi):
    ax, ay, bx, by = float(a[0]), float(a[1]), float(b[0]), float(b[1])
    if abs(ax - bx) <= abs(ay - by):  # vertical-ish, clip y
        ay2, by2 = min(ay, by), max(ay, by)
        lo, hi = max(ay2, y_lo), min(by2, y_hi)
        if hi - lo < 1e-6:
            return None
        if ay <= by:
            return ((ax, lo), (bx, hi))
        return ((ax, hi), (bx, lo))
    if not (y_lo - 1e-9 <= ay <= y_hi + 1e-9 and y_lo - 1e-9 <= by <= y_hi + 1e-9):
        return None
    return ((ax, ay), (bx, by))


def _gated_perimeter_plan(extent, pads, lanes, need):
    """x-block lanes reached via 22 m clearance gates and opposite-edge transits.

    Used when pads sit closer than `need` (official 6 m pads) so pad-bands cannot
    be formed. Lanes on the south-transit vehicle are cropped clear of the north
    edge, and vice versa, so the concurrent transits keep the full `need`.
    """
    gates = _gate_points(pads, need)
    if not gates:
        raise ValueError("clearance gates are only for pads closer than the separation need")
    names = sorted(lanes, key=lambda n: (pads[n][1], pads[n][0], n))
    xmin, xmax, ymin, ymax = (float(v) for v in extent)
    gated_lanes = {}
    routes = {}
    for i, name in enumerate(names):
        side = "south" if i % 2 == 0 else "north"
        if side == "south":
            y_lo, y_hi = ymin, ymax - need
        else:
            y_lo, y_hi = ymin + need, ymax
        clipped = []
        for a, b in lanes[name]:
            item = _clip_lane(a, b, y_lo, y_hi)
            if item is not None:
                clipped.append(item)
        if not clipped:
            raise ValueError(f"{name}: no search lane remains after transit-corridor crop")
        gated_lanes[name] = clipped
        edge_y = ymin if side == "south" else ymax
        lane_pts = []
        prev = None
        for index, (a, b) in enumerate(clipped):
            if index == 0:
                if abs(a[1] - edge_y) <= abs(b[1] - edge_y):
                    lane_pts.extend((a, b)); prev = b
                else:
                    lane_pts.extend((b, a)); prev = a
            elif math.dist(prev, a) <= math.dist(prev, b):
                lane_pts.extend((a, b)); prev = b
            else:
                lane_pts.extend((b, a)); prev = a
        pad = (float(pads[name][0]), float(pads[name][1]))
        gate = gates[name]
        go = _perimeter_via(gate, lane_pts[0], extent, side)
        back = _perimeter_via(lane_pts[-1], gate, extent, side)
        routes[name] = _dedupe_path([pad] + go + lane_pts[1:-1] + back + [pad])
    return gated_lanes, routes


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



def _last_trimmable_lane(route, lanes):
    """Remove the last search-lane pair from a route, keeping any gate/perimeter suffix.

    Classic routes are [pad, lane points..., pad]; official close-pad routes end
    ... last_lane, perimeter, gate, pad. The previous implementation always
    stripped route[-3:-1] as if that pair were a lane, which raises
    'route tail does not match a lane' on a corridor suffix. Returns
    (shorter_route, removed_lane) or None when no remaining lane pair is in
    the route body.
    """
    if len(route) <= 2 or not lanes:
        return None
    mid = route[1:-1]
    lane_of = {frozenset(map(tuple, ln)): ln for ln in lanes}
    for j in range(len(mid) - 2, -1, -1):
        key = frozenset((tuple(mid[j]), tuple(mid[j + 1])))
        lane = lane_of.get(key)
        if lane is None:
            continue
        shorter = list(route[: j + 1]) + list(route[j + 3 :])
        if len(shorter) < 2:
            continue
        return shorter, lane
    return None


def budget_search_routes(lanes, routes, recovery_order, *, min_separation_m, position_error_m, fixed_names=(), **budget):
    """Trim whole search lanes from the route body until costs fit; keep any gate/perimeter suffix."""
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
            pair = _last_trimmable_lane(route, kept[n])
            if pair is None:
                continue
            shorter, _lane = pair
            trial = dict(paths)
            trial[n] = shorter
            try:
                # A trim that no longer validates (close-pad corridor geometry)
                # is not a candidate; keep looking for a legal shorter plan.
                validate_interrupted_returns(trial, min_separation_m, position_error_m)
            except ValueError:
                continue
            score = max(costs(trial).values())
            candidates.append((score, n, shorter, _lane))
        if not candidates:
            raise ValueError('fleet endurance budget cannot accommodate launch and serial recovery')
        _, name, shorter, lane = min(candidates, key=lambda c: (c[0], c[1]))
        kept[name].remove(lane)
        trimmed[name].append(lane)
        paths[name] = shorter
    validate_interrupted_returns(paths, min_separation_m, position_error_m)
    if any(lanes.values()) and not any(kept.values()):
        # A whole strip may be too expensive even though part of one is legal.
        # Try actual shortened lane segments, checking the complete return envelope
        # and the same endurance model used for the full routes.
        for name in sorted(paths):
            if name in fixed_names:
                continue
            for a, b in lanes[name]:
                for start, end in ((a, b), (b, a)):
                    for fraction in (0.5, 0.25, 0.1, 0.05):
                        finish = tuple(x + fraction * (y - x) for x, y in zip(start, end))
                        trial = dict(paths)
                        trial[name] = paths[name][:1] + [start, finish] + paths[name][1:]
                        try:
                            validate_interrupted_returns(trial, min_separation_m, position_error_m)
                        except ValueError:
                            continue
                        trial_cost = costs(trial)
                        if max(trial_cost.values()) <= budget['endurance_s'] + 1e-9:
                            kept[name] = [(start, finish)]
                            return kept, trial, trimmed, trial_cost
        raise ValueError('fleet endurance budget cannot accommodate a non-empty legal search lane')
    return kept, paths, trimmed, current
