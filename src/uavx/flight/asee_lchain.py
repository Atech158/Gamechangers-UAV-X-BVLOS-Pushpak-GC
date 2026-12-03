"""Geometry and scheduling primitives for the ASEE opening and rotation."""
import math


def l_slots(y):
    vertices = [(-615., 0.), (-470., 0.), (-470., y), (470., y), (470., 475.)]
    result = []
    for i in range(14):
        remaining = 91.65 + 95 * i
        for a, b in zip(vertices, vertices[1:]):
            length = math.dist(a, b)
            if length and remaining <= length:
                result.append(tuple(a[j] + (b[j] - a[j]) * remaining / length for j in range(2)))
                break
            remaining -= length
        else:
            raise ValueError('slot outside polyline')
    return tuple(result)


def launch_route(i, pad_y, slot):
    route = [(-585., pad_y)]
    if i:
        route += [(-575., 31.), (-435., 31.)]
        if i <= 5:
            route.append((-435., slot[1]))
        else:
            route.append((-435., -440.))
            if slot[0] > -420:
                route.append((slot[0], -440.))
    return tuple(route + [tuple(slot)])


def holding_slot(i, side):
    return (-525., side * (29. + 32. * i))


def holding_route(i, side):
    y = holding_slot(i, side)[1]
    return ((-598., side * 14.), (-576., side * 21.), (-572., y), (-525., y))


def mouth_point(pad_y):
    return (-588., max(-13., min(13., pad_y)))


def mouth_hold(side):
    return (-584., -17. * side, 12.)


def margin(batteries_s):
    return min(b - 300. - (38. + 35. * i) for i, b in enumerate(batteries_s))


def opening_sweep_y(t, origin):
    return min(-475. + 3.1 * (t - origin), 475.)


def snake_follower_target(predecessor, follower):
    delta = tuple(f - p for p, f in zip(predecessor, follower))
    distance = math.hypot(*delta)
    if distance == 0:
        return (predecessor[0] + 32., predecessor[1])
    desired = 32. if distance < 32. else 34. if distance > 34. else distance
    return tuple(p + d * desired / distance for p, d in zip(predecessor, delta))


def launch_route_slot_clearances(i, pad_y, sweep_y, points=None):
    """Horizontal clearance from a launch route to each occupied inner slot.

    This is a geometric check only; the executor's live separation and leg
    reservations remain responsible for moving aircraft and the pad approach.
    """
    slots = l_slots(sweep_y)
    route = launch_route(i, pad_y, slots[i])

    def point_segment_distance(point, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length_sq = dx * dx + dy * dy
        t = (max(0., min(1., ((point[0] - a[0]) * dx +
                              (point[1] - a[1]) * dy) / length_sq))
             if length_sq else 0.)
        return math.dist(point, (a[0] + t * dx, a[1] + t * dy))

    return tuple(min(point_segment_distance(slot, a, b)
                     for a, b in zip(route, route[1:]))
                 for slot in (slots[:i] if points is None else points))


def _point_segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    t = max(0., min(1., ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length)) if length else 0.
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


def _segment_distance(a, b, c, d):
    def cross(p, q, r):
        return (q[0]-p[0])*(r[1]-p[1]) - (q[1]-p[1])*(r[0]-p[0])
    ab1, ab2, cd1, cd2 = cross(a, b, c), cross(a, b, d), cross(c, d, a), cross(c, d, b)
    if (ab1 * ab2 <= 0 and cd1 * cd2 <= 0 and
            max(min(a[0], b[0]), min(c[0], d[0])) <= min(max(a[0], b[0]), max(c[0], d[0])) and
            max(min(a[1], b[1]), min(c[1], d[1])) <= min(max(a[1], b[1]), max(c[1], d[1]))):
        return 0.
    return min(_point_segment_distance(a, c, d), _point_segment_distance(b, c, d),
               _point_segment_distance(c, a, b), _point_segment_distance(d, a, b))


def launch_route_for_frontier(i, pad_y, sweep_y, occupied_points, fence=None, occupied_slots=(), inbound_paths=()):
    """Return (route, lane, clearance, route_length_m), or None if no safe route exists.

    occupied_slots contains indices of stationary slots; only consecutive occupied
    slots form chain legs. The GCS link and apron departure are not flight legs.
    fence, when supplied, accepts an (x, y) point.
    """
    slots = l_slots(sweep_y)
    target = slots[i]
    occupied = set(occupied_slots)
    points = list(occupied_points) + [slots[j] for j in occupied]
    vertices = [(-615., 0.), (-470., 0.), (-470., sweep_y), (470., sweep_y), (470., 475.)]
    lengths = [math.dist(a, b) for a, b in zip(vertices, vertices[1:])]
    legs = []
    for j in sorted(occupied):
        if j + 1 not in occupied:
            continue
        lo, hi = 91.65 + 95 * j, 91.65 + 95 * (j + 1)
        offset = 0.
        for a, b, length in zip(vertices, vertices[1:], lengths):
            start, end = max(lo, offset), min(hi, offset + length)
            if length and start < end:
                legs.append((tuple(a[k] + (b[k]-a[k])*(start-offset)/length for k in range(2)),
                             tuple(a[k] + (b[k]-a[k])*(end-offset)/length for k in range(2))))
            offset += length
    old = launch_route(i, pad_y, target)
    candidates = [('existing', old)]
    if i:
        if abs(target[0] + 470.) < 1e-6:
            candidates.append(('west', ((-585., pad_y), (-575., 31.), (-505., 31.),
                                        (-505., target[1]), target)))
        for y, label in ((-31., 'south'), (-440., 'far_south')):
            x = -435. if abs(target[0] + 470.) < 1e-6 else target[0]
            candidates.append((label, ((-585., pad_y), (-575., y), (x, y), (x, target[1]), target)))
    best = None
    for label, route in candidates:
        if fence and not all(fence(p) for p in route):
            continue
        distances = [_point_segment_distance(p, a, b) for p in points for a, b in zip(route, route[1:])]
        distances += [_segment_distance(a, b, c, d) for a, b in zip(route[1:], route[2:]) for c, d in legs]
        distances += [_segment_distance(a, b, c, d)
                      for a, b in zip(route[1:], route[2:])
                      for path in inbound_paths for c, d in zip(path, path[1:])]
        clearance = min(distances, default=math.inf)
        if clearance >= 22. - 1e-9:
            route_length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
            if best is None or route_length < best[3]:
                best = route, label, clearance, route_length
    return best
