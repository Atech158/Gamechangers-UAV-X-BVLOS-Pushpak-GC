"""Deterministic apron geometry and pad selection."""
import math
from uavx.flight.pad_reservations import PadReservationTable


def official_apron_pads():
    return [(-606 - (i // 6) * 6, -15 + (i % 6) * 6) for i in range(24)]


def select_spread_pads(pads, n):
    pads = sorted(set(map(tuple, pads)))
    if not 0 <= n <= len(pads):
        raise ValueError('invalid pad count')
    if not n:
        return []
    xs, ys = [p[0] for p in pads], [p[1] for p in pads]
    corners = [(min(xs), min(ys)), (min(xs), max(ys)),
               (max(xs), min(ys)), (max(xs), max(ys))]
    chosen = []
    for p in corners:
        if p in pads and p not in chosen and len(chosen) < n:
            chosen.append(p)
    while len(chosen) < n:
        remaining = [p for p in pads if p not in chosen]
        chosen.append(max(remaining, key=lambda p: (min((math.dist(p, q) for q in chosen), default=math.inf),
                                                     tuple(-v for v in p))))
    return chosen


def pad_geometry_report(pads, conflict_radius_m=25.0):
    pads = list(pads)
    minimum = min((math.dist(a[:2], b[:2]) for i, a in enumerate(pads) for b in pads[i + 1:]), default=math.inf)
    return {'min_pairwise_distance_m': minimum,
            'max_parallel_landings': PadReservationTable(conflict_radius_m).max_parallel(pads)}
