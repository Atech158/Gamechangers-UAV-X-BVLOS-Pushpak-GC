"""Mission-owned, conservative reservations for search and verification.

Time estimates describe nominal travel; reservations persist until explicitly
replaced or released. Swept horizontal geometry also covers late arrival,
holds, and vertical motion without relying on exact vehicle speeds.
"""
from dataclasses import dataclass
import math

from uavx.flight.fleet_safety import _segment_distance


@dataclass(frozen=True)
class Reservation:
    points: tuple
    start_s: float
    end_s: float
    verification: bool = False


class AirspaceReservations:
    def __init__(self, min_separation_m, position_error_m, speed_mps, *, separate_search=False):
        if (not all(math.isfinite(v) for v in (min_separation_m, position_error_m, speed_mps))
                or min_separation_m <= 0 or position_error_m < 0 or speed_mps <= 0):
            raise ValueError('invalid reservation parameters')
        self.clearance = min_separation_m + 2 * position_error_m
        self.speed = speed_mps
        self.separate_search = separate_search
        self.routes = {}

    def make(self, points, now, *, verification=False, dwell_s=0):
        points = tuple(tuple(float(v) for v in p) for p in points)
        if (len(points) < 2 or any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in points)
                or not math.isfinite(now) or not math.isfinite(dwell_s) or dwell_s < 0):
            raise ValueError('invalid route')
        duration = sum(math.dist(a, b) / self.speed for a, b in zip(points, points[1:])) + dwell_s
        return Reservation(points, now, now + duration, verification)

    def grant(self, name, route, traffic, *, verification=False):
        """Atomically replace a route; traffic maps every airborne name to freshness.

        An absent route or stale position is unknown airspace and denies a
        verification. Search routes must also avoid all active verifiers.
        """
        if any(not fresh or other not in self.routes for other, fresh in traffic.items() if other != name):
            return False
        for other in traffic:
            if other == name:
                continue
            existing = self.routes[other]
            if not (self.separate_search or verification or existing.verification):
                continue
            if any(_segment_distance(a[:2], b[:2], c[:2], d[:2]) < self.clearance
                   for a, b in zip(route.points, route.points[1:])
                   for c, d in zip(existing.points, existing.points[1:])):
                return False
        self.routes[name] = route
        return True

    def release(self, name):
        self.routes.pop(name, None)
