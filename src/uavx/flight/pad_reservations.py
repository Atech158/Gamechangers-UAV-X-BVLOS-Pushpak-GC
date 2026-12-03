"""Atomic, fair reservations for operations on nearby landing pads."""
from dataclasses import dataclass
import logging
import math


@dataclass
class Reservation:
    vehicle: str
    pad: tuple
    kind: str
    requested_at: float
    battery: float = math.inf
    deadline_margin: float = math.inf
    granted_at: float | None = None
    ahead: int = 0
    sequence: int = 0


class PadReservationTable:
    def __init__(self, conflict_radius_m=25.0, max_wait_s=120.0, aging_landings=3,
                 urgent_battery=25.0):
        if not math.isfinite(conflict_radius_m) or conflict_radius_m <= 0:
            raise ValueError('invalid conflict radius')
        self.conflict_radius_m = conflict_radius_m
        self.max_wait_s = max_wait_s
        self.aging_landings = aging_landings
        self.urgent_battery = urgent_battery
        self.granted = {}
        self.waiting = {}
        self._sequence = 0

    def conflicts(self, a, b):
        return math.dist(a[:2], b[:2]) < self.conflict_radius_m

    def request(self, vehicle, pad, kind, now, battery=math.inf, deadline_margin=math.inf):
        if kind not in ('landing', 'takeoff') or len(pad) < 2 or not all(math.isfinite(v) for v in pad[:2]):
            raise ValueError('invalid reservation')
        if vehicle in self.granted:
            return self.granted[vehicle].kind == kind
        if vehicle not in self.waiting:
            self._sequence += 1
            self.waiting[vehicle] = Reservation(vehicle, tuple(pad[:2]), kind, now,
                                                battery, deadline_margin, sequence=self._sequence)
        else:
            req = self.waiting[vehicle]
            if req.kind != kind or req.pad != tuple(pad[:2]):
                raise ValueError('vehicle already has a different request')
            req.battery, req.deadline_margin = battery, deadline_margin
        self.tick(now)
        return vehicle in self.granted

    def tick(self, now):
        def priority(req):
            urgent = req.kind == 'landing' and (req.battery <= self.urgent_battery or req.deadline_margin <= 0)
            aged = req.kind == 'takeoff' and (req.ahead >= self.aging_landings or now - req.requested_at >= self.max_wait_s)
            return (0 if urgent else 1 if aged else 2 if req.kind == 'landing' else 3,
                    req.battery if urgent or req.kind == 'landing' else math.inf,
                    req.deadline_margin if urgent or req.kind == 'landing' else math.inf, req.sequence)
        for req in sorted(list(self.waiting.values()), key=priority):
            if any(self.conflicts(req.pad, hold.pad) for hold in self.granted.values()):
                continue
            # Do not bypass a higher priority conflicting waiter blocked by another hold.
            if any(other.vehicle in self.waiting and other is not req and
                   priority(other) < priority(req) and self.conflicts(other.pad, req.pad)
                   for other in self.waiting.values()):
                continue
            del self.waiting[req.vehicle]
            req.granted_at = now
            self.granted[req.vehicle] = req
            if req.kind == 'landing':
                for other in self.waiting.values():
                    if other.kind == 'takeoff' and self.conflicts(req.pad, other.pad):
                        other.ahead += 1

    def release(self, vehicle):
        return self.granted.pop(vehicle, None) or self.waiting.pop(vehicle, None)

    def expire_stale(self, now, max_hold_s):
        expired = []
        for name, req in list(self.granted.items()):
            if now - req.granted_at >= max_hold_s:
                expired.append(self.granted.pop(name))
                logging.getLogger(__name__).warning('Expired stale pad reservation: %s %s', name, req.kind)
        return expired

    def max_parallel(self, pads):
        pads = list(pads)
        best = 0
        def search(candidates, count):
            nonlocal best
            if count + len(candidates) <= best:
                return
            if not candidates:
                best = max(best, count)
                return
            first, *rest = candidates
            search([p for p in rest if not self.conflicts(first, p)], count + 1)
            search(rest, count)
        search(pads, 0)
        return best
