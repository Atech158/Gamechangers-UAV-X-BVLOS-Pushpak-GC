"""Pure, conservative transactional authority for the ASEE apron.

Landing transactions exclude all launches. Concurrent outbound climbs use
measured pad clearance; existing flight leg and vertex gates guard their routes.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Request:
    op: str
    vehicle: str
    deadline: float
    slot: int
    requested: float


class ApronSupervisor:
    def __init__(self, pads):
        self.pads = {n: tuple(p[:2]) for n, p in pads.items()}
        self.pending = {}
        self.active = {}
        self.pad_clear = set()
        self.corridors = None
        self.positions = {}
        self.reservations = {}
        self.recovery_priority = set()
        self.allow_clear_recovery_bypass = False

    def request(self, op, vehicle, now, deadline=math.inf, slot=0):
        if op not in ('LAUNCH', 'LANDING') or vehicle not in self.pads:
            raise ValueError('invalid apron request')
        key = (op, vehicle)
        if key not in self.active and key not in self.pending:
            self.pending[key] = Request(op, vehicle, deadline, slot, now)
        return self.pending.get(key) or self.active[key]

    def resources(self, request):
        pad = self.pads[request.vehicle]
        if request.op == 'LAUNCH':
            return ('climb:' + request.vehicle, 'outbound:' + request.vehicle,
                    'pad:' + request.vehicle)
        return ('apron', 'mouth', 'approach:' + request.vehicle, 'path:' + request.vehicle,
                'pad:' + request.vehicle, 'land_gate')

    def update_approaches(self, corridors, positions, reservations):
        """Replace the measured traffic snapshot and planned approach segments."""
        self.corridors = dict(corridors)
        self.positions = dict(positions)
        self.reservations = dict(reservations)

    def corridor_blocker(self, vehicle):
        from uavx.flight.fleet_safety import _segment_distance
        if self.corridors is None:
            return None
        route = self.corridors.get(vehicle)
        if not route or any(not all(math.isfinite(v) for v in p) for p in route):
            return vehicle  # Missing or invalid geometry must fail closed.
        for peer, pos in self.positions.items():
            if peer == vehicle:
                continue
            if not all(math.isfinite(v) for v in pos):
                return peer
            for a, b in zip(route, route[1:]):
                delta = tuple(y - x for x, y in zip(a, b))
                length2 = sum(v * v for v in delta)
                t = max(0., min(1., sum((p - x) * d for p, x, d in zip(pos, a, delta)) / length2)) if length2 else 0.
                closest = tuple(x + t * d for x, d in zip(a, delta))
                if math.dist(pos, closest) < 22.:
                    return peer
        for peer, segment in self.reservations.items():
            if peer == vehicle:
                continue
            if any(not all(math.isfinite(v) for v in p) for p in segment):
                return peer
            for a, b in zip(route, route[1:]):
                if _segment_distance(a[:2], b[:2], segment[0][:2], segment[1][:2]) < 22.:
                    return peer
        return None

    def landing_choice(self):
        landings = sorted((r for r in self.pending.values() if r.op == 'LANDING'),
                          key=lambda r: (r.vehicle not in self.recovery_priority, r.deadline, r.slot, r.vehicle))
        priority = [r for r in landings if r.vehicle in self.recovery_priority]
        if priority and not self.allow_clear_recovery_bypass:
            landings = priority
        free = [r for r in landings if self.corridor_blocker(r.vehicle) is None]
        return free[0] if free else None

    def admit(self, op, vehicle):
        key = (op, vehicle)
        if key in self.active:
            return True, None
        req = self.pending[key]
        for active in self.active.values():
            if (op == 'LANDING' or active.op == 'LANDING' or
                    (active.vehicle not in self.pad_clear and
                     math.dist(self.pads[vehicle], self.pads[active.vehicle]) < 25.)):
                return False, active.vehicle
        landings = sorted((r for r in self.pending.values() if r.op == 'LANDING'),
                          key=lambda r: (r.vehicle not in self.recovery_priority, r.deadline, r.slot, r.vehicle))
        choice = self.landing_choice()
        # Landing precedence applies to landings that can actually be admitted. A pending landing
        # whose corridor is blocked by an airborne peer must not block a launch as well, or the
        # apron deadlocks: rf4 trial after ccaf2a3, UAV10 LANDING blocked by UAV2 on its corridor,
        # UAV5 relaunch blocked by UAV10, so no rotation progress from 643 s to 901 s. The launch is
        # still an atomic, non-interruptible transaction with every pad, climb and lane check.
        if choice is not None and op != 'LANDING':
            return False, choice.vehicle
        if op == 'LANDING':
            blocker = self.corridor_blocker(vehicle)
            if blocker is not None:
                return False, blocker
            if choice != req:
                return False, (choice or landings[0]).vehicle
        self.active[key] = self.pending.pop(key)
        return True, None

    def expired(self, now):
        return [(r, now - r.requested) for r in self.pending.values() if now >= r.deadline]

    def convert_launch_to_landing(self, vehicle, now, deadline, slot):
        """Transfer an abandoned airborne launch to recovery without releasing the apron."""
        key = ('LAUNCH', vehicle)
        if key not in self.active:
            return False
        self.pending.pop(('LANDING', vehicle), None)
        self.request('LANDING', vehicle, now, deadline, slot)
        self.recovery_priority.add(vehicle)
        self.active.pop(key)
        self.pad_clear.discard(vehicle)
        return True

    def release_launch_for_recovery(self, vehicle):
        """Relinquish an outbound transaction after recovery takes ownership."""
        self.pad_clear.discard(vehicle)
        return self.active.pop(('LAUNCH', vehicle), None)

    def cancel_pending(self, op, vehicle):
        self.pending.pop((op, vehicle), None)

    def cancel_unstarted(self, op, vehicle):
        """Cancel only when the caller has verified the aircraft never started."""
        self.pad_clear.discard(vehicle)
        return self.active.pop((op, vehicle), None)

    def observe(self, vehicle, position, *, landed=False, disarmed=False):
        released = []
        for key, req in list(self.active.items()):
            if req.vehicle != vehicle:
                continue
            if (req.op == 'LAUNCH' and vehicle not in self.pad_clear and
                    math.dist(position, (*self.pads[vehicle], 0.)) >= 22.):
                self.pad_clear.add(vehicle)
                released.extend((req.op, r) for r in self.resources(req) if r.startswith(('pad:', 'climb:')))
            clear = (req.op == 'LAUNCH' and position[0] >= -560. and
                     math.dist(position[:2], (-575., 31.)) >= 22.)
            on_pad = (req.op == 'LANDING' and landed and disarmed and
                      math.dist(position[:2], self.pads[vehicle]) <= 2.)
            if clear or on_pad:
                released.extend((req.op, resource) for resource in self.resources(req)
                                if req.op != 'LAUNCH' or not resource.startswith(('pad:', 'climb:')))
                self.pad_clear.discard(vehicle)
                del self.active[key]
                if req.op == 'LANDING':
                    self.recovery_priority.discard(vehicle)
        return released
