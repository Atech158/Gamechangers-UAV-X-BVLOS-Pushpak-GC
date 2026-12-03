"""Seeded physical observations only; mission decisions belong to uavx."""
import math
import random
from uavx.flight.search_sweep import footprint_m


def spawn_targets(seed, count, bounds, spawn_until_s):
    rng = random.Random(seed)
    xmin, xmax, ymin, ymax = bounds
    return [dict(id=i, x=rng.uniform(xmin, xmax), y=rng.uniform(ymin, ymax),
                 spawn_s=rng.uniform(0, spawn_until_s)) for i in range(count)]


def visible(target, state, now, hfov_rad, aspect):
    if now < target['spawn_s'] or state.relative_altitude_m <= 0:
        return False
    width, height = footprint_m(state.relative_altitude_m, hfov_rad, aspect)
    return abs(target['x'] - state.local_x_m) <= width / 2 and abs(target['y'] - state.local_y_m) <= height / 2


def linked(points, source, gcs, radius):
    """Reachability through provided relay nodes, using a 3-D range gate."""
    pending, seen = [source], set()
    while pending:
        name = pending.pop()
        if name in seen:
            continue
        seen.add(name)
        if math.dist(points[name], gcs) <= radius:
            return True
        pending.extend(other for other in sorted(points) if other not in seen and
                       math.dist(points[name], points[other]) <= radius)
    return False


class MockRadio:
    """Seeded radio delivery queue; callers supply relay positions for each send."""
    def __init__(self, radius, seed, *, loss_probability=0., delay_s=0.):
        if radius <= 0 or not 0. <= loss_probability <= 1. or delay_s < 0:
            raise ValueError('invalid radio settings')
        self.radius = radius
        self.rng = random.Random(seed)
        self.loss_probability, self.delay_s = loss_probability, delay_s
        self.pending = []

    def send(self, source, payload, now, relays, gcs):
        if not linked(relays, source, gcs, self.radius) or self.rng.random() < self.loss_probability:
            return False
        self.pending.append((now + self.delay_s, payload))
        return True

    def receive(self, now):
        ready = [payload for when, payload in self.pending if when <= now]
        self.pending = [(when, payload) for when, payload in self.pending if when > now]
        return ready
