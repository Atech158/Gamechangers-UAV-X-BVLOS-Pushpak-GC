"""Conservative offline horizontal transition planning; no flight commands are issued.

Tracks are disjoint for their entire length, including position error. This stronger
condition makes a stopped vehicle safe at any point on its assigned track.
"""
from dataclasses import dataclass
import math
from typing import Tuple

from uavx.flight.fleet_safety import _segment_distance


@dataclass(frozen=True)
class Vehicle:
    name: str
    sysid: int
    port: int
    pad: Tuple[float, float]
    waypoint: Tuple[float, float]


@dataclass(frozen=True)
class Plan:
    vehicles: tuple
    min_separation_m: float
    position_error_m: float
    altitude_m: float
    ceiling_m: float
    speed_mps: float
    step_s: float
    hold_s: float


def validate_plan(plan, *, enforce_plan_budget=True):
    """Validate identities, complete tracks, and every simultaneous stepped position.

    Segment checks also cover motion between samples and arbitrary stalls, not just
    the nominal samples. A vehicle is considered airborne from launch until landing.
    """
    problems = []
    vs = plan.vehicles
    if not 1 <= len(vs) <= 10:
        problems.append('fleet size must be between 1 and 10')
    for attr in ('name', 'sysid', 'port'):
        vals = [getattr(v, attr) for v in vs]
        if len(set(vals)) != len(vals):
            problems.append('duplicate ' + attr)
    if any(not v.name or not isinstance(v.sysid, int) or not 1 <= v.sysid <= 255 or
           not isinstance(v.port, int) or not 1 <= v.port <= 65535 for v in vs):
        problems.append('invalid identity or port')
    scalars = (plan.min_separation_m, plan.position_error_m, plan.altitude_m,
               plan.ceiling_m, plan.speed_mps, plan.step_s, plan.hold_s)
    if not all(math.isfinite(x) for x in scalars) or min(scalars) < 0 or not all(
            x > 0 for x in (plan.min_separation_m, plan.altitude_m, plan.ceiling_m, plan.speed_mps, plan.step_s)):
        return problems + ['invalid motion or safety parameters']
    if plan.altitude_m > plan.ceiling_m:
        problems.append('altitude exceeds ceiling')
    for v in vs:
        if any(p is None or len(p) != 2 or not all(math.isfinite(x) for x in p)
               for p in (v.pad, v.waypoint)):
            problems.append(f'{v.name}: missing or invalid pad/waypoint')
    if problems:
        return problems
    if not enforce_plan_budget:
        return problems
    need = plan.min_separation_m + 2 * plan.position_error_m
    for i, a in enumerate(vs):
        for b in vs[i + 1:]:
            if _segment_distance(a.pad, a.waypoint, b.pad, b.waypoint) < need:
                problems.append(f'{a.name}/{b.name}: tracks violate horizontal separation {need:g} m')
    if problems:
        return problems
    for _, states in steps(plan):
        active = [(v, p) for v, p in states.items() if p is not None]
        for i, (a, p) in enumerate(active):
            for b, q in active[i + 1:]:
                if math.dist(p[:2], q[:2]) < need - 1e-9:
                    return problems + [f'{a}/{b}: stepped separation violation']
    return problems


def make_plan(vehicles, *, min_separation_m, position_error_m, altitude_m, ceiling_m,
              speed_mps, step_s, hold_s=0, enforce_plan_budget=True):
    plan = Plan(tuple(sorted(vehicles, key=lambda v: (v.sysid, v.name))), min_separation_m,
                position_error_m, altitude_m, ceiling_m, speed_mps, step_s, hold_s)
    problems = validate_plan(plan, enforce_plan_budget=enforce_plan_budget)
    if problems:
        raise ValueError('; '.join(problems))
    return plan


def steps(plan, fault=None):
    """Yield bounded discrete states; fault=(name, phase) aborts with all others held.

    The final yielded phase is ABORT on fault. No further launches or landings are
    authorized; actual emergency response requires the existing live safety system.
    """
    states = {v.name: None for v in plan.vehicles}
    def move(v, start, end, phase):
        distance = math.dist(start, end)
        count = max(1, math.ceil(distance / (plan.speed_mps * plan.step_s)))
        for k in range(1, count + 1):
            t = k / count
            states[v.name] = tuple(a + (b-a)*t for a, b in zip(start, end))
            yield phase, dict(states)
            if fault == (v.name, phase) and k >= max(1, count // 2):
                yield 'ABORT', dict(states)
                return
    def segment(v, a, b, phase):
        yield from move(v, a, b, phase)
    for v in plan.vehicles:
        ground = (*v.pad, 0.0); top = (*v.pad, plan.altitude_m); target = (*v.waypoint, plan.altitude_m)
        for a, b, phase in ((ground, top, 'TAKEOFF'), (top, target, 'TRANSIT')):
            for event in segment(v, a, b, phase):
                yield event
                if event[0] == 'ABORT': return
    for _ in range(math.ceil(plan.hold_s / plan.step_s)):
        yield 'HOLD', dict(states)
    for v in reversed(plan.vehicles):
        target = (*v.waypoint, plan.altitude_m); top = (*v.pad, plan.altitude_m); ground = (*v.pad, 0.0)
        for a, b, phase in ((target, top, 'RTL'), (top, ground, 'LANDING')):
            for event in segment(v, a, b, phase):
                yield event
                if event[0] == 'ABORT': return
        states[v.name] = None
        yield 'LANDED', dict(states)
