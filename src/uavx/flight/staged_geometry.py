"""Offline geometry for serial departures and their reverse recovery.

PROVISIONAL — pending organizer written confirmation.
Only armed aircraft are separation participants. Parked, disarmed aircraft enter the
check when they arm; this engineering interpretation awaits organizer confirmation.
The full R_SAFE and per-aircraft position error are retained for every armed pair.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Sequence

from uavx.flight.fleet_safety import VehicleIdentity


@dataclass(frozen=True)
class StagedGeometry:
    minima: Mapping[str, float]
    required_m: float
    problems: tuple[str, ...]


def _point_segment(p, a, b):
    delta = tuple(y - x for x, y in zip(a, b))
    length2 = sum(x * x for x in delta)
    t = 0.0 if not length2 else max(0.0, min(1.0, sum((x - y) * d for x, y, d in zip(p, a, delta)) / length2))
    return math.dist(p, tuple(x + t * d for x, d in zip(a, delta)))


def generate_staged_holding(fleet, layers, fence, r_safe, position_error, stopping_margin_m, parked=()):
    """Construct a spread-out eastbound fan and verify it; fail closed if it does not fit.

    PROVISIONAL — pending organizer written confirmation. This is a bounded
    construction, not a claim that no other geometry can fit on failure.
    """
    ordered = sorted(fleet, key=lambda v: (v.pad[1], v.pad[0] if v.pad[1] <= 0 else -v.pad[0]))
    if not ordered:
        raise ValueError('empty staged fleet')
    inset = max(1.0, stopping_margin_m)
    x = fence.max_x_m - inset
    bottom, top = fence.min_y_m + inset, fence.max_y_m - inset
    if x <= max(v.pad[0] for v in ordered) or top <= bottom:
        raise ValueError('no room for staged fan')
    step = (top - bottom) / max(1, len(ordered) - 1)
    points = {v.name: (x, bottom + i * step if len(ordered) > 1 else (bottom + top) / 2)
              for i, v in enumerate(ordered)}
    def orient(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
    for i, a in enumerate(ordered):
        for b in ordered[i+1:]:
            pa, pb = points[a.name], points[b.name]
            if (orient(a.pad, pa, b.pad) * orient(a.pad, pa, pb) <= 0 and
                    orient(b.pad, pb, a.pad) * orient(b.pad, pb, pa) <= 0):
                raise ValueError(f'exit tracks cross: {a.name}, {b.name}')
    result = validate_staged_geometry(fleet, layers, points, r_safe, position_error, parked,
                                      stopping_margin_m=stopping_margin_m)
    if result.problems:
        raise ValueError('; '.join(result.problems))
    return points


def validate_staged_geometry(fleet: Sequence[VehicleIdentity], layers: Mapping[str, float],
                             holding: Mapping[str, tuple[float, float]], r_safe: float,
                             position_error: float, parked: Sequence[VehicleIdentity] = (),
                             physical_horizontal_m: float = 2.7, physical_vertical_m: float = 3.0,
                             stopping_margin_m: float = 0.0, *, fence=None,
                             hold_fence_margin_m: float = 0.0) -> StagedGeometry:
    """Conservatively compare each moving segment to all previously held aircraft.

    Launches are in sysid order; reverse recovery has the same pairwise geometry.
    A stalled aircraft may be anywhere on its climb, exit, return or descent segment.
    This static result is not a substitute for live position/path checks.
    """
    required = r_safe + 2 * position_error + stopping_margin_m
    if (not math.isfinite(required) or not math.isfinite(r_safe) or not math.isfinite(position_error)
            or not math.isfinite(stopping_margin_m) or stopping_margin_m < 0 or r_safe <= 0 or position_error < 0):
        raise ValueError("invalid separation budget")
    ordered = sorted(fleet, key=lambda v: v.sysid)
    if len({v.name for v in ordered}) != len(ordered) or len({v.sysid for v in ordered}) != len(ordered):
        raise ValueError("duplicate staged vehicle identity")
    minima = {phase: math.inf for phase in ('arm', 'climb', 'exit', 'hold', 'return', 'landing')}
    problems = []
    if not math.isfinite(hold_fence_margin_m) or hold_fence_margin_m < 0:
        raise ValueError("invalid hold fence margin")
    if fence is not None:
        bounds = (fence.min_x_m, fence.max_x_m, fence.min_y_m, fence.max_y_m)
        if not all(math.isfinite(x) for x in bounds) or bounds[0] >= bounds[1] or bounds[2] >= bounds[3]:
            raise ValueError("invalid geofence")
    # Parked craft remain physical obstacles: radius budget 2.7 m horizontally,
    # or at least 3 m above the pad. Climbs/descents are over the own pad.
    obstacles = list(ordered) + list(parked)
    if not all(math.isfinite(x) and x > 0 for x in (physical_horizontal_m, physical_vertical_m)):
        raise ValueError("invalid physical clearance")
    held = []
    for v in ordered:
        alt = float(layers[v.name])
        hx, hy = holding[v.name]
        if not all(math.isfinite(float(x)) for x in (*v.pad, alt, hx, hy)) or alt <= 0:
            raise ValueError(f"{v.name}: invalid staged geometry")
        if fence is not None and not (fence.min_x_m + hold_fence_margin_m < hx < fence.max_x_m - hold_fence_margin_m
                                      and fence.min_y_m + hold_fence_margin_m < hy < fence.max_y_m - hold_fence_margin_m):
            problems.append(f"{v.name}: staged holding point outside geofence including hold margin")
        pad = (*v.pad, 0.0)
        top = (*v.pad, alt)
        target = (float(hx), float(hy), alt)
        for obstacle in obstacles:
            if obstacle.name == v.name:
                continue
            horizontal = math.dist(v.pad, obstacle.pad)
            if horizontal < physical_horizontal_m:
                problems.append(f"physical: {v.name} climb/landing too close to {obstacle.name} pad")
            if alt < physical_vertical_m and _point_segment(obstacle.pad, v.pad, (float(hx), float(hy))) < physical_horizontal_m:
                problems.append(f"physical: {v.name} exit/return too close to {obstacle.name} pad")
        for other, point in held:
            values = {'arm': math.dist(pad, point), 'climb': _point_segment(point, pad, top),
                      'exit': _point_segment(point, top, target), 'hold': math.dist(target, point)}
            values['return'] = values['exit']
            values['landing'] = values['climb']
            for phase, distance in values.items():
                minima[phase] = min(minima[phase], distance)
                if distance < required:
                    problems.append(f"{phase}: {v.name} and {other} {distance:.2f} m < {required:.2f} m")
        held.append((v.name, target))
    return StagedGeometry(minima, required, tuple(problems))


def predicted_closest_distance(p, velocity, q, other_velocity, horizon_s):
    """Closest distance under constant velocity during the finite look-ahead."""
    if not math.isfinite(horizon_s) or horizon_s < 0:
        raise ValueError("invalid prediction horizon")
    values = (*p, *velocity, *q, *other_velocity)
    if len(values) != 12 or not all(math.isfinite(x) for x in values):
        raise ValueError("invalid position or velocity")
    delta = tuple(a - b for a, b in zip(p, q))
    relative = tuple(a - b for a, b in zip(velocity, other_velocity))
    speed2 = sum(v * v for v in relative)
    t = 0 if not speed2 else max(0, min(horizon_s, -sum(a*b for a,b in zip(delta, relative))/speed2))
    return math.sqrt(sum((a + t*b)**2 for a,b in zip(delta, relative)))
