#!/usr/bin/env python3
"""DIAGNOSTIC HARNESS - NOT A MISSION RUN - reads seeded scene coordinates.

Offline route design only: flight control and camera capture are not implemented.
Never feed this route or scene data to a mission runtime or scored run.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path


@dataclass(frozen=True)
class Waypoint:
    kind: str
    target: str
    x: float
    y: float
    altitude_agl_m: float
    dwell_s: float = 0.0
    speed_mps: float = 5.0


def sites_from_scene(scene):
    """Match the generator's indexed site labels to its declared ROI type ordering."""
    if scene.get('format') != 'pushpak-webots-scene/1':
        raise ValueError('unexpected scene format')
    types = scene['source']['roi_types']
    required = ('tent', 'wreckage', 'crate', 'survivor')
    if len(set(types)) != len(types) or any(types.count(t) != 1 for t in required):
        raise ValueError('scene must declare each diagnostic target exactly once')
    models = scene['models']
    out = {}
    for target in required:
        name = f'site_{types.index(target)}'
        matching = [m for m in models if m.get('name') == name]
        if len(matching) != 1:
            raise ValueError(f'expected one {name}')
        pose = matching[0]['pose']
        if len(pose) < 3 or not all(math.isfinite(float(v)) for v in pose[:3]):
            raise ValueError(f'invalid pose for {name}')
        out[target] = tuple(float(v) for v in pose[:3])
    return out


def generate_waypoints(scene, bounds, altitudes=(15.0, 20.0, 25.0), offset=12.0, pass_half_length=20.0):
    """Make hovers and offset passes; reject any route outside the supplied safe rectangle.

    Bounds include the chosen operational geofence margin. The safe rectangle is convex,
    so straight segments between these checked points also remain in it.
    """
    xmin, xmax, ymin, ymax = map(float, bounds)
    if not all(math.isfinite(v) for v in (xmin, xmax, ymin, ymax, offset, pass_half_length)) or xmin >= xmax or ymin >= ymax or offset <= 0 or pass_half_length <= 0:
        raise ValueError('invalid route bounds or pass geometry')
    if len(altitudes) != 3 or not all(math.isfinite(float(z)) and float(z) > 0 for z in altitudes):
        raise ValueError('invalid hover altitudes')
    sites = sites_from_scene(scene)
    waypoints = []
    def inside(x, y):
        return xmin <= x <= xmax and ymin <= y <= ymax
    for target in ('tent', 'wreckage', 'crate', 'survivor'):
        x, y, _ = sites[target]
        if not inside(x, y):
            raise ValueError(f'{target} outside safe geofence')
        waypoints.extend(Waypoint('hover', target, x, y, float(z), 10.0) for z in altitudes)
    for target in ('tent', 'wreckage'):
        x, y, _ = sites[target]
        # Try both sides and both axes; never clip a pass and silently change its offset.
        candidates = [((x + sign * offset, y - pass_half_length), (x + sign * offset, y + pass_half_length)) for sign in (1, -1)]
        candidates += [((x - pass_half_length, y + sign * offset), (x + pass_half_length, y + sign * offset)) for sign in (1, -1)]
        line = next(((a, b) for a, b in candidates if inside(*a) and inside(*b)), None)
        if line is None:
            raise ValueError(f'no safe offset pass for {target}')
        for kind, (px, py) in zip(('pass_start', 'pass_end'), line):
            waypoints.append(Waypoint(kind, target, px, py, 20.0, speed_mps=2.0))
    return waypoints


def route_time_lower_bound(route, pad, transit_speed_mps):
    """Optimistic flight-time bound, including the return, but excluding climb/landing.

    This is only a rejection test: passing it does not establish that a route
    fits the battery budget. Pass-end legs retain the requested pass speed.
    """
    speed = float(transit_speed_mps)
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('invalid transit speed')
    xy = tuple(map(float, pad))
    if len(xy) != 2 or not all(math.isfinite(v) for v in xy):
        raise ValueError('invalid pad')
    start = xy
    elapsed = 0.0
    for point in route:
        target = (float(point.x), float(point.y))
        pass_speed = float(point.speed_mps)
        dwell = float(point.dwell_s)
        if not all(math.isfinite(v) for v in (*target, pass_speed, dwell)) or pass_speed <= 0 or dwell < 0:
            raise ValueError('invalid waypoint')
        elapsed += math.dist(xy, target) / (min(speed, pass_speed) if point.kind == 'pass_end' else speed)
        elapsed += dwell
        xy = target
    return elapsed + math.dist(xy, start) / speed


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scene', required=True, help='scorer-only scene JSON; offline diagnostic use only')
    p.add_argument('--bounds', nargs=4, type=float, required=True, metavar=('MIN_X', 'MAX_X', 'MIN_Y', 'MAX_Y'))
    p.add_argument('--dry-check', action='store_true', required=True, help='validate geometry only; never command a vehicle')
    a = p.parse_args(argv)
    scene = json.loads(Path(a.scene).read_text())
    route = generate_waypoints(scene, a.bounds)
    print(f'DIAGNOSTIC HARNESS - NOT A MISSION RUN: dry check passed; {len(route)} points, 12 hovers and 2 offset passes. Flight execution is not implemented.')
    return 0


async def execute_route(driver, route):
    """Exercise the route through an injected, safety-supervised flight adapter.

    The adapter owns takeoff, live safety, camera, recovery and landing. This
    function is deliberately not exposed by the CLI until such an adapter is
    integrated with the mission supervisor.
    """
    airborne = False
    try:
        await driver.start()
        airborne = True  # takeoff can fail after the vehicle leaves the ground
        await driver.takeoff()
        for point in route:
            await driver.check_safety()
            await driver.goto(point)
            await driver.check_safety()
            if point.dwell_s:
                await driver.dwell(point.dwell_s)
                await driver.check_safety()
    finally:
        try:
            if airborne:
                await driver.recover_and_land()
        finally:
            await driver.close()


if __name__ == '__main__':
    raise SystemExit(main())
