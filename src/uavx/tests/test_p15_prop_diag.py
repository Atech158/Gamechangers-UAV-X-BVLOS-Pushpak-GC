"""Offline tests; no flight runtime or simulator."""
import importlib.util
import math
import sys
from pathlib import Path

import pytest

path = Path(__file__).resolve().parents[3] / 'scripts/p15_prop_diag.py'
spec = importlib.util.spec_from_file_location('p15_prop_diag', path)
diag = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = diag
spec.loader.exec_module(diag)


def scene():
    types = ['survivor', 'wreckage', 'tent', 'crate', 'signal_fire']
    return {'format': 'pushpak-webots-scene/1', 'source': {'roi_types': types},
            'models': [{'name': f'site_{i}', 'pose': [i * 30, i * 20, 0]} for i in range(5)]}


def test_hovers_and_passes():
    s = scene()
    points = diag.generate_waypoints(s, (-100, 200, -100, 200))
    assert len(points) == 16
    for target, coord in diag.sites_from_scene(s).items():
        hovers = [p for p in points if p.kind == 'hover' and p.target == target]
        assert [p.altitude_agl_m for p in hovers] == [15, 20, 25]
        assert all((p.x, p.y) == coord[:2] and p.dwell_s == 10 for p in hovers)
    for target in ('tent', 'wreckage'):
        start, end = [p for p in points if p.target == target and p.kind.startswith('pass_')]
        x, y, _ = diag.sites_from_scene(s)[target]
        assert math.isclose(abs((end.x-start.x)*(start.y-y)-(start.x-x)*(end.y-start.y)) / math.hypot(end.x-start.x, end.y-start.y), 12)
        assert start.speed_mps == end.speed_mps == 2
        assert start.altitude_agl_m == end.altitude_agl_m == 20


def test_no_safe_pass_rejected():
    with pytest.raises(ValueError, match='no safe offset pass'):
        diag.generate_waypoints(scene(), (-1, 100, -1, 100), pass_half_length=200)


def test_outside_rejected():
    with pytest.raises(ValueError, match='outside safe geofence'):
        diag.generate_waypoints(scene(), (-1, 50, -1, 100))


def test_bad_scene_rejected():
    s = scene()
    s['source']['roi_types'][0] = 'tent'
    with pytest.raises(ValueError):
        diag.sites_from_scene(s)


def test_chooses_other_side_near_fence():
    points = diag.generate_waypoints(scene(), (-50, 100, -100, 100))
    assert all(-50 <= p.x <= 100 and -100 <= p.y <= 100 for p in points)
