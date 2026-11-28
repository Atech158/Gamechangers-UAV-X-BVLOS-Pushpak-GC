"""Offline preflight and fail-closed tests; no flight or simulator."""
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('p15_prop_diag_run', ROOT / 'scripts/p15_prop_diag_run.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
from uavx.config import load_mission_config
from uavx.flight.search_sweep import SearchSweep


def scene():
    types = ['survivor', 'wreckage', 'tent', 'crate', 'signal_fire']
    return {'format': 'pushpak-webots-scene/1', 'source': {'roi_types': types},
            'models': [{'name': f'site_{i}', 'pose': [i * 30, i * 20, 0]} for i in range(5)]}


def config():
    return load_mission_config(str(ROOT / 'config/p1_5_detector_search_v2.yaml'))


def test_preflight_counts_holds_and_checks_budget():
    c = config()
    points, estimate = module.validate_route(scene(), c, (0, 0))
    assert len(points) == 16
    assert estimate['search_lower_bound_s'] >= 120
    assert estimate['estimated_endurance_s'] > estimate['search_lower_bound_s']
    c.flight_backend.search_sweep['max_search_sim_s'] = 1
    with pytest.raises(ValueError, match='search budget'):
        module.validate_route(scene(), c, (0, 0))


def test_rejects_altitude_and_outside_pad():
    c = config()
    c.flight_backend.max_altitude_m = 24
    with pytest.raises(ValueError, match='altitude'):
        module.validate_route(scene(), c, (0, 0))
    with pytest.raises(ValueError, match='pad outside'):
        module.validate_route(scene(), config(), (10000, 0))


def test_scored_config_refuses_route_setting():
    sweep = dict(config().flight_backend.search_sweep, diag_route=[(1, 2)])
    with pytest.raises(ValueError, match='Unknown search_sweep setting'):
        SearchSweep.from_dict(sweep)


def test_mission_runner_rejects_diagnostic_cli_and_entry_refuses_live(tmp_path):
    scene_path = tmp_path / 'scene.json'
    scene_path.write_text(json.dumps(scene()))
    runner = subprocess.run([sys.executable, str(ROOT / 'scripts/run_swarm_mission.py'),
                             '--config', str(ROOT / 'config/p1_5_detector_search_v2.yaml'),
                             '--diag-route', str(scene_path)], capture_output=True, text=True)
    assert runner.returncode != 0 and 'unrecognized arguments: --diag-route' in runner.stderr
    diag = subprocess.run([sys.executable, str(ROOT / 'scripts/p15_prop_diag_run.py'),
                           '--scene', str(scene_path), '--pad', '0', '0'], capture_output=True, text=True)
    assert diag.returncode != 0 and '--dry-check' in diag.stderr
