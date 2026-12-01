"""Offline configuration contract; no simulator or vehicle is started."""
from pathlib import Path

import pytest
import yaml

from uavx.config import load_mission_config
from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.flight.search_sweep import SearchSweep

CONFIG = Path(__file__).resolve().parents[3] / 'config/p1_9_resilience.yaml'
P1_6_CONFIG = CONFIG.with_name('p1_6_aruco_confirm.yaml')


def test_alignment_with_p1_6():
    raw = yaml.safe_load(CONFIG.read_text())
    reference = yaml.safe_load(P1_6_CONFIG.read_text())
    for path, expected in [
        (('mission', 'allotted_time_s'), 1200.0),
        (('mission', 'rth_deadline_s'), 900.0),
        (('flight_backend', 'local_frame'), 'manifest_origin'),
        (('flight_backend', 'fleet_safety', 'base_layer_alt_m'), 15.0),
        (('perception', 'verify_max_alt_m'), 16.5),
    ]:
        actual, aligned = raw, reference
        for key in path:
            actual, aligned = actual[key], aligned[key]
        assert actual == expected
        assert actual == aligned


def test_manifest_geometry_and_safety_contract():
    raw = yaml.safe_load(CONFIG.read_text())
    cfg = load_mission_config(str(CONFIG))
    sweep_cfg = raw['flight_backend']['search_sweep']
    assert 'extent' not in sweep_cfg
    assert 'coverage_extent' not in raw['perception']
    sweep = SearchSweep.from_dict(sweep_cfg)
    assert sweep.area({'mission_extent_enu': [-600, 510, -500, 500]}) == (-600, 510, -500, 500)
    with pytest.raises(ValueError, match='no search area'):
        sweep.area({})
    fence = cfg.safety.geofence
    assert (fence.min_x_m, fence.max_x_m, fence.min_y_m, fence.max_y_m) == (-650, 520, -520, 520)
    assert cfg.gcs.local_x_m == -615
    assert cfg.safety.min_separation_m == 20
    assert cfg.safety.battery.critical_rth_percent == 20
    assert cfg.planner.enforce_plan_budget is True
    assert cfg.flight_backend.fleet_safety['enforce_min_separation'] is True
    assert cfg.flight_backend.fleet_safety['prearm_enforce_min_separation'] is False
    assert cfg.flight_backend.fleet_safety['abort_on_pre_takeoff_telemetry_stale'] is False
    defaults = FleetSafetyConfig()
    assert defaults.prearm_enforce_min_separation is True
    assert defaults.abort_on_pre_takeoff_telemetry_stale is True
