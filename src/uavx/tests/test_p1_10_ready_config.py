"""Offline checks for the blocked P1.10 fleet and bounded-segment candidates."""
from pathlib import Path

import pytest
import yaml

from uavx.config import load_mission_config
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_multi_uav import fleet_manifest

CONFIG = Path('config/p1_10_ten_uav_1km.yaml')
SEGMENT = (-575.0, -525.0, -44.0, 44.0)


def manifest_1km():
    """Translate the existing six-metre pad fixture into the 1 km GCS frame."""
    manifest = fleet_manifest(n=10)
    manifest['gcs']['pose_enu'][0] = -615.0
    manifest['roi'] = {'size_m': [1000, 1000], 'mission_extent_enu': [-500, 500, -500, 500]}
    for vehicle in manifest['vehicles']:
        vehicle['spawn']['enu'][0] -= 250.0
    return manifest


def construct(cfg, tmp_path):
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    return SwarmOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
                             custom_log_dir=str(tmp_path / 'run'), uavsim_manifest=manifest_1km())


def test_explicit_fleet_low_alt_verification_is_rejected(tmp_path):
    cfg = load_mission_config('config/p1_10_full_campaign.yaml')
    assert cfg.search.fleet_frame_routes and cfg.perception.low_alt_verification
    with pytest.raises(ValueError, match='fleet_frame_routes with perception.low_alt_verification is not validated'):
        construct(cfg, tmp_path)


def test_bounded_candidate_settings():
    raw = yaml.safe_load(CONFIG.read_text())
    cfg = load_mission_config(str(CONFIG))
    assert tuple(raw['flight_backend']['search_sweep']['extent']) == (-560.0, -340.0, -30.0, 30.0)
    assert 'coverage_extent' not in raw['perception']
    assert cfg.search.fleet_frame_routes and not cfg.perception.low_alt_verification
    assert cfg.flight_backend.fleet_safety['base_layer_alt_m'] == 15.0
    assert cfg.perception.verify_max_alt_m == 16.5 >= 15.0
    assert cfg.perception.camera_pipeline_enabled and cfg.perception.confirm_frames == 2
    assert cfg.perception.detect_max_pose_age_s == 1.5
    assert cfg.flight_backend.uavsim_vehicles == ','.join(map(str, range(1, 11)))
    assert cfg.flight_backend.search_sweep['relays'] == 2
    assert cfg.gcs.comm_range_m == 20 and cfg.comms.max_range_m == 100
    assert cfg.safety.min_separation_m == 20 and cfg.flight_backend.fleet_safety['enforce_min_separation']
    assert cfg.planner.enforce_plan_budget
    gf = cfg.safety.geofence
    assert (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m) == (-650, 520, -520, 520)
    assert cfg.safety.battery.uav_max_flight_time_s == 1200


def test_bounded_candidate_is_not_yet_plannable(tmp_path):
    cfg = load_mission_config(str(CONFIG))
    cfg.flight_backend.fleet_safety.update(staged_departure=False, departure='staged_holds')
    cfg.flight_backend.search_sweep['extent'] = SEGMENT
    with pytest.raises(ValueError, match='area too narrow for separated strips'):
        construct(cfg, tmp_path)


def test_wider_candidate_continues_after_endurance_warning(tmp_path, caplog):
    cfg = load_mission_config(str(CONFIG))
    cfg.flight_backend.fleet_safety.update(staged_departure=False, departure='staged_holds')
    cfg.flight_backend.search_sweep['extent'] = [-600, -400, -60, 60]
    construct(cfg, tmp_path)
    assert 'Predictive search endurance budget is advisory' in caplog.text
