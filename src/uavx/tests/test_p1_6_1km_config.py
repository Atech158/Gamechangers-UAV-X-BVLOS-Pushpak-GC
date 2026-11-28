"""Offline contract for the P1.6 1 km configuration."""
from pathlib import Path

import pytest
import yaml

from uavx.config import load_mission_config
from uavx.flight.search_sweep import SearchSweep

CONFIG = Path(__file__).resolve().parents[3] / 'config/p1_6_aruco_confirm.yaml'


def test_p1_6_config_uses_manifest_geometry_and_preserves_safety():
    raw = yaml.safe_load(CONFIG.read_text())
    cfg = load_mission_config(str(CONFIG))
    assert 'extent' not in raw['flight_backend']['search_sweep']
    assert 'coverage_extent' not in raw['perception']
    sweep = SearchSweep.from_dict(raw['flight_backend']['search_sweep'])
    roi = {'mission_extent_enu': [-600, 510, -500, 500]}
    assert sweep.area(roi) == (-600, 510, -500, 500)
    with pytest.raises(ValueError, match='no search area'):
        sweep.area({})
    gf = cfg.safety.geofence
    assert (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m) == (-650, 520, -520, 520)
    assert cfg.gcs.local_x_m == -615
    assert cfg.safety.min_separation_m == 20
    assert cfg.planner.enforce_plan_budget is True
    assert cfg.perception.camera_pipeline_enabled and cfg.perception.low_alt_verification
    assert cfg.perception.verify_max_alt_m == 15
    assert cfg.perception.aruco_dict_name == 'DICT_4X4_50'
    assert cfg.perception.confirm_frames == 2
    assert not cfg.search.fleet_frame_routes
    assert cfg.flight_backend.fleet_safety['enforce_min_separation'] is True
    assert cfg.flight_backend.local_frame == 'manifest_origin'
    assert cfg.flight_backend.fleet_safety['prearm_enforce_min_separation'] is False
    assert cfg.flight_backend.fleet_safety['abort_on_pre_takeoff_telemetry_stale'] is False

    assert cfg.mission.allotted_time_s >= 840.0
    assert cfg.mission.allotted_time_s <= cfg.safety.battery.uav_max_flight_time_s
    assert cfg.mission.rth_deadline_s < cfg.mission.allotted_time_s
    assert cfg.mission.rth_deadline_s >= cfg.safety.battery.uav_max_flight_time_s * (1.0 - 0.25)
    # Confirmation search must not cruise above verify_max_alt_m; otherwise high-alt
    # sightings are not confirmable and the vehicle can stay on the 20 m layer for the
    # whole sortie (P1.6-1UAV-ARUCO-01).
    assert cfg.flight_backend.fleet_safety['base_layer_alt_m'] <= cfg.perception.verify_max_alt_m
