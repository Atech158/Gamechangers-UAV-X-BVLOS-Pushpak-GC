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
    assert cfg.perception.verify_max_alt_m == 16.5
    assert cfg.flight_backend.fleet_safety['base_layer_alt_m'] == 15.0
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


def test_p1_6_one_uav_yaml_constructs_with_enforce_min_separation(tmp_path):
    """P1.6 is a one-UAV ArUco card. enforce_min_separation stays on for
    multi-UAV reuse, but must not force fleet_frame_routes (which rejects N=1)."""
    from uavx.config import load_mission_config
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_phase2f_multi_uav import fleet_manifest
    from pathlib import Path as P
    cfg_path = P(__file__).resolve().parents[3] / "config/p1_6_aruco_confirm.yaml"
    cfg = load_mission_config(str(cfg_path))
    cfg.logging.output_dir = str(tmp_path / "metrics")
    # camera stays on: low_alt_verification requires it
    if hasattr(cfg.perception, "object_detection_enabled"):
        cfg.perception.object_detection_enabled = False
    pads = {0: {"spawn": {"enu": [-606.0, -15.0, 0.195, 0, 0, 0.04]}}}
    orch = SwarmOrchestrator(
        config=cfg, sim_mode="sitl", is_smoke_test=True,
        custom_log_dir=str(tmp_path / "run"),
        uavsim_manifest=fleet_manifest(n=1, overrides=pads),
    )
    assert len(orch.uavsim_vehicles) == 1
    assert orch.fleet_safety_cfg.enforce_min_separation is True
    assert getattr(orch, "fleet_frame_routes", None) in (None, {})


def test_fleet_routes_refuse_low_alt_verification(tmp_path):
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_p1_4_fleet_search_executor import cfg_for
    cfg = cfg_for(tmp_path)
    cfg.perception.low_alt_verification = True
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    with pytest.raises(ValueError, match='fleet_frame_routes with perception.low_alt_verification'):
        orch._plan_fleet_frame_routes(cfg, cfg.flight_backend)
