"""Offline contract for the P1.5 1 km configuration."""
from pathlib import Path

from uavx.config import load_mission_config

CONFIG = Path(__file__).resolve().parents[3] / 'config/p1_5_detector_search.yaml'


def test_p1_5_1km_yaml_uses_manifest_origin():
    cfg = load_mission_config(str(CONFIG))
    assert cfg.flight_backend.local_frame == 'manifest_origin'
    assert cfg.flight_backend.fleet_safety['enforce_min_separation'] is True


def test_p1_5_allotted_time_meets_the_legal_endurance_budget():
    """mission.allotted_time_s is OUR flight-clock cap, same rule as P1.4."""
    from uavx.config import MISSION_MAX_DURATION_S
    from uavx.flight.search_sweep import SearchSweep

    cfg = load_mission_config(str(CONFIG))
    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    endurance_s = cfg.safety.battery.uav_max_flight_time_s
    assert sweep.endurance_sim_s == 0.0
    legal_budget_s = endurance_s * (1.0 - sweep.endurance_reserve_fraction)
    assert cfg.mission.allotted_time_s >= legal_budget_s
    assert cfg.mission.allotted_time_s <= endurance_s
    assert cfg.mission.allotted_time_s <= MISSION_MAX_DURATION_S
    assert legal_budget_s <= cfg.mission.rth_deadline_s < cfg.mission.allotted_time_s



def test_p1_5_one_uav_yaml_constructs_with_enforce_min_separation(tmp_path):
    """P1.5 is a one-UAV detector card. enforce_min_separation stays on for
    multi-UAV reuse, but must not force fleet_frame_routes (which rejects N=1)."""
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_phase2f_multi_uav import fleet_manifest

    cfg = load_mission_config(str(CONFIG))
    cfg.logging.output_dir = str(tmp_path / "metrics")
    cfg.perception.camera_pipeline_enabled = False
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
