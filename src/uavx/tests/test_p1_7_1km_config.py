"""Offline contract for the P1.7 1 km configuration."""
from pathlib import Path

import pytest
import yaml

from uavx.competition import EvaluationParams, apply_evaluation_params, gcs_direct_range_findings
from uavx.config import load_mission_config
from uavx.flight.search_sweep import SearchSweep

CONFIG = Path(__file__).resolve().parents[3] / 'config/p1_7_multihop_1km.yaml'


def test_p1_7_config_uses_manifest_geometry_and_preserves_safety():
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
    assert cfg.perception.aruco_dict_name == 'DICT_4X4_50'
    assert cfg.perception.confirm_frames == 2
    assert not cfg.search.fleet_frame_routes
    assert cfg.flight_backend.local_frame == 'manifest_origin'
    assert cfg.mission.allotted_time_s == 1200.0
    assert cfg.mission.rth_deadline_s == 900.0
    assert cfg.flight_backend.fleet_safety['enforce_min_separation'] is True
    assert cfg.flight_backend.fleet_safety['prearm_enforce_min_separation'] is False
    assert cfg.flight_backend.fleet_safety['abort_on_pre_takeoff_telemetry_stale'] is False

    assert raw["flight_backend"]["uavsim_vehicles"] == "2"
    assert sweep.relays == 1
    assert sweep.relay_comm_range_m == 0.0
    assert sweep.relay_safety_margin == 0.9


def test_direct_gcs_radius_is_a_distinct_explicit_field_not_conflated_with_r_comm():
    """
    uavx.config.GCSConfig.comm_range_m and uavx.competition.CLARIFIED_DIRECT_GCS_RANGE_M (the organizer-REPORTED
    20 m direct-GCS radius) are a rule separate from inter-UAV R_COMM (comms.max_range_m, 100 m). This phase's
    config now sets gcs.comm_range_m to the clarified 20 m: flight/relay_plan.py's chain_stations/plan_relays
    take a GCS-specific cutoff and hold only the GCS-facing station to it, so tightening this value no longer
    makes the relay planner accept a station the reporting layer (uavx.reporting.link.ReportLink, which enforces
    the same separate cutoff - see test_p1_7_multihop_gcs_link.py) would then reject on the final hop. See
    P1_7_GCS_LINK_REPORT.md and test_p1_7_multihop_relay_gcs_cutoff.py for the relay-planner side of this.
    """
    cfg = load_mission_config(str(CONFIG))
    assert cfg.gcs.comm_range_m == 20.0 != cfg.comms.max_range_m == 100.0
    findings = gcs_direct_range_findings(cfg.gcs.comm_range_m)
    assert findings == []       # already at the clarified 20 m

    gcs_range_before = cfg.gcs.comm_range_m
    apply_evaluation_params(EvaluationParams(r_safe_m=20.0, r_comm_m=50.0, t_max_battery_s=1200.0), cfg)
    assert cfg.comms.max_range_m == 50.0
    assert cfg.gcs.comm_range_m == gcs_range_before      # R_COMM must never flow into the direct-GCS radius

def test_p1_7_two_uav_constructs_without_fleet_routes_and_lowers_gcs_facing_relay(tmp_path):
    """1 searcher + 1 relay, official 6 m pads, low-alt verification, in-flight separation.

    Must not auto-enter fleet_frame_routes (that pairing is still refused). The GCS-facing
    relay — the vehicle on the pad nearer the GCS — holds min_layer_alt_m (15 m) so the
    3-D 20 m GCS hop can be planned; the searcher stays on the 20 m base layer.
    """
    from uavx.config import load_mission_config
    from uavx.flight.relay_plan import plan_relays, assign_roles, horizontal_reach_m
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_phase2f_multi_uav import fleet_manifest
    from uavx.flight.search_sweep import SearchSweep

    cfg = load_mission_config(str(CONFIG))
    cfg.logging.output_dir = str(tmp_path / "metrics")
    if hasattr(cfg.perception, "object_detection_enabled"):
        cfg.perception.object_detection_enabled = False
    pads = {
        0: {"spawn": {"enu": [-606.0, -15.0, 0.06, 0, 0, 0]}},
        1: {"spawn": {"enu": [-606.0, -9.0, 0.06, 0, 0, 0]}},
    }
    orch = SwarmOrchestrator(
        config=cfg, sim_mode="sitl", is_smoke_test=True,
        custom_log_dir=str(tmp_path / "run"),
        uavsim_manifest=fleet_manifest(n=2, overrides=pads),
    )
    assert len(orch.uavsim_vehicles) == 2
    assert getattr(orch, "fleet_frame_routes", None) in (None, {})
    assert orch.fleet_safety_cfg.enforce_min_separation is True

    gcs_xy = (cfg.gcs.local_x_m, cfg.gcs.local_y_m)
    relays, searchers = assign_roles(orch.fleet_identities, 1, gcs_xy)
    assert len(relays) == 1 and len(searchers) == 1
    # UAV1 at (-606, -9) is closer to GCS (-615, 0) than UAV0 at (-606, -15).
    assert relays[0].name.endswith("_1") or relays[0].sysid == 2
    relay_alt = orch.altitude_plan.altitude(relays[0].name)
    search_alt = orch.altitude_plan.altitude(searchers[0].name)
    assert relay_alt == pytest.approx(orch.fleet_safety_cfg.min_layer_alt_m)
    assert search_alt == pytest.approx(cfg.flight_backend.fleet_safety["base_layer_alt_m"])
    assert search_alt - relay_alt + 1e-9 >= orch.fleet_safety_cfg.required_vertical_separation_m

    sweep = SearchSweep.from_dict(cfg.flight_backend.search_sweep)
    gf = cfg.safety.geofence
    gcs = (cfg.gcs.local_x_m, cfg.gcs.local_y_m, cfg.gcs.local_z_m)
    area = (gf.min_x_m, gf.max_x_m, gf.min_y_m, gf.max_y_m)
    alts = {v.name: orch.altitude_plan.altitude(v.name) for v in orch.fleet_identities}
    plan = plan_relays(orch.fleet_identities, 1, gcs, area, alts, cfg.comms.max_range_m,
                       sweep.relay_safety_margin, gf, sweep.geofence_margin_m,
                       gcs_comm_range_m=cfg.gcs.comm_range_m)
    assert plan.problems == []
    assert plan.stations
    assert plan.stations[0].distance_to_previous_m <= cfg.gcs.comm_range_m
    assert plan.stations[0].position[2] == pytest.approx(relay_alt)
    # 20 m searcher layer still cannot be the GCS-facing hop (honest residual of that layer).
    reach_20 = horizontal_reach_m(cfg.gcs.comm_range_m * sweep.relay_safety_margin,
                                  cfg.flight_backend.fleet_safety["base_layer_alt_m"] - gcs[2])
    assert reach_20 == 0.0


def test_explicit_fleet_routes_still_refuse_low_alt_verification(tmp_path):
    from uavx.swarm_orchestrator import SwarmOrchestrator
    from uavx.tests.test_p1_4_fleet_search_executor import cfg_for
    cfg = cfg_for(tmp_path)
    cfg.perception.low_alt_verification = True
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    with pytest.raises(ValueError, match="fleet_frame_routes with perception.low_alt_verification"):
        orch._plan_fleet_frame_routes(cfg, cfg.flight_backend)

