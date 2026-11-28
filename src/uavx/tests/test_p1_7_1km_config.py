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
