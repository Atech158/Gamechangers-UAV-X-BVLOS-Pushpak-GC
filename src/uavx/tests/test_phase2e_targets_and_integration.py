"""Phase 2E: dynamic-target state, official evaluation parameters, and optional wiring. Mocked; no simulator."""

import asyncio
import dataclasses
from pathlib import Path

import pytest

from uavx.competition import (
    CompetitionConfigError, EvaluationParams, OFFICIAL_LIMITS, apply_evaluation_params, load_evaluation_params,
)
from uavx.config import PerceptionConfig, PointOfInterest, load_mission_config
from uavx.planner.mission_planner import MissionPlanner
from uavx.planner.target_registry import CoverageGrid, DiscoveredTarget, ReportingState, TargetRegistry, footprint_half_extents
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2d_compliance import SimBackend, VALIDATION_CONFIG, orch_mod, sim_backend, test_manifest  # noqa: F401

EXTENT = (-250.0, 250.0, -250.0, 250.0)


def add(registry, marker=1, uav="U1", t=100.0, pos=(10.0, 20.0), coverage=None):
    return registry.add_detection(marker, f"D{marker}_{uav}", uav, t, pos, 0.8, coverage)


def test_new_target_records_source_time_confidence_and_state():
    target, is_new = add(TargetRegistry())
    assert is_new and target.source == "CAMERA" and target.detected_at_s == 100.0 and target.confidence == 0.8
    assert target.reporting_state == ReportingState.DETECTED and target.first_uav == "U1"


def test_second_detection_of_a_marker_is_not_a_second_target():
    registry = TargetRegistry()
    add(registry)
    target, is_new = add(registry, uav="U2", t=150.0, pos=(10.5, 20.5))
    assert not is_new and len(registry.targets) == 1 and registry.duplicate_observations == 1
    assert target.observers == ["U1", "U2"] and target.first_uav == "U1" and target.detected_at_s == 100.0


def test_sightings_refine_the_position_and_outliers_do_not():
    registry = TargetRegistry(conflict_gate_m=15.0)
    target, _ = add(registry, pos=(10.0, 20.0))
    registry.observe(1, "U1", (10.0, 20.0), 101.0)
    registry.observe(1, "U1", (12.0, 22.0), 102.0)
    assert target.estimated_enu == (11.0, 21.0)
    registry.observe(1, "U2", (90.0, 90.0), 103.0)
    assert target.estimated_enu == (11.0, 21.0) and target.position_conflicts == 1 and target.sightings == 3


def test_sighting_of_an_unknown_marker_creates_nothing():
    registry = TargetRegistry()
    registry.observe(9, "U1", (0.0, 0.0), 1.0)
    assert registry.targets == {}


def test_reporting_state_only_moves_forward():
    registry = TargetRegistry()
    target, _ = add(registry)
    registry.update_reporting_state(1, ReportingState.GCS_CONFIRMED)
    registry.update_reporting_state(1, ReportingState.REPORT_SENT)
    registry.update_reporting_state(1, ReportingState.LATE)
    assert target.reporting_state == ReportingState.GCS_CONFIRMED


def test_target_in_an_area_seen_earlier_is_flagged_as_appearing_later():
    coverage, registry = CoverageGrid(EXTENT), TargetRegistry()
    coverage.mark_footprint(10.0, 20.0, 30.0, 30.0, now_s=50.0)
    assert add(registry, marker=1, t=200.0, coverage=coverage)[0].area_previously_surveyed is True


def test_target_in_a_cell_first_seen_on_this_pass_is_not():
    coverage, registry = CoverageGrid(EXTENT), TargetRegistry()
    coverage.mark_footprint(10.0, 20.0, 30.0, 30.0, now_s=199.0)
    assert add(registry, marker=1, t=200.0, coverage=coverage)[0].area_previously_surveyed is False
    assert add(registry, marker=2, t=200.0, pos=(200.0, 200.0), coverage=coverage)[0].area_previously_surveyed is False


def test_coverage_marks_footprints_and_tracks_last_seen():
    coverage = CoverageGrid(EXTENT, cell_m=25.0)
    assert coverage.mark_footprint(0.0, 0.0, 30.0, 30.0, 10.0) > 0
    assert coverage.last_seen((5.0, 5.0)) == 10.0
    assert coverage.last_seen((200.0, 200.0)) is None
    assert coverage.last_seen((900.0, 900.0)) is None
    coverage.mark_footprint(0.0, 0.0, 30.0, 30.0, 25.0)
    assert coverage.last_seen((5.0, 5.0)) == 25.0
    assert 0.0 < coverage.fraction_seen() < 1.0


def test_footprint_outside_the_area_marks_nothing():
    assert CoverageGrid(EXTENT).mark_footprint(-320.0, 0.0, 20.0, 20.0, 1.0) == 0


def test_revisits_put_the_unseen_and_stalest_first_and_a_cell_becomes_due_again():
    coverage = CoverageGrid((0.0, 100.0, 0.0, 50.0), cell_m=50.0)       # 2 x 1 cells
    coverage.mark_footprint(25.0, 25.0, 30.0, 30.0, 100.0)
    assert coverage.cells_due_for_revisit(110.0, 60.0) == [(75.0, 25.0)]     # never seen
    assert coverage.cells_due_for_revisit(170.0, 60.0) == [(75.0, 25.0), (25.0, 25.0)]   # seen 70 s ago: due again
    assert coverage.cells_due_for_revisit(170.0, 60.0, limit=1) == [(75.0, 25.0)]


def test_summary_counts_cells():
    coverage = CoverageGrid((0.0, 100.0, 0.0, 100.0), cell_m=50.0)
    coverage.mark_footprint(25.0, 25.0, 30.0, 30.0, 5.0)
    summary = coverage.summary(now_s=15.0)
    assert summary["cells_total"] == 4 and summary["cells_seen"] == 1 and summary["oldest_seen_age_s"] == 10.0


def test_footprint_half_extents_are_conservative():
    half_w, half_h = footprint_half_extents(20.0, 2.0)
    assert half_w == half_h == pytest.approx(20.0 * 1.5574 * 480 / 640, rel=0.01)


def test_allocator_interface_exposes_estimates_oldest_first_and_assignments():
    registry = TargetRegistry()
    add(registry, marker=5, t=200.0)
    add(registry, marker=2, t=100.0)
    registry.assign(5, "U3")
    registry.schedule_revisit(2, 900.0)
    candidates = registry.task_candidates()
    assert [c.marker_id for c in candidates] == [2, 5] and candidates[1].assigned_uav == "U3"
    assert registry.targets[2].revisit_due_s == 900.0


def test_registry_has_no_place_for_ground_truth():
    names = {f.name for f in dataclasses.fields(DiscoveredTarget)}
    assert not names & {"appear_s", "true_enu", "ground_truth", "site", "entity", "spawn_time_s"}


def test_detected_targets_do_not_become_planner_tasks_or_change_a_mission():
    config = load_mission_config(VALIDATION_CONFIG)
    planner = MissionPlanner(config)
    before = dict(planner.tasks)
    add(TargetRegistry())
    assert planner.tasks == before and {"VAL_WP_1", "VAL_WP_2"} <= set(before)


def test_known_coordinate_injection_still_works_for_test_waypoints():
    planner = MissionPlanner(load_mission_config(VALIDATION_CONFIG))
    planner.inject_dynamic_poi({"id": "TEST", "local_x_m": 1.0, "local_y_m": 2.0, "priority": 5})
    assert isinstance(planner.tasks["TEST"].poi, PointOfInterest)


# ---------------------------------------------------------------- official evaluation parameters
WORKSPACE_PARAMS = Path.home() / "meity_grand_challenge" / "test" / "params.yaml"


def write_params(tmp_path, text):
    path = tmp_path / "params.yaml"
    path.write_text(text)
    return path


def test_evaluation_file_is_read_and_converted(tmp_path):
    params = load_evaluation_params(write_params(tmp_path, "R_SAFE: 20\nR_COMM: 50\nT_MAX_BATTERY: 20\n"))
    assert params == EvaluationParams(20.0, 50.0, 1200.0)


@pytest.mark.skipif(not WORKSPACE_PARAMS.exists(), reason="official workspace not on this machine")
def test_the_official_file_itself_parses():
    params = load_evaluation_params(WORKSPACE_PARAMS)
    assert params.r_safe_m > 0 and params.r_comm_m > 0 and params.t_max_battery_s > 0


@pytest.mark.parametrize("text", ["R_SAFE: 20\nR_COMM: 50\n", "R_SAFE: -1\nR_COMM: 50\nT_MAX_BATTERY: 20\n", "- 1\n"])
def test_bad_evaluation_file_is_refused(tmp_path, text):
    with pytest.raises(CompetitionConfigError):
        load_evaluation_params(write_params(tmp_path, text))


def test_evaluation_values_reach_the_mission_and_leave_speed_alone():
    mission = load_mission_config(VALIDATION_CONFIG)
    speed = mission.safety.max_flight_speed_mps
    gcs_range_before = mission.gcs.comm_range_m
    assert apply_evaluation_params(EvaluationParams(25.0, 50.0, 600.0), mission) == []
    assert mission.safety.min_separation_m == 25.0
    assert mission.comms.max_range_m == mission.comms.default_nominal_range_m == 50.0
    # The direct-GCS radius is a separate REPORTED rule from inter-UAV R_COMM: no evaluation-file field sets it,
    # so applying R_COMM=50 must not change it.
    assert mission.gcs.comm_range_m == gcs_range_before
    assert mission.safety.battery.uav_max_flight_time_s == 600.0
    assert mission.safety.max_flight_speed_mps == speed


def test_values_above_the_brief_are_used_but_reported():
    mission = load_mission_config(VALIDATION_CONFIG)
    findings = apply_evaluation_params(EvaluationParams(20.0, 150.0, 1800.0), mission)
    assert len(findings) == 2 and mission.comms.max_range_m == 150.0
    assert OFFICIAL_LIMITS.max_radio_range_m == 100.0


# ---------------------------------------------------------------- optional wiring and metric separation
def run_mission(tmp_path, enable=False, port=0):
    cfg = load_mission_config(VALIDATION_CONFIG)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    cfg.perception = PerceptionConfig(camera_pipeline_enabled=enable, camera_frame_port=port)
    orch = SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             flight_backend="ardupilot", uavsim_manifest=test_manifest(), uavsim_vehicle="v")
    return orch, asyncio.run(orch.run(max_duration_s=120.0))


def test_pipeline_off_by_default_flies_as_before_and_says_not_measured(tmp_path, sim_backend):
    orch, summary = run_mission(tmp_path)
    assert summary.termination_reason == "ALL_POIS_COMPLETED" and summary.detection_to_gcs is None
    assert orch.reporting is None and orch.frame_receiver is None
    assert summary.rts_outcome == "LANDED_AT_SPAWN"


def test_old_latency_fields_remain_for_old_readers_and_stay_separate(tmp_path, sim_backend):
    orch, summary = run_mission(tmp_path)
    assert summary.max_reporting_latency_recorded_s >= 0.0 and summary.detection_to_gcs is None


def test_pipeline_on_with_no_frames_measures_nothing_and_claims_nothing(tmp_path, sim_backend):
    orch, summary = run_mission(tmp_path, enable=True)
    assert summary.termination_reason == "ALL_POIS_COMPLETED"
    block = summary.detection_to_gcs["detection_to_gcs"]
    assert block["reports_created"] == 0 and block["compliant"] is None
    assert summary.rts_outcome == "LANDED_AT_SPAWN"


def test_a_failure_in_reporting_cannot_touch_the_flight(tmp_path, sim_backend, monkeypatch):
    from uavx.reporting import service as service_mod

    def explode(self, frame):
        raise RuntimeError("synthetic reporting failure")
    monkeypatch.setattr(service_mod.DetectionReportingService, "tick", lambda self: explode(self, None))
    orch, summary = run_mission(tmp_path, enable=True)
    assert summary.termination_reason == "ALL_POIS_COMPLETED" and summary.rts_outcome == "LANDED_AT_SPAWN"
    assert orch.reporting_tick_errors > 0


# ---------------------------------------------------------------- found live in session S3
def test_unsteady_sightings_never_move_the_estimate():
    registry = TargetRegistry()
    target, _ = add(registry, pos=(10.0, 20.0))
    registry.observe(1, "U1", (14.0, 24.0), 101.0, steady=False)
    assert target.estimated_enu == (10.0, 20.0) and target.sightings == 1


def test_first_steady_sighting_replaces_an_estimate_made_in_a_turn():
    registry = TargetRegistry()
    target, _ = registry.add_detection(6, "D6", "U1", 120.0, (-302.6, -0.9), 0.7, position_steady=False)
    registry.observe(6, "U1", (-302.0, -1.0), 120.5, steady=False)
    assert target.estimated_enu == (-302.6, -0.9) and not target.position_steady
    registry.observe(6, "U1", (-298.1, 6.0), 125.0, steady=True)       # beyond nothing: no conflict gate applies to a bad estimate
    registry.observe(6, "U1", (-298.3, 6.2), 126.0, steady=True)
    assert target.position_steady and target.position_conflicts == 0
    assert target.estimated_enu == pytest.approx((-298.2, 6.1), abs=0.01)
