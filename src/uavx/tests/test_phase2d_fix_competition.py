"""
Phase 2D-FIX revision: competition constraints, reporting contract, battery monitor and safety summary.

All MOCKED or pure logic. The reporting contract has no producer yet, so these tests define it and prove
nothing about real detection or delivery times.
"""

from __future__ import annotations

import copy
import dataclasses
import json
import logging
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from uavx import config as cfg_mod
from uavx.competition import (
    DEFAULT_PROFILE_PATH,
    OFFICIAL_GUIDANCE,
    OFFICIAL_LIMITS,
    CompetitionConfigError,
    build_profile,
    check_manifest_area,
    check_mission_config,
    load_profile,
)
from uavx.config import load_mission_config
from uavx.reporting_contract import (
    REFERENCE_CLOCK,
    CameraObservation,
    ClockSource,
    EvidenceReference,
    GcsAcknowledgement,
    GcsReceipt,
    PacketHop,
    ReportPacketCreated,
    ReportStatus,
    SimStamp,
    TargetDetection,
    evaluate_report,
)
from uavx.safety.battery_safety_monitor import BatteryMonitorConfig, BatterySafetyMonitor, BatterySafetyState
from uavx.telemetry.metrics_verifier import MetricsVerifier
from uavx.tests import test_phase2d_compliance as d

VALIDATION = "config/uavsim_single_uav_validation.yaml"
VALID = yaml.safe_load(DEFAULT_PROFILE_PATH.read_text(encoding="utf-8"))


def raw(**changes):
    out = copy.deepcopy(VALID)
    out.update(changes)
    return out


# =============================================================================
# Official limits and the team's default
# =============================================================================

def test_official_values_match_the_clarifications():
    assert OFFICIAL_LIMITS.max_endurance_s == 1200.0
    assert OFFICIAL_LIMITS.max_radio_range_m == 100.0
    assert OFFICIAL_LIMITS.reporting_deadline_s == 10.0
    assert set(OFFICIAL_LIMITS.required_sensors) == {"gps", "camera"}
    assert OFFICIAL_GUIDANCE.recommended_speed_mps == 10.0


def test_official_limits_cannot_be_changed_at_runtime():
    with pytest.raises(dataclasses.FrozenInstanceError):
        OFFICIAL_LIMITS.max_radio_range_m = 500.0


def test_shipped_profile_keeps_the_verified_5mps_default():
    profile = load_profile()
    assert profile.speed.name == "verified_5mps" and profile.speed.limit_mps == 5.0 and profile.speed.validated
    assert profile.fleet_size == 1 and profile.endurance_s == 1200.0 and profile.radio_range_m == 100.0


def test_ten_mps_is_listed_as_recommended_but_not_usable_until_validated():
    profile = load_profile()
    assert profile.speed_profiles["recommended_10mps"].limit_mps == OFFICIAL_GUIDANCE.recommended_speed_mps
    assert profile.speed_profiles["recommended_10mps"].validated is False
    with pytest.raises(CompetitionConfigError, match="not been validated"):
        build_profile(raw(active_speed_profile="recommended_10mps"))


def test_legacy_constants_now_come_from_the_central_limits():
    assert cfg_mod.UAV_MAX_FLIGHT_TIME_S == OFFICIAL_LIMITS.max_endurance_s
    assert cfg_mod.MAX_COMM_RANGE_M == OFFICIAL_LIMITS.max_radio_range_m
    assert cfg_mod.MAX_POI_REPORTING_LATENCY_S == OFFICIAL_LIMITS.reporting_deadline_s


def test_introducing_the_configuration_did_not_change_the_flight_configuration():
    mission = load_mission_config(VALIDATION)
    assert mission.safety.max_flight_speed_mps == 5.0
    assert mission.flight_backend.speed_command_margin_mps == pytest.approx(0.2)
    assert mission.flight_backend.companion_heartbeat_sysid is None
    assert mission.safety.battery.uav_max_flight_time_s == 1200.0


# =============================================================================
# Invalid configurations and boundaries
# =============================================================================

@pytest.mark.parametrize("key,value", [("endurance_s", 1200.0), ("endurance_s", 1.0), ("radio_range_m", 100.0),
                                       ("radio_range_m", 0.5), ("reporting_deadline_s", 10.0),
                                       ("reporting_deadline_s", 2.0), ("fleet_size", 1), ("fleet_size", 24)])
def test_values_at_or_inside_the_limits_are_accepted(key, value):
    assert getattr(build_profile(raw(**{key: value})), key) == value


@pytest.mark.parametrize("key,value,text", [
    ("endurance_s", 1200.01, "exceeds the official"), ("endurance_s", 0.0, "positive"), ("endurance_s", -1.0, "positive"),
    ("endurance_s", math.nan, "positive"), ("endurance_s", math.inf, "positive"), ("endurance_s", "1200", "positive"),
    ("endurance_s", True, "positive"), ("radio_range_m", 100.01, "exceeds the official"), ("radio_range_m", 0, "positive"),
    ("reporting_deadline_s", 10.01, "exceeds the official"), ("reporting_deadline_s", None, "positive"),
    ("fleet_size", 0, "at least 1"), ("fleet_size", -3, "at least 1"), ("fleet_size", 2.5, "at least 1"),
    ("fleet_size", True, "at least 1"), ("sensors", ["gps"], "required sensors"), ("sensors", ["camera"], "required sensors"),
    ("sensors", [], "required sensors"), ("sensors", "gps camera", "must be a list"),
    ("active_speed_profile", "nope", "not in speed_profiles"), ("speed_profiles", {}, "non-empty"),
    ("speed_profiles", {"verified_5mps": {"limit_mps": -5.0, "validated": True}}, "positive"),
    ("speed_profiles", {"verified_5mps": {"limit_mps": 5.0}}, "validated must be"),
    ("max_range", 500, "unknown key"),
])
def test_invalid_configuration_is_rejected(key, value, text):
    with pytest.raises(CompetitionConfigError, match=text):
        build_profile(raw(**{key: value}))


def test_all_problems_are_reported_together():
    with pytest.raises(CompetitionConfigError) as err:
        build_profile(raw(endurance_s=5000.0, radio_range_m=500.0, fleet_size=0))
    assert len(err.value.problems) == 3


def test_non_mapping_configuration_is_rejected():
    with pytest.raises(CompetitionConfigError):
        build_profile(["not", "a", "mapping"])


def test_shipped_mission_config_agrees_with_the_profile():
    assert check_mission_config(load_profile(), load_mission_config(VALIDATION)) == []


def test_shorter_endurance_is_allowed():
    mission = load_mission_config(VALIDATION)
    mission.safety.battery.uav_max_flight_time_s = 40.0
    assert check_mission_config(load_profile(), mission) == []


@pytest.mark.parametrize("change,text", [
    (lambda m: setattr(m.safety, "max_flight_speed_mps", 10.0), "exceeds validated profile"),
    (lambda m: setattr(m.safety.battery, "uav_max_flight_time_s", 1800.0), "endurance"),
    (lambda m: setattr(m.comms, "max_range_m", 150.0), "max_range_m"),
    (lambda m: setattr(m.comms, "default_nominal_range_m", 150.0), "default_nominal_range_m"),
    (lambda m: setattr(m.safety, "max_poi_reporting_latency_s", 30.0), "reporting latency"),
])
def test_mission_config_disagreements_are_reported(change, text):
    mission = load_mission_config(VALIDATION)
    change(mission)
    findings = check_mission_config(load_profile(), mission)
    assert len(findings) == 1 and text in findings[0]


@pytest.mark.parametrize("roi,ok", [
    ({"size_m": [500.0, 500.0]}, True),     # the old F10 world
    ({"size_m": [1000, 1000]}, True),       # the new, organizer-updated 1 km world: no longer a stale mismatch
    ({}, False),                            # no survey area published at all
    ({"size_m": [500.0]}, False),           # malformed: not a pair
    ({"size_m": [0.0, 500.0]}, False),      # non-positive
    ({"size_m": [-100.0, 500.0]}, False),   # negative
    ({"size_m": [float("nan"), 500.0]}, False),   # non-finite
    ({"size_m": [float("inf"), 500.0]}, False),   # non-finite
    ({"size_m": ["bogus", 500.0]}, False),  # non-numeric
])
def test_survey_area_is_checked_against_the_public_manifest(roi, ok):
    assert (check_manifest_area(SimpleNamespace(roi=roi)) is None) == ok


def test_live_manifest_matches_the_official_survey_area():
    path = Path("phase_reports/phase_2D_FIX/evidence/live/sessionA/manifest.json")
    if not path.exists():
        pytest.skip("live evidence not present")
    assert check_manifest_area(SimpleNamespace(roi=json.loads(path.read_text())["roi"])) is None


# =============================================================================
# Detection-to-GCS timing contract
# =============================================================================

def gps(seconds, node="uav_0"):
    return SimStamp(float(seconds), ClockSource.WORLD_SIM, node)


DETECTION = TargetDetection("D1", "O1", "uav_0", 3, gps(100.0), (10.0, 20.0), 0.9)
EVIDENCE = EvidenceReference("E1", "D1", "O1", "abc123", "evidence/E1.png", 2048)


def receipt(at, evidence=True, sha="abc123", detection="D1", clock=ClockSource.WORLD_SIM):
    return GcsReceipt("P1", detection, SimStamp(float(at), clock, "GCS_0"), evidence, sha if evidence else None)


@pytest.mark.parametrize("at,status,latency", [(100.0, ReportStatus.WITHIN_DEADLINE, 0.0),
                                               (109.99, ReportStatus.WITHIN_DEADLINE, 9.99),
                                               (110.0, ReportStatus.WITHIN_DEADLINE, 10.0),
                                               (110.01, ReportStatus.LATE, 10.01)])
def test_deadline_boundary(at, status, latency):
    timing = evaluate_report(DETECTION, [receipt(at)], EVIDENCE)
    assert timing.status == status and timing.latency_s == pytest.approx(latency)


def test_local_detection_alone_never_claims_compliance():
    timing = evaluate_report(DETECTION, [], EVIDENCE)
    assert timing.status == ReportStatus.PENDING and timing.latency_s is None


def test_a_report_with_no_receipt_becomes_late_when_the_deadline_passes():
    assert evaluate_report(DETECTION, [], EVIDENCE, now=gps(105.0)).status == ReportStatus.PENDING
    assert evaluate_report(DETECTION, [], EVIDENCE, now=gps(110.5)).status == ReportStatus.LATE


def test_report_without_its_image_is_not_compliant():
    assert evaluate_report(DETECTION, [receipt(105.0, evidence=False)], EVIDENCE).status == ReportStatus.EVIDENCE_MISSING
    assert evaluate_report(DETECTION, [receipt(105.0, evidence=False)], EVIDENCE, now=gps(111.0)).status == ReportStatus.LATE


def test_evidence_hash_must_match():
    assert evaluate_report(DETECTION, [receipt(105.0, sha="different")], EVIDENCE).status == ReportStatus.EVIDENCE_MISSING
    assert evaluate_report(DETECTION, [receipt(105.0)], None).status == ReportStatus.EVIDENCE_MISSING


def test_latency_uses_the_first_receipt_that_had_the_evidence():
    timing = evaluate_report(DETECTION, [receipt(102.0, evidence=False), receipt(108.0), receipt(120.0)], EVIDENCE)
    assert timing.latency_s == pytest.approx(8.0) and timing.status == ReportStatus.WITHIN_DEADLINE


def test_receipts_for_other_detections_do_not_count():
    assert evaluate_report(DETECTION, [receipt(105.0, detection="D2")], EVIDENCE).status == ReportStatus.PENDING


@pytest.mark.parametrize("clock", [ClockSource.AUTOPILOT_BOOT, ClockSource.CAMERA_STAMP, ClockSource.GPS_TIME])
def test_mixed_clocks_are_rejected_not_subtracted(clock):
    timing = evaluate_report(DETECTION, [receipt(105.0, clock=clock)], EVIDENCE)
    assert timing.status == ReportStatus.INVALID_TIMELINE and timing.latency_s is None


@pytest.mark.parametrize("bad", [
    dict(receipts=[receipt(99.0)]),
    dict(receipts=[receipt(float("nan"))]),
    dict(receipts=[], evidence=EvidenceReference("E2", "OTHER", "O1", "x", "u", 1)),
], ids=["before_detection", "not_finite", "wrong_evidence"])
def test_invalid_timelines_are_rejected(bad):
    args = dict(evidence=EVIDENCE)
    args.update(bad)
    assert evaluate_report(DETECTION, args["receipts"], args["evidence"]).status == ReportStatus.INVALID_TIMELINE


def test_reference_clock_is_the_world_clock_and_result_serializes():
    assert REFERENCE_CLOCK == ClockSource.WORLD_SIM      # Phase 2E: GPS time was measured 31 s off on a late-spawned drone
    assert json.loads(json.dumps(evaluate_report(DETECTION, [receipt(108.0)], EVIDENCE).as_dict()))["status"] == "WITHIN_DEADLINE"


def test_schemas_carry_no_ground_truth_field():
    forbidden = ("appear", "ground_truth", "world_pose", "true_", "site_")
    for schema in (CameraObservation, TargetDetection, EvidenceReference, ReportPacketCreated, PacketHop, GcsReceipt,
                   GcsAcknowledgement):
        for f in dataclasses.fields(schema):
            assert not any(word in f.name for word in forbidden), f"{schema.__name__}.{f.name}"


# =============================================================================
# Battery monitor flip-flop, found live in flight L4
# =============================================================================

def monitor():
    m = BatterySafetyMonitor(config=BatteryMonitorConfig())
    m.register_uav("u", home_pos=(0.0, 0.0, 0.0), now_s=0.0)
    return m


def tick(m, pct, t, pos=(100.0, 0.0, 20.0), in_air=True):
    m.update_telemetry("u", pct, now_s=t)
    return m.evaluate_uav("u", pos, in_air=in_air, landed_state="IN_AIR" if in_air else "ON_GROUND", now_s=t)


def test_critical_state_is_stable_and_counted_once():
    m = monitor()
    states = [tick(m, 5.0, float(t))[0] for t in range(100)]
    assert set(states) == {BatterySafetyState.CRITICAL_BATTERY}
    assert m.critical_events_count == 1 and m.rth_requests_count == 0


def test_return_under_way_going_critical_transitions_once():
    m = monitor()
    assert tick(m, 19.0, 0.0)[0] == BatterySafetyState.RTH_REQUESTED
    m.mark_rth_in_progress("u")
    for t in range(1, 60):
        state, _ = tick(m, 9.0, float(t))
    assert state == BatterySafetyState.CRITICAL_BATTERY
    assert m.critical_events_count == 1 and m.rth_requests_count == 1


def test_landing_at_home_on_critical_battery_completes_the_return():
    m = monitor()
    tick(m, 5.0, 0.0)
    state, _ = tick(m, 4.0, 1.0, pos=(0.5, 0.0, 0.1), in_air=False)
    assert state == BatterySafetyState.RTH_COMPLETED and m.rth_completions_count == 1
    assert tick(m, 4.0, 2.0, pos=(0.5, 0.0, 0.1), in_air=False)[0] == BatterySafetyState.RTH_COMPLETED


def test_landing_away_from_home_on_critical_battery_is_not_a_completed_return():
    m = monitor()
    tick(m, 5.0, 0.0)
    assert tick(m, 4.0, 1.0, pos=(70.0, 0.0, 0.1), in_air=False)[0] == BatterySafetyState.CRITICAL_BATTERY
    assert m.rth_completions_count == 0


def test_normal_thresholds_still_progress():
    m = monitor()
    assert tick(m, 80.0, 0.0)[0] == BatterySafetyState.NORMAL
    assert tick(m, 24.0, 1.0)[0] == BatterySafetyState.LOW_BATTERY_WARNING
    assert tick(m, 19.0, 2.0)[0] == BatterySafetyState.RTH_REQUESTED


# =============================================================================
# Final summary agrees with what was recorded
# =============================================================================

def test_an_emptied_battery_cannot_read_as_compliant(tmp_path, monkeypatch):
    d.SimBackend.instances, d.SimBackend.sim_rate, d.SimBackend.takeoff_ok = [], 20.0, True

    def empty(b, sim):
        if sim > 2.0:
            b.battery_override = 0.0
    d.SimBackend.script = empty
    monkeypatch.setattr(d.orch_mod, "AsyncArduPilotBackend", d.SimBackend)
    orch, summary, _ = d.run_sim_mission(tmp_path)
    assert summary.no_uav_zero_charge_violation is False
    assert summary.safety_compliance == "VIOLATIONS_RECORDED"
    verified = json.loads((Path(orch.flight_logger.run_dir) / "verified_metrics_report.json").read_text(encoding="utf-8"))
    assert verified["safety_compliance"] == "VIOLATIONS_RECORDED"


def test_verifier_catches_a_zero_charge_summary_marked_compliant(tmp_path):
    (tmp_path / "flight_summary.json").write_text(json.dumps(
        {"safety_compliance": "COMPLIANT", "no_uav_zero_charge_violation": False}), encoding="utf-8")
    assert MetricsVerifier(tmp_path).verify().safety_compliance == "VIOLATIONS_RECORDED"


def test_clean_flight_stays_compliant_and_reports_stage2_area(tmp_path, monkeypatch, caplog):
    d.SimBackend.instances, d.SimBackend.sim_rate, d.SimBackend.takeoff_ok, d.SimBackend.script = [], 20.0, True, None
    monkeypatch.setattr(d.orch_mod, "AsyncArduPilotBackend", d.SimBackend)
    with caplog.at_level(logging.INFO):
        orch, summary, _ = d.run_sim_mission(tmp_path)
    assert summary.safety_compliance == "COMPLIANT"
    assert summary.operational_area_m2 == 250000.0
    assert summary.competition_config_findings == []
    assert "1000m x 1000m" not in caplog.text


def test_invalid_competition_profile_is_reported_and_does_not_stop_a_flight(tmp_path, monkeypatch):
    d.SimBackend.instances, d.SimBackend.sim_rate, d.SimBackend.takeoff_ok, d.SimBackend.script = [], 20.0, True, None
    monkeypatch.setattr(d.orch_mod, "AsyncArduPilotBackend", d.SimBackend)

    def broken(*a, **k):
        raise CompetitionConfigError(["endurance_s too long"])
    monkeypatch.setattr(d.orch_mod, "load_profile", broken)
    orch, summary, _ = d.run_sim_mission(tmp_path)
    assert summary.termination_reason == "ALL_POIS_COMPLETED"
    assert any("endurance_s too long" in f for f in summary.competition_config_findings)
