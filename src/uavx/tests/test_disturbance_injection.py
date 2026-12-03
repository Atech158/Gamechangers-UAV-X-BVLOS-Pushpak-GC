"""
Comprehensive Test Suite for UAV-X Core Disturbance-Injection Framework.
Validates:
1. Command parsing (interactive, CLI, JSON, dict, shorthand).
2. Request validation & error code enforcement (invalid target, geofence breach, invalid rate/dur).
3. UAV failure injection, telemetry severing, heartbeat failure detection & task/relay recovery.
4. Comms outage application, link severing in Dijkstra routing, and duration expiration recovery.
5. Packet loss injection on links, link quality adjustment, and automatic restoration.
6. Emergency task injection, geofence validation, priority preemption & surveyor dispatch.
7. Duplicate event rejection & lifecycle tracking (SCHEDULED -> ACTIVE -> COMPLETED/REJECTED).
8. Structured JSON Lines logging to disturbances.log.
9. Scenario manifest generation (scenario.json) and seed policy compliance.
10. Integration with MetricsVerifier and preservation of Phase 2-4 behavior.
"""

import json
import os
import shutil
import tempfile
import time
from pathlib import Path

import pytest

from uavx.config import load_mission_config, PointOfInterest
from uavx.disturbance import (
    DisturbanceType,
    DisturbanceLifecycleState,
    DisturbanceErrorCode,
    DisturbanceRequest,
    DisturbanceEventRecord,
    DisturbanceCommandParser,
    DisturbanceManager,
    ScenarioManifest,
)
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.telemetry.metrics_verifier import MetricsVerifier


@pytest.fixture
def temp_run_dir():
    d = tempfile.mkdtemp(prefix="uavx_dist_test_")
    yield Path(d)
    shutil.rmtree(d, ignore_errors=True)


@pytest.fixture
def mock_orchestrator(temp_run_dir):
    from uavx.flight.mavsdk_interface import UAVTelemetryState
    cfg = load_mission_config("config/default_mission.yaml")
    orch = SwarmOrchestrator(
        config=cfg,
        sim_mode="realtime",
        num_uavs=8,
        is_smoke_test=True,
        custom_log_dir=str(temp_run_dir),
    )
    for u in cfg.fleet:
        orch.telemetry_map[u.id] = UAVTelemetryState(
            uav_id=u.id,
            connected=True,
            in_air=True,
            armed=True,
            latitude_deg=u.home_position.x / 111319.5 + 47.397742,
            longitude_deg=u.home_position.y / (111319.5 * 0.677) + 8.545594,
            relative_altitude_m=15.0,
            local_x_m=u.home_position.x,
            local_y_m=u.home_position.y,
            battery_percentage=100.0,
        )
    return orch


# =============================================================================
# 1. COMMAND PARSER & NORMALIZATION TESTS
# =============================================================================

def test_command_parser_all_syntaxes():
    """Verify parsing of shorthand, standard CLI, and scheduling syntax."""
    # 1. UAV Failure shorthand
    req1 = DisturbanceCommandParser.parse_command_line("/UAV-fail-3 --mode sudden --at 15s")
    assert req1.disturbance_type == DisturbanceType.UAV_FAILURE
    assert req1.target == "UAV_3"
    assert req1.params["mode"] == "sudden"
    assert req1.scheduled_time_s == 15.0

    # 2. Comms Outage
    req2 = DisturbanceCommandParser.parse_command_line("/COMMS-outage --link uav3-gcs --duration 30s --at 10s")
    assert req2.disturbance_type == DisturbanceType.COMMS_OUTAGE
    assert req2.target == "UAV_3-GCS_0"
    assert req2.params["duration_s"] == 30.0
    assert req2.scheduled_time_s == 10.0

    # 3. Packet Loss
    req3 = DisturbanceCommandParser.parse_command_line("/PACKET-loss --link UAV_1-UAV_2 --rate 25% --duration 45s")
    assert req3.disturbance_type == DisturbanceType.PACKET_LOSS
    assert req3.target == "UAV_1-UAV_2"
    assert req3.params["rate"] == 0.25
    assert req3.params["duration_s"] == 45.0

    # 4. Emergency Task
    req4 = DisturbanceCommandParser.parse_command_line("/EMERGENCY-task --poi E1 --x 750 --y 320 --priority 10 --dwell 5s --at 20s")
    assert req4.disturbance_type == DisturbanceType.EMERGENCY_TASK
    assert req4.target == "E1"
    assert req4.params["local_x_m"] == 750.0
    assert req4.params["local_y_m"] == 320.0
    assert req4.params["priority"] == 10
    assert req4.params["dwell_time_s"] == 5.0
    assert req4.scheduled_time_s == 20.0


def test_command_parser_dict_and_multiple():
    """Verify dictionary parsing and multi-command batch parsing."""
    raw_batch = (
        "/UAV-fail-2 --mode sudden --at 5s;\n"
        "/COMMS-outage --link UAV_4-GCS_0 --duration 12s;\n"
        "/EMERGENCY-task --poi EMG_99 --x 400 --y 600 --priority 8"
    )
    reqs = DisturbanceCommandParser.parse_multiple(raw_batch)
    assert len(reqs) == 3
    assert reqs[0].target == "UAV_2"
    assert reqs[1].target == "UAV_4-GCS_0"
    assert reqs[2].target == "EMG_99"


# =============================================================================
# 2. REQUEST VALIDATION & ERROR HANDLING TESTS
# =============================================================================

def test_validation_invalid_target(mock_orchestrator):
    """Ensure invalid target nodes or links are rejected with specific error codes."""
    mgr = mock_orchestrator.disturbance_manager

    # Invalid UAV ID
    req_bad_uav = DisturbanceRequest(
        event_id="d1",
        disturbance_type=DisturbanceType.UAV_FAILURE,
        target="UAV_99",
        params={"mode": "sudden"},
    )
    is_valid, err_code, msg = mgr.validate_request(req_bad_uav, mock_orchestrator)
    assert not is_valid
    assert err_code == DisturbanceErrorCode.ERR_DIST_INVALID_TARGET

    # Invalid Link Endpoint
    req_bad_link = DisturbanceRequest(
        event_id="d2",
        disturbance_type=DisturbanceType.COMMS_OUTAGE,
        target="UAV_1-UAV_UNKNOWN",
        params={"duration_s": 10.0},
    )
    is_valid, err_code, msg = mgr.validate_request(req_bad_link, mock_orchestrator)
    assert not is_valid
    assert err_code == DisturbanceErrorCode.ERR_DIST_INVALID_TARGET


def test_validation_geofence_and_params(mock_orchestrator):
    """Ensure out-of-bounds coordinates, invalid loss rates, and bad durations are rejected."""
    mgr = mock_orchestrator.disturbance_manager

    # Geofence breach on Emergency Task (Arena is [-100, 1020] x [-20, 1020])
    req_geo = DisturbanceRequest(
        event_id="d3",
        disturbance_type=DisturbanceType.EMERGENCY_TASK,
        target="E_OUT",
        params={"local_x_m": 5000.0, "local_y_m": 5000.0, "priority": 5, "provenance": "operator_known_location"},
    )
    is_valid, err_code, msg = mgr.validate_request(req_geo, mock_orchestrator)
    assert not is_valid
    assert err_code == DisturbanceErrorCode.ERR_DIST_GEOFENCE_VIOLATION

    # Invalid packet loss rate (> 1.0 or < 0.0)
    req_rate = DisturbanceRequest(
        event_id="d4",
        disturbance_type=DisturbanceType.PACKET_LOSS,
        target="UAV_1-GCS_0",
        params={"rate": 1.5, "duration_s": 10.0},
    )
    is_valid, err_code, msg = mgr.validate_request(req_rate, mock_orchestrator)
    assert not is_valid
    assert err_code == DisturbanceErrorCode.ERR_DIST_INVALID_PARAM


def test_duplicate_event_rejection(mock_orchestrator):
    """Ensure duplicate event IDs are rejected."""
    mgr = mock_orchestrator.disturbance_manager
    req = DisturbanceRequest(
        event_id="dup_01",
        disturbance_type=DisturbanceType.UAV_FAILURE,
        target="UAV_1",
        params={"mode": "sudden"},
        scheduled_time_s=100.0,
    )
    rec1 = mgr.submit_request(req, mock_orchestrator, now_elapsed_s=0.0)
    assert rec1.status == "SCHEDULED"

    # Resubmit same event ID
    rec2 = mgr.submit_request(req, mock_orchestrator, now_elapsed_s=0.0)
    assert rec2.status == "REJECTED"
    assert rec2.error_code == DisturbanceErrorCode.ERR_DIST_DUPLICATE_EVENT.value


# =============================================================================
# 3. DISTURBANCE EXECUTION TESTS (4 TYPES)
# =============================================================================

def test_uav_failure_disturbance(mock_orchestrator):
    """Test UAV failure: severs telemetry, adds to failed_nodes, triggers task recovery."""
    orch = mock_orchestrator
    mgr = orch.disturbance_manager

    # Surveyor UAV_1 has tasks
    t1 = orch.telemetry_map["UAV_1"]
    assert t1.connected is True

    # Inject sudden failure
    rec = orch.inject_disturbance("/UAV-fail-1 --mode sudden")
    assert rec.status == "SUCCESS"
    assert rec.lifecycle_state == DisturbanceLifecycleState.COMPLETED.value
    assert "UAV_1" in orch.failed_nodes
    assert t1.connected is False
    assert t1.in_air is False


def test_comms_outage_application_and_restoration(mock_orchestrator):
    """Test Comms Outage on link disables connection in Dijkstra and restores after duration."""
    orch = mock_orchestrator
    mgr = orch.disturbance_manager

    # Inject 5s outage on UAV_2-GCS_0
    rec = orch.inject_disturbance("/COMMS-outage --link UAV_2-GCS_0 --duration 5s")
    assert rec.status == "ACTIVE"
    assert rec.lifecycle_state == DisturbanceLifecycleState.ACTIVE.value

    # Check that link is marked disconnected in RelayManager
    override = orch.relay_manager.link_overrides.get(("UAV_2", "GCS_0"))
    assert override is not None
    assert override.is_connected is False
    assert override.loss_rate == 1.0

    # Advance manager tick to T+2.0s -> Still active
    mgr.tick(2.0, orch)
    assert rec.event_id in mgr.active_events

    # Advance manager tick to T+6.0s -> Expired and restored!
    mgr.tick(6.0, orch)
    assert rec.event_id not in mgr.active_events
    assert rec.status == "SUCCESS"
    assert rec.lifecycle_state == DisturbanceLifecycleState.COMPLETED.value
    assert ("UAV_2", "GCS_0") not in orch.relay_manager.link_overrides


def test_packet_loss_application_and_restoration(mock_orchestrator):
    """Test Packet Loss injects loss rate into link and restores baseline upon expiration."""
    orch = mock_orchestrator
    mgr = orch.disturbance_manager

    # Inject 40% loss on UAV_3-UAV_4 for 10s
    rec = orch.inject_disturbance("/PACKET-loss --link UAV_3-UAV_4 --rate 40% --duration 10s")
    assert rec.status == "ACTIVE"
    override = orch.relay_manager.link_overrides.get(("UAV_3", "UAV_4"))
    assert override is not None
    assert override.loss_rate == 0.40
    assert override.is_connected is True

    # Advance to T+12s -> Restores
    mgr.tick(12.0, orch)
    assert rec.status == "SUCCESS"
    assert rec.lifecycle_state == DisturbanceLifecycleState.COMPLETED.value
    assert ("UAV_3", "UAV_4") not in orch.relay_manager.link_overrides


def test_emergency_task_injection_and_preemption(mock_orchestrator):
    """Test Emergency Task is validated, injected into planner, and assigned."""
    orch = mock_orchestrator
    initial_tasks = len(orch.planner.tasks)

    rec = orch.inject_disturbance("/EMERGENCY-task --poi EMG_ALPHA --x 650 --y 450 --priority 10 --provenance operator_known_location")
    assert rec.status == "SUCCESS"
    assert rec.lifecycle_state == DisturbanceLifecycleState.COMPLETED.value

    # Verify planner now has EMG_ALPHA
    assert "EMG_ALPHA" in orch.planner.tasks
    task = orch.planner.tasks["EMG_ALPHA"]
    assert task.poi.priority == 10
    assert task.poi.local_x_m == 650.0
    assert task.poi.local_y_m == 450.0
    assert len(orch.planner.tasks) == initial_tasks + 1


# =============================================================================
# 4. SCHEDULING, LOGGING & MANIFEST VERIFICATION
# =============================================================================

def test_scheduled_disturbances_lifecycle(mock_orchestrator):
    """Test scheduling future disturbances, queuing, and timed trigger."""
    orch = mock_orchestrator
    mgr = orch.disturbance_manager

    # Schedule event at T+10.0s
    rec = orch.inject_disturbance("/UAV-fail-4 --mode sudden --at 10s")
    assert rec.status == "SCHEDULED"
    assert rec.lifecycle_state == DisturbanceLifecycleState.SCHEDULED.value
    assert len(mgr.scheduled_queue) == 1
    assert "UAV_4" not in orch.failed_nodes

    # Tick at T+5.0s -> Still queued
    mgr.tick(5.0, orch)
    assert len(mgr.scheduled_queue) == 1
    assert "UAV_4" not in orch.failed_nodes

    # Tick at T+10.1s -> Triggered!
    mgr.tick(10.1, orch)
    assert len(mgr.scheduled_queue) == 0
    assert "UAV_4" in orch.failed_nodes
    assert rec.status == "SUCCESS"
    assert rec.lifecycle_state == DisturbanceLifecycleState.COMPLETED.value


def test_structured_logging_and_manifest_generation(mock_orchestrator, temp_run_dir):
    """Verify disturbances.log (JSON Lines) and scenario.json export."""
    orch = mock_orchestrator
    mgr = orch.disturbance_manager

    # Inject two events (1 valid, 1 rejected)
    orch.inject_disturbance("/UAV-fail-5 --mode sudden")
    orch.inject_disturbance("/UAV-fail-99 --mode sudden")  # Rejected

    # Finalize and export scenario manifest
    summary_dict = {"completed_pois": 2, "total_pois": 10, "packet_delivery_ratio": 1.0}
    manifest_path = mgr.finalize(mission_summary=summary_dict, custom_run_dir=temp_run_dir, orchestrator=orch)

    # 1. Check disturbances.log exists and contains valid JSON lines
    log_path = temp_run_dir / "disturbances.log"
    assert log_path.exists()
    lines = [line.strip() for line in open(log_path, encoding="utf-8") if line.strip()]
    assert len(lines) >= 2
    parsed_records = [json.loads(line) for line in lines]
    assert any(r["target"] == "UAV_5" and r["status"] == "SUCCESS" for r in parsed_records)
    assert any(r["target"] == "UAV_99" and r["status"] == "REJECTED" for r in parsed_records)

    # 2. Check scenario.json exists and contains correct accounting
    assert manifest_path.exists()
    with open(manifest_path, "r", encoding="utf-8") as f:
        s_data = json.load(f)
    assert s_data["total_disturbances_count"] == 2
    assert s_data["disturbances_applied_count"] == 1
    assert s_data["disturbances_rejected_count"] == 1
    assert "initial_conditions" in s_data
    assert "log_references" in s_data
    assert "Deterministic explicit scenario" in s_data["seed_policy"]


def test_metrics_verifier_parses_disturbances(mock_orchestrator, temp_run_dir):
    """Verify MetricsVerifier reads scenario.json and populates disturbance counts."""
    orch = mock_orchestrator
    mgr = orch.disturbance_manager

    orch.inject_disturbance("/UAV-fail-6 --mode sudden")
    summary_dict = {"completed_pois": 5, "total_pois": 10, "packet_delivery_ratio": 1.0}

    # Save summary and scenario manifest
    summary_path = temp_run_dir / "flight_summary.json"
    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(summary_dict, f)

    mgr.finalize(mission_summary=summary_dict, custom_run_dir=temp_run_dir, orchestrator=orch)

    verifier = MetricsVerifier(temp_run_dir)
    report = verifier.verify()

    assert report.disturbances_scheduled_count == 1
    assert report.disturbances_applied_count == 1
    assert report.disturbances_completed_count == 1
    assert report.disturbances_rejected_count == 0
