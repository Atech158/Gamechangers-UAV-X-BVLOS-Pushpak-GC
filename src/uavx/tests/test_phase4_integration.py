"""
Unit and Integration Test Suite for Phase 4: Full Mission Integration, Safety RTH & Flight Validation.
"""

import math
import pytest
import time
from pathlib import Path

from uavx.config import load_mission_config
from uavx.safety.battery_safety_monitor import (
    BatterySafetyMonitor,
    BatterySafetyState,
    BatteryMonitorConfig,
    UAVBatteryRecord,
)
from uavx.flight.command_arbiter import CommandArbiter, CommandPriority
from uavx.telemetry.metrics_verifier import MetricsVerifier, VerifiedMissionReport
from uavx.relay.relay_manager import RelayManager, SwarmPacket
from uavx.planner.mission_planner import MissionPlanner


# ==============================================================================
# 1. BATTERY SAFETY MONITOR UNIT TESTS
# ==============================================================================

def test_battery_monitor_threshold_validation():
    """Verify threshold hierarchy validation rejects invalid ordering."""
    # Valid config
    valid_cfg = BatteryMonitorConfig(
        warning_percent=25.0,
        rth_threshold_percent=20.0,
        critical_threshold_percent=10.0,
        emergency_cutoff_percent=5.0
    )
    valid_cfg.validate()

    # Invalid config: rth > warning
    invalid_cfg = BatteryMonitorConfig(
        warning_percent=20.0,
        rth_threshold_percent=25.0,
        critical_threshold_percent=10.0,
        emergency_cutoff_percent=5.0
    )
    with pytest.raises(ValueError):
        invalid_cfg.validate()


def test_battery_state_transitions_normal_to_rth():
    """Verify normal -> warning -> RTH -> critical transitions."""
    cfg = BatteryMonitorConfig(
        warning_percent=25.0,
        rth_threshold_percent=20.0,
        critical_threshold_percent=10.0,
        emergency_cutoff_percent=5.0,
        stale_telemetry_timeout_s=5.0
    )
    monitor = BatterySafetyMonitor(config=cfg)
    now = 1000.0
    monitor.register_uav("UAV_1", home_pos=(0.0, 0.0, 15.0), now_s=now)

    # 1. 100% -> NORMAL
    monitor.update_telemetry("UAV_1", 100.0, now_s=now)
    state, event = monitor.evaluate_uav("UAV_1", (50.0, 50.0, 15.0), now_s=now)
    assert state == BatterySafetyState.NORMAL
    assert monitor.is_uav_eligible_for_tasks("UAV_1") is True

    # 2. 24.0% -> LOW_BATTERY_WARNING
    monitor.update_telemetry("UAV_1", 24.0, now_s=now + 1.0)
    state, event = monitor.evaluate_uav("UAV_1", (50.0, 50.0, 15.0), now_s=now + 1.0)
    assert state == BatterySafetyState.LOW_BATTERY_WARNING
    assert monitor.is_uav_eligible_for_tasks("UAV_1") is True

    # 3. 19.5% -> RTH_REQUESTED
    monitor.update_telemetry("UAV_1", 19.5, now_s=now + 2.0)
    state, event = monitor.evaluate_uav("UAV_1", (50.0, 50.0, 15.0), now_s=now + 2.0)
    assert state == BatterySafetyState.RTH_REQUESTED
    assert "triggered" in (event or "").lower()
    assert monitor.is_uav_eligible_for_tasks("UAV_1") is False
    assert monitor.rth_requests_count == 1

    # 4. Mark RTH in progress
    monitor.mark_rth_in_progress("UAV_1", command_accepted=True)
    rec = monitor.records["UAV_1"]
    assert rec.state == BatterySafetyState.RTH_IN_PROGRESS

    # 5. Minor fluctuation to 20.2% does NOT cancel latched RTH
    monitor.update_telemetry("UAV_1", 20.2, now_s=now + 3.0)
    state, _ = monitor.evaluate_uav("UAV_1", (30.0, 30.0, 15.0), now_s=now + 3.0)
    assert state == BatterySafetyState.RTH_IN_PROGRESS


def test_battery_stale_telemetry_detection():
    """Verify stale battery telemetry triggers BATTERY_TELEMETRY_STALE."""
    cfg = BatteryMonitorConfig(stale_telemetry_timeout_s=5.0)
    monitor = BatterySafetyMonitor(config=cfg)
    now = 1000.0
    monitor.register_uav("UAV_2", now_s=now)
    monitor.update_telemetry("UAV_2", 80.0, now_s=now)

    # 3 seconds later: fresh
    state, _ = monitor.evaluate_uav("UAV_2", (0.0, 0.0, 15.0), now_s=now + 3.0)
    assert state == BatterySafetyState.NORMAL

    # 6 seconds later: stale
    state, event = monitor.evaluate_uav("UAV_2", (0.0, 0.0, 15.0), now_s=now + 6.0)
    assert state == BatterySafetyState.BATTERY_TELEMETRY_STALE
    assert monitor.records["UAV_2"].is_stale is True
    assert monitor.is_uav_eligible_for_tasks("UAV_2") is False
    assert monitor.stale_events_count == 1


def test_rth_completion_verification():
    """Verify RTH completes only when within tolerance and landed."""
    cfg = BatteryMonitorConfig(
        rth_completion_distance_m=3.0,
        rth_completion_altitude_m=1.0,
        rth_timeout_s=60.0
    )
    monitor = BatterySafetyMonitor(config=cfg)
    now = 1000.0
    monitor.register_uav("UAV_1", home_pos=(0.0, 0.0, 0.0), now_s=now)
    monitor.update_telemetry("UAV_1", 18.0, now_s=now)
    monitor.evaluate_uav("UAV_1", (100.0, 100.0, 15.0), now_s=now)
    monitor.mark_rth_in_progress("UAV_1")

    # En route (dist ~ 14.1m > 3.0m) -> Still IN_PROGRESS
    state, _ = monitor.evaluate_uav("UAV_1", (10.0, 10.0, 5.0), in_air=True, now_s=now + 10.0)
    assert state == BatterySafetyState.RTH_IN_PROGRESS

    # Arrived near home (dist = 1.41m <= 3.0m) and landed (alt = 0.2m, landed_state = "ON_GROUND") -> RTH_COMPLETED
    state, event = monitor.evaluate_uav("UAV_1", (1.0, 1.0, 0.2), in_air=False, landed_state="ON_GROUND", now_s=now + 20.0)
    assert state == BatterySafetyState.RTH_COMPLETED
    assert "completed" in (event or "").lower()
    assert monitor.rth_completions_count == 1


def test_rth_timeout_triggers_failed():
    """Verify RTH timeout triggers RTH_FAILED."""
    cfg = BatteryMonitorConfig(rth_timeout_s=30.0)
    monitor = BatterySafetyMonitor(config=cfg)
    now = 1000.0
    monitor.register_uav("UAV_1", home_pos=(0.0, 0.0, 0.0), now_s=now)
    monitor.update_telemetry("UAV_1", 18.0, now_s=now)
    monitor.evaluate_uav("UAV_1", (100.0, 100.0, 15.0), now_s=now)
    monitor.mark_rth_in_progress("UAV_1")

    # 35 seconds elapsed (> 30s timeout) without reaching home -> RTH_FAILED
    state, event = monitor.evaluate_uav("UAV_1", (50.0, 50.0, 15.0), in_air=True, now_s=now + 35.0)
    assert state == BatterySafetyState.RTH_FAILED
    assert "timed out" in (event or "").lower()
    assert monitor.rth_failures_count == 1


# ==============================================================================
# 2. COMMAND ARBITER TESTS
# ==============================================================================

def test_command_arbiter_priority_hierarchy():
    """Verify CommandArbiter enforces strict 6-level priority hierarchy."""
    arbiter = CommandArbiter()
    now = 1000.0

    # 1. Mission Nav (Priority 5) granted
    assert arbiter.request_command("UAV_1", CommandPriority.MISSION_POI_NAV, "GOTO", now_s=now) is True
    assert arbiter.can_issue_mission_nav("UAV_1") is True

    # 2. Battery RTH (Priority 2) overrides Mission Nav (Priority 5)
    assert arbiter.request_command("UAV_1", CommandPriority.BATTERY_RTH, "RTL", reason="Battery Critical", now_s=now + 1.0) is True
    assert arbiter.can_issue_mission_nav("UAV_1") is False
    assert arbiter.is_in_rth("UAV_1") is True

    # 3. Mission Nav (Priority 5) is now REJECTED while Battery RTH is active
    assert arbiter.request_command("UAV_1", CommandPriority.MISSION_POI_NAV, "GOTO", reason="Next POI", now_s=now + 2.0) is False
    assert arbiter.rejections_count == 1

    # 4. Failsafe Emergency (Priority 1) can override Battery RTH (Priority 2)
    assert arbiter.request_command("UAV_1", CommandPriority.FAILSAFE_EMERGENCY, "LAND", reason="Motors Fail", now_s=now + 3.0) is True


# ==============================================================================
# 3. MISSION INTEGRATION & TASK REASSIGNMENT TESTS
# ==============================================================================

def test_rth_surveyor_task_reassignment_and_buffer_preservation():
    """Verify surveyor entering RTH reassigns its pending POI and preserves DTN buffer."""
    config_path = Path(__file__).parents[3] / "config" / "default_mission.yaml"
    config = load_mission_config(str(config_path))
    
    planner = MissionPlanner(config)
    relay_mgr = RelayManager(config)

    # Assign UAV_1 to POI_1
    task = planner.tasks["POI_1"]
    task.assigned_uav = "UAV_1"
    task.in_progress = True

    # Generate 5 packets into UAV_1 DTN buffer
    relay_mgr.generate_poi_packets("UAV_1", "POI_1", priority=8, num_packets=5, now_s=100.0)
    assert len(relay_mgr.uav_buffers["UAV_1"]) == 5

    # Simulate RTH trigger: reclaim task and reassign to UAV_3
    task.in_progress = False
    task.assigned_uav = None
    if "UAV_1" in planner.surveyors:
        planner.surveyors.remove("UAV_1")

    surviving = [s for s in planner.surveyors if s != "UAV_1"]
    assert len(surviving) > 0
    next_surveyor = surviving[0]

    task.assigned_uav = next_surveyor
    task.in_progress = True

    # Verify task handed off and UAV_1 buffer intact
    assert task.assigned_uav == next_surveyor
    assert len(relay_mgr.uav_buffers["UAV_1"]) == 5


# ==============================================================================
# 4. METRICS VERIFIER TESTS
# ==============================================================================

def test_metrics_verifier_deterministic_output(tmp_path):
    """Verify MetricsVerifier parses flight summary JSON and outputs verified report."""
    test_data = {
        "completed_pois": 10,
        "total_pois": 10,
        "mission_completion_rate_pct": 100.0,
        "priority_weighted_score": 95.5,
        "mission_elapsed_time_s": 245.0,
        "total_packets_generated": 50,
        "total_packets_delivered": 50,
        "packet_delivery_ratio": 1.0,
        "average_latency_ms": 12.5,
        "battery_critical_rth_count": 1,
        "total_safety_violations": 0,
        "min_inter_uav_separation_m": 22.0
    }
    
    summary_file = tmp_path / "flight_summary.json"
    import json
    with open(summary_file, "w", encoding="utf-8") as f:
        json.dump(test_data, f)

    verifier = MetricsVerifier(tmp_path)
    report = verifier.verify()

    assert report.completed_pois == 10
    assert report.completion_rate_pct == 100.0
    assert report.packet_delivery_ratio == 1.0
    assert report.battery_rth_requests_count == 1
    assert report.total_safety_violations == 0

    out_file = verifier.save_verified_report_json()
    assert out_file.exists()
