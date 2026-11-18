"""
Unit and regression tests for UAV-X mission completion-based termination,
wall-clock watchdog monitoring, and CSV telemetry generation.
"""

import asyncio
import csv
import json
import pytest
from pathlib import Path

from uavx.config import LoggingConfig
from uavx.logging.flight_recorder import FlightRecorder
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.telemetry.metrics_logger import MetricsLogger, SwarmMetricsSummary
from uavx.telemetry.metrics_verifier import MetricsVerifier, VerifiedMissionReport


def test_csv_logging_population(tmp_path):
    """Verify that all 4 CSV files are populated with headers and non-zero data rows."""
    run_dir = tmp_path / "test_run_csv"
    run_dir.mkdir(parents=True, exist_ok=True)
    recorder = FlightRecorder(custom_log_dir=run_dir)

    # Record sample fleet positions (timestamp, uav_id, x_m, y_m, z_m, lat, lon, alt_agl, speed_mps, heading_deg)
    recorder.record_fleet_position(0.1, "UAV_1", 10.0, 20.0, 15.0, 12.9716, 77.5946, 15.0, 5.0, 90.0)
    recorder.record_fleet_position(0.1, "UAV_2", 15.0, 25.0, 15.0, 12.9717, 77.5947, 15.0, 4.8, 45.0)

    # Record RF communications (timestamp, packet_id, src_uav, relay_path, dst, hop_count, latency_ms, pdr_pct)
    recorder.record_rf_communication(0.2, 101, "UAV_1", "UAV_2->GCS_0", "GCS_0", 2, 24.5, 100.0)
    recorder.record_rf_communication(0.3, 102, "UAV_2", "GCS_0", "GCS_0", 1, 12.0, 100.0)

    # Record Safety Envelopes (timestamp, min_inter_uav_sep_m, closest_pair, max_speed_mps, max_height_m, geofence_status)
    recorder.record_safety_envelope(0.2, 25.4, "UAV_1-UAV_2", 4.9, 15.2, "COMPLIANT")
    recorder.record_safety_envelope(0.3, 24.8, "UAV_1-UAV_2", 5.0, 15.0, "COMPLIANT")

    # Record Battery Power (timestamp, uav_id, battery_soc_pct, voltage, rth_status)
    recorder.record_battery_power(0.2, "UAV_1", 95.0, 22.2, "NORMAL")
    recorder.record_battery_power(0.2, "UAV_2", 94.0, 22.1, "NORMAL")

    recorder.close()

    # Verify fleet_positions.csv
    pos_file = run_dir / "fleet_positions.csv"
    assert pos_file.exists()
    with open(pos_file, mode="r", encoding="utf-8") as f:
        reader = list(csv.reader(f))
        assert len(reader) == 3  # Header + 2 data rows
        assert "timestamp" in reader[0]
        assert reader[1][1] == "UAV_1"

    # Verify rf_communications.csv
    rf_file = run_dir / "rf_communications.csv"
    assert rf_file.exists()
    with open(rf_file, mode="r", encoding="utf-8") as f:
        reader = list(csv.reader(f))
        assert len(reader) == 3  # Header + 2 data rows
        assert reader[0] == [
            "timestamp", "packet_id", "src_uav", "relay_path", "dst",
            "hop_count", "latency_ms", "pdr_pct"
        ]
        assert reader[1][1] == "101"
        assert reader[1][2] == "UAV_1"
        assert reader[1][3] == "UAV_2->GCS_0"

    # Verify safety_envelopes.csv
    safety_file = run_dir / "safety_envelopes.csv"
    assert safety_file.exists()
    with open(safety_file, mode="r", encoding="utf-8") as f:
        reader = list(csv.reader(f))
        assert len(reader) == 3  # Header + 2 data rows
        assert reader[0] == [
            "timestamp", "min_inter_uav_sep_m", "closest_pair", "max_speed_mps",
            "max_height_m", "geofence_status"
        ]
        assert reader[1][2] == "UAV_1-UAV_2"

    # Verify battery_power.csv
    batt_file = run_dir / "battery_power.csv"
    assert batt_file.exists()
    with open(batt_file, mode="r", encoding="utf-8") as f:
        reader = list(csv.reader(f))
        assert len(reader) == 3  # Header + 2 data rows
        assert reader[0] == [
            "timestamp", "uav_id", "battery_soc_pct", "voltage", "rth_status"
        ]
        assert reader[1][1] == "UAV_1"
        assert float(reader[1][2]) == 95.0


def test_wall_clock_and_termination_summary_integration(tmp_path):
    """Verify that FlightRecorder and MetricsVerifier record wall-clock duration and termination reason."""
    run_dir = tmp_path / "test_run_summary"
    run_dir.mkdir(parents=True, exist_ok=True)
    recorder = FlightRecorder(custom_log_dir=run_dir)

    summary = SwarmMetricsSummary(
        mission_elapsed_time_s=150.0,
        wall_clock_duration_s=150.2,
        termination_reason="all_pois_completed",
        total_pois=10,
        completed_pois=10,
        mission_completion_rate_pct=100.0,
        priority_weighted_score=100.0,
        total_packets_generated=250,
        total_packets_delivered=250,
        packet_delivery_ratio=1.0,
    )

    recorder.save_flight_summary(summary)
    recorder.close()

    summary_path = run_dir / "flight_summary.json"
    assert summary_path.exists()

    with open(summary_path, "r", encoding="utf-8") as f:
        data = json.load(f)
        assert data["wall_clock_duration_s"] == 150.2
        assert data["termination_reason"] == "all_pois_completed"
        assert data["completed_pois"] == 10
        assert data["total_pois"] == 10

    # Verify verification tool parses wall_clock_duration_s and termination_reason correctly
    verifier = MetricsVerifier(run_dir)
    report = verifier.verify()
    assert report.total_pois == 10
    assert report.completed_pois == 10
    assert report.wall_clock_duration_s == 150.2
    assert report.termination_reason == "all_pois_completed"
