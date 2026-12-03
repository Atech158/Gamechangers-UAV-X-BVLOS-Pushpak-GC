"""
Flight Recorder Module.
Provides dedicated multi-file flight logging, asynchronous telemetry streaming,
live milestone terminal output, and Section 9.2 benchmark summaries.
"""

from __future__ import annotations
import csv
import io
import json
import logging
import os
import sys
import threading
import time
from dataclasses import dataclass, field, asdict
from datetime import datetime, timezone, timedelta
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

logger = logging.getLogger(__name__)

IST = timezone(timedelta(hours=5, minutes=30), name="IST")


def get_ist_now() -> datetime:
    """Return current time in Indian Standard Time (IST, UTC+5:30)."""
    return datetime.now(IST)


def _format_floats_to_3dp(data: Any) -> Any:
    """Recursively format floating point numbers to 3 decimal places."""
    if isinstance(data, float):
        return round(data, 3)
    elif isinstance(data, dict):
        return {k: _format_floats_to_3dp(v) for k, v in data.items()}
    elif isinstance(data, list):
        return [_format_floats_to_3dp(item) for item in data]
    return data


class FlightRecorder:
    """
    Manages dedicated per-run directory creation under logs/runs/<RUN_ID>/ containing:
      1. milestones.log: Key timestamped events and live terminal milestone stream.
      2. fleet_positions.csv: High-frequency position records.
      3. rf_communications.csv: Network packet transmission traces.
      4. safety_envelopes.csv: Minimum inter-UAV separation & constraint records.
      5. battery_power.csv: Fleet power and discharge levels.
      6. flight_summary.json: Benchmark performance metrics formatted to 3 decimal places.
    """

    def __init__(
        self,
        base_logs_dir: Union[str, Path] = "logs",
        run_prefix: Optional[str] = None,
        is_smoke_test: bool = False,
        custom_log_dir: Optional[Union[str, Path]] = None,
        l_chain_evidence: bool = False,
    ):
        self.base_logs_dir = Path(base_logs_dir)
        self.is_smoke_test = is_smoke_test
        self._lock = threading.Lock()
        self.start_time_epoch = time.time()

        ist_now = get_ist_now()
        timestamp_str = ist_now.strftime("%Y%m%d_%H%M%S_IST")

        env_log_dir = os.environ.get("UAVX_LOG_DIR")
        if custom_log_dir or env_log_dir:
            self.run_dir = Path(custom_log_dir or env_log_dir)
            self.run_id = self.run_dir.name
        elif is_smoke_test:
            smoke_dir = self.base_logs_dir / "smoke_tests"
            smoke_dir.mkdir(parents=True, exist_ok=True)
            existing = [d for d in smoke_dir.iterdir() if d.is_dir() and d.name.startswith("smoke_")]
            run_num = len(existing) + 1
            self.run_id = f"smoke_{run_num:03d}_{timestamp_str}"
            self.run_dir = smoke_dir / self.run_id
        else:
            runs_dir = self.base_logs_dir / "runs"
            runs_dir.mkdir(parents=True, exist_ok=True)
            existing = [d for d in runs_dir.iterdir() if d.is_dir() and d.name.startswith("run_")]
            run_num = len(existing) + 1
            prefix = f"{run_prefix}_" if run_prefix else ""
            self.run_id = f"{prefix}run_{run_num:03d}_{timestamp_str}"
            self.run_dir = runs_dir / self.run_id

        self.run_dir.mkdir(parents=True, exist_ok=True)

        # File paths
        self.milestones_log_path = self.run_dir / "milestones.log"
        self.fleet_positions_csv_path = self.run_dir / "fleet_positions.csv"
        self.rf_comms_csv_path = self.run_dir / "rf_communications.csv"
        self.safety_envelopes_csv_path = self.run_dir / "safety_envelopes.csv"
        self.battery_power_csv_path = self.run_dir / "battery_power.csv"
        self.flight_summary_json_path = self.run_dir / "flight_summary.json"

        # Open file handles (line-buffered for asynchronous/low-latency writes)
        self._milestones_file = open(self.milestones_log_path, mode="a", encoding="utf-8", buffering=1)
        self._positions_file = open(self.fleet_positions_csv_path, mode="w", newline="", encoding="utf-8", buffering=1)
        self._rf_comms_file = open(self.rf_comms_csv_path, mode="w", newline="", encoding="utf-8", buffering=1)
        self._safety_file = open(self.safety_envelopes_csv_path, mode="w", newline="", encoding="utf-8", buffering=1)
        self._battery_file = open(self.battery_power_csv_path, mode="w", newline="", encoding="utf-8", buffering=1)

        # Initialize CSV writers and headers
        self._positions_writer = csv.writer(self._positions_file)
        self._positions_writer.writerow([
            "timestamp", "uav_id", "x_m", "y_m", "z_m", "lat", "lon", "alt_agl", "speed_mps", "heading_deg"
        ])

        self._rf_comms_writer = csv.writer(self._rf_comms_file)
        self._rf_comms_writer.writerow(
            ["timestamp", "src_uav", "airborne", "link_status", "relay_path", "dst", "hop_count",
             "all_airborne_connected"] if l_chain_evidence else
            ["timestamp", "packet_id", "src_uav", "relay_path", "dst", "hop_count", "latency_ms", "pdr_pct"]
        )

        self._safety_writer = csv.writer(self._safety_file)
        self._safety_writer.writerow(
            ["timestamp", "min_inter_uav_sep_m", "closest_pair", "separation_limit_m", "envelope_status"]
            if l_chain_evidence else
            ["timestamp", "min_inter_uav_sep_m", "closest_pair", "max_speed_mps", "max_height_m", "geofence_status"]
        )

        self._battery_writer = csv.writer(self._battery_file)
        self._battery_writer.writerow([
            "timestamp", "uav_id", "battery_soc_pct", "voltage", "rth_status"
        ])

    def get_relative_time(self, time_s: Optional[float] = None) -> float:
        """Get relative simulation time in seconds."""
        if time_s is not None:
            return float(time_s)
        return max(0.0, time.time() - self.start_time_epoch)

    def record_milestone(
        self,
        category: str,
        message: str,
        time_s: Optional[float] = None,
        echo_terminal: bool = True,
    ) -> str:
        """
        Record a key flight milestone event into milestones.log and stream live to terminal.
        Format: [T+002.1s] [CATEGORY] message
        """
        rel_time = self.get_relative_time(time_s)
        formatted_line = f"[T+{rel_time:05.1f}s] [{category.upper():s}] {message.strip()}"
        
        with self._lock:
            if self._milestones_file and not self._milestones_file.closed:
                self._milestones_file.write(formatted_line + "\n")
                self._milestones_file.flush()

        if echo_terminal:
            sys.stdout.write(formatted_line + "\n")
            sys.stdout.flush()

        return formatted_line

    def record_fleet_position(
        self,
        timestamp: float,
        uav_id: str,
        x_m: float,
        y_m: float,
        z_m: float,
        lat: float,
        lon: float,
        alt_agl: float,
        speed_mps: float,
        heading_deg: float,
    ) -> None:
        """Log high-frequency position record."""
        with self._lock:
            if self._positions_file and not self._positions_file.closed:
                self._positions_writer.writerow([
                    f"{timestamp:.3f}",
                    uav_id,
                    f"{x_m:.3f}",
                    f"{y_m:.3f}",
                    f"{z_m:.3f}",
                    f"{lat:.6f}",
                    f"{lon:.6f}",
                    f"{alt_agl:.3f}",
                    f"{speed_mps:.3f}",
                    f"{heading_deg:.2f}",
                ])
                self._positions_file.flush()

    def record_rf_communication(
        self,
        timestamp: float,
        packet_id: Union[int, str],
        src_uav: str,
        relay_path: str,
        dst: str,
        hop_count: int,
        latency_ms: float,
        pdr_pct: float,
    ) -> None:
        """Log network packet transmission trace."""
        with self._lock:
            if self._rf_comms_file and not self._rf_comms_file.closed:
                self._rf_comms_writer.writerow([
                    f"{timestamp:.3f}",
                    str(packet_id),
                    src_uav,
                    relay_path,
                    dst,
                    hop_count,
                    f"{latency_ms:.3f}",
                    f"{pdr_pct:.3f}",
                ])
                self._rf_comms_file.flush()

    def record_safety_envelope(
        self,
        timestamp: float,
        min_inter_uav_sep_m: float,
        closest_pair: str,
        max_speed_mps: float,
        max_height_m: float,
        geofence_status: str,
    ) -> None:
        """Log safety distance and constraint verification trace."""
        with self._lock:
            if self._safety_file and not self._safety_file.closed:
                self._safety_writer.writerow([
                    f"{timestamp:.3f}",
                    f"{min_inter_uav_sep_m:.3f}",
                    closest_pair,
                    f"{max_speed_mps:.3f}",
                    f"{max_height_m:.3f}",
                    geofence_status,
                ])
                self._safety_file.flush()

    def record_l_chain_sample(self, timestamp, rf_rows, separation, pair, limit, status):
        """Write one modeled connectivity and measured separation snapshot."""
        with self._lock:
            if not self._rf_comms_file.closed:
                self._rf_comms_writer.writerows(rf_rows)
            if not self._safety_file.closed:
                self._safety_writer.writerow([f"{timestamp:.3f}",
                    "" if separation is None else f"{separation:.3f}", pair, limit, status])

    def record_battery_power(
        self,
        timestamp: float,
        uav_id: str,
        battery_soc_pct: float,
        voltage: float,
        rth_status: str,
    ) -> None:
        """Log fleet power and State-of-Charge trace."""
        with self._lock:
            if self._battery_file and not self._battery_file.closed:
                self._battery_writer.writerow([
                    f"{timestamp:.3f}",
                    uav_id,
                    f"{battery_soc_pct:.3f}",
                    f"{voltage:.3f}",
                    rth_status,
                ])
                self._battery_file.flush()

    def save_flight_summary(self, summary_data: Union[Dict[str, Any], Any]) -> Path:
        """
        Export benchmark performance summary metrics formatted to 3 decimal places
        matching the Section 9.2 table requirements.
        """
        if hasattr(summary_data, "__dict__") and not isinstance(summary_data, dict):
            raw_dict = asdict(summary_data) if hasattr(summary_data, "__dataclass_fields__") else summary_data.__dict__
        else:
            raw_dict = dict(summary_data)

        formatted_summary = _format_floats_to_3dp(raw_dict)

        with self._lock:
            with open(self.flight_summary_json_path, mode="w", encoding="utf-8") as f:
                json.dump(formatted_summary, f, indent=2)

        return self.flight_summary_json_path

    def close(self) -> None:
        """Flush and close all open file handles."""
        with self._lock:
            for handle in [
                self._milestones_file,
                self._positions_file,
                self._rf_comms_file,
                self._safety_file,
                self._battery_file,
            ]:
                if handle and not handle.closed:
                    try:
                        handle.flush()
                        handle.close()
                    except Exception:
                        pass


def get_flight_recorder(
    base_logs_dir: Union[str, Path] = "logs",
    run_prefix: Optional[str] = None,
    is_smoke_test: bool = False,
    custom_log_dir: Optional[Union[str, Path]] = None,
) -> FlightRecorder:
    """Factory helper to create or retrieve FlightRecorder instance."""
    return FlightRecorder(
        base_logs_dir=base_logs_dir,
        run_prefix=run_prefix,
        is_smoke_test=is_smoke_test,
        custom_log_dir=custom_log_dir,
    )
