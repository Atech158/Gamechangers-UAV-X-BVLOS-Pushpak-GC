"""
Flight Run Logger Module.
Structured simulation flight recorder managing timestamped run directories,
detailed text flight logs, and machine-readable JSON summaries.
"""

from __future__ import annotations
import json
import logging
import os
import re
import time
from dataclasses import dataclass, field, asdict
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

logger = logging.getLogger(__name__)


@dataclass
class TelemetryPoint:
    timestamp_epoch: float
    time_relative_s: float
    uav_id: str
    role: str
    flight_mode: str
    armed: bool
    in_air: bool
    latitude_deg: float
    longitude_deg: float
    relative_altitude_m: float
    absolute_altitude_m: float
    local_x_m: float = 0.0
    local_y_m: float = 0.0
    local_z_m: float = 0.0
    yaw_deg: float = 0.0
    battery_percentage: float = 100.0


@dataclass
class ActionEvent:
    timestamp_epoch: float
    time_relative_s: float
    uav_id: str
    role: str
    action_type: str  # ARM, TAKEOFF, GOTO, HOLD, LOITER, DWELL, LAND, RTL
    target_poi_id: Optional[str] = None
    target_latitude_deg: Optional[float] = None
    target_longitude_deg: Optional[float] = None
    target_altitude_m: Optional[float] = None
    details: str = ""


@dataclass
class PoILifecycleEvent:
    timestamp_epoch: float
    time_relative_s: float
    poi_id: str
    uav_id: str
    event_type: str  # ASSIGNED, ARRIVED, DWELL_START, DWELL_COMPLETE, SURVEY_COMPLETE, PREEMPTED
    distance_to_poi_m: float
    priority: int = 0
    payload_packets: int = 0
    details: str = ""


from datetime import datetime, timezone, timedelta

IST = timezone(timedelta(hours=5, minutes=30), name="IST")


def get_ist_now() -> datetime:
    """Return current time in Indian Standard Time (IST, UTC+5:30)."""
    return datetime.now(IST)


class FlightRunLogger:
    """
    Manages dedicated per-run directory creation under logs/runs/ (evaluation)
    or logs/smoke_tests/ (smoke tests) with IST timestamps and structured flight artifacts.
    """

    def __init__(
        self,
        base_logs_dir: str = "logs",
        run_prefix: Optional[str] = None,
        is_smoke_test: bool = False,
        custom_log_dir: Optional[str] = None,
    ):
        env_log_dir = os.environ.get("UAVX_LOG_DIR")
        env_smoke = os.environ.get("UAVX_SMOKE_TEST", "").lower() in ("1", "true", "yes")
        is_smoke = is_smoke_test or env_smoke

        self.base_logs_dir = Path(base_logs_dir)
        ist_now = get_ist_now()
        timestamp_str = ist_now.strftime("%Y%m%d_%H%M%S_IST")

        if custom_log_dir or env_log_dir:
            self.run_dir = Path(custom_log_dir or env_log_dir)
            self.run_id = self.run_dir.name
            self.run_number = 1
            self.run_dir.mkdir(parents=True, exist_ok=True)
            self.runs_root = self.run_dir.parent
        elif is_smoke:
            self.runs_root = self.base_logs_dir / "smoke_tests"
            self.runs_root.mkdir(parents=True, exist_ok=True)
            self.run_prefix = run_prefix or "smoke"
            self.run_number = self._determine_next_sequence_number("smoke")
            self.run_id = f"smoke_{self.run_number:03d}_{timestamp_str}"
            self.run_dir = self.runs_root / self.run_id
            self.run_dir.mkdir(parents=True, exist_ok=True)
        else:
            self.runs_root = self.base_logs_dir / "runs"
            self.runs_root.mkdir(parents=True, exist_ok=True)
            self.run_prefix = run_prefix or "run"
            self.run_number = self._determine_next_sequence_number("run")
            self.run_id = f"run_{self.run_number:03d}_{timestamp_str}"
            self.run_dir = self.runs_root / self.run_id
            self.run_dir.mkdir(parents=True, exist_ok=True)

        self.telemetry_log_path = self.run_dir / "flight_telemetry.log"
        self.summary_json_path = self.run_dir / "flight_summary.json"

        self.start_time_epoch: float = time.time()
        self.action_history: List[ActionEvent] = []
        self.poi_events: List[PoILifecycleEvent] = []
        self.telemetry_history: List[TelemetryPoint] = []
        self._last_action_keys: Dict[str, Tuple[Tuple[Any, ...], float]] = {}
        self.metadata: Dict[str, Any] = {
            "run_id": self.run_id,
            "run_number": self.run_number,
            "is_smoke_test": is_smoke,
            "timezone": "IST (UTC+05:30)",
            "start_time_iso": ist_now.isoformat(),
            "start_time_ist": ist_now.strftime("%d-%b-%Y %I:%M:%S %p IST"),
            "start_time_epoch": self.start_time_epoch,
        }

        # Initialize log file with header
        with open(self.telemetry_log_path, "w", encoding="utf-8") as f:
            f.write("=" * 80 + "\n")
            f.write(f" UAV-X FLIGHT TELEMETRY & EVENT RECORDER - {self.run_id}\n")
            f.write(f" Mode: {'SMOKE_TEST' if is_smoke else 'EVALUATION_RUN'}\n")
            f.write(f" Timezone: Indian Standard Time (IST, UTC+05:30)\n")
            f.write(f" Started: {self.metadata['start_time_ist']} ({self.metadata['start_time_iso']})\n")
            f.write("=" * 80 + "\n\n")

        logger.info("[FlightRunLogger] Initialized run recorder: %s", self.run_dir)

    def _determine_next_sequence_number(self, prefix: str) -> int:
        """Scan existing runs/smoke tests and increment sequence number."""
        max_num = 0
        if hasattr(self, "runs_root") and self.runs_root.exists():
            for entry in self.runs_root.iterdir():
                if entry.is_dir():
                    m = re.match(rf"{prefix}_(\d+)_", entry.name)
                    if m:
                        num = int(m.group(1))
                        if num > max_num:
                            max_num = num
        return max_num + 1

    def get_relative_time(self, now_s: Optional[float] = None) -> float:
        """Compute relative mission elapsed seconds T+s."""
        t = now_s if now_s is not None else time.time()
        return round(t - self.start_time_epoch, 2)

    def record_telemetry(
        self,
        uav_id: str,
        role: str,
        flight_mode: str,
        armed: bool,
        in_air: bool,
        latitude_deg: float,
        longitude_deg: float,
        relative_altitude_m: float,
        absolute_altitude_m: float,
        local_x_m: float = 0.0,
        local_y_m: float = 0.0,
        local_z_m: float = 0.0,
        yaw_deg: float = 0.0,
        battery_percentage: float = 100.0,
        now_s: Optional[float] = None,
    ) -> None:
        """Record periodic 3D spatial vehicle telemetry."""
        epoch = now_s if now_s is not None else time.time()
        rel_s = self.get_relative_time(epoch)
        point = TelemetryPoint(
            timestamp_epoch=epoch,
            time_relative_s=rel_s,
            uav_id=uav_id,
            role=role,
            flight_mode=flight_mode,
            armed=armed,
            in_air=in_air,
            latitude_deg=latitude_deg,
            longitude_deg=longitude_deg,
            relative_altitude_m=relative_altitude_m,
            absolute_altitude_m=absolute_altitude_m,
            local_x_m=local_x_m,
            local_y_m=local_y_m,
            local_z_m=local_z_m,
            yaw_deg=yaw_deg,
            battery_percentage=battery_percentage,
        )
        self.telemetry_history.append(point)

        self._last_action_keys: Dict[str, Tuple[Tuple[Any, ...], float]] = {}

    def record_action(
        self,
        uav_id: str,
        role: str,
        action_type: str,
        target_poi_id: Optional[str] = None,
        target_lat: Optional[float] = None,
        target_lon: Optional[float] = None,
        target_alt: Optional[float] = None,
        details: str = "",
        now_s: Optional[float] = None,
    ) -> None:
        """Record an explicit flight command/action dispatch (filtered against 10Hz duplicates)."""
        epoch = now_s if now_s is not None else time.time()
        
        # Debounce identical repeated commands within 4.0s
        action_key = (
            action_type,
            target_poi_id,
            round(target_lat, 4) if target_lat is not None else None,
            round(target_lon, 4) if target_lon is not None else None,
        )
        if not hasattr(self, "_last_action_keys"):
            self._last_action_keys = {}
        last_entry = self._last_action_keys.get(uav_id)
        if last_entry is not None:
            last_key, last_time = last_entry
            if last_key == action_key and (epoch - last_time) < 4.0:
                return
        self._last_action_keys[uav_id] = (action_key, epoch)

        rel_s = self.get_relative_time(epoch)
        evt = ActionEvent(
            timestamp_epoch=epoch,
            time_relative_s=rel_s,
            uav_id=uav_id,
            role=role,
            action_type=action_type,
            target_poi_id=target_poi_id,
            target_latitude_deg=target_lat,
            target_longitude_deg=target_lon,
            target_altitude_m=target_alt,
            details=details,
        )
        self.action_history.append(evt)

        # Append immediately to text telemetry log
        with open(self.telemetry_log_path, "a", encoding="utf-8") as f:
            tgt_info = f" -> POI={target_poi_id}" if target_poi_id else ""
            if target_lat is not None and target_lon is not None:
                tgt_info += f" @ ({target_lat:.6f}, {target_lon:.6f}, alt={target_alt or 0.0:.1f}m)"
            f.write(
                f"[{rel_s:06.1f}s][{uav_id}][{role.upper()}] ACTION: {action_type}{tgt_info} | {details}\n"
            )

    def record_poi_event(
        self,
        poi_id: str,
        uav_id: str,
        event_type: str,
        distance_to_poi_m: float,
        priority: int = 0,
        payload_packets: int = 0,
        details: str = "",
        now_s: Optional[float] = None,
    ) -> None:
        """Record a PoI lifecycle progression event."""
        epoch = now_s if now_s is not None else time.time()
        rel_s = self.get_relative_time(epoch)
        evt = PoILifecycleEvent(
            timestamp_epoch=epoch,
            time_relative_s=rel_s,
            poi_id=poi_id,
            uav_id=uav_id,
            event_type=event_type,
            distance_to_poi_m=round(distance_to_poi_m, 2),
            priority=priority,
            payload_packets=payload_packets,
            details=details,
        )
        self.poi_events.append(evt)

        with open(self.telemetry_log_path, "a", encoding="utf-8") as f:
            f.write(
                f"[{rel_s:06.1f}s][{uav_id}] POI_EVENT: {poi_id} ({event_type}) "
                f"dist={distance_to_poi_m:.1f}m, P{priority}, pkts={payload_packets} | {details}\n"
            )

    def write_periodic_telemetry_snapshot(self, telemetry_map: Dict[str, Any], roles: Dict[str, str], rel_s: float) -> None:
        """Write compact 3D spatial snapshot to flight_telemetry.log."""
        with open(self.telemetry_log_path, "a", encoding="utf-8") as f:
            f.write(f"\n--- [T+{rel_s:05.1f}s] FLEET SPATIAL TELEMETRY SNAPSHOT ---\n")
            for u_id, t in telemetry_map.items():
                role = roles.get(u_id, "unknown")
                arm_str = "ARMED" if t.armed else "DISARMED"
                air_str = "AIR" if t.in_air else "GND"
                f.write(
                    f"  {u_id:5s} [{role.upper():8s}] {arm_str:8s} {air_str:3s} mode={t.flight_mode:10s} "
                    f"pos=({t.latitude_deg:.6f}, {t.longitude_deg:.6f}) "
                    f"alt_rel={t.relative_altitude_m:5.1f}m alt_amsl={t.absolute_altitude_m:5.1f}m "
                    f"roll={getattr(t, 'roll_deg', 0.0):.1f}deg pitch={getattr(t, 'pitch_deg', 0.0):.1f}deg "
                    f"bat={t.battery_percentage:3.0f}%\n"
                )
            f.write("-" * 60 + "\n")

    def finalize(self, mission_metrics: Dict[str, Any]) -> str:
        """Finalize and save flight_summary.json and summary banner with IST timestamps."""
        end_time_epoch = time.time()
        duration_s = mission_metrics.get("mission_elapsed_time_s", round(end_time_epoch - self.start_time_epoch, 2))
        ist_end = get_ist_now()
        
        self.metadata["end_time_iso"] = ist_end.isoformat()
        self.metadata["end_time_ist"] = ist_end.strftime("%d-%b-%Y %I:%M:%S %p IST")
        self.metadata["end_time_epoch"] = end_time_epoch
        self.metadata["total_duration_s"] = round(duration_s, 2)

        summary_data = {
            "metadata": self.metadata,
            "mission_metrics": mission_metrics,
            "operational_area_m2": mission_metrics.get("operational_area_m2", 1000000.0),
            "gcs_standoff_distance_m": mission_metrics.get("gcs_standoff_distance_m", 75.0),
            "geofence_violations": mission_metrics.get("geofence_violations", 0),
            "no_geofence_breach": mission_metrics.get("no_geofence_breach", True),
            "min_inter_uav_separation_m": mission_metrics.get("min_inter_uav_separation_m", 20.0),
            "safety_violation_count": mission_metrics.get("safety_violation_count", 0),
            "max_height_recorded_m": mission_metrics.get("max_height_recorded_m", 0.0),
            "max_flight_speed_limit_mps": mission_metrics.get("max_flight_speed_limit_mps", 5.0),
            "max_speed_recorded_mps": mission_metrics.get("max_speed_recorded_mps", 0.0),
            "speed_violation_count": mission_metrics.get("speed_violation_count", 0),
            "max_reporting_latency_limit_s": mission_metrics.get("max_reporting_latency_limit_s", 10.0),
            "max_reporting_latency_recorded_s": mission_metrics.get("max_reporting_latency_recorded_s", 0.0),
            "reporting_latency_breach_count": mission_metrics.get("reporting_latency_breach_count", 0),
            "poi_lifecycle_events": [asdict(e) for e in self.poi_events],
            "action_history": [asdict(e) for e in self.action_history],
            "telemetry_points_count": len(self.telemetry_history),
        }

        with open(self.summary_json_path, "w", encoding="utf-8") as f:
            json.dump(summary_data, f, indent=2)

        with open(self.telemetry_log_path, "a", encoding="utf-8") as f:
            f.write("\n" + "=" * 80 + "\n")
            f.write(" FLIGHT RUN SUMMARY & EVALUATION METRICS\n")
            f.write(f" Finished:               {self.metadata['end_time_ist']}\n")
            f.write("=" * 80 + "\n")
            f.write(f" Total Duration:         {duration_s:.1f} s\n")
            f.write(f" Completed PoIs:         {mission_metrics.get('completed_pois', 0)} / {mission_metrics.get('total_pois', 5)}\n")
            comp_rate = mission_metrics.get('mission_completion_rate_pct', mission_metrics.get('completion_rate_percent', 0.0))
            score = mission_metrics.get("priority_weighted_score")
            completion_text = f"{comp_rate:.1f} %" if comp_rate is not None else "N/A"
            score_text = f"{score:.2f} / 100.0" if score is not None else "N/A"
            f.write(f" Completion Rate:        {completion_text}\n")
            f.write(f" Priority Weighted Score: {score_text}\n")
            f.write(f" Operational Area:       {mission_metrics.get('operational_area_m2', 1000000.0):.0f} m2 (GCS Standoff: {mission_metrics.get('gcs_standoff_distance_m', 75.0):.1f}m)\n")
            f.write(f" Min Separation:         {mission_metrics.get('min_inter_uav_separation_m', 20.0):.2f} m\n")
            f.write(f" Max Height Observed:    {mission_metrics.get('max_height_recorded_m', 0.0):.2f} m\n")
            f.write(f" Max Speed Observed:     {mission_metrics.get('max_speed_recorded_mps', 0.0):.2f} m/s (Limit: 5.0m/s)\n")
            f.write(f" Internal Routing Latency: {mission_metrics.get('max_reporting_latency_recorded_s', 0.0):.2f} s (legacy relay only, NOT detection-to-GCS)\n")
            f.write(f" Geofence Violations:    {mission_metrics.get('geofence_violations', 0)} (No Breach: {mission_metrics.get('no_geofence_breach', True)})\n")
            f.write(f" Safety Violations:      {mission_metrics.get('safety_violation_count', 0)}\n")
            f.write(f" Action Dispatches:      {len(self.action_history)}\n")
            f.write(f" PoI Lifecycle Events:   {len(self.poi_events)}\n")
            f.write(f" Saved Summary:          {self.summary_json_path}\n")
            f.write("=" * 80 + "\n")

        logger.info("[FlightRunLogger] Finalized flight run %s. Summary: %s", self.run_id, self.summary_json_path)
        return str(self.run_dir)
