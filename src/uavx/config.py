"""
Configuration Loader and Dataclasses for UAV-X Swarm.
Parses parameter-driven mission YAML files into typed configuration models.
"""

from __future__ import annotations
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Dict, Any
import yaml


@dataclass
class MissionInfo:
    name: str
    allotted_time_s: float
    time_step_s: float


@dataclass
class GCSConfig:
    id: str
    latitude_deg: float
    longitude_deg: float
    altitude_m: float
    local_x_m: float
    local_y_m: float
    local_z_m: float
    comm_range_m: float


@dataclass
class GeofenceConfig:
    min_lat: float
    max_lat: float
    min_lon: float
    max_lon: float
    min_alt_m: float
    max_alt_m: float


@dataclass
class BatteryConfig:
    warning_percent: float
    critical_rth_percent: float
    discharge_rate_per_min: float


@dataclass
class SafetyConfig:
    min_separation_m: float
    geofence: GeofenceConfig
    battery: BatteryConfig


@dataclass
class CommsConfig:
    default_nominal_range_m: float
    packet_size_bytes: int
    failure_consecutive_ticks: int
    recovery_timeout_s: float


@dataclass
class PointOfInterest:
    id: str
    name: str
    latitude_deg: float
    longitude_deg: float
    altitude_m: float
    priority: int
    dwell_time_s: float
    payload_packets: int
    assigned_uav: Optional[str] = None


@dataclass
class HomePosition:
    x: float
    y: float
    z: float


@dataclass
class UAVConfig:
    id: str
    mavlink_sysid: int
    mavlink_udp_port: int
    mavlink_address: str
    grpc_port: int
    initial_role: str
    home_position: HomePosition


@dataclass
class LoggingConfig:
    output_dir: str
    summary_file: str
    telemetry_rate_hz: int


@dataclass
class MissionConfig:
    mission: MissionInfo
    gcs: GCSConfig
    safety: SafetyConfig
    comms: CommsConfig
    points_of_interest: List[PointOfInterest]
    fleet: List[UAVConfig]
    logging: LoggingConfig


def load_mission_config(config_path: str | Path = "config/default_mission.yaml") -> MissionConfig:
    """Load and parse mission configuration from a YAML file."""
    path = Path(config_path)
    if not path.is_file():
        raise FileNotFoundError(f"Mission config file not found: {path.resolve()}")

    with open(path, "r", encoding="utf-8") as f:
        raw: Dict[str, Any] = yaml.safe_load(f)

    # Mission Info
    m = raw["mission"]
    mission = MissionInfo(
        name=m["name"],
        allotted_time_s=float(m["allotted_time_s"]),
        time_step_s=float(m["time_step_s"]),
    )

    # GCS
    g = raw["gcs"]
    gcs = GCSConfig(
        id=g["id"],
        latitude_deg=float(g["latitude_deg"]),
        longitude_deg=float(g["longitude_deg"]),
        altitude_m=float(g["altitude_m"]),
        local_x_m=float(g["local_x_m"]),
        local_y_m=float(g["local_y_m"]),
        local_z_m=float(g["local_z_m"]),
        comm_range_m=float(g["comm_range_m"]),
    )

    # Safety
    s = raw["safety"]
    gf = s["geofence"]
    bat = s["battery"]
    safety = SafetyConfig(
        min_separation_m=float(s["min_separation_m"]),
        geofence=GeofenceConfig(
            min_lat=float(gf["min_lat"]),
            max_lat=float(gf["max_lat"]),
            min_lon=float(gf["min_lon"]),
            max_lon=float(gf["max_lon"]),
            min_alt_m=float(gf["min_alt_m"]),
            max_alt_m=float(gf["max_alt_m"]),
        ),
        battery=BatteryConfig(
            warning_percent=float(bat["warning_percent"]),
            critical_rth_percent=float(bat["critical_rth_percent"]),
            discharge_rate_per_min=float(bat["discharge_rate_per_min"]),
        ),
    )

    # Comms
    c = raw["comms"]
    comms = CommsConfig(
        default_nominal_range_m=float(c["default_nominal_range_m"]),
        packet_size_bytes=int(c["packet_size_bytes"]),
        failure_consecutive_ticks=int(c["failure_consecutive_ticks"]),
        recovery_timeout_s=float(c["recovery_timeout_s"]),
    )

    # PoIs
    pois = [
        PointOfInterest(
            id=p["id"],
            name=p["name"],
            latitude_deg=float(p["latitude_deg"]),
            longitude_deg=float(p["longitude_deg"]),
            altitude_m=float(p["altitude_m"]),
            priority=int(p["priority"]),
            dwell_time_s=float(p["dwell_time_s"]),
            payload_packets=int(p["payload_packets"]),
            assigned_uav=p.get("assigned_uav"),
        )
        for p in raw.get("points_of_interest", [])
    ]

    # Fleet
    fleet = [
        UAVConfig(
            id=u["id"],
            mavlink_sysid=int(u["mavlink_sysid"]),
            mavlink_udp_port=int(u.get("mavlink_udp_port", 14540 + idx)),
            mavlink_address=u.get("mavlink_address", f"udp://:{u.get('mavlink_udp_port', 14540 + idx)}"),
            grpc_port=int(u["grpc_port"]),
            initial_role=u["initial_role"],
            home_position=HomePosition(
                x=float(u["home_position"]["x"]),
                y=float(u["home_position"]["y"]),
                z=float(u["home_position"]["z"]),
            ),
        )
        for idx, u in enumerate(raw.get("fleet", []))
    ]

    # Logging
    log = raw["logging"]
    logging_cfg = LoggingConfig(
        output_dir=log["output_dir"],
        summary_file=log["summary_file"],
        telemetry_rate_hz=int(log["telemetry_rate_hz"]),
    )

    return MissionConfig(
        mission=mission,
        gcs=gcs,
        safety=safety,
        comms=comms,
        points_of_interest=pois,
        fleet=fleet,
        logging=logging_cfg,
    )
