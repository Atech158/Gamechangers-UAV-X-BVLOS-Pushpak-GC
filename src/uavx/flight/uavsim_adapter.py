"""
UAVSim Environment Adapter for MeitY / PUSHPAK Grand Challenge.
Provides dynamic simulation manifest discovery, zero hard-coded vehicle parsing,
and bounded MAVLink heartbeat verification.
"""

from __future__ import annotations

import json
import logging
import os
import socket
import struct
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

logger = logging.getLogger(__name__)


@dataclass
class UAVSimVehicle:
    """Represents a dynamically discovered UAV in the uavsim environment."""
    name: str
    sysid: int
    mavlink_endpoint: str
    extra_endpoints: List[str] = field(default_factory=list)
    spawn_enu: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    spawn_geo: Optional[Tuple[float, float]] = None
    camera_ros_topic: Optional[str] = None
    type: str = "ardupilot_iris_gimbal"
    airframe: str = "iris"
    backend: str = "ardupilot"
    index: int = 0
    capabilities: Dict[str, Any] = field(default_factory=dict)
    run_dir: Optional[str] = None
    # Phase 1.1: identity facts the manifest did not state (the parser filled in a guess). Never bound for flight.
    identity_issues: List[str] = field(default_factory=list)


@dataclass
class UAVSimManifest:
    """Parsed run manifest from uavsim."""
    schema_version: int
    world_name: str
    origin_geo: Dict[str, float]
    roi: Dict[str, Any]
    gcs: Dict[str, Any]
    targets: Dict[str, Any]
    vehicles: List[UAVSimVehicle]
    raw_manifest: Dict[str, Any] = field(default_factory=dict)

    @property
    def vehicle_count(self) -> int:
        return len(self.vehicles)


@dataclass
class HeartbeatCheckResult:
    """Result of MAVLink connectivity and heartbeat verification."""
    name: str
    sysid: int
    mavlink_endpoint: str
    spawn_enu: Tuple[float, float, float]
    heartbeat_status: str  # "OK", "TIMEOUT", "SYSID_MISMATCH", "ERROR"
    camera_topic: Optional[str] = None
    observed_sysid: Optional[int] = None
    latency_ms: float = 0.0
    details: str = ""

    @property
    def is_ok(self) -> bool:
        return self.heartbeat_status == "OK"


class UAVSimEnvironmentAdapter:
    """
    Adapter to dynamically discover and verify uavsim vehicles from run manifests.
    No vehicle count, ports, sysids, or coordinates are hardcoded.
    """

    def __init__(self, manifest_path: Optional[Union[str, Path]] = None):
        self.manifest_path = Path(manifest_path) if manifest_path else None
        self.manifest: Optional[UAVSimManifest] = None
        if self.manifest_path and self.manifest_path.exists():
            self.load_manifest(self.manifest_path)

    def load_manifest(self, source: Union[str, Path, Dict[str, Any]]) -> UAVSimManifest:
        """
        Load and validate a uavsim manifest from a file path, string, or dictionary.
        """
        if isinstance(source, dict):
            data = source
        else:
            path = Path(source)
            if not path.is_file():
                raise FileNotFoundError(f"Manifest file not found: {path}")
            try:
                content = path.read_text(encoding="utf-8")
                data = json.loads(content)
            except Exception as e:
                raise ValueError(f"Failed to parse manifest JSON from {path}: {e}") from e

        if not isinstance(data, dict):
            raise ValueError("Manifest content must be a JSON object")

        # Validate required root keys
        if "vehicles" not in data or not isinstance(data["vehicles"], list):
            raise ValueError("Invalid manifest: missing or non-list 'vehicles' field")

        world_data = data.get("world", {})
        origin_geo = world_data.get("origin", {
            "latitude_deg": 0.0,
            "longitude_deg": 0.0,
            "elevation_m": 0.0,
        })

        vehicles: List[UAVSimVehicle] = []
        for idx, v_data in enumerate(data["vehicles"]):
            if not isinstance(v_data, dict):
                logger.warning("Skipping non-dict vehicle entry at index %d", idx)
                continue

            v_name = v_data.get("name", f"uav_{idx}")
            sysid = int(v_data.get("sysid", idx + 1))

            issues = [f"no {k!r} in the manifest" for k in ("name", "sysid") if v_data.get(k) in (None, "")]
            raw_sysid = v_data.get("sysid")
            if isinstance(raw_sysid, bool) or (isinstance(raw_sysid, float) and raw_sysid != int(raw_sysid)):
                issues.append(f"sysid {raw_sysid!r} is not an integer")
            raw_enu = (v_data.get("spawn") or {}).get("enu")
            if not isinstance(raw_enu, (list, tuple)) or len(raw_enu) < 3:
                issues.append("no spawn position in the manifest")

            endpoints = v_data.get("endpoints", {})
            mav_endpoint = endpoints.get("mavlink", "")
            extra_endpoints = endpoints.get("extra_out", [])
            if isinstance(extra_endpoints, str):
                extra_endpoints = [extra_endpoints]

            spawn_info = v_data.get("spawn", {})
            enu_list = spawn_info.get("enu", [0.0, 0.0, 0.0])
            spawn_enu = (
                float(enu_list[0]) if len(enu_list) > 0 else 0.0,
                float(enu_list[1]) if len(enu_list) > 1 else 0.0,
                float(enu_list[2]) if len(enu_list) > 2 else 0.0,
            )

            geo_list = spawn_info.get("geo")
            spawn_geo = (float(geo_list[0]), float(geo_list[1])) if geo_list and len(geo_list) >= 2 else None

            # Extract camera ROS topic if present in capabilities (sensors list or camera dict)
            caps = v_data.get("capabilities", {})
            camera_topic = None
            if isinstance(caps, dict):
                sensors = caps.get("sensors", [])
                if isinstance(sensors, list):
                    for s in sensors:
                        if isinstance(s, dict) and s.get("id") == "camera":
                            ros_info = s.get("ros", {})
                            if isinstance(ros_info, dict) and "topic" in ros_info:
                                camera_topic = ros_info["topic"]
                                break
                if not camera_topic:
                    cam_info = caps.get("camera", {})
                    if isinstance(cam_info, dict):
                        camera_topic = cam_info.get("ros_topic")
            if not camera_topic:
                camera_topic = f"/{v_name}/gimbal_cam/image_raw"

            vehicle = UAVSimVehicle(
                name=v_name,
                sysid=sysid,
                mavlink_endpoint=mav_endpoint,
                extra_endpoints=list(extra_endpoints),
                spawn_enu=spawn_enu,
                spawn_geo=spawn_geo,
                camera_ros_topic=camera_topic,
                type=v_data.get("type", "unknown"),
                airframe=v_data.get("airframe", "unknown"),
                backend=v_data.get("backend", "unknown"),
                index=int(v_data.get("index", idx)),
                capabilities=caps,
                run_dir=v_data.get("run_dir"),
                identity_issues=issues,
            )
            vehicles.append(vehicle)

        self.manifest = UAVSimManifest(
            schema_version=int(data.get("schema_version", 4)),
            world_name=world_data.get("name", "unknown"),
            origin_geo=origin_geo,
            roi=data.get("roi", {}),
            gcs=data.get("gcs", {}),
            targets=data.get("targets", {}),
            vehicles=vehicles,
            raw_manifest=data,
        )
        return self.manifest

    def discover_vehicles(self) -> List[UAVSimVehicle]:
        """Return the list of dynamically discovered vehicles from the loaded manifest."""
        if not self.manifest:
            raise RuntimeError("No manifest loaded. Call load_manifest() first.")
        return list(self.manifest.vehicles)

    def get_vehicle_endpoints(self) -> Dict[str, str]:
        """Return a mapping of vehicle name to primary MAVLink endpoint."""
        vehicles = self.discover_vehicles()
        return {v.name: v.mavlink_endpoint for v in vehicles}

    def get_spawn_positions(self) -> Dict[str, Tuple[float, float, float]]:
        """Return a mapping of vehicle name to local ENU spawn coordinates."""
        vehicles = self.discover_vehicles()
        return {v.name: v.spawn_enu for v in vehicles}

    def check_vehicle_heartbeat(
        self,
        vehicle: UAVSimVehicle,
        timeout_s: float = 3.0,
        prefer_pymavlink: bool = False,
    ) -> HeartbeatCheckResult:
        """
        Connect to a vehicle's MAVLink endpoint and wait for a heartbeat.
        Verifies received system id matches the manifest vehicle sysid.
        """
        endpoint = vehicle.mavlink_endpoint
        if not endpoint:
            return HeartbeatCheckResult(
                name=vehicle.name,
                sysid=vehicle.sysid,
                mavlink_endpoint="",
                spawn_enu=vehicle.spawn_enu,
                heartbeat_status="ERROR",
                camera_topic=vehicle.camera_ros_topic,
                details="Vehicle manifest has no mavlink endpoint",
            )

        # Parse endpoint string, e.g. "udp:127.0.0.1:14650" or "127.0.0.1:14650"
        clean_ep = endpoint
        if clean_ep.startswith("udp:"):
            clean_ep = clean_ep[4:]
        elif clean_ep.startswith("udpin:"):
            clean_ep = clean_ep[6:]

        parts = clean_ep.split(":")
        if len(parts) != 2:
            return HeartbeatCheckResult(
                name=vehicle.name,
                sysid=vehicle.sysid,
                mavlink_endpoint=endpoint,
                spawn_enu=vehicle.spawn_enu,
                heartbeat_status="ERROR",
                camera_topic=vehicle.camera_ros_topic,
                details=f"Invalid endpoint format: {endpoint}",
            )

        host, port_str = parts[0], parts[1]
        try:
            port = int(port_str)
        except ValueError:
            return HeartbeatCheckResult(
                name=vehicle.name,
                sysid=vehicle.sysid,
                mavlink_endpoint=endpoint,
                spawn_enu=vehicle.spawn_enu,
                heartbeat_status="ERROR",
                camera_topic=vehicle.camera_ros_topic,
                details=f"Invalid port in endpoint: {port_str}",
            )

        # Default to direct non-blocking socket parser for speed and determinism;
        # allow PyMAVLink if explicitly requested or socket fails
        if prefer_pymavlink:
            try:
                from pymavlink import mavutil
                return self._check_heartbeat_pymavlink(vehicle, endpoint, timeout_s)
            except ImportError:
                pass

        # Robust, zero-dependency socket MAVLink packet parser
        return self._check_heartbeat_socket(vehicle, host, port, timeout_s)

    def _check_heartbeat_pymavlink(self, vehicle: UAVSimVehicle, endpoint: str, timeout_s: float) -> HeartbeatCheckResult:
        from pymavlink import mavutil

        # Format endpoint for pymavlink connection
        conn_str = endpoint
        if not (conn_str.startswith("udp:") or conn_str.startswith("udpin:") or conn_str.startswith("tcp:")):
            conn_str = f"udp:{conn_str}"

        start_t = time.time()
        try:
            conn = mavutil.mavlink_connection(conn_str)
            msg = conn.wait_heartbeat(timeout=timeout_s)
            elapsed_ms = (time.time() - start_t) * 1000.0
            conn.close()

            if msg is None:
                return HeartbeatCheckResult(
                    name=vehicle.name,
                    sysid=vehicle.sysid,
                    mavlink_endpoint=endpoint,
                    spawn_enu=vehicle.spawn_enu,
                    heartbeat_status="TIMEOUT",
                    camera_topic=vehicle.camera_ros_topic,
                    latency_ms=elapsed_ms,
                    details=f"Timed out waiting for heartbeat after {timeout_s:.1f}s",
                )

            src_sys = conn.target_system if conn.target_system > 0 else msg.get_srcSystem()
            if src_sys == vehicle.sysid:
                return HeartbeatCheckResult(
                    name=vehicle.name,
                    sysid=vehicle.sysid,
                    mavlink_endpoint=endpoint,
                    spawn_enu=vehicle.spawn_enu,
                    heartbeat_status="OK",
                    camera_topic=vehicle.camera_ros_topic,
                    observed_sysid=src_sys,
                    latency_ms=elapsed_ms,
                    details=f"Received valid heartbeat from sysid {src_sys}",
                )
            else:
                return HeartbeatCheckResult(
                    name=vehicle.name,
                    sysid=vehicle.sysid,
                    mavlink_endpoint=endpoint,
                    spawn_enu=vehicle.spawn_enu,
                    heartbeat_status="SYSID_MISMATCH",
                    camera_topic=vehicle.camera_ros_topic,
                    observed_sysid=src_sys,
                    latency_ms=elapsed_ms,
                    details=f"Expected sysid {vehicle.sysid}, received {src_sys}",
                )
        except Exception as e:
            elapsed_ms = (time.time() - start_t) * 1000.0
            return HeartbeatCheckResult(
                name=vehicle.name,
                sysid=vehicle.sysid,
                mavlink_endpoint=endpoint,
                spawn_enu=vehicle.spawn_enu,
                heartbeat_status="ERROR",
                camera_topic=vehicle.camera_ros_topic,
                latency_ms=elapsed_ms,
                details=f"Connection error: {e}",
            )

    def _check_heartbeat_socket(self, vehicle: UAVSimVehicle, host: str, port: int, timeout_s: float) -> HeartbeatCheckResult:
        """
        Direct socket parser for MAVLink v1 and v2 HEARTBEAT packets.
        Does not require external MAVLink libraries.
        """
        start_t = time.time()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(timeout_s)

        try:
            # Bind to client port or connect to server
            sock.bind(("", 0))
            # Send an empty ping or request stream to trigger heartbeat stream if needed
            try:
                sock.sendto(b"\xfe\x00\x00\xff\x00\x00", (host, port))
            except Exception:
                pass

            deadline = time.time() + timeout_s
            while time.time() < deadline:
                remaining = max(0.1, deadline - time.time())
                sock.settimeout(remaining)
                data, _ = sock.recvfrom(2048)
                if not data:
                    continue

                parsed_sysid, is_heartbeat = self._parse_mavlink_packet(data)
                if is_heartbeat:
                    elapsed_ms = (time.time() - start_t) * 1000.0
                    sock.close()
                    if parsed_sysid == vehicle.sysid:
                        return HeartbeatCheckResult(
                            name=vehicle.name,
                            sysid=vehicle.sysid,
                            mavlink_endpoint=f"udp:{host}:{port}",
                            spawn_enu=vehicle.spawn_enu,
                            heartbeat_status="OK",
                            camera_topic=vehicle.camera_ros_topic,
                            observed_sysid=parsed_sysid,
                            latency_ms=elapsed_ms,
                            details=f"Socket heartbeat match (sysid {parsed_sysid})",
                        )
                    else:
                        return HeartbeatCheckResult(
                            name=vehicle.name,
                            sysid=vehicle.sysid,
                            mavlink_endpoint=f"udp:{host}:{port}",
                            spawn_enu=vehicle.spawn_enu,
                            heartbeat_status="SYSID_MISMATCH",
                            camera_topic=vehicle.camera_ros_topic,
                            observed_sysid=parsed_sysid,
                            latency_ms=elapsed_ms,
                            details=f"Expected sysid {vehicle.sysid}, got {parsed_sysid}",
                        )

            elapsed_ms = (time.time() - start_t) * 1000.0
            sock.close()
            return HeartbeatCheckResult(
                name=vehicle.name,
                sysid=vehicle.sysid,
                mavlink_endpoint=f"udp:{host}:{port}",
                spawn_enu=vehicle.spawn_enu,
                heartbeat_status="TIMEOUT",
                camera_topic=vehicle.camera_ros_topic,
                latency_ms=elapsed_ms,
                details=f"Timeout waiting for MAVLink heartbeat after {timeout_s:.1f}s",
            )
        except (socket.timeout, ConnectionRefusedError):
            elapsed_ms = (time.time() - start_t) * 1000.0
            sock.close()
            return HeartbeatCheckResult(
                name=vehicle.name,
                sysid=vehicle.sysid,
                mavlink_endpoint=f"udp:{host}:{port}",
                spawn_enu=vehicle.spawn_enu,
                heartbeat_status="TIMEOUT",
                camera_topic=vehicle.camera_ros_topic,
                latency_ms=elapsed_ms,
                details=f"Socket timeout/unreachable after {timeout_s:.1f}s",
            )
        except Exception as e:
            elapsed_ms = (time.time() - start_t) * 1000.0
            sock.close()
            return HeartbeatCheckResult(
                name=vehicle.name,
                sysid=vehicle.sysid,
                mavlink_endpoint=f"udp:{host}:{port}",
                spawn_enu=vehicle.spawn_enu,
                heartbeat_status="ERROR",
                camera_topic=vehicle.camera_ros_topic,
                latency_ms=elapsed_ms,
                details=f"Socket error: {e}",
            )

    @staticmethod
    def _parse_mavlink_packet(data: bytes) -> Tuple[Optional[int], bool]:
        """
        Inspect raw bytes for MAVLink v1 (magic 0xFE) or v2 (magic 0xFD).
        Returns (sysid, is_heartbeat).
        """
        if len(data) < 6:
            return None, False

        magic = data[0]
        if magic == 0xFE:  # MAVLink v1
            payload_len = data[1]
            sysid = data[3]
            msgid = data[5]
            is_heartbeat = (msgid == 0)
            return sysid, is_heartbeat
        elif magic == 0xFD and len(data) >= 10:  # MAVLink v2
            payload_len = data[1]
            sysid = data[5]
            # MAVLink v2 msgid is 3 bytes (little-endian) starting at offset 7
            msgid = data[7] | (data[8] << 8) | (data[9] << 16)
            is_heartbeat = (msgid == 0)
            return sysid, is_heartbeat

        return None, False

    def verify_all_vehicles(self, timeout_per_vehicle_s: float = 3.0) -> List[HeartbeatCheckResult]:
        """
        Check connectivity and heartbeats for every vehicle in the manifest.
        """
        vehicles = self.discover_vehicles()
        results: List[HeartbeatCheckResult] = []
        for v in vehicles:
            res = self.check_vehicle_heartbeat(v, timeout_s=timeout_per_vehicle_s)
            results.append(res)
        return results

    def format_verification_table(self, results: List[HeartbeatCheckResult]) -> str:
        """Format check results as a markdown table."""
        lines = [
            "| Vehicle Name | SysID | MAVLink Endpoint | Spawn (ENU) | Heartbeat | Camera Topic | Details |",
            "| :--- | :---: | :--- | :--- | :---: | :--- | :--- |",
        ]
        for r in results:
            spawn_str = f"({r.spawn_enu[0]:.1f}, {r.spawn_enu[1]:.1f}, {r.spawn_enu[2]:.1f})"
            cam_str = r.camera_topic if r.camera_topic else "N/A"
            status_badge = f"**{r.heartbeat_status}**"
            lines.append(
                f"| `{r.name}` | {r.sysid} | `{r.mavlink_endpoint}` | `{spawn_str}` | {status_badge} | `{cam_str}` | {r.details} |"
            )
        return "\n".join(lines)
