#!/usr/bin/env python3
"""
Fleet Connectivity Smoke Test for UAV-X in official MeitY UAVSim environment.
Discovers vehicles dynamically from /tmp/uavsim/rescue/manifest.json, connects to their
endpoints without arming, verifies heartbeats and system IDs, reads telemetry,
and prints a verified fleet summary table.
"""

from __future__ import annotations

import json
import logging
import sys
import time
from pathlib import Path

# Add src to path
src_path = str(Path(__file__).resolve().parent.parent / "src")
if src_path not in sys.path:
    sys.path.insert(0, src_path)

from uavx.flight.uavsim_adapter import UAVSimEnvironmentAdapter
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")
logger = logging.getLogger("fleet_smoke_test")


def run_fleet_smoke_test(manifest_path: str = "/tmp/uavsim/rescue/manifest.json") -> bool:
    print("\n" + "=" * 80)
    print("  UAV-X MILESTONE B: FLEET CONNECTIVITY SMOKE TEST (MANIFEST-DRIVEN)")
    print("=" * 80 + "\n")

    p = Path(manifest_path)
    if not p.is_file():
        logger.error("Manifest not found at %s. Make sure simulator is running.", manifest_path)
        return False

    # 1. Load manifest & discover fleet
    adapter = UAVSimEnvironmentAdapter(p)
    manifest = adapter.manifest
    vehicles = adapter.discover_vehicles()
    print(f"World Name     : {manifest.world_name}")
    print(f"Fleet Size     : {len(vehicles)} vehicles discovered")
    print(f"ROI Boundary   : {manifest.roi.get('size_m', [500, 500])} m centred at {manifest.roi.get('centre_enu', [0, 0])}")
    print(f"GCS Standoff   : {manifest.gcs.get('standoff_m', 100.0)} m, Pose: {manifest.gcs.get('pose_enu', [])[:2]}")
    print("-" * 80)

    results = []
    all_ok = True

    # 2. Iterate each vehicle and verify telemetry without arming
    for v in vehicles:
        print(f"\nVerifying Vehicle: {v.name} (sysid {v.sysid})...")
        iface = ArduPilotFlightInterface(
            uav_id=v.name,
            sysid=v.sysid,
            mavlink_endpoint=v.mavlink_endpoint,
            spawn_enu=v.spawn_enu,
            camera_topic=v.camera_ros_topic,
        )

        t0 = time.time()
        connected = iface.connect(timeout_s=50.0)
        conn_time = time.time() - t0

        if not connected:
            logger.error("Failed to connect to %s on %s", v.name, v.mavlink_endpoint)
            results.append({
                "name": v.name,
                "sysid": v.sysid,
                "endpoint": v.mavlink_endpoint,
                "status": "FAIL (No Heartbeat)",
                "mode": "UNKNOWN",
                "armed": False,
                "pos_enu": "N/A",
                "battery": "N/A",
                "camera_topic": v.camera_ros_topic,
            })
            all_ok = False
            continue

        # Poll messages to ensure full telemetry state (wait for local position)
        t_poll = time.time()
        while time.time() - t_poll < 5.0:
            iface.poll_telemetry(timeout_s=0.3)
            if iface.telemetry.local_x_m != 0.0 or iface.telemetry.relative_altitude_m != 0.0:
                break
            time.sleep(0.1)

        telem = iface.telemetry
        sysid_match = (iface._target_system == v.sysid)
        if not sysid_match:
            logger.warning("SysID Mismatch! Expected %d, got %d", v.sysid, iface._target_system)
            all_ok = False

        status_str = "PASS (OK)" if sysid_match else "SYSID_MISMATCH"
        pos_str = f"({telem.local_x_m:.1f}, {telem.local_y_m:.1f}, {telem.local_z_m:.2f})"
        bat_str = f"{telem.battery_percentage:.0f}% ({telem.battery_voltage_v:.1f}V)"

        results.append({
            "name": v.name,
            "sysid": v.sysid,
            "endpoint": v.mavlink_endpoint,
            "status": status_str,
            "mode": telem.flight_mode,
            "armed": telem.armed,
            "pos_enu": pos_str,
            "battery": bat_str,
            "camera_topic": v.camera_ros_topic,
        })

        # Close interface socket cleanly so port is released
        iface.close()

    # 3. Print compact fleet summary table
    print("\n" + "=" * 105)
    print("                                   VERIFIED FLEET SUMMARY TABLE")
    print("=" * 105)
    headers = ["UAV Name", "SysID", "MAVLink Endpoint", "Status", "Mode", "Armed", "ENU Pos (E,N,U)", "Battery", "ROS 2 Camera Topic"]
    row_fmt = "{:<24} | {:^5} | {:<20} | {:^10} | {:^9} | {:^5} | {:<18} | {:<10} | {:<30}"
    print(row_fmt.format(*headers))
    print("-" * 135)
    for r in results:
        print(row_fmt.format(
            r["name"],
            r["sysid"],
            r["endpoint"],
            r["status"],
            r["mode"],
            "YES" if r["armed"] else "NO",
            r["pos_enu"],
            r["battery"],
            r["camera_topic"],
        ))
    print("=" * 135)

    if all_ok:
        print("\n>>> MILESTONE B (FLEET CONNECTIVITY) VERIFIED: ALL DISCOVERED VEHICLES RESPONDING CLEANLY <<<\n")
    else:
        print("\n>>> MILESTONE B FAILED: ONE OR MORE VEHICLES UNRESPONSIVE <<<\n")

    return all_ok


if __name__ == "__main__":
    ok = run_fleet_smoke_test()
    sys.exit(0 if ok else 1)
