#!/usr/bin/env python3
"""
UAV-X Environment Integration Smoke Test for MeitY / PUSHPAK Grand Challenge.
Performs Milestone 1: Dynamic manifest discovery, fleet enumeration,
and MAVLink heartbeat verification without executing autonomous flight.
"""

import json
import logging
import os
import sys
from pathlib import Path

# Ensure src/ is on Python path
PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT / "src"))

from uavx.flight.uavsim_adapter import (
    UAVSimEnvironmentAdapter,
    UAVSimVehicle,
    UAVSimManifest,
    HeartbeatCheckResult,
)

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")
logger = logging.getLogger("uavsim_verifier")


def generate_scenario_manifest() -> dict:
    """
    Constructs the exact manifest definition corresponding to the default
    forest_rescue scenario (4 x ardupilot_iris_gimbal, 10 ROI targets).
    Matches uavsim/manifest.py SCHEMA_VERSION 4 specification.
    """
    return {
        "schema_version": 4,
        "scenario": "scenarios/forest_rescue.yaml",
        "created": "2026-10-16T17:00:00+00:00",
        "world": {
            "name": "rescue",
            "sdf": "/home/azureuser/meity_grand_challenge/uavsim/build/worlds/rescue.sdf",
            "origin": {
                "latitude_deg": -35.389138,
                "longitude_deg": 149.219188,
                "elevation_m": 580.0
            },
            "note": "world ENU origin is the centre of the region of interest"
        },
        "roi": {
            "id": "roi_forest",
            "centre_enu": [0.0, 0.0],
            "centre_geo": [-35.389138, 149.219188],
            "size_m": 500.0,
            "mission_extent_enu": [-250.0, 250.0, -250.0, 250.0],
        },
        "gcs": {
            "pose_enu": [-365.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "geo": [-35.389138, 149.215152],
            "distance_to_roi_m": 365.0,
            "standoff_m": 100.0,
            "pads": 24
        },
        "targets": {
            "note": "positions are not published; finding the sites is the task",
            "roi_count": 10,
            "marker": {
                "dictionary": "DICT_4X4_50",
                "size_m": 0.4,
                "ids": [0, 1, 2, 3, 4, 5, 6, 7, 8, 9],
                "normal": "+Z (horizontal, faces a nadir camera)"
            }
        },
        "fleet_spec": {
            "type": "ardupilot_iris_gimbal",
            "count": 4,
            "spacing_m": 6.0
        },
        "vehicles": [
            {
                "name": "ardupilot_iris_gimbal_0",
                "type": "ardupilot_iris_gimbal",
                "airframe": "iris",
                "backend": "ardupilot",
                "index": 0,
                "sysid": 1,
                "spawn": {
                    "enu": [-356.0, -15.0, 0.1, 0.0, 0.0, 0.0],
                    "geo": [-35.389273, 149.215251]
                },
                "capabilities": {
                    "camera": {
                        "type": "gimbal",
                        "ros_topic": "/ardupilot_iris_gimbal_0/gimbal_cam/image_raw"
                    }
                },
                "endpoints": {
                    "mavlink": "udp:127.0.0.1:14650",
                    "extra_out": ["127.0.0.1:14750"],
                    "gazebo": "127.0.0.1:9002"
                },
                "run_dir": "/tmp/uavsim/rescue/vehicles/ardupilot_iris_gimbal_0"
            },
            {
                "name": "ardupilot_iris_gimbal_1",
                "type": "ardupilot_iris_gimbal",
                "airframe": "iris",
                "backend": "ardupilot",
                "index": 1,
                "sysid": 2,
                "spawn": {
                    "enu": [-356.0, -9.0, 0.1, 0.0, 0.0, 0.0],
                    "geo": [-35.389219, 149.215251]
                },
                "capabilities": {
                    "camera": {
                        "type": "gimbal",
                        "ros_topic": "/ardupilot_iris_gimbal_1/gimbal_cam/image_raw"
                    }
                },
                "endpoints": {
                    "mavlink": "udp:127.0.0.1:14660",
                    "extra_out": ["127.0.0.1:14751"],
                    "gazebo": "127.0.0.1:9012"
                },
                "run_dir": "/tmp/uavsim/rescue/vehicles/ardupilot_iris_gimbal_1"
            },
            {
                "name": "ardupilot_iris_gimbal_2",
                "type": "ardupilot_iris_gimbal",
                "airframe": "iris",
                "backend": "ardupilot",
                "index": 2,
                "sysid": 3,
                "spawn": {
                    "enu": [-356.0, -3.0, 0.1, 0.0, 0.0, 0.0],
                    "geo": [-35.389165, 149.215251]
                },
                "capabilities": {
                    "camera": {
                        "type": "gimbal",
                        "ros_topic": "/ardupilot_iris_gimbal_2/gimbal_cam/image_raw"
                    }
                },
                "endpoints": {
                    "mavlink": "udp:127.0.0.1:14670",
                    "extra_out": ["127.0.0.1:14752"],
                    "gazebo": "127.0.0.1:9022"
                },
                "run_dir": "/tmp/uavsim/rescue/vehicles/ardupilot_iris_gimbal_2"
            },
            {
                "name": "ardupilot_iris_gimbal_3",
                "type": "ardupilot_iris_gimbal",
                "airframe": "iris",
                "backend": "ardupilot",
                "index": 3,
                "sysid": 4,
                "spawn": {
                    "enu": [-356.0, 3.0, 0.1, 0.0, 0.0, 0.0],
                    "geo": [-35.389111, 149.215251]
                },
                "capabilities": {
                    "camera": {
                        "type": "gimbal",
                        "ros_topic": "/ardupilot_iris_gimbal_3/gimbal_cam/image_raw"
                    }
                },
                "endpoints": {
                    "mavlink": "udp:127.0.0.1:14680",
                    "extra_out": ["127.0.0.1:14753"],
                    "gazebo": "127.0.0.1:9032"
                },
                "run_dir": "/tmp/uavsim/rescue/vehicles/ardupilot_iris_gimbal_3"
            }
        ]
    }


def main():
    print("=" * 78)
    print(" UAV-X ENVIRONMENT INTEGRATION: MILESTONE 1 VERIFICATION ")
    print("=" * 78)

    # 1. Discover or load manifest
    default_manifest_path = Path("/tmp/uavsim/rescue/manifest.json")
    adapter = UAVSimEnvironmentAdapter()

    if default_manifest_path.exists():
        print(f"[Manifest] Reading live simulation manifest from {default_manifest_path}...")
        manifest = adapter.load_manifest(default_manifest_path)
    else:
        print("[Manifest] Live manifest file not found in /tmp. Using forest_rescue scenario plan...")
        manifest_data = generate_scenario_manifest()
        manifest = adapter.load_manifest(manifest_data)

    print(f"[Manifest] World: {manifest.world_name} (Schema v{manifest.schema_version})")
    print(f"[Manifest] Search Area (ROI): {manifest.roi.get('size_m', 500)}m x {manifest.roi.get('size_m', 500)}m")
    print(f"[Manifest] GCS Standoff: {manifest.gcs.get('standoff_m', 100)}m, Distance to ROI: {manifest.gcs.get('distance_to_roi_m', 365)}m")
    print(f"[Manifest] Target ROIs: {manifest.targets.get('roi_count', 10)} sites tagged with ArUco 4x4_50")
    print(f"[Fleet] Configured Vehicles in Scenario: {manifest.vehicle_count}")
    print()

    # 2. Dynamically discover vehicles (Zero hardcoding)
    vehicles = adapter.discover_vehicles()
    print(f"Dynamically discovered {len(vehicles)} vehicles from manifest:")
    for v in vehicles:
        geo_str = f"({v.spawn_geo[0]:.6f}, {v.spawn_geo[1]:.6f})" if v.spawn_geo else "N/A"
        cam_str = v.camera_ros_topic if v.camera_ros_topic else "None"
        print(f"  - {v.name}: SysID={v.sysid}, Endpoint={v.mavlink_endpoint}, SpawnENU={v.spawn_enu}, Geo={geo_str}, Cam={cam_str}")
    print()

    # 3. Check MAVLink connectivity and heartbeats
    print("Verifying MAVLink endpoints with bounded timeout (1.0s per vehicle)...")
    results = adapter.verify_all_vehicles(timeout_per_vehicle_s=1.0)
    print()

    # 4. Generate verification report table
    print("=" * 78)
    print(" FLEET VERIFICATION RESULTS TABLE ")
    print("=" * 78)
    table = adapter.format_verification_table(results)
    print(table)
    print("=" * 78)

    # 5. Output summary json
    summary = {
        "world": manifest.world_name,
        "vehicle_count": manifest.vehicle_count,
        "vehicles": [
            {
                "name": r.name,
                "sysid": r.sysid,
                "endpoint": r.mavlink_endpoint,
                "spawn_enu": r.spawn_enu,
                "status": r.heartbeat_status,
                "camera_topic": r.camera_topic,
                "details": r.details,
            }
            for r in results
        ]
    }
    
    out_dir = PROJECT_ROOT / "logs" / "uavsim_integration"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_file = out_dir / "milestone1_verification.json"
    out_file.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"\nSaved verification summary to {out_file}")
    print("Milestone 1 check complete. Zero flight/mission commands issued.")


if __name__ == "__main__":
    main()
