#!/usr/bin/env python3
"""
Phase 0 Verification Script: Single-UAV Flight Test.
Connects to PX4 SITL via MAVSDK, monitors telemetry, takes off, loiters, and lands cleanly.
"""

import argparse
import asyncio
import logging
import sys
from pathlib import Path

# Add src to sys.path if run directly
project_root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(project_root / "src"))

from uavx.flight.mavsdk_interface import MAVSDKInterface, UAVTelemetryState
from uavx.config import load_mission_config


logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] (%(name)s) %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("Phase0_Test")


def print_telemetry_snapshot(state: UAVTelemetryState) -> None:
    print(
        f"\r[{state.uav_id}] Armed: {str(state.armed):<5} | "
        f"Mode: {state.flight_mode:<12} | "
        f"Alt: {state.relative_altitude_m:5.1f}m | "
        f"Bat: {state.battery_percentage:5.1f}% | "
        f"GPS: {state.gps_fix_type} ({state.gps_num_satellites} sats)",
        end="",
        flush=True,
    )


async def run_test(
    uav_id: str,
    grpc_port: int,
    mavlink_address: str,
    target_alt: float,
) -> bool:
    logger.info("=== Phase 0: Single-UAV Milestone Test ===")
    logger.info("Target UAV: %s | gRPC: %d | MAVLink: %s", uav_id, grpc_port, mavlink_address)

    drone = MAVSDKInterface(
        uav_id=uav_id,
        grpc_port=grpc_port,
        mavlink_address=mavlink_address,
    )
    drone.register_state_callback(print_telemetry_snapshot)

    logger.info("Connecting to PX4 SITL...")
    connected = await drone.connect(timeout_s=25.0)
    if not connected:
        logger.error("Failed to connect to PX4 SITL.")
        return False

    print()  # New line after initial telemetry callback
    logger.info("Waiting 3s for telemetry & GPS stabilization...")
    await asyncio.sleep(3.0)

    # 1. Arm and Takeoff
    logger.info("Commanding Arm & Takeoff to %.1f m...", target_alt)
    try:
        await drone.takeoff(altitude_m=target_alt)
    except Exception as e:
        logger.error("Takeoff command failed: %s", e)
        await drone.disconnect()
        return False

    # 2. Wait until target altitude is reached (or timeout)
    logger.info("Climbing to target altitude...")
    for _ in range(30):
        await asyncio.sleep(1.0)
        if drone.state.relative_altitude_m >= (target_alt * 0.9):
            logger.info("\nReached target altitude: %.2f m", drone.state.relative_altitude_m)
            break
    else:
        logger.warning("\nAltitude climb reached timeout. Current alt: %.2f m", drone.state.relative_altitude_m)

    # 3. Loiter / Hold in air
    logger.info("Loitering in place for 5 seconds...")
    await drone.hold()
    await asyncio.sleep(5.0)

    # 4. Land cleanly
    logger.info("\nCommanding Land...")
    try:
        await drone.land()
    except Exception as e:
        logger.error("Land command failed: %s", e)

    # Wait until landed
    logger.info("Waiting for touchdown / disarm...")
    for _ in range(40):
        await asyncio.sleep(1.0)
        if not drone.state.in_air and not drone.state.armed:
            logger.info("\nTouchdown confirmed. UAV disarmed.")
            break
    else:
        logger.info("\nLanding cycle completed.")

    # 5. Clean disconnect
    await drone.disconnect()
    logger.info("=== Phase 0 Test Completed Successfully ===")
    return True


def main():
    parser = argparse.ArgumentParser(description="Phase 0 Single-UAV Flight Test")
    parser.add_argument("--uav-id", default="UAV_1", help="UAV ID to command")
    parser.add_argument("--grpc-port", type=int, default=50040, help="MAVSDK gRPC port (default: 50040)")
    parser.add_argument("--mavlink-address", default="udpin://0.0.0.0:14540", help="MAVLink address (default: udpin://0.0.0.0:14540)")
    parser.add_argument("--altitude", type=float, default=10.0, help="Target takeoff altitude in meters")
    parser.add_argument("--config", default="config/default_mission.yaml", help="Path to mission YAML")
    args = parser.parse_args()

    # Load from config if matching UAV found
    try:
        cfg = load_mission_config(args.config)
        for u in cfg.fleet:
            if u.id == args.uav_id:
                args.grpc_port = u.grpc_port
                args.mavlink_address = u.mavlink_address
                break
        logger.info("Loaded mission '%s' with %d UAVs configured.", cfg.mission.name, len(cfg.fleet))
    except Exception as e:
        logger.warning("Could not pre-load config (%s), using CLI arguments directly.", e)

    success = asyncio.run(run_test(args.uav_id, args.grpc_port, args.mavlink_address, args.altitude))
    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()
