#!/usr/bin/env python3
"""
Phase 2B single-UAV live validation for the async ArduPilot backend (UAVSim).

Stages (each strictly more invasive than the previous one):
  discover   Parse the manifest and print the selected vehicle binding. No network I/O.
  telemetry  Connect (bind the manifest MAVLink endpoint), verify sysid, stream telemetry.
             No arming, no mode changes, no setpoints.
  hover      FLIGHT. GUIDED -> arm (pre-arm checks on, never forced) -> takeoff -> hold ->
             explicit return-to-spawn -> LAND on the manifest pad. Requires --confirm-flight.
             Native RTL is never used.

This script never starts UAVSim, Gazebo or SITL; it only talks to an already running stack.
The manifest endpoint is a single UDP port: stop any other client of that vehicle first.
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend  # noqa: E402
from uavx.flight.guarded_rts import safe_zone_from_manifest  # noqa: E402
from uavx.flight.uavsim_binding import load_uavsim_manifest, select_uavsim_vehicle  # noqa: E402

logger = logging.getLogger("validate_single_uav")
MAX_VALIDATION_ALT_M = 30.0


def print_binding(manifest, vehicle) -> None:
    print("\n=== UAVSim manifest binding ===")
    print(f"world            : {manifest.world_name} (schema v{manifest.schema_version})")
    print(f"vehicles listed  : {', '.join(f'{v.name}(sysid {v.sysid})' for v in manifest.vehicles)}")
    print(f"selected vehicle : {vehicle.name}")
    print(f"sysid            : {vehicle.sysid}")
    print(f"mavlink endpoint : {vehicle.mavlink_endpoint}")
    print(f"spawn ENU        : ({vehicle.spawn_enu[0]:.2f}, {vehicle.spawn_enu[1]:.2f}, {vehicle.spawn_enu[2]:.3f})")
    print(f"camera topic     : {vehicle.camera_ros_topic}")
    print(f"gcs pose ENU     : {(manifest.gcs or {}).get('pose_enu')}")


def snapshot(backend: AsyncArduPilotBackend) -> str:
    s = backend.iface.telemetry
    d = math.hypot(s.local_x_m - backend.spawn_enu[0], s.local_y_m - backend.spawn_enu[1])
    ap = backend.iface.autopilot_time_s
    rtf = backend.rtf_estimate
    return (f"ap_t={ap if ap is not None else float('nan'):7.1f}s rtf={rtf if rtf else float('nan'):5.3f} "
            f"mode={s.flight_mode:<9} armed={s.armed!s:<5} in_air={s.in_air!s:<5} "
            f"ENU=({s.local_x_m:8.2f}, {s.local_y_m:8.2f}, {s.local_z_m:6.2f}) "
            f"dist_to_spawn={d:6.2f} m batt={s.battery_percentage:5.1f}% gps={s.gps_fix_type}/{s.gps_num_satellites}")


async def stream(backend: AsyncArduPilotBackend, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        print("  " + snapshot(backend))
        await asyncio.sleep(1.0)


async def run(args) -> int:
    manifest = load_uavsim_manifest(args.manifest)
    vehicle = select_uavsim_vehicle(manifest, args.vehicle)
    print_binding(manifest, vehicle)
    if args.stage == "discover":
        print("\nRESULT: discover OK (no network I/O performed)")
        return 0

    backend = AsyncArduPilotBackend(vehicle, return_alt_m=args.return_alt, max_altitude_m=MAX_VALIDATION_ALT_M,
                                    safe_landing_zone=safe_zone_from_manifest(manifest),
                                    speed_tolerance_mps=0.1, speed_margin_mps=0.2)
    print(f"safe landing zone: {backend.safe_landing_zone}")
    print(f"\nConnecting to {vehicle.mavlink_endpoint} (timeout {args.connect_timeout:.0f}s)...")
    if not await backend.connect(timeout_s=args.connect_timeout):
        print(f"RESULT: connect FAILED: {backend.last_error}")
        await backend.disconnect()
        return 2

    rc = 0
    try:
        print(f"Connected; sysid verified = {vehicle.sysid}. Streaming telemetry for {args.telemetry_s:.0f}s:")
        await stream(backend, args.telemetry_s)
        if args.stage == "telemetry":
            print("RESULT: telemetry OK (no commands sent)")
            return 0

        alt = min(args.alt, MAX_VALIDATION_ALT_M)
        print(f"\n[FLIGHT] takeoff to {alt:.1f} m (pre-arm checks active, no force-arm)...")
        if not await backend.takeoff(alt):
            print(f"[FLIGHT] takeoff FAILED: {backend.last_error}")
            rc = 3
        else:
            print(f"[FLIGHT] holding position for {args.hover_s:.0f}s of autopilot time...")
            s = backend.iface.telemetry
            hold_xy = (s.local_x_m, s.local_y_m)
            ap0 = backend.iface.autopilot_time_s
            wall_end = time.monotonic() + backend.wall_seconds_for(args.hover_s) + 30.0
            max_drift = 0.0
            while time.monotonic() < wall_end:
                ap = backend.iface.autopilot_time_s
                if ap is not None and ap0 is not None and ap - ap0 >= args.hover_s:
                    break
                await backend.hold()
                max_drift = max(max_drift, math.hypot(s.local_x_m - hold_xy[0], s.local_y_m - hold_xy[1]))
                print("  " + snapshot(backend))
                await asyncio.sleep(1.0)
            print(f"[FLIGHT] hold done: max horizontal drift {max_drift:.2f} m")
    except (KeyboardInterrupt, asyncio.CancelledError):
        print("\n[FLIGHT] interrupted by operator")
        rc = 130
    finally:
        if args.stage == "hover":
            s = backend.iface.telemetry
            if s.armed or s.in_air or backend.rts_requested:
                print(f"[FLIGHT] explicit return-to-spawn to {backend.spawn_enu} at {args.return_alt:.1f} m (never native RTL)...")
                ok = await backend.return_to_spawn()
                print("  " + snapshot(backend))
                o = backend.rts_outcome
                print(f"[FLIGHT] return-to-spawn {'OK' if ok else 'FAILED'}: "
                      f"{o.outcome.value if o else None} ({o.detail if o else backend.last_error})")
                rc = rc or (0 if ok else 4)
        await backend.disconnect()
        if args.stage == "hover":
            r = backend.speed_report()
            print(f"[SPEED] governor={backend.speed_governor_status} commanded={r.commanded_mps} limit={r.limit_mps} "
                  f"tolerance={r.tolerance_mps} samples={r.samples} max_h={r.max_horizontal_mps:.3f} "
                  f"max_climb={r.max_climb_mps:.3f} max_descent={r.max_descent_mps:.3f} "
                  f"violations={r.violation_samples} over_limit={r.over_limit_samples}")
    print(f"RESULT: {args.stage} {'OK' if rc == 0 else f'FAILED (rc={rc})'}")
    return rc


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--stage", choices=["discover", "telemetry", "hover"], default="discover")
    p.add_argument("--manifest", default="/tmp/uavsim/rescue/manifest.json")
    p.add_argument("--vehicle", default=None, help="manifest vehicle name or sysid (default: lowest index)")
    p.add_argument("--connect-timeout", type=float, default=30.0)
    p.add_argument("--telemetry-s", type=float, default=10.0)
    p.add_argument("--alt", type=float, default=15.0, help=f"takeoff altitude, capped at {MAX_VALIDATION_ALT_M} m")
    p.add_argument("--hover-s", type=float, default=10.0)
    p.add_argument("--return-alt", type=float, default=20.0)
    p.add_argument("--confirm-flight", action="store_true", help="required for --stage hover")
    args = p.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")

    if args.stage == "hover" and not args.confirm_flight:
        print("Refusing to fly: --stage hover requires --confirm-flight (and separate operator approval).")
        return 1
    try:
        return asyncio.run(run(args))
    except (FileNotFoundError, ValueError) as e:
        print(f"RESULT: manifest/binding error: {e}")
        return 2


if __name__ == "__main__":
    sys.exit(main())
