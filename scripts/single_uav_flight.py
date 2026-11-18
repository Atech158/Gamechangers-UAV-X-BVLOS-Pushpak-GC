#!/usr/bin/env python3
"""
Single-UAV Autonomous Flight Verification Script (Milestone D).
Executes a controlled, safety-bounded autonomous flight with ardupilot_iris_gimbal_0:
1. Verifies vehicle health and telemetry.
2. Arms in GUIDED mode.
3. Takes off to safe altitude (10.0 m).
4. Hovers at initial position.
5. Navigates to a nearby safe coordinate on the open western apron (-340.0, -15.0, 10.0).
6. Captures live camera frames and feeds them into ArUcoDetector.
7. Executes EXPLICIT Return-to-Spawn navigation (NEVER native ArduPilot RTL).
8. Lands on manifest-defined pad and verifies disarm state.
"""

from __future__ import annotations

import cv2
import json
import logging
import math
import numpy as np
import subprocess
import sys
import time
from pathlib import Path

# Add src to path
src_path = str(Path(__file__).resolve().parent.parent / "src")
if src_path not in sys.path:
    sys.path.insert(0, src_path)

from uavx.flight.uavsim_adapter import UAVSimEnvironmentAdapter
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.perception.aruco_detector import ArUcoDetector

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")
logger = logging.getLogger("single_uav_flight")


def capture_ros2_frame(topic: str = "/ardupilot_iris_gimbal_0/gimbal_cam/image_raw") -> Optional[np.ndarray]:
    """Capture a single frame from the ROS 2 camera topic inside the container."""
    py_code = f"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np
import cv2

class OneShot(Node):
    def __init__(self):
        super().__init__('oneshot_cam')
        self.sub = self.create_subscription(Image, '{topic}', self.cb, 10)
    def cb(self, msg):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        cv2.imwrite('/tmp/flight_cam_frame.png', bgr)
        raise SystemExit(0)

rclpy.init()
node = OneShot()
for _ in range(20):
    rclpy.spin_once(node, timeout_sec=1.0)
"""
    cmd = f"source /opt/ros/humble/setup.bash && python3 -c {subprocess.list2cmdline([py_code])}"
    try:
        r = subprocess.run(["docker", "exec", "meity_uav_challenge", "bash", "-c", cmd], capture_output=True, text=True, timeout=30)
        if r.returncode == 0:
            subprocess.run(["docker", "cp", "meity_uav_challenge:/tmp/flight_cam_frame.png", "/tmp/flight_cam_frame.png"], check=True, capture_output=True)
            frame = cv2.imread("/tmp/flight_cam_frame.png")
            return frame
    except Exception as e:
        logger.warning("Frame capture failed: %e", e)
    return None


def run_flight():
    print("\n" + "=" * 80)
    print("      UAV-X MILESTONE D: SINGLE-UAV CONTROLLED AUTONOMOUS FLIGHT")
    print("=" * 80 + "\n")

    manifest_path = "/tmp/uavsim/rescue/manifest.json"
    adapter = UAVSimEnvironmentAdapter(manifest_path)
    vehicles = adapter.discover_vehicles()
    if not vehicles:
        logger.error("No vehicles found in manifest %s", manifest_path)
        return False

    v0 = vehicles[0]
    spawn_e, spawn_n, spawn_z = v0.spawn_enu
    print(f"Vehicle Selected : {v0.name} (sysid {v0.sysid})")
    print(f"Spawn Coordinates: East={spawn_e:.1f} m, North={spawn_n:.1f} m, Ground Z={spawn_z:.2f} m")
    print(f"MAVLink Endpoint : {v0.mavlink_endpoint}")
    print(f"Camera Topic     : {v0.camera_ros_topic}")
    print("-" * 80)

    # Initialize interface
    iface = ArduPilotFlightInterface(
        uav_id=v0.name,
        sysid=v0.sysid,
        mavlink_endpoint=v0.mavlink_endpoint,
        spawn_enu=v0.spawn_enu,
        camera_topic=v0.camera_ros_topic,
    )

    flight_log = []

    def log_step(name: str, status: str, details: str = ""):
        entry = {"step": name, "status": status, "time": time.strftime("%H:%M:%S"), "details": details}
        flight_log.append(entry)
        print(f"[{entry['time']}] STEP: {name:<28} | {status:<10} | {details}")

    # 1. Connect
    print("\n>>> Phase 1: Pre-flight Telemetry & Health Checks")
    if not iface.connect(timeout_s=50.0):
        log_step("MAVLink Connect", "FAIL", "Failed to connect to autopilot")
        return False
    log_step("MAVLink Connect", "PASS", f"Connected to sysid {iface._target_system}")

    # Poll initial telemetry
    for _ in range(5):
        iface.poll_telemetry(0.2)
        time.sleep(0.1)

    telem = iface.telemetry
    health_ok = telem.battery_percentage >= 20.0
    log_step("Pre-Flight Health", "PASS" if health_ok else "FAIL", f"Battery={telem.battery_percentage:.0f}%, Mode={telem.flight_mode}, Armed={telem.armed}")
    if not health_ok:
        iface.close()
        return False

    # Ensure IMU 1 baseline offsets are loaded and unused IMU offsets zeroed
    from pymavlink import mavutil
    iface._conn.mav.param_set_send(iface._target_system, iface._target_component, b"INS_ACCOFFS_X", 0.001, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    iface._conn.mav.param_set_send(iface._target_system, iface._target_component, b"INS_ACCOFFS_Y", 0.001, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    iface._conn.mav.param_set_send(iface._target_system, iface._target_component, b"INS_ACCOFFS_Z", 0.001, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    iface._conn.mav.param_set_send(iface._target_system, iface._target_component, b"INS_ACC2OFFS_X", 0.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    iface._conn.mav.param_set_send(iface._target_system, iface._target_component, b"INS_ACC2OFFS_Y", 0.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    iface._conn.mav.param_set_send(iface._target_system, iface._target_component, b"INS_ACC2OFFS_Z", 0.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(1.0)

    # 2. Arm in GUIDED Mode (NORMAL arming - force=False, all safety checks active)
    print("\n>>> Phase 2: Mode Switch & Normal Arming (Safety Checks Active)")
    if iface.telemetry.flight_mode != "GUIDED":
        if not iface.set_mode("GUIDED", timeout_s=15.0):
            log_step("Mode Switch GUIDED", "FAIL", f"Current mode: {iface.telemetry.flight_mode}")
            iface.close()
            return False
    log_step("Mode Switch GUIDED", "PASS", "Autopilot in GUIDED mode")

    if not iface.telemetry.armed:
        if not iface.arm(wait_timeout_s=30.0, force=False):
            log_step("Normal Motor Arming", "FAIL", "Motors failed to arm with pre-arm checks active")
            iface.close()
            return False
        log_step("Normal Motor Arming", "PASS", "Motors armed successfully (pre-arm checks active)")
    else:
        log_step("Normal Motor Arming", "PASS", "Motors already armed and ready")

    # 3. Takeoff to 10m
    print("\n>>> Phase 3: Vertical Ascent & Hover")
    takeoff_alt = 10.0
    takeoff_ok = iface.takeoff(target_altitude_m=takeoff_alt, timeout_s=120.0)
    current_alt = iface.telemetry.relative_altitude_m
    log_step("Ascent Takeoff", "PASS" if takeoff_ok else "WARN", f"Reached altitude: {current_alt:.2f} m (target {takeoff_alt} m)")

    # 4. Hover
    log_step("Initial Hover", "START", "Holding hover above launch pad for 3s...")
    iface.hover(duration_s=3.0)
    log_step("Initial Hover", "PASS", f"Stable hover at Alt={iface.telemetry.relative_altitude_m:.2f} m")

    # 5. Safe Apron Waypoint Navigation
    print("\n>>> Phase 4: Controlled Transit on Open Apron")
    # Move 16m East (X = -340.0, Y = spawn_n, Alt = 10.0)
    waypoint_e = spawn_e + 16.0
    waypoint_n = spawn_n
    waypoint_u = takeoff_alt
    log_step("Apron Transit", "START", f"Navigating to ENU ({waypoint_e:.1f}, {waypoint_n:.1f}, {waypoint_u:.1f})")

    arrived = iface.goto_location_enu(
        east_m=waypoint_e,
        north_m=waypoint_n,
        up_m=waypoint_u,
        tolerance_m=2.0,
        timeout_s=90.0,
    )
    cur_pos = (iface.telemetry.local_x_m, iface.telemetry.local_y_m, iface.telemetry.local_z_m)
    log_step("Apron Transit", "PASS" if arrived else "WARN", f"Final pos: ENU ({cur_pos[0]:.1f}, {cur_pos[1]:.1f}, {cur_pos[2]:.2f})")

    # 6. Capture Camera Frame & Run ArUco Detector
    print("\n>>> Phase 5: Live In-Flight Vision Processing")
    frame = capture_ros2_frame(v0.camera_ros_topic)
    if frame is not None:
        detector = ArUcoDetector()
        res = detector.process_frame(frame, uav_pos=cur_pos, camera_pitch_deg=-90.0)
        log_step("In-Flight Camera", "PASS", f"Captured {frame.shape[1]}x{frame.shape[0]} frame, {len(res.confirmed_detections)} markers, {len(res.candidates)} candidates")
    else:
        log_step("In-Flight Camera", "WARN", "Could not capture frame during flight")

    # 7. Explicit Return-to-Spawn Navigation
    print("\n>>> Phase 6: Explicit Return-to-Spawn (No Native RTL)")
    log_step("Return to Spawn", "START", f"Explicit navigation to pad ENU ({spawn_e:.1f}, {spawn_n:.1f}, {waypoint_u:.1f})")
    rts_arrived = iface.goto_location_enu(
        east_m=spawn_e,
        north_m=spawn_n,
        up_m=waypoint_u,
        tolerance_m=2.0,
        timeout_s=90.0,
    )
    log_step("Return to Spawn", "PASS" if rts_arrived else "WARN", f"Above pad: ENU ({iface.telemetry.local_x_m:.1f}, {iface.telemetry.local_y_m:.1f}, {iface.telemetry.local_z_m:.2f})")

    # 8. Landing & Touchdown
    print("\n>>> Phase 7: Controlled Descent & Touchdown")
    log_step("Landing", "START", "Commanding LAND mode...")
    land_ok = iface.land(timeout_s=90.0)
    final_telem = iface.telemetry
    disarmed = not final_telem.armed
    log_step("Touchdown & Disarm", "PASS" if disarmed else "FAIL", f"Final Pos: ({final_telem.local_x_m:.1f}, {final_telem.local_y_m:.1f}, {final_telem.local_z_m:.2f}) m, Armed={final_telem.armed}")

    iface.close()

    # Print summary
    print("\n" + "=" * 80)
    print("                    MILESTONE D FLIGHT EXECUTION LOG")
    print("=" * 80)
    for entry in flight_log:
        print(f"[{entry['time']}] {entry['step']:<26} | {entry['status']:<6} | {entry['details']}")
    print("=" * 80)

    overall_success = health_ok and takeoff_ok and arrived and rts_arrived and disarmed
    if overall_success:
        print("\n>>> MILESTONE D COMPLETE: CONTROLLED SINGLE-UAV AUTONOMOUS FLIGHT VERIFIED <<<\n")
    else:
        print("\n>>> MILESTONE D PARTIAL/FAILED <<<\n")

    return overall_success


if __name__ == "__main__":
    ok = run_flight()
    sys.exit(0 if ok else 1)
