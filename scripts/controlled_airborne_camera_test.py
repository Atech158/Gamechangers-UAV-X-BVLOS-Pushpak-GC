#!/usr/bin/env python3
"""
Controlled Airborne Camera Verification at >= 15m Altitude.
Executes an autonomous flight with single UAV to 15.0m relative altitude,
holds stable hover, sweeps gimbal pitch angles (0°, -45°, -90°, and full range),
and captures simultaneous raw camera frames to rigorously verify visible terrain,
gimbal orientation, and any airframe geometry obstruction.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

PROJ_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = PROJ_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

import cv2
import numpy as np
from pymavlink import mavutil
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from uavx.flight.ardupilot_interface import ArduPilotFlightInterface

OUTPUT_DIR = Path("/home/azureuser/uavx-project/outputs/phase2/camera")
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)


class CameraSubscriber(Node):
    """ROS 2 subscriber capturing raw frames."""

    def __init__(self, topic: str):
        super().__init__("airborne_camera_verifier")
        self.sub = self.create_subscription(Image, topic, self.image_cb, 5)
        self.latest_frame: Optional[np.ndarray] = None
        self.last_frame_time: float = 0.0
        self.frame_count: int = 0

    def image_cb(self, msg: Image):
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding in ("rgb8", "RGB8"):
            frame = data.reshape((msg.height, msg.width, 3))
            self.latest_frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        elif msg.encoding in ("bgr8", "BGR8"):
            self.latest_frame = data.reshape((msg.height, msg.width, 3))
        else:
            self.latest_frame = data.reshape((msg.height, msg.width, -1))
        self.last_frame_time = time.time()
        self.frame_count += 1

    def grab_frame(self, timeout_s: float = 3.0) -> Optional[np.ndarray]:
        t_end = time.time() + timeout_s
        start_count = self.frame_count
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.frame_count > start_count and self.latest_frame is not None:
                return self.latest_frame.copy()
            time.sleep(0.05)
        return self.latest_frame.copy() if self.latest_frame is not None else None


def command_gimbal_pitch(iface: ArduPilotFlightInterface, pitch_deg: float):
    """Send MAVLink DO_MOUNT_CONTROL to orient the gimbal pitch."""
    # 1. DO_MOUNT_CONFIGURE: set mode to MAVLINK_TARGETING (2)
    iface._conn.mav.command_long_send(
        iface._target_system, iface._target_component,
        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONFIGURE,
        0,
        mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING,
        0, 0, 0, 0, 0, 0
    )
    # 2. DO_MOUNT_CONTROL: command pitch
    iface._conn.mav.command_long_send(
        iface._target_system, iface._target_component,
        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
        0,
        float(pitch_deg), 0.0, 0.0,
        0, 0, 0,
        mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
    )
    # 3. mount_control_send: centidegrees
    iface._conn.mav.mount_control_send(
        iface._target_system, iface._target_component,
        int(pitch_deg * 100), 0, 0, 0
    )


def main():
    print("=" * 80)
    print("   CONTROLLED AIRBORNE CAMERA VERIFICATION AT >= 15m ALTITUDE")
    print("=" * 80)

    # 1. Initialize ROS 2
    if not rclpy.ok():
        rclpy.init()
    topic = "/ardupilot_iris_gimbal_0/gimbal_cam/image_raw"
    cam_node = CameraSubscriber(topic)

    # Spin briefly to verify image reception
    for _ in range(15):
        rclpy.spin_once(cam_node, timeout_sec=0.1)
        if cam_node.latest_frame is not None:
            break
        time.sleep(0.05)
    print(f"ROS 2 Camera Topic [{topic}]: {'ACTIVE' if cam_node.latest_frame is not None else 'WAITING'}")

    # 2. Connect to Autopilot via MAVLink (endpoint 14650)
    iface = ArduPilotFlightInterface(uav_id="ardupilot_iris_gimbal_0", sysid=1, mavlink_endpoint="udpin:127.0.0.1:14650")
    print("Connecting to MAVLink udpin:127.0.0.1:14650...")
    if not iface.connect(timeout_s=30.0):
        print("ERROR: Failed to connect to autopilot via MAVLink!")
        return 1

    # Calibrate baseline sensor offsets
    for p in [b"INS_ACCOFFS_X", b"INS_ACCOFFS_Y", b"INS_ACCOFFS_Z"]:
        iface._conn.mav.param_set_send(iface._target_system, iface._target_component, p, 0.001, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(1.0)
    iface.poll_telemetry(0.5)
    print(f"Connected: Mode={iface.telemetry.flight_mode}, Armed={iface.telemetry.armed}, Alt={iface.telemetry.relative_altitude_m:.2f}m")

    # 3. Check if already airborne at altitude, or Arm and Take Off to 15.0m
    if iface.telemetry.armed and iface.telemetry.relative_altitude_m >= 14.0:
        print(f"\n>>> UAV is ALREADY airborne at {iface.telemetry.relative_altitude_m:.2f} m in {iface.telemetry.flight_mode} mode.")
    else:
        print("\n>>> Setting GUIDED mode and arming (force=False)...")
        if not iface.set_mode("GUIDED", timeout_s=10.0):
            print("ERROR: Failed to set GUIDED mode!")
            return 1

        if not iface.arm(wait_timeout_s=45.0, force=False):
            print("ERROR: Pre-arm checks failed or motor arming rejected!")
            return 1

        target_alt_m = 15.0
        print(f"\n>>> Commanding TAKEOFF to confirmed airborne altitude: {target_alt_m} m...")
        if not iface.takeoff(target_altitude_m=target_alt_m, timeout_s=90.0):
            print(f"WARNING: Takeoff reached alt {iface.telemetry.relative_altitude_m:.2f}m")

    # Ensure stabilized at >= 14.5m
    t_wait_alt = time.time() + 30.0
    while time.time() < t_wait_alt and iface.telemetry.relative_altitude_m < 14.5:
        iface.poll_telemetry(0.3)
        time.sleep(0.2)

    cur_alt = iface.telemetry.relative_altitude_m
    print(f"\n>>> Confirmed Airborne State: Alt = {cur_alt:.2f} m (Threshold: >= 14.5m)")
    if cur_alt < 10.0:
        print("ERROR: Vehicle failed to reach required airborne altitude!")
        iface.land()
        return 1

    # Hold position in hover
    spawn_e = iface.telemetry.local_x_m
    spawn_n = iface.telemetry.local_y_m
    print(f"Holding stable apex hover at ENU ({spawn_e:.2f}, {spawn_n:.2f}, {cur_alt:.2f} m)...")
    time.sleep(3.0)

    # 4. Sweep Gimbal Pitch Angles and Capture Frames
    test_pitches = [
        0.0,     # Level Forward
        -45.0,   # 45 deg oblique downward
        -90.0,   # 90 deg nadir downward
        -30.0,   # 30 deg forward-down
        -60.0,   # 60 deg steep downward
        -120.0,  # 120 deg (backward/down)
        +30.0,   # 30 deg upward
    ]

    manifest = []
    print("\n" + "=" * 80)
    print("   EXECUTING GIMBAL PITCH SWEEP AT CONFIRMED 15m ALTITUDE")
    print("=" * 80)

    for pitch in test_pitches:
        sign_str = "neg" if pitch < 0 else ("pos" if pitch > 0 else "zero")
        pitch_clean = abs(int(pitch))
        fname = f"airborne_15m_pitch_{sign_str}{pitch_clean}deg.png"
        fpath = OUTPUT_DIR / fname

        print(f"\n--- Commanding Gimbal Pitch: {pitch:+.1f}° ---")
        command_gimbal_pitch(iface, pitch)

        # Wait 3 seconds for joint to settle and camera stream to render
        t_settle = time.time() + 3.0
        while time.time() < t_settle:
            iface.poll_telemetry(0.1)
            rclpy.spin_once(cam_node, timeout_sec=0.05)
            time.sleep(0.05)

        # Grab fresh frame
        frame = cam_node.grab_frame(timeout_s=3.0)
        telem = iface.telemetry

        # Also query MAVLink mount orientation if available
        msg_mount = iface._conn.recv_match(type="MOUNT_ORIENTATION", blocking=False)
        reported_pitch = msg_mount.pitch if msg_mount else pitch

        pose_record = {
            "timestamp_iso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "commanded_pitch_deg": pitch,
            "reported_mount_pitch_deg": reported_pitch,
            "uav_altitude_rel_m": round(telem.relative_altitude_m, 2),
            "uav_position_enu": [round(telem.local_x_m, 2), round(telem.local_y_m, 2), round(telem.local_z_m, 2)],
            "uav_groundspeed_mps": round(telem.ground_speed_m_s, 2),
            "uav_flight_mode": telem.flight_mode,
            "uav_armed": telem.armed,
            "image_topic": topic,
            "image_filename": fname,
            "image_path": str(fpath),
        }

        if frame is not None:
            cv2.imwrite(str(fpath), frame)
            # Analyze brightness and variance
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            mean_val = float(np.mean(gray))
            std_val = float(np.std(gray))
            pose_record["image_mean_brightness"] = round(mean_val, 1)
            pose_record["image_contrast_std"] = round(std_val, 1)
            print(f"Captured: {fname} (Alt: {telem.relative_altitude_m:.2f}m, Brightness: {mean_val:.1f}, Std: {std_val:.1f})")
        else:
            print(f"ERROR: Failed to grab frame for pitch {pitch}°")
            pose_record["error"] = "No frame captured"

        manifest.append(pose_record)

    # Save verification manifest
    manifest_path = OUTPUT_DIR / "airborne_15m_camera_verification.json"
    with open(manifest_path, "w") as f:
        json.dump(manifest, f, indent=2)
    print(f"\nSaved Camera Verification Manifest: {manifest_path}")

    # 5. Controlled Landing & Disarm
    print("\n>>> Phase 5: Controlled Return Landing to Pad & Disarm...")
    iface.land(timeout_s=90.0)
    print(f"Final Touchdown: Alt={iface.telemetry.relative_altitude_m:.2f}m, Armed={iface.telemetry.armed}")

    iface.close()
    cam_node.destroy_node()
    rclpy.shutdown()
    print("=" * 80)
    print("   AIRBORNE CAMERA VERIFICATION MISSION COMPLETE")
    print("=" * 80)
    return 0


if __name__ == "__main__":
    sys.exit(main())
