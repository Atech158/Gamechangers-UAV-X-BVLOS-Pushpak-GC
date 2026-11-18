#!/usr/bin/env python3
"""
Sweep pitch angles while holding 15m hover to capture definitive optical ground truth.
"""

import time
from pathlib import Path
from pymavlink import mavutil
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np
import cv2

class CamGrabber(Node):
    def __init__(self):
        super().__init__('sweep_grabber')
        self.sub = self.create_subscription(
            Image,
            '/ardupilot_iris_gimbal_0/gimbal_cam/image_raw',
            self.cb,
            5
        )
        self.frame = None
        self.count = 0

    def cb(self, msg: Image):
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding in ('rgb8', 'RGB8'):
            img = data.reshape((msg.height, msg.width, 3))
            self.frame = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        else:
            self.frame = data.reshape((msg.height, msg.width, -1))
        self.count += 1

def main():
    rclpy.init()
    grabber = CamGrabber()

    # Connect to MAVLink
    conn = mavutil.mavlink_connection('udpin:127.0.0.1:14650')
    conn.wait_heartbeat(timeout=5)
    print(f"Connected to MAVLink sysid {conn.target_system}")

    out_dir = Path("/home/azureuser/uavx-project/outputs/phase2/camera")
    out_dir.mkdir(parents=True, exist_ok=True)

    angles = [0, -30, -45, -60, -75, -90, -105, -120, 30, 45, 90]

    for p in angles:
        print(f"\n--- Testing Pitch {p}° at 15m altitude ---")
        # Configure mount mode
        conn.mav.command_long_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONFIGURE,
            0,
            mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING,
            0, 0, 0, 0, 0, 0
        )
        # Send DO_MOUNT_CONTROL
        conn.mav.command_long_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
            0,
            float(p), 0.0, 0.0,
            0, 0, 0,
            mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
        )
        conn.mav.mount_control_send(
            conn.target_system, conn.target_component,
            int(p * 100), 0, 0, 0
        )

        # Wait 3 seconds for gimbal to rotate and camera to update
        t_end = time.time() + 3.0
        while time.time() < t_end:
            rclpy.spin_once(grabber, timeout_sec=0.1)
            time.sleep(0.05)

        # Get altitude and pos
        msg_pos = conn.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        alt_m = msg_pos.relative_alt / 1000.0 if msg_pos else 15.0

        sign_str = "neg" if p < 0 else ("pos" if p > 0 else "zero")
        fname = f"airborne_15m_pitch_{sign_str}{abs(p)}deg.png"
        fpath = out_dir / fname

        if grabber.frame is not None:
            cv2.imwrite(str(fpath), grabber.frame)
            print(f"Saved: {fname} (Alt: {alt_m:.2f}m, Shape: {grabber.frame.shape})")

    conn.close()
    grabber.destroy_node()
    rclpy.shutdown()
    print("\nAll pitch captures complete!")

if __name__ == "__main__":
    main()
