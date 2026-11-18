#!/usr/bin/env python3
"""
Diagnostic script to test gimbal pitch settings (0°, -45°, -90°)
and capture the corresponding camera images from ROS 2.
"""

import time
import os
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64
import numpy as np
import cv2

class GimbalDiagnostic(Node):
    def __init__(self):
        super().__init__('gimbal_diagnostic')
        self.image_sub = self.create_subscription(
            Image,
            '/ardupilot_iris_gimbal_0/gimbal_cam/image_raw',
            self.image_callback,
            10
        )
        self.pitch_pub = self.create_publisher(
            Float64,
            '/ardupilot_iris_gimbal_0/gimbal_cam/cmd_pitch',
            10
        )
        self.latest_frame = None
        self.frame_count = 0

    def image_callback(self, msg: Image):
        # Convert ROS Image to OpenCV BGR
        # Encoding is usually rgb8
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding in ('rgb8', 'RGB8'):
            img = data.reshape((msg.height, msg.width, 3))
            self.latest_frame = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif msg.encoding in ('bgr8', 'BGR8'):
            self.latest_frame = data.reshape((msg.height, msg.width, 3))
        else:
            self.latest_frame = data.reshape((msg.height, msg.width, -1))
        self.frame_count += 1

    def set_pitch_and_capture(self, pitch_rad: float, filename: Path, wait_s: float = 3.0):
        print(f"Commanding pitch {pitch_rad:.4f} rad ({np.degrees(pitch_rad):.1f}°)...")
        msg = Float64()
        msg.data = float(pitch_rad)
        
        # Publish repeatedly for a short duration to ensure Gazebo controller receives it
        t_end = time.time() + wait_s
        while time.time() < t_end:
            self.pitch_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.1)
            time.sleep(0.05)

        # Grab latest frame
        if self.latest_frame is not None:
            cv2.imwrite(str(filename), self.latest_frame)
            print(f"Saved: {filename} (shape={self.latest_frame.shape})")
            return True
        else:
            print(f"Error: No frame received for {filename}")
            return False

def main():
    rclpy.init()
    node = GimbalDiagnostic()
    out_dir = Path("/home/azureuser/uavx-project/outputs/phase2/camera")
    out_dir.mkdir(parents=True, exist_ok=True)

    print("Waiting for initial camera frame...")
    t0 = time.time()
    while node.latest_frame is None and time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.2)
        time.sleep(0.05)

    if node.latest_frame is None:
        print("Failed to receive image from /ardupilot_iris_gimbal_0/gimbal_cam/image_raw")
        node.destroy_node()
        rclpy.shutdown()
        return

    print("Camera feed active! Testing pitch angles...")

    # 1. Default (0°)
    node.set_pitch_and_capture(0.0, out_dir / "gimbal_pitch_0deg.png")

    # 2. -45° (-0.785398 rad)
    node.set_pitch_and_capture(-np.pi / 4.0, out_dir / "gimbal_pitch_45deg.png")

    # 3. -90° (-1.570796 rad, nadir)
    node.set_pitch_and_capture(-np.pi / 2.0, out_dir / "gimbal_pitch_90deg.png")

    # Return to 0
    node.set_pitch_and_capture(0.0, out_dir / "gimbal_pitch_returned_0deg.png", wait_s=1.0)

    node.destroy_node()
    rclpy.shutdown()
    print("Gimbal pitch diagnostics complete!")

if __name__ == "__main__":
    main()
