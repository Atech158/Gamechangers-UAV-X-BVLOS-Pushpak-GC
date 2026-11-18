#!/usr/bin/env python3
"""
Test commanding the ArduPilot gimbal mount via MAVLink MAV_CMD_DO_MOUNT_CONTROL
and capturing the ROS 2 camera frame to see if the camera rotates.
"""

import time
from pathlib import Path
from pymavlink import mavutil
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np
import cv2

class FrameGrabber(Node):
    def __init__(self):
        super().__init__('test_grabber')
        self.sub = self.create_subscription(
            Image,
            '/ardupilot_iris_gimbal_0/gimbal_cam/image_raw',
            self.cb,
            10
        )
        self.frame = None

    def cb(self, msg: Image):
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding in ('rgb8', 'RGB8'):
            img = data.reshape((msg.height, msg.width, 3))
            self.frame = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        else:
            self.frame = data.reshape((msg.height, msg.width, -1))

def main():
    rclpy.init()
    grabber = FrameGrabber()

    # Wait for initial frame
    for _ in range(20):
        rclpy.spin_once(grabber, timeout_sec=0.1)
        if grabber.frame is not None:
            break
        time.sleep(0.05)

    print("Initial frame acquired:", grabber.frame is not None)

    # Connect to MAVLink
    conn = mavutil.mavlink_connection('udpin:127.0.0.1:14750') # use 14750 to not clash with 14650
    print("Waiting for heartbeat on 14750...")
    conn.wait_heartbeat(timeout=10)
    print("Heartbeat received! Target sysid:", conn.target_system)

    out_dir = Path("/home/azureuser/uavx-project/outputs/phase2/camera")

    # Test 1: Command mount mode MAV_MOUNT_MODE_MAVLINK_TARGETING (mode 2)
    # or RC_TARGETING (mode 1)
    # MAV_CMD_DO_MOUNT_CONFIGURE = 204
    # param1: mount_mode (2 = MAV_MOUNT_MODE_MAVLINK_TARGETING)
    print("Configuring mount mode to MAVLINK_TARGETING...")
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONFIGURE,
        0,
        mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING, # param1: mode
        0, 0, 0, 0, 0, 0
    )
    time.sleep(1.0)

    # Test Pitch angles: 0, -45, -90
    for pitch_deg in [0, -45, -90]:
        print(f"\n--- Testing Pitch {pitch_deg} deg ---")
        # In ArduPilot, MAV_CMD_DO_MOUNT_CONTROL: param1 is pitch in deg (or centidegrees)
        # In DO_MOUNT_CONTROL: param1 = pitch (deg * 100 in older, or float deg in command_long)
        # Let's try both command_long and mount_control_send
        pitch_cdeg = int(pitch_deg * 100)
        
        # Method A: command_long DO_MOUNT_CONTROL
        conn.mav.command_long_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
            0,
            pitch_deg, # param1: pitch
            0.0,       # param2: roll
            0.0,       # param3: yaw
            0, 0, 0,
            mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
        )

        # Method B: mount_control_send
        conn.mav.mount_control_send(
            conn.target_system, conn.target_component,
            pitch_cdeg, 0, 0, 0
        )

        # Method C: Also RC7 override!
        # RC7 is Mount1 Pitch: min=1100 (which is -135 or +45?), max=1900
        # If pitch is controlled by RC7:
        # 1100..1900
        # If pitch_deg is -90:
        # let's test if RC channel override works
        # conn.mav.rc_channels_override_send(conn.target_system, conn.target_component, 0, 0, 0, 0, 0, 0, rc7_val, 0)

        # Wait 3 seconds and grab frame
        t_end = time.time() + 2.5
        while time.time() < t_end:
            rclpy.spin_once(grabber, timeout_sec=0.1)
            time.sleep(0.05)

        fname = out_dir / f"mavlink_mount_{abs(pitch_deg)}deg.png"
        if grabber.frame is not None:
            cv2.imwrite(str(fname), grabber.frame)
            print(f"Saved {fname}")

    conn.close()
    grabber.destroy_node()
    rclpy.shutdown()
    print("Test complete!")

if __name__ == "__main__":
    main()
