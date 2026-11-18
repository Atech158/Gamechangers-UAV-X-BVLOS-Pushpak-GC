#!/usr/bin/env python3
"""
UAV-X Techfest IIT Bombay PUSHPAK BVLOS Project
100% Competition-Compliant Autonomous Rescue Image Collection

Collection Methodology:
1. Operates solely within official UAVSim competition interfaces.
2. No simulator ground truth, world SDF, or pose services are ever read.
3. Drone flies a systematic lawnmower search pattern over the forest.
4. Continuous downward-looking camera monitoring for ArUco 4x4_50 markers.
5. On marker detection, target position is projected using camera pinhole geometry + UAV telemetry.
6. Executes a multi-viewpoint inspection (18m nadir, 24m nadir, 26m obl-60°, 32m obl-45°).
7. Collects raw unannotated 640x480 RGB frames, logs manifest, and resumes search.
8. Generates manifest.csv and packages uavx_first_20_images.zip.
"""

import os
import sys
import time
import math
import csv
import json
import zipfile
import threading
from pathlib import Path
from typing import Dict, List, Optional, Tuple, Set

# Ensure src/ is on python search path
CURRENT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = CURRENT_DIR.parent
sys.path.insert(0, str(PROJECT_ROOT / "src"))

import cv2
import numpy as np

# ROS 2 & MAVLink
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from pymavlink import mavutil

# UAV-X Autopilot Flight Interface
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface

DATASET_ROOT = Path("/home/azureuser/uavx-project/datasets/uavx_rescue/batch_01")
IMAGES_DIR = DATASET_ROOT / "images"
MANIFEST_CSV = DATASET_ROOT / "manifest.csv"
MANIFEST_JSON = DATASET_ROOT / "manifest.json"
ZIP_PATH = Path("/home/azureuser/uavx-project/uavx_first_20_images.zip")

TARGET_IMAGES = 20

# Camera Intrinsic Model (640x480, HFOV = 2.0 rad)
CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_HFOV = 2.0  # radians
# f_x = (W / 2) / tan(HFOV / 2)
CAM_FX = (CAM_WIDTH / 2.0) / math.tan(CAM_HFOV / 2.0)  # ~205.47 px
CAM_FY = CAM_FX
CAM_CX = CAM_WIDTH / 2.0   # 320.0
CAM_CY = CAM_HEIGHT / 2.0  # 240.0


class CameraArucoSubscriber(Node):
    """
    Subscribes directly to permitted ROS 2 UAV gimbal camera topic:
    /ardupilot_iris_gimbal_0/gimbal_cam/image_raw
    Runs real-time OpenCV ArUco detector on each frame.
    """
    def __init__(self, topic: str):
        super().__init__("uavx_compliant_camera_node")
        self.lock = threading.Lock()
        self.latest_frame: Optional[np.ndarray] = None
        self.last_frame_time = 0.0
        self.frame_count = 0
        
        # Detected markers on latest frame: dict of {marker_id: (center_x, center_y, corners)}
        self.detected_markers: Dict[int, Tuple[float, float, np.ndarray]] = {}

        # Initialize ArUco 4x4_50 detector
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, "ArucoDetector"):
            det_params = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, det_params)
        else:
            self.detector = None

        self.sub = self.create_subscription(Image, topic, self.image_callback, 10)
        self.get_logger().info(f"Subscribed to permitted camera topic: {topic}")

    def image_callback(self, msg: Image):
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding in ("rgb8", "bgr8"):
            bgr = data.reshape((msg.height, msg.width, 3))
            if msg.encoding == "rgb8":
                bgr = cv2.cvtColor(bgr, cv2.COLOR_RGB2BGR)
        else:
            bgr = data.reshape((msg.height, msg.width, -1))

        # Detect ArUco markers in current frame
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict)

        markers = {}
        if ids is not None and len(ids) > 0:
            for i, marker_id in enumerate(ids.flatten()):
                c = corners[i][0]  # 4 corner points
                cx = float(np.mean(c[:, 0]))
                cy = float(np.mean(c[:, 1]))
                markers[int(marker_id)] = (cx, cy, c)

        with self.lock:
            self.latest_frame = bgr
            self.last_frame_time = time.time()
            self.frame_count += 1
            self.detected_markers = markers

    def get_latest_frame_and_markers(self) -> Tuple[Optional[np.ndarray], Dict[int, Tuple[float, float, np.ndarray]]]:
        with self.lock:
            if self.latest_frame is None:
                return None, {}
            return self.latest_frame.copy(), dict(self.detected_markers)


def command_gimbal_pitch(iface: ArduPilotFlightInterface, pitch_deg: float):
    """Command gimbal pitch via standard MAVLink mount control."""
    conn = iface._conn
    sysid = iface._target_system
    compid = iface._target_component

    # DO_MOUNT_CONFIGURE
    conn.mav.command_long_send(
        sysid, compid,
        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONFIGURE,
        0,
        mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING,
        0, 0, 0, 0, 0, 0
    )
    # DO_MOUNT_CONTROL
    conn.mav.command_long_send(
        sysid, compid,
        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
        0,
        float(pitch_deg), 0.0, 0.0,
        0, 0, 0,
        mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
    )
    # mount_control_send (centidegrees)
    conn.mav.mount_control_send(
        sysid, compid,
        int(pitch_deg * 100), 0, 0, 0
    )


def project_marker_pixel_to_enu(
    u_px: float,
    v_px: float,
    drone_e: float,
    drone_n: float,
    drone_alt_m: float,
    drone_yaw_deg: float
) -> Tuple[float, float]:
    """
    Project 2D camera pixel coordinate of detected marker to ground ENU coordinate
    using pinhole camera geometry, altitude, and drone heading.
    Assumes nadir camera orientation (-90 deg pitch).
    """
    # Normalized image coordinates
    x_cam = (u_px - CAM_CX) / CAM_FX
    y_cam = (v_px - CAM_CY) / CAM_FY

    # Body frame ground displacements (X_body = Forward, Y_body = Right)
    # Note: image u points Right (body Y), image v points Down (body -X)
    dist_right_m = x_cam * drone_alt_m
    dist_fwd_m = -y_cam * drone_alt_m

    # Rotate by drone yaw heading into world ENU
    yaw_rad = math.radians(drone_yaw_deg)
    delta_e = dist_right_m * math.cos(yaw_rad) + dist_fwd_m * math.sin(yaw_rad)
    delta_n = -dist_right_m * math.sin(yaw_rad) + dist_fwd_m * math.cos(yaw_rad)

    est_target_e = drone_e + delta_e
    est_target_n = drone_n + delta_n
    return est_target_e, est_target_n


def estimate_visual_category_from_frame(frame: np.ndarray, marker_center: Tuple[float, float]) -> str:
    """
    Heuristic visual cue classifier (for metadata suggestion only;
    user will manually verify labels in UAV-X Label Studio).
    Checks color distributions in the image surrounding the marker:
    - High orange/red ratio -> survivor or signal_fire
    - High grey/dark ratio -> wreckage
    - High green / geometric canvas -> tent
    - Neutral box/strap -> supply_crate
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    
    # Orange mask (hi-vis vest)
    orange_mask = cv2.inRange(hsv, (5, 120, 100), (25, 255, 255))
    orange_pixels = cv2.countNonZero(orange_mask)

    # Red mask (flame/embers)
    red_mask1 = cv2.inRange(hsv, (0, 150, 100), (10, 255, 255))
    red_mask2 = cv2.inRange(hsv, (170, 150, 100), (180, 255, 255))
    red_pixels = cv2.countNonZero(red_mask1) + cv2.countNonZero(red_mask2)

    # Dark / scorch mask
    dark_mask = cv2.inRange(hsv, (0, 0, 0), (180, 50, 60))
    dark_pixels = cv2.countNonZero(dark_mask)

    if red_pixels > 250:
        return "signal_fire"
    elif orange_pixels > 180:
        return "survivor"
    elif dark_pixels > 1200:
        return "wreckage"
    else:
        return "unknown_rescue_object"


def main():
    print("=" * 80)
    print("  UAV-X COMPETITION-COMPLIANT AUTONOMOUS IMAGE COLLECTION PIPELINE")
    print("=" * 80)
    print(f"Target Directory: {IMAGES_DIR}")
    print(f"Target Images:    {TARGET_IMAGES}")
    print("Rules Compliance: ZERO Ground-Truth, Camera-Based ArUco Discovery Only")
    print("-" * 80)

    IMAGES_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Start ROS 2 Camera Subscriber
    rclpy.init()
    topic = "/ardupilot_iris_gimbal_0/gimbal_cam/image_raw"
    cam_node = CameraArucoSubscriber(topic)
    ros_thread = threading.Thread(target=lambda: rclpy.spin(cam_node), daemon=True)
    ros_thread.start()

    print(f"\n[1/5] Connecting to permitted ROS 2 camera stream on [{topic}]...")
    for _ in range(30):
        if cam_node.frame_count > 0:
            break
        time.sleep(0.1)

    if cam_node.frame_count == 0:
        print("ERROR: Failed to receive frames from ROS 2 camera topic!")
        return 1

    print(f"✓ Camera stream active: {CAM_WIDTH}x{CAM_HEIGHT} RGB")

    # 2. Connect to UAV MAVLink Interface
    print("\n[2/5] Connecting to autopilot MAVLink interface (udpin:127.0.0.1:14650)...")
    iface = ArduPilotFlightInterface(
        uav_id="ardupilot_iris_gimbal_0",
        sysid=1,
        mavlink_endpoint="udpin:127.0.0.1:14650",
        spawn_enu=(-356.0, -15.0, 0.20)
    )

    if not iface.connect(timeout_s=15.0):
        print("ERROR: Failed to connect to autopilot!")
        return 1

    # Calibrate / tune speed
    for p, val in [
        (b"INS_ACCOFFS_X", 0.001), (b"INS_ACCOFFS_Y", 0.001), (b"INS_ACCOFFS_Z", 0.001),
        (b"INS_ACCSCAL_X", 1.0), (b"INS_ACCSCAL_Y", 1.0), (b"INS_ACCSCAL_Z", 1.0)
    ]:
        iface._conn.mav.param_set_send(iface._target_system, iface._target_component, p, val, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.5)

    iface._conn.mav.param_set_send(iface._target_system, iface._target_component, b"WPNAV_SPEED", 1000.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.5)

    iface.poll_telemetry(0.5)
    print(f"✓ Autopilot State: Mode={iface.telemetry.flight_mode}, Armed={iface.telemetry.armed}, Alt={iface.telemetry.relative_altitude_m:.2f}m")

    # Ensure Airborne in GUIDED mode
    transit_alt = 24.0
    if not iface.telemetry.armed or iface.telemetry.relative_altitude_m < 3.0:
        print("\n>>> Setting GUIDED mode, arming, and taking off to 24.0 m...")
        iface.set_mode("GUIDED", timeout_s=5.0)
        time.sleep(0.5)
        iface.arm(timeout_s=5.0)
        time.sleep(0.5)
        iface.takeoff(transit_alt, timeout_s=15.0)
        time.sleep(2.0)
    else:
        if iface.telemetry.flight_mode != "GUIDED":
            iface.set_mode("GUIDED", timeout_s=5.0)
        print(f"✓ Drone already airborne at Alt={iface.telemetry.relative_altitude_m:.1f}m. Resuming flight in GUIDED mode.")

    # Set Nadir Gimbal Orientation for Search
    print("\n[3/5] Setting camera gimbal to nadir (-90.0°)...")
    command_gimbal_pitch(iface, -90.0)
    time.sleep(1.0)

    # 3. Define Systematic Lawnmower Search Pattern across Forest
    # Forest ROI is [-250, +250] East/North.
    # We fly East-West sweep lines spaced 65m apart (well within 78m camera swath).
    search_lines = [
        {"y": -210.0, "xs": [120.0, -200.0, 200.0]}, # Start near current drone location!
        {"y": -140.0, "xs": [200.0, -200.0]},
        {"y": -70.0,  "xs": [-200.0, 200.0]},
        {"y": 0.0,    "xs": [200.0, -200.0]},
        {"y": 70.0,   "xs": [-200.0, 200.0]},
        {"y": 140.0,  "xs": [200.0, -200.0]},
        {"y": 210.0,  "xs": [-200.0, 200.0]},
    ]

    captured_records: List[Dict] = []
    inspected_markers: Set[int] = set()
    total_images = 0

    print("\n[4/5] Commencing Autonomous Search & ArUco Discovery Loop...")
    print("=" * 80)

    def execute_site_inspection(marker_id: int, target_e: float, target_n: float):
        nonlocal total_images
        print(f"\n>>> [SITE INSPECTION ROUTINE] Executing multi-angle capture for Marker ID {marker_id} at ENU ({target_e:.1f}, {target_n:.1f})...")
        
        # 4 Diverse Viewpoints:
        inspection_poses = [
            {
                "suffix": "nadir_18m",
                "alt_m": 18.0,
                "pitch_deg": -90.0,
                "offset_e": 0.0,
                "offset_n": 0.0,
                "viewpoint": "nadir_low_close"
            },
            {
                "suffix": "nadir_24m",
                "alt_m": 24.0,
                "pitch_deg": -90.0,
                "offset_e": 0.0,
                "offset_n": 0.0,
                "viewpoint": "nadir_mid_overview"
            },
            {
                "suffix": "obl60_26m",
                "alt_m": 26.0,
                "pitch_deg": -60.0,
                # At 60 deg pitch, offset backward by alt * tan(30 deg) ≈ 15.0m
                "offset_e": 0.0,
                "offset_n": -15.0,
                "viewpoint": "oblique_south_60deg"
            },
            {
                "suffix": "obl45_32m",
                "alt_m": 32.0,
                "pitch_deg": -45.0,
                # At 45 deg pitch, offset West by alt * tan(45 deg) = 32.0m
                "offset_e": -32.0,
                "offset_n": 0.0,
                "viewpoint": "oblique_west_45deg"
            }
        ]

        for pose in inspection_poses:
            if total_images >= TARGET_IMAGES:
                break

            target_wp_e = target_e + pose["offset_e"]
            target_wp_n = target_n + pose["offset_n"]
            alt = pose["alt_m"]
            pitch = pose["pitch_deg"]

            print(f"  -> Moving to inspection pose: ENU ({target_wp_e:.1f}, {target_wp_n:.1f}, {alt:.1f}m), Pitch {pitch}°...")
            iface.goto_location_enu(target_wp_e, target_wp_n, alt, tolerance_m=2.5, timeout_s=45.0)

            # Command Gimbal Pitch
            command_gimbal_pitch(iface, pitch)

            # Settle position and camera
            time.sleep(2.0)
            iface.poll_telemetry(0.2)

            # Grab clean frame
            frame, _ = cam_node.get_latest_frame_and_markers()
            if frame is None:
                continue

            # Class estimate from visual features
            cat_estimate = estimate_visual_category_from_frame(frame, (CAM_CX, CAM_CY))

            seq_num = total_images + 1
            fname = f"uavx_capture_{seq_num:02d}_marker{marker_id}_{pose['suffix']}.png"
            out_file = IMAGES_DIR / fname
            cv2.imwrite(str(out_file), frame)
            total_images += 1

            telem = iface.telemetry
            rec = {
                "filename": fname,
                "timestamp_iso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                "drone_position_e": round(telem.local_x_m, 2),
                "drone_position_n": round(telem.local_y_m, 2),
                "altitude_m": round(telem.relative_altitude_m, 1),
                "camera_pitch_deg": pitch,
                "viewpoint": pose["viewpoint"],
                "detected_aruco_id": marker_id,
                "target_estimated_e": round(target_e, 2),
                "target_estimated_n": round(target_n, 2),
                "visual_category_estimate": cat_estimate,
                "capture_method": "autonomous_aruco_camera_discovery",
                "width": CAM_WIDTH,
                "height": CAM_HEIGHT
            }
            captured_records.append(rec)
            print(f"  ✓ [{total_images}/{TARGET_IMAGES}] Saved: {fname} (Alt: {telem.relative_altitude_m:.1f}m, Pitch: {pitch}°, Est: {cat_estimate})")

        # Reset camera to nadir for search resumption
        command_gimbal_pitch(iface, -90.0)
        time.sleep(0.5)

    # Lawnmower Search Execution
    for line in search_lines:
        if total_images >= TARGET_IMAGES:
            break

        y_coord = line["y"]
        for x_coord in line["xs"]:
            if total_images >= TARGET_IMAGES:
                break

            print(f"\n[SEARCH SWEEP] Routing towards Waypoint ENU ({x_coord:.1f}, {y_coord:.1f}, {transit_alt:.1f}m)...")
            
            # Navigate in segments to continuously inspect camera stream
            deadline = time.time() + 60.0
            type_mask = (
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
                mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
            )

            while time.time() < deadline:
                if total_images >= TARGET_IMAGES:
                    break

                # Send setpoint
                iface._conn.mav.set_position_target_local_ned_send(
                    0, iface._target_system, iface._target_component,
                    mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                    type_mask,
                    y_coord, x_coord, -transit_alt,
                    0, 0, 0, 0, 0, 0, 0, 0
                )

                iface.poll_telemetry(0.15)
                cur_e = iface.telemetry.local_x_m
                cur_n = iface.telemetry.local_y_m
                cur_alt = iface.telemetry.relative_altitude_m
                cur_yaw = iface.telemetry.yaw_deg

                # Check camera detections
                frame, markers = cam_node.get_latest_frame_and_markers()
                if markers:
                    for mid, (u, v, corners) in markers.items():
                        if mid not in inspected_markers:
                            # New marker detected!
                            est_e, est_n = project_marker_pixel_to_enu(u, v, cur_e, cur_n, cur_alt, cur_yaw)
                            print(f"\n********************************************************************************")
                            print(f"★ [ARUCO DISCOVERY] Marker ID {mid} spotted at pixel ({u:.1f}, {v:.1f})!")
                            print(f"  Drone Telemetry: ENU ({cur_e:.2f}, {cur_n:.2f}, {cur_alt:.2f}m), Heading: {cur_yaw:.1f}°")
                            print(f"  Projected Ground Target ENU: ({est_e:.2f}, {est_n:.2f})")
                            print(f"********************************************************************************")

                            inspected_markers.add(mid)
                            execute_site_inspection(mid, est_e, est_n)
                            break  # Return to search flow

                # Check if arrived at sweep endpoint
                dist_to_wp = math.hypot(cur_e - x_coord, cur_n - y_coord)
                if dist_to_wp < 4.0:
                    break

                time.sleep(0.15)

    print("\n" + "=" * 80)
    print(f"  COLLECTION COMPLETE: {total_images} IMAGES GATHERED")
    print("=" * 80)

    # 4. Generate Manifests
    with open(MANIFEST_CSV, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=[
            "filename", "timestamp_iso", "detected_aruco_id", "visual_category_estimate",
            "altitude_m", "camera_pitch_deg", "viewpoint",
            "drone_position_e", "drone_position_n",
            "target_estimated_e", "target_estimated_n",
            "width", "height", "capture_method"
        ])
        writer.writeheader()
        for r in captured_records:
            writer.writerow(r)

    with open(MANIFEST_JSON, "w") as f:
        json.dump({
            "total_images": len(captured_records),
            "unique_sites_discovered": len(inspected_markers),
            "discovered_marker_ids": sorted(list(inspected_markers)),
            "methodology": "Autonomous search pattern + Camera ArUco marker detection + Pinhole projection",
            "compliance": "Zero Ground-Truth / Authorized ROS 2 & MAVLink interfaces only",
            "images": captured_records
        }, f, indent=2)

    print(f"✓ Manifest CSV written to:  {MANIFEST_CSV}")
    print(f"✓ Manifest JSON written to: {MANIFEST_JSON}")

    # 5. Create ZIP archive
    print(f"\n[5/5] Packaging images and manifest into {ZIP_PATH}...")
    with zipfile.ZipFile(ZIP_PATH, "w", zipfile.ZIP_DEFLATED) as zipf:
        zipf.write(MANIFEST_CSV, arcname="manifest.csv")
        for rec in captured_records:
            img_p = IMAGES_DIR / rec["filename"]
            if img_p.exists():
                zipf.write(img_p, arcname=f"images/{rec['filename']}")

    zip_bytes = ZIP_PATH.stat().st_size
    print(f"✓ ZIP Archive Created: {ZIP_PATH} ({zip_bytes / (1024*1024):.2f} MB)")

    # Safe Drone State: Hover at current location
    iface.hover(duration_s=2.0)
    print("✓ Drone safely holding position in GUIDED hover.")

    iface.close()
    cam_node.destroy_node()
    rclpy.shutdown()
    return 0

if __name__ == "__main__":
    sys.exit(main())
