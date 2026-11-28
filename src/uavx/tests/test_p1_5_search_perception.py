import math
from dataclasses import replace

import cv2
import numpy as np
import pytest

from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import PoseSample, mount_rpy_deg_to_gimbal_q, project_pixel_to_ground
from uavx.perception.candidates import search_observation_allowed


def test_search_gate_rejects_landing_low_and_outside_but_not_legal_roi():
    p = PoseSample(1, 0, 0, 20, 0, mount_rpy_deg_to_gimbal_q(0, -45, 0))
    extent = (-100, 100, -100, 100)
    assert search_observation_allowed('SEARCH', p, (5, 5), extent)
    assert not search_observation_allowed('LANDING', p, (5, 5), extent)
    assert not search_observation_allowed('RETURN', p, (5, 5), extent)
    assert not search_observation_allowed('SEARCH', replace(p, z=2), (5, 5), extent)
    assert not search_observation_allowed('SEARCH', p, (101, 5), extent)
    assert not search_observation_allowed('SEARCH', replace(p, x=101), (5, 5), extent)
    assert not search_observation_allowed('SEARCH', p, (5, 5), extent, recovering=True)


def test_oblique_center_and_off_axis_projection():
    p = PoseSample(1, 10, 20, 40, 0, mount_rpy_deg_to_gimbal_q(0, -45, 0))
    assert project_pixel_to_ground(320, 240, 640, 480, p) == pytest.approx((10, 60))
    # An independent pinhole calculation: image right is east, scaled by the oblique ray's down component.
    fx = 320 / math.tan(1.0)
    assert project_pixel_to_ground(370, 240, 640, 480, p) == pytest.approx((10 + 40 * (50 / fx) / math.sin(math.pi / 4), 60))


def test_decoded_ids_stay_paired_with_their_image_positions():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    img = np.full((300, 600), 255, np.uint8)
    for marker_id, x in ((4, 30), (0, 350)):
        img[80:200, x:x+120] = cv2.aruco.generateImageMarker(dictionary, marker_id, 120)
    corners, ids = ArUcoDetector().detect_markers(img)
    positions = {int(i): float(c.reshape(4, 2)[:, 0].mean()) for c, i in zip(corners, ids.flatten())}
    assert positions[4] < 200
    assert positions[0] > 300


def test_search_gate_allows_a_legal_pose_without_gimbal_q():
    """The gate checks the supplied point; projection separately requires an attitude."""
    p = PoseSample(1, 0, 0, 20, 0, None)
    assert search_observation_allowed('SEARCH', p, (5, 5), (-100, 100, -100, 100))


def test_reporting_tick_uses_static_manifest_pitch_over_autopilot():
    from types import SimpleNamespace
    from uavx.flight.uavsim_adapter import UAVSimEnvironmentAdapter
    from uavx.perception.camera_pipeline import NADIR_Q, PoseHistory, camera_off_nadir_deg
    from uavx.swarm_orchestrator import SwarmOrchestrator

    manifest = UAVSimEnvironmentAdapter().load_manifest({"vehicles": [{
        "name": "uav0", "sysid": 1, "capabilities": {"sensors": [
            {"id": "camera", "mount": "gimbal_static", "pitch_down_deg": 45}]} }]})
    poses = PoseHistory()
    reporting = SimpleNamespace(update_pose=poses.add, tick=lambda: None)
    state = SimpleNamespace(local_x_m=10, local_y_m=20, relative_altitude_m=20, yaw_deg=0)
    drone = SimpleNamespace(state=state, iface=SimpleNamespace(position_time_s=1, gimbal_q=NADIR_Q))
    mission = SimpleNamespace(uavsim_vehicles=manifest.vehicles, drones={"uav0": drone}, telemetry_map={},
        reporting=reporting, frame_receiver=SimpleNamespace(drain=lambda: []), camera_router=None,
        frame_coverage=None, _camera_health=lambda frames: None)
    SwarmOrchestrator._reporting_tick(mission)
    pose = poses.latest("uav0")
    assert camera_off_nadir_deg(pose.gimbal_q) == pytest.approx(45)
    assert project_pixel_to_ground(320, 240, 640, 480, pose) == pytest.approx((10, 40))
    assert project_pixel_to_ground(320, 240, 640, 480, replace(pose, gimbal_q=NADIR_Q)) == pytest.approx((10, 20))
    manifest.vehicles[0].capabilities["sensors"][0].pop("pitch_down_deg")
    drone.iface.position_time_s = 2
    SwarmOrchestrator._reporting_tick(mission)
    assert poses.latest("uav0").gimbal_q is None
