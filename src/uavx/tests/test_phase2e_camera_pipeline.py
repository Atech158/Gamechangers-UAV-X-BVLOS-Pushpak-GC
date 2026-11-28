"""
Phase 2E: camera pipeline on SYNTHETIC frames rendered with the same pinhole camera, marker size and dictionary as the
simulator's, plus the wire format over a real local socket. Mocked. Live frames are covered in the phase report.
"""

import dataclasses
import inspect
import json
import math
import socket
import struct
import time
from pathlib import Path

import cv2
import numpy as np
import pytest

from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception import camera_pipeline as cp
from uavx.perception.camera_pipeline import (
    CAMERA_HFOV_RAD, CameraPipeline, FrameRejected, NADIR_Q, PoseHistory, PoseSample, RawCameraFrame, SimClockTracker,
    camera_off_nadir_deg, decode_frame, detection_confidence, project_pixel_to_ground,
)
from uavx.perception.camera_source import FrameReceiver, encode_frame
from uavx.reporting_contract import ClockSource, TargetDetection

W, H = 640, 480
FX = (W / 2.0) / math.tan(CAMERA_HFOV_RAD / 2.0)
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
UAV = "uav_a"
TOPIC = "/uav_a/gimbal_cam/image_raw"


def world_to_pixel(x, y, pose):
    """Inverse of the projection for a level nadir camera, written independently of the code under test."""
    east, north = x - pose.x, y - pose.y
    yaw = math.radians(pose.yaw_deg)
    forward = north * math.cos(yaw) + east * math.sin(yaw)
    right = -north * math.sin(yaw) + east * math.cos(yaw)
    return W / 2.0 + right / pose.z * FX, H / 2.0 - forward / pose.z * FX


def render(pose, plates, background=70):
    """Plates are (marker_id, x, y). The plate is 3 m with a 2.4 m marker, as in the manual; north up rotated by yaw."""
    image = np.full((H, W), background, dtype=np.uint8)
    rng = np.random.RandomState(1)
    image = cv2.add(image, rng.randint(0, 12, (H, W), dtype=np.uint8))
    for marker_id, x, y in plates:
        marker = cv2.aruco.generateImageMarker(DICT, marker_id, 240)
        plate = np.full((300, 300), 245, dtype=np.uint8)
        plate[30:270, 30:270] = marker
        half = 1.5
        world = [(x - half, y + half), (x + half, y + half), (x + half, y - half), (x - half, y - half)]
        dst = np.float32([world_to_pixel(wx, wy, pose) for wx, wy in world])
        src = np.float32([[0, 0], [300, 0], [300, 300], [0, 300]])
        warped = cv2.warpPerspective(plate, cv2.getPerspectiveTransform(src, dst), (W, H), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full((300, 300), 255, np.uint8), cv2.getPerspectiveTransform(src, dst), (W, H))
        image[mask > 128] = warped[mask > 128]
    return cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)


def frame_of(image, seq, stamp, uav=UAV, encoding="rgb8"):
    return RawCameraFrame(uav, f"/{uav}/gimbal_cam/image_raw", seq, stamp, image.shape[1], image.shape[0], encoding,
                          image.shape[1] * (image.shape[2] if image.ndim == 3 else 1), image.tobytes())


def make_pipeline(confirm=2, pose_max_age_s=cp.POSE_MAX_AGE_S):
    poses, clock = PoseHistory(), SimClockTracker()
    detector = ArUcoDetector(hfov_deg=math.degrees(CAMERA_HFOV_RAD), tuned_for_small_markers=True,
                             candidate_verification_enabled=False)
    return CameraPipeline(detector, poses, clock, confirm_frames=confirm, pose_max_age_s=pose_max_age_s), poses, clock


def pose_at(z=20.0, x=-300.0, y=10.0, yaw=0.0, t=100.0, q=NADIR_Q):
    return PoseSample(t, x, y, z, yaw, q)


def feed_pose(poses, clock, pose, uav=UAV):
    poses.add(uav, pose)
    clock.observe_autopilot(uav, pose.autopilot_s)


# ---------------------------------------------------------------- decoding and validation
def test_decodes_the_simulators_format_to_bgr():
    rgb = np.zeros((H, W, 3), np.uint8)
    rgb[:, :, 0] = 200                     # red, in rgb8
    out = decode_frame(frame_of(rgb, 1, 5.0))
    assert out.shape == (H, W, 3) and out[0, 0, 2] == 200 and out[0, 0, 0] == 0


@pytest.mark.parametrize("encoding,channels", [("bgr8", 3), ("rgba8", 4), ("bgra8", 4)])
def test_decodes_other_colour_encodings(encoding, channels):
    assert decode_frame(frame_of(np.zeros((H, W, channels), np.uint8), 1, 5.0, encoding=encoding)).shape == (H, W, 3)


def test_decodes_mono():
    assert decode_frame(frame_of(np.zeros((H, W), np.uint8), 1, 5.0, encoding="mono8")).shape == (H, W)


def test_handles_row_padding_in_step():
    padded = RawCameraFrame(UAV, TOPIC, 1, 5.0, 4, 2, "mono8", 6, bytes([1, 2, 3, 4, 9, 9, 5, 6, 7, 8, 9, 9]))
    assert decode_frame(padded).tolist() == [[1, 2, 3, 4], [5, 6, 7, 8]]


@pytest.mark.parametrize("change,reason", [
    (dict(encoding="16UC1"), "UNSUPPORTED_ENCODING"),
    (dict(data=b"\x00" * 10), "TRUNCATED_BUFFER"),
    (dict(width=0), "BAD_DIMENSIONS"),
    (dict(stamp_s=0.0), "BAD_STAMP"),
    (dict(stamp_s=float("nan")), "BAD_STAMP"),
])
def test_invalid_frames_are_rejected_with_a_reason(change, reason):
    good = frame_of(np.zeros((H, W, 3), np.uint8), 1, 5.0)
    with pytest.raises(FrameRejected) as exc:
        decode_frame(dataclasses.replace(good, **change))
    assert exc.value.reason == reason


def test_bad_frame_produces_no_observation_and_is_counted():
    pipeline, _, _ = make_pipeline()
    result = pipeline.process(RawCameraFrame(UAV, TOPIC, 1, 5.0, W, H, "rgb8", W * 3, b"\x00"))
    assert result.observation is None and result.rejected == "TRUNCATED_BUFFER"
    assert pipeline.frames_rejected == {"TRUNCATED_BUFFER": 1}


def test_repeated_stamp_is_rejected_not_reprocessed():
    pipeline, _, _ = make_pipeline()
    image = np.zeros((H, W, 3), np.uint8)
    assert pipeline.process(frame_of(image, 1, 5.0)).observation is not None
    assert pipeline.process(frame_of(image, 2, 5.0)).rejected == "STALE_OR_REPEATED_STAMP"
    assert pipeline.process(frame_of(image, 3, 4.0)).rejected == "STALE_OR_REPEATED_STAMP"


# ---------------------------------------------------------------- observations and clock
def test_frame_gives_an_observation_on_the_world_clock_with_a_hash_and_source():
    pipeline, _, _ = make_pipeline()
    image = np.zeros((H, W, 3), np.uint8)
    obs = pipeline.process(frame_of(image, 7, 12.3)).observation
    assert obs.uav_id == UAV and obs.camera_topic == TOPIC and obs.frame_seq == 7
    assert obs.observed_at.seconds == 12.3 and obs.observed_at.clock == ClockSource.WORLD_SIM
    assert len(obs.image_sha256) == 64


def test_clock_tracker_never_runs_backwards_and_maps_each_vehicle():
    clock = SimClockTracker()
    assert clock.now() is None
    clock.observe_frame("a", 50.0, 50.2)
    clock.observe_frame("b", 49.9, 30.0)        # started 20 s later: its autopilot clock is 20 s behind
    assert clock.now() == 50.0
    assert clock.autopilot_time_for("a", 50.0) == pytest.approx(50.2)
    assert clock.autopilot_time_for("b", 50.0) == pytest.approx(30.1)
    clock.observe_autopilot("b", 30.5)          # after a frame: the vehicle's own clock moves time on
    assert clock.now() == pytest.approx(50.4)
    clock.observe_autopilot("b", 30.2)
    assert clock.now() == pytest.approx(50.4)


def test_clock_offset_ignores_a_late_frame():
    clock = SimClockTracker()
    for i, ap in enumerate([10.1, 11.1, 12.9, 13.1, 14.1]):    # the third frame was delivered late
        clock.observe_frame("a", 10.0 + i, ap)
    assert clock.offset_for("a") == pytest.approx(0.1)


def test_clock_offset_ignores_a_telemetry_gap():
    """Seen live: telemetry stops for many simulated seconds while frames keep coming."""
    clock = SimClockTracker()
    clock.observe_frame("a", 100.0, 100.1)
    for i in range(40):
        clock.observe_frame("a", 100.0 + i * 0.1, 100.1)       # autopilot time frozen
    assert clock.offset_for("a") == pytest.approx(0.1)


def test_pose_history_interpolates_at_the_capture_time_and_reports_gaps():
    history = PoseHistory()
    history.add(UAV, PoseSample(10.0, 0.0, 0.0, 20.0, 350.0))
    history.add(UAV, PoseSample(11.0, 5.0, 0.0, 20.0, 10.0))
    pose, age = history.at(UAV, 10.5)
    assert pose.x == pytest.approx(2.5) and pose.yaw_deg == pytest.approx(0.0, abs=1e-6) and age == pytest.approx(0.5)
    _, age = history.at(UAV, 14.0)
    assert age == pytest.approx(3.0)
    assert history.at("other", 10.0) is None


# ---------------------------------------------------------------- geometry
@pytest.mark.parametrize("yaw", [0.0, 37.0, 90.0, 180.0, 270.0])
@pytest.mark.parametrize("target", [(-290.0, 20.0), (-310.0, 4.0), (-300.0, 10.0)])
def test_projection_inverts_the_camera_at_any_heading(yaw, target):
    pose = pose_at(yaw=yaw)
    u, v = world_to_pixel(target[0], target[1], pose)
    x, y = project_pixel_to_ground(u, v, W, H, pose)
    assert (x, y) == pytest.approx(target, abs=1e-6)


def test_image_top_points_along_the_vehicle_heading():
    pose = pose_at(yaw=90.0, x=0.0, y=0.0, z=10.0)         # heading east
    x, y = project_pixel_to_ground(W / 2.0, H / 2.0 - FX, W, H, pose)   # 45 degrees up the image
    assert (x, y) == pytest.approx((10.0, 0.0), abs=1e-6)


def test_footprint_matches_the_manuals_table():
    pose = pose_at(z=20.0, x=0.0, y=0.0, yaw=0.0)
    left, _ = project_pixel_to_ground(0.0, H / 2.0, W, H, pose)
    right, _ = project_pixel_to_ground(float(W), H / 2.0, W, H, pose)
    assert right - left == pytest.approx(62.0, abs=1.0)     # manual section 6: 62 m at 20 m


def test_tilted_gimbal_changes_the_estimate_and_is_measured():
    pitch = math.radians(-70.0)
    q = (math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0)
    assert camera_off_nadir_deg(q) == pytest.approx(20.0, abs=0.01)
    assert camera_off_nadir_deg(NADIR_Q) == pytest.approx(0.0, abs=0.01)
    assert camera_off_nadir_deg(None) is None
    pose = pose_at(z=20.0, x=0.0, y=0.0, yaw=0.0, q=q)
    x, y = project_pixel_to_ground(W / 2.0, H / 2.0, W, H, pose)
    assert y == pytest.approx(20.0 * math.tan(math.radians(20.0)), abs=1e-6) and x == pytest.approx(0.0, abs=1e-6)


def test_pose_with_no_gimbal_report_cannot_be_projected():
    pose = PoseSample(1.0, 5.0, 6.0, 20.0, 0.0, None)
    with pytest.raises(ValueError, match="camera attitude"):
        project_pixel_to_ground(W / 2.0, H / 2.0, W, H, pose)


def test_ray_above_the_horizon_cannot_be_projected():
    q = (1.0, 0.0, 0.0, 0.0)      # looking at the horizon
    with pytest.raises(ValueError):
        project_pixel_to_ground(W / 2.0, 100.0, W, H, pose_at(q=q))


# ---------------------------------------------------------------- detections
def fly_over(pipeline, poses, clock, pose, plates, frames=2, t0=100.0, uav=UAV, seq0=1):
    results = []
    for i in range(frames):
        stamped = dataclasses.replace(pose, autopilot_s=t0 + i * 0.1)
        feed_pose(poses, clock, stamped, uav)
        results.append(pipeline.process(frame_of(render(pose, plates), seq0 + i, t0 + i * 0.1, uav)))
    return results


@pytest.mark.parametrize("altitude,side_px", [(15, 41), (20, 31), (25, 25), (30, 21)])
def test_detects_and_locates_a_marker_at_the_manuals_altitudes(altitude, side_px):
    pipeline, poses, clock = make_pipeline()
    target = (-292.0, 18.0)
    results = fly_over(pipeline, poses, clock, pose_at(z=altitude, yaw=20.0), [(4, *target)])
    det = results[1].detections[0]
    assert det.marker_id == 4 and det.uav_id == UAV
    assert det.details["marker_side_px"] == pytest.approx(side_px * 0.8, rel=0.25)    # the marker is 2.4 m of the 3 m plate
    assert math.dist(det.estimated_enu, target) < 0.5
    assert det.detected_at.clock == ClockSource.WORLD_SIM


def test_one_frame_is_not_enough_to_confirm():
    pipeline, poses, clock = make_pipeline(confirm=2)
    results = fly_over(pipeline, poses, clock, pose_at(), [(3, -295.0, 12.0)], frames=2)
    assert results[0].markers_seen == [3] and results[0].detections == []
    assert len(results[1].detections) == 1


def test_detection_is_linked_to_its_source_frame_and_uav():
    pipeline, poses, clock = make_pipeline()
    results = fly_over(pipeline, poses, clock, pose_at(), [(2, -295.0, 12.0)], frames=2, seq0=40)
    det = results[1].detections[0]
    assert det.observation_id == results[1].observation.observation_id
    assert det.details["frame_seq"] == 41 and det.uav_id == UAV


def test_same_marker_is_detected_once_however_often_it_is_seen():
    pipeline, poses, clock = make_pipeline()
    results = fly_over(pipeline, poses, clock, pose_at(), [(2, -295.0, 12.0)], frames=6)
    assert sum(len(r.detections) for r in results) == 1


def test_a_second_vehicle_does_not_detect_the_same_marker_again():
    pipeline, poses, clock = make_pipeline()
    fly_over(pipeline, poses, clock, pose_at(), [(2, -295.0, 12.0)], frames=2)
    results = fly_over(pipeline, poses, clock, pose_at(x=-290.0), [(2, -295.0, 12.0)], frames=3, t0=101.0, uav="uav_b")
    assert sum(len(r.detections) for r in results) == 0


def test_two_markers_in_one_frame_are_two_detections():
    pipeline, poses, clock = make_pipeline()
    results = fly_over(pipeline, poses, clock, pose_at(), [(1, -305.0, 5.0), (8, -290.0, 15.0)])
    assert sorted(d.marker_id for d in results[1].detections) == [1, 8]


def test_ids_outside_the_official_range_are_ignored():
    pipeline, poses, clock = make_pipeline()
    results = fly_over(pipeline, poses, clock, pose_at(), [(33, -295.0, 12.0)], frames=2)
    assert results[1].detections == [] and pipeline.rejected_marker_ids == 2


def test_sightings_outside_the_window_must_start_again():
    pipeline, poses, clock = make_pipeline()
    pipeline.confirm_window_s = 1.0
    pose = pose_at()
    plates = [(6, -295.0, 12.0)]
    assert fly_over(pipeline, poses, clock, pose, plates, frames=1, t0=100.0)[0].detections == []
    assert fly_over(pipeline, poses, clock, pose, plates, frames=1, t0=105.0, seq0=5)[0].detections == []
    assert len(fly_over(pipeline, poses, clock, pose, plates, frames=1, t0=105.5, seq0=6)[0].detections) == 1


def test_marker_with_no_usable_pose_is_not_reported_with_an_invented_position():
    pipeline, poses, clock = make_pipeline()
    image = render(pose_at(), [(6, -295.0, 12.0)])
    results = [pipeline.process(frame_of(image, i, 100.0 + i * 0.1)) for i in range(3)]
    assert all(r.observation is not None for r in results) and all(r.detections == [] for r in results)
    assert pipeline.unlocated_sightings == 3


def test_stale_pose_is_not_used_to_place_a_target():
    pipeline, poses, clock = make_pipeline()
    feed_pose(poses, clock, pose_at(t=100.0))
    pipeline.process(frame_of(np.zeros((H, W, 3), np.uint8), 1, 100.0))    # establishes the clock offset
    image = render(pose_at(), [(6, -295.0, 12.0)])
    results = [pipeline.process(frame_of(image, 10 + i, 105.0 + i * 0.1)) for i in range(3)]   # pose is 5 s old
    assert all(r.detections == [] for r in results) and pipeline.unlocated_sightings == 3


def test_pose_max_age_s_is_configurable_and_still_rejects_genuinely_old_poses():
    """Phase 1.7 fix: missions with a wall-paced telemetry stream and RTF > 1 (measured on
    P1.7-2UAV-MULTIHOP-03: RTF up to 6.96, a 5 Hz wall stream -> up to 1.39 simulated seconds between fresh poses)
    need a wider, still-justified gate (config PerceptionConfig.detect_max_pose_age_s). The default (module
    POSE_MAX_AGE_S) is unchanged for every other mission."""
    pipeline, poses, clock = make_pipeline(pose_max_age_s=1.5)
    assert pipeline.pose_max_age_s == 1.5
    feed_pose(poses, clock, pose_at(t=100.0))
    pipeline.process(frame_of(np.zeros((H, W, 3), np.uint8), 1, 100.0))    # establishes the clock offset
    image = render(pose_at(), [(6, -295.0, 12.0)])
    # 1.2 s old: within the configured 1.5 s gate, so it must still be located (unlike the default 1.0 s above).
    results = [pipeline.process(frame_of(image, 10 + i, 101.2 + i * 0.1)) for i in range(2)]
    assert all(r.detections == [] for r in results[:-1])
    assert len(results[-1].detections) == 1
    assert pipeline.unlocated_sightings == 0
    # Still a tight gate: a genuinely old (5 s) pose keeps being rejected, not accepted just because it is wider.
    pipeline2, poses2, clock2 = make_pipeline(pose_max_age_s=1.5)
    feed_pose(poses2, clock2, pose_at(t=200.0))
    pipeline2.process(frame_of(np.zeros((H, W, 3), np.uint8), 1, 200.0))
    image2 = render(pose_at(), [(6, -295.0, 12.0)])
    stale = [pipeline2.process(frame_of(image2, 10 + i, 205.0 + i * 0.1)) for i in range(3)]
    assert all(r.detections == [] for r in stale) and pipeline2.unlocated_sightings == 3


@pytest.mark.parametrize("bad", [0.0, -1.0, float("nan"), float("inf")])
def test_pose_max_age_s_must_be_a_usable_positive_number(bad):
    poses, clock = PoseHistory(), SimClockTracker()
    detector = ArUcoDetector(hfov_deg=math.degrees(CAMERA_HFOV_RAD), tuned_for_small_markers=True,
                             candidate_verification_enabled=False)
    with pytest.raises(ValueError, match="pose_max_age_s"):
        CameraPipeline(detector, poses, clock, pose_max_age_s=bad)


def test_vehicle_on_the_pad_cannot_place_a_target():
    pipeline, poses, clock = make_pipeline()
    pad = pose_at(z=0.2, t=100.0)
    image = render(pose_at(z=20.0), [(6, -295.0, 12.0)])       # whatever it appears to see from the ground
    results = []
    for i in range(3):
        feed_pose(poses, clock, dataclasses.replace(pad, autopilot_s=100.0 + i * 0.1))
        results.append(pipeline.process(frame_of(image, i + 1, 100.0 + i * 0.1)))
    assert all(r.detections == [] for r in results) and pipeline.unlocated_sightings == 3


def test_confidence_is_bounded_and_falls_with_doubtful_geometry():
    good = detection_confidence(30.0, 3, 0.0, 0.1)
    assert 0.0 <= good <= 1.0
    assert detection_confidence(12.0, 3, 0.0, 0.1) < good
    assert detection_confidence(30.0, 3, 40.0, 0.1) < good
    assert detection_confidence(30.0, 3, 0.0, 0.9) < good
    assert detection_confidence(30.0, 1, 0.0, 0.1) < good


# ---------------------------------------------------------------- real socket
def test_frames_cross_a_real_socket_intact_in_the_bridge_format():
    receiver = FrameReceiver(port=0)
    receiver.start()
    try:
        image = render(pose_at(), [(5, -295.0, 12.0)])
        with socket.create_connection(("127.0.0.1", receiver.port)) as conn:
            for i in range(3):
                conn.sendall(encode_frame(frame_of(image, i + 1, 10.0 + i)))
            deadline = time.monotonic() + 5.0
            while receiver.frames_received < 3 and time.monotonic() < deadline:
                time.sleep(0.02)
        frames = receiver.drain()
    finally:
        receiver.stop()
    assert [f.seq for f in frames] == [1, 2, 3]
    assert frames[0].data == image.tobytes() and frames[0].encoding == "rgb8" and frames[2].stamp_s == 12.0


def test_receiver_keeps_only_the_newest_frames_when_behind():
    receiver = FrameReceiver(port=0, queue_per_uav=2)
    receiver.start()
    try:
        small = np.zeros((2, 2), np.uint8)
        with socket.create_connection(("127.0.0.1", receiver.port)) as conn:
            for i in range(5):
                conn.sendall(encode_frame(frame_of(small, i + 1, 1.0 + i, encoding="mono8")))
            deadline = time.monotonic() + 5.0
            while receiver.frames_received < 5 and time.monotonic() < deadline:
                time.sleep(0.02)
        frames = receiver.drain()
    finally:
        receiver.stop()
    assert [f.seq for f in frames] == [4, 5] and receiver.frames_dropped == 3


def test_receiver_survives_a_malformed_stream_and_accepts_a_new_connection():
    receiver = FrameReceiver(port=0)
    receiver.start()
    try:
        with socket.create_connection(("127.0.0.1", receiver.port)) as conn:
            conn.sendall(struct.pack(">I", 10 ** 8))
            time.sleep(0.2)
        with socket.create_connection(("127.0.0.1", receiver.port)) as conn:
            conn.sendall(encode_frame(frame_of(np.zeros((2, 2), np.uint8), 1, 1.0, encoding="mono8")))
            deadline = time.monotonic() + 5.0
            while receiver.frames_received < 1 and time.monotonic() < deadline:
                time.sleep(0.02)
    finally:
        receiver.stop()
    assert receiver.protocol_errors == 1 and receiver.frames_received == 1


# ---------------------------------------------------------------- fair play
def test_the_pipeline_cannot_receive_ground_truth():
    """Nothing in these inputs or the detection record has a place for a true position or an appearance time."""
    forbidden = {"appear_s", "true_enu", "ground_truth", "roi_seed", "site", "entity"}
    fields = {f.name for cls in (RawCameraFrame, PoseSample, TargetDetection) for f in dataclasses.fields(cls)}
    assert not fields & forbidden
    source = inspect.getsource(cp)
    code = source.split('"""', 2)[2]         # the rule is named in the docstring, so check only the code after it
    assert "ground_truth" not in code and "roi_schedule" not in code and "/world/" not in code


# ---------------------------------------------------------------- real simulator frames (live session S3, test-only scenario)
DATA = Path(__file__).parent / "data"
REAL = {3: ("DET_M3_ardupilot_iris_gimbal_0_0001092", (-314.4, 18.0)), 4: ("DET_M4_ardupilot_iris_gimbal_0_0000783", (-298.9, -18.0))}


def real_frame(name):
    return cv2.imread(str(DATA / f"{name}.jpg")), json.loads((DATA / f"{name}.json").read_text())


@pytest.mark.parametrize("marker", sorted(REAL))
def test_real_simulator_frame_decodes_with_the_official_camera_and_marker(marker):
    image, _ = real_frame(REAL[marker][0])
    assert image.shape == (H, W, 3)
    detector = ArUcoDetector(tuned_for_small_markers=True, candidate_verification_enabled=False)
    _, ids = detector.detect_markers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
    assert marker in ids.flatten().tolist()


@pytest.mark.parametrize("marker", sorted(REAL))
def test_real_frame_at_a_steady_hover_locates_the_plate_within_half_a_metre(marker):
    name, truth = REAL[marker]
    details = real_frame(name)[1]["details"]
    x, y, z = details["uav_enu"]
    pose = PoseSample(0.0, x, y, z, details["uav_yaw_deg"], NADIR_Q)
    estimate = project_pixel_to_ground(*details["pixel_center"], W, H, pose)
    assert math.dist(estimate, truth) < 0.5


def test_real_frame_taken_during_a_turn_would_be_flagged_unsteady():
    """Marker 6, seen as the return began. Reported 8.3 degrees off nadir, and about 8 m out."""
    details = real_frame("DET_M6_ardupilot_iris_gimbal_0_0001161")[1]["details"]
    assert details["off_nadir_deg"] > cp.NADIR_TOLERANCE_DEG


def tilted(degrees):
    pitch = math.radians(-90.0 + degrees)
    return (math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0)


def test_steady_when_at_nadir_and_not_turning():
    history = PoseHistory()
    for i in range(20):
        history.add(UAV, pose_at(t=100.0 + i * 0.1, yaw=67.0))
    assert cp.is_steady(history, UAV, pose_at(t=101.0, yaw=67.0))


def test_not_steady_when_the_gimbal_is_off_nadir_or_the_vehicle_turning():
    history = PoseHistory()
    for i in range(20):
        history.add(UAV, pose_at(t=100.0 + i * 0.1, yaw=(67.0 + i * 5.0) % 360.0))     # 50 degrees per second
    assert not cp.is_steady(history, UAV, pose_at(t=101.0, yaw=117.0))
    still = PoseHistory()
    still.add(UAV, pose_at(t=100.0))
    assert not cp.is_steady(still, UAV, pose_at(t=100.0, q=tilted(8.3)))


def test_unsteady_detection_is_still_reported_but_marked_and_scored_lower():
    pipeline, poses, clock = make_pipeline()
    good = fly_over(pipeline, poses, clock, pose_at(), [(2, -295.0, 12.0)])[1].detections[0]
    other, poses2, clock2 = make_pipeline()
    bad = fly_over(other, poses2, clock2, pose_at(q=tilted(8.3)), [(2, -295.0, 12.0)])[1].detections[0]
    assert good.details["position_steady"] is True and bad.details["position_steady"] is False
    assert bad.confidence < good.confidence
