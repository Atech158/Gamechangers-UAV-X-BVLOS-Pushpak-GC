"""Phase 1.5: detections carry the camera topic and the configured vfov through the mission reporting adapter.

reporting/service.py (P1.7-owned) is not modified; MissionReportingService overrides only the object-detection
submit/drain steps. Fake worker, no sockets, no model.
"""
import math
from types import SimpleNamespace

import pytest

from uavx.perception.camera_pipeline import NADIR_Q, PoseSample, project_pixel_to_ground
from uavx.perception.candidates import CandidateTracker, search_observation_allowed
from uavx.perception.mission_reporting import MissionReportingService
from uavx.perception.objects import ObjectBox, ObjectDetectionResult

HFOV = 2.0
SQUARE_VFOV = 2 * math.atan(math.tan(HFOV / 2) * 480 / 640)


class FakeWorker:
    def __init__(self):
        self.submitted, self.results = [], []

    def submit(self, image, frame):
        self.submitted.append(frame)
        return True

    def drain(self):
        out = [ObjectDetectionResult(f, "OK", (ObjectBox(0, "person", 0.9, (600, 20, 620, 40)),))
               for f in self.submitted]
        self.submitted = []
        return out


def service(vfov):
    s = MissionReportingService.__new__(MissionReportingService)
    s.object_worker, s.object_errors, s.object_counts = FakeWorker(), 0, {}
    s.candidates, s.hfov_rad, s.vfov_rad = CandidateTracker(), HFOV, vfov
    s.camera_topics = {"uav0": "/uav0/camera/image"}
    s.events = []
    s._log_event = lambda kind, ev: s.events.append((kind, ev))
    return s


POSE = PoseSample(10.0, 5.0, -3.0, 20.0, 30.0, NADIR_Q)


def run(s):
    raw = SimpleNamespace(uav_id="uav0", seq=7, stamp_s=12.5, width=640, height=480)
    result = SimpleNamespace(frame_bgr=None, observation=SimpleNamespace(observation_id="obs-7"))
    s._submit_objects(result, raw, POSE)
    s._drain_objects()
    assert s.object_errors == 0
    return [ev for kind, ev in s.events if kind == "ObjectDetection"][0]


def test_object_detection_events_carry_the_declared_camera_topic():
    ev = run(service(SQUARE_VFOV))
    assert ev["camera_topic"] == "/uav0/camera/image" and ev["uav_id"] == "uav0"


def test_default_square_pixel_vfov_leaves_ground_positions_unchanged():
    ev = run(service(SQUARE_VFOV))
    base = project_pixel_to_ground(610, 30, 640, 480, POSE, HFOV)
    assert ev["boxes"][0]["ground_enu"] == pytest.approx([round(base[0], 2), round(base[1], 2)], abs=0.011)


def test_configured_vfov_changes_the_projection():
    narrow = run(service(math.radians(60.0)))["boxes"][0]["ground_enu"]
    square = run(service(SQUARE_VFOV))["boxes"][0]["ground_enu"]
    expect = project_pixel_to_ground(610, 30, 640, 480, POSE, HFOV, vfov_rad=math.radians(60.0))
    assert narrow == pytest.approx([round(expect[0], 2), round(expect[1], 2)], abs=0.011)
    assert math.dist(narrow, square) > 1.0


def test_search_gate_applies_at_submission_and_projected_candidate():
    s = service(SQUARE_VFOV)
    s.candidate_extent = (-10, 10, -10, 10)
    allowed = {'value': False}
    s.observation_gate = lambda uid, pose, point: allowed['value']
    raw = SimpleNamespace(uav_id='uav0', seq=7, stamp_s=12.5, width=640, height=480)
    result = SimpleNamespace(frame_bgr=None, observation=SimpleNamespace(observation_id='obs'))
    s._submit_objects(result, raw, POSE)
    assert not s.object_worker.submitted
    allowed['value'] = True
    s._submit_objects(result, raw, POSE)
    allowed['value'] = False  # Result arrives after leaving search.
    s._drain_objects()
    assert not s.candidates.items  # Projected box is outside the ROI.
    assert s.object_errors == 0


def test_low_confidence_survivor_still_requires_search_pose_and_roi():
    s = service(SQUARE_VFOV)
    s.candidate_extent = (-100, 100, -100, 100)
    phase = {'value': 'RETURN'}
    s.observation_gate = lambda uid, pose, point: search_observation_allowed(
        phase['value'], pose, point, s.candidate_extent)
    raw = SimpleNamespace(uav_id='uav0', seq=7, stamp_s=12.5, width=640, height=480)
    result = SimpleNamespace(frame_bgr=None, observation=SimpleNamespace(observation_id='obs'))
    s._submit_objects(result, raw, POSE)
    phase['value'] = 'SEARCH'
    s._submit_objects(result, raw, PoseSample(10, 0, 0, 2, 0, NADIR_Q))
    s._submit_objects(result, raw, PoseSample(10, 101, 0, 20, 0, NADIR_Q))
    assert not s.object_worker.submitted
    s._submit_objects(result, raw, POSE)
    frame = s.object_worker.submitted[0]
    s.object_worker.drain = lambda: [ObjectDetectionResult(frame, 'OK',
        (ObjectBox(0, 'survivor', 0.014, (310, 230, 320, 240)),))]
    s._drain_objects()
    assert s.object_counts == {'survivor': 1}
    assert s.candidates.items[0].classes['survivor'] == pytest.approx(0.014)
