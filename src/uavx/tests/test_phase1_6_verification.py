import math

import cv2
import numpy as np

from uavx.competition import apply_evaluation_params, load_evaluation_params
from uavx.config import load_mission_config
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CameraPipeline, PoseHistory, SimClockTracker
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import AssociationGate, TrafficPosition, VerifierQueue, plan_approach
from uavx.tests.test_phase1_1_first_flight import ONE
from uavx.tests.test_phase2e_camera_pipeline import UAV, feed_pose, frame_of, pose_at, render


def test_queue_priority_dedup_assignment_timeout():
    tracker = CandidateTracker(merge_radius_m=1, min_observations=1)
    a = tracker.add((0, 0), 1, 'a')
    b = tracker.add((30, 0), 1, 'a')
    q = VerifierQueue(5)
    assert q.enqueue(a, 1) is q.enqueue(a, 2)
    q.enqueue(b, 1, 2)
    assigned = q.assign(tracker.items, {'near_b': (29, 0, 10), 'near_a': (0, 0, 10)}, 2)
    assert [(t.candidate_id, t.uav_id) for t in assigned] == [(b.candidate_id, 'near_b'), (a.candidate_id, 'near_a')]
    q.expire(7)
    assert all(t.status == 'ABANDONED' for t in assigned)


def test_approach_uses_evaluation_params_and_fails_closed(tmp_path):
    cfg = load_mission_config(ONE)
    gf = cfg.safety.geofence
    start = (0, 0, 20)
    traffic = {'b': TrafficPosition((5, 25, 20), 10)}
    path = tmp_path / 'params.yaml'
    path.write_text('R_SAFE: 20\nR_COMM: 100\nT_MAX_BATTERY: 20\n')
    apply_evaluation_params(load_evaluation_params(path), cfg)
    assert plan_approach(start, (10, 0), 10, cfg.safety, 15, traffic, 10, 1)
    path.write_text('R_SAFE: 30\nR_COMM: 100\nT_MAX_BATTERY: 20\n')
    apply_evaluation_params(load_evaluation_params(path), cfg)
    assert plan_approach(start, (10, 0), 10, cfg.safety, 15, traffic, 10, 1) is None
    assert plan_approach(start, (gf.max_x_m + 1, 0), 10, cfg.safety, 15, {}, 10, 1) is None
    assert plan_approach(start, (10, 0), gf.min_alt_m - 1, cfg.safety, 15, {}, 10, 1) is None
    assert plan_approach(start, (10, 0), 10, cfg.safety, 15, traffic, 12, 1) is None


def setup():
    tracker = CandidateTracker(merge_radius_m=1, min_observations=1)
    gate = AssociationGate(tracker, 8, 20)
    poses, clock = PoseHistory(), SimClockTracker()
    detector = ArUcoDetector(valid_id_range=(0, 9), candidate_verification_enabled=False)
    pipeline = CameraPipeline(detector, poses, clock, confirm_frames=2, verify_max_alt_m=15,
                              on_candidate=lambda mid, uid, xy, t: tracker.add(xy, t, uid, marker_id=mid),
                              confirmation_gate=gate)
    def feed(z, t, seq, marker=4, image=None):
        pose = pose_at(z=z, t=t)
        feed_pose(poses, clock, pose)
        image = render(pose, [(marker, pose.x, pose.y)]) if image is None else image
        return pipeline.process(frame_of(image, seq, t))
    return tracker, gate, feed


def test_real_aruco_high_then_low_confirmation_evidence():
    tracker, gate, feed = setup()
    assert not feed(20, 100, 1).detections
    assert tracker.items[0].state == 'CANDIDATE'
    assert not feed(10, 100.1, 2).detections
    result = feed(10, 100.2, 3)
    assert len(result.detections) == 1 and result.detections[0].marker_id == 4
    e = gate.events[0]
    assert e['image_ref'] == result.observation.image_sha256 and e['frame_stamp_s'] == 100.2
    assert e['pose']['z'] == 10 and e['confirmed_at_s'] >= e['frame_stamp_s']
    assert 0 <= e['association_score'] <= 1 and tracker.items[0].state == 'VERIFIED'


def test_ambiguity_cannot_confirm():
    tracker, gate, feed = setup()
    tracker.add((-303, 10), 100, 'a')
    tracker.add((-297, 10), 100, 'b')
    assert not feed(10, 100.1, 1).detections
    assert not feed(10, 100.2, 2).detections
    assert gate.last_status == 'AMBIGUOUS' and not gate.events
    assert all(c.state == 'AMBIGUOUS' for c in tracker.items)


def test_wrong_dictionary_and_out_of_range():
    tracker, gate, feed = setup()
    tracker.add((-300, 10), 100, 'a')
    assert not feed(10, 100.1, 1, marker=12).detections
    assert not feed(10, 100.2, 2, marker=12).detections
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    marker = cv2.aruco.generateImageMarker(dictionary, 4, 160)
    image = np.full((480, 640, 3), 255, np.uint8)
    image[160:320, 240:400] = marker[:, :, None]
    assert not feed(10, 100.3, 3, image=image).detections
    assert not feed(10, 100.4, 4, image=image).detections
    assert not gate.events


def test_coordinator_wires_candidate_to_queue_and_completion():
    from uavx.perception.verification import VerificationCoordinator
    tracker = CandidateTracker(merge_radius_m=1)
    poses, clock = PoseHistory(), SimClockTracker()
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=15)
    coordinator = VerificationCoordinator(pipe, tracker, distance_m=8, max_age_s=20, timeout_s=10)
    for seq, (z, t) in enumerate(((20, 100), (10, 100.1), (10, 100.2)), 1):
        pose = pose_at(z=z, t=t)
        feed_pose(poses, clock, pose)
        result = pipe.process(frame_of(render(pose, [(4, pose.x, pose.y)]), seq, t))
    assert len(result.detections) == 1
    assert next(iter(coordinator.queue.tasks.values())).status == 'COMPLETED'


def test_coordinator_requires_spatially_consistent_sightings():
    from uavx.perception.verification import VerificationCoordinator
    poses, clock = PoseHistory(), SimClockTracker()
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=15)
    coordinator = VerificationCoordinator(pipe, CandidateTracker(merge_radius_m=1), distance_m=3, max_age_s=20, timeout_s=10)
    coordinator.add_candidate((-300, 10), 100, UAV)
    for seq, x in enumerate((-300, -294), 1):
        pose = pose_at(z=10, x=x, t=100 + seq / 10)
        feed_pose(poses, clock, pose)
        result = pipe.process(frame_of(render(pose, [(4, x, pose.y)]), seq, pose.autopilot_s))
        assert not result.detections
    assert not coordinator.gate.events


def test_mission_gate_in_place_and_high_altitude_assignment():
    from uavx.perception.verification import VerificationCoordinator
    for initial_alt, ceiling in ((15.06, 16.5), (20, 15)):
        poses, clock = PoseHistory(), SimClockTracker()
        sightings = []
        pipe = CameraPipeline(ArUcoDetector(), poses, clock, confirm_frames=2, verify_max_alt_m=ceiling,
                              on_sighting=lambda *args: sightings.append(args))
        coordinator = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
        pipe.confirmation_gate = coordinator.assigned_or_in_place_confirmation
        def feed(z, t, seq):
            pose = pose_at(z=z, t=t)
            feed_pose(poses, clock, pose)
            return pipe.process(frame_of(render(pose, [(4, pose.x, pose.y)]), seq, t))
        assert not feed(initial_alt, 100, 1).detections
        assert len(coordinator.tracker.items) == 1 and not sightings
        if initial_alt <= ceiling:
            assert len(feed(initial_alt, 100.1, 2).detections) == 1
            assert len(sightings) == 1
        else:
            assert pipe.high_altitude_sightings == 1
            assert not feed(10, 100.1, 2).detections
            assert not feed(10, 100.2, 3).detections and not sightings
            task = next(iter(coordinator.queue.tasks.values()))
            task.status, task.uav_id = 'ASSIGNED', UAV
            assert len(feed(10, 100.3, 4).detections) == 1
            assert len(sightings) == 1


def test_unlocated_reason_breakdown():
    from dataclasses import replace
    poses, clock = PoseHistory(), SimClockTracker()
    pipe = CameraPipeline(ArUcoDetector(), poses, clock)
    raw = frame_of(np.zeros((480, 640, 3), dtype=np.uint8), 1, 100)
    corners = np.array([[300, 220], [340, 220], [340, 260], [300, 260]])
    pose = pose_at(z=10, t=100)
    for sample, age in ((None, 0), (pose, 2), (replace(pose, z=2), 0),
                        (replace(pose, gimbal_q=None), 0),
                        (replace(pose, gimbal_q=(1, 0, 0, 0)), 0)):
        assert pipe._on_marker(4, corners, raw, None, sample, age) is None
    assert pipe.stats()['unlocated_reasons'] == {
        'missing_pose': 1, 'stale_pose': 1, 'too_low_altitude': 1,
        'missing_or_invalid_attitude': 1, 'ray_miss': 1}
    assert pipe.unlocated_sightings == 5
