"""P1.7 attempt-3 confirmation regressions (MULTIHOP-05).

IDs 5 and 6 were formalized from ID 7's 15 m divert pose (off-nadir 4.3°,
not steady, 13-32 m plant error). Each candidate must be queued for its own
divert and confirmed from a nadir pose near that marker. IDs 0-4 never
became candidates because the P1.7 scene stacked each casualty on its 3 m
ArUco plate (fixed in the world pin); this file covers the gate defect.
"""
import math

import pytest

from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import (
    CameraPipeline, NADIR_Q, NADIR_TOLERANCE_DEG, PoseHistory, SimClockTracker,
    camera_off_nadir_deg, mount_rpy_deg_to_gimbal_q,
)
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import CONFIRM_MAX_HORIZONTAL_M, VerificationCoordinator
from uavx.tests.test_phase2e_camera_pipeline import UAV, feed_pose, frame_of, pose_at, render


SLANT_Q = mount_rpy_deg_to_gimbal_q(0.0, -90.0 + 4.3, 0.0)
ID7 = (-550.0, -10.0)
ID5 = (-525.0, 25.0)
# 22 m east of the ID 7 divert pose: inside the 15 m long-axis FOV (~24.8 m
# half-width) so the detector can see it, but past CONFIRM_MAX_HORIZONTAL_M
# so a formal confirm from this pose is a slant, not a visit.
DIVERT_XY = (-551.51, -5.41)
SLANT_ID5 = (DIVERT_XY[0] + 22.0, DIVERT_XY[1])


def _setup():
    poses, clock = PoseHistory(), SimClockTracker()
    sightings = []
    pipe = CameraPipeline(
        ArUcoDetector(), poses, clock, confirm_frames=2, verify_max_alt_m=16.5,
        on_sighting=lambda *args: sightings.append(args),
    )
    coordinator = VerificationCoordinator(
        pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10,
    )
    pipe.confirmation_gate = coordinator.assigned_or_in_place_confirmation
    return pipe, coordinator, poses, clock, sightings


def _feed(pipe, poses, clock, z, t, seq, uav_xy, plates, q=NADIR_Q):
    pose = pose_at(z=z, x=uav_xy[0], y=uav_xy[1], t=t, q=q)
    feed_pose(poses, clock, pose)
    return pipe.process(frame_of(render(pose, plates), seq, t))


def _candidate(coordinator, marker_id):
    matches = [c for c in coordinator.tracker.items if marker_id in c.marker_ids]
    assert matches, f"no candidate for marker {marker_id}: {[(c.candidate_id, c.marker_ids, c.state) for c in coordinator.tracker.items]}"
    return matches[-1]


def _assign(coordinator, marker_id, uav_id=UAV):
    candidate = _candidate(coordinator, marker_id)
    task = coordinator.queue.tasks[candidate.candidate_id]
    task.status, task.uav_id = "ASSIGNED", uav_id
    return task


def _seed_high(pipe, poses, clock, t, seq, uav_xy, marker):
    """A 20 m sighting that creates a candidate but cannot formalize."""
    result = _feed(pipe, poses, clock, 20.0, t, seq, uav_xy, [(marker, *uav_xy)])
    assert not result.detections
    return result


def test_slant_geometry_matches_multihop_05():
    assert camera_off_nadir_deg(SLANT_Q) == pytest.approx(4.3, abs=0.05)
    assert camera_off_nadir_deg(SLANT_Q) > NADIR_TOLERANCE_DEG
    assert camera_off_nadir_deg(NADIR_Q) == pytest.approx(0.0, abs=0.05)
    assert CONFIRM_MAX_HORIZONTAL_M == 20.0
    assert math.hypot(DIVERT_XY[0] - SLANT_ID5[0], DIVERT_XY[1] - SLANT_ID5[1]) > CONFIRM_MAX_HORIZONTAL_M
    assert math.hypot(DIVERT_XY[0] - ID5[0], DIVERT_XY[1] - ID5[1]) > CONFIRM_MAX_HORIZONTAL_M


def test_slant_sighting_during_another_markers_divert_is_queued_not_formalized():
    pipe, coordinator, poses, clock, sightings = _setup()
    _seed_high(pipe, poses, clock, 100.0, 1, ID7, 7)
    _assign(coordinator, 7)
    coordinator.set_uav_diverting(UAV, True)

    # Two legal-altitude frames from the divert pose also see ID 5 off to the
    # side with an off-nadir camera. MULTIHOP-05 formalized this in place.
    plates = [(5, *SLANT_ID5)]
    assert not _feed(pipe, poses, clock, 15.94, 100.2, 2, DIVERT_XY, plates, q=SLANT_Q).detections
    assert not _feed(pipe, poses, clock, 15.94, 100.3, 3, DIVERT_XY, plates, q=SLANT_Q).detections
    assert not sightings
    id5 = _candidate(coordinator, 5)
    assert id5.state != "VERIFIED"
    assert coordinator.queue.tasks[id5.candidate_id].status == "QUEUED"
    assert (id5.candidate_id, UAV, 5) not in coordinator.in_place_candidates


def test_in_place_is_refused_from_a_foreign_divert_pose_even_after_that_task_completes():
    """After ID 7 formalizes, the UAV is still at 15 m on ID 7's divert until
    it climbs out. A nadir-looking camera can still see a side marker."""
    pipe, coordinator, poses, clock, sightings = _setup()
    _seed_high(pipe, poses, clock, 100.0, 1, ID7, 7)
    _assign(coordinator, 7)
    coordinator.set_uav_diverting(UAV, True)
    assert not _feed(pipe, poses, clock, 15.0, 100.1, 2, ID7, [(7, *ID7)]).detections
    confirmed = _feed(pipe, poses, clock, 15.0, 100.2, 3, ID7, [(7, *ID7)])
    assert len(confirmed.detections) == 1 and confirmed.detections[0].marker_id == 7
    assert _candidate(coordinator, 7).state == "VERIFIED"

    # Climb-back has not finished; divert flag stays set.
    assert not _feed(pipe, poses, clock, 15.94, 100.4, 4, DIVERT_XY, [(5, *SLANT_ID5)]).detections
    assert not _feed(pipe, poses, clock, 15.94, 100.5, 5, DIVERT_XY, [(5, *SLANT_ID5)]).detections
    id5 = _candidate(coordinator, 5)
    assert id5.state != "VERIFIED"
    assert coordinator.queue.tasks[id5.candidate_id].status == "QUEUED"
    assert [s[0] for s in sightings] == [7]


def test_each_candidate_confirms_from_its_own_near_marker_divert():
    pipe, coordinator, poses, clock, sightings = _setup()
    _seed_high(pipe, poses, clock, 100.0, 1, ID7, 7)
    _seed_high(pipe, poses, clock, 100.1, 2, ID5, 5)
    _assign(coordinator, 7)
    coordinator.set_uav_diverting(UAV, True)
    assert not _feed(pipe, poses, clock, 15.0, 100.2, 3, ID7, [(7, *ID7)]).detections
    assert len(_feed(pipe, poses, clock, 15.0, 100.3, 4, ID7, [(7, *ID7)]).detections) == 1
    coordinator.set_uav_diverting(UAV, False)

    assert _candidate(coordinator, 5).state != "VERIFIED"
    _assign(coordinator, 5)
    coordinator.set_uav_diverting(UAV, True)
    assert not _feed(pipe, poses, clock, 15.0, 101.0, 5, ID5, [(5, *ID5)]).detections
    result = _feed(pipe, poses, clock, 15.0, 101.1, 6, ID5, [(5, *ID5)])
    assert len(result.detections) == 1 and result.detections[0].marker_id == 5
    assert _candidate(coordinator, 5).state == "VERIFIED"
    assert [s[0] for s in sightings] == [7, 5]


def test_assigned_off_nadir_slant_is_not_a_confirmation():
    pipe, coordinator, poses, clock, sightings = _setup()
    _seed_high(pipe, poses, clock, 100.0, 1, ID5, 5)
    _assign(coordinator, 5)
    coordinator.set_uav_diverting(UAV, True)
    assert not _feed(pipe, poses, clock, 15.0, 100.2, 2, ID5, [(5, *ID5)], q=SLANT_Q).detections
    assert not _feed(pipe, poses, clock, 15.0, 100.3, 3, ID5, [(5, *ID5)], q=SLANT_Q).detections
    assert not sightings
    assert _candidate(coordinator, 5).state != "VERIFIED"
    # The same assigned divert confirms once the camera is nadir over the marker.
    # Prior rejected frames still count toward confirm_frames, so the first
    # nadir frame is allowed to formalize.
    result = _feed(pipe, poses, clock, 15.0, 100.4, 4, ID5, [(5, *ID5)])
    if not result.detections:
        result = _feed(pipe, poses, clock, 15.0, 100.5, 5, ID5, [(5, *ID5)])
    assert len(result.detections) == 1 and result.detections[0].marker_id == 5
