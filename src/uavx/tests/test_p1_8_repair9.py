import asyncio
import logging
from types import SimpleNamespace

from uavx.config import load_mission_config
from uavx.mission_campaign import (CampaignConfig, CampaignState, CampaignVehicle, WaveRequest,
                                   apply_wave, wave_result_from_summary)
from uavx.perception.camera_pipeline import CameraPipeline, PoseHistory, SimClockTracker
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import VerificationCoordinator
from uavx.swarm_orchestrator import SwarmOrchestrator


def test_refusal_cooldown_and_max(caplog):
    cfg = load_mission_config('config/p1_8_1km_mission.yaml')
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    state = SimpleNamespace(local_x_m=-445.8, local_y_m=-360., relative_altitude_m=20., armed=True)
    orch.drones = {'a': SimpleNamespace(state=state)}
    now = [100.]
    orch.reporting = SimpleNamespace(clock=SimpleNamespace(now=lambda: now[0]))
    pipe = CameraPipeline(ArUcoDetector(), PoseHistory(), SimClockTracker(), verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=60, timeout_s=60)
    c = orch.verification.add_candidate((-439., -365.), 100, 'a', marker_id=9)
    orch._progress_stopped = lambda: False
    orch._verification_path = lambda *a: None
    orch._verification_path_reason = 'stale position: relay'
    with caplog.at_level(logging.INFO):
        for i in range(5):
            asyncio.run(orch._verification_at_waypoint('a', 20))
            task = orch.verification.queue.tasks[c.candidate_id]
            assert task.refusal_count == i + 1
            if i < 4:
                assert task.status == 'QUEUED'
                asyncio.run(orch._verification_at_waypoint('a', 20))
                assert task.refusal_count == i + 1
                now[0] += 3
    assert task.status == 'ABANDONED'
    assert 'REFUSED_PATH reason=stale position: relay' in caplog.text
    assert 'ABANDONED reason=REFUSED_MAX' in caplog.text


def test_runtime_candidate_carried_from_summary():
    summary = {'fleet_diagnostics': {'safety_timeline': {'recovery_status': 'CONFIRMED_LANDED_DISARMED'}},
               'detection_to_gcs': {'candidates': {'items': [
                   {'state': 'CANDIDATE', 'marker_ids': [9], 'enu': [-439, -365]}]}}}
    result = wave_result_from_summary(summary, ['a'])
    state = CampaignState({'a': CampaignVehicle('a', 1)})
    apply_wave(CampaignConfig(), state, WaveRequest(0, ['a'], [], 0), result)
    assert state.unverified_candidates[9] == {'marker_id': 9, 'enu': [-439., -365.]}


def test_seed_after_long_transit_requires_real_legal_detection():
    from uavx.tests.test_phase1_6_verification import pose_at, feed_pose, frame_of, render, UAV
    cfg = load_mission_config('config/p1_8_1km_mission.yaml')
    poses, clock = PoseHistory(), SimClockTracker()
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, confirm_frames=2,
                          verify_max_alt_m=cfg.perception.verify_max_alt_m)
    coord = VerificationCoordinator(pipe, CandidateTracker(), distance_m=cfg.perception.verification_association_m,
                                    max_age_s=cfg.perception.verification_candidate_max_age_s,
                                    timeout_s=cfg.perception.verification_timeout_s)
    pipe.confirmation_gate = coord.assigned_or_in_place_confirmation
    candidate = coord.add_candidate((-300, 0), 100, UAV, marker_id=9, priority=100)
    task = coord.queue.tasks[candidate.candidate_id]
    task.status, task.uav_id, task.assigned_s = 'ASSIGNED', UAV, 100
    assert candidate.state != 'VERIFIED'
    for seq, t in enumerate((221., 221.1), 1):
        pose = pose_at(z=10, x=-300, y=0, t=t)
        feed_pose(poses, clock, pose)
        result = pipe.process(frame_of(render(pose, [(9, pose.x, pose.y)]), seq, t))
    assert len(result.detections) == 1
    assert task.status == 'COMPLETED'


def test_seed_skips_delivered_and_drain_bounds(caplog):
    cfg = load_mission_config('config/p1_8_1km_mission.yaml')
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.perception_config = cfg.perception
    orch.reporting = SimpleNamespace(clock=SimpleNamespace(now=lambda: 100.))
    pipe = CameraPipeline(ArUcoDetector(), PoseHistory(), SimClockTracker(), verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=120, timeout_s=60)
    orch.known_reported_marker_ids = [4]
    orch.unverified_candidates_input = [{'marker_id': 4, 'enu': [0, 0]}, {'marker_id': 9, 'enu': [1, 1]}]
    orch._seed_verification_candidates('a')
    assert [c.marker_ids for c in orch.verification.tracker.items] == [[9]]
    orch._progress_stopped = lambda: False
    orch._verification_budget_ok = lambda: False
    with caplog.at_level(logging.INFO):
        assert asyncio.run(orch._drain_pending_verifications(['a'], {'a': 20})) == 0
    assert 'drain skipped reason=reserve gate' in caplog.text
    orch._verification_budget_ok = lambda: True
    async def no_progress(*args):
        pass
    orch._verification_at_waypoint = no_progress
    assert asyncio.run(orch._drain_pending_verifications(['a'], {'a': 20})) == 15


def test_drain_stops_starting_attempts_at_sim_time_bound():
    cfg = load_mission_config('config/p1_8_1km_mission.yaml')
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.perception_config = cfg.perception
    now = [100.]
    orch.reporting = SimpleNamespace(clock=SimpleNamespace(now=lambda: now[0]))
    pipe = CameraPipeline(ArUcoDetector(), PoseHistory(), SimClockTracker(), verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=120, timeout_s=60)
    orch.verification.add_candidate((0, 0), 100, 'a', marker_id=9)
    orch._progress_stopped = lambda: False
    orch._verification_budget_ok = lambda: True
    calls = []
    async def advance(u, *args):
        calls.append(u)
        now[0] += 120
    orch._verification_at_waypoint = advance
    assert asyncio.run(orch._drain_pending_verifications(['a', 'b'], {'a': 20, 'b': 20})) == 1
    assert calls == ['a']
