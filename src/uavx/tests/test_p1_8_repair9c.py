import asyncio
import json
import logging
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
from uavx.config import load_mission_config
from uavx.mission_campaign import CampaignConfig, CampaignState, CampaignVehicle, WaveRequest, apply_wave, wave_result_from_summary
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CameraPipeline, PoseHistory, SimClockTracker
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import VerificationCoordinator
from uavx.swarm_orchestrator import SwarmOrchestrator, _verification_reserve_ok
from uavx.tests.test_phase1_6_verification import pose_at, feed_pose, frame_of, render, UAV


def test_mw08_carried_transit(monkeypatch, caplog):
    root = Path('/home/azureuser/grokbot_runs/pipeline/logs/p18_minworld_08/mission')
    if not root.exists():
        pytest.skip('MW08 replay summaries unavailable')
    state = CampaignState({UAV: CampaignVehicle(UAV, 1)})
    for i in (0, 1):
        summary = json.loads((root / f'wave_{i}/flight_summary.json').read_text())
        apply_wave(CampaignConfig(), state, WaveRequest(i, [UAV], [], 0), wave_result_from_summary(summary, [UAV]))
    assert 9 in state.unverified_candidates
    cfg = load_mission_config('config/p1_8_1km_mission.yaml')
    poses, clock = PoseHistory(), SimClockTracker()
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, confirm_frames=2, verify_max_alt_m=15)
    coord = VerificationCoordinator(pipe, CandidateTracker(), distance_m=cfg.perception.verification_association_m,
                                    max_age_s=cfg.perception.verification_candidate_max_age_s, timeout_s=60)
    pipe.confirmation_gate = coord.assigned_or_in_place_confirmation
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    orch.search_sweep = SimpleNamespace(cruise_mps=5.)
    vehicle = SimpleNamespace(local_x_m=-606., local_y_m=-16., relative_altitude_m=20., armed=True)
    orch.drones = {UAV: SimpleNamespace(state=vehicle)}
    now = [0.]
    orch.reporting = SimpleNamespace(clock=SimpleNamespace(now=lambda: now[0]))
    orch.verification = coord
    orch.unverified_candidates_input = list(state.unverified_candidates.values())
    orch.known_reported_marker_ids = []
    orch._progress_stopped = lambda: False
    orch._positions_fresh = lambda ids: {u: True for u in ids}
    orch._verification_path = lambda *args: True
    orch._reserve_airspace = lambda *args, **kwargs: True
    orch._verification_budget_ok = lambda timeout=60: True
    orch._tick_s = lambda: 0.01
    async def dispatch(*args):
        if args[1] == 'goto_location' and now[0] >= 80:
            vehicle.relative_altitude_m = 20.
        return True
    orch._dispatch = dispatch
    async def advance(_):
        now[0] += 1
        if now[0] == 79:
            vehicle.local_x_m, vehicle.local_y_m, vehicle.relative_altitude_m = state.unverified_candidates[9]['enu'][0], state.unverified_candidates[9]['enu'][1], 15.
        if now[0] in (80, 81):
            pose = pose_at(z=15, x=vehicle.local_x_m, y=vehicle.local_y_m, t=now[0])
            feed_pose(poses, clock, pose)
            pipe.process(frame_of(render(pose, [(9, pose.x, pose.y)]), int(now[0]), now[0]))
    monkeypatch.setattr(asyncio, 'sleep', advance)
    with caplog.at_level(logging.INFO):
        asyncio.run(orch._verification_at_waypoint(UAV, 20, [UAV]))
    task = next(t for t in coord.queue.tasks.values() if 9 in next(c for c in coord.tracker.items if c.candidate_id == t.candidate_id).marker_ids)
    assert task.status == 'COMPLETED'
    assert 159 < task.timeout_s < 162
    assert 'eta_sim_s=' in caplog.text and 'path_length_m=' in caplog.text and 'arrival sim_s=' in caplog.text and 'remaining_m=' in caplog.text


def test_queue_timeout_and_reserve():
    from uavx.perception.verification import VerifierQueue
    c = SimpleNamespace(candidate_id='c', state='CANDIDATE', enu=(0, 0))
    q = VerifierQueue(60)
    t = q.enqueue(c, 0)
    q.assign([c], {'a': (0, 0, 20)}, 0)
    t.timeout_s = 60
    q.expire(59.9)
    assert t.status == 'ASSIGNED'
    q.expire(60)
    assert t.status == 'ABANDONED'
    assert _verification_reserve_ok(400, 600, [100], 20, 0, 60, 0)
    assert not _verification_reserve_ok(400, 600, [100], 20, 0, 160, 0)
