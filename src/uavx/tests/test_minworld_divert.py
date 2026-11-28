"""Replay the candidate aggregates retained by MINWORLD-02 wave 0."""
import asyncio
import json
from pathlib import Path
from types import SimpleNamespace

from uavx.config import load_mission_config
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CameraPipeline, PoseHistory, SimClockTracker
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import VerificationCoordinator
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2e_camera_pipeline import UAV, feed_pose, frame_of, pose_at, render


def test_minworld_sighting_triggers_mid_leg_divert_and_confirmation():
    fixture = json.loads((Path(__file__).parent / 'fixtures/minworld_02_candidates.json').read_text())
    event = fixture['candidates'][0]
    x, y = event['enu']
    marker, stamp = event['marker_ids'][0], event['last_s']
    cfg = load_mission_config(str(Path(__file__).resolve().parents[3] / 'config/p1_8_1km_mission.yaml'))
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    state = SimpleNamespace(local_x_m=x, local_y_m=y, relative_altitude_m=20., armed=True)
    orch.drones = {UAV: SimpleNamespace(state=state)}
    poses, clock = PoseHistory(), SimClockTracker()
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, confirm_frames=2, verify_max_alt_m=16.5)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=120, timeout_s=60)
    pipe.confirmation_gate = orch.verification.assigned_or_in_place_confirmation
    orch.verification.marker_candidate(marker, UAV, (x, y), stamp)
    feed_pose(poses, clock, pose_at(x=x, y=y, z=20, t=stamp))
    clock.observe_frame(UAV, stamp, stamp)
    orch.reporting = SimpleNamespace(clock=clock)
    orch._verification_active_paths = {}
    orch._progress_stopped = lambda: False
    commands = []
    async def dispatch(uav, op, *args):
        commands.append((op, args))
        if op == 'goto_location':
            state.relative_altitude_m = args[-1]
            if args[-1] == 15:
                for seq, t in enumerate((stamp + .1, stamp + .2), 1):
                    pose = pose_at(x=x, y=y, z=15, t=t)
                    feed_pose(poses, clock, pose)
                    pipe.process(frame_of(render(pose, [(marker, x, y)]), seq, t))
        return True
    orch._dispatch = dispatch
    outcome, attempted = asyncio.run(orch._verification_during_leg(UAV, 20., [UAV]))
    assert outcome is None and attempted
    assert [c[0] for c in commands] == ['goto_location', 'hold', 'goto_location']
    assert commands[0][1][-1] <= 16.5 and commands[-1][1][-1] == 20
    assert orch.verification.gate.events[0]['pose']['z'] <= 16.5
    assert next(iter(orch.verification.queue.tasks.values())).status == 'COMPLETED'
