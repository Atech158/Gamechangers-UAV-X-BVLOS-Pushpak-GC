import asyncio
import time
from types import SimpleNamespace

from uavx.config import load_mission_config
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CameraPipeline, PoseHistory, SimClockTracker
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import VerificationCoordinator
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase1_1_first_flight import ONE
from uavx.tests.test_phase2e_camera_pipeline import UAV, feed_pose, frame_of, pose_at, render


def test_confirmation_gate_only_calls_sighting_after_confirmation():
    poses, clock = PoseHistory(), SimClockTracker()
    sightings = []
    pipeline = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=15,
                              on_sighting=lambda *args: sightings.append(args))
    coordinator = VerificationCoordinator(pipeline, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    for seq, (z, t) in enumerate(((20, 100), (10, 100.1), (10, 100.2)), 1):
        pose = pose_at(z=z, t=t)
        feed_pose(poses, clock, pose)
        result = pipeline.process(frame_of(render(pose, [(4, pose.x, pose.y)]), seq, t))
        assert len(sightings) == (1 if seq == 3 else 0)
    assert sightings[0][0] == 4
    assert sightings[0][3] == result.detections[0].detected_at.seconds
    assert coordinator.gate.events[0]['pose']['z'] == 10


def test_unsafe_traffic_prevents_approach():
    cfg = load_mission_config(ONE)
    cfg.safety.min_separation_m = 30
    cfg.perception.verify_max_alt_m = 15
    cfg.perception.verification_timeout_s = 1
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    def drone(x, y):
        return SimpleNamespace(state=SimpleNamespace(local_x_m=x, local_y_m=y, relative_altitude_m=20, armed=True))
    orch.drones = {'a': drone(0, 0), 'b': drone(10, 20)}
    orch.reporting = SimpleNamespace(clock=SimpleNamespace(now=lambda: 100))
    pipe = CameraPipeline(ArUcoDetector(), PoseHistory(), SimClockTracker(), verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    orch.verification.add_candidate((10, 0), 100, 'a')
    orch._progress_stopped = lambda: False
    commands = []
    async def dispatch(*args):
        commands.append(args)
        return True
    orch._dispatch = dispatch
    assert asyncio.run(orch._verification_at_waypoint('a', 20)) is None
    assert not commands
    assert next(iter(orch.verification.queue.tasks.values())).status == 'ABANDONED'


def test_switch_defaults_off():
    assert not load_mission_config(ONE).perception.low_alt_verification


def test_traffic_entering_path_aborts_and_holds():
    cfg = load_mission_config(ONE)
    cfg.safety.min_separation_m = 30
    cfg.perception.verify_max_alt_m = 15
    cfg.perception.verification_timeout_s = 1
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    def drone(x, y):
        return SimpleNamespace(state=SimpleNamespace(local_x_m=x, local_y_m=y, relative_altitude_m=20, armed=True))
    orch.drones = {'a': drone(0, 0), 'b': drone(100, 100)}
    orch.reporting = SimpleNamespace(clock=SimpleNamespace(now=lambda: 100))
    pipe = CameraPipeline(ArUcoDetector(), PoseHistory(), SimClockTracker(), verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    orch.verification.add_candidate((10, 0), 100, 'a')
    orch._verification_active_paths = {}
    orch._progress_stopped = lambda: False
    commands, stops = [], []
    async def dispatch(uav, op, *args):
        commands.append(op)
        if op == 'goto_location':
            orch.drones['b'].state.local_x_m, orch.drones['b'].state.local_y_m = 10, 25
        return True
    orch._dispatch = dispatch
    orch._request_stop = lambda *args: stops.append(args)
    assert asyncio.run(orch._verification_at_waypoint('a', 20)) == 'VERIFICATION_UNSAFE'
    assert commands == ['goto_location', 'hold']
    assert stops and not orch._verification_active_paths
    assert next(iter(orch.verification.queue.tasks.values())).status == 'ABANDONED'


def test_waypoint_approach_confirms_and_returns_to_search():
    cfg = load_mission_config(ONE)
    cfg.perception.verify_max_alt_m = 15
    cfg.perception.verification_timeout_s = 1
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    pose = pose_at(z=20, t=100)
    state = SimpleNamespace(local_x_m=pose.x, local_y_m=pose.y, relative_altitude_m=20, armed=True)
    orch.drones = {UAV: SimpleNamespace(state=state)}
    poses, clock = PoseHistory(), SimClockTracker()
    sightings = []
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=15,
                          on_sighting=lambda *args: sightings.append(args))
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    feed_pose(poses, clock, pose)
    pipe.process(frame_of(render(pose, [(4, pose.x, pose.y)]), 1, 100))
    orch.reporting = SimpleNamespace(clock=clock)
    orch._verification_active_paths = {}
    orch._progress_stopped = lambda: False
    commands = []
    async def dispatch(uav, op, *args):
        commands.append(op)
        if op == 'goto_location':
            altitude = args[-1]
            state.relative_altitude_m = altitude
            if altitude == 15:
                for seq, stamp in ((2, 100.1), (3, 100.2)):
                    p = pose_at(z=altitude, t=stamp)
                    feed_pose(poses, clock, p)
                    pipe.process(frame_of(render(p, [(4, p.x, p.y)]), seq, stamp))
        return True
    orch._dispatch = dispatch
    assert asyncio.run(orch._verification_at_waypoint(UAV, 20)) is None
    assert commands == ['goto_location', 'hold', 'goto_location']
    assert state.relative_altitude_m == 20 and len(sightings) == 1
    assert orch.verification.gate.events[0]['marker_id'] == 4
    assert next(iter(orch.verification.queue.tasks.values())).status == 'COMPLETED'


def test_drain_confirms_a_still_queued_candidate_before_recovery():
    """Phase 1.7 fix: a candidate that is still QUEUED when the last search lane is flown (no free searcher had
    reached a waypoint since it was discovered) must not be left for RTH to abandon; the post-sweep drain gives
    the now-idle searcher a chance to divert, exactly as a mid-sweep waypoint would have."""
    cfg = load_mission_config(ONE)
    cfg.perception.verify_max_alt_m = 15
    cfg.perception.verification_timeout_s = 1
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    pose = pose_at(z=20, t=100)
    state = SimpleNamespace(local_x_m=pose.x, local_y_m=pose.y, relative_altitude_m=20, armed=True)
    orch.drones = {UAV: SimpleNamespace(state=state)}
    poses, clock = PoseHistory(), SimClockTracker()
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    orch.reporting = SimpleNamespace(clock=clock)
    orch._verification_active_paths = {}
    orch._progress_stopped = lambda: False
    feed_pose(poses, clock, pose)
    pipe.process(frame_of(render(pose, []), 1, 100))        # establishes the clock offset; no marker in view
    # Discovered as a high-altitude candidate during the sweep (no sighting fed yet): QUEUED, never ASSIGNED,
    # because the only searcher never reached a waypoint check after it appeared.
    orch.verification.add_candidate((pose.x, pose.y), 100, UAV, marker_id=4)
    assert next(iter(orch.verification.queue.tasks.values())).status == 'QUEUED'
    commands = []
    async def dispatch(uav, op, *args):
        commands.append(op)
        if op == 'goto_location':
            altitude = args[-1]
            state.relative_altitude_m = altitude
            if altitude == 15:
                for seq, stamp in ((1, 100.1), (2, 100.2)):
                    p = pose_at(z=altitude, t=stamp)
                    feed_pose(poses, clock, p)
                    pipe.process(frame_of(render(p, [(4, p.x, p.y)]), seq, stamp))
        return True
    orch._dispatch = dispatch
    rounds = asyncio.run(orch._drain_pending_verifications([UAV], {UAV: 20}))
    assert rounds >= 1
    assert commands == ['goto_location', 'hold', 'goto_location']
    assert state.relative_altitude_m == 20
    assert next(iter(orch.verification.queue.tasks.values())).status == 'COMPLETED'


def test_confirmation_ceiling_is_strict_so_the_divert_must_have_margin():
    """MULTIHOP-04: pose.z <= verify_max_alt_m is a strict ceiling. A divert that sits exactly on the ceiling
    (the old min(verify_max_alt_m, search_alt) target) never formalizes under a few cm of altitude-hold noise
    (measured: 16.51-16.56 m against a 16.5 m ceiling, 57 wall-s, never confirmed). This is why
    verify_divert_alt_m must sit below the ceiling with real margin, not on it."""
    poses, clock = PoseHistory(), SimClockTracker()
    sightings = []
    pipeline = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=16.5,
                              on_sighting=lambda *args: sightings.append(args))
    VerificationCoordinator(pipeline, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    for seq, (z, t) in enumerate(((16.51, 100), (16.51, 100.1), (16.51, 100.2)), 1):
        pose = pose_at(z=z, t=t)
        feed_pose(poses, clock, pose)
        pipeline.process(frame_of(render(pose, [(4, pose.x, pose.y)]), seq, t))
    assert not sightings                          # 3 cm over the ceiling, 3 frames: still never formalized
    assert pipeline.high_altitude_sightings == 3
    for seq, (z, t) in enumerate(((15.0, 100.3), (15.0, 100.4)), 4):
        pose = pose_at(z=z, t=t)
        feed_pose(poses, clock, pose)
        pipeline.process(frame_of(render(pose, [(4, pose.x, pose.y)]), seq, t))
    assert sightings                              # the same marker formalizes once genuinely below the ceiling


def test_divert_altitude_is_comfortably_below_the_confirmation_ceiling():
    """MULTIHOP-04: the divert target must not be min(verify_max_alt_m, search_alt) - that sits exactly on the
    confirmation ceiling. With verify_divert_alt_m configured, the goto must use it (and still land strictly
    under verify_max_alt_m), not the ceiling itself."""
    cfg = load_mission_config(ONE)
    cfg.perception.verify_max_alt_m = 16.5
    cfg.perception.verify_divert_alt_m = 15.0
    cfg.perception.verification_timeout_s = 1
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    pose = pose_at(z=20, t=100)
    state = SimpleNamespace(local_x_m=pose.x, local_y_m=pose.y, relative_altitude_m=20, armed=True)
    orch.drones = {UAV: SimpleNamespace(state=state)}
    poses, clock = PoseHistory(), SimClockTracker()
    sightings = []
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=16.5,
                          on_sighting=lambda *args: sightings.append(args))
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    feed_pose(poses, clock, pose)
    pipe.process(frame_of(render(pose, [(4, pose.x, pose.y)]), 1, 100))
    orch.reporting = SimpleNamespace(clock=clock)
    orch._verification_active_paths = {}
    orch._progress_stopped = lambda: False
    altitudes = []
    async def dispatch(uav, op, *args):
        if op == 'goto_location':
            altitude = args[-1]
            altitudes.append(altitude)
            state.relative_altitude_m = altitude
            if altitude == 15.0:
                for seq, stamp in ((2, 100.1), (3, 100.2)):
                    p = pose_at(z=altitude, t=stamp)
                    feed_pose(poses, clock, p)
                    pipe.process(frame_of(render(p, [(4, p.x, p.y)]), seq, stamp))
        return True
    orch._dispatch = dispatch
    assert asyncio.run(orch._verification_at_waypoint(UAV, 20)) is None
    assert altitudes[0] == 15.0
    assert altitudes[0] < cfg.perception.verify_max_alt_m
    assert next(iter(orch.verification.queue.tasks.values())).status == 'COMPLETED'


def test_verification_timeout_is_bounded_by_sim_time_not_wall_time():
    """MULTIHOP-04: each divert attempt must be bounded in MISSION/SIM seconds, not time.monotonic(). At the
    measured RTF 5.538 a 60 wall-s bound let one stuck attempt burn ~332 sim-s of battery. Proof: a burst of
    camera frames (as camera_pipeline_enabled streams continuously in flight) can jump the sim clock straight
    past the deadline while almost no real wall time elapses, and the attempt must still abandon - a
    time.monotonic() deadline would not have noticed and would have kept waiting."""
    cfg = load_mission_config(ONE)
    cfg.perception.verify_max_alt_m = 15
    cfg.perception.verification_timeout_s = 5
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    pose = pose_at(z=20, t=100)
    state = SimpleNamespace(local_x_m=pose.x, local_y_m=pose.y, relative_altitude_m=20, armed=True)
    orch.drones = {UAV: SimpleNamespace(state=state)}
    poses, clock = PoseHistory(), SimClockTracker()
    pipe = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    feed_pose(poses, clock, pose)
    pipe.process(frame_of(render(pose, []), 1, 100))      # establishes the clock; no marker in view
    orch.verification.add_candidate((pose.x, pose.y), 100, UAV, marker_id=4)
    orch.reporting = SimpleNamespace(clock=clock)
    orch._verification_active_paths = {}
    orch._progress_stopped = lambda: False
    async def dispatch(uav, op, *args):
        if op == 'goto_location':
            # a far-future frame streams in during the divert; the marker never confirms (as against the
            # spurious ID-6 clusters in MULTIHOP-04), only the sim clock jumps
            far = pose_at(z=15, t=1000)
            feed_pose(poses, clock, far)
            pipe.process(frame_of(render(far, []), 2, 1000))
        return True
    orch._dispatch = dispatch
    started = time.monotonic()
    result = asyncio.run(orch._verification_at_waypoint(UAV, 20))
    elapsed_wall_s = time.monotonic() - started
    assert result is None
    assert next(iter(orch.verification.queue.tasks.values())).status == 'ABANDONED'
    assert elapsed_wall_s < 1.0    # the sim clock decided the deadline, not real elapsed time


def test_drain_is_a_no_op_without_pending_work_or_a_free_searcher():
    cfg = load_mission_config(ONE)
    cfg.perception.verify_max_alt_m = 15
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    pipe = CameraPipeline(ArUcoDetector(), PoseHistory(), SimClockTracker(), verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    orch.drones, orch._progress_stopped = {}, lambda: False
    assert asyncio.run(orch._drain_pending_verifications([], {})) == 0            # no idle searcher at all
    orch.verification.add_candidate((0, 0), 100, 'a', marker_id=4)
    assert asyncio.run(orch._drain_pending_verifications([], {})) == 0            # a pending task, still no searcher
    orch._progress_stopped = lambda: True
    assert asyncio.run(orch._drain_pending_verifications(['a'], {'a': 20})) == 0  # already stopped: never attempts
