"""P1.6 repair: a verification task must go to the nearest free (non-busy, safe) searcher among ALL
free searchers, not always to whichever vehicle happens to be at its own waypoint decision point.
"""
import asyncio
from types import SimpleNamespace

from uavx.config import load_mission_config
from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CameraPipeline, PoseHistory, SimClockTracker
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import VerificationCoordinator, VerifierQueue
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase1_1_first_flight import ONE


def drone(x, y, alt=20, armed=True):
    return SimpleNamespace(state=SimpleNamespace(local_x_m=x, local_y_m=y, relative_altitude_m=alt, armed=armed))


def new_orch(min_sep=None):
    cfg = load_mission_config(ONE)
    if min_sep is not None:
        cfg.safety.min_separation_m = min_sep
    cfg.perception.verify_max_alt_m = 15
    cfg.perception.verification_timeout_s = 1
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config, orch.perception_config = cfg, cfg.perception
    orch.short_hop = None                      # flight_profile -> None -> _tick_s() falls back to 0.5s
    orch.reporting = SimpleNamespace(clock=SimpleNamespace(now=lambda: 100))
    pipe = CameraPipeline(ArUcoDetector(), PoseHistory(), SimClockTracker(), verify_max_alt_m=15)
    orch.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    orch._progress_stopped = lambda: False
    orch._verification_active_paths = {}
    commands = []
    async def dispatch(*args):
        commands.append(args)
        return True
    orch._dispatch = dispatch
    return orch, commands


# ---------------------------------------------------------------------------------- VerifierQueue.assign
def test_assign_skips_a_nearer_busy_or_unsafe_searcher_for_the_nearest_safe_free_one():
    tracker = CandidateTracker(merge_radius_m=1, min_observations=1)
    q = VerifierQueue(5)
    first = tracker.add((0, 0), 1, 'x')
    q.enqueue(first, 1)
    busy = q.assign(tracker.items, {'near': (1, 0, 10)}, 1)[0]
    assert busy.uav_id == 'near' and busy.status == 'ASSIGNED'           # 'near' is now busy

    second = tracker.add((100, 0), 1, 'y')
    q.enqueue(second, 1)
    is_safe = lambda uid, c: uid != 'mid'                                # 'mid' is reported unsafe
    assigned = q.assign(tracker.items, {'near': (1, 0, 10), 'mid': (99, 0, 10), 'far': (50, 0, 10)}, 2,
                        is_safe=is_safe)
    assert [t.uav_id for t in assigned] == ['far']                       # nearer busy AND nearer unsafe both skipped


def test_assign_still_assigns_the_nearest_when_every_free_searcher_is_unsafe():
    """No safe free searcher exists -> assign() picks the nearest anyway (legacy single-candidate behaviour,
    unchanged for backward compatibility); the caller fails closed by abandoning it without ever dispatching
    (see test_phase1_6_mission_verification.py::test_unsafe_traffic_prevents_approach for that orchestrator-level
    fail-closed guarantee)."""
    tracker = CandidateTracker(merge_radius_m=1, min_observations=1)
    q = VerifierQueue(5)
    c = tracker.add((0, 0), 1, 'x')
    q.enqueue(c, 1)
    assigned = q.assign(tracker.items, {'a': (1, 0, 10), 'b': (2, 0, 10)}, 1, is_safe=lambda uid, cand: False)
    assert [t.uav_id for t in assigned] == ['a']


# ---------------------------------------------------------------------------------- orchestrator wiring
def test_nearest_free_searcher_is_chosen_not_the_waypoint_vehicle():
    orch, commands = new_orch()
    orch.drones = {'a': drone(0, 0), 'b': drone(90, 50), 'c': drone(200, 200)}
    orch.verification.add_candidate((100, 0), 100, 'a')
    assert asyncio.run(orch._verification_at_waypoint('a', 20, ['a', 'b', 'c'])) is None
    assert not commands                                   # 'a' is the waypoint vehicle but does nothing
    task = next(iter(orch.verification.queue.tasks.values()))
    assert task.status == 'ASSIGNED' and task.uav_id == 'b'


def test_busy_searcher_is_skipped_at_the_orchestrator_level():
    orch, commands = new_orch()
    orch.drones = {'a': drone(0, 0), 'b': drone(1, 0), 'c': drone(500, 500), 'e': drone(990, 0)}
    orch.verification.add_candidate((0, 100), 100, 'a')             # unrelated candidate already claimed by 'b'
    busy_task = next(iter(orch.verification.queue.tasks.values()))
    busy_task.status, busy_task.uav_id, busy_task.assigned_s = 'ASSIGNED', 'b', 100
    orch.verification.add_candidate((1000, 0), 100.1, 'a')          # a second, distinct candidate near 'b' too
    assert asyncio.run(orch._verification_at_waypoint('a', 20, ['a', 'b', 'c', 'e'])) is None
    assert not commands
    tasks = list(orch.verification.queue.tasks.values())
    assert len(tasks) == 2
    new_task = next(t for t in tasks if t is not busy_task)
    assert new_task.status == 'ASSIGNED' and new_task.uav_id == 'e'     # nearer-but-busy 'b' skipped


def test_configured_min_separation_m_controls_which_free_searcher_is_safe():
    def pick(min_sep):
        orch, _ = new_orch(min_sep=min_sep)
        # candidate (100,0); 'b' (nearer, 24 m) approaches along x=100 from the south, passing within 7 m of
        # traffic 'x'; 'd' (farther, 250 m) approaches from the north, clamped to the candidate itself and so
        # never closer than ~13.9 m to 'x'. A min_separation_m between 7 and 13.9 flips which one is safe.
        orch.drones = {'b': drone(100, -24), 'd': drone(100, 250), 'x': drone(107, -12)}
        orch.verification.add_candidate((100, 0), 100, 'b')
        asyncio.run(orch._verification_at_waypoint('b', 20, ['b', 'd']))
        return next(iter(orch.verification.queue.tasks.values())).uav_id

    assert pick(5.0) == 'b'      # both clear of 'x' (7 m and ~13.9 m); nearer 'b' wins
    assert pick(10.5) == 'd'     # 'b' now violates the configured min_separation_m against 'x'; 'd' wins instead
