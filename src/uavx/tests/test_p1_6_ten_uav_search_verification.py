"""10-UAV offline scenario: a real Phase 1.4 fleet_frame_routes search (test_p1_4_fleet_search_executor's fixture)
gives 10 real searcher positions, then the P1.6 nearest-free-searcher fix is exercised against them directly.

perception.low_alt_verification stays off in the mission config: it is refused together with
search.fleet_frame_routes (interrupted returns from a verification approach are not validated against the
fleet routes -- see SwarmOrchestrator._plan_fleet_frame_routes). That refusal is a safety gate, not a bug, and
this scenario does not lift it. Instead it builds a second, bare orchestrator from the REAL 10-vehicle route
positions the live run produced, and attaches a VerificationCoordinator to it directly -- exercising the gap
(nearest-free-searcher assignment) this phase closes without enabling the two mutually-refused switches together.
"""
import asyncio
import math
from types import SimpleNamespace

from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CameraPipeline, PoseHistory, SimClockTracker
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import VerificationCoordinator
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_p1_4_fleet_search_executor import cfg_for, make
from uavx.tests.test_phase2f_1c0_safety import safe  # noqa: F401  (fixture)
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: F401  (fixture)


def drone(xy, alt=20.0, armed=True):
    x, y = xy
    return SimpleNamespace(state=SimpleNamespace(local_x_m=x, local_y_m=y, relative_altitude_m=alt, armed=armed))


def test_ten_uav_search_assigns_verification_to_the_nearest_free_searcher(safe, tmp_path):
    orch = make(tmp_path, cfg_for(tmp_path))
    asyncio.run(orch.run(max_duration_s=600))
    assert orch._termination_reason == "SEARCH_COMPLETE"
    routes = orch.fleet_frame_routes["routes"]
    names = sorted(routes)
    assert len(names) == 10
    # one real, validated waypoint per vehicle, taken from the middle of its own flown lane
    positions = {n: routes[n][len(routes[n]) // 2] for n in names}

    bare = SwarmOrchestrator.__new__(SwarmOrchestrator)
    bare.config, bare.perception_config = orch.config, orch.config.perception
    bare.perception_config.verify_max_alt_m = 15
    bare.perception_config.verification_timeout_s = 1
    bare.short_hop = None
    bare.drones = {n: drone(positions[n]) for n in names}
    bare.reporting = SimpleNamespace(clock=SimpleNamespace(now=lambda: 0.0))
    pipe = CameraPipeline(ArUcoDetector(), PoseHistory(), SimClockTracker(), verify_max_alt_m=15)
    bare.verification = VerificationCoordinator(pipe, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    bare._verification_active_paths = {}
    bare._progress_stopped = lambda: False
    commands = []
    async def dispatch(*args):
        commands.append(args)
        return True
    bare._dispatch = dispatch

    candidate_xy = (positions[names[0]][0] + 1.0, positions[names[0]][1])
    dists = {n: math.dist(positions[n], candidate_xy) for n in names}
    nearest = min(dists, key=dists.get)
    caller = max(dists, key=dists.get)
    assert nearest != caller       # 10 distinct real lane positions: trivially true, asserted for clarity

    bare.verification.add_candidate(candidate_xy, 0.0, caller)
    outcome = asyncio.run(bare._verification_at_waypoint(caller, 20.0, names))
    assert outcome is None and not commands            # the calling/waypoint vehicle itself does nothing
    task = next(iter(bare.verification.queue.tasks.values()))
    assert task.status == "ASSIGNED" and task.uav_id == nearest != caller
