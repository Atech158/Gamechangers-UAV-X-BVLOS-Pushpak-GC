import math
from types import SimpleNamespace

from uavx.flight.fleet_search_plan import make_search_routes
from uavx.flight.staged_geometry import _point_segment
from uavx.swarm_orchestrator import SwarmOrchestrator


def test_station_clearance_is_segment_distance():
    assert _point_segment((-513, 0, 15), (-560, 11, 15), (-340, 11, 15)) == 11


def test_predictive_fallback_retains_lanes():
    pads = {str(i): (-606., (i - 3.5) * 107) for i in range(8)}
    lanes, _ = make_search_routes((-560, -340, -30, 30), pads, 15, math.radians(70),
                                   math.radians(55), .2, 20, 1, allow_predictive_fallback=True)
    assert all(lanes.values())
    assert all(-560 <= p[0] <= -340 and -30 <= p[1] <= 30
               for segments in lanes.values() for segment in segments for p in segment)


def test_search_phase_not_recovery_queue():
    o = SwarmOrchestrator.__new__(SwarmOrchestrator)
    o.drones = {'a': SimpleNamespace(state=SimpleNamespace(armed=True, relative_altitude_m=15))}
    o.vehicle_outcomes = {}
    o._mission_phase = 'SEARCH'
    o.safety_timeline = {'recovery_started_epoch_s': None}
    o.fleet_frame_routes = None
    assert o._vehicle_phase('a') == 'SEARCH'


def test_official_ten_vehicle_plan_has_eight_lane_assignments(tmp_path):
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    orch = make_plan('config/p1_10_ten_uav_1km.yaml', 10, tmp_path)
    assert not orch._run_fleet_preflight()
    plan = orch.fleet_frame_routes
    assert len(plan['relay_plan'].searchers) == 8
    for station in plan['relay_plan'].stations:
        for name in plan['relay_plan'].searchers:
            for a, b in plan['lanes'][name]:
                assert _point_segment(station.position, (*a, 15), (*b, 15)) >= 22 - 1e-6
    for name in plan['relay_plan'].searchers:
        assert plan['lanes'][name]
        assert all(-560 <= p[0] <= -340 and -30 <= p[1] <= 30
                   for segment in plan['lanes'][name] for p in segment)
