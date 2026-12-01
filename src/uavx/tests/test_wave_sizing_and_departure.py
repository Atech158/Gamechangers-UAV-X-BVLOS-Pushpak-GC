import asyncio
import logging
from types import SimpleNamespace as NS

from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.flight.fanout_launch import candidates
from uavx.flight.fanout_recovery import _segment_distance


def _run_sizing(monkeypatch, caplog, fixed):
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    fleet = [NS(name=str(i), sysid=i, pad=(i * 30, 0)) for i in range(5)]
    orch.fleet_identities = fleet
    orch.parked_identities = []
    orch._wave_ids = None
    orch.search_sweep = NS(endurance_sim_s=1200, landing_reserve_sim_s=60,
                           takeoff_allowance_sim_s=30, endurance_reserve_fraction=.25)
    orch.fleet_safety_cfg = NS(recovery_cycle_sim_s=130)
    orch.config = NS(safety=NS(battery=NS(uav_max_flight_time_s=1200, critical_rth_percent=20)))
    orch.safety_timeline = {}
    orch._active_vehicle_ids = lambda: [v.name for v in fleet]
    def preflight():
        from uavx.flight.fanout_launch import recovery_queue_wait_s
        names = sorted(orch._wave_ids)
        waits = recovery_queue_wait_s(names, 130, 2)
        orch.safety_timeline['departure_budget'] = {
            n: {'search_budget_s': 840 - fixed - waits[n], 'recovery_queue_s': waits[n]} for n in names}
        if any(b['search_budget_s'] <= 0 for b in orch.safety_timeline['departure_budget'].values()):
            logging.getLogger('test').warning('PREDICTED negative budget; continuing')
    orch._run_fleet_preflight = preflight
    async def takeoff(ids):
        raise RuntimeError('launch reached')
    orch.takeoff_fleet = takeoff
    try:
        asyncio.run(orch._run_search_waves())
    except RuntimeError as exc:
        assert str(exc) == 'launch reached'
    return orch.safety_timeline['search_waves'][0]['vehicles']


def test_wave_size_shrinks_to_search_floor(monkeypatch, caplog):
    with caplog.at_level(logging.INFO):
        assert len(_run_sizing(monkeypatch, caplog, 650)) == 4
    assert 'K=4' in caplog.text and '130.0 s' in caplog.text


def test_negative_single_vehicle_is_warning_only(monkeypatch, caplog):
    assert len(_run_sizing(monkeypatch, caplog, 900)) == 1
    assert 'PREDICTED' in caplog.text


def test_candidates_start_with_vertical_climb():
    path = candidates('a', 'search', (0, 0, 0), (100, 0, 30), speed_mps=5)[0]
    assert path.points[0].position == (0, 0, 0)
    assert path.points[1].position == (0, 0, 30)


def test_dogleg_clears_recovered_aircraft():
    from uavx.flight.fanout_launch import plan_fanout_launch
    from uavx.flight.staged_departure import StoppingBudget
    from uavx.flight.fleet_safety import VehicleIdentity
    # Exercise the real planner with a ground obstacle below a low transit path.
    v = VehicleIdentity('a', 1, (0, 0))
    fence = NS(min_x_m=-200, max_x_m=200, min_y_m=-200, max_y_m=200)
    budget = StoppingBudget(5, 0, 0, 0, 0)
    plan = plan_fanout_launch([v], {'a': 'search'}, {'a': (100, 0, 10)}, speed_mps=5,
        fence=fence, min_alt_m=0, max_alt_m=39, r_safe_m=20, position_error_m=1,
        budget=budget, telemetry_age_s=0, hold_drift_m=0, recovered_pads=[(50, 0)])
    points = plan.schedule['a'].trajectory.points
    assert len(points) >= 4
    assert all(_segment_distance(a.position, b.position, (50, 0, 0), (50, 0, 0)) >= 21
               for a, b in zip(points, points[1:]))
