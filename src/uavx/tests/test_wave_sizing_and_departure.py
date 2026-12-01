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
    async def wait_prearm_link():
        pass
    orch._wait_prearm_link = wait_prearm_link
    orch._progress_stopped = lambda: False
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


def test_real_departure_queue_and_negative_search_budget():
    from uavx.tests.test_fanout_launch import _f10_orchestrator
    from uavx.flight.fanout_launch import recovery_queue_wait_s
    from uavx.flight.fanout_recovery import plan_recovery_wave
    from uavx.swarm_orchestrator import _landing_wave_size
    orch = _f10_orchestrator()
    orch.config.safety.battery.uav_max_flight_time_s = 100
    orch._run_fleet_preflight()
    active = orch.fleet_identities
    order = [v.name for v in sorted(active, key=lambda v: (orch.altitude_plan.altitudes[v.name], v.sysid))]
    pads = sorted({tuple(v.pad) for v in active})
    count = min(2, max(1, len(plan_recovery_wave([(v.name, tuple(v.pad)) for v in active], pads,
                            separation_m=max(30.0, orch.config.safety.min_separation_m)))))
    cfg = orch.fleet_safety_cfg
    clear = orch.config.safety.min_separation_m + 2 * cfg.position_error_m + cfg.hold_drift_m
    waits = recovery_queue_wait_s(order, cfg.recovery_cycle_sim_s, _landing_wave_size(pads, clear, count))
    budgets = orch.safety_timeline['departure_budget']
    assert all(budgets[n]['recovery_queue_s'] == waits[n] for n in order)
    assert all(b['search_budget_s'] < 0 and b['planned_search_s'] == 0 for b in budgets.values())


def test_real_m001_forest_wave_model_matches_positive_departure_budget(tmp_path):
    import copy
    import pytest
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    source = open('config/uavsim_10uav_m001.yaml').read()
    config = tmp_path / 'm001_forest.yaml'
    config.write_text(source.replace('extent: [-560.0, -340.0, -30.0, 30.0]',
                                     'extent: [-500.0, 500.0, -500.0, 500.0]'))
    orch = make_plan(str(config), 10, tmp_path)
    ready = False
    for identity in orch.fleet_identities:
        drone = orch.drones[identity.name]
        drone.state.local_x_m, drone.state.local_y_m = identity.pad
        drone.state.relative_altitude_m = 0.0
        drone.rx_age_s = lambda kind: .01 if ready else None
    recorded = {}
    original = orch._run_fleet_preflight
    def preflight():
        assert ready, 'wave sizing started before fleet telemetry arrived'
        result = original()
        key = frozenset(orch._wave_ids or [])
        recorded[key] = copy.deepcopy(orch.safety_timeline['departure_budget'])
        return result
    orch._run_fleet_preflight = preflight
    async def takeoff(ids):
        key = frozenset(ids)
        sized = recorded[key]
        original()
        live = orch.safety_timeline['departure_budget']
        assert all(sized[n]['recovery_queue_s'] == live[n]['recovery_queue_s'] for n in ids)
        assert all(live[n]['search_budget_s'] >= 60 and live[n]['planned_search_s'] >= 60 for n in ids)
        raise RuntimeError('preflight checked')
    orch.takeoff_fleet = takeoff
    async def run_after_telemetry_arrives():
        nonlocal ready
        async def refresh():
            nonlocal ready
            await asyncio.sleep(.01)
            ready = True
        task = asyncio.create_task(refresh())
        try:
            await orch._run_search_waves()
        finally:
            await task
    with pytest.raises(RuntimeError, match='preflight checked'):
        asyncio.run(run_after_telemetry_arrives())
    assert ready


def test_live_deadline_uses_search_start_clock_and_never_invents_time():
    from uavx.swarm_orchestrator import _fanout_search_deadline
    assert _fanout_search_deadline(300, 120, 20) == 400
    assert _fanout_search_deadline(300, 0, 20) == 300
    assert _fanout_search_deadline(300, 10, 20) == 300


def test_ai06_wave_sizing_waits_for_telemetry_and_shrinks_on_real_negative_budget():
    from uavx.flight.fanout_launch import recovery_queue_wait_s
    import pytest
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    fleet = [NS(name=str(i), sysid=i, pad=(i * 30, 0)) for i in range(10)]
    orch.fleet_identities, orch.parked_identities = fleet, []
    orch._wave_ids = None
    orch.search_sweep = NS(endurance_sim_s=1200, landing_reserve_sim_s=60,
                           takeoff_allowance_sim_s=30, endurance_reserve_fraction=.25)
    orch.fleet_safety_cfg = NS(recovery_cycle_sim_s=130)
    orch.config = NS(safety=NS(battery=NS(uav_max_flight_time_s=1200, critical_rth_percent=20)))
    orch.safety_timeline = {}
    orch._active_vehicle_ids = lambda: [v.name for v in fleet]
    orch._progress_stopped = lambda: False
    ready = False
    async def wait_prearm_link():
        nonlocal ready
        await asyncio.sleep(0)
        ready = True
    orch._wait_prearm_link = wait_prearm_link
    tested = []
    def preflight():
        assert ready, 'sizing must not use the telemetry-incomplete plan'
        names = sorted(orch._wave_ids, key=int)
        waits = recovery_queue_wait_s(names, 130, 2)
        # AI-06 UAV6: usable=840, fixed=516, K=7 queue=390 => -66 s.
        orch.safety_timeline['departure_budget'] = {
            n: {'search_budget_s': 840 - 516 - waits[n], 'recovery_queue_s': waits[n]} for n in names}
        tested.append((len(names), min(x['search_budget_s'] for x in orch.safety_timeline['departure_budget'].values())))
        return []
    orch._run_fleet_preflight = preflight
    async def takeoff(ids):
        raise RuntimeError('takeoff intercepted')
    orch.takeoff_fleet = takeoff
    with pytest.raises(RuntimeError, match='takeoff intercepted'):
        asyncio.run(orch._run_search_waves())
    assert (7, -66) in tested
    assert len(orch.safety_timeline['search_waves'][0]['vehicles']) == 6
    assert any(size == 6 and budget == 64 for size, budget in tested)


def test_wave_sizing_refuses_unverified_parked_telemetry():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    fleet = [NS(name=str(i), sysid=i, pad=(i * 30, 0)) for i in range(2)]
    orch.fleet_identities, orch.parked_identities, orch._wave_ids = fleet, [], None
    orch.search_sweep = NS(endurance_sim_s=1200, landing_reserve_sim_s=60,
                           takeoff_allowance_sim_s=30, endurance_reserve_fraction=.25)
    orch.fleet_safety_cfg = NS(recovery_cycle_sim_s=130)
    orch.config = NS(safety=NS(battery=NS(uav_max_flight_time_s=1200, critical_rth_percent=20)))
    orch.safety_timeline = {}
    orch._active_vehicle_ids = lambda: [v.name for v in fleet]
    orch._progress_stopped = lambda: False
    async def wait_prearm_link():
        return None
    orch._wait_prearm_link = wait_prearm_link
    orch._run_fleet_preflight = lambda: ['fan-in: parked-aircraft telemetry during fan-in is not proved']
    async def takeoff(ids):
        raise AssertionError('must not launch after failed parked proof')
    orch.takeoff_fleet = takeoff
    asyncio.run(orch._run_search_waves())
    assert orch._termination_reason == 'FLEET_NOT_VERIFIED'
