import asyncio

import pytest
from types import SimpleNamespace

from uavx.flight.fleet_search_plan import endurance_breakdown
from uavx.swarm_orchestrator import SwarmOrchestrator, _endurance_deadline_exceeded, max_airborne_for_reserve, _wave_recovery_due


def test_reserve_wave_capacity_and_assignment():
    k = max_airborne_for_reserve(1200, .25, 20, 130, 60, 30)
    assert k == 7 and k < 10
    waves = [list(range(10))[i:i + k] for i in range(0, 10, k)]
    assert sorted(u for wave in waves for u in wave) == list(range(10))
    assert all(30 + (len(wave) - 1) * 130 + 60 <= 1200 * .75 for wave in waves)
    assert max_airborne_for_reserve(1200, .25, 20, 130, 60, 30, 120) == 6


def test_wave_search_window_is_independent_of_unflown_forest_cost():
    # Seven recoveries in three-aircraft waves, with a 130-second slot.
    # The remaining forest can take thousands of seconds; only actual airtime counts.
    recovery = {str(i): 60 for i in range(7)}
    assert not _wave_recovery_due({n: 30 for n in recovery}, recovery, 1200, .25, 130)
    assert _wave_recovery_due({n: 840 for n in recovery}, recovery, 1200, .25, 130)


def test_warn_fanout_enforces_earliest_fleet_deadline():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config = SimpleNamespace(safety=SimpleNamespace(predictive_checks_mode='warn'))
    orch.fleet_safety_cfg = SimpleNamespace(staged_departure=True, departure='fanout')
    orch.search_config = SimpleNamespace(fleet_frame_routes=True)
    assert orch._predictive_warn() and orch._fanout_search_enabled()
    routes = {str(i): [(0, i * 20), (500, -500), (500, 500), (0, i * 20)] for i in range(7)}
    order = list(routes)
    b = endurance_breakdown(routes, order, endurance_s=1200, reserve_fraction=.25,
                            cruise_mps=5, land_speed_mps=1, altitude_m=40,
                            takeoff_allowance_s=30, hold_s=5, landing_allowance_s=60)
    deadlines = {n: 1200 - b['launch'][n] - b['queue_s'][n] - b['reserve_s'] for n in order}
    earliest = min(deadlines.values())
    assert not _endurance_deadline_exceeded(deadlines, earliest - .01)
    assert _endurance_deadline_exceeded(deadlines, earliest)


def test_wave_preflight_uses_wave_schedule_and_proved_parked(tmp_path, monkeypatch, caplog):
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    import uavx.flight.fanout_recovery as recovery

    orch = make_plan('config/p1_10_ten_uav_1km.yaml', 10, tmp_path)
    orch._wave_ids = {v.name for v in orch.fleet_identities[:7]}
    orch.parked_identities = orch.fleet_identities[7:]
    for identity in orch.parked_identities:
        drone = orch.drones[identity.name]
        drone.state.local_x_m, drone.state.local_y_m = identity.pad
        drone.state.relative_altitude_m = 0.0
        drone.rx_age_s = lambda key: 0.0
    recovered = orch.parked_identities[0]
    orch._wave_recovered = {recovered.name}
    orch.drones[recovered.name].state.local_x_m += 45
    assert not orch._fanin_parked_failures()
    def schedule(active, holding, speed, failures):
        orch.fanout_schedule = {v.name: object() for v in orch.fleet_identities}
        orch.staged_holding_points = holding
        return []
    monkeypatch.setattr(orch, '_plan_fanout_departure', schedule)
    monkeypatch.setattr(orch, '_plan_fleet_frame_routes', lambda *a, **kw: {
        'routes': {}, 'relay_plan': None, 'dropped_searchers': []})
    monkeypatch.setattr(orch, '_departure_budget_failures', lambda *a: None)
    monkeypatch.setattr(recovery, 'validate_return_to_holds', lambda *a: None)
    calls = []
    def fanin(schedule, active, parked, *args, **kwargs):
        calls.append((schedule, active, parked))
        return SimpleNamespace(priority_order_safe=True, order=list(schedule), required_m=20,
                               minimum_holder_clearance_m=20, queue_wait_s={})
    monkeypatch.setattr(recovery, 'plan_fanin', fanin)
    # Initial connection may precede the first position and heartbeat samples.
    ages = {'ready': False}
    for identity in orch.parked_identities:
        orch.drones[identity.name].rx_age_s = lambda key: 0.0 if ages['ready'] else None
    async def telemetry_arrives():
        await asyncio.sleep(.01)
        ages['ready'] = True
    async def wait_for_telemetry():
        task = asyncio.create_task(telemetry_arrives())
        await orch._wait_fanin_parked_proof(.5)
        await task
    asyncio.run(wait_for_telemetry())
    failures = orch._run_fleet_preflight()
    assert not any('parked-aircraft telemetry' in f for f in failures)
    calls.clear()
    failures = orch._run_fleet_preflight()
    assert not any('complete fanout schedule required' in f or 'parked-aircraft telemetry' in f for f in failures)
    assert 'complete fanout schedule required' not in caplog.text
    assert 'parked-aircraft telemetry during fan-in is not proved' not in caplog.text
    assert len(calls) == 1 and set(calls[0][0]) == orch._wave_ids
    assert calls[0][2] == orch.parked_identities
    assert calls[0][2][0].pad[0] == recovered.pad[0] + 45
    pose = calls[0][2][0].pad
    def unsafe_schedule(active, holding, speed, failures):
        points = [SimpleNamespace(position=(pose[0] - 25, pose[1], 0)),
                  SimpleNamespace(position=(pose[0] + 25, pose[1], 0))]
        orch.fanout_schedule = {v.name: SimpleNamespace(trajectory=SimpleNamespace(points=points)) for v in active}
        return []
    monkeypatch.setattr(orch, '_plan_fanout_departure', unsafe_schedule)
    failures = orch._run_fleet_preflight()
    assert not any('departure within minimum separation of parked' in failure for failure in failures)
    assert 'PREDICTED' in caplog.text and 'departure within minimum separation of parked' in caplog.text
    calls.clear()
    monkeypatch.setattr(orch, '_plan_fanout_departure', schedule)
    del orch.drones[orch.parked_identities[0].name].rx_age_s
    asyncio.run(orch._wait_fanin_parked_proof(.01))
    failures = orch._run_fleet_preflight()
    assert orch.parked_identities[0].name in caplog.text
    assert any('parked-aircraft telemetry during fan-in is not proved' in f for f in failures)
    assert len(calls) == 0


def test_staggered_wave_has_search_window_and_ordered_deadline():
    from uavx.swarm_orchestrator import _ordered_recovery_names
    airtimes = {str(i): 280 - i * 35 for i in range(7)}
    recovery = {str(i): 60 for i in range(7)}
    order = _ordered_recovery_names(airtimes, recovery, 1200, .25)
    assert order[0] == '0'
    assert not _wave_recovery_due(airtimes, recovery, 1200, .25, 130, order)
    # Move all clocks forward together, keeping the staggered launch offsets.
    advance = 840 - airtimes[order[0]]
    airtimes = {name: elapsed + advance for name, elapsed in airtimes.items()}
    assert _wave_recovery_due(airtimes, recovery, 1200, .25, 130, order)



def test_recovery_pads_avoid_later_wave_departure(tmp_path):
    import math
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    from uavx.flight.fleet_safety import _segment_distance
    orch = make_plan('config/p1_10_ten_uav_1km.yaml', 10, tmp_path)
    fleet = {v.name: v for v in orch.fleet_identities}
    orch.parked_identities = orch.fleet_identities[7:]
    for identity in orch.parked_identities:
        st = orch.drones[identity.name].state
        st.local_x_m, st.local_y_m = identity.pad
    for i, identity in enumerate(orch.fleet_identities[:7]):
        st = orch.drones[identity.name].state
        st.local_x_m, st.local_y_m = -400, i * 40 - 120
    remaining = {v.name for v in orch.fleet_identities[:7]}
    landed = set()
    orch._fanout_pad_landings = {}
    while remaining:
        wave = orch._plan_recovery_release_wave(remaining, fleet, landed)
        assert wave
        for name, pad, _ in wave:
            for later in orch.parked_identities:
                assert math.dist(pad, later.pad) >= 20
                for altitude in (0, 10, 20):
                    assert _segment_distance((*later.pad, altitude),
                        (later.pad[0] + 100, later.pad[1], altitude), (*pad, 0), (*pad, 0)) >= 20
            for other in orch._fanout_pad_landings.values():
                assert math.dist(pad, other) >= 20
            orch._fanout_pad_landings[name] = pad
            orch.drones[name].state.local_x_m, orch.drones[name].state.local_y_m = pad
            landed.add(name)
            remaining.remove(name)
    # The preflight gate checks each departure segment against parked poses in 3D.
    parked = [(*pad, 0) for pad in orch._fanout_pad_landings.values()]
    def departure_clear(start, end):
        return all(_segment_distance(start, end, pose, pose) >= 20 for pose in parked)
    for later in orch.parked_identities:
        start = (*later.pad, 15)
        end = (later.pad[0] + 100, later.pad[1], 15)
        assert departure_clear(start, end)
    pose = parked[0]
    assert not departure_clear((pose[0] - 25, pose[1], 0), (pose[0] + 25, pose[1], 0))


def test_recovery_distance_bound_covers_reassigned_pad(tmp_path):
    import math
    from uavx.tests.test_p1_10_fanout_planning import make_plan
    orch = make_plan('config/p1_10_ten_uav_1km.yaml', 10, tmp_path)
    fleet = {v.name: v for v in orch.fleet_identities}
    name = orch.fleet_identities[0].name
    orch.drones[name].state.local_x_m, orch.drones[name].state.local_y_m = -400, 0
    pos = (-400, 0)
    center = tuple(sum(v.pad[i] for v in fleet.values()) / len(fleet) for i in (0, 1))
    assert orch._recovery_distance_bound(name, fleet) >= math.dist(pos, center) + 150
    orch._fanout_pad_landings = {name: (center[0] + 100, center[1])}
    assert orch._recovery_distance_bound(name, fleet) == math.dist(pos, orch._fanout_pad_landings[name])


def test_holder_must_be_fresh_and_settled_before_release():
    from types import SimpleNamespace
    from uavx.swarm_orchestrator import _recovery_holder_settled
    state = SimpleNamespace(velocity_ned=(4.81, 0.0, 0.0))
    assert not _recovery_holder_settled(state, True, .5)
    state.velocity_ned = (.5, 0.0, 0.0)
    assert _recovery_holder_settled(state, True, .5)
    assert not _recovery_holder_settled(state, False, .5)
    state.velocity_ned = (float('nan'), 0.0, 0.0)
    assert not _recovery_holder_settled(state, True, .5)


def test_fanin_finishes_with_parked_aircraft_on_assigned_pad():
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    orch, _ = fake_recovery()
    orch.parked_identities = list(orch.fleet_identities)
    orch._recovery_assigned_pads = {}
    for identity in orch.fleet_identities:
        state = orch.drones[identity.name].state
        state.armed = False
        state.relative_altitude_m = 0
        state.local_x_m, state.local_y_m = identity.pad[0] + 50, identity.pad[1]
        orch._recovery_assigned_pads[identity.name] = (state.local_x_m, state.local_y_m)
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search([]), 2))
    assert not any(e.get('reason') == 'fleet identities or parked-aircraft telemetry not verified'
                   for e in orch.safety_timeline['fanout_recovery']['events'])


def test_fanin_all_ground_off_pad_exits_without_claiming_recovery():
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    orch, _ = fake_recovery()
    orch.parked_identities = list(orch.fleet_identities)
    for identity in orch.fleet_identities:
        state = orch.drones[identity.name].state
        state.armed = False
        state.relative_altitude_m = 0
        state.local_x_m, state.local_y_m = identity.pad[0] + 50, identity.pad[1]
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search([]), 2))
    assert orch.safety_timeline['fanout_recovery']['status'] == 'SAFETY'
    assert set(orch.safety_timeline['operator_interventions']) == set('abc')


@pytest.mark.parametrize("signal_name", ["SIGINT", "SIGTERM"])
def test_fanin_verification_signal_transitions_without_abandoning_airborne_aircraft(signal_name):
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    from uavx.swarm_orchestrator import _FanInVerificationBlocked
    import pytest
    orch, commands = fake_recovery()
    orch.parked_identities = orch.fleet_identities[1:]
    orch._mission_phase = 'RECOVERY'
    orch._stop_signals_received = 0
    orch.safety_timeline['signals'] = []
    orch._on_stop_signal(signal_name)
    orch.drones['b'].rx_age_s = lambda kind: None
    async def run():
        with pytest.raises(_FanInVerificationBlocked):
            await asyncio.wait_for(orch._recover_fanout_search(['a']), 1)
    asyncio.run(run())
    assert ('a', 'hold') in commands and orch.drones['a'].state.armed
    assert orch._fanout_verification_blocked
    assert '_fleet_verification' in orch.safety_timeline['operator_interventions']


@pytest.mark.parametrize("failure", ["stale", "missing"])
def test_fanin_verification_permanently_stale_is_bounded(failure):
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    from uavx.swarm_orchestrator import _FanInVerificationBlocked
    import pytest
    orch, commands = fake_recovery()
    orch.parked_identities = orch.fleet_identities[1:]
    if failure == 'stale':
        orch.drones['b'].rx_age_s = lambda kind: None
    else:
        del orch.drones['b']
    async def run():
        with pytest.raises(_FanInVerificationBlocked):
            await asyncio.wait_for(orch._recover_fanout_search(['a']), 1)
    asyncio.run(run())
    assert ('a', 'hold') in commands and orch.drones['a'].state.armed
    assert orch._fanout_verification_blocked


def test_fanin_verification_cancellation_marks_fault_and_keeps_hold():
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    orch, commands = fake_recovery()
    orch.parked_identities = orch.fleet_identities[1:]
    orch.drones['b'].rx_age_s = lambda kind: None
    async def run():
        task = asyncio.create_task(orch._recover_fanout_search(['a']))
        await asyncio.sleep(.01)
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
    asyncio.run(run())
    assert orch._fanout_verification_blocked
    assert ('a', 'hold') in commands and orch.drones['a'].state.armed
    assert '_fleet_verification' in orch.safety_timeline['operator_interventions']


def test_fanin_recovers_airborne_wave_with_previous_wave_on_assigned_pads():
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    orch, commands = fake_recovery()
    orch.parked_identities = orch.fleet_identities[1:]
    orch._wave_recovered = {'b', 'c'}
    orch._flight_airborne_seen = {'a', 'b', 'c'}
    orch._recovery_assigned_pads = {}
    for identity in orch.parked_identities:
        state = orch.drones[identity.name].state
        state.armed = False
        state.relative_altitude_m = 0
        state.local_x_m, state.local_y_m = identity.pad[0], identity.pad[1] + 50
        orch._recovery_assigned_pads[identity.name] = (state.local_x_m, state.local_y_m)
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['a']), 2))
    assert ('a', 'land') in commands
    assert not orch.drones['a'].state.armed


def test_verification_fault_reaches_supervisor_and_retains_airborne_hold():
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    orch, commands = fake_recovery()
    orch.parked_identities = orch.fleet_identities[1:]
    orch.drones['b'].rx_age_s = lambda kind: None
    orch.landing_scheduler = None
    orch._recover_fleet_staggered = orch._recover_fanout_search
    asyncio.run(asyncio.wait_for(orch._supervised_recovery(['a']), 1))
    assert orch.safety_timeline['recovery_supervisor']['status'] == 'FAULT'
    assert orch._fanout_verification_blocked
    assert ('a', 'hold') in commands and orch.drones['a'].state.armed


def test_blocked_supervision_does_not_release_airborne_aircraft():
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    orch, _ = fake_recovery()
    orch.failsafe_supervisors = {}
    for identity in orch.fleet_identities[1:]:
        state = orch.drones[identity.name].state
        state.armed = False
        state.relative_altitude_m = 0
        state.local_x_m, state.local_y_m = identity.pad
    async def run():
        task = asyncio.create_task(orch._supervise_blocked_fleet())
        await asyncio.sleep(.02)
        assert not task.done()
        state = orch.drones['a'].state
        state.armed = False
        state.relative_altitude_m = 0
        await asyncio.wait_for(task, 1)
    asyncio.run(run())


@pytest.mark.parametrize('case,expected', [('assigned', 'CONFIRMED_LANDED_DISARMED'),
                                            ('off_pad', 'LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED'),
                                            ('missing', 'BLOCKED')])
def test_fanin_final_confirmation_requires_entire_fleet_and_valid_pad(case, expected):
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    orch, _ = fake_recovery()
    orch._fanout_search_entered = True
    orch._termination_reason = None
    orch.short_hop_result = {}
    orch.search_result = {}
    orch.landing_scheduler = None
    orch.recovery_watch = SimpleNamespace(healthy=True)
    orch._judge_return = lambda: None
    orch._judge_camera = lambda: None
    orch._judge_rtf = lambda: None
    orch._recovery_assigned_pads = {}
    for identity in orch.fleet_identities:
        state = orch.drones[identity.name].state
        state.armed = False
        state.relative_altitude_m = 0
        state.local_x_m, state.local_y_m = identity.pad[0] + 50, identity.pad[1]
        orch._recovery_assigned_pads[identity.name] = (state.local_x_m, state.local_y_m)
    if case == 'off_pad':
        del orch._recovery_assigned_pads['b']
    if case == 'missing':
        del orch.drones['b']
    asyncio.run(orch._confirm_fleet_recovery(0))
    assert orch.safety_timeline['recovery_status'] == expected
    if case == 'missing':
        assert 'b' in orch.safety_timeline['airborne_after_recovery']


def test_supervisor_cancellation_records_fault_and_cancels_worker():
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery
    orch, commands = fake_recovery()
    orch.parked_identities = orch.fleet_identities[1:]
    orch.drones['b'].rx_age_s = lambda kind: None
    orch.landing_scheduler = None
    orch._recover_fleet_staggered = orch._recover_fanout_search
    async def run():
        task = asyncio.create_task(orch._supervised_recovery(['a']))
        await asyncio.sleep(.01)
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
    asyncio.run(run())
    assert orch.safety_timeline['recovery_supervisor']['status'] == 'FAULT'
    assert orch._fanout_verification_blocked
    assert ('a', 'hold') in commands and orch.drones['a'].state.armed


def test_ai06_measured_recovery_queue_triggers_fixed_preflight_reserve():
    # AI-06 pre-arm autopilot seconds and approximate return bounds reconstructed
    # from the 02:01:50 telemetry positions at 4.8 m/s, including 60 s landing.
    starts = {'0': 372.270, '3': 404.227, '6': 435.522, '5': 441.032,
              '1': 470.020, '4': 502.273, '2': 536.023}
    bounds = {'0': 266.9, '3': 256.5, '6': 281.0, '5': 281.5,
              '1': 256.2, '4': 267.4, '2': 249.9}
    order = ['0', '3', '6', '5', '1', '4', '2']
    # Counterfactual at the same recorded positions 60 s earlier: the old
    # 900 s threshold misses UAV2 (846.9 s), while the 840 s budget stops.
    airtimes = {n: 743.0 - starts[n] for n in starts}
    assert not _wave_recovery_due(airtimes, bounds, 1200, .25, 130, order, 2)
    assert _wave_recovery_due(airtimes, bounds, 1200, .25, 130, order, 2, fixed_reserve_s=60)
    # At the actual ~803 s stop, UAV2 accounts for about 906.9 s and triggers
    # even the former 900 s limit; these are not coverage-fraction seconds.
    airtimes = {n: 803.0 - starts[n] for n in starts}
    assert airtimes['2'] + bounds['2'] + 390 == pytest.approx(906.877)
    assert _wave_recovery_due(airtimes, bounds, 1200, .25, 130, order, 2)
