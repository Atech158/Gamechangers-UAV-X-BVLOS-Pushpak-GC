import asyncio
import pytest
from types import SimpleNamespace as NS

from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.coordinates import gps_to_local_xy


def fake_recovery():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True, recovery_timeout_wall_s=.02, hold_drift_m=1.0, tracking_error_m=0.5, max_layer_alt_m=100.0)
    orch.config = NS(safety=NS(min_separation_m=20., geofence=NS(min_x_m=-500, max_x_m=500,
        min_y_m=-500, max_y_m=500, min_alt_m=0, max_alt_m=100)), flight_backend=NS(max_altitude_m=100))
    orch.fleet_identities = [NS(name=n, sysid=i+1, pad=(i*100., 0.)) for i, n in enumerate('abc')]
    orch.parked_identities = []
    orch.staged_holding_points = {n: (i*100., 20.) for i, n in enumerate('abc')}
    orch.safety_timeline = {}
    orch.command_ledger = NS(as_list=lambda: [])
    orch.recovery_watch = NS(progress=lambda *args: None)
    orch._tick_s = lambda: .001
    orch._commandable = lambda n: (True, '')
    orch.drones = {}
    for i, n in enumerate('abc'):
        state = NS(armed=True, local_x_m=i*100., local_y_m=30., relative_altitude_m=15.,
                   velocity_ned=(0., 0., 0.), gps_fix_type='FIX_3')
        orch.drones[n] = NS(state=state, iface=NS(failsafe_log=[]), rx_age_s=lambda kind: .01)
    # A stale prediction is present at stop; hold clears the velocities.
    orch.drones['a'].state.velocity_ned = (0., 15.676, 0.)
    orch._mission_phase = 'SEARCH'
    orch._stop_request = ('STAGED_SEPARATION_UNVERIFIED', 'predicted separation 21.62 m < 22.00 m')
    assert '21.62' in orch._staged_live_guard()
    commands = []
    async def dispatch(n, op, owner, *args):
        commands.append((n, op))
        state = orch.drones[n].state
        if op == 'hold':
            state.velocity_ned = (0., 0., 0.)
        elif op == 'goto_location':
            state.velocity_ned = (0., 1., 0.)
            await asyncio.sleep(.001)
            state.velocity_ned = (0., 0., 0.)
            state.local_x_m, state.local_y_m = gps_to_local_xy(*args[:2])
            state.relative_altitude_m = args[2]
        elif op == 'land':
            pad = orch._fanout_pad_landings[n]
            assert abs(state.local_x_m - pad[0]) < 1 and abs(state.local_y_m - pad[1]) < 1
            state.armed = False
            state.relative_altitude_m = 0.
        return True
    orch._dispatch = dispatch
    return orch, commands


def test_search_stop_holds_then_serial_pad_landing():
    orch, commands = fake_recovery()
    asyncio.run(orch._recover_fanout_search(list('abc')))
    assert commands[:3] == [(n, 'hold') for n in 'abc']
    assert [n for n, op in commands if op == 'land'] == list('abc')
    assert all(not orch.drones[n].state.armed for n in 'abc')
    assert all(op != 'land_if_open_ground' for _, op in commands)
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
    # Each landing completes before another vehicle receives a transit.
    for i in (0, 1):
        assert commands.index((chr(ord('a') + i), 'land')) < commands.index((chr(ord('b') + i), 'land'))


def test_unclear_leg_retries_and_logs_reason(caplog):
    orch, commands = fake_recovery()
    original = orch._fanout_recovery_leg_guard
    count = 0
    def guard(*args, **kwargs):
        nonlocal count
        count += 1
        return 'a/b: predicted separation 21.62 m < 22.00 m' if count <= 20 else original(*args, **kwargs)
    orch._fanout_recovery_leg_guard = guard
    asyncio.run(orch._recover_fanout_search(list('abc')))
    assert 'a/b: predicted separation 21.62 m < 22.00 m' in caplog.text
    assert len([1 for _, op in commands if op == 'land']) == 3


def test_fanout_monitor_timeout_does_not_cancel_task():
    orch, _ = fake_recovery()
    orch._fanout_search_entered = True
    orch._battery_assessments = lambda vehicles: None
    orch._fleet_positions = lambda: {}
    orch._positions_fresh = lambda vehicles: True
    sched = NS(emergency_conflict=lambda *args: (False, ''))
    async def recover(*args):
        await asyncio.sleep(.015)
        return True
    orch._recover_vehicle = recover
    assert asyncio.run(orch._recover_vehicle_monitored('a', orch.drones['a'], sched, ['a'], .002))
    assert any(e['event'] == 'TIMEOUT_REPORT' for e in orch.safety_timeline['fanout_recovery']['events'])



@pytest.mark.parametrize(('action_name', 'command'), [('LAND_IF_OPEN_GROUND', 'land_if_open_ground'),
                                                     ('FORCED_LAND', 'forced_land')])
def test_fanout_emergency_landing_remains_enabled(action_name, command):
    from uavx.safety.failsafe_policy import FailsafeAction
    orch, commands = fake_recovery()
    orch._fanout_search_entered = True
    orch._guidance_suspended = set()
    orch._hop_recovery_required = {}
    orch._hop_emergency_landing = {}
    orch.landing_scheduler = None
    orch.drones['c'].rts_requested = False
    orch._hop_safety_event = lambda *args, **kwargs: None
    decision = NS(action=getattr(FailsafeAction, action_name), events=[], detail='GPS unavailable')
    asyncio.run(orch._apply_hop_failsafe('c', orch.drones['c'], decision, True))
    assert commands == [('c', command)]
    assert 'c' in orch._hop_emergency_landing


def test_emergency_excluded_and_stale_position_blocks_then_other_pads_recover(caplog):
    orch, commands = fake_recovery()
    orch._hop_emergency_landing = {'c': 'FORCED_LAND'}
    fresh = False
    orch.drones['c'].rx_age_s = lambda kind: .01 if fresh else 100.
    async def run():
        nonlocal fresh
        task = asyncio.create_task(orch._recover_fanout_search(list('abc')))
        await asyncio.sleep(.02)
        assert not any(op == 'goto_location' for _, op in commands)
        fresh = True
        await asyncio.wait_for(task, 1.)
    asyncio.run(run())
    assert 'emergency landing excluded' in caplog.text
    assert 'stale position' in caplog.text
    assert not any(n == 'c' for n, op in commands if op in ('hold', 'goto_location', 'land'))
    assert [n for n, op in commands if op == 'land'] == ['a', 'b']
    assert orch.drones['c'].state.armed
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED_WITH_EMERGENCY'


def test_emergency_begins_during_leg_other_vehicles_still_return():
    orch, commands = fake_recovery()
    orch._hop_emergency_landing = {}
    original = orch._dispatch
    async def dispatch(n, op, owner, *args):
        if n == 'a' and op == 'goto_location' and not orch._hop_emergency_landing:
            orch._hop_emergency_landing['c'] = 'FORCED_LAND'
        return await original(n, op, owner, *args)
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 1.))
    assert [n for n, op in commands if op == 'land'] == ['a', 'b']
    assert any(e['event'] == 'EMERGENCY_EXCLUDED' for e in orch.safety_timeline['fanout_recovery']['events'])


def test_emergency_disarm_fresh_position_allows_recovery_when_gps_stays_stale():
    orch, commands = fake_recovery()
    orch._hop_emergency_landing = {'c': 'FORCED_LAND'}
    state = orch.drones['c'].state
    state.armed, state.relative_altitude_m, state.gps_fix_type = False, 0., 'FIX_2'
    orch.drones['c'].rx_age_s = lambda kind: 100. if kind == 'gps' else .01
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 1.))
    assert [n for n, op in commands if op == 'land'] == ['a', 'b']


def test_emergency_recorded_before_blocking_backend_landing_finishes():
    from uavx.flight.command_delivery import Owner
    orch, _ = fake_recovery()
    orch._fanout_search_entered = True
    orch._mission_phase = 'SEARCH'
    orch.altitude_plan = object()
    orch._commandable = lambda *args, **kwargs: (True, '')
    orch.command_ledger = NS(owner_allows=lambda *args: (True, ''), record=lambda *args: None,
                             claim=lambda *args: None)
    async def run():
        started, finish = asyncio.Event(), asyncio.Event()
        async def landing():
            started.set()
            await finish.wait()
            return True
        orch.drones['c'].forced_land = landing
        task = asyncio.create_task(SwarmOrchestrator._dispatch(orch, 'c', 'forced_land', Owner.EMERGENCY))
        await started.wait()
        assert 'c' in orch._fanout_emergency_in_progress
        finish.set()
        assert await task
    asyncio.run(run())


def test_emergency_descent_column_warns_for_crossing_leg(caplog):
    orch, _ = fake_recovery()
    orch._hop_emergency_landing = {'c': 'FORCED_LAND'}
    orch.drones['a'].state.velocity_ned = (0., 0., 0.)
    orch.drones['b'].state.relative_altitude_m = 45.
    reason = orch._fanout_recovery_leg_guard('a', (250., 30., 15.), ['b'])
    assert reason is None
    assert 'emergency obstacle clearance' in caplog.text


def test_isolated_emergency_missing_from_shutdown_queue_does_not_dead_end():
    orch, commands = fake_recovery()
    orch._hop_emergency_landing = {'c': 'FORCED_LAND'}
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['a', 'b']), 1.))
    assert [n for n, op in commands if op == 'land'] == ['a', 'b']
    assert any(e == {'uav': 'c', 'event': 'EMERGENCY_EXCLUDED'}
               for e in orch.safety_timeline['fanout_recovery']['events'])


def test_inflight_emergency_command_is_protected_before_delivery_completes():
    orch, commands = fake_recovery()
    orch._fanout_emergency_in_progress = {'c'}
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['a', 'b']), 1.))
    assert [n for n, op in commands if op == 'land'] == ['a', 'b']
    assert orch.safety_timeline['fanout_recovery']['emergency_vehicles'] == ['c']


def test_disarmed_emergency_without_fresh_position_remains_an_obstacle():
    orch, _ = fake_recovery()
    orch._hop_emergency_landing = {'c': 'FORCED_LAND'}
    state = orch.drones['c'].state
    state.armed, state.relative_altitude_m = False, 0.
    orch.drones['a'].state.velocity_ned = (0., 0., 0.)
    orch.drones['c'].rx_age_s = lambda kind: 100. if kind == 'position' else .01
    assert 'c: emergency stale position' in orch._fanout_recovery_leg_guard('a', (0., 0., 15.), ['b'])


def test_shared_layer_corridor_recovery_splits_down_and_lands_on_own_pads():
    orch, commands = fake_recovery()
    orch._staged_live_guard = lambda: None
    a, b = orch.drones['a'].state, orch.drones['b'].state
    a.local_x_m, a.local_y_m, a.relative_altitude_m = 0., 0., 25.
    b.local_x_m, b.local_y_m, b.relative_altitude_m = 50., 28.24, 25.
    b.velocity_ned = (0., 0., 0.)
    reason = orch._fanout_recovery_leg_guard('a', (100., 0., 25.), ['b'])
    assert '28.24 m < 30.00 m' in reason and 'vertical split 0.00 m' in reason
    b.local_y_m = 17.94
    orch._fanout_serial_clearance_mover = 'a'
    reason = orch._fanout_recovery_leg_guard('a', (100., 0., 25.), ['b'])
    assert 'serial corridor clearance 17.94 m < 22.00 m' in reason
    orch._fanout_serial_clearance_mover = None
    # A parked aircraft is a ground point, not a 25 m tall obstacle.
    parked = orch.drones['c'].state
    parked.armed = False
    parked.local_x_m, parked.local_y_m, parked.relative_altitude_m = 50., 0., 0.
    assert orch._fanout_recovery_leg_guard('a', (100., 0., 25.), []) is None
    assert 'ground obstacle' in orch._fanout_recovery_leg_guard('a', (50., 0., 0.), [])
    parked.armed = True

    # Force the shared high tier, then require the recovery loop to split a holder.
    orch.fleet_safety_cfg.recovery_tier_base_m = 0.
    orch.fleet_safety_cfg.max_layer_alt_m = 25.5
    for i, n in enumerate('abc'):
        st = orch.drones[n].state
        st.local_x_m, st.local_y_m, st.relative_altitude_m = i * 100., 30., 25.
        st.velocity_ned = (0., 0., 0.)
    original = orch._fanout_recovery_leg_guard
    def blocked_until_split(*args, **kwargs):
        if all(orch.drones[n].state.relative_altitude_m > 20 for n in 'abc'):
            return 'a/b: serial corridor clearance 17.94 m < 22.00 m'
        return original(*args, **kwargs)
    orch._fanout_recovery_leg_guard = blocked_until_split
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 2))
    assert any(e['event'] == 'HOLDER_LAYER_SPLIT' for e in orch.safety_timeline['fanout_recovery']['events'])
    assert [n for n, op in commands if op == 'land'] == list('abc')
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
