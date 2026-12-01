import asyncio
import math

import pytest

from uavx.tests.test_p1_10_serial_recovery import fake_recovery


@pytest.mark.parametrize('x', [-584.5, -560.0])
def test_close_pair_escapes_and_returns(x):
    orch, _ = fake_recovery()
    orch.config.safety.geofence.min_x_m = -700
    orch.fleet_safety_cfg.max_layer_alt_m = 40
    orch.config.safety.geofence.max_alt_m = 40
    orch.config.flight_backend.max_altitude_m = 40
    for i, v in enumerate(orch.fleet_identities):
        v.pad = (-606., -15. + 6 * i)
    a, b, c = (orch.drones[n].state for n in 'abc')
    a.local_x_m, a.local_y_m = -565.4, -18.07
    b.local_x_m, b.local_y_m = x, -16.
    c.local_x_m, c.local_y_m, c.relative_altitude_m, c.armed = -606., -3., 0., False
    samples = []
    original = orch._dispatch
    async def dispatch(n, op, owner, *args):
        result = await original(n, op, owner, *args)
        if op == 'goto_location':
            samples.append(math.dist((a.local_x_m, a.local_y_m, a.relative_altitude_m),
                                     (b.local_x_m, b.local_y_m, b.relative_altitude_m)))
        return result
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 3))
    events = orch.safety_timeline['fanout_recovery']['events']
    assert [e['event'] for e in events].count('ESCAPE_START') == 1
    assert [e['event'] for e in events].count('ESCAPE_END') == 1
    escaped = []
    for distance in samples:
        escaped.append(distance)
        if distance >= 25:
            break
    assert escaped == sorted(escaped)
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
    assert all(math.hypot(orch.drones[v.name].state.local_x_m-getattr(orch, '_fanout_pad_landings', {}).get(v.name, v.pad)[0],
                          orch.drones[v.name].state.local_y_m-getattr(orch, '_fanout_pad_landings', {}).get(v.name, v.pad)[1]) < 2 for v in orch.fleet_identities)


def test_non_escape_leg_remains_blocked():
    orch, _ = fake_recovery()
    orch.drones['a'].state.velocity_ned = (0., 0., 0.)
    orch.drones['b'].state.local_x_m = 10.
    assert orch._fanout_recovery_leg_guard('a', (10., 30., 15.), ['b']) is not None


def test_waiters_sidestep_to_25_metres():
    orch, _ = fake_recovery()
    a, b = (orch.drones[n].state for n in 'ab')
    b.local_x_m = 22.
    samples = []
    original = orch._dispatch
    async def dispatch(n, op, owner, *args):
        result = await original(n, op, owner, *args)
        if op == 'goto_location' and not any(e['event'] == 'SIDESTEP_END' for e in orch.safety_timeline['fanout_recovery']['events']):
            samples.append(math.hypot(a.local_x_m-b.local_x_m, a.local_y_m-b.local_y_m))
        return result
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 3))
    assert samples == sorted(samples)
    assert samples[-1] >= 25
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'


def test_dynamic_battery_priority_after_current_returner():
    orch, commands = fake_recovery()
    orch.battery_rth_threshold_pct = 20.
    original = orch._dispatch
    async def dispatch(n, op, owner, *args):
        if n == 'a' and op == 'goto_location' and any(e['event'] == 'LEG_STARTED' for e in orch.safety_timeline['fanout_recovery']['events']):
            orch.drones['c'].state.battery_percentage = 19.
        return await original(n, op, owner, *args)
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 3))
    landed = [n for n, op in commands if op == 'land']
    assert landed.index('c') < landed.index('b')


def test_dynamic_battery_priority_while_blocked():
    orch, commands = fake_recovery()
    orch.battery_rth_threshold_pct = 20.
    guard = orch._fanout_recovery_leg_guard
    blocked = True
    def guarded(*args, **kwargs):
        if blocked and kwargs.get('start_override') is not None:
            return 'temporarily blocked'
        return guard(*args, **kwargs)
    orch._fanout_recovery_leg_guard = guarded
    async def run():
        nonlocal blocked
        task = asyncio.create_task(orch._recover_fanout_search(list('abc')))
        while not any(e.get('reason') == 'temporarily blocked' for e in orch.safety_timeline.get('fanout_recovery', {}).get('events', [])):
            await asyncio.sleep(.001)
        orch.drones['c'].state.battery_percentage = 19.
        blocked = False
        await asyncio.wait_for(task, 3)
    asyncio.run(asyncio.wait_for(run(), 3))
    assert [n for n, op in commands if op == 'land'][0] == 'c'


def test_moving_climbs_and_transits_do_not_stall():
    from uavx.coordinates import gps_to_local_xy
    orch, _ = fake_recovery()
    orch.fleet_safety_cfg.recovery_stall_timeout_s = 3
    for drone in orch.drones.values():
        drone.sim_time_s = 0.
    original = orch._dispatch
    async def dispatch(n, op, owner, *args):
        if op != 'goto_location':
            return await original(n, op, owner, *args)
        st = orch.drones[n].state
        start = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
        target = (*gps_to_local_xy(*args[:2]), args[2])
        for i in range(1, 11):
            st.local_x_m, st.local_y_m, st.relative_altitude_m = (
                start[j] + (target[j] - start[j]) * i / 10 for j in range(3))
            orch.drones[n].sim_time_s += 1
            await asyncio.sleep(.002)
        return True
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 5))
    assert not any(e['event'] == 'ESCALATION' for e in orch.safety_timeline['fanout_recovery']['events'])
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'


def test_stall_escalates_before_battery_rth():
    orch, _ = fake_recovery()
    orch.battery_burn_rate_pct_per_s = 1.
    orch.battery_rth_threshold_pct = 20.
    for drone in orch.drones.values():
        drone.state.battery_percentage = 30.
        drone.sim_time_s = 0.
    guard = orch._fanout_recovery_leg_guard
    orch._fanout_recovery_leg_guard = lambda *a, **k: 'blocked' if k.get('start_override') is not None else guard(*a, **k)
    async def run():
        task = asyncio.create_task(orch._recover_fanout_search(list('abc')))
        while not any(e['event'] == 'ESCALATION' for e in orch.safety_timeline.get('fanout_recovery', {}).get('events', [])):
            for drone in orch.drones.values():
                drone.sim_time_s += .5
            await asyncio.sleep(.002)
        assert max(d.sim_time_s for d in orch.drones.values()) < 10.
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
    asyncio.run(asyncio.wait_for(run(), 3))


@pytest.mark.parametrize('case', ['off_pad', 'stale'])
def test_armed_touchdown_without_fresh_own_pad_confirmation_stops(case):
    orch, commands = fake_recovery()
    orch.fleet_safety_cfg.recovery_stall_timeout_s = 1.
    for drone in orch.drones.values():
        drone.sim_time_s = 0.
    original = orch._dispatch
    async def dispatch(n, op, owner, *args):
        if n == 'a' and op == 'land':
            commands.append((n, op))
            st = orch.drones[n].state
            st.relative_altitude_m = 0.
            if case == 'off_pad':
                st.local_x_m += 5.
            else:
                orch.drones[n].rx_age_s = lambda kind: 100. if kind == 'position' else .01
            return True
        return await original(n, op, owner, *args)
    orch._dispatch = dispatch
    async def run():
        task = asyncio.create_task(orch._recover_fanout_search(list('abc')))
        while not task.done():
            for drone in orch.drones.values():
                drone.sim_time_s += .2
            await asyncio.sleep(.002)
        await task
    asyncio.run(asyncio.wait_for(run(), 3))
    assert ('a', 'disarm') not in commands
    assert ('b', 'land') not in commands
    assert orch.safety_timeline['fanout_recovery']['status'] == 'SAFETY'


def test_escape_stops_if_measured_separation_decreases():
    orch, commands = fake_recovery()
    a, b = (orch.drones[n].state for n in 'ab')
    b.local_x_m = 10.
    original = orch._dispatch
    async def dispatch(n, op, owner, *args):
        if op == 'goto_location' and n == 'b':
            commands.append((n, op))
            a.local_x_m += 1.
            await asyncio.sleep(.01)
            return True
        return await original(n, op, owner, *args)
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 3))
    assert orch.safety_timeline['fanout_recovery']['status'] == 'SAFETY'
    assert not any(op == 'land' for _, op in commands)


def test_repeated_unmoving_commands_do_not_count_as_progress():
    orch, _ = fake_recovery()
    orch.fleet_safety_cfg.recovery_stall_timeout_s = 1.
    for drone in orch.drones.values():
        drone.sim_time_s = 0.
    original = orch._dispatch
    async def dispatch(n, op, owner, *args):
        if op == 'goto_location':
            return True
        return await original(n, op, owner, *args)
    orch._dispatch = dispatch
    async def run():
        task = asyncio.create_task(orch._recover_fanout_search(list('abc')))
        while not task.done():
            for drone in orch.drones.values():
                drone.sim_time_s += .2
            await asyncio.sleep(.002)
        await task
    asyncio.run(asyncio.wait_for(run(), 3))
    assert orch.safety_timeline['fanout_recovery']['status'] == 'SAFETY'
    assert any(e['event'] == 'ESCALATION' for e in orch.safety_timeline['fanout_recovery']['events'])
