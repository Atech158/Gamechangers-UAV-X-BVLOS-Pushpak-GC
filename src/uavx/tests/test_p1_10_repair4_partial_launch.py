import asyncio
import math

from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_partial_launch_selects_serial_recovery():
    orch, _ = fake_recovery()
    orch._fanout_search_entered = False
    orch._fanout_launch_started = True
    called = []
    async def recover(vehicles):
        called.append(vehicles)
    orch._recover_fanout_search = recover
    asyncio.run(orch._recover_fleet_staggered(['a', 'c']))
    assert called == [['a', 'c']]


def test_isolated_obstacle_transitions_and_stale_disarm(caplog):
    orch, _ = fake_recovery()
    orch._launched_vehicles = set('abc')
    orch.vehicle_outcomes = {'b': 'AUTOPILOT_LAND'}
    state = orch.drones['b'].state
    state.local_x_m, state.local_y_m = orch.fleet_identities[1].pad
    assert orch._fanout_obstacles()['b'] == 'EMERGENCY_PROTECTED'
    assert orch._fanout_recovery_leg_guard('a', (100., 0., 0.), []) is None
    assert 'emergency obstacle clearance' in caplog.text
    state.armed = False
    state.relative_altitude_m = 0.
    assert orch._fanout_obstacles()['b'] == 'ON_OWN_PAD_RECOVERED'
    state.local_x_m += 6
    assert orch._fanout_obstacles()['b'] == 'OFF_PAD_PROTECTED'
    orch.drones['b'].rx_age_s = lambda kind: 999.
    assert orch._fanout_obstacles()['b'] == 'EMERGENCY_PROTECTED'
    assert 'stale' in orch._fanout_recovery_leg_guard('a', (100., 0., 0.), [])


def test_never_launched_parked_excluded_and_other_vehicles_recover():
    orch, commands = fake_recovery()
    orch._launched_vehicles = {'a', 'c'}
    state = orch.drones['b'].state
    state.armed = False
    state.relative_altitude_m = 0.
    state.local_x_m, state.local_y_m = orch.fleet_identities[1].pad
    assert orch._fanout_obstacles()['b'] == 'PARKED_NEVER_LAUNCHED'
    asyncio.run(orch._recover_fanout_search(['a', 'c']))
    assert not any(n == 'b' for n, op in commands)
    assert [n for n, op in commands if op == 'land'] == ['a', 'c']


def test_mid_climb_is_held_and_returned():
    orch, commands = fake_recovery()
    orch._launched_vehicles = set('abc')
    state = orch.drones['c'].state
    state.relative_altitude_m = 4.
    state.local_x_m, state.local_y_m = orch.fleet_identities[2].pad
    asyncio.run(orch._recover_fanout_search(list('abc')))
    assert ('c', 'hold') in commands and ('c', 'land') in commands


def test_isolated_descent_blocks_then_own_pad_disarm_releases_queue():
    orch, commands = fake_recovery()
    orch._launched_vehicles = set('abc')
    orch.vehicle_outcomes = {'b': 'AUTOPILOT_LAND'}
    state = orch.drones['b'].state
    state.local_x_m, state.local_y_m = orch.fleet_identities[1].pad
    original = orch._fanout_recovery_leg_guard
    def guard(name, target, holders, **kwargs):
        if state.armed:
            return 'emergency obstacle clearance'
        return original(name, target, holders, **kwargs)
    orch._fanout_recovery_leg_guard = guard
    async def run():
        task = asyncio.create_task(orch._recover_fanout_search(['a', 'c']))
        await asyncio.sleep(.03)
        assert not any(op == 'land' for _, op in commands)
        assert ('a', 'hold') in commands and ('c', 'hold') in commands
        state.armed = False
        state.relative_altitude_m = 0.
        await asyncio.wait_for(task, 1)
    asyncio.run(run())
    assert orch._fanout_obstacles()['b'] == 'ON_OWN_PAD_RECOVERED'
    assert [n for n, op in commands if op == 'land'] == ['a', 'c']
    assert not any(n == 'b' or op in ('forced_land', 'land_if_open_ground') for n, op in commands)


def test_off_pad_obstacle_warns_and_recovery_continues(caplog):
    orch, commands = fake_recovery()
    orch._launched_vehicles = set('abc')
    orch.vehicle_outcomes = {'b': 'AUTOPILOT_LAND'}
    state = orch.drones['b'].state
    state.armed = False
    state.relative_altitude_m = 0.
    state.local_x_m, state.local_y_m = 6., 0.
    assert orch._fanout_obstacles()['b'] == 'OFF_PAD_PROTECTED'
    async def run():
        task = asyncio.create_task(orch._recover_fanout_search(['a', 'c']))
        await asyncio.sleep(.15)
        assert ('c', 'land') in commands
        assert ('a', 'land') in commands
        assert 'emergency obstacle clearance' in caplog.text
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
    asyncio.run(run())
    assert not any(op in ('forced_land', 'land_if_open_ground') for _, op in commands)


def test_official_pads_airborne_and_off_pad_clearance(caplog):
    orch, _ = fake_recovery()
    orch._launched_vehicles = set('abc')
    orch.vehicle_outcomes = {'b': 'AUTOPILOT_LAND'}
    for identity, pad in zip(orch.fleet_identities, [(-606., -15.), (-606., -9.), (-606., -3.)]):
        identity.pad = pad
    orch.config.safety.geofence.min_x_m = -1000
    state = orch.drones['b'].state
    state.local_x_m, state.local_y_m, state.relative_altitude_m = -606., -9., 10.
    mover = orch.drones['a'].state
    mover.local_x_m, mover.local_y_m, mover.relative_altitude_m = -565., -40., 15.
    mover.velocity_ned = (0., 0., 0.)
    assert orch._fanout_recovery_leg_guard('a', (-606., -15., 0.), []) is None
    assert 'emergency obstacle clearance' in caplog.text
    state.armed = False
    state.relative_altitude_m = 0.
    state.local_x_m, state.local_y_m = -600., -30.
    assert orch._fanout_obstacles()['b'] == 'OFF_PAD_PROTECTED'
    assert orch._fanout_recovery_leg_guard('a', (-606., -15., 0.), []) is None
    assert 'emergency obstacle clearance' in caplog.text


def test_battery_emergency_action_still_uses_existing_command():
    from types import SimpleNamespace as NS
    from uavx.safety.failsafe_policy import FailsafeAction
    orch, commands = fake_recovery()
    orch._fanout_launch_started = True
    orch._guidance_suspended = set()
    orch._hop_recovery_required = {}
    orch._hop_emergency_landing = {}
    orch.landing_scheduler = None
    orch.drones['c'].rts_requested = False
    orch._hop_safety_event = lambda *args, **kwargs: None
    decision = NS(action=FailsafeAction.FORCED_LAND, events=[], detail='critical battery')
    asyncio.run(orch._apply_hop_failsafe('c', orch.drones['c'], decision, True))
    assert commands == [('c', 'forced_land')]
    assert orch._fanout_obstacles()['c'] == 'EMERGENCY_PROTECTED'


def test_smoke03_async_emergency_descent_and_serial_own_pad_fanin():
    asyncio.run(_smoke03_fanin(off_pad=False))


def test_smoke03_off_pad_emergency_preserves_descent_clearance():
    asyncio.run(_smoke03_fanin(off_pad=True))


async def _smoke03_fanin(off_pad):
    orch, commands = fake_recovery()
    orch._mission_phase = 'TAKEOFF'
    orch._fanout_launch_started = True
    orch._launched_vehicles = set('abc')
    orch.vehicle_outcomes = {'b': 'AUTOPILOT_LAND'}
    pads = [(-606., -15.), (-606., -9.), (-606., -3.)]
    for identity, pad in zip(orch.fleet_identities, pads):
        identity.pad = pad
    orch.config.safety.geofence.min_x_m = -1000
    orch.staged_holding_points = {'a': (-550., -80.), 'b': pads[1], 'c': (-550., 60.)}
    for name, xy in [('a', (-550., -80.)), ('c', (-550., 60.))]:
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m = xy
        state.relative_altitude_m = 15.
        state.velocity_ned = (0., 0., 0.)
    emergency = orch.drones['b'].state
    emergency.local_x_m, emergency.local_y_m = pads[1]
    emergency.relative_altitude_m = 10.
    original = orch._dispatch
    landing_active = False
    async def dispatch(name, op, owner, *args):
        nonlocal landing_active
        if op == 'land':
            assert not emergency.armed and not landing_active
            landing_active = True
            await asyncio.sleep(.005)
            result = await original(name, op, owner, *args)
            landing_active = False
            return result
        return await original(name, op, owner, *args)
    orch._dispatch = dispatch
    task = asyncio.create_task(orch._recover_fleet_staggered(['a', 'c']))
    try:
        for altitude in (8., 5., 2.):
            emergency.relative_altitude_m = altitude
            await asyncio.sleep(.01)
            assert ('a', 'hold') in commands and ('c', 'hold') in commands
            assert not any(op == 'land' for _, op in commands)
        emergency.local_x_m += 5. if off_pad else 0.
        emergency.relative_altitude_m, emergency.armed = 0., False
        if off_pad:
            await asyncio.sleep(.15)
            assert orch._fanout_obstacles()['b'] == 'OFF_PAD_PROTECTED'
            assert sorted(name for name, op in commands if op == 'land') == ['a', 'c']
            for name, pad in zip(('a', 'c'), (pads[0], pads[2])):
                assert orch._fanout_recovery_leg_guard(name, (*pad, 0.), []) is None
        else:
            await asyncio.wait_for(task, 2.)
            assert orch._fanout_obstacles()['b'] == 'ON_OWN_PAD_RECOVERED'
            assert sorted(name for name, op in commands if op == 'land') == ['a', 'c']
            assert all(not orch.drones[n].state.armed and
                       math.dist((orch.drones[n].state.local_x_m, orch.drones[n].state.local_y_m),
                                 orch._fanout_pad_landings[n]) < .01 for n in 'ac')
        assert not any(name == 'b' for name, _ in commands)
    finally:
        if not task.done():
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
