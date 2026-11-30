import asyncio

from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_three_aircraft_use_two_lanes_under_40m_ceiling():
    orch, _ = fake_recovery()
    orch.fleet_safety_cfg.max_layer_alt_m = 40
    orch.config.safety.geofence.max_alt_m = 40
    orch.config.flight_backend.max_altitude_m = 40
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 2))
    evidence = orch.safety_timeline['fanout_recovery']
    assert evidence['status'] == 'COMPLETED'
    assert set(evidence['tiers'].values()) == {39.5}
    assert all(e['target'][2] == 14.5 for e in evidence['events'] if e['event'] == 'LEG_STARTED')


def test_fresh_armed_pad_touchdown_is_disarmed():
    orch, commands = fake_recovery()
    original = orch._dispatch
    async def dispatch(name, op, owner, *args):
        if name == 'a' and op == 'land':
            commands.append((name, op))
            orch.drones[name].state.relative_altitude_m = 0
            return True
        if name == 'a' and op == 'disarm':
            commands.append((name, op))
            orch.drones[name].state.armed = False
            return True
        return await original(name, op, owner, *args)
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 2))
    assert commands.index(('a', 'disarm')) < commands.index(('b', 'land'))
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'


def test_battery_priority_returns_first_in_low_lane():
    orch, commands = fake_recovery()
    orch.battery_critical_rth_uavs = {'b'}
    orch.fleet_safety_cfg.max_layer_alt_m = 40
    orch.config.safety.geofence.max_alt_m = 40
    orch.config.flight_backend.max_altitude_m = 40
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 2))
    assert [n for n, op in commands if op == 'land'][0] == 'b'
    assert all(e['target'][2] == 14.5 for e in orch.safety_timeline['fanout_recovery']['events']
               if e['event'] == 'LEG_STARTED' and e['uav'] == 'b')
