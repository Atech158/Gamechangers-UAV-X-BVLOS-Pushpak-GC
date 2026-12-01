import asyncio
import time
from types import SimpleNamespace as NS

from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_adjacent_pad_waits_for_live_clearance_and_stop():
    async def run(stop=False):
        orch, commands = fake_recovery()
        orch.drones = {n: orch.drones[n] for n in 'ab'}
        a, b = (orch.drones[n].state for n in 'ab')
        a.local_x_m, a.local_y_m, a.relative_altitude_m = -612, -3, 15
        b.local_x_m, b.local_y_m, b.relative_altitude_m, b.armed = -612, 3, 0, False
        orch.climb_status = {'a': 'CLIMBING'}
        orch._tick_s = lambda: .001
        orch._progress_stopped = lambda: stop_flag[0]
        orch._fanout_search_enabled = lambda: False
        orch.altitude_plan = NS(lock=lambda n: None, altitude=lambda n: 15)
        orch.config.logging = NS(telemetry_rate_hz=50)
        orch.fleet_safety_cfg.climb_timeout_wall_s = 1
        async def tick(_):
            await asyncio.sleep(0)
        orch._takeoff_safety_tick = tick
        entry = NS(start_s=0, trajectory=NS(points=[NS(position=(-612, 3, 0))]))
        stop_flag = [False]
        task = asyncio.create_task(orch._fly_fanout_vehicle('b', entry, time.monotonic()))
        await asyncio.sleep(.02)
        assert ('b', 'takeoff') not in commands
        if stop:
            stop_flag[0] = True
            assert not await asyncio.wait_for(task, 1)
            assert ('b', 'takeoff') not in commands
        else:
            a.local_x_m = -580
            assert await asyncio.wait_for(task, 1)
            assert ('b', 'takeoff') in commands
    asyncio.run(run())
    asyncio.run(run(stop=True))


def test_partial_launch_recovers_aircraft_with_parked_fleet():
    orch, commands = fake_recovery()
    orch.config.safety.geofence.min_x_m = -650
    orch.fleet_identities = [NS(name=str(i), sysid=i + 1, pad=(-612., (i - 4.5) * 6)) for i in range(10)]
    orch.drones = {}
    for identity in orch.fleet_identities:
        x, y = identity.pad
        state = NS(armed=False, local_x_m=x, local_y_m=y, relative_altitude_m=0.,
                   velocity_ned=(0., 0., 0.), gps_fix_type='FIX_3')
        orch.drones[identity.name] = NS(state=state, iface=NS(failsafe_log=[]), rx_age_s=lambda k: .01)
    airborne = orch.drones['8'].state
    airborne.local_x_m, airborne.local_y_m, airborne.relative_altitude_m, airborne.armed = -595, -6, 15, True
    orch._launched_vehicles = {'8'}
    orch.staged_holding_points = {'8': (-595, -6)}
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['8']), 2))
    assert ('8', 'land') in commands
    assert not airborne.armed and airborne.relative_altitude_m == 0
    evidence = orch.safety_timeline['fanout_recovery']
    assert evidence['status'] == 'COMPLETED'
    assert not any('fleet identities or parked-aircraft telemetry not verified' in e.get('reason', '') for e in evidence['events'])
