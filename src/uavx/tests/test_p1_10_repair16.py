import asyncio
import math
from types import SimpleNamespace as NS

from uavx.coordinates import gps_to_local_xy
from uavx.flight.staged_geometry import _point_segment
from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_blocked_holders_release_westbound_without_waiting_for_climb():
    orch, commands = fake_recovery()
    fence = orch.config.safety.geofence
    fence.min_x_m, fence.max_x_m = -650, 520
    fence.min_y_m, fence.max_y_m = -520, 520
    fence.max_alt_m = orch.config.flight_backend.max_altitude_m = 40
    orch.fleet_safety_cfg.max_layer_alt_m = 40
    orch.fleet_identities = [NS(name='2', sysid=3, pad=(-606., 24.)),
                             NS(name='3', sysid=4, pad=(-606., 36.))]
    orch.drones = {}
    for name, x, y, battery in [('2', -491.3, 30.1, 25), ('3', -463.8, 30., 30)]:
        state = NS(armed=True, local_x_m=x, local_y_m=y, relative_altitude_m=15.,
                   velocity_ned=(0., 0., 0.), gps_fix_type='FIX_3', battery_percentage=battery)
        orch.drones[name] = NS(state=state, iface=NS(failsafe_log=[]), rx_age_s=lambda k: .01)
    orch.staged_holding_points = {}
    original = orch._dispatch
    minimum = [float('inf')]
    async def dispatch(name, op, owner, *args):
        if op == 'goto_location':
            st = orch.drones[name].state
            target = (*gps_to_local_xy(*args[:2]), args[2])
            # Reproduce the flight's unsuccessful advisory holder climbs.
            if abs(target[0] - st.local_x_m) < .1 and abs(target[1] - st.local_y_m) < .1 and target[2] > 30:
                return False
            for other, drone in orch.drones.items():
                if other != name and drone.state.armed:
                    p = drone.state
                    minimum[0] = min(minimum[0], _point_segment((p.local_x_m, p.local_y_m, p.relative_altitude_m),
                        (st.local_x_m, st.local_y_m, st.relative_altitude_m), target))
        return await original(name, op, owner, *args)
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['2', '3']), 5))
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
    assert getattr(orch, '_termination_reason', None) != 'SAFETY_RECOVERY_STALLED'
    assert [n for n, op in commands if op == 'land'] == ['2', '3']
    assert all(not d.state.armed for d in orch.drones.values())
    assert minimum[0] >= 20
    assert len(commands) < 50


def test_crossing_holders_split_before_release():
    orch, commands = fake_recovery()
    fence = orch.config.safety.geofence
    fence.min_x_m, fence.max_x_m = -650, 520
    fence.min_y_m, fence.max_y_m = -520, 520
    fence.max_alt_m = orch.config.flight_backend.max_altitude_m = 40
    orch.fleet_safety_cfg.max_layer_alt_m = 40
    orch._predictive_warn = lambda: True
    pads = {'2': (-430., 30.), '3': (-530., 30.)}
    orch.fleet_identities = [NS(name=n, sysid=i + 3, pad=pads[n]) for i, n in enumerate(('2', '3'))]
    orch.drones = {}
    for name, x, battery in [('2', -491.3, 25), ('3', -469.8, 30)]:
        state = NS(armed=True, local_x_m=x, local_y_m=30., relative_altitude_m=15.,
                   velocity_ned=(0., 0., 0.), gps_fix_type='FIX_3', battery_percentage=battery)
        orch.drones[name] = NS(state=state, iface=NS(failsafe_log=[]), rx_age_s=lambda k: .01)
    orch.staged_holding_points = {}
    orch._plan_recovery_release_wave = lambda remaining, fleet, ground_completed, **kw: [
        (n, pads[n], 0.) for n in sorted(remaining)]
    original = orch._dispatch
    minimum = [float('inf')]
    async def dispatch(name, op, owner, *args):
        if op == 'goto_location':
            st = orch.drones[name].state
            target = (*gps_to_local_xy(*args[:2]), args[2])
            for other, drone in orch.drones.items():
                if other != name and drone.state.armed:
                    p = drone.state
                    minimum[0] = min(minimum[0], _point_segment((p.local_x_m, p.local_y_m, p.relative_altitude_m),
                        (st.local_x_m, st.local_y_m, st.relative_altitude_m), target))
        return await original(name, op, owner, *args)
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['2', '3']), 5))
    evidence = orch.safety_timeline['fanout_recovery']
    assert evidence['status'] == 'COMPLETED'
    assert any(e['event'] == 'HOLDER_LAYER_SPLIT' and e['uav'] == '3' for e in evidence['events'])
    assert [n for n, op in commands if op == 'land'] == ['2', '3']
    assert minimum[0] >= 20
