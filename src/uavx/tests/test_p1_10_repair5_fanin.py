import asyncio
import math

import pytest

from uavx.safety.failsafe_policy import FailsafeAction, FailsafeEvent, FailsafeSupervisor
from uavx.tests.test_p1_10_serial_recovery import fake_recovery
from uavx.tests.test_phase2d_fix_failsafe import inputs


def test_smoke04_pad_landing_then_serial_recovery():
    orch, commands = fake_recovery()
    pads = [(-606., -15.), (-606., -9.), (-606., -3.)]
    for identity, pad in zip(orch.fleet_identities, pads):
        identity.pad = pad
    orch.config.safety.geofence.min_x_m = -1000
    orch._flight_airborne_seen = set('abc')
    for name, xy in [('a', (-565.37, -17.967)), ('b', (-523.92, -17.67)), ('c', (-606.08, -3.))]:
        state = orch.drones[name].state
        state.local_x_m, state.local_y_m = xy
        state.velocity_ned = (0., 0., 0.)
    original = orch._dispatch
    supervisor = FailsafeSupervisor()
    async def dispatch(name, op, owner, *args):
        if op == 'land' and name == 'c':
            commands.append((name, op))
            orch.drones[name].iface._mission_land_mode_requested = True
            # The live interface observes LAND while the blocking land call is in progress.
            assert supervisor.evaluate(inputs(mode='LAND', mission_pad_land=True)).action == FailsafeAction.CONTINUE
            await asyncio.sleep(.003)
            state = orch.drones[name].state
            state.local_x_m, state.local_y_m = -606.03, -3.
            state.relative_altitude_m, state.armed = .03, False
            await asyncio.sleep(.003)
            return True
        return await original(name, op, owner, *args)
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 2.))
    lands = [name for name, op in commands if op == 'land']
    assert lands[0] == 'c' and set(lands) == set('abc')
    c_landed = next(i for i, e in enumerate(orch.safety_timeline['fanout_recovery']['events']) if e.get('uav') == 'c' and e['event'] == 'LANDED_DISARMED')
    a_transit = next(i for i, e in enumerate(orch.safety_timeline['fanout_recovery']['events']) if e.get('uav') == 'a' and e['event'] == 'LEG_STARTED')
    assert c_landed < a_transit
    events = orch.safety_timeline['fanout_recovery']['events']
    assert all(not orch.drones[n].state.armed and math.dist(
        (orch.drones[n].state.local_x_m, orch.drones[n].state.local_y_m),
        orch._fanout_pad_landings[n]) <= 2 for n in 'abc')
    assert all(math.dist(orch._fanout_pad_landings[n], xy) > 2 for n, xy in
               [('a', (-565.37, -17.967)), ('b', (-523.92, -17.67))])
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'


@pytest.mark.parametrize('mode,mission_pad_land', [('LAND', False), ('LOITER', True)])
def test_external_mode_change_remains_takeover(mode, mission_pad_land):
    decision = FailsafeSupervisor().evaluate(inputs(mode=mode, mission_pad_land=mission_pad_land))
    assert decision.action == FailsafeAction.OPERATOR_TAKEOVER
    assert FailsafeEvent.OPERATOR_TAKEOVER in decision.events


def test_mode_attribution_requires_active_pad_command_and_interface_request():
    orch, _ = fake_recovery()
    drone = orch.drones['c']
    drone.state.flight_mode = 'LAND'
    drone.state.battery_percentage = 90.
    drone.rts_requested = False
    orch._fanout_pad_landings = {'c': orch.fleet_identities[2].pad}
    orch._fanout_active_pad_landings = {'c'}
    supervisor = FailsafeSupervisor()
    assert supervisor.evaluate(orch._failsafe_inputs(drone, 0., 0.)).action == FailsafeAction.OPERATOR_TAKEOVER
    drone.iface._mission_land_mode_requested = True
    assert FailsafeSupervisor().evaluate(orch._failsafe_inputs(drone, 0., 0.)).action == FailsafeAction.CONTINUE
    orch._fanout_active_pad_landings.clear()
    assert FailsafeSupervisor().evaluate(orch._failsafe_inputs(drone, 0., 0.)).action == FailsafeAction.OPERATOR_TAKEOVER


def test_fanin_progress_requires_fresh_commanded_own_pad_descent():
    orch, _ = fake_recovery()
    drone = orch.drones['c']
    pad = orch.fleet_identities[2].pad
    drone.state.local_x_m, drone.state.local_y_m = pad
    drone.state.relative_altitude_m = 9.
    drone.state.armed = True
    drone.state.flight_mode = 'LAND'
    drone.iface._mission_land_mode_requested = True
    orch._fanout_active_pad_landings = {'c'}
    orch._fanout_pad_landings = {'c': pad}
    assert orch._fanin_descent_progress('c', 10.) == 9.
    assert orch._fanin_descent_progress('c', 9.) is None
    drone.state.local_x_m += 10.
    assert orch._fanin_descent_progress('c', 10.) is None


@pytest.mark.parametrize('stale,offset', [(True, 0.03), (False, 5.)])
def test_unconfirmed_disarm_allows_remaining_recovery(stale, offset):
    orch, commands = fake_recovery()
    orch._flight_airborne_seen = set('abc')
    state = orch.drones['c'].state
    state.local_x_m, state.local_y_m = orch.fleet_identities[2].pad
    original = orch._dispatch
    async def dispatch(name, op, owner, *args):
        if name == 'c' and op == 'hold':
            state.armed, state.relative_altitude_m = False, 0.
            state.local_x_m += offset
            if stale:
                orch.drones['c'].rx_age_s = lambda kind: 100.
            return False
        return await original(name, op, owner, *args)
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 1.))
    evidence = orch.safety_timeline['fanout_recovery']
    assert evidence['status'] == 'RECOVERY_UNCONFIRMED'
    assert any(e.get('event') == 'DISARMED_UNCONFIRMED' and e.get('uav') == 'c' for e in evidence['events'])
    assert {name for name, op in commands if op == 'land'} == {'a', 'b'}


def test_land_attribution_does_not_survive_intervening_mode_change():
    supervisor = FailsafeSupervisor()
    assert supervisor.evaluate(inputs(mode='LAND', mission_pad_land=True)).action == FailsafeAction.CONTINUE
    assert supervisor.evaluate(inputs(mode='GUIDED', mission_pad_land=True)).action == FailsafeAction.OPERATOR_TAKEOVER
    assert supervisor.evaluate(inputs(mode='LAND', mission_pad_land=True)).action == FailsafeAction.OPERATOR_TAKEOVER
