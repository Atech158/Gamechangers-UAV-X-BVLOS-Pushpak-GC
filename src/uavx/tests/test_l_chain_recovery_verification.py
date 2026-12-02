import asyncio
import math
from types import SimpleNamespace as NS

import pytest

from uavx.swarm_orchestrator import SwarmOrchestrator, _FanInVerificationBlocked
from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def setup_fleet(count):
    orch, commands = fake_recovery()
    orch.config.strategy = NS(name='l_chain')
    orch.fleet_identities = [NS(name=str(i), sysid=i + 1, pad=(i * 100., 0.)) for i in range(count)]
    orch.drones = {}
    for v in orch.fleet_identities:
        state = NS(armed=False, in_air=False, local_x_m=v.pad[0], local_y_m=0., relative_altitude_m=0.,
                   velocity_ned=(0., 0., 0.), gps_fix_type='FIX_3')
        orch.drones[v.name] = NS(state=state, iface=NS(failsafe_log=[], _target_system=v.sysid,
                                                        _target_component=1), rx_age_s=lambda k: .01)
    for name in ('0', '1'):
        state = orch.drones[name].state
        state.armed, state.relative_altitude_m, state.local_y_m = True, 15., 30.
    orch.staged_holding_points = {v.name: (v.pad[0], 30.) for v in orch.fleet_identities}
    return orch, commands


def test_two_selected_aircraft_recover_to_own_pads():
    orch, commands = setup_fleet(2)
    # The configuration may contain fourteen pads; the selected manifest has two identities.
    orch.config.fleet = [NS(pad=(i * 100., 0.)) for i in range(14)]
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['1', '0']), 2))
    assert {n for n, op in commands if op == 'land'} == {'0', '1'}
    assert all(math.dist((orch.drones[v.name].state.local_x_m, orch.drones[v.name].state.local_y_m), v.pad) < .01
               for v in orch.fleet_identities)
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'


def test_active_parked_stale_telemetry_blocks():
    orch, commands = setup_fleet(14)
    orch.parked_identities = orch.fleet_identities[2:]
    orch.drones['2'].rx_age_s = lambda k: 100.
    with pytest.raises(_FanInVerificationBlocked):
        asyncio.run(orch._recover_fanout_search_tiered(['0', '1']))
    assert not any(op in ('goto_location', 'land') for _, op in commands)


def test_airborne_unverified_identity_blocks():
    orch, commands = setup_fleet(2)
    orch._commandable = lambda name: SwarmOrchestrator._commandable(orch, name)
    orch.drones['1'].iface._target_system = 99
    async def run():
        task = asyncio.create_task(orch._recover_fanout_search(['0', '1']))
        await asyncio.sleep(.05)
        assert not any(op in ('goto_location', 'land') for _, op in commands)
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
    asyncio.run(run())


def test_rotation_keeps_airborne_peer_as_verified_holder():
    orch, commands = setup_fleet(2)
    orch._commandable = lambda name: SwarmOrchestrator._commandable(orch, name)
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['0']), 2))
    assert ('0', 'land') in commands
    assert ('1', 'land') not in commands
    assert orch.drones['1'].state.armed
