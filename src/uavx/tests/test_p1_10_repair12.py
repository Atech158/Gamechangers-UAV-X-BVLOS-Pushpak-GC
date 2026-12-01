import math
from types import SimpleNamespace as NS

from uavx.swarm_orchestrator import SwarmOrchestrator


def test_live_wave_pads_have_thirty_metre_margin():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config = NS(safety=NS(min_separation_m=20.0))
    orch.battery_rth_threshold_pct = 20.0
    orch.battery_critical_rth_uavs = set()
    orch.parked_identities = []
    pads = [(6*x, 6*y) for x in range(4) for y in range(6)]
    fleet = {str(i): NS(name=str(i), sysid=i, pad=pad) for i, pad in enumerate(pads)}
    orch.drones = {str(i): NS(state=NS(local_x_m=-100., local_y_m=40.*i,
                    battery_percentage=40., armed=True)) for i in range(3)}
    wave = orch._plan_recovery_release_wave(set(orch.drones), fleet, set())
    assert len(wave) >= 2
    assert all(math.dist(a[1], b[1]) >= 30 for i, a in enumerate(wave) for b in wave[i+1:])


def test_disarmed_off_pad_does_not_abort_other_recoveries():
    import asyncio
    from uavx.tests.test_p1_10_serial_recovery import fake_recovery

    orch, commands = fake_recovery()
    orch.drones['a'].state.armed = False
    orch.drones['a'].state.relative_altitude_m = 0.
    orch.drones['a'].state.velocity_ned = (0., 0., 0.)
    orch._termination_reason = None
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 2.))
    assert {n for n, op in commands if op == 'land'} == {'b', 'c'}
    assert all(not drone.state.armed for drone in orch.drones.values())
    assert orch._termination_reason != 'RECOVERY_UNCONFIRMED'
    assert any(e.get('event') == 'DISARMED_UNCONFIRMED' and e.get('uav') == 'a'
               for e in orch.safety_timeline['fanout_recovery']['events'])
