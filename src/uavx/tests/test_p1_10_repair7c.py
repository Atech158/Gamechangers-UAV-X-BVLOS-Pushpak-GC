import asyncio
import math
import time
from types import SimpleNamespace

from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_smoke06_tiers_resolve_crossing():
    orch, commands = fake_recovery()
    orch.fleet_identities[0].pad = (-606., -15.)
    orch.fleet_identities[1].pad = (-606., -9.)
    orch.fleet_identities[2].pad = (-606., -3.)
    orch.config.safety.geofence.min_x_m = -1000.
    orch.battery_critical_rth_uavs = {'b'}
    a, b = (orch.drones[n].state for n in 'ab')
    a.local_x_m, a.local_y_m = -565.4, -18.07
    b.local_x_m, b.local_y_m = -523.9, -16.
    a.velocity_ned = b.velocity_ned = (0., 0., 0.)
    c = orch.drones['c'].state
    c.local_x_m, c.local_y_m = -400., 100.
    c.velocity_ned = (0., 0., 0.)
    original = orch._dispatch
    distances = []
    async def dispatch(n, op, owner, *args):
        moving = orch.drones[n].state
        before = (moving.local_x_m, moving.local_y_m, moving.relative_altitude_m)
        result = await original(n, op, owner, *args)
        if moving.armed:
            after = (moving.local_x_m, moving.local_y_m, moving.relative_altitude_m)
            for other_name in set('abc') - {n}:
                other = orch.drones[other_name].state
                if not other.armed:
                    continue
                peer = (other.local_x_m, other.local_y_m, other.relative_altitude_m)
                for i in range(101):
                    point = tuple(x + (y - x) * i / 100 for x, y in zip(before, after))
                    distances.append(math.dist(point, peer))
        return result
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(['a', 'b', 'c']), 2.))
    assert min(distances) >= 20.
    assert not a.armed and not b.armed
    lands = [n for n, op in commands if op == 'land']
    assert lands[0] == 'b' and set(lands) == set('abc')
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'


def test_stall_escalates_once_then_exits_safety(caplog):
    orch, _ = fake_recovery()
    orch.fleet_safety_cfg.recovery_stall_timeout_s = .01
    class SimDrone(SimpleNamespace):
        @property
        def sim_time_s(self):
            return time.monotonic()
    orch.drones = {n: SimDrone(**vars(d)) for n, d in orch.drones.items()}
    orch._fanout_recovery_leg_guard = lambda *args, **kwargs: 'blocked'
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(list('abc')), 1.))
    evidence = orch.safety_timeline['fanout_recovery']
    assert [e['event'] for e in evidence['events']].count('ESCALATION') == 1
    assert evidence['status'] == 'SAFETY'
    assert orch._termination_reason == 'SAFETY_RECOVERY_STALLED'
    assert caplog.text.count('ESCALATION:') == 1
