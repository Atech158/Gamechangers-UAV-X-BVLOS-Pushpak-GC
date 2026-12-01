import asyncio
import math
from types import SimpleNamespace as NS

from uavx.coordinates import gps_to_local_xy
from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_stageb14_boxed_holders_recover_on_pads():
    orch, commands = fake_recovery()
    fence = orch.config.safety.geofence
    fence.min_x_m, fence.max_x_m = -650, 520
    fence.min_y_m, fence.max_y_m = -520, 520
    fence.max_alt_m = orch.config.flight_backend.max_altitude_m = 40
    orch.fleet_safety_cfg.max_layer_alt_m = 40
    positions = [(-551.76, 30, 15), (-518.76, 30, 15), (-491.26, 30, 15),
                 (-463.76, 30, 15), (-436.26, 30, 15), (-408.76, 30, 15),
                 (-381.26, 30, 15), (-348.26, 30, 15), (-603.11, 0, 15),
                 (-515.82, 0, 36.98)]
    names = [str(i) for i in range(10)]
    orch.fleet_identities = [NS(name=n, sysid=i + 1, pad=(-612., (i - 4.5) * 6))
                             for i, n in enumerate(names)]
    orch.drones = {}
    for n, (x, y, z) in zip(names, positions):
        state = NS(armed=True, local_x_m=x, local_y_m=y, relative_altitude_m=z,
                   velocity_ned=(0., 0., 0.), gps_fix_type='FIX_3')
        orch.drones[n] = NS(state=state, iface=NS(failsafe_log=[]), rx_age_s=lambda k: .01)
    orch.staged_holding_points = {}
    original = orch._dispatch
    minimum = [float('inf')]
    async def dispatch(n, op, owner, *args):
        if op == 'goto_location':
            st = orch.drones[n].state
            start = (st.local_x_m, st.local_y_m, st.relative_altitude_m)
            target = (*gps_to_local_xy(*args[:2]), args[2])
            for other, drone in orch.drones.items():
                if other == n or not drone.state.armed:
                    continue
                point = (drone.state.local_x_m, drone.state.local_y_m, drone.state.relative_altitude_m)
                from uavx.flight.staged_geometry import _point_segment
                minimum[0] = min(minimum[0], _point_segment(point, start, target))
        result = await original(n, op, owner, *args)
        return result
    orch._dispatch = dispatch
    asyncio.run(asyncio.wait_for(orch._recover_fanout_search(names), 5))
    assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
    assert getattr(orch, '_termination_reason', None) != 'SAFETY_RECOVERY_STALLED'
    assert all(not orch.drones[n].state.armed for n in names)
    assert sum(op == 'land' for _, op in commands) == 10
    assert minimum[0] >= 20
