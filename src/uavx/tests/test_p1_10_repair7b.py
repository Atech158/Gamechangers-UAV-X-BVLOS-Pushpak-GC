import pytest

from uavx.tests.test_oa04_flight_integrity import monitor
from uavx.tests.test_p1_10_serial_recovery import fake_recovery


def test_smoke06_corridor_is_blocked():
    orch, _ = fake_recovery()
    orch.config.safety.geofence.min_x_m = -1000
    a, b, c = (orch.drones[n].state for n in 'abc')
    a.local_x_m, a.local_y_m = -565.4, -18.1
    b.local_x_m, b.local_y_m = -523.9, -16.6
    c.armed, c.relative_altitude_m = False, 0.
    a.velocity_ned = b.velocity_ned = (0., 0., 0.)
    assert 'corridor clearance' in orch._fanout_recovery_leg_guard('b', (-606., -9., 15.), ['a'])


@pytest.mark.parametrize('age,offset,stops_expected', [(0.1, 0.03, False), (100., 0.03, True), (0.1, 5., True)])
def test_mission_land_touchdown_requires_fresh_own_pad(age, offset, stops_expected):
    orch, drone, events, stops = monitor('RECOVERY')
    orch._flight_integrity_tick()
    orch._fanout_pad_landings = {'u': (0., 0.)}
    drone.state.local_x_m = offset
    drone.state.relative_altitude_m = 0.
    drone.iface.landed_state_raw = 1
    drone.rx_age_s = lambda kind: age if kind == 'position' else 0.1
    orch._flight_integrity_tick()
    assert bool(stops) is stops_expected
