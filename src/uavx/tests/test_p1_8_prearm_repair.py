import asyncio
from types import SimpleNamespace as NS

import pytest

from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.telemetry.fleet_telemetry_log import sample_vehicle


def setup_guard(tmp_path):
    o = object.__new__(SwarmOrchestrator)
    st = NS(armed=False, local_x_m=2., local_y_m=3., relative_altitude_m=0., roll_deg=1., pitch_deg=2., yaw_deg=180., velocity_ned=(0., 0., 0.), flight_mode='GUIDED')
    iface = NS(companion_heartbeats_sent=1, gcs_failsafe_active=None, landed_state_raw=1, companion_lease_ok=True)
    d = NS(state=st, iface=iface, sim_time_s=0., rx_age_s=lambda k: .1)
    o.drones = {'a': d}
    o.fleet_identities = [NS(name='a', pad=(2., 3.))]
    o.short_hop = NS(rtl_pad_tolerance_m=2.)
    o.config = NS(flight_backend=NS(companion_heartbeat_sysid=250))
    o._lease_task = NS(done=lambda: False)
    o.flight_logger = NS(telemetry_log_path=tmp_path/'flight_telemetry.log')
    o._tick_s = lambda: .1
    return o, d


@pytest.mark.parametrize('failure', [None, 'tilt', 'pad', 'stale', 'failsafe'])
def test_prearm_pass_and_refusal(tmp_path, monkeypatch, failure):
    o, d = setup_guard(tmp_path)
    if failure == 'tilt': d.state.roll_deg = 6.
    if failure == 'pad': d.state.local_x_m = 8.
    if failure == 'stale': d.rx_age_s = lambda k: 10.
    if failure == 'failsafe': d.iface.gcs_failsafe_active = True
    async def advance(_):
        d.sim_time_s += 1
        d.iface.companion_heartbeats_sent += 1
    monkeypatch.setattr(asyncio, 'sleep', advance)
    ok, reason = asyncio.run(o._prearm_pad_guard('a'))
    assert ok == (failure is None), reason
    text = o.flight_logger.telemetry_log_path.read_text()
    assert 'PRE-ARM/TAKEOFF roll=' in text and 'pad=' in text and 'landed_state=1' in text


def test_prearm_hold_then_retry(tmp_path, monkeypatch):
    o, d = setup_guard(tmp_path)
    d.state.roll_deg = 8.
    d.iface.gcs_failsafe_active = True
    async def advance(_):
        d.sim_time_s += 1
        d.iface.companion_heartbeats_sent += 1
        if d.sim_time_s == 3:
            d.state.roll_deg = 0.
            d.iface.gcs_failsafe_active = False
    monkeypatch.setattr(asyncio, 'sleep', advance)
    assert asyncio.run(o._prearm_pad_guard('a'))[0]
    assert d.sim_time_s >= 13


def test_attitude_csv_columns():
    st = NS(local_x_m=0., local_y_m=0., relative_altitude_m=0., roll_deg=1.2, pitch_deg=-2.3, armed=False, flight_mode='LAND', battery_percentage=90., gps_fix_type='FIX_3', velocity_ned=(0.,0.,0.))
    b = NS(state=st, iface=NS(_target_system=1), uav_id='a', rx_age_s=lambda k: .1)
    row = sample_vehicle('a', 1, b, 'PRE_TAKEOFF', 'HOLD')
    assert (row['roll_deg'], row['pitch_deg'], row['attitude_age_s']) == (1.2, -2.3, .1)
