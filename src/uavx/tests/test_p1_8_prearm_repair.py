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


def test_real_config_guard_ready_tilt_and_exception(tmp_path, monkeypatch, caplog):
    from uavx.tests.test_p1_8_route_mode import construct
    caplog.set_level("INFO")
    o = construct(tmp_path)
    async def confirmed(_):
        return True
    o._prearm_param_check = confirmed
    assert o.short_hop is None
    vehicle = o.fleet_identities[0]
    st = NS(armed=False, local_x_m=vehicle.pad[0], local_y_m=vehicle.pad[1],
            relative_altitude_m=0., roll_deg=0., pitch_deg=0., yaw_deg=0.,
            velocity_ned=(0., 0., 0.), flight_mode='GUIDED')
    iface = NS(companion_heartbeats_sent=1, companion_lease_ok=True, gcs_failsafe_active=False)
    d = NS(state=st, iface=iface, sim_time_s=0., rx_age_s=lambda kind: 0.1)
    o.drones = {vehicle.name: d}
    o._lease_task = NS(done=lambda: False)
    async def advance(_):
        d.sim_time_s += 1
        iface.companion_heartbeats_sent += 1
    monkeypatch.setattr(asyncio, 'sleep', advance)
    assert asyncio.run(o._prearm_pad_guard(vehicle.name)) == (True, 'ready')
    st.roll_deg = 6.
    assert asyncio.run(o._prearm_pad_guard(vehicle.name)) == (False, 'attitude exceeds 5 degrees')
    assert 'attitude exceeds 5 degrees' in caplog.text
    d.rx_age_s = lambda kind: (_ for _ in ()).throw(RuntimeError('broken sensor'))
    assert asyncio.run(o._prearm_pad_guard(vehicle.name)) == (False, 'pre-arm guard error: RuntimeError: broken sensor')
    assert 'Traceback' in caplog.text


def test_guard_exception_is_recorded_in_dispatch(tmp_path, monkeypatch):
    import uavx.swarm_orchestrator as mod
    from uavx.flight.command_delivery import CommandLedger, Owner
    o, d = setup_guard(tmp_path)
    o.altitude_plan = object()
    o.command_ledger = CommandLedger()
    o.not_launched_vehicle_names = []
    monkeypatch.setattr(mod, 'AsyncArduPilotBackend', NS)
    d.rx_age_s = lambda kind: (_ for _ in ()).throw(ValueError('bad attitude'))
    assert not asyncio.run(o._dispatch('a', 'takeoff', Owner.CLIMB, 20.))
    assert o.command_ledger.last('a', 'takeoff').detail == 'pre-arm guard error: ValueError: bad attitude'


def test_p1_8_parameter_overlay_and_guard(tmp_path, monkeypatch, caplog):
    from pathlib import Path
    from uavx.tests.test_p1_8_route_mode import construct
    root = Path(__file__).resolve().parents[3]
    lines = (root / 'config/p1_8_hover_calibration.parm').read_text().splitlines()
    assert [line for line in lines if line and not line.startswith('#')] == ['MOT_HOVER_LEARN 0', 'MOT_THST_HOVER 0.35']
    config = construct(tmp_path).config
    assert config.flight_backend.expected_params == {'MOT_HOVER_LEARN': 0, 'MOT_THST_HOVER': .35}
    o, d = setup_guard(tmp_path)
    o.config = config
    values = {'MOT_HOVER_LEARN': 0., 'MOT_THST_HOVER': .35}
    d.iface.param_values = {}
    d.iface._target_system = d.iface._target_component = 1
    writes = []
    class Mav:
        def param_request_read_send(self, system, component, name, index):
            name = name.decode()
            if name in values:
                d.iface.param_values[name] = values[name]
        def param_set_send(self, system, component, name, value, kind):
            name = name.decode()
            writes.append((name, value))
            values[name] = value
    d.iface._conn = NS(mav=Mav())
    async def advance(_):
        d.sim_time_s += 1
        d.iface.companion_heartbeats_sent += 1
    monkeypatch.setattr(asyncio, 'sleep', advance)
    caplog.set_level('INFO')
    assert asyncio.run(o._prearm_pad_guard('a'))[0]
    assert not writes and 'ok=True' in caplog.text
    values['MOT_THST_HOVER'] = .185
    assert asyncio.run(o._prearm_pad_guard('a'))[0]
    assert writes == [('MOT_THST_HOVER', .35)] and 'mismatch=0.185 reset=0.35' in caplog.text
    del values['MOT_HOVER_LEARN']
    assert not asyncio.run(o._prearm_pad_guard('a'))[0]
    assert caplog.text.count('ok=False') >= 2
    assert writes == [('MOT_THST_HOVER', .35)]


def test_absent_parameter_config_does_nothing(tmp_path):
    o, d = setup_guard(tmp_path)
    assert asyncio.run(o._prearm_param_check('a'))
    assert not hasattr(d.iface, '_conn')
