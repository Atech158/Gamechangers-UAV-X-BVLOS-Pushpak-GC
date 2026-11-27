"""Socket-free flight control integration; synthetic dynamics, not flight evidence."""
import asyncio
from collections import deque
import hashlib
import json
import math
import time
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.tests.test_phase1_1_first_flight import Pad, GOOD_PARAMS, FakeCamera, FastRtfClock, manifest
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: F401
from uavx.tests.test_staged_brake_latency_summary import brake


class MeasurementBackend(Pad):
    instances = []
    inject_stale = False
    inject_stale_climb = False
    inject_gps_climb = False

    def __init__(self, vehicle, uav_id, **kw):
        super().__init__(vehicle, uav_id, **kw)
        MeasurementBackend.instances.append(self)
        self.speed_command_mps = 4.8
        self.iface._target_component = 1
        self.iface.telemetry = self.state
        self.iface.position_samples = deque(maxlen=4096)
        self.iface._position_sample_seq = 0
        self.iface._local_offset = (0., 0.)
        self.iface._conn = SimpleNamespace(mav=SimpleNamespace(set_position_target_local_ned_send=self.send))
        self.iface.request_abort = self.abort
        self.state.ekf_flags = 19
        self.state.ekf_pos_horiz_variance = 0.2
        self.state.gps_satellites = 10
        self.state.velocity_ned = (0., 0., 0.)
        self.state.landed_state = 'ON_GROUND'
        self.target = (vehicle.spawn_enu[0], vehicle.spawn_enu[1], 0.)
        self.velocity = (0., 0., 0.)
        self._sim = 0.
        self.aborted = False
        self._motion_task = None
        self.stale_during_leg = False
        self.stale_triggered = False
        self.gps_triggered = False
        self.fault_until = 0.0

    def abort(self):
        self.aborted = True

    def send(self, *args):
        # Captured position hold; the stepped vehicle brakes on its next update.
        self.target = (self.state.local_x_m + self.velocity[0] * .2,
                       self.state.local_y_m, self.state.relative_altitude_m + self.velocity[2] * .2)

    async def connect(self, timeout_s=30.):
        result = await super().connect(timeout_s)
        self._motion_task = asyncio.create_task(self.motion())
        await asyncio.sleep(.01)
        return result

    async def motion(self):
        while True:
            await asyncio.sleep(.005)
            st = self.state
            x, y, z = st.local_x_m, st.local_y_m, st.relative_altitude_m
            dx, dy, dz = self.target[0] - x, self.target[1] - y, self.target[2] - z
            vx = max(-4.8, min(4.8, dx / .2))
            vz = max(-1.0, min(1.0, dz / .2))
            # Two-step response leaves a measurable stopping distance.
            if abs(vx) < 4.8 and abs(self.velocity[0]) > 2.5:
                vx = self.velocity[0] * .5
            if abs(vz) < 1.0 and abs(self.velocity[2]) > .5:
                vz = self.velocity[2] * .5
            st.local_x_m = x + vx * .2
            st.local_y_m = self.vehicle.spawn_enu[1] + .005 * math.sin(self._sim)
            st.relative_altitude_m = max(0., z + vz * .2)
            st.local_z_m = st.relative_altitude_m
            self.velocity = (vx, 0., vz)
            st.velocity_ned = (0., vx, -vz)
            self._sim += .2
            now = time.monotonic()
            if (self.inject_stale_climb and not self.stale_triggered and
                    st.armed and st.relative_altitude_m >= 5.0):
                self.stale_triggered = self.stale_during_leg = True
                self.fault_until = now + .5
            if (self.inject_gps_climb and not self.gps_triggered and
                    st.armed and st.relative_altitude_m >= 5.0):
                self.gps_triggered = True
                self.fault_until = now + .5
            if self.stale_during_leg and now >= self.fault_until:
                self.stale_during_leg = False
            st.gps_fix_type = 'FIX_2' if self.gps_triggered and now < self.fault_until else 'FIX_3'
            st.pos_rx_monotonic = now - 10.0 if self.stale_during_leg else now
            st.vel_rx_monotonic = st.gps_rx_monotonic = st.ekf_rx_monotonic = now
            iface = self.iface
            iface._position_sample_seq += 1
            iface.position_samples.append(dict(sequence=iface._position_sample_seq, rx_monotonic=now,
                pos_rx_monotonic=st.pos_rx_monotonic, vel_rx_monotonic=now, gps_rx_monotonic=now, ekf_rx_monotonic=now,
                ekf_flags=19, ekf_pos_horiz_variance=.2, gps_fix_type=st.gps_fix_type, gps_satellites=10,
                boot_s=self._sim, x=st.local_x_m, y=st.local_y_m, up_m=st.relative_altitude_m,
                vx=vx, vy=0., up_velocity_mps=vz, variance=.2))

    def rx_age_s(self, kind):
        if kind == 'position' and self.stale_during_leg:
            return 10.0
        return .1

    async def takeoff(self, altitude_m=20.):
        self.calls.append(('takeoff', altitude_m))
        self.aborted = False
        self.state.armed, self.state.in_air = True, True
        self.state.landed_state = 'IN_AIR'
        self.target = (self.state.local_x_m, self.state.local_y_m, altitude_m)
        while not self.aborted and self.state.relative_altitude_m < altitude_m - .1:
            await asyncio.sleep(.005)
        return not self.aborted

    async def goto_location(self, lat, lon, alt, yaw_deg=0.):
        self.calls.append(('goto_location', lat, lon, alt))
        x, y = gps_to_local_xy(lat, lon)
        self.target = (x, y, alt)
        if (self.inject_stale and not self.stale_triggered and abs(x - self.vehicle.spawn_enu[0]) > 50):
            self.stale_triggered = self.stale_during_leg = True
            self.fault_until = time.monotonic() + .5
        return True

    async def hold(self):
        self.calls.append(('hold',))
        if self.inject_gps_climb and self.gps_triggered:
            self.fault_until = 0.0
            self.state.gps_fix_type = 'FIX_3'
        st = self.state
        self.iface._conn.mav.set_position_target_local_ned_send(0, 1, 1, 1, 1,
                                                                st.local_y_m, st.local_x_m, -st.relative_altitude_m)
        return True

    async def return_to_spawn(self):
        self.calls.append(('return_to_spawn',))
        self.state.local_x_m, self.state.local_y_m = self.vehicle.spawn_enu[:2]
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.
        self.state.landed_state = 'ON_GROUND'
        self.iface.landed_state_raw = 1
        return True

    async def disconnect(self):
        if self._motion_task:
            self._motion_task.cancel()
            await asyncio.gather(self._motion_task, return_exceptions=True)
        await super().disconnect()


@pytest.fixture
def measurement_backend(monkeypatch, fleet_fake):
    MeasurementBackend.instances = []
    MeasurementBackend.inject_stale = False
    MeasurementBackend.inject_stale_climb = False
    MeasurementBackend.inject_gps_climb = False
    Pad.rtf, Pad.link_loss, Pad.offset, Pad.flight_rtf = 1., 'LAND_ON_COMPANION_LOSS', 0., None
    Pad.params, Pad.drill, Pad.frame = dict(GOOD_PARAMS), {'ok': True}, []
    FakeCamera.names = [v['name'] for v in manifest(n=1)['vehicles']]
    FakeCamera.silent = False
    monkeypatch.setattr(orch_mod, 'FrameReceiver', FakeCamera)
    monkeypatch.setattr(orch_mod, 'MissionClock', FastRtfClock)
    monkeypatch.setattr(orch_mod, 'flight_pin_problems', lambda path: [])
    monkeypatch.setattr(orch_mod, 'AsyncArduPilotBackend', MeasurementBackend)
    return MeasurementBackend


def test_measurement_full_fake_lifecycle(measurement_backend, tmp_path):
    cfg = load_mission_config('config/brake_latency_1uav.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    cfg.flight_backend.fleet_safety.update(prearm_rtf_window_s=.1)
    cfg.flight_backend.short_hop.update(safety_tick_wall_s=.05, recovery_confirm_wall_s=.3,
                                       leg_timeout_wall_s=15.)
    orch = brake.MeasurementOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
        custom_log_dir=str(tmp_path / 'run'), flight_backend='ardupilot', uavsim_manifest=manifest(n=1),
        uavsim_vehicles=['1'], flight_pins='fake-pins')
    pins = {'processes': {'webots-bin': 'synthetic'}, 'mission_commit': 'synthetic'}
    result = asyncio.run(brake.execute_measurement(orch, tmp_path / 'out', pins))
    assert result == 0, (orch._termination_reason, orch.measurement_error, orch.preflight_failures,
                         orch.safety_timeline)
    vehicle = measurement_backend.instances[0]
    assert vehicle.names().count('takeoff') == 1
    assert vehicle.names().count('hold') == 7  # six measured holds plus recovery gate
    assert vehicle.names().count('return_to_spawn') == 1
    assert orch.safety_timeline['recovery_status'] == 'CONFIRMED_LANDED_DISARMED'
    assert orch.safety_timeline['climb_interruptions'][0]['reason'] == 'MEASUREMENT_ABORT'
    budget = json.loads((tmp_path / 'out/stop_budget.json').read_text())
    raw = (tmp_path / 'out/raw_trials.json').read_bytes()
    assert budget['raw_trials_sha256'] == hashlib.sha256(raw).hexdigest()
    assert budget['position_uncertainty_source'] == 'ASSUMED_CONFIG'
    assert budget['position_uncertainty_max_m'] == 1.5
    assert budget['label'] == 'PROVISIONAL'
    trials = json.loads(raw)['trials']
    assert len(trials) == 5
    assert [t['direction'] for t in trials] == ['departure'] * 4 + ['return']
    last = trials[-1]
    at_hold = next(t for t in reversed(last['samples']) if t['rx_monotonic'] <= last['send_monotonic'])
    assert abs(at_hold['x'] - vehicle.vehicle.spawn_enu[0]) >= 80.0
    assert orch.safety_timeline['prearm_gates']['flight_pins']['problems'] == []
    assert orch.safety_timeline['prearm_gates']['link_failsafe'][vehicle.uav_id]['drill']['ok']


def test_stale_trial_aborts_without_measurement_hold(measurement_backend, tmp_path):
    MeasurementBackend.inject_stale = True
    cfg = load_mission_config('config/brake_latency_1uav.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    cfg.flight_backend.fleet_safety.update(prearm_rtf_window_s=.1)
    cfg.flight_backend.short_hop.update(safety_tick_wall_s=.05, recovery_confirm_wall_s=.3,
                                       leg_timeout_wall_s=15.)
    orch = brake.MeasurementOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
        custom_log_dir=str(tmp_path / 'run'), flight_backend='ardupilot', uavsim_manifest=manifest(n=1),
        uavsim_vehicles=['1'], flight_pins='fake-pins')
    result = asyncio.run(brake.execute_measurement(orch, tmp_path / 'out', {}))
    assert result == 4, (result, orch._termination_reason, orch.measurement_error)
    backend = measurement_backend.instances[0]
    assert backend.stale_triggered
    # Only the earlier climb-abort hold; the recovery gate refuses while stale.
    assert backend.names().count('hold') == 1
    assert backend.names().count('goto_location') == 2
    invalid = json.loads((tmp_path / 'out/invalid_trials.json').read_text())
    assert invalid['status'] == invalid['trials'][0]['status'] == 'INVALID'
    assert not (tmp_path / 'out/stop_budget.json').exists()


def test_stale_climb_runs_existing_safety_interruption_and_marks_invalid(measurement_backend, tmp_path):
    MeasurementBackend.inject_stale_climb = True
    cfg = load_mission_config('config/brake_latency_1uav.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    cfg.flight_backend.fleet_safety.update(prearm_rtf_window_s=.1)
    cfg.flight_backend.short_hop.update(safety_tick_wall_s=.05, recovery_confirm_wall_s=.3,
                                       leg_timeout_wall_s=15.)
    orch = brake.MeasurementOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
        custom_log_dir=str(tmp_path / 'run'), flight_backend='ardupilot', uavsim_manifest=manifest(n=1),
        uavsim_vehicles=['1'], flight_pins='fake-pins')
    result = asyncio.run(brake.execute_measurement(orch, tmp_path / 'out', {}))
    assert result == 3, (result, orch._termination_reason, orch.measurement_error)
    backend = measurement_backend.instances[0]
    assert backend.stale_triggered
    assert any(e['kind'] == 'CLIMB_TELEMETRY_STALE' for e in orch.safety_timeline['safety_events'])
    assert orch._stop_request == 'SAFETY_RECOVERY_REQUIRED'
    assert orch.safety_timeline['climb_interruptions'][0]['reason'] == 'TELEMETRY_STALE'
    assert orch.safety_timeline['climb_interruptions'][0]['outcome'] == 'INTERRUPTED_NO_COMMAND'
    assert orch.safety_timeline['recovery_status'] == 'DISARMED_ATTENTION_REQUIRED'
    assert orch.safety_timeline['final_vehicle_status'][backend.uav_id]['status'] == 'CONFIRMED_LANDED_DISARMED'
    assert backend.names().count('hold') == 0  # the existing gate refuses a stale-position hold
    assert not any(c[0] == 'goto_location' for c in backend.calls)
    invalid = json.loads((tmp_path / 'out/invalid_trials.json').read_text())
    assert invalid['climb_abort']['status'] == 'INVALID'
    assert not (tmp_path / 'out/stop_budget.json').exists()


def test_failed_pins_refuse_before_takeoff(measurement_backend, monkeypatch, tmp_path):
    monkeypatch.setattr(orch_mod, 'flight_pin_problems', lambda path: ['pin mismatch'])
    cfg = load_mission_config('config/brake_latency_1uav.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    cfg.flight_backend.fleet_safety.update(prearm_rtf_window_s=.1)
    orch = brake.MeasurementOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
        custom_log_dir=str(tmp_path / 'run'), flight_backend='ardupilot', uavsim_manifest=manifest(n=1),
        uavsim_vehicles=['1'], flight_pins='bad-pins')
    assert asyncio.run(brake.execute_measurement(orch, tmp_path / 'out', {})) == 2
    assert all(c[0] != 'takeoff' for c in measurement_backend.instances[0].calls)


def test_guarded_return_current_handover_altitude():
    """Document why configuring its transit altitude alone does not implement A2."""
    from uavx.tests.test_phase2c_guarded_rts import KinematicAutopilot, SPAWN

    class CaptureLanding(KinematicAutopilot):
        def set_mode(self, mode, timeout_s=15.):
            if mode == 'LAND':
                self.land_at = tuple(self.truth)
            return super().set_mode(mode, timeout_s)

    normal = CaptureLanding(enu=(-290., 15., 20.), rtf=1.)
    assert normal.make(return_alt=20.).run().ok
    assert normal.land_at[2] > 18.
    lowered = CaptureLanding(enu=(-290., 15., 20.), rtf=1.)
    assert lowered.make(return_alt=3.).run().ok
    # The first command is a diagonal descent toward the pad, not a
    # supervised transit followed by a vertical descent over that pad.
    assert lowered.setpoints[0][1] == (SPAWN[0], SPAWN[1], 3.)
    assert math.hypot(lowered.truth[0] + 290., lowered.truth[1] - 15.) > 1.


def test_real_backend_configures_speed_before_unforced_takeoff():
    from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
    from uavx.tests.test_phase2d_compliance import ConfigFakeAdapter, make_vehicle

    class ConfiguredAdapter(ConfigFakeAdapter):
        def __init__(self):
            super().__init__(SimpleNamespace(ok=True, status='SET_VERIFIED', detail='synthetic'))
            self.operations = []

        def configure_speed_limits(self, commanded):
            self.operations.append(('configure_speed_limits', commanded))
            return self.result

        def takeoff(self, *args, **kwargs):
            self.operations.append(('takeoff', kwargs['force_arm']))
            return True

    iface = ConfiguredAdapter()
    backend = AsyncArduPilotBackend(make_vehicle(), interface=iface, max_speed_mps=5.0, speed_margin_mps=.2)
    async def run():
        async def pulse():
            while True:
                await asyncio.sleep(.02)
        ticker = asyncio.create_task(pulse())
        try:
            return await asyncio.wait_for(backend.takeoff(20.0), 3.0)
        finally:
            ticker.cancel()
            await asyncio.gather(ticker, return_exceptions=True)
    assert asyncio.run(run())
    assert iface.operations == [('configure_speed_limits', 4.8), ('takeoff', False)]


def test_gps_degraded_climb_uses_existing_interrupt_and_hold(measurement_backend, tmp_path):
    MeasurementBackend.inject_gps_climb = True
    cfg = load_mission_config('config/brake_latency_1uav.yaml')
    cfg.logging.output_dir = str(tmp_path / 'metrics')
    cfg.flight_backend.fleet_safety.update(prearm_rtf_window_s=.1)
    cfg.flight_backend.short_hop.update(safety_tick_wall_s=.05, recovery_confirm_wall_s=.3,
                                       leg_timeout_wall_s=15.)
    orch = brake.MeasurementOrchestrator(config=cfg, sim_mode='sitl', is_smoke_test=True,
        custom_log_dir=str(tmp_path / 'run'), flight_backend='ardupilot', uavsim_manifest=manifest(n=1),
        uavsim_vehicles=['1'], flight_pins='fake-pins')
    result = asyncio.run(brake.execute_measurement(orch, tmp_path / 'out', {}))
    assert result == 3, (result, orch._termination_reason, orch.measurement_error, orch.safety_timeline)
    backend = measurement_backend.instances[0]
    assert backend.gps_triggered
    assert any(e['kind'] == 'CLIMB_GPS_DEGRADED' for e in orch.safety_timeline['safety_events'])
    assert orch._stop_request == 'SAFETY_RECOVERY_REQUIRED'
    interruption = orch.safety_timeline['climb_interruptions'][0]
    assert interruption['reason'] == 'GPS_DEGRADED'
    assert interruption['outcome'] == 'INTERRUPTED_HELD'
    assert orch.safety_timeline['recovery_status'] == 'DISARMED_ATTENTION_REQUIRED'
    assert orch.safety_timeline['final_vehicle_status'][backend.uav_id]['status'] == 'CONFIRMED_LANDED_DISARMED'
    assert not any(c[0] == 'goto_location' for c in backend.calls)
    invalid = json.loads((tmp_path / 'out/invalid_trials.json').read_text())
    assert invalid['climb_abort']['status'] == 'INVALID'
    assert not (tmp_path / 'out/stop_budget.json').exists()
