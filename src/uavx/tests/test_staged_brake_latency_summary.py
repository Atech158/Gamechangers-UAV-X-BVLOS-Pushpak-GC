"""Socket-free tests of provisional brake summary arithmetic."""
import importlib.util
import asyncio
import hashlib
import json
import time
from types import SimpleNamespace
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location('brake_measurement', Path(__file__).resolve().parents[3] / 'scripts/staged_brake_latency_test.py')
brake = importlib.util.module_from_spec(spec)
spec.loader.exec_module(brake)


def trial(**changes):
    data = dict(v0_mps=4.0, stopping_distance_m=10.0,
                command_response_latency_s=0.5, mean_deceleration_mps2=0.8,
                position_age_s=0.1, velocity_age_s=0.2, tracking_error_m=0.3, time_to_stop_s=5.0,
                ekf_pos_horiz_variance_max=0.25, position_uncertainty_m=0.5)
    data.update(changes)
    return data


def climb_abort(**changes):
    data = dict(processing_delay_s=1.2, command_response_latency_s=0.9,
                decision_monotonic=100.0, send_monotonic=101.2, response_rx_monotonic=102.1,
                position_age_s=0.5, velocity_age_s=0.4, ekf_pos_horiz_variance_max=4.0,
                position_uncertainty_m=2.0,
                samples=[dict(rx_monotonic=101.0, boot_s=1.0, up_m=10.0,
                              up_velocity_mps=2.0, variance=4.0),
                         dict(rx_monotonic=102.1, boot_s=2.0, up_m=11.0,
                              up_velocity_mps=1.0, variance=4.0)])
    data.update(changes)
    return data


def test_summary_uses_most_conservative_measurements():
    result = brake.summarize_trials([trial(), trial(mean_deceleration_mps2=0.6, tracking_error_m=0.8,
                                                    position_age_s=0.4, ekf_pos_horiz_variance_max=1.0,
                                                    position_uncertainty_m=1.0)])
    assert result['equivalent_deceleration_min_mps2'] == 1.0
    assert result['observed_mean_deceleration_min_mps2'] == result['a_min_mps2'] == 0.6
    assert result['telemetry_age_p95_s'] == result['telemetry_age_max_s'] == 0.4
    assert result['tracking_error_max_m'] == 0.8
    assert result['position_uncertainty_max_m'] == 1.0


def test_equivalent_can_be_the_limiting_value():
    assert brake.summarize_trials([trial(stopping_distance_m=18, mean_deceleration_mps2=1.0)])['a_min_mps2'] == 0.5


def test_missing_variance_is_not_zero():
    assert brake.summarize_trials([trial(), trial(ekf_pos_horiz_variance_max=None)])['position_uncertainty_max_m'] is None


def test_dimensionless_ekf_ratio_is_not_position_uncertainty():
    assert brake.summarize_trials([trial(position_uncertainty_m=None)])['position_uncertainty_max_m'] is None


def test_main_refuses_missing_pins(capsys):
    assert brake.main(['--sim-mode', 'sitl', '--flight-backend', 'ardupilot', '--uavsim-manifest', 'manifest',
                       '--flight-pins', 'pins', '--log-dir', 'logs']) == 2
    assert 'REFUSED before arming' in capsys.readouterr().err


@pytest.mark.parametrize('changes', [dict(v0_mps=0),
                                     dict(position_age_s=float('nan')), dict(mean_deceleration_mps2=-1),
                                     dict(ekf_pos_horiz_variance_max=-1)])
def test_invalid_trial_is_rejected(changes):
    with pytest.raises(ValueError):
        brake.summarize_trials([trial(**changes)])


def test_empty_trials_are_rejected():
    with pytest.raises(ValueError):
        brake.summarize_trials([])


def test_entrypoint_refuses_before_arming(capsys):
    assert brake.main(['--sim-mode', 'sitl', '--flight-backend', 'ardupilot', '--uavsim-manifest', 'manifest',
                       '--flight-pins', 'pins', '--log-dir', 'logs', '--vehicles', '1,6']) == 2
    assert 'REFUSED before arming' in capsys.readouterr().err


def test_budget_binds_raw_and_includes_climb_abort(tmp_path):
    trials = [trial(direction='departure', processing_delay_s=0.1, hold_drift_m=0.4) for _ in range(4)]
    trials.append(trial(direction='return', processing_delay_s=0.2, hold_drift_m=0.5))
    budget = brake.write_measurement(tmp_path, trials,
        climb_abort=climb_abort(),
        flight_id='flight', sim_revision='sim', mission_revision='mission', commanded_speed_mps=4.8)
    raw = (tmp_path / budget['raw_trials_path']).read_bytes()
    assert budget['raw_trials_sha256'] == hashlib.sha256(raw).hexdigest()
    assert json.loads((tmp_path / 'stop_budget.json').read_text()) == budget
    assert budget['processing_delay_max_s'] == 1.2
    assert budget['command_response_latency_max_s'] == 0.9
    assert budget['hold_drift_max_m'] == 0.5
    assert budget['telemetry_age_max_s'] == 0.5
    assert budget['position_uncertainty_max_m'] == 2.0


def test_budget_refuses_incomplete_observations(tmp_path):
    trials = [trial(direction='departure', processing_delay_s=0.1, hold_drift_m=0.4) for _ in range(4)]
    trials.append(trial(direction='return', processing_delay_s=0.1, hold_drift_m=0.4,
                        ekf_pos_horiz_variance_max=None))
    with pytest.raises(ValueError):
        brake.write_measurement(tmp_path, trials,
            climb_abort=climb_abort(),
            flight_id='flight', sim_revision='sim', mission_revision='mission', commanded_speed_mps=4.8)
    assert (tmp_path / 'raw_trials.json').exists()
    assert 'summary_error' in json.loads((tmp_path / 'invalid_trials.json').read_text())
    assert not (tmp_path / 'stop_budget.json').exists()


@pytest.mark.parametrize('missing_from', ['horizontal', 'climb'])
def test_budget_refuses_missing_physical_uncertainty(tmp_path, missing_from):
    trials = [trial(direction='departure', processing_delay_s=0.1, hold_drift_m=0.4) for _ in range(4)]
    trials.append(trial(direction='return', processing_delay_s=0.1, hold_drift_m=0.4))
    climb = climb_abort()
    if missing_from == 'horizontal':
        trials[0].pop('position_uncertainty_m')
    else:
        climb.pop('position_uncertainty_m')
    with pytest.raises(ValueError):
        brake.write_measurement(tmp_path, trials, climb_abort=climb, flight_id='flight',
                                sim_revision='sim', mission_revision='mission', commanded_speed_mps=4.8)
    assert (tmp_path / 'raw_trials.json').exists()
    assert 'summary_error' in json.loads((tmp_path / 'invalid_trials.json').read_text())
    assert not (tmp_path / 'stop_budget.json').exists()


def test_budget_refuses_unsubstantiated_climb_timing(tmp_path):
    trials = [trial(direction='departure', processing_delay_s=0.1, hold_drift_m=0.4) for _ in range(4)]
    trials.append(trial(direction='return', processing_delay_s=0.1, hold_drift_m=0.4))
    with pytest.raises(ValueError, match='does not match'):
        brake.write_measurement(tmp_path, trials,
            climb_abort=climb_abort(processing_delay_s=0.01), flight_id='flight',
            sim_revision='sim', mission_revision='mission', commanded_speed_mps=4.8)
    assert (tmp_path / 'raw_trials.json').exists()
    assert 'summary_error' in json.loads((tmp_path / 'invalid_trials.json').read_text())
    assert not (tmp_path / 'stop_budget.json').exists()


def test_analyzer_uses_position_clock_and_requires_drift_window():
    samples = [
        dict(rx_monotonic=100.0, boot_s=0.0, x=0.0, y=0.0, vx=4.0, vy=0.0, variance=0.25),
        dict(rx_monotonic=101.0, boot_s=0.5, x=1.8, y=0.1, vx=3.0, vy=0.0, variance=0.36),
        dict(rx_monotonic=103.0, boot_s=1.5, x=3.3, y=0.1, vx=0.1, vy=0.0, variance=0.25),
        dict(rx_monotonic=123.0, boot_s=11.5, x=3.4, y=0.2, vx=0.0, vy=0.0, variance=0.25),
    ]
    result = brake.analyze_horizontal_trial(samples, direction=(1, 0),
        decision_monotonic=100.1, send_monotonic=100.2, position_age_s=0.1, velocity_age_s=0.1)
    assert result['command_response_latency_s'] == pytest.approx(0.8)
    assert result['processing_delay_s'] == pytest.approx(0.1)
    assert result['hold_drift_m'] == pytest.approx(2 ** 0.5 / 10)
    assert result['mean_deceleration_mps2'] == pytest.approx(3.9 / 1.5)
    with pytest.raises(ValueError, match='shorter'):
        brake.analyze_horizontal_trial(samples[:-1], direction=(1, 0),
            decision_monotonic=100.1, send_monotonic=100.2, position_age_s=0.1, velocity_age_s=0.1)


def test_health_requires_fresh_confirmed_ekf_and_gps():
    t = SimpleNamespace(pos_rx_monotonic=99.9, vel_rx_monotonic=99.9,
                        gps_rx_monotonic=99.8, ekf_rx_monotonic=99.8,
                        ekf_flags=19, ekf_pos_horiz_variance=0.25,
                        gps_fix_type='FIX_3', gps_satellites=10)
    assert brake.health_problems(t, 100, max_age_s=1) == []
    t.gps_satellites = 255
    t.ekf_flags |= 128
    t.vel_rx_monotonic = 98
    problems = brake.health_problems(t, 100, max_age_s=1)
    assert len(problems) == 3
    assert any('vel_rx' in p for p in problems)
    assert any('EKF flags' in p for p in problems)
    assert any('satellite' in p for p in problems)


def test_leg_collector_uses_gated_hold_and_observes_drift(tmp_path):
    class FakeSession:
        def __init__(self, sign):
            self.t = 0
            self.x = 0.0
            self.sign = sign
            self.held = False
            self.hold_samples = 0
            self.checks = 0

        async def resync(self, record=None):
            pass

        async def check(self):
            self.checks += 1

        async def goto(self, target):
            self.target = target

        async def hold(self):
            self.held = True
            return time.monotonic()

        async def next_sample(self):
            await asyncio.sleep(0.001)
            self.t += 1
            if self.held:
                self.hold_samples += 1
            speed = 4.0 if not self.held else (2.0 if self.hold_samples == 1 else 0.0)
            self.x += self.sign * speed
            rx = time.monotonic()
            return dict(rx_monotonic=rx, pos_rx_monotonic=rx, vel_rx_monotonic=rx,
                        boot_s=float(self.t), x=self.x, y=0.01 * self.t,
                        vx=self.sign * speed, vy=0.0, variance=0.25)

    async def run_trials():
        results = []
        for sign in (1, 1, 1, 1, -1):
            session = FakeSession(sign)
            result = await brake.measure_horizontal_leg(session, target=(100 * sign, 0, 20),
                direction=(sign, 0), speed_mps=4.0, pad=(-100, 0), min_pad_distance_m=80)
            assert session.held and session.checks > 3
            result['direction'] = 'departure' if sign == 1 else 'return'
            result['position_uncertainty_m'] = 0.5  # independent synthetic position-uncertainty input
            results.append(result)
        return results

    results = asyncio.run(run_trials())
    result = results[0]
    assert result['v0_mps'] == 4.0
    assert result['hold_drift_m'] == pytest.approx(0.1)
    assert result['processing_delay_s'] > 0
    assert result['command_response_latency_s'] > 0
    budget = brake.write_measurement(tmp_path, results, climb_abort=climb_abort(), flight_id='f',
        sim_revision='sim', mission_revision='mission', commanded_speed_mps=4.0)
    assert len(json.loads((tmp_path / budget['raw_trials_path']).read_text())['trials']) == 5
    assert budget['raw_trials_sha256'] == hashlib.sha256((tmp_path / 'raw_trials.json').read_bytes()).hexdigest()


def test_leg_collector_rejects_lateral_speed_as_steady():
    class FakeSession:
        def __init__(self):
            self.count = 0
            self.hold_at = None
            self.x = 0.0

        async def resync(self, record=None):
            pass

        async def check(self):
            pass

        async def goto(self, target):
            pass

        async def hold(self):
            self.hold_at = self.count
            return time.monotonic()

        async def next_sample(self):
            await asyncio.sleep(0.001)
            self.count += 1
            if self.hold_at is not None:
                vx = 2.0 if self.count == self.hold_at + 1 else 0.0
                vy = 0.0
            elif self.count <= 4:
                # Same scalar speed, but this is not motion along the leg.
                vx, vy = 0.1, (16.0 - 0.01) ** 0.5
            else:
                vx, vy = 4.0, 0.0
            self.x += vx
            rx = time.monotonic()
            return dict(rx_monotonic=rx, pos_rx_monotonic=rx, vel_rx_monotonic=rx,
                        boot_s=float(self.count), x=self.x, y=self.count * 0.01,
                        vx=vx, vy=vy, variance=0.25)

    async def run():
        session = FakeSession()
        await brake.measure_horizontal_leg(session, target=(100, 0, 20), direction=(1, 0),
                                           speed_mps=4.0, pad=(0, 0))
        assert session.hold_at >= 7  # three consecutive straight-leg samples spanning 2 s

    asyncio.run(run())


def test_orchestrator_session_times_actual_send_and_detects_lost_samples():
    from collections import deque
    now = time.monotonic()
    telemetry = SimpleNamespace(pos_rx_monotonic=now, vel_rx_monotonic=now,
        gps_rx_monotonic=now, ekf_rx_monotonic=now, ekf_flags=19,
        ekf_pos_horiz_variance=0.25, gps_fix_type='FIX_3', gps_satellites=10,
        local_x_m=0.0, local_y_m=0.0, local_z_m=20.0, velocity_ned=(0.0, 0.0, 0.0))
    sent = []
    mav = SimpleNamespace(set_position_target_local_ned_send=lambda *args: sent.append(time.monotonic()))
    iface = SimpleNamespace(telemetry=telemetry, _conn=SimpleNamespace(mav=mav),
                            position_samples=deque(maxlen=2), _position_sample_seq=0)
    class Orchestrator:
        drones = {'u': SimpleNamespace(iface=iface)}
        _guidance_suspended = set()
        _stop_request = None

        def _commandable(self, u):
            return True, ''

        def _progress_stopped(self):
            return False

        async def _dispatch(self, u, op, owner):
            await asyncio.sleep(0.001)
            mav.set_position_target_local_ned_send(1)
            return True

    async def run():
        session = brake.OrchestratorSession(Orchestrator(), 'u', max_age_s=1)
        before = time.monotonic()
        stamp = await session.hold()
        assert before <= stamp <= sent[0]
        assert mav.set_position_target_local_ned_send is not None
        iface.position_samples.extend([{'sequence': 2}, {'sequence': 3}])
        with pytest.raises(brake.MeasurementDegraded, match='overrun'):
            await session.next_sample()
        assert session.degraded

    asyncio.run(run())


def test_orchestrator_session_rejects_stale_queued_arrival():
    from collections import deque
    now = time.monotonic()
    telemetry = SimpleNamespace(pos_rx_monotonic=now, vel_rx_monotonic=now,
        gps_rx_monotonic=now, ekf_rx_monotonic=now, ekf_flags=19,
        ekf_pos_horiz_variance=0.25, gps_fix_type='FIX_3', gps_satellites=10,
        local_x_m=0.0, local_y_m=0.0, local_z_m=20.0, velocity_ned=(0.0, 0.0, 0.0))
    iface = SimpleNamespace(telemetry=telemetry, position_samples=deque(), _position_sample_seq=0)

    class Orchestrator:
        drones = {'u': SimpleNamespace(iface=iface)}
        _guidance_suspended = set()
        def _commandable(self, u): return True, ''
        def _progress_stopped(self): return False

    async def run():
        session = brake.OrchestratorSession(Orchestrator(), 'u', max_age_s=1)
        old = now - 2
        iface.position_samples.append(dict(sequence=1, rx_monotonic=old,
            pos_rx_monotonic=old, vel_rx_monotonic=old, gps_rx_monotonic=old,
            ekf_rx_monotonic=old, ekf_flags=19, ekf_pos_horiz_variance=0.25,
            gps_fix_type='FIX_3', gps_satellites=10))
        with pytest.raises(brake.MeasurementDegraded, match='sample health'):
            await session.next_sample()
        assert session.degraded

    asyncio.run(run())


@pytest.mark.parametrize('fault', ['gps', 'position', 'velocity', 'target'])
def test_orchestrator_session_never_sends_hold_after_health_degrades(fault):
    now = time.monotonic()
    t = SimpleNamespace(pos_rx_monotonic=now, vel_rx_monotonic=now,
        gps_rx_monotonic=now, ekf_rx_monotonic=now, ekf_flags=19,
        ekf_pos_horiz_variance=0.25, gps_fix_type='FIX_3', gps_satellites=10,
        local_x_m=0.0, local_y_m=0.0, local_z_m=20.0, velocity_ned=(0.0, 0.0, 0.0))
    sent = []
    original = lambda *args: sent.append(args)
    mav = SimpleNamespace(set_position_target_local_ned_send=original)
    iface = SimpleNamespace(telemetry=t, _conn=SimpleNamespace(mav=mav), _position_sample_seq=0)

    class Orchestrator:
        drones = {'u': SimpleNamespace(iface=iface)}
        _guidance_suspended = set()
        _stop_request = None
        def _commandable(self, u): return True, ''
        def _progress_stopped(self): return False
        async def _dispatch(self, u, op, owner):
            if fault == 'gps':
                t.gps_fix_type = 'FIX_1'
            elif fault == 'position':
                t.local_x_m = float('nan')
            elif fault == 'velocity':
                t.velocity_ned = (0.0, float('inf'), 0.0)
            if fault == 'target':
                mav.set_position_target_local_ned_send(0, 1, 1, 1, 1, float('nan'), 0.0, -20.0)
            else:
                mav.set_position_target_local_ned_send(1)
            return True

    async def run():
        session = brake.OrchestratorSession(Orchestrator(), 'u', max_age_s=1)
        with pytest.raises(brake.MeasurementDegraded, match='hold send refused'):
            await session.hold()
        assert session.degraded and not sent
        assert mav.set_position_target_local_ned_send is original

    asyncio.run(run())


def test_climb_abort_uses_orchestrator_interruption():
    class Session:
        uav_id = 'u'

        def __init__(self):
            self.orchestrator = self
            self.n = 0
            self.interrupted = False

        async def resync(self, record=None):
            pass

        async def check(self):
            pass

        async def _interrupt_climb(self, u, task, reason, detail, commandable):
            assert u == 'u' and reason == 'MEASUREMENT_ABORT' and commandable
            self.interrupted = True
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            return 'INTERRUPTED_HELD'

        async def timed_position_command(self, dispatch):
            assert await dispatch()
            return time.monotonic()

        async def next_sample(self):
            await asyncio.sleep(0.001)
            self.n += 1
            rx = time.monotonic()
            return dict(rx_monotonic=rx, pos_rx_monotonic=rx, vel_rx_monotonic=rx,
                        boot_s=float(self.n), up_m=9.0 + self.n,
                        up_velocity_mps=0.5 if self.interrupted else 2.0, variance=0.25)

    async def run():
        session = Session()
        task = asyncio.create_task(asyncio.Event().wait())
        result = await brake.measure_climb_abort(session, task)
        assert session.interrupted and task.cancelled()
        assert result['command_response_latency_s'] > 0
        assert result['processing_delay_s'] > 0

    asyncio.run(run())


@pytest.mark.parametrize('base_failures,measurement_bad', [
    (['flight pins invalid'], False), (['strict pre-arm failed'], True), ([], True), ([], False),
])
def test_measurement_prearm_preserves_base_gates(monkeypatch, base_failures, measurement_bad):
    class Session:
        checks = 0
        async def check(self):
            self.checks += 1
            if measurement_bad:
                raise brake.MeasurementDegraded('unhealthy telemetry')

    session = Session()
    orchestrator = object.__new__(brake.MeasurementOrchestrator)
    orchestrator._active_vehicle_ids = lambda: ['u']
    orchestrator._measurement_session = lambda u: session

    async def strict_prearm(_self):
        return list(base_failures)

    monkeypatch.setattr(brake.SwarmOrchestrator, '_strict_prearm_failures', strict_prearm)
    result = asyncio.run(orchestrator._strict_prearm_failures())
    assert result[:len(base_failures)] == base_failures
    assert session.checks == (0 if base_failures else 1)
    if not base_failures and measurement_bad:
        assert result == ['u: measurement health: unhealthy telemetry']
    elif not base_failures:
        assert result == []


def test_execute_measurement_emits_budget_after_confirmed_recovery(tmp_path):
    trials = [trial(direction='departure', processing_delay_s=0.1, hold_drift_m=0.4) for _ in range(4)]
    trials.append(trial(direction='return', processing_delay_s=0.2, hold_drift_m=0.5))

    class CompletedLifecycle:
        measurement_settings = {'position_uncertainty_m': 1.5}
        async def run(self):
            self._termination_reason = 'SHORT_HOP_COMPLETE'
            self.safety_timeline = {'recovery_status': 'CONFIRMED_LANDED_DISARMED'}
            self.measurement_degraded = False
            self.measurement_climb = climb_abort()
            self.measurement_trials = trials
            self.measurement_session = SimpleNamespace(drone=SimpleNamespace(speed_command_mps=4.8))

    pins = {'processes': {'webots-bin': 'sim'}, 'mission_commit': 'mission'}
    assert asyncio.run(brake.execute_measurement(CompletedLifecycle(), tmp_path, pins)) == 0
    budget = json.loads((tmp_path / 'stop_budget.json').read_text())
    assert budget['schema'] == 'uavx.staged_stop_budget.v1'
    assert budget['position_uncertainty_max_m'] == 1.5
    assert budget['position_uncertainty_source'] == 'ASSUMED_CONFIG'
    assert hashlib.sha256((tmp_path / budget['raw_trials_path']).read_bytes()).hexdigest() == budget['raw_trials_sha256']


def test_fake_backend_five_trials_through_session_and_writer(tmp_path):
    """Exercise the real session and collector with synthetic motion, without sockets."""
    from collections import deque
    from uavx.coordinates import gps_to_local_xy
    import math

    class FakeBackend:
        def __init__(self):
            now = time.monotonic()
            self.telemetry = SimpleNamespace(pos_rx_monotonic=now, vel_rx_monotonic=now,
                gps_rx_monotonic=now, ekf_rx_monotonic=now, ekf_flags=19,
                ekf_pos_horiz_variance=0.25, gps_fix_type='FIX_3', gps_satellites=10,
                local_x_m=-356.0, local_y_m=0.0, local_z_m=20.0, velocity_ned=(0.0, 0.0, 0.0))
            self.position_samples = deque(maxlen=4096)
            self._position_sample_seq = 0
            self._conn = SimpleNamespace(mav=SimpleNamespace(set_position_target_local_ned_send=self.send))
            self.target = -356.0
            self.braking = None
            self.last_v = 0.0
            self.holds = []

        def send(self, *args):
            self.holds.append(self.telemetry.local_x_m)
            self.braking = self.last_v

        async def step(self):
            await asyncio.sleep(0.001)
            t = self.telemetry
            if self.braking is not None:
                vx = self.braking / 2.0
                self.braking = 0.0
            else:
                delta = self.target - t.local_x_m
                vx = max(-4.0, min(4.0, delta))
            t.local_x_m += vx
            self.last_v = vx
            self._position_sample_seq += 1
            seq = self._position_sample_seq
            t.local_y_m = 0.01 * math.sin(seq)
            t.velocity_ned = (0.0, vx, 0.0)
            now = time.monotonic()
            t.pos_rx_monotonic = t.vel_rx_monotonic = t.gps_rx_monotonic = t.ekf_rx_monotonic = now
            self.position_samples.append(dict(sequence=seq, rx_monotonic=now,
                pos_rx_monotonic=now, vel_rx_monotonic=now, gps_rx_monotonic=now,
                ekf_rx_monotonic=now, ekf_flags=19, ekf_pos_horiz_variance=0.25,
                gps_fix_type='FIX_3', gps_satellites=10, boot_s=float(seq),
                x=t.local_x_m, y=t.local_y_m, up_m=20.0, vx=vx, vy=0.0,
                up_velocity_mps=0.0, variance=0.25))

    class FakeOrchestrator:
        def __init__(self):
            self.backend = FakeBackend()
            self.drones = {'u': SimpleNamespace(iface=self.backend, speed_command_mps=4.0)}
            self._guidance_suspended = set()
            self._stop_request = None
        def _commandable(self, u): return True, ''
        def _progress_stopped(self): return False
        async def _dispatch(self, u, op, owner, *args):
            if op == 'goto_location':
                self.backend.target = gps_to_local_xy(args[0], args[1])[0]
                self.backend.braking = None
            else:
                assert op == 'hold'
                self.backend._conn.mav.set_position_target_local_ned_send(
                    0, 1, 1, 1, 1, 0.0, self.backend.telemetry.local_x_m, -20.0)
            return True

    class SteppedSession(brake.OrchestratorSession):
        async def next_sample(self):
            await self.iface.step()
            return await super().next_sample()

    async def run():
        orchestrator = FakeOrchestrator()
        session = SteppedSession(orchestrator, 'u', max_age_s=1.0)
        trials = await brake.measure_all_horizontal_trials(session, (-356.0, 0.0, 20.0),
                                                           (-250.0, 0.0, 20.0), 4.0, timeout_s=3.0)
        assert len(orchestrator.backend.holds) == 5
        assert abs(orchestrator.backend.holds[-1] + 356.0) >= 80.0
        # This value is synthetic; the real telemetry has no physical bound.
        for item in trials:
            item['position_uncertainty_m'] = 0.5
        return trials

    trials = asyncio.run(run())
    assert [item['direction'] for item in trials] == ['departure'] * 4 + ['return']
    budget = brake.write_measurement(tmp_path, trials, climb_abort=climb_abort(), flight_id='fake',
        sim_revision='synthetic', mission_revision='synthetic', commanded_speed_mps=4.0)
    assert budget['raw_trials_sha256'] == hashlib.sha256((tmp_path / 'raw_trials.json').read_bytes()).hexdigest()


@pytest.mark.parametrize('reason,recovery,expected', [
    ('FLEET_PREFLIGHT_FAILED', None, 2), ('SHORT_HOP_COMPLETE', 'UNKNOWN', 3),
    ('MEASUREMENT_FAILED', 'CONFIRMED_LANDED_DISARMED', 4),
    ('MISSION_FAULT', 'CONFIRMED_LANDED_DISARMED', 5),
])
def test_execute_measurement_failure_codes_do_not_write(tmp_path, reason, recovery, expected):
    class FailedLifecycle:
        async def run(self):
            self._termination_reason = reason
            self.safety_timeline = {'recovery_status': recovery}
            self.measurement_degraded = False
            self.measurement_climb = None
            self.measurement_trials = None

    assert asyncio.run(brake.execute_measurement(FailedLifecycle(), tmp_path, {})) == expected
    assert not list(tmp_path.iterdir())


def test_measurement_route_checks_world_and_existing_geofence():
    from uavx.flight.fleet_safety import FleetSafetyConfig, ShortHop, VehicleIdentity
    from uavx.config import GeofenceConfig
    vehicle = SimpleNamespace(sysid=1, name='u', spawn_enu=(-356.0, 0.0, 0.2))
    cfg = FleetSafetyConfig(strict_prearm=True, enforce_min_separation=True,
        require_link_failsafe=True, require_flight_pins=True, link_failsafe_drill=True)
    orchestrator = SimpleNamespace(
        uavsim_manifest=SimpleNamespace(vehicles=[vehicle]),
        fleet_identities=[VehicleIdentity(name='u', sysid=1, pad=(-356.0, 0.0))],
        parked_identities=[], fleet_safety_cfg=cfg, short_hop=ShortHop(return_mode='guided'),
        altitude_plan=SimpleNamespace(altitude=lambda u: 20.0),
        config=SimpleNamespace(safety=SimpleNamespace(geofence=GeofenceConfig(
            min_x_m=-400, max_x_m=270, min_y_m=-270, max_y_m=270, min_alt_m=0, max_alt_m=40))))
    pad, target = brake.validate_measurement_route(orchestrator)
    assert pad == (-356.0, 0.0, 20.0) and target == (-250.0, 0.0, 20.0)
    assert orchestrator.short_hop.leg_east_m == 106.0
    orchestrator.uavsim_manifest.vehicles.append(vehicle)
    with pytest.raises(ValueError, match='one-vehicle'):
        brake.validate_measurement_route(orchestrator)


def test_cli_dispatches_explicit_sitl_request(monkeypatch):
    monkeypatch.setattr(brake, '_run_measurement', lambda args: 0)
    assert brake.main(['--sim-mode', 'sitl', '--flight-backend', 'ardupilot',
                       '--uavsim-manifest', 'manifest', '--flight-pins', 'pins',
                       '--log-dir', 'logs']) == 0


def test_health_rejects_few_satellites_and_high_ekf_ratio():
    now = time.monotonic()
    telemetry = SimpleNamespace(pos_rx_monotonic=now, vel_rx_monotonic=now,
        gps_rx_monotonic=now, ekf_rx_monotonic=now, ekf_flags=19,
        ekf_pos_horiz_variance=1.0, gps_fix_type='FIX_3', gps_satellites=5)
    problems = brake.health_problems(telemetry, now, max_age_s=1.0, ekf_ratio_max=1.0)
    assert any('ratio' in p for p in problems)
    assert any('satellite' in p for p in problems)


def test_explicit_sitl_cli_reaches_lifecycle_with_pinned_inputs(monkeypatch, tmp_path):
    import uavx.safety.flight_pins as pin_module

    config_path = Path('config/brake_latency_1uav.yaml').resolve()
    manifest_path = tmp_path / 'manifest.json'
    pin_path = tmp_path / 'pins.json'
    pin_path.write_text(json.dumps({'config': str(config_path), 'manifest': str(manifest_path)}))
    calls = []
    monkeypatch.setattr(pin_module, 'flight_pin_problems', lambda path: [])
    monkeypatch.setattr(brake.sys, 'addaudithook', lambda hook: None)
    class FakeOrchestrator:
        def __init__(self, **kwargs):
            calls.append(kwargs)
    async def fake_execute(orchestrator, output_dir, pins):
        assert isinstance(orchestrator, FakeOrchestrator)
        assert pins['manifest'] == str(manifest_path)
        return 0
    monkeypatch.setattr(brake, 'MeasurementOrchestrator', FakeOrchestrator)
    monkeypatch.setattr(brake, 'execute_measurement', fake_execute)
    assert brake.main(['--config', str(config_path), '--sim-mode', 'sitl', '--flight-backend',
                       'ardupilot', '--uavsim-manifest', str(manifest_path),
                       '--flight-pins', str(pin_path), '--log-dir', str(tmp_path / 'out')]) == 0
    assert calls[0]['uavsim_vehicles'] == ['1']
    assert calls[0]['measurement_settings']['position_uncertainty_m'] == 1.5


@pytest.mark.parametrize('stale_latest', [False, True])
def test_orchestrator_session_resync_backlog_and_preserves_overrun(stale_latest):
    from collections import deque
    now = time.monotonic()
    telemetry = SimpleNamespace(pos_rx_monotonic=now, vel_rx_monotonic=now,
        gps_rx_monotonic=now, ekf_rx_monotonic=now, ekf_flags=19,
        ekf_pos_horiz_variance=0.25, gps_fix_type='FIX_3', gps_satellites=10,
        local_x_m=0.0, local_y_m=0.0, local_z_m=20.0, velocity_ned=(0.0, 0.0, 0.0))
    iface = SimpleNamespace(telemetry=telemetry, position_samples=deque(maxlen=3), _position_sample_seq=0)

    class Orchestrator:
        drones = {'u': SimpleNamespace(iface=iface)}
        _guidance_suspended = set()
        def _commandable(self, u): return True, ''
        def _progress_stopped(self): return False

    def sample(seq, stamp):
        return dict(sequence=seq, rx_monotonic=stamp, pos_rx_monotonic=stamp,
            vel_rx_monotonic=stamp, gps_rx_monotonic=stamp, ekf_rx_monotonic=stamp,
            ekf_flags=19, ekf_pos_horiz_variance=0.25, gps_fix_type='FIX_3', gps_satellites=10)

    async def run():
        session = brake.OrchestratorSession(Orchestrator(), 'u', max_age_s=1)
        iface.position_samples.extend([sample(3, now - 2), sample(4, now - 2),
                                       sample(5, now - 2 if stale_latest else now)])
        record = {'status': 'IN_PROGRESS'}
        if stale_latest:
            with pytest.raises(brake.MeasurementDegraded, match='sample health'):
                await session.resync(record)
            assert session.degraded
        else:
            await session.resync(record)
            assert session.last_sequence == 5
            iface.position_samples.append(sample(7, now))
            with pytest.raises(brake.MeasurementDegraded, match='overrun'):
                await session.next_sample()
            assert session.degraded
        assert record['resync_discarded_samples'] == 4

    asyncio.run(run())


@pytest.mark.parametrize('failure', ['stale_latest', 'in_trial_gap'])
def test_horizontal_trial_records_resync_and_stream_failures_as_invalid(failure):
    from collections import deque
    now = time.monotonic()
    telemetry = SimpleNamespace(pos_rx_monotonic=now, vel_rx_monotonic=now,
        gps_rx_monotonic=now, ekf_rx_monotonic=now, ekf_flags=19,
        ekf_pos_horiz_variance=0.25, gps_fix_type='FIX_3', gps_satellites=10,
        local_x_m=0.0, local_y_m=0.0, local_z_m=20.0, velocity_ned=(0.0, 0.0, 0.0))
    def sample(seq, stamp):
        return dict(sequence=seq, rx_monotonic=stamp, pos_rx_monotonic=stamp,
            vel_rx_monotonic=stamp, gps_rx_monotonic=stamp, ekf_rx_monotonic=stamp,
            ekf_flags=19, ekf_pos_horiz_variance=0.25, gps_fix_type='FIX_3', gps_satellites=10)
    iface = SimpleNamespace(telemetry=telemetry, position_samples=deque(), _position_sample_seq=0)
    class Orchestrator:
        drones = {'u': SimpleNamespace(iface=iface)}
        _guidance_suspended = set()
        def _commandable(self, u): return True, ''
        def _progress_stopped(self): return False
    class Session(brake.OrchestratorSession):
        async def goto(self, target):
            iface.position_samples.append(sample(4, now))

    async def run():
        session = Session(Orchestrator(), 'u', max_age_s=1)
        iface.position_samples.extend([sample(1, now - 2), sample(2, now - 2 if failure == 'stale_latest' else now)])
        record = {}
        with pytest.raises(brake.MeasurementDegraded, match='sample health' if failure == 'stale_latest' else 'overrun'):
            await brake.measure_horizontal_leg(session, target=(100, 0, 20), direction=(1, 0),
                                               speed_mps=4, pad=(0, 0), record=record)
        assert record['status'] == 'INVALID'
        assert record['resync_discarded_samples'] == 1
    asyncio.run(run())


def test_jerk_limited_trial_covered_by_latency(tmp_path):
    trials = [trial(direction='departure', processing_delay_s=0.1, hold_drift_m=0.4,
                    stopping_distance_m=1.5) for _ in range(4)]
    trials.append(trial(direction='return', processing_delay_s=0.2, hold_drift_m=0.5))
    budget = brake.write_measurement(tmp_path, trials, climb_abort=climb_abort(),
        flight_id='f', sim_revision='s', mission_revision='m', commanded_speed_mps=4.8)
    summary = budget['summary']
    assert summary['trial_estimators'][0]['covered_by_latency']
    assert summary['trial_estimators'][0]['equivalent_deceleration_mps2'] is None
    assert summary['a_min_mps2'] == 0.8
    assert all(c['predicted_stopping_distance_m'] >= c['observed_stopping_distance_m']
               for c in summary['conservatism_check'])
    assert summary['observed_stopping_distance_max_m'] == 10
    assert summary['time_to_stop_max_s'] == 5
    assert summary['hold_drift_max_m'] == 0.5


def test_failed_conservatism_check_preserves_raw(tmp_path, monkeypatch):
    trials = [trial(direction='departure', processing_delay_s=0.1, hold_drift_m=0.4, stopping_distance_m=20.0) for _ in range(4)]
    trials.append(trial(direction='return', processing_delay_s=0.2, hold_drift_m=0.5))
    original = brake.summarize_trials
    def broken_estimator(items):
        summary = original(items)
        summary['a_min_mps2'] = 1000.0  # simulate a non-conservative estimator regression
        return summary
    monkeypatch.setattr(brake, 'summarize_trials', broken_estimator)
    with pytest.raises(ValueError, match='conservatism check failed'):
        brake.write_measurement(tmp_path, trials, climb_abort=climb_abort(), flight_id='f',
            sim_revision='s', mission_revision='m', commanded_speed_mps=4.8)
    raw = (tmp_path / 'raw_trials.json').read_bytes()
    invalid = json.loads((tmp_path / 'invalid_trials.json').read_text())
    assert json.loads(raw)['trials'] == trials
    assert invalid['raw_trials_sha256'] == hashlib.sha256(raw).hexdigest()
    assert (tmp_path / 'raw_trials.sha256').read_text().startswith(invalid['raw_trials_sha256'])
    assert 'conservatism check failed' in invalid['summary_error']
    assert not (tmp_path / 'stop_budget.json').exists()
