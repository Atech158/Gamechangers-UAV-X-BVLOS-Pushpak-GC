#!/usr/bin/env python3
"""PROVISIONAL — pending organizer written confirmation.

SITL-only brake measurement using the first-flight safety lifecycle.
"""
import argparse
import asyncio
import hashlib
import json
import logging
import math
import sys
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

logger = logging.getLogger(__name__)

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT / 'src') not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT / 'src'))


def _number(value, name, *, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    if value < 0 or (positive and value == 0):
        raise ValueError(f"{name} must be {'positive' if positive else 'nonnegative'}")
    return float(value)


def _p95(values):
    # Nearest-rank percentile; no interpolation toward a smaller observation.
    ordered = sorted(values)
    return ordered[math.ceil(0.95 * len(ordered)) - 1]


def health_problems(telemetry, now, *, max_age_s, ekf_ratio_max=1.0):
    """Fail closed unless all D4 inputs are known, fresh and healthy."""
    from pymavlink import mavutil

    mav = mavutil.mavlink
    max_age_s = _number(max_age_s, 'max_age_s', positive=True)
    now = _number(now, 'now')
    problems = []
    for field in ('pos_rx_monotonic', 'vel_rx_monotonic', 'gps_rx_monotonic', 'ekf_rx_monotonic'):
        stamp = getattr(telemetry, field, None)
        if (isinstance(stamp, bool) or not isinstance(stamp, (int, float))
                or not math.isfinite(stamp) or not 0 <= now - stamp <= max_age_s):
            problems.append(f'{field} missing, stale or in the future')
    flags = getattr(telemetry, 'ekf_flags', None)
    required = mav.EKF_ATTITUDE | mav.EKF_VELOCITY_HORIZ | mav.EKF_POS_HORIZ_ABS
    forbidden = mav.EKF_CONST_POS_MODE | mav.EKF_UNINITIALIZED | mav.EKF_GPS_GLITCHING
    if (isinstance(flags, bool) or not isinstance(flags, int)
            or flags & required != required or flags & forbidden):
        problems.append('EKF flags missing or degraded')
    variance = getattr(telemetry, 'ekf_pos_horiz_variance', None)
    if (isinstance(variance, bool) or not isinstance(variance, (int, float))
            or not math.isfinite(variance) or not 0 <= variance < ekf_ratio_max):
        problems.append('EKF horizontal ratio unknown or degraded')
    fix = getattr(telemetry, 'gps_fix_type', None)
    if not isinstance(fix, str) or not fix.startswith('FIX_') or not fix[4:].isdigit() or int(fix[4:]) < 3:
        problems.append('GPS fix unknown or below 3D')
    satellites = getattr(telemetry, 'gps_satellites', None)
    if isinstance(satellites, bool) or not isinstance(satellites, int) or not 6 <= satellites < 255:
        problems.append('GPS satellite count unknown')
    return problems


def motion_health_problems(telemetry, now, *, max_age_s, ekf_ratio_max=1.0):
    """Check freshness, health, and finite motion data before a command."""
    problems = health_problems(telemetry, now, max_age_s=max_age_s, ekf_ratio_max=ekf_ratio_max)
    values = [getattr(telemetry, field, None) for field in ('local_x_m', 'local_y_m', 'local_z_m')]
    velocity = getattr(telemetry, 'velocity_ned', None)
    if not isinstance(velocity, (tuple, list)) or len(velocity) != 3:
        problems.append('velocity unknown')
    else:
        values.extend(velocity)
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
           for value in values):
        problems.append('position or velocity unknown or non-finite')
    return problems


def analyze_climb_abort(samples, *, decision_monotonic, send_monotonic,
                        position_age_s, velocity_age_s):
    """Measure the first observed vertical deceleration after a gated climb abort."""
    decision = _number(decision_monotonic, 'decision_monotonic')
    send = _number(send_monotonic, 'send_monotonic')
    if send <= decision or len(samples) < 2:
        raise ValueError('incomplete climb interruption')
    for sample in samples:
        for key in ('rx_monotonic', 'boot_s', 'up_m', 'up_velocity_mps', 'variance'):
            value = sample[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'invalid climb sample {key}')
        if sample['variance'] < 0:
            raise ValueError('invalid climb variance')
    if any(b['rx_monotonic'] <= a['rx_monotonic'] or b['boot_s'] <= a['boot_s']
           for a, b in zip(samples, samples[1:])):
        raise ValueError('climb samples must have strictly increasing source times')
    prior = [i for i, sample in enumerate(samples) if sample['rx_monotonic'] <= send]
    if not prior:
        raise ValueError('missing pre-send climb sample')
    for i in range(prior[-1] + 1, len(samples)):
        a, b = samples[i - 1], samples[i]
        if ((a['up_velocity_mps'] - b['up_velocity_mps']) / (b['boot_s'] - a['boot_s']) > 0.3):
            return {'decision_monotonic': decision, 'send_monotonic': send,
                    'response_rx_monotonic': b['rx_monotonic'],
                    'processing_delay_s': send - decision,
                    'command_response_latency_s': b['rx_monotonic'] - send,
                    'position_age_s': _number(position_age_s, 'position_age_s', positive=True),
                    'velocity_age_s': _number(velocity_age_s, 'velocity_age_s', positive=True),
                    'ekf_pos_horiz_variance_max': max(s['variance'] for s in samples),
                    'samples': samples}
    raise ValueError('no observed climb deceleration')


def analyze_horizontal_trial(samples, *, direction, decision_monotonic, send_monotonic,
                             position_age_s, velocity_age_s):
    """Derive a conservative stop observation from distinct position messages.

    Each sample contains host receive time, its own autopilot boot time, east
    and north position/velocity, and EKF horizontal variance. Deceleration is
    computed in simulation time; response and processing use the host clock.
    """
    decision_monotonic = _number(decision_monotonic, 'decision_monotonic')
    send_monotonic = _number(send_monotonic, 'send_monotonic')
    position_age_s = _number(position_age_s, 'position_age_s')
    velocity_age_s = _number(velocity_age_s, 'velocity_age_s')
    if len(samples) < 3 or send_monotonic < decision_monotonic:
        raise ValueError('missing samples or invalid command timestamps')
    dx, dy = direction
    length = math.hypot(dx, dy)
    if not math.isfinite(length) or length == 0:
        raise ValueError('invalid direction')
    dx, dy = dx / length, dy / length
    required = ('rx_monotonic', 'boot_s', 'x', 'y', 'vx', 'vy', 'variance')
    for s in samples:
        for k in required:
            v = s[k]
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                raise ValueError(f'invalid sample {k}')
        if s['variance'] < 0:
            raise ValueError('invalid variance')
    if any(b['rx_monotonic'] <= a['rx_monotonic'] or b['boot_s'] <= a['boot_s']
           for a, b in zip(samples, samples[1:])):
        raise ValueError('samples must have strictly increasing source times')
    prior = [i for i, s in enumerate(samples) if s['rx_monotonic'] <= send_monotonic]
    if not prior:
        raise ValueError('no sample before send')
    start_index = prior[-1]
    start = samples[start_index]
    speed = lambda s: s['vx'] * dx + s['vy'] * dy
    v0 = _number(speed(start), 'v0_mps', positive=True)
    response_index = None
    for i in range(start_index + 1, len(samples)):
        prev, cur = samples[i - 1], samples[i]
        if (cur['rx_monotonic'] > send_monotonic and
                (speed(prev) - speed(cur)) / (cur['boot_s'] - prev['boot_s']) > 0.3):
            response_index = i
            break
    if response_index is None:
        raise ValueError('no observed deceleration')
    stop_index = next((i for i in range(response_index, len(samples))
                       if math.hypot(samples[i]['vx'], samples[i]['vy']) <= 0.2), None)
    if stop_index is None:
        raise ValueError('no observed stop')
    stop = samples[stop_index]
    if samples[-1]['boot_s'] - stop['boot_s'] < 10.0:
        raise ValueError('stop drift observation shorter than 10 simulated seconds')
    # Include the first sample at or beyond the end, to avoid omitting motion
    # between the last sample inside the window and its end.
    end_index = next(i for i in range(stop_index, len(samples))
                     if samples[i]['boot_s'] >= stop['boot_s'] + 10.0)
    drift_samples = samples[stop_index:end_index + 1]
    stopping_distance = (stop['x'] - start['x']) * dx + (stop['y'] - start['y']) * dy
    duration = stop['boot_s'] - start['boot_s']
    if duration <= 0:
        raise ValueError('invalid stopping duration')
    return {
        'v0_mps': v0, 'stopping_distance_m': stopping_distance,
        'time_to_stop_s': duration,
        'mean_deceleration_mps2': (v0 - max(0.0, speed(stop))) / duration,
        'command_response_latency_s': samples[response_index]['rx_monotonic'] - send_monotonic,
        'processing_delay_s': send_monotonic - decision_monotonic,
        'position_age_s': position_age_s, 'velocity_age_s': velocity_age_s,
        'tracking_error_m': max(abs((s['x'] - samples[0]['x']) * dy - (s['y'] - samples[0]['y']) * dx)
                                for s in samples),
        'ekf_pos_horiz_variance_max': max(s['variance'] for s in samples),
        'hold_drift_m': max(math.hypot(s['x'] - stop['x'], s['y'] - stop['y']) for s in drift_samples),
        'decision_monotonic': decision_monotonic, 'send_monotonic': send_monotonic,
        'response_rx_monotonic': samples[response_index]['rx_monotonic'],
        'stop_rx_monotonic': stop['rx_monotonic'], 'samples': samples,
    }


async def measure_horizontal_leg(session, *, target, direction, speed_mps, pad,
                                 min_pad_distance_m=0.0, timeout_s=240.0, record=None):
    """Measure one leg through a supervised, gated session.

    The session must implement goto, next_sample, check, and hold. hold returns
    the actual host-monotonic send time, and check must raise on degraded
    telemetry or a safety stop. Samples are LOCAL_POSITION_NED observations.
    """
    speed_mps = _number(speed_mps, 'speed_mps', positive=True)
    timeout_s = _number(timeout_s, 'timeout_s', positive=True)
    min_pad_distance_m = _number(min_pad_distance_m, 'min_pad_distance_m')
    length = math.hypot(*direction)
    if not math.isfinite(length) or length <= 0:
        raise ValueError('invalid leg direction')
    dx, dy = direction[0] / length, direction[1] / length
    deadline = time.monotonic() + timeout_s
    samples = []
    if record is None:
        record = {}
    record.update(status='IN_PROGRESS', target=list(target), samples=samples, resync_discarded_samples=0)
    steady_since = None
    decision = send = None
    hold_task = None
    stop_boot = None
    position_age = velocity_age = None
    logger.info('Horizontal trial started: %s', record.get('direction', 'unspecified'))
    try:
        await asyncio.wait_for(session.resync(record), max(0.001, deadline - time.monotonic()))
        await session.check()
        await session.goto(target)
        while time.monotonic() < deadline:
            await session.check()
            sample = await asyncio.wait_for(session.next_sample(), timeout=max(0.001, deadline - time.monotonic()))
            if samples and (sample['rx_monotonic'] <= samples[-1]['rx_monotonic'] or
                            sample['boot_s'] <= samples[-1]['boot_s']):
                raise ValueError('position sample time did not advance')
            samples.append(sample)
            if decision is None:
                # A scalar speed match can include lateral motion. Require
                # the velocity vector to match the commanded straight leg.
                velocity_error = math.hypot(sample['vx'] - speed_mps * dx,
                                            sample['vy'] - speed_mps * dy)
                if velocity_error < 0.3:
                    steady_since = sample['boot_s'] if steady_since is None else steady_since
                else:
                    steady_since = None
                pad_distance = math.hypot(sample['x'] - pad[0], sample['y'] - pad[1])
                if min_pad_distance_m and pad_distance < min_pad_distance_m:
                    raise ValueError('return crossed the minimum pad distance before reaching steady speed')
                if (steady_since is not None and sample['boot_s'] - steady_since >= 2.0
                        and pad_distance >= min_pad_distance_m):
                    # check() must be re-evaluated immediately before dispatch.
                    await session.check()
                    decision = time.monotonic()
                    position_age = decision - sample['pos_rx_monotonic']
                    velocity_age = decision - sample['vel_rx_monotonic']
                    max_age = getattr(session, 'max_age_s', math.inf)
                    if not (0 <= position_age <= max_age and 0 <= velocity_age <= max_age):
                        raise MeasurementDegraded('decision sample is stale')
                    hold_task = asyncio.create_task(session.hold())
            else:
                if hold_task.done() and send is None:
                    send = hold_task.result()
                    _number(send, 'hold send timestamp', positive=True)
                if send is not None and sample['rx_monotonic'] > send:
                    if stop_boot is None and math.hypot(sample['vx'], sample['vy']) <= 0.2:
                        stop_boot = sample['boot_s']
                    if stop_boot is not None and sample['boot_s'] - stop_boot >= 10.0:
                        result = analyze_horizontal_trial(samples, direction=direction,
                            decision_monotonic=decision, send_monotonic=send,
                            position_age_s=position_age, velocity_age_s=velocity_age)
                        result['resync_discarded_samples'] = record['resync_discarded_samples']
                        if record is not None:
                            record.update(result, status='VALID')
                        return result
        raise TimeoutError('measurement leg timed out')
    except (MeasurementDegraded, ValueError, TimeoutError, asyncio.TimeoutError) as exc:
        if record is not None:
            record.update(status='INVALID', reason=str(exc), decision_monotonic=decision,
                          send_monotonic=send)
        raise
    finally:
        logger.info('Horizontal trial stopped: %s, result %s%s', record.get('direction', 'unspecified'),
                    record.get('status'), ': ' + record['reason'] if record.get('reason') else '')
        if hold_task is not None and not hold_task.done():
            # Do not leave a dispatched command running without its supervisor.
            await asyncio.shield(hold_task)


class MeasurementDegraded(RuntimeError):
    """The last target remains active; no new measurement command is permitted."""


def validate_measurement_route(orchestrator, *, sysid=1, target_x=-250.0):
    """Validate the one-aircraft climb column and complete out-and-back leg."""
    vehicles = orchestrator.uavsim_manifest.vehicles
    if len(vehicles) != 1 or int(vehicles[0].sysid) != int(sysid):
        raise ValueError('measurement requires a one-vehicle world with the requested sysid')
    vehicle = vehicles[0]
    if len(orchestrator.fleet_identities) != 1 or orchestrator.parked_identities:
        raise ValueError('measurement requires exactly one selected aircraft and no parked aircraft')
    cfg = orchestrator.fleet_safety_cfg
    if cfg is None or not all((cfg.strict_prearm, cfg.enforce_min_separation,
                               cfg.require_link_failsafe, cfg.require_flight_pins,
                               cfg.link_failsafe_drill)):
        raise ValueError('required first-flight gates must be enabled')
    if orchestrator.short_hop is None or orchestrator.short_hop.return_mode != 'guided':
        raise ValueError('guarded return-to-spawn profile required')
    pad_x, pad_y, _ = vehicle.spawn_enu
    x = float(target_x)
    alt = float(orchestrator.altitude_plan.altitude(vehicle.name))
    if not all(math.isfinite(v) for v in (pad_x, pad_y, x, alt)) or abs(alt - 20.0) > 1e-6:
        raise ValueError('invalid pad, target, or 20 m layer')
    if x - pad_x < 100.0:
        raise ValueError('measurement leg too short for the required return trial')
    fence = orchestrator.config.safety.geofence
    for east, north in ((pad_x, pad_y), (x, pad_y)):
        if not (fence.min_x_m <= east <= fence.max_x_m and fence.min_y_m <= north <= fence.max_y_m):
            raise ValueError('measurement route outside geofence')
    if not fence.min_alt_m <= alt <= fence.max_alt_m:
        raise ValueError('measurement layer outside geofence')
    # The geofence is rectangular, so both endpoints prove the straight leg
    # lies inside it. ShortHop performs its existing fleet/path validation too.
    hop = orchestrator.short_hop
    hop.leg_east_m = x - pad_x
    hop.leg_north_m = 0.0
    hop.max_leg_m = max(hop.max_leg_m, hop.leg_east_m)
    problems = hop.conflicts(orchestrator.fleet_identities, orchestrator.altitude_plan, cfg, fence)
    if problems:
        raise ValueError(f'measurement route rejected: {problems}')
    return (pad_x, pad_y, alt), (x, pad_y, alt)


class OrchestratorSession:
    """Adapter for the existing orchestrator command and supervision gates."""

    def __init__(self, orchestrator, uav_id, *, max_age_s, ekf_ratio_max=1.0):
        self.orchestrator = orchestrator
        self.uav_id = uav_id
        self.drone = orchestrator.drones[uav_id]
        self.iface = self.drone.iface
        self.max_age_s = _number(max_age_s, 'max_age_s', positive=True)
        self.ekf_ratio_max = _number(ekf_ratio_max, 'ekf_ratio_max', positive=True)
        self.last_sequence = self.iface._position_sample_seq
        self.degraded = False
        self.active_target = None

    async def check(self):
        orchestrator = self.orchestrator
        good, why = orchestrator._commandable(self.uav_id)
        problems = motion_health_problems(self.iface.telemetry, time.monotonic(), max_age_s=self.max_age_s, ekf_ratio_max=self.ekf_ratio_max)
        if not good:
            problems.append(why)
        if orchestrator._progress_stopped() or self.uav_id in orchestrator._guidance_suspended:
            problems.append('orchestrator stopped or suspended guidance')
        if problems:
            self.degraded = True
        if self.degraded:
            raise MeasurementDegraded('; '.join(problems) or 'measurement degradation latched')

    def _validate_sample(self, sample):
        problems = health_problems(SimpleNamespace(**sample), sample['rx_monotonic'],
                                   max_age_s=self.max_age_s, ekf_ratio_max=self.ekf_ratio_max)
        problems += health_problems(SimpleNamespace(**sample), time.monotonic(),
                                    max_age_s=self.max_age_s, ekf_ratio_max=self.ekf_ratio_max)
        if problems:
            self.degraded = True
            raise MeasurementDegraded('sample health: ' + '; '.join(problems))

    async def resync(self, record=None):
        """PROVISIONAL — pending organizer written confirmation: start at the newest healthy observation."""
        await self.check()
        snapshot = tuple(self.iface.position_samples)
        if not snapshot:
            # No baseline exists yet; the normal reader retains its overrun check.
            await self.next_sample()
            return
        latest = snapshot[-1]
        discarded = max(0, latest['sequence'] - self.last_sequence - 1)
        if record is not None:
            record['resync_discarded_samples'] = record.get('resync_discarded_samples', 0) + discarded
        self.last_sequence = latest['sequence']
        self._validate_sample(latest)

    async def next_sample(self):
        while True:
            await self.check()
            snapshot = tuple(self.iface.position_samples)
            pending = [sample for sample in snapshot if sample['sequence'] > self.last_sequence]
            if pending:
                first = pending[0]
                if first['sequence'] != self.last_sequence + 1:
                    self.degraded = True
                    raise MeasurementDegraded('position sample history overrun')
                self.last_sequence = first['sequence']
                self._validate_sample(first)
                return dict(first)
            await asyncio.sleep(0.02)

    async def goto(self, target):
        from uavx.coordinates import local_xy_to_gps
        from uavx.flight.command_delivery import Owner

        await self.check()
        lat, lon = local_xy_to_gps(target[0], target[1])
        if not await self.orchestrator._dispatch(self.uav_id, 'goto_location', Owner.MISSION,
                                                  lat, lon, target[2]):
            raise MeasurementDegraded('gated goto was not delivered')
        self.active_target = target

    async def timed_position_command(self, dispatch):
        """Timestamp the actual MAVLink position-target send within the existing gate."""
        await self.check()
        mav = self.iface._conn.mav
        original = mav.set_position_target_local_ned_send
        sends = []

        def observed(*args, **kwargs):
            good, why = self.orchestrator._commandable(self.uav_id)
            problems = motion_health_problems(self.iface.telemetry, time.monotonic(), max_age_s=self.max_age_s, ekf_ratio_max=self.ekf_ratio_max)
            if len(args) >= 8 and any(not isinstance(value, (int, float)) or isinstance(value, bool)
                                      or not math.isfinite(value) for value in args[5:8]):
                problems.append('hold target contains a non-finite coordinate')
            if (self.degraded or not good or problems or self.orchestrator._stop_request is not None
                    or self.uav_id in self.orchestrator._guidance_suspended):
                self.degraded = True
                raise MeasurementDegraded(f'hold send refused: {why}; {problems}')
            sends.append(time.monotonic())
            offset = getattr(self.iface, '_local_offset', None) or (0.0, 0.0)
            if len(args) >= 8:
                self.active_target = (float(args[6]) + offset[0], float(args[5]) + offset[1], -float(args[7]))
            return original(*args, **kwargs)

        mav.set_position_target_local_ned_send = observed
        try:
            result = await dispatch()
        finally:
            mav.set_position_target_local_ned_send = original
        if result is not True or len(sends) != 1:
            raise MeasurementDegraded(f'hold delivery or send timestamp uncertain ({len(sends)} sends)')
        return sends[0]

    async def hold(self):
        from uavx.flight.command_delivery import Owner
        return await self.timed_position_command(
            lambda: self.orchestrator._dispatch(self.uav_id, 'hold', Owner.MISSION))


async def measure_climb_abort(session, climb_task, *, trigger_alt_m=10.0, timeout_s=240.0, record=None):
    """Interrupt a monitored climb cooperatively and measure its vertical response."""
    trigger_alt_m = _number(trigger_alt_m, 'trigger_alt_m', positive=True)
    deadline = time.monotonic() + _number(timeout_s, 'timeout_s', positive=True)
    samples = []
    if record is None:
        record = {}
    record.update(status='IN_PROGRESS', samples=samples, resync_discarded_samples=0)
    logger.info('Climb abort trial started')
    interrupt = None
    decision = send = None
    pos_age = vel_age = None
    try:
        await asyncio.wait_for(session.resync(record), max(0.001, deadline - time.monotonic()))
        while time.monotonic() < deadline:
            await session.check()
            sample = await asyncio.wait_for(session.next_sample(), max(0.001, deadline - time.monotonic()))
            samples.append(sample)
            if decision is None:
                if climb_task.done():
                    raise ValueError('climb ended before abort measurement')
                if sample['up_m'] >= trigger_alt_m and sample['up_velocity_mps'] > 0:
                    await session.check()
                    decision = time.monotonic()
                    pos_age = decision - sample['pos_rx_monotonic']
                    vel_age = decision - sample['vel_rx_monotonic']
                    max_age = getattr(session, 'max_age_s', math.inf)
                    if not (0 <= pos_age <= max_age and 0 <= vel_age <= max_age):
                        raise MeasurementDegraded('climb decision sample is stale')

                    async def interrupt_climb():
                        result = await session.orchestrator._interrupt_climb(
                            session.uav_id, climb_task, 'MEASUREMENT_ABORT',
                            'PROVISIONAL — pending organizer written confirmation', True)
                        return result == 'INTERRUPTED_HELD'

                    interrupt = asyncio.create_task(session.timed_position_command(interrupt_climb))
            elif interrupt.done():
                if send is None:
                    send = interrupt.result()
                try:
                    result = analyze_climb_abort(samples, decision_monotonic=decision, send_monotonic=send,
                                                 position_age_s=pos_age, velocity_age_s=vel_age)
                    result['resync_discarded_samples'] = record['resync_discarded_samples']
                    if record is not None:
                        record.update(result, status='VALID')
                    logger.info('Climb abort trial stopped: VALID')
                    return result
                except ValueError as exc:
                    if str(exc) != 'no observed climb deceleration':
                        raise
        raise TimeoutError('climb abort measurement timed out')
    except (MeasurementDegraded, ValueError, TimeoutError, asyncio.TimeoutError) as exc:
        if record is not None:
            record.update(status='INVALID', reason=str(exc), decision_monotonic=decision,
                          send_monotonic=send)
        raise
    finally:
        if record.get('status') != 'VALID':
            logger.info('Climb abort trial stopped: %s (%s)', record.get('status'), record.get('reason', 'interrupted'))
        if interrupt is not None and not interrupt.done():
            await asyncio.shield(interrupt)


async def wait_for_target(session, target, *, timeout_s=240.0, tolerance_m=2.0, record=None):
    """Wait for an already-dispatched target under the session's safety gate."""
    deadline = time.monotonic() + _number(timeout_s, 'timeout_s', positive=True)
    await asyncio.wait_for(session.resync(record), max(0.001, deadline - time.monotonic()))
    while time.monotonic() < deadline:
        await session.check()
        sample = await asyncio.wait_for(session.next_sample(), max(0.001, deadline - time.monotonic()))
        if (math.hypot(sample['x'] - target[0], sample['y'] - target[1]) <= tolerance_m
                and abs(sample['up_m'] - target[2]) <= tolerance_m
                and math.hypot(sample['vx'], sample['vy']) < 0.3):
            return
    raise TimeoutError('target arrival not confirmed')


async def measure_all_horizontal_trials(session, pad, target, speed_mps, *, timeout_s=240.0, records=None):
    """Four departure holds followed by a hold on a return toward the pad."""
    delta = (target[0] - pad[0], target[1] - pad[1])
    trials = []
    for i in range(4):
        record = {'direction': 'departure'}
        if records is not None:
            records.append(record)
        trial = await measure_horizontal_leg(session, target=target, direction=delta,
            speed_mps=speed_mps, pad=pad, timeout_s=timeout_s, record=record)
        trial['direction'] = 'departure'
        trials.append(trial)
        if i < 3:
            await session.goto(pad)
            await wait_for_target(session, pad, timeout_s=timeout_s, record=record)
            trial['resync_discarded_samples'] = record['resync_discarded_samples']
    await session.goto(target)
    await wait_for_target(session, target, timeout_s=timeout_s, record=record)
    trial['resync_discarded_samples'] = record['resync_discarded_samples']
    record = {'direction': 'return'}
    if records is not None:
        records.append(record)
    trial = await measure_horizontal_leg(session, target=pad, direction=(-delta[0], -delta[1]),
        speed_mps=speed_mps, pad=pad, min_pad_distance_m=80.0, timeout_s=timeout_s, record=record)
    trial['direction'] = 'return'
    trials.append(trial)
    return trials


from uavx.swarm_orchestrator import SwarmOrchestrator


class MeasurementOrchestrator(SwarmOrchestrator):
    """PROVISIONAL — pending organizer written confirmation."""

    def __init__(self, *args, measurement_sysid=1, measurement_settings=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.measurement_sysid = measurement_sysid
        self.measurement_settings = measurement_settings or {'position_uncertainty_m': 1.5, 'ekf_ratio_max': 1.0, 'telemetry_max_age_s': 5.0}
        self.measurement_pad, self.measurement_target = validate_measurement_route(self, sysid=measurement_sysid)
        self.measurement_session = None
        self.measurement_climb_task = None
        self.measurement_climb = None
        self.measurement_trials = None
        self.measurement_records = []
        self.measurement_climb_record = {}
        self.measurement_degraded = False
        self.measurement_error = None

    def _measurement_session(self, u_id):
        if self.measurement_session is None:
            self.measurement_session = OrchestratorSession(self, u_id, max_age_s=self.measurement_settings['telemetry_max_age_s'],
                                                       ekf_ratio_max=self.measurement_settings['ekf_ratio_max'])
        return self.measurement_session

    def _latch_measurement_degraded(self, reason):
        self.measurement_degraded = True
        self.measurement_error = self.measurement_error or str(reason)
        if self.measurement_session is not None:
            self.measurement_session.degraded = True

    async def _strict_prearm_failures(self):
        problems = await super()._strict_prearm_failures()
        if not problems:
            for u_id in self._active_vehicle_ids():
                try:
                    await self._measurement_session(u_id).check()
                except MeasurementDegraded as exc:
                    problems.append(f'{u_id}: measurement health: {exc}')
        return problems

    async def _dispatch(self, u_id, op, owner, *args):
        if op == 'takeoff':
            # No await between this fresh snapshot and the existing gate.
            await self._measurement_session(u_id).check()
        return await super()._dispatch(u_id, op, owner, *args)

    async def _takeoff_safety_tick(self, tasks):
        await super()._takeoff_safety_tick(tasks)
        for u_id, task in tasks.items():
            session = self._measurement_session(u_id)
            try:
                await session.check()
            except MeasurementDegraded as exc:
                self._latch_measurement_degraded(exc)
                continue
            if self.measurement_climb_task is None and self.climb_status.get(u_id) == 'CLIMBING':
                session.active_target = self.measurement_pad
                self.measurement_climb_task = asyncio.create_task(measure_climb_abort(session, task, record=self.measurement_climb_record))

    async def _climb_wave_monitored(self, wave, alts, timeout_s):
        results = await super()._climb_wave_monitored(wave, alts, timeout_s)
        u_id = wave[0]
        task = self.measurement_climb_task
        if task is None:
            self.measurement_climb_record.update(
                status='INVALID', reason=self.measurement_error or 'climb not observed', samples=[])
            self._request_stop('MEASUREMENT_CLIMB_NOT_OBSERVED')
            return results
        while not task.done():
            if self.climb_status.get(u_id) == 'INTERRUPTED_HELD' and not self._progress_stopped():
                self.climb_status[u_id] = 'CLIMBED'
            await self._takeoff_safety_tick({})
            await asyncio.sleep(0.05)
        try:
            self.measurement_climb = task.result()
            if self.measurement_degraded or self._progress_stopped():
                raise MeasurementDegraded(self.measurement_error or 'climb safety stop')
            await self._measurement_session(u_id).goto(self.measurement_pad)
            self.climb_status[u_id] = 'CLIMBED'
            return {u_id: 'CLIMBED'}
        except (MeasurementDegraded, ValueError, TimeoutError) as exc:
            self._latch_measurement_degraded(exc)
            self.measurement_climb_record.update(status='INVALID', reason=str(exc))
            self._request_stop('MEASUREMENT_CLIMB_FAILED', str(exc))
            return results

    async def _run_short_hop(self):
        self.mission_clock = self._build_mission_clock()
        self.mission_clock.start()
        if self.short_hop.require_camera:
            self._camera_watch_from = self.mission_clock.sim_elapsed_s
        if self.short_hop.min_rtf > 0:
            self.mission_clock.low_rtf_floor = self.short_hop.min_rtf
        self._mission_phase = 'LEG'
        self._start_hop_safety()
        u_id = self.fleet_identities[0].name
        session = self._measurement_session(u_id)
        try:
            await wait_for_target(session, self.measurement_pad, timeout_s=self.short_hop.leg_timeout_wall_s,
                                  record=self.measurement_climb_record)
            self.measurement_climb['resync_discarded_samples'] = self.measurement_climb_record['resync_discarded_samples']
            self.measurement_trials = await measure_all_horizontal_trials(
                session, self.measurement_pad, self.measurement_target, session.drone.speed_command_mps,
                timeout_s=self.short_hop.leg_timeout_wall_s, records=self.measurement_records)
            self._termination_reason = 'SHORT_HOP_COMPLETE'
        except (MeasurementDegraded, ValueError, TimeoutError, asyncio.TimeoutError) as exc:
            self._latch_measurement_degraded(exc)
            self._request_stop('MEASUREMENT_FAILED', str(exc))
            self._termination_reason = 'MEASUREMENT_FAILED'


def summarize_trials(trials):
    """Summarize complete, independently measured trials; reject ambiguous data.

    Response latency is measured from command send to first deceleration. The
    distance is measured from command send to stop, in the direction of travel.
    Each age is measured at the decision. Missing EKF variance is reported as
    unavailable, never silently assumed to be zero.
    """
    if not trials:
        raise ValueError("at least one complete trial is required")
    equivalents, means, ages, latencies, errors, uncertainties = [], [], [], [], [], []
    variance_missing = False
    estimators = []
    for t in trials:
        v = _number(t['v0_mps'], 'v0_mps', positive=True)
        distance = _number(t['stopping_distance_m'], 'stopping_distance_m', positive=True)
        latency = _number(t['command_response_latency_s'], 'command_response_latency_s')
        effective_distance = distance - v * latency
        equivalent = v * v / (2 * effective_distance) if effective_distance > 0 else None
        if equivalent is not None:
            equivalents.append(equivalent)
        estimators.append({'covered_by_latency': equivalent is None,
                           'equivalent_deceleration_mps2': equivalent})
        means.append(_number(t['mean_deceleration_mps2'], 'mean_deceleration_mps2', positive=True))
        ages.extend((_number(t['position_age_s'], 'position_age_s'),
                     _number(t['velocity_age_s'], 'velocity_age_s')))
        latencies.append(latency)
        errors.append(_number(t['tracking_error_m'], 'tracking_error_m'))
        # ArduPilot EKF_STATUS_REPORT.pos_horiz_variance is an innovation
        # test ratio, not a position covariance in m². It cannot be converted
        # to metres; require an independently measured uncertainty instead.
        uncertainty = t.get('position_uncertainty_m')
        if uncertainty is None:
            variance_missing = True
        else:
            uncertainties.append(_number(uncertainty, 'position_uncertainty_m'))
        variance = t.get('ekf_pos_horiz_variance_max')
        if variance is None:
            variance_missing = True
        else:
            _number(variance, 'ekf_pos_horiz_variance_max')
    equivalent_min, mean_min = min(equivalents, default=None), min(means)
    return {
        'status': 'PROVISIONAL — pending organizer written confirmation',
        'trial_count': len(trials),
        'equivalent_deceleration_min_mps2': equivalent_min,
        'observed_mean_deceleration_min_mps2': mean_min,
        'a_min_mps2': min([mean_min, *equivalents]),
        'trial_estimators': estimators,
        'telemetry_age_p95_s': _p95(ages),
        'telemetry_age_max_s': max(ages),
        'command_response_latency_max_s': max(latencies),
        'tracking_error_max_m': max(errors),
        'position_uncertainty_max_m': None if variance_missing else max(uncertainties),
    }


def write_measurement(output_dir, trials, *, climb_abort, flight_id, sim_revision, mission_revision,
                      commanded_speed_mps, position_uncertainty_m=None):
    """Preserve raw evidence and its hash before attempting any summary."""
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    raw = (json.dumps({'trials': trials, 'climb_abort': climb_abort}, indent=2,
                      sort_keys=True, allow_nan=False) + '\n').encode()
    (directory / 'raw_trials.json').write_bytes(raw)
    digest = hashlib.sha256(raw).hexdigest()
    (directory / 'raw_trials.sha256').write_text(digest + '  raw_trials.json\n')
    try:
        return _write_measurement_summary(output_dir, trials, climb_abort=climb_abort,
            flight_id=flight_id, sim_revision=sim_revision, mission_revision=mission_revision,
            commanded_speed_mps=commanded_speed_mps, position_uncertainty_m=position_uncertainty_m)
    except Exception as exc:
        (directory / 'invalid_trials.json').write_text(json.dumps({
            'status': 'INVALID', 'summary_error': str(exc), 'raw_trials_sha256': digest,
            'raw_trials_path': 'raw_trials.json'}, indent=2) + '\n')
        raise


def _write_measurement_summary(output_dir, trials, *, climb_abort, flight_id, sim_revision, mission_revision,
                      commanded_speed_mps, position_uncertainty_m=None):
    """Write a D5 budget bound to the exact raw bytes, after validating all inputs.

    The caller must supply only complete flight observations. No budget is emitted
    for missing values: zero is not a valid positive D5 bound either.
    """
    if len(trials) != 5:
        raise ValueError('four departure trials and one return trial are required')
    if [t.get('direction') for t in trials] != ['departure'] * 4 + ['return']:
        raise ValueError('unexpected trial directions')
    for name, value in (('flight_id', flight_id), ('sim_revision', sim_revision),
                        ('mission_revision', mission_revision)):
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'{name} must be nonempty')
    speed = _number(commanded_speed_mps, 'commanded_speed_mps', positive=True)
    if position_uncertainty_m is not None:
        assumed = _number(position_uncertainty_m, 'configured position uncertainty', positive=True)
        trials = [dict(t, position_uncertainty_m=assumed) for t in trials]
        climb_abort = dict(climb_abort, position_uncertainty_m=assumed)
    summary = summarize_trials(trials)
    # The climb interruption is part of the measured command path, not merely
    # a latency scalar supplied without evidence. Its freshness and uncertainty
    # contribute to the same maxima used by the staged profile.
    climb_times = [_number(climb_abort[k], k) for k in
                   ('decision_monotonic', 'send_monotonic', 'response_rx_monotonic')]
    decision, send, response_rx = climb_times
    if not decision < send < response_rx:
        raise ValueError('invalid climb-abort timestamp order')
    if not math.isclose(climb_abort['processing_delay_s'], send - decision, abs_tol=1e-8):
        raise ValueError('climb processing delay does not match timestamps')
    if not math.isclose(climb_abort['command_response_latency_s'], response_rx - send, abs_tol=1e-8):
        raise ValueError('climb response latency does not match timestamps')
    climb_age = max(_number(climb_abort[k], k, positive=True)
                    for k in ('position_age_s', 'velocity_age_s'))
    climb_uncertainty = _number(climb_abort.get('position_uncertainty_m'),
                                'climb position_uncertainty_m', positive=True)
    measured_climb = analyze_climb_abort(climb_abort['samples'], decision_monotonic=decision,
        send_monotonic=send, position_age_s=climb_abort['position_age_s'],
        velocity_age_s=climb_abort['velocity_age_s'])
    if (not math.isclose(measured_climb['response_rx_monotonic'], response_rx, abs_tol=1e-8)
            or not math.isclose(measured_climb['ekf_pos_horiz_variance_max'],
                                climb_abort['ekf_pos_horiz_variance_max'], abs_tol=1e-8)):
        raise ValueError('climb observation does not match samples')
    delay = max(_number(t['processing_delay_s'], 'processing_delay_s', positive=True)
                for t in [*trials, climb_abort])
    response = max(summary['command_response_latency_max_s'],
                   _number(climb_abort['command_response_latency_s'],
                           'climb command_response_latency_s', positive=True))
    drift = max(_number(t['hold_drift_m'], 'hold_drift_m', positive=True) for t in trials)
    for name in ('a_min_mps2', 'telemetry_age_max_s', 'command_response_latency_max_s',
                 'tracking_error_max_m', 'position_uncertainty_max_m'):
        _number(summary[name], name, positive=True)
    directory = Path(output_dir)
    raw_path = directory / 'raw_trials.json'
    raw = raw_path.read_bytes()
    # PROVISIONAL — pending organizer written confirmation. The climb trace
    # ends at response, so it cannot supply a stopping-distance comparison.
    total_latency = response + max(summary['telemetry_age_max_s'], climb_age) + delay
    comparisons = []
    for index, trial in enumerate(trials):
        v = trial['v0_mps']
        observed = trial['stopping_distance_m']
        predicted = v * total_latency + v * v / (2 * summary['a_min_mps2'])
        comparisons.append({'trial_index': index, 'direction': trial['direction'],
                            'observed_stopping_distance_m': observed,
                            'predicted_stopping_distance_m': predicted,
                            **summary['trial_estimators'][index]})
        if predicted < observed:
            raise ValueError(f'conservatism check failed for trial {index}: {predicted} < {observed}')
    summary['conservatism_check'] = comparisons
    summary['climb_abort_conservatism_check'] = 'unavailable: stop not observed'
    summary['observed_stopping_distance_max_m'] = max(t['stopping_distance_m'] for t in trials)
    summary['time_to_stop_max_s'] = max(_number(t['time_to_stop_s'], 'time_to_stop_s', positive=True) for t in trials)
    summary['hold_drift_max_m'] = drift
    summary['total_latency_max_s'] = total_latency
    budget = {
        'schema': 'uavx.staged_stop_budget.v1', 'flight_id': flight_id,
        'sim_revision': sim_revision, 'mission_revision': mission_revision,
        'created_utc': datetime.now(timezone.utc).isoformat(),
        'raw_trials_sha256': hashlib.sha256(raw).hexdigest(),
        'raw_trials_path': raw_path.name,
        'a_min_mps2': summary['a_min_mps2'],
        'telemetry_age_max_s': max(summary['telemetry_age_max_s'], climb_age),
        'processing_delay_max_s': delay,
        'command_response_latency_max_s': response,
        'tracking_error_max_m': summary['tracking_error_max_m'],
        'position_uncertainty_max_m': max(summary['position_uncertainty_max_m'], climb_uncertainty),
        'hold_drift_max_m': drift, 'commanded_speed_mps': speed, 'label': 'PROVISIONAL',
        'summary': summary,
        'position_uncertainty_source': 'ASSUMED_CONFIG' if position_uncertainty_m is not None else 'UNSPECIFIED',
    }
    encoded = (json.dumps(budget, indent=2, sort_keys=True, allow_nan=False) + '\n').encode()
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'stop_budget.json').write_bytes(encoded)
    return budget


def main(argv=None):
    logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(levelname)s] %(message)s')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='config/brake_latency_1uav.yaml')
    parser.add_argument('--sim-mode', choices=['sitl'], required=True)
    parser.add_argument('--flight-backend', choices=['ardupilot'], required=True)
    parser.add_argument('--uavsim-manifest', required=True)
    parser.add_argument('--flight-pins', required=True)
    parser.add_argument('--log-dir', required=True)
    parser.add_argument('--vehicles', default='1', help='One numeric vehicle sysid (default: 1)')
    parser.add_argument('--trials', type=int, default=4)
    args = parser.parse_args(argv)
    if args.trials != 4 or not args.vehicles.isdigit() or int(args.vehicles) < 1:
        print('REFUSED before arming: exactly four departure trials and one vehicle sysid are required.', file=sys.stderr)
        return 2
    return _run_measurement(args)


def _run_measurement(args):
    """Validate pinned SITL inputs and run the supervised flight."""
    try:
        from uavx.config import load_mission_config
        from uavx.safety.flight_pins import flight_pin_problems, ground_truth_guard
        pins = json.loads(Path(args.flight_pins).read_text())
        if (Path(pins['manifest']).resolve() != Path(args.uavsim_manifest).resolve()
                or Path(pins['config']).resolve() != Path(args.config).resolve()):
            raise ValueError('flight pins do not cover the selected manifest and config')
        problems = flight_pin_problems(args.flight_pins)
        if problems:
            raise ValueError('; '.join(problems))
        import yaml
        settings = yaml.safe_load(Path(args.config).read_text())['brake_measurement']
        for key in ('position_uncertainty_m', 'ekf_ratio_max', 'telemetry_max_age_s'):
            settings[key] = _number(settings[key], key, positive=True)
        config = load_mission_config(args.config)
        orchestrator = MeasurementOrchestrator(
            config=config, sim_mode=args.sim_mode, custom_log_dir=args.log_dir,
            flight_backend=args.flight_backend, uavsim_manifest=args.uavsim_manifest,
            uavsim_vehicles=[args.vehicles], flight_pins=args.flight_pins,
            measurement_sysid=int(args.vehicles), measurement_settings=settings)
        # C1: single-aircraft measurements use the existing guarded return.
    except Exception as exc:
        print(f'REFUSED before arming: {exc}', file=sys.stderr)
        return 2
    try:
        sys.addaudithook(ground_truth_guard)
        directory = Path(args.log_dir)
        if any((directory / name).exists() for name in ('raw_trials.json', 'raw_trials.sha256', 'stop_budget.json', 'invalid_trials.json')):
            print('REFUSED before arming: measurement output already exists', file=sys.stderr)
            return 2
        return asyncio.run(execute_measurement(orchestrator, args.log_dir, pins))
    except Exception as exc:
        print(f'Measurement software failed: {exc}', file=sys.stderr)
        return 5


async def execute_measurement(orchestrator, output_dir, pins):
    """Run the existing lifecycle and emit a budget only after confirmed recovery."""
    await orchestrator.run()
    reason = orchestrator._termination_reason
    if reason in {'FLEET_PREFLIGHT_FAILED', 'FLEET_NOT_VERIFIED', 'FLIGHT_BACKEND_CONNECT_FAILED'}:
        return 2
    incomplete = (reason != 'SHORT_HOP_COMPLETE' or orchestrator.measurement_degraded
                  or orchestrator.measurement_climb is None or orchestrator.measurement_trials is None)
    records = getattr(orchestrator, 'measurement_records', [])
    climb_record = getattr(orchestrator, 'measurement_climb_record', {})
    if incomplete and (records or climb_record):
        directory = Path(output_dir)
        directory.mkdir(parents=True, exist_ok=True)
        # Non-finite telemetry is invalid evidence; JSON represents it as null.
        def finite_json(value):
            if isinstance(value, float) and not math.isfinite(value):
                return None
            if isinstance(value, dict):
                return {k: finite_json(v) for k, v in value.items()}
            if isinstance(value, (list, tuple)):
                return [finite_json(v) for v in value]
            return value
        evidence = finite_json({'climb_abort': climb_record, 'trials': records})
        raw = (json.dumps(evidence, indent=2, sort_keys=True, allow_nan=False) + '\n').encode()
        digest = hashlib.sha256(raw).hexdigest()
        (directory / 'raw_trials.json').write_bytes(raw)
        (directory / 'raw_trials.sha256').write_text(digest + '  raw_trials.json\n')
        (directory / 'invalid_trials.json').write_text(json.dumps({
            'status': 'INVALID', 'reason': str(getattr(orchestrator, 'measurement_error', reason)),
            'raw_trials_sha256': digest, **evidence}, indent=2, allow_nan=False) + '\n')
    if orchestrator.safety_timeline.get('recovery_status') != 'CONFIRMED_LANDED_DISARMED':
        if not incomplete:
            directory = Path(output_dir)
            directory.mkdir(parents=True, exist_ok=True)
            raw = (json.dumps({'trials': orchestrator.measurement_trials,
                               'climb_abort': orchestrator.measurement_climb},
                              indent=2, sort_keys=True, allow_nan=False) + '\n').encode()
            (directory / 'raw_trials.json').write_bytes(raw)
            (directory / 'raw_trials.sha256').write_text(
                hashlib.sha256(raw).hexdigest() + '  raw_trials.json\n')
        return 3
    if reason == 'MISSION_FAULT':
        return 5
    if incomplete:
        return 4
    session = orchestrator.measurement_session
    write_measurement(output_dir, orchestrator.measurement_trials, climb_abort=orchestrator.measurement_climb,
        flight_id=str(uuid.uuid4()), sim_revision=pins['processes']['webots-bin'],
        mission_revision=pins['mission_commit'], commanded_speed_mps=session.drone.speed_command_mps,
        position_uncertainty_m=orchestrator.measurement_settings['position_uncertainty_m'])
    return 0


if __name__ == '__main__':
    sys.exit(main())
