"""PROVISIONAL — pending organizer written confirmation: stopping evidence checks."""
import hashlib
import json
import math
import time
from pathlib import Path


async def measure_climb_abort(orchestrator, vehicle, climb_task):
    """Time the production cooperative climb interruption through gated hold.

    PROVISIONAL — pending organizer written confirmation. The caller must
    arrange an authorized trial near 10 m and retain the returned raw record.
    This helper does not arm, start a trial, or fabricate stopping evidence.
    """
    seq = getattr(orchestrator, 'staged_departure', None)
    def healthy():
        if (seq is None or getattr(seq, 'degraded', False)
                or getattr(orchestrator, '_staged_measurement_invalid', False)):
            return False
        snapshot = orchestrator._staged_snapshot(seq.fleet)
        return all(seq._valid(snapshot.get(v.name)) for v in seq.fleet)
    if not healthy():
        orchestrator._staged_measurement_invalid = True
        return {'trial': 'climb_abort', 'outcome': 'INVALID', 'reason': 'stale or degraded telemetry'}
    altitude = float(orchestrator.drones[vehicle].state.relative_altitude_m)
    if not math.isfinite(altitude) or not 8 <= altitude <= 12:
        raise ValueError('climb abort trial must start near 10 m')
    start = time.monotonic()
    outcome = await orchestrator._interrupt_climb(vehicle, climb_task, 'STOP_BUDGET_TRIAL',
                                                   'measured climb abort', True)
    duration = time.monotonic() - start
    if not healthy():
        orchestrator._staged_measurement_invalid = True
        return {'trial': 'climb_abort', 'outcome': 'INVALID', 'reason': 'stale or degraded telemetry'}
    if outcome != 'INTERRUPTED_HELD' or not math.isfinite(duration) or duration <= 0:
        raise RuntimeError(f'climb abort did not complete through hold: {outcome}')
    return {'trial': 'climb_abort', 'start_altitude_m': altitude,
            'command_response_latency_s': duration, 'outcome': outcome}


def validate_measurement(cfg, commanded_speed):
    """Return problems; measurements are bounds, never nominal autopilot parameters."""
    try:
        path = Path(cfg.sourced_from)
        data = json.loads(path.read_text())
        if data.get('schema') != 'uavx.staged_stop_budget.v1' or data.get('label') != 'PROVISIONAL':
            raise ValueError('invalid schema or label')
        if data.get('position_uncertainty_source') != 'ASSUMED_CONFIG' or data.get('position_uncertainty_max_m') != 1.5:
            raise ValueError('position uncertainty must be the provisional 1.5 m assumed config bound')
        for key in ('flight_id', 'sim_revision', 'mission_revision', 'created_utc', 'raw_trials_sha256', 'raw_trials_path'):
            if not isinstance(data.get(key), str) or not data[key].strip():
                raise ValueError(f'missing {key}')
        numeric = ('a_min_mps2', 'telemetry_age_max_s', 'processing_delay_max_s',
                   'command_response_latency_max_s', 'tracking_error_max_m',
                   'position_uncertainty_max_m', 'hold_drift_max_m', 'commanded_speed_mps')
        for key in numeric:
            value = data.get(key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'invalid {key}')
        raw = Path(data['raw_trials_path'])
        if not raw.is_absolute():
            raw = path.parent / raw
        if hashlib.sha256(raw.read_bytes()).hexdigest() != data['raw_trials_sha256'].lower():
            raise ValueError('raw trials sha256 mismatch')
        bounds = (('telemetry_age_max_s', 'telemetry_age_max_s'),
                  ('processing_delay_s', 'processing_delay_max_s'),
                  ('command_response_latency_s', 'command_response_latency_max_s'),
                  ('tracking_error_m', 'tracking_error_max_m'),
                  ('position_uncertainty_m', 'position_uncertainty_max_m'),
                  ('hold_drift_m', 'hold_drift_max_m'))
        if not math.isfinite(commanded_speed) or commanded_speed <= 0 or commanded_speed > data['commanded_speed_mps']:
            raise ValueError('commanded speed exceeds measurement')
        if cfg.a_min_mps2 is None or not 0 < cfg.a_min_mps2 <= data['a_min_mps2']:
            raise ValueError('a_min exceeds measurement or is missing')
        for configured, measured in bounds:
            value = getattr(cfg, configured, None)
            if value is None or not math.isfinite(value) or value < data[measured]:
                raise ValueError(f'{configured} below measurement or missing')
        return []
    except (OSError, ValueError, TypeError, AttributeError, json.JSONDecodeError) as exc:
        return [f'staged stopping measurement invalid: {exc}']
