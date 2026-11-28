"""PROVISIONAL — pending organizer written confirmation."""
import hashlib
import json

from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.flight.staged_measurement import validate_measurement


def test_measurement_evidence_and_conservative_bounds(tmp_path):
    raw = tmp_path / 'trials.json'
    raw.write_text('raw data')
    data = dict(schema='uavx.staged_stop_budget.v1', label='PROVISIONAL', flight_id='f',
                sim_revision='s', mission_revision='m', created_utc='2026-01-01T00:00:00Z',
                raw_trials_sha256=hashlib.sha256(raw.read_bytes()).hexdigest(), raw_trials_path=raw.name,
                a_min_mps2=1.5, telemetry_age_max_s=0.5, processing_delay_max_s=0.5,
                command_response_latency_max_s=0.5, tracking_error_max_m=1.5,
                position_uncertainty_max_m=1.5, position_uncertainty_source='ASSUMED_CONFIG', hold_drift_max_m=1, commanded_speed_mps=4.8)
    evidence = tmp_path / 'evidence.json'
    evidence.write_text(json.dumps(data))
    cfg = FleetSafetyConfig(sourced_from=str(evidence), a_min_mps2=1.5, telemetry_age_max_s=.5,
                            processing_delay_s=.5, command_response_latency_s=.5,
                            tracking_error_m=1.5, position_uncertainty_m=1.5, hold_drift_m=1)
    assert not validate_measurement(cfg, 4.8)
    cfg.a_min_mps2 = 1.6
    assert validate_measurement(cfg, 4.8)
    cfg.a_min_mps2 = 1.5
    raw.write_text('changed')
    assert validate_measurement(cfg, 4.8)
    raw.unlink()
    assert validate_measurement(cfg, 4.8)


def test_invalid_measurement_prevents_dispatch_and_sets_preflight_failure(tmp_path):
    import asyncio
    from types import SimpleNamespace as NS
    from uavx.swarm_orchestrator import SwarmOrchestrator

    cfg = FleetSafetyConfig(staged_departure=True, sourced_from=str(tmp_path / 'missing.json'))
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = cfg
    commands = []
    async def dispatch(*args):
        commands.append(args)
        return True
    orch._dispatch = dispatch
    for invalid in ('missing', 'bad_sha', 'optimistic'):
        raw = tmp_path / 'raw'
        raw.write_text('trial')
        data = dict(schema='uavx.staged_stop_budget.v1', label='PROVISIONAL', flight_id='f',
                    sim_revision='s', mission_revision='m', created_utc='2026-01-01T00:00:00Z',
                    raw_trials_sha256=hashlib.sha256(raw.read_bytes()).hexdigest(), raw_trials_path=raw.name,
                    a_min_mps2=1.5, telemetry_age_max_s=.5, processing_delay_max_s=.5,
                    command_response_latency_max_s=.5, tracking_error_max_m=1.5,
                    position_uncertainty_max_m=1.5, position_uncertainty_source='ASSUMED_CONFIG', hold_drift_max_m=1, commanded_speed_mps=4.8)
        cfg.a_min_mps2 = 1.6 if invalid == 'optimistic' else 1.5
        cfg.telemetry_age_max_s = cfg.processing_delay_s = cfg.command_response_latency_s = .5
        cfg.tracking_error_m = cfg.position_uncertainty_m = 1.5
        cfg.hold_drift_m = 1
        if invalid != 'missing':
            if invalid == 'bad_sha':
                data['raw_trials_sha256'] = '0' * 64
            path = tmp_path / 'evidence.json'
            path.write_text(json.dumps(data))
            cfg.sourced_from = str(path)
        else:
            cfg.sourced_from = str(tmp_path / 'missing.json')
        orch._run_fleet_preflight = lambda: validate_measurement(cfg, 4.8)
        asyncio.run(orch._takeoff_fleet_multi())
        assert orch._termination_reason == 'FLEET_PREFLIGHT_FAILED'
        assert not commands


def test_stale_climb_trial_is_invalid_and_latches_remaining_trials():
    import asyncio
    from types import SimpleNamespace as NS
    from uavx.flight.staged_measurement import measure_climb_abort

    async def run():
        sample = NS(ok=False)
        seq = NS(fleet=[NS(name='u')], _valid=lambda s: bool(s and s.ok))
        calls = []
        async def interrupt(*args):
            calls.append(args)
            return 'INTERRUPTED_HELD'
        orch = NS(staged_departure=seq, drones={'u': NS(state=NS(relative_altitude_m=10))},
                  _staged_snapshot=lambda fleet: {'u': sample}, _interrupt_climb=interrupt)
        assert (await measure_climb_abort(orch, 'u', None))['outcome'] == 'INVALID'
        sample.ok = True
        assert (await measure_climb_abort(orch, 'u', None))['outcome'] == 'INVALID'
        assert calls == []
    asyncio.run(run())


def test_climb_abort_does_not_hold_if_health_degrades_during_drain():
    import asyncio
    from types import SimpleNamespace as NS
    from uavx.swarm_orchestrator import SwarmOrchestrator

    async def run():
        orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
        seq = NS(fleet=[NS(name='u')], degraded=False, _valid=lambda s: bool(s and s.ok))
        orch.staged_departure = seq
        orch._staged_executor_active = True
        orch.drones = {'u': NS(state=NS(relative_altitude_m=10, armed=True))}
        orch.climb_status = {'u': 'CLIMBING'}
        orch.safety_timeline = {}
        orch._commandable = lambda name: (True, '')
        orch._staged_snapshot = lambda fleet: {'u': NS(ok=False)}
        calls = []
        async def drain(*args):
            return 'ABORTED_COOPERATIVELY'
        async def dispatch(*args):
            calls.append(args)
            return True
        orch._stop_climb_task, orch._dispatch = drain, dispatch
        outcome = await orch._interrupt_climb('u', None, 'STOP_BUDGET_TRIAL', '', True)
        assert outcome == 'INTERRUPTED_NO_COMMAND'
        assert seq.degraded and not calls
    asyncio.run(run())
