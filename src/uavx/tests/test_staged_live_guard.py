"""PROVISIONAL — pending organizer written confirmation; offline traffic checks."""
from types import SimpleNamespace as NS

import pytest

from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.swarm_orchestrator import SwarmOrchestrator


def setup_guard():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True)
    orch.config = NS(safety=NS(min_separation_m=20.0))
    orch.drones = {}
    for name, x, vel in [('a', 0, 1), ('b', 30, -1)]:
        st = NS(armed=True, local_x_m=x, local_y_m=0, relative_altitude_m=20,
                velocity_ned=(0, vel, 0), gps_fix_type='FIX_3')
        orch.drones[name] = NS(state=st, iface=NS(failsafe_log=[]), rx_age_s=lambda kind: 0.1)
    return orch


def test_prediction_stops_before_current_separation_breaches():
    orch = setup_guard()
    assert 'predicted separation' in orch._staged_live_guard()


@pytest.mark.parametrize('kind', ['position', 'gps', 'heartbeat'])
def test_stale_telemetry_blocks_staged_progress(kind):
    orch = setup_guard()
    orch.drones['a'].rx_age_s = lambda k: 100 if k == kind else 0
    assert f'stale {kind}' in orch._staged_live_guard()


def test_degraded_gps_and_ekf_warning_block_staged_progress():
    orch = setup_guard()
    orch.drones['a'].state.gps_fix_type = 'FIX_2'
    assert 'GPS fix' in orch._staged_live_guard()
    orch.drones['a'].state.gps_fix_type = 'FIX_3'
    orch.drones['a'].iface.failsafe_log = [{'text': 'EKF variance'}]
    assert 'EKF variance' in orch._staged_live_guard()


def test_staged_preflight_runs_real_budget_check_and_rejects_bad_geometry(monkeypatch):
    import uavx.swarm_orchestrator as module
    from uavx.flight.fleet_safety import VehicleIdentity
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_identities = [VehicleIdentity('a', 1, (0, 0)), VehicleIdentity('b', 2, (0, 6))]
    orch.parked_identities = []
    orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True,
        holding_points={'1': (40, 0), '2': (40, 0)})
    orch.altitude_plan = NS(altitudes={'a': 20, 'b': 20})
    orch._active_vehicle_ids = lambda: ['a', 'b']
    orch.drones = {'a': NS(state=NS()), 'b': NS(state=NS())}
    orch.config = NS(safety=NS(min_separation_m=20, geofence=NS(min_x_m=-100, max_x_m=100,
                     min_y_m=-100, max_y_m=100), battery=NS(uav_max_flight_time_s=1200.0)), fleet=[])
    orch.config.safety.max_flight_speed_mps = 5.0
    orch.config.flight_backend = NS(speed_command_margin_mps=0.2)
    orch._altitude_ceiling = lambda cfg: 40
    orch.perception_config = NS(camera_pipeline_enabled=False)
    orch.fleet_connection_verified = True
    orch.safety_timeline = {}
    monkeypatch.setattr(module, 'plan_launch', lambda *args, **kwargs: NS(waves=[], problems=[]))
    monkeypatch.setattr(module, 'fleet_preflight', lambda **kwargs: [])
    failures = orch._run_fleet_preflight()
    assert 'STAGED_RECOVERY_NOT_IMPLEMENTED' not in failures
    # Both configured holding points coincide, so geometry is rejected before any destination is usable:
    # the real budget check (replacing the old STAGED_BUDGET_NOT_IMPLEMENTED stub) has nothing to charge.
    assert orch.safety_timeline['departure_budget'] == {}
    orch.config.planner = NS(enforce_plan_budget=False)
    bypassed = orch._run_fleet_preflight()
    assert any('hold:' in problem for problem in bypassed)
    assert any('hold:' in problem for problem in failures)
    assert orch.launch_waves == [['a'], ['b']]


def test_armed_on_ground_counts_and_disarmed_parked_does_not():
    orch = setup_guard()
    orch.drones['a'].state.relative_altitude_m = 0
    orch.drones['b'].state.relative_altitude_m = 0
    assert 'predicted separation' in orch._staged_live_guard()
    orch.drones['b'].state.armed = False
    assert orch._staged_live_guard() is None


def test_settling_guard_preserves_live_clearance_and_telemetry():
    orch = setup_guard()
    assert 'predicted separation' in orch._staged_live_guard()
    assert orch._staged_live_guard(settling=True) is None
    orch.drones['b'].state.local_x_m = 21
    assert 'predicted separation' in orch._staged_live_guard(settling=True)
    orch.drones['b'].state.local_x_m = 30
    orch.drones['b'].rx_age_s = lambda kind: 100
    assert 'stale' in orch._staged_live_guard(settling=True)


def test_search_stop_sends_all_holds_before_prediction_rechecked():
    import asyncio
    orch = setup_guard()
    orch.fanin_plan = NS(order=('a', 'b'))
    orch.fleet_identities = [NS(name='a'), NS(name='b')]
    orch.parked_identities = []
    orch._hop_emergency_landing = set()
    orch.safety_timeline = {}
    orch.fleet_safety_cfg.recovery_timeout_wall_s = 0
    commands = []
    async def dispatch(name, command, owner):
        commands.append((name, command))
        return True
    orch._dispatch = dispatch
    async def run():
        task = asyncio.create_task(orch._recover_fanout_search(['a', 'b']))
        await asyncio.sleep(.01)
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
    orch.fleet_identities = [NS(name='a', sysid=1, pad=(0, 0)), NS(name='b', sysid=2, pad=(30, 0))]
    orch.staged_holding_points = {'a': (0, 0), 'b': (30, 0)}
    orch._tick_s = lambda: .01
    orch.recovery_watch = NS(progress=lambda *args: None)
    orch._commandable = lambda n: (True, '')
    asyncio.run(run())
    assert commands[:2] == [('a', 'hold'), ('b', 'hold')]


def test_smoke05_prediction_warns_and_search_continues(caplog):
    orch = setup_guard()
    orch.sim_mode = 'sitl'
    orch._mission_phase = 'SEARCH'
    orch.drones['b'].state.local_x_m = 48.9
    orch.drones['a'].state.velocity_ned = (0, 5.438, 0)
    orch.drones['b'].state.velocity_ned = (0, 0, 0)
    orch.telemetry_map = {name: drone.state for name, drone in orch.drones.items()}
    orch.safety = NS(check_swarm_separation=lambda *args, **kwargs: [])
    stops = []
    orch._request_stop = lambda *args: stops.append(args)
    orch._separation_tick(1.0)
    assert 'predicted separation 21.71 m' in caplog.text
    assert not stops
    assert orch._mission_phase == 'SEARCH'


def test_measured_separation_breach_still_requests_recovery():
    orch = setup_guard()
    orch.sim_mode = 'sitl'
    orch.fleet_safety_cfg.enforce_min_separation = True
    orch.drones['b'].state.local_x_m = 19
    orch.telemetry_map = {name: drone.state for name, drone in orch.drones.items()}
    from uavx.safety.safety_monitor import SafetyMonitor
    for name, state in orch.telemetry_map.items():
        state.uav_id = name
    orch.safety = SafetyMonitor()
    orch.vehicle_outcomes = {}
    orch._mission_phase = 'SEARCH'
    orch._hop_events_seen = set()
    orch.safety_timeline = {'safety_events': []}
    orch._guidance_suspended = set()
    orch._hop_recovery_required = {}
    stops = []
    orch._request_stop = lambda *args: stops.append(args)
    orch._separation_tick(1.0)
    assert orch.safety.min_separation_recorded_m == 19
    assert {stop[1].split(':', 1)[0] for stop in stops if stop[0] == 'SAFETY_RECOVERY_REQUIRED'} == {'a', 'b'}
    assert all(stop[0] in {'SAFETY_RECOVERY_REQUIRED', 'STAGED_SEPARATION_UNVERIFIED'} for stop in stops)
