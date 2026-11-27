"""PROVISIONAL — pending organizer written confirmation; no network I/O."""
import asyncio
from types import SimpleNamespace as NS

import pytest
from uavx.coordinates import gps_to_local_xy
from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.flight.staged_geometry import generate_staged_holding, validate_staged_geometry
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_staged_geometry import real_fleet


def test_real_manifest_parametric_conservative_geometry():
    fleet = real_fleet()
    layers = {v.name: 20 for v in fleet}
    fence = NS(max_x_m=270, min_y_m=-270, max_y_m=270)
    # v*T + v²/(2a) + uncertainty + tracking, plus holder drift.
    margin = 4.8 * 1.5 + 4.8**2 / (2 * 1.5) + 1.5 + 1.5 + 1 + 1.5 + 1.5
    holding = generate_staged_holding(fleet, layers, fence, 20, 1, margin)
    checked = validate_staged_geometry(fleet, layers, holding, 20, 1, stopping_margin_m=margin)
    assert not checked.problems
    assert checked.required_m == 22 + margin


def test_ten_combined_takeoffs_and_holds_are_serial():
    fleet = real_fleet()
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_identities = fleet
    orch._active_vehicle_ids = lambda: [v.name for v in fleet]
    cfg = orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True, a_min_mps2=1.5,
        processing_delay_s=.5, command_response_latency_s=.5, telemetry_age_max_s=.5,
        position_uncertainty_m=1.5, tracking_error_m=1.5, hold_drift_m=1)
    layers = {v.name: 20 for v in fleet}
    orch.altitude_plan = NS(altitudes=layers, lock=lambda n: None, altitude=lambda n: layers[n])
    orch.config = NS(safety=NS(min_separation_m=20, max_flight_speed_mps=5),
                     flight_backend=NS(speed_command_margin_mps=.2))
    fence = NS(max_x_m=270, min_y_m=-270, max_y_m=270)
    orch.staged_holding_points = generate_staged_holding(fleet, layers, fence, 20, 1, 21.88)
    orch.drones = {}
    for v in fleet:
        state = NS(local_x_m=v.pad[0], local_y_m=v.pad[1], relative_altitude_m=0,
                   velocity_ned=(0, 0, 0), armed=False, gps_fix_type='FIX_3', gps_num_satellites=8)
        orch.drones[v.name] = NS(state=state, iface=NS(ekf_flags=19, ekf_pos_horiz_variance=.1),
                                 rx_age_s=lambda kind: .1)
    orch.safety_timeline = {}
    orch.climb_status = {}
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: 0
    commands = []
    async def tick(tasks):
        await asyncio.sleep(0)
    async def dispatch(name, operation, owner, *args):
        commands.append((name, operation))
        state = orch.drones[name].state
        if operation == 'takeoff':
            state.armed = True
            state.relative_altitude_m = args[0]
        elif operation == 'goto_location':
            state.local_x_m, state.local_y_m = gps_to_local_xy(args[0], args[1])
        return True
    orch._takeoff_safety_tick = tick
    orch._dispatch = dispatch
    asyncio.run(orch._takeoff_staged())
    assert commands == [(v.name, op) for v in sorted(fleet, key=lambda x: x.sysid)
                        for op in ('takeoff', 'goto_location', 'goto_location')]
    assert all(state.value == 'HOLDING' for state in orch.staged_departure.states.values())


def test_fresh_breach_uses_cooperative_abort_then_gated_backend_hold():
    from uavx.flight.command_delivery import CommandLedger
    from uavx.flight.fleet_safety import VehicleIdentity
    from uavx.flight.staged_departure import Sample, StagedDepartureSequencer, State, StoppingBudget
    from uavx.flight.staged_measurement import measure_climb_abort

    async def exercise():
        orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
        identity = VehicleIdentity('mover', 1, (0, 0))
        holder = VehicleIdentity('holder', 2, (0, 100))
        seq = StagedDepartureSequencer([identity, holder], {'mover': 20, 'holder': 20},
              {'mover': (50, 0), 'holder': (50, 100)}, 20, 1,
              StoppingBudget(1.5, .5, .5, 1.5, 1.5), 4.8, max_age_s=.5, hold_drift_m=1)
        seq.states['mover'] = State.CLIMBING
        seq.states['holder'] = State.HOLDING
        snapshot = {'mover': Sample((30, 100, 10), (2, 0, 0), .1, True, True, True),
                    'holder': Sample((50, 100, 20), (0, 0, 0), .1, True, True, True)}
        assert seq.next_action(snapshot).command == 'HOLD'
        events = []
        stopped = asyncio.Event()
        async def climb():
            await stopped.wait()
            events.append('drained')
            return False
        async def hold():
            events.append('backend.hold')
            return True
        iface = NS(_target_system=1, _target_component=1, request_abort=lambda: stopped.set())
        drone = NS(iface=iface, state=NS(relative_altitude_m=10, armed=True), hold=hold,
                   rx_age_s=lambda kind: .1)
        orch.drones = {'mover': drone}
        orch.fleet_identities = [identity]
        orch.altitude_plan = NS()
        orch.command_ledger = CommandLedger()
        orch.climb_status = {'mover': 'CLIMBING'}
        orch.safety_timeline = {}
        orch.staged_departure = seq
        orch._staged_snapshot = lambda fleet: snapshot
        task = asyncio.create_task(climb())
        await asyncio.sleep(0)
        trial = await measure_climb_abort(orch, 'mover', task)
        assert trial['outcome'] == 'INTERRUPTED_HELD'
        assert events == ['drained', 'backend.hold']
    asyncio.run(exercise())


def test_executor_predicted_breach_aborts_active_takeoff_via_hold():
    fleet = real_fleet()[:2]
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_identities = fleet
    orch._active_vehicle_ids = lambda: [v.name for v in fleet]
    orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True, a_min_mps2=1.5,
        processing_delay_s=.5, command_response_latency_s=.5, telemetry_age_max_s=.5,
        position_uncertainty_m=1.5, tracking_error_m=1.5, hold_drift_m=1)
    layers = {v.name: 20 for v in fleet}
    orch.altitude_plan = NS(altitudes=layers, lock=lambda n: None, altitude=lambda n: layers[n])
    orch.config = NS(safety=NS(min_separation_m=20, max_flight_speed_mps=5),
                     flight_backend=NS(speed_command_margin_mps=.2))
    orch.staged_holding_points = generate_staged_holding(fleet, layers,
        NS(max_x_m=270, min_y_m=-270, max_y_m=270), 20, 1, 21.88)
    orch.drones = {}
    events = []
    stopped = asyncio.Event()
    for v in fleet:
        state = NS(local_x_m=v.pad[0], local_y_m=v.pad[1], relative_altitude_m=0,
                   velocity_ned=(0, 0, 0), armed=False, gps_fix_type='FIX_3', gps_num_satellites=8)
        orch.drones[v.name] = NS(state=state,
            iface=NS(ekf_flags=19, ekf_pos_horiz_variance=.1, request_abort=lambda: stopped.set()),
            rx_age_s=lambda kind: .1)
    orch.safety_timeline, orch.climb_status = {}, {}
    orch._stop_request = None
    orch._progress_stopped = lambda: orch._stop_request is not None
    orch._tick_s = lambda: .001
    orch._commandable = lambda name: (True, '')
    orch._request_stop = lambda reason, detail='': setattr(orch, '_stop_request', reason)
    async def tick(tasks):
        await asyncio.sleep(0)
    async def dispatch(name, operation, owner, *args):
        events.append((name, operation))
        state = orch.drones[name].state
        if operation == 'takeoff':
            state.armed = True
            if name == fleet[1].name:
                x, y = orch.staged_holding_points[fleet[0].name]
                state.local_x_m, state.local_y_m, state.relative_altitude_m = x - 20, y, 10
                state.velocity_ned = (0, 2, 0)
                await stopped.wait()
                events.append((name, 'drained'))
                return False
            state.relative_altitude_m = args[0]
        elif operation == 'goto_location':
            state.local_x_m, state.local_y_m = gps_to_local_xy(args[0], args[1])
        return True
    orch._takeoff_safety_tick, orch._dispatch = tick, dispatch
    asyncio.run(orch._takeoff_staged())
    assert orch._stop_request == 'STAGED_ABORT_HOLD'
    assert events[-2:] == [(fleet[1].name, 'drained'), (fleet[1].name, 'hold')]


def test_snapshot_requires_fresh_position_velocity_gps_and_ekf():
    from uavx.flight.fleet_safety import VehicleIdentity
    from uavx.flight.staged_departure import StagedDepartureSequencer, StoppingBudget
    v = VehicleIdentity('a', 1, (0, 0))
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    state = NS(local_x_m=0, local_y_m=0, relative_altitude_m=0, velocity_ned=(0, 0, 0),
               armed=False, gps_fix_type='FIX_3', gps_num_satellites=8)
    iface = NS(ekf_flags=19, ekf_pos_horiz_variance=.1)
    ages = {kind: .1 for kind in ('position', 'velocity', 'gps', 'ekf', 'heartbeat')}
    orch.drones = {'a': NS(state=state, iface=iface, rx_age_s=lambda kind: ages[kind])}
    seq = StagedDepartureSequencer([v], {'a': 20}, {'a': (50, 0)}, 20, 1,
                                   StoppingBudget(1.5, .5, .5, 1.5, 1.5), 4.8, max_age_s=.5)
    assert seq._valid(orch._staged_snapshot([v])['a'])
    for kind in ages:
        ages[kind] = None
        assert not seq._valid(orch._staged_snapshot([v])['a'])
        ages[kind] = .1
    iface.ekf_flags = None
    assert not seq._valid(orch._staged_snapshot([v])['a'])
    iface.ekf_flags = 19
    iface.ekf_pos_horiz_variance = 1.1
    assert not seq._valid(orch._staged_snapshot([v])['a'])
    iface.ekf_pos_horiz_variance = .1
    state.gps_num_satellites = 5
    assert not seq._valid(orch._staged_snapshot([v])['a'])
    state.gps_num_satellites = 255
    assert not seq._valid(orch._staged_snapshot([v])['a'])
    state.gps_num_satellites = 8
    state.gps_fix_type = 'FIX_2'
    assert not seq._valid(orch._staged_snapshot([v])['a'])


@pytest.mark.parametrize('fault', ['stale', 'ekf', 'gps', 'drift'])
def test_degraded_holder_stops_releases_without_blind_hold(fault):
    fleet = real_fleet()[:3]
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_identities = fleet
    orch._active_vehicle_ids = lambda: [v.name for v in fleet]
    orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True, a_min_mps2=1.5,
        processing_delay_s=.5, command_response_latency_s=.5, telemetry_age_max_s=.5,
        position_uncertainty_m=1.5, tracking_error_m=1.5, hold_drift_m=1)
    layers = {v.name: 20 for v in fleet}
    orch.altitude_plan = NS(altitudes=layers, lock=lambda n: None, altitude=lambda n: layers[n])
    orch.config = NS(safety=NS(min_separation_m=20, max_flight_speed_mps=5),
                     flight_backend=NS(speed_command_margin_mps=.2))
    orch.staged_holding_points = generate_staged_holding(fleet, layers,
        NS(max_x_m=270, min_y_m=-270, max_y_m=270), 20, 1, 21.88)
    orch.drones = {}
    ages = {v.name: .1 for v in fleet}
    events = []
    for v in fleet:
        state = NS(local_x_m=v.pad[0], local_y_m=v.pad[1], relative_altitude_m=0,
                   velocity_ned=(0, 0, 0), armed=False, gps_fix_type='FIX_3', gps_num_satellites=8)
        orch.drones[v.name] = NS(state=state, iface=NS(ekf_flags=19, ekf_pos_horiz_variance=.1),
                                 rx_age_s=lambda kind, n=v.name: ages[n])
    orch.safety_timeline, orch.climb_status, orch._stop_request = {}, {}, None
    orch._progress_stopped = lambda: orch._stop_request is not None
    orch._tick_s = lambda: .001
    orch._request_stop = lambda reason, detail='': setattr(orch, '_stop_request', reason)
    async def tick(tasks):
        await asyncio.sleep(0)
    async def dispatch(name, operation, owner, *args):
        events.append((name, operation))
        state = orch.drones[name].state
        if operation == 'takeoff':
            state.armed = True
            if name == fleet[1].name:
                state.relative_altitude_m = 10
                held = orch.drones[fleet[0].name]
                if fault == 'stale':
                    ages[fleet[0].name] = 2
                elif fault == 'ekf':
                    held.iface.ekf_flags = 0
                elif fault == 'gps':
                    held.state.gps_fix_type = 'FIX_2'
                else:
                    held.state.local_x_m += 2
                await asyncio.sleep(.02)
            state.relative_altitude_m = args[0]
        elif operation == 'goto_location':
            state.local_x_m, state.local_y_m = gps_to_local_xy(args[0], args[1])
        return True
    orch._takeoff_safety_tick, orch._dispatch = tick, dispatch
    asyncio.run(orch._takeoff_staged())
    assert orch._stop_request == 'STAGED_DEGRADED'
    assert orch.staged_departure.degraded
    assert (fleet[2].name, 'takeoff') not in events
    assert all(op != 'hold' for _, op in events)
    assert orch.drones[fleet[1].name].state.relative_altitude_m == 20
