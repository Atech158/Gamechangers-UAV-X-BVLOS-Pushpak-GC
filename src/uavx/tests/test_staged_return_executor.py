"""PROVISIONAL — pending organizer written confirmation. Offline fake backends only."""
import asyncio
from types import SimpleNamespace as NS

from uavx.coordinates import gps_to_local_xy
from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.flight.staged_geometry import generate_staged_holding
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_staged_geometry import real_fleet


def fixture():
    fleet = real_fleet()
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_identities = fleet
    orch.parked_identities = []
    orch._active_vehicle_ids = lambda: [v.name for v in fleet]
    orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True, a_min_mps2=1.5,
        processing_delay_s=.5, command_response_latency_s=.5, telemetry_age_max_s=.5,
        position_uncertainty_m=1.5, tracking_error_m=1.5, hold_drift_m=1)
    layers = {v.name: 20 for v in fleet}
    orch.altitude_plan = NS(altitudes=layers, lock=lambda n: None, altitude=lambda n: layers[n])
    orch.config = NS(safety=NS(min_separation_m=20, max_flight_speed_mps=5,
        geofence=NS(min_x_m=-500, max_x_m=500, min_y_m=-500, max_y_m=500, min_alt_m=0, max_alt_m=100)),
        flight_backend=NS(speed_command_margin_mps=.2, max_altitude_m=100))
    orch.staged_holding_points = generate_staged_holding(fleet, layers,
        NS(max_x_m=270, min_y_m=-270, max_y_m=270), 20, 1, 21.88)
    orch.drones = {}
    for v in fleet:
        state = NS(local_x_m=v.pad[0], local_y_m=v.pad[1], relative_altitude_m=0,
            velocity_ned=(0, 0, 0), armed=False, gps_fix_type='FIX_3', gps_num_satellites=8,
            flight_mode='GUIDED')
        orch.drones[v.name] = NS(state=state,
            iface=NS(ekf_flags=19, ekf_pos_horiz_variance=.1, landed_state_raw=1),
            rx_age_s=lambda kind: .1)
    orch.safety_timeline, orch.climb_status = {}, {}
    orch._stop_request = None
    orch._hop_emergency_landing = {}
    orch._progress_stopped = lambda: orch._stop_request is not None
    orch._tick_s = lambda: .0001
    orch._commandable = lambda name: (True, '')
    orch._battery_assessments = lambda vehicles: None
    orch._positions_fresh = lambda vehicles: {n: True for n in vehicles}
    orch.recovery_watch = NS(progress=lambda x: None)
    async def tick(tasks):
        await asyncio.sleep(0)
    orch._takeoff_safety_tick = tick
    return orch, fleet


def test_full_ten_vehicle_cycle_and_disarm_gate():
    async def run():
        orch, fleet = fixture()
        commands = []
        landed = asyncio.Event()
        disarm = asyncio.Event()
        first = sorted(fleet, key=lambda v: v.sysid)[-1].name
        async def dispatch(name, op, owner, *args):
            commands.append((name, op))
            d = orch.drones[name]
            st = d.state
            if op == 'takeoff':
                st.armed, st.relative_altitude_m = True, args[0]
                d.iface.landed_state_raw = 2
            elif op == 'goto_location':
                st.local_x_m, st.local_y_m = gps_to_local_xy(args[0], args[1])
                st.relative_altitude_m = args[2]
            elif op == 'land':
                st.relative_altitude_m = 0
                d.iface.landed_state_raw = 1
                if name == first:
                    landed.set()
                    await disarm.wait()
                st.armed = False
            return True
        orch._dispatch = dispatch
        await orch._takeoff_staged()
        start = len(commands)
        task = asyncio.create_task(orch._recover_fleet_staged([v.name for v in fleet]))
        await asyncio.wait_for(landed.wait(), 2)
        for _ in range(10):
            await asyncio.sleep(.001)
        assert {n for n, _ in commands[start:]} == {first}
        assert orch.drones[first].state.armed
        disarm.set()
        assert await asyncio.wait_for(task, 3) is True
        expected = [(v.name, op) for v in reversed(sorted(fleet, key=lambda x: x.sysid))
                    for op in ('goto_location', 'goto_location', 'goto_location', 'land')]
        assert commands[start:] == expected
        assert all(not d.state.armed for d in orch.drones.values())
        assert all(r.state.value == 'LANDED' for r in orch.landing_scheduler.recs.values())
    asyncio.run(run())


def test_predicted_breach_holds_then_hands_off_to_guarded_recovery(caplog):
    async def run():
        orch, fleet = fixture()
        commands = []
        moved = asyncio.Event()
        active_return = False
        first = max(fleet, key=lambda v: v.sysid)
        holder = min(fleet, key=lambda v: v.sysid)
        async def dispatch(name, op, owner, *args):
            commands.append((name, op))
            d = orch.drones[name]
            st = d.state
            if op == 'takeoff':
                st.armed, st.relative_altitude_m = True, args[0]
                d.iface.landed_state_raw = 2
            elif op == 'goto_location':
                if active_return and name == first.name and not moved.is_set():
                    p = orch.staged_holding_points[holder.name]
                    st.local_x_m, st.local_y_m, st.relative_altitude_m = p[0] - 20, p[1], 20
                    st.velocity_ned = (0, 4, 0)
                    moved.set()
                    await asyncio.sleep(.1)
                    st.local_x_m, st.local_y_m = gps_to_local_xy(args[0], args[1])
                    st.relative_altitude_m = args[2]
                    st.velocity_ned = (0, 0, 0)
                else:
                    st.local_x_m, st.local_y_m = gps_to_local_xy(args[0], args[1])
                    st.relative_altitude_m = args[2]
            elif op == 'land':
                st.relative_altitude_m = 0
                st.armed = False
                d.iface.landed_state_raw = 1
            elif op == 'hold':
                st.velocity_ned = (0, 0, 0)
            return True
        orch._dispatch = dispatch
        await orch._takeoff_staged()
        active_return = True
        assert await asyncio.wait_for(orch._recover_fleet_staged([v.name for v in fleet]), 2) is True
        assert moved.is_set() and 'predicted separation' in caplog.text
        assert orch.staged_return.states[first.name].value != 'ABORT_HOLD'
    asyncio.run(run())


def test_degraded_during_return_never_holds_or_releases_next():
    async def run():
        orch, fleet = fixture()
        commands = []
        active_return = False
        first = max(fleet, key=lambda v: v.sysid)
        holder = min(fleet, key=lambda v: v.sysid)
        ages = {v.name: .1 for v in fleet}
        for v in fleet:
            orch.drones[v.name].rx_age_s = lambda kind, n=v.name: ages[n]
        async def dispatch(name, op, owner, *args):
            commands.append((name, op))
            d = orch.drones[name]
            st = d.state
            if op == 'takeoff':
                st.armed, st.relative_altitude_m = True, args[0]
                d.iface.landed_state_raw = 2
            elif op == 'goto_location':
                st.local_x_m, st.local_y_m = gps_to_local_xy(args[0], args[1])
                st.relative_altitude_m = args[2]
                if active_return:
                    ages[holder.name] = 2
                    await asyncio.sleep(.01)
                    ages[holder.name] = .1
            return True
        orch._dispatch = dispatch
        await orch._takeoff_staged()
        active_return = True
        offset = len(commands)
        assert await asyncio.wait_for(orch._recover_fleet_staged([v.name for v in fleet]), 2) is True
        assert commands[offset:] == [(first.name, 'goto_location')]
        assert orch.staged_return.degraded
        assert orch.landing_scheduler.operator_interventions
    asyncio.run(run())


def test_safety_stop_mid_departure_and_mid_return_use_guarded_recovery():
    from uavx.flight.command_delivery import CommandLedger

    async def scenario(when):
        orch, fleet = fixture()
        orch.command_ledger = CommandLedger()
        orch._final_assessments = lambda: {v.name: NS(confirmed=False) for v in fleet}
        events = []
        phase = 'departure'
        async def dispatch(name, op, owner, *args):
            nonlocal phase
            events.append((name, op))
            d = orch.drones[name]
            st = d.state
            if op == 'takeoff':
                st.armed, st.relative_altitude_m = True, args[0]
                d.iface.landed_state_raw = 2
                if when == 'departure' and name == sorted(fleet, key=lambda v: v.sysid)[1].name:
                    orch._stop_request = 'SAFETY_STOP'
            elif op == 'goto_location':
                st.local_x_m, st.local_y_m = gps_to_local_xy(args[0], args[1])
                st.relative_altitude_m = args[2]
                if phase == 'return' and when == 'return' and orch._stop_request is None:
                    orch._stop_request = 'SAFETY_STOP'
            elif op == 'hold':
                st.velocity_ned = (0, 0, 0)
            elif op == 'land':
                st.armed, st.relative_altitude_m = False, 0
                d.iface.landed_state_raw = 1
            return True
        orch._dispatch = dispatch
        await orch._takeoff_staged()
        if when == 'return':
            phase = 'return'
        queue = [v.name for v in fleet if orch.drones[v.name].state.armed]
        await asyncio.wait_for(orch._recover_fleet_staggered(queue), 3)
        assert orch._stop_request == 'SAFETY_STOP'
        assert sum(op == 'land' for _, op in events) == len(queue)
        assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
        assert all(not orch.drones[name].state.armed for name in queue)
    for when in ('departure', 'return'):
        asyncio.run(scenario(when))


def test_executor_refuses_obstacles_at_every_descent_column():
    from uavx.flight.fleet_safety import VehicleIdentity

    async def scenario(index):
        orch, fleet = fixture()
        ordered = sorted(fleet, key=lambda v: v.sysid)
        obstacle = VehicleIdentity('parked', 100, ordered[index].pad)
        orch.parked_identities = [obstacle]
        orch.drones['parked'] = NS(state=NS(local_x_m=obstacle.pad[0], local_y_m=obstacle.pad[1],
            relative_altitude_m=0, velocity_ned=(0, 0, 0), armed=False, gps_fix_type='FIX_3',
            gps_num_satellites=8, flight_mode='GUIDED'),
            iface=NS(ekf_flags=19, ekf_pos_horiz_variance=.1, landed_state_raw=1), rx_age_s=lambda kind: .1)
        commands = []
        async def dispatch(name, op, owner, *args):
            commands.append((name, op))
            d = orch.drones[name]
            st = d.state
            if op == 'takeoff':
                st.armed, st.relative_altitude_m = True, args[0]
                d.iface.landed_state_raw = 2
            elif op == 'goto_location':
                st.local_x_m, st.local_y_m = gps_to_local_xy(args[0], args[1])
                st.relative_altitude_m = args[2]
            elif op == 'land':
                st.relative_altitude_m, st.armed = 0, False
                d.iface.landed_state_raw = 1
            return True
        orch._dispatch = dispatch
        await orch._takeoff_staged()
        offset = len(commands)
        assert await asyncio.wait_for(orch._recover_fleet_staged([v.name for v in fleet]), 3) is True
        returned = {name for name, op in commands[offset:] if op == 'land'}
        assert returned == {v.name for v in ordered[index + 1:]}
        assert orch.landing_scheduler.operator_interventions
    for index in range(10):
        asyncio.run(scenario(index))


def test_staged_mission_starts_safety_and_returns_from_holding():
    async def run():
        orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
        events = []
        orch.fleet_safety_cfg = FleetSafetyConfig(staged_departure=True)
        orch.altitude_plan = NS()
        orch._termination_reason = None
        orch.safety_timeline = {}
        async def initialize():
            return True
        async def point():
            events.append('camera')
        async def takeoff():
            events.append('takeoff')
        async def shutdown():
            events.append('shutdown')
            return 'shutdown-result'
        orch.initialize, orch._point_cameras, orch.takeoff_fleet, orch.shutdown = initialize, point, takeoff, shutdown
        orch._start_fleet_telemetry_log = lambda: None
        orch._start_liveness = lambda: None
        orch._start_detection_reporting = lambda: None
        orch._progress_stopped = lambda: False
        orch._build_mission_clock = lambda: NS(start=lambda: events.append('clock'))
        orch._start_hop_safety = lambda: events.append('safety')
        assert await orch._run_mission(None, None) == 'shutdown-result'
        assert events == ['camera', 'takeoff', 'clock', 'safety', 'shutdown']
        assert orch.safety_timeline['staged_separation_acceptance'] == 'PROVISIONAL'
        assert orch._termination_reason == 'STAGED_CYCLE_ONLY'
    asyncio.run(run())


def test_full_cycle_under_existing_recovery_watch():
    from uavx.flight.command_delivery import CommandLedger
    async def run():
        orch, fleet = fixture()
        orch.command_ledger = CommandLedger()
        orch.landing_scheduler = None
        async def dispatch(name, op, owner, *args):
            d = orch.drones[name]
            st = d.state
            if op == 'takeoff':
                st.armed, st.relative_altitude_m = True, args[0]
                d.iface.landed_state_raw = 2
            elif op == 'goto_location':
                st.local_x_m, st.local_y_m = gps_to_local_xy(args[0], args[1])
                st.relative_altitude_m = args[2]
            elif op == 'land':
                st.relative_altitude_m, st.armed = 0, False
                d.iface.landed_state_raw = 1
            return True
        orch._dispatch = dispatch
        await orch._takeoff_staged()
        await asyncio.wait_for(orch._supervised_recovery([v.name for v in fleet]), 3)
        assert orch.recovery_watch.healthy
        assert orch.safety_timeline['recovery_supervisor']['status'] == 'COMPLETED'
        assert orch.safety_timeline['fanout_recovery']['status'] == 'COMPLETED'
        assert all(not d.state.armed for d in orch.drones.values())
    asyncio.run(run())


def test_land_breach_does_not_interrupt_land_and_holds_other_guided_aircraft():
    async def run():
        orch, fleet = fixture()
        first = max(fleet, key=lambda v: v.sysid)
        holder = min(fleet, key=lambda v: v.sysid)
        holds = []
        all_held, continue_land = asyncio.Event(), asyncio.Event()
        async def dispatch(name, op, owner, *args):
            d = orch.drones[name]
            st = d.state
            if op == 'takeoff':
                st.armed, st.relative_altitude_m = True, args[0]
                d.iface.landed_state_raw = 2
            elif op == 'goto_location':
                st.local_x_m, st.local_y_m = gps_to_local_xy(args[0], args[1])
                st.relative_altitude_m = args[2]
            elif op == 'land':
                p = orch.staged_holding_points[holder.name]
                st.local_x_m, st.local_y_m, st.relative_altitude_m = p[0] - 20, p[1], 20
                st.velocity_ned = (0, 4, 0)
                st.flight_mode = 'LAND'
                await continue_land.wait()
                st.local_x_m, st.local_y_m, st.relative_altitude_m = *first.pad, 0
                st.velocity_ned, st.armed = (0, 0, 0), False
                d.iface.landed_state_raw = 1
            elif op == 'hold':
                holds.append(name)
                if len(holds) == 9:
                    all_held.set()
            return True
        orch._dispatch = dispatch
        await orch._takeoff_staged()
        task = asyncio.create_task(orch._recover_fleet_staged([v.name for v in fleet]))
        await asyncio.wait_for(all_held.wait(), 2)
        assert first.name not in holds
        assert len(holds) == 9
        assert orch.drones[first.name].state.flight_mode == 'LAND'
        continue_land.set()
        assert await asyncio.wait_for(task, 2) is True
        assert orch.landing_scheduler.operator_interventions
    asyncio.run(run())


def test_auto05_missing_extended_state_requires_disarm_on_own_pad():
    from uavx.swarm_orchestrator import _staged_landed
    orch, fleet = fixture()
    vehicle = fleet[0]
    drone = orch.drones[vehicle.name]
    drone.iface.landed_state_raw = None
    drone.rx_age_s = lambda kind: None
    drone.state.relative_altitude_m = -0.13
    assert _staged_landed(drone, vehicle, 1.0, 2.0, True)
    assert not _staged_landed(drone, vehicle, 1.0, 2.0, False)
    drone.state.flight_mode = 'LAND'
    assert _staged_landed(drone, vehicle, 1.0, 2.0, False)
    drone.state.local_x_m += 2.0
    assert not _staged_landed(drone, vehicle, 1.0, 2.0, True)
    drone.state.armed = True
    drone.state.relative_altitude_m = 20
    assert not _staged_landed(drone, vehicle, 1.0, 2.0, True)
