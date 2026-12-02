"""PROVISIONAL — pending organizer written confirmation; no network I/O. Offline exercise of
SwarmOrchestrator._takeoff_fanout / _fly_fanout_vehicle against a planned, in-memory schedule."""
import asyncio
from types import SimpleNamespace as NS

from uavx.coordinates import gps_to_local_xy
from uavx.flight.fanout_launch import plan_fanout_launch
from uavx.flight.fleet_safety import VehicleIdentity
from uavx.flight.staged_departure import StoppingBudget
from uavx.swarm_orchestrator import SwarmOrchestrator


def test_fanout_readiness_waits_for_all_clocks_and_positions():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.drones = {'a': NS(sim_time_s=1.0), 'b': NS(sim_time_s=None)}
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: 0.001
    orch._commandable = lambda name: (orch.drones[name].sim_time_s is not None, 'position unavailable')
    stops = []
    orch._request_stop = lambda *args: stops.append(args)

    async def exercise():
        async def telemetry_arrives():
            await asyncio.sleep(0.01)
            orch.drones['b'].sim_time_s = 2.0
        update = asyncio.create_task(telemetry_arrives())
        assert await orch._wait_fanout_readiness(['a', 'b'], 0.2)
        await update
        assert not stops
        orch.drones['b'].sim_time_s = None
        assert not await orch._wait_fanout_readiness(['a', 'b'], 0.01)
        assert stops == [('FANOUT_CLOCK_UNAVAILABLE', 'b')]

    asyncio.run(exercise())


def test_fanout_readiness_rejects_stale_position_after_clock_arrives():
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.drones = {'a': NS(sim_time_s=1.0)}
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: 0.001
    orch._commandable = lambda name: (False, 'link not fresh (position age None)')
    stops = []
    orch._request_stop = lambda *args: stops.append(args)
    assert not asyncio.run(orch._wait_fanout_readiness(['a'], 0.01))
    assert stops[0][0] == 'TELEMETRY_STALE'


def _planned_schedule(fleet, destinations, *, speed_mps=5.0, budget=None, r_safe_m=20.0,
                      position_error_m=1.5, telemetry_age_s=0.0194, hold_drift_m=1.0, **kwargs):
    fence = NS(min_x_m=-400.0, max_x_m=270.0, min_y_m=-270.0, max_y_m=270.0)
    budget = budget or StoppingBudget(2.916, 0.000773, 0.595728, 1.5, 0.429252)
    roles = {v.name: "search" for v in fleet}
    plan = plan_fanout_launch(fleet, roles, destinations, speed_mps=speed_mps, fence=fence, min_alt_m=0.0,
                              max_alt_m=40.0, r_safe_m=r_safe_m, position_error_m=position_error_m, budget=budget,
                              telemetry_age_s=telemetry_age_s, hold_drift_m=hold_drift_m, **kwargs)
    assert plan.ok, plan.refused
    return plan.schedule


def _bare_orchestrator(fleet, layers):
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_identities = fleet
    orch._active_vehicle_ids = lambda: [v.name for v in fleet]
    orch.altitude_plan = NS(altitudes=layers, lock=lambda n: None, altitude=lambda n: layers[n])
    orch.fleet_safety_cfg = NS(climb_timeout_wall_s=240.0)
    orch.config = NS(logging=NS(telemetry_rate_hz=5.0))
    orch.climb_status = {}
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: 0
    orch._stop_request = None

    async def tick(tasks):
        await asyncio.sleep(0)
    orch._takeoff_safety_tick = tick
    return orch


def test_fanout_launches_every_vehicle_concurrently_not_serially():
    """Unlike _takeoff_staged (proven strictly serial elsewhere), _takeoff_fanout must let every vehicle's
    climb overlap in time: vehicle b's takeoff must not wait for vehicle a's whole departure to finish."""
    fleet = [VehicleIdentity("a", 1, (0.0, 0.0)), VehicleIdentity("b", 2, (0.0, 60.0))]
    destinations = {"a": (100.0, 0.0, 20.0), "b": (100.0, 60.0, 20.0)}
    schedule = _planned_schedule(fleet, destinations, curve_offset_m=20.0, start_s_step=2.0)
    orch = _bare_orchestrator(fleet, {"a": 20.0, "b": 20.0})
    orch.fanout_schedule = schedule
    commands = []

    async def dispatch(name, operation, owner, *args):
        commands.append((name, operation))
        return True
    orch._dispatch = dispatch

    asyncio.run(orch._takeoff_fanout())

    by_vehicle = {"a": [op for n, op in commands if n == "a"], "b": [op for n, op in commands if n == "b"]}
    assert by_vehicle["a"][0] == "takeoff" and by_vehicle["a"].count("goto_location") == len(
        schedule["a"].trajectory.points) - 1
    assert by_vehicle["b"][0] == "takeoff" and by_vehicle["b"].count("goto_location") == len(
        schedule["b"].trajectory.points) - 1
    # Concurrency, not the staged executor's strict one-mover-at-a-time order: b's takeoff is issued
    # before a's departure has finished (both schedule start_s == 0.0 here).
    assert schedule["a"].start_s == schedule["b"].start_s == 0.0
    a_takeoff_idx = commands.index(("a", "takeoff"))
    b_takeoff_idx = commands.index(("b", "takeoff"))
    a_last_idx = max(i for i, c in enumerate(commands) if c[0] == "a")
    assert b_takeoff_idx < a_last_idx
    assert a_takeoff_idx < max(i for i, c in enumerate(commands) if c[0] == "b")


def test_fanout_respects_start_s_delay_before_commanding():
    """A vehicle scheduled with a positive start_s must not be commanded until that delay has elapsed."""
    import time
    fleet = [VehicleIdentity("a", 1, (0.0, 0.0)), VehicleIdentity("b", 2, (6.0, 0.0))]
    destinations = {"a": (0.0, 100.0, 5.0), "b": (6.0, -100.0, 5.0)}
    schedule = _planned_schedule(fleet, destinations, speed_mps=10.0, budget=StoppingBudget(5.0, 0.0, 0.0, 0.0, 0.0),
                                 r_safe_m=10.0, position_error_m=1.0, telemetry_age_s=0.0, hold_drift_m=0.0,
                                 curve_offset_m=5.0, start_s_step=0.5, max_delay_steps=10)
    assert schedule["b"].start_s > 0.0
    orch = _bare_orchestrator(fleet, {"a": 5.0, "b": 5.0})
    orch.fanout_schedule = schedule
    issued_at = {}

    async def dispatch(name, operation, owner, *args):
        issued_at.setdefault(name, time.monotonic())
        return True
    orch._dispatch = dispatch

    start = time.monotonic()
    asyncio.run(orch._takeoff_fanout())
    assert issued_at["b"] - start >= schedule["b"].start_s - 0.05


def test_fanout_stop_request_halts_further_commands():
    """A mid-flight stop request must stop issuing new commands to a vehicle still departing."""
    fleet = [VehicleIdentity("a", 1, (0.0, 0.0))]
    destinations = {"a": (100.0, 0.0, 20.0)}
    schedule = _planned_schedule(fleet, destinations)
    orch = _bare_orchestrator(fleet, {"a": 20.0})
    orch.fanout_schedule = schedule
    commands = []

    async def dispatch(name, operation, owner, *args):
        commands.append((name, operation))
        if operation == "takeoff":
            orch._stop_request = "TEST_STOP"
        return True
    orch._dispatch = dispatch
    orch._progress_stopped = lambda: orch._stop_request is not None

    async def interrupt(name, task, reason, detail, commandable, decision=None):
        return "INTERRUPTED_HELD"
    orch._interrupt_climb = interrupt

    asyncio.run(orch._takeoff_fanout())
    assert commands == [("a", "takeoff")]      # stopped before any goto_location was sent


def test_blocked_launch_clearance_times_out_without_takeoff():
    import time
    from unittest.mock import AsyncMock
    from uavx.flight.fanout_launch import ScheduledLaunch, TimedPoint, Trajectory
    fleet = [VehicleIdentity('a', 1, (0., 0.))]
    orch = _bare_orchestrator(fleet, {'a': 20.})
    orch.fleet_safety_cfg.climb_timeout_wall_s = .005
    orch._tick_s = lambda: .001
    orch.drones = {'a': NS(state=NS(local_x_m=0., local_y_m=0., relative_altitude_m=0.))}
    orch._commandable = lambda name: (False, 'stale')
    stops = []
    orch._request_stop = lambda *args: stops.append(args)
    orch._dispatch = AsyncMock()
    trajectory = Trajectory('a', 'search', 'test', (TimedPoint(0., (0., 0., 20.)), TimedPoint(1., (0., 0., 21.))))
    entry = ScheduledLaunch(0, 'search', trajectory, 0.)
    assert not asyncio.run(orch._fly_fanout_vehicle('a', entry, time.monotonic()))
    assert stops == [('FANOUT_TIMEOUT', 'a: launch clearance')]
    orch._dispatch.assert_not_awaited()
