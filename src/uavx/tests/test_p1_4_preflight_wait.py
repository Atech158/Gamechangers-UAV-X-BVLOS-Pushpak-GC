import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock

from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.swarm_orchestrator import SwarmOrchestrator


def test_preflight_defaults_and_wait_for_position():
    cfg = FleetSafetyConfig.from_dict({})
    assert cfg.prearm_enforce_min_separation is True
    assert cfg.abort_on_pre_takeoff_telemetry_stale is True
    cfg.abort_on_pre_takeoff_telemetry_stale = False
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = cfg
    orch.climb_status = {}
    orch.drones = {'u': SimpleNamespace(state=SimpleNamespace(armed=True, relative_altitude_m=20))}
    orch._takeoff_safety_tick = AsyncMock()
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: 0.001
    calls = []
    def commandable(_):
        calls.append(1)
        return (len(calls) >= 3, 'link not fresh (position age None)')
    orch._commandable = commandable
    async def dispatch(*args):
        assert len(calls) >= 3
        return True
    orch._dispatch = dispatch
    orch._hop_safety_event = lambda *a, **k: (_ for _ in ()).throw(AssertionError('unexpected safety abort'))
    result = asyncio.run(orch._climb_wave_supervised(['u'], {'u': 20}, 1, {}))
    assert result == {'u': 'CLIMBED'}


def test_clearance_holds_next_wave_until_previous_is_outside_official_pad_bubble():
    from types import SimpleNamespace as NS
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.config = NS(safety=NS(min_separation_m=20))
    orch.fleet_safety_cfg = FleetSafetyConfig()
    orch.fleet_identities = [NS(name='a', pad=(-606., -15.)), NS(name='b', pad=(-606., -9.))]
    orch.fleet_frame_routes = None
    orch.altitude_plan = NS(altitude=lambda _: 20)
    state = NS(armed=True, relative_altitude_m=20., local_x_m=-606., local_y_m=-15.)
    orch.drones = {'a': NS(state=state)}
    orch.climb_status = {'a': 'CLIMBED'}  # dispatch already returned
    orch._active_vehicle_ids = lambda: ['a', 'b']
    orch._commandable = lambda _: (True, '')
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: .001
    orch._dispatch = AsyncMock(return_value=True)
    calls = []
    async def tick(_):
        calls.append(state.local_y_m)
        if len(calls) == 3:
            state.local_y_m = -40.
    orch._takeoff_safety_tick = tick
    asyncio.run(orch._clear_previous_wave(['a'], ['b'], 1))
    assert len(calls) == 3
    assert all(abs(y + 9) <= 22 for y in calls)
    assert orch._dispatch.await_count == 1
    assert orch._dispatch.await_args.args[1] == 'goto_location'
