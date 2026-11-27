import asyncio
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
