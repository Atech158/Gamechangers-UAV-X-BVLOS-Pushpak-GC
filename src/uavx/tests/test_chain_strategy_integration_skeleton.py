"""Offline tests for chain planning primitives and fail-closed execution."""
import math

import pytest

from uavx.strategy import get_strategy
from uavx.strategy.l_chain import ChainGeometry, LChainStrategy, recovery_deadline


def test_chain_plugin_registry_load():
    assert isinstance(get_strategy("l_chain"), LChainStrategy)


def test_geometry_has_connected_separated_slots():
    geometry = ChainGeometry((-615, 0, 1.5), (-650, 520, -520, 520), 25, 95, 95)
    points = geometry.slots(14, -475)
    assert len(points) == 14
    assert math.dist(geometry.root, points[0]) <= 95 + 1e-8
    assert all(math.dist(a, b) <= 95 + 1e-8 for a, b in zip(points, points[1:]))
    assert all(math.dist(a, b) >= 20 for i, a in enumerate(points) for b in points[i + 1:])


def test_root_range_must_reach_altitude():
    with pytest.raises(ValueError, match="root radio range"):
        ChainGeometry((-615, 0, 1.5), (-650, 520, -520, 520), 25, 95, 20).slots(14, -475)


def test_recovery_deadline_inflates_and_preserves_reserves():
    assert recovery_deadline(1200, 100, .25, .20) == 705
    with pytest.raises(ValueError):
        recovery_deadline(1200, 100, .24, .20)
    with pytest.raises(ValueError):
        recovery_deadline(1200, 100, .25, .20, 1.30)


@pytest.mark.parametrize('strategy,initialized', [('l_chain', True), ('l_chain', False),
                                                   ('lawnmower', False), ('lawnmower', True)])
def test_mission_strategy_wiring(strategy, initialized):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock, Mock, patch
    from uavx.config import load_mission_config
    from uavx.swarm_orchestrator import SwarmOrchestrator
    cfg = load_mission_config('config/l_chain_14uav.yaml')
    cfg.strategy.name = strategy
    calls = []
    async def initialize():
        calls.append('initialize')
        return initialized
    async def shutdown():
        calls.append('shutdown')
        return 'summary'
    async def run():
        calls.append('run')
        return 'CHAIN_TEST_DONE'
    async def waves():
        calls.append('waves')
    clock = SimpleNamespace(start=Mock())
    fake = SimpleNamespace(config=cfg, initialize=initialize, shutdown=shutdown,
        _termination_reason='INITIAL_FAILURE', _build_mission_clock=Mock(return_value=clock),
        _start_fleet_telemetry_log=Mock(), _start_liveness=Mock(), _start_detection_reporting=Mock(),
        _point_cameras=AsyncMock(), fleet_safety_cfg=SimpleNamespace(climb_timeout_wall_s=1, strict_prearm=False,
                                                                   staged_departure=True),
        _wait_fanin_parked_proof=AsyncMock(), _progress_stopped=Mock(return_value=False),
        _run_fleet_preflight=Mock(return_value=[]), _wait_prearm_link=AsyncMock(),
        _strict_prearm_failures=AsyncMock(return_value=[]), _predictive_warn=Mock(return_value=False),
        _wait_fanout_readiness=AsyncMock(return_value=True), _wave_fanout_schedule=Mock(return_value={}),
        _start_hop_safety=Mock(), uavsim_manifest=SimpleNamespace(roi=None),
        _fanout_search_enabled=Mock(return_value=True), _run_search_waves=waves,
        search_sweep=SimpleNamespace(area=Mock(return_value=(-500, 500, -500, 500))))
    with patch('uavx.flight.chain_executor.ChainExecutor') as executor:
        executor.return_value.run = run
        assert asyncio.run(SwarmOrchestrator._run_mission(fake, None, None)) == 'summary'
    if strategy == 'l_chain' and initialized:
        assert calls == ['initialize', 'run', 'shutdown']
        assert fake._termination_reason == 'CHAIN_TEST_DONE'
        executor.assert_called_once()
        assert executor.call_args.args[1].altitude == cfg.l_chain.altitude_m == 25.0
        fake._run_fleet_preflight.assert_called_once()
        fake._wait_prearm_link.assert_awaited_once()
        fake._strict_prearm_failures.assert_awaited_once()
    elif strategy == 'lawnmower' and initialized:
        assert calls == ['initialize', 'waves', 'shutdown']
        executor.assert_not_called()
    else:
        assert calls == ['initialize', 'shutdown']
        executor.assert_not_called()
