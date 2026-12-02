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


def test_chain_execution_refuses_before_initialization():
    import asyncio
    from types import SimpleNamespace
    from uavx.swarm_orchestrator import SwarmOrchestrator
    fake = SimpleNamespace(config=SimpleNamespace(strategy=SimpleNamespace(name="l_chain")))
    with pytest.raises(RuntimeError, match="before initialization"):
        asyncio.run(SwarmOrchestrator._run_mission(fake, None, None))
