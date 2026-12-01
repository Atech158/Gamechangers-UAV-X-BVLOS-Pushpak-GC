import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.swarm_orchestrator import LINK_FRESH_WALL_S, SwarmOrchestrator


def make_orch(age):
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = FleetSafetyConfig(strict_prearm=False, staged_departure=True,
                                              prearm_link_wait_wall_s=0.025)
    orch.fleet_identities = [SimpleNamespace(name='u', sysid=1)]
    drone = SimpleNamespace(iface=SimpleNamespace(_target_system=1),
                            rx_age_s=lambda kind: age[0] if kind == 'position' else 0.0)
    orch.drones = {'u': drone}
    orch._active_vehicle_ids = lambda: ['u']
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: 0.002
    orch._run_fleet_preflight = lambda: []
    orch.config = SimpleNamespace(safety=SimpleNamespace(predictive_checks_mode='warn'),
                                  flight_backend=SimpleNamespace(companion_heartbeat_sysid=None,
                                                                 local_frame='other'))
    orch.safety_timeline = {}
    orch._takeoff_staged = AsyncMock()
    orch.launch_waves = []
    orch.altitude_plan = SimpleNamespace(altitudes={})
    orch._termination_reason = None
    return orch


def test_late_position_allows_takeoff():
    age = [None]
    orch = make_orch(age)
    async def run():
        async def packet():
            await asyncio.sleep(0.006)
            age[0] = 0.0
        task = asyncio.create_task(packet())
        await orch._takeoff_fleet_multi()
        await task
    asyncio.run(run())
    orch._takeoff_staged.assert_awaited_once()
    assert orch._termination_reason is None


@pytest.mark.parametrize('age', [None, LINK_FRESH_WALL_S + 1])
def test_missing_or_stale_position_refuses_takeoff(age):
    orch = make_orch([age])
    asyncio.run(orch._takeoff_fleet_multi())
    orch._takeoff_staged.assert_not_awaited()
    assert orch._termination_reason == 'FLEET_PREFLIGHT_FAILED'
    assert orch.preflight_failures == [f'u: link not fresh (position age {age})']


def test_none_is_never_fresh():
    orch = make_orch([None])
    assert orch._commandable('u') == (False, 'link not fresh (position age None)')


def test_wait_configuration_validation():
    assert FleetSafetyConfig.from_dict({}).prearm_link_wait_wall_s == 90
    assert FleetSafetyConfig.from_dict({'prearm_link_wait_wall_s': 0}).prearm_link_wait_wall_s == 0
    for invalid in (-1, float('nan'), float('inf')):
        with pytest.raises(ValueError):
            FleetSafetyConfig.from_dict({'prearm_link_wait_wall_s': invalid})
