import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from uavx.flight.fleet_safety import FleetSafetyConfig
from uavx.swarm_orchestrator import SwarmOrchestrator


def make_orchestrator(armed=False, altitude=0):
    orch = SwarmOrchestrator.__new__(SwarmOrchestrator)
    orch.fleet_safety_cfg = FleetSafetyConfig.from_dict({})
    orch.climb_status = {}
    orch.drones = {'u': SimpleNamespace(state=SimpleNamespace(armed=armed, relative_altitude_m=altitude))}
    orch._takeoff_safety_tick = AsyncMock()
    orch._progress_stopped = lambda: False
    orch._tick_s = lambda: 0.001
    orch._dispatch = AsyncMock(return_value=True)
    orch._hop_safety_event = Mock()
    return orch


def test_defaults_and_wait_for_fresh_position():
    orch = make_orchestrator()
    assert orch.fleet_safety_cfg.prearm_enforce_min_separation is True
    assert orch.fleet_safety_cfg.abort_on_pre_takeoff_telemetry_stale is True
    orch.fleet_safety_cfg.abort_on_pre_takeoff_telemetry_stale = False
    calls = []
    def commandable(_):
        calls.append(1)
        # After the wait, climb-complete also calls _commandable; keep it True.
        return (len(calls) >= 3, 'link not fresh (position age None)' if len(calls) < 3 else '')
    orch._commandable = commandable
    async def dispatch(*args):
        assert len(calls) >= 3
        # Takeoff having returned True means the vehicle is at the layer.
        orch.drones['u'].state.armed = True
        orch.drones['u'].state.relative_altitude_m = 20
        return True
    orch._dispatch.side_effect = dispatch
    assert asyncio.run(orch._climb_wave_supervised(['u'], {'u': 20}, 1, {})) == {'u': 'CLIMBED'}
    assert len(calls) >= 3
    orch._hop_safety_event.assert_not_called()
    assert orch._takeoff_safety_tick.await_args_list[0].args == ({},)


@pytest.mark.parametrize('abort,armed,altitude,reason,expected', [
    (False, False, 0, 'link not fresh (position age None)', None),
    (True, False, 0, 'link not fresh (position age None)', 'CLIMB_TELEMETRY_STALE'),
    (False, True, 0, 'link not fresh (position age None)', 'CLIMB_TELEMETRY_STALE'),
    (False, False, 1, 'link not fresh (position age None)', 'CLIMB_TELEMETRY_STALE'),
    (False, False, 0, 'identity: wrong sysid', 'CLIMB_IDENTITY_FAULT'),
])
def test_wait_timeout(abort, armed, altitude, reason, expected):
    orch = make_orchestrator(armed, altitude)
    orch.fleet_safety_cfg.abort_on_pre_takeoff_telemetry_stale = abort
    orch._commandable = Mock(return_value=(False, reason))
    assert asyncio.run(orch._climb_wave_supervised(['u'], {'u': 20}, 0, {})) == {'u': 'TAKEOFF_FAILED'}
    orch._dispatch.assert_not_called()
    if expected:
        orch._hop_safety_event.assert_called_once_with('u', expected, reason, needs_recovery=True)
    else:
        orch._hop_safety_event.assert_not_called()


def test_prearm_route_gate_is_independent():
    orch = make_orchestrator()
    orch.fleet_safety_cfg.enforce_min_separation = True
    orch._active_vehicle_ids = lambda: ['u']
    orch.safety_timeline = {}
    orch.config = SimpleNamespace(safety=SimpleNamespace(predictive_checks_mode='enforce'),
                                  flight_backend=SimpleNamespace(companion_heartbeat_sysid=None, local_frame='other'))
    orch.fleet_identities = [SimpleNamespace(name='u')]
    orch.short_hop = None
    orch.fleet_frame_routes = None
    assert any('enforce_min_separation' in s for s in asyncio.run(orch._strict_prearm_failures()))
    orch.fleet_safety_cfg.prearm_enforce_min_separation = False
    assert not asyncio.run(orch._strict_prearm_failures())
    assert orch.fleet_safety_cfg.enforce_min_separation is True
