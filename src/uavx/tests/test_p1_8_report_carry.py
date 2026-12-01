import asyncio
import logging
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock

import pytest

from uavx.flight.search_sweep import SearchSweep
from uavx.swarm_orchestrator import SwarmOrchestrator


@pytest.mark.parametrize('case', ['delivered', 'reserve', 'timeout', 'empty'])
def test_report_carry(case, caplog):
    state = NS(local_x_m=0., local_y_m=0., relative_altitude_m=20.)
    relay = NS(local_x_m=500., local_y_m=0., relative_altitude_m=15.)
    pending = [] if case == 'empty' else ['report1']
    delivered = set()
    link = NS(undelivered_from=lambda u: pending, config=NS(max_range_m=200.), gcs_position=(0, 0, 0))
    ticks = iter(range(100))
    service = NS(link=link, gcs=NS(is_confirmed=lambda p: p in delivered), clock=NS(now=lambda: next(ticks)))
    o = object.__new__(SwarmOrchestrator)
    o.reporting = service
    o.drones = {'UAV0': NS(state=state), 'UAV1': NS(state=relay)}
    o.telemetry_map = {'UAV0': NS(battery_percentage=20. if case == 'reserve' else 100.)}
    o.battery_rth_threshold_pct = 20.
    o.battery_burn_rate_pct_per_s = .01
    o.failsafe_supervisors = {}
    o.vehicle_outcomes = {}; o._hop_recovery_required = set(); o._guidance_suspended = set()
    o._progress_stopped = lambda: False
    o._verification_path = lambda *args: True
    o._reserve_airspace = lambda *args: True
    o._airspace_reservations = NS(release=lambda u: None)
    o._tick_s = lambda: 0
    async def dispatch(uid, command, *args):
        if command == 'goto_location' and case == 'delivered':
            delivered.add('report1')
        return True
    o._dispatch = AsyncMock(side_effect=dispatch)
    sweep = SearchSweep(report_carry_timeout_s=2.)
    with caplog.at_level(logging.INFO):
        asyncio.run(o._carry_reports(['UAV0'], ['UAV1'], {'UAV0': 20.}, sweep))
    commands = [c.args[1] for c in o._dispatch.call_args_list]
    if case in ('delivered', 'timeout'):
        assert commands == ['goto_location', 'hold']
        assert ('Report carry delivered' if case == 'delivered' else 'Report carry timeout') in caplog.text
    else:
        assert commands == []
        if case == 'reserve':
            assert 'Report carry gate-skip' in caplog.text
