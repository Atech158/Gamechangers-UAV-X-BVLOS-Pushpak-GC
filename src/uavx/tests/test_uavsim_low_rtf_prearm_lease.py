import asyncio
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orchestrator
from uavx.tests.test_p1_8_prearm_repair import setup_guard


@pytest.mark.parametrize('failure', [None, 'heartbeat', 'lease', 'clock'])
def test_prearm_low_rtf_watchdogs(tmp_path, monkeypatch, failure):
    guard, drone = setup_guard(tmp_path)
    wall = [0.0]
    monkeypatch.setattr(orchestrator, 'time', SimpleNamespace(monotonic=lambda: wall[0]))

    async def advance(_):
        wall[0] += 0.2
        if failure != 'clock' or wall[0] <= 2.0:
            drone.sim_time_s += 0.2 * 0.13
        if failure != 'heartbeat' or wall[0] <= 2.0:
            drone.iface.companion_heartbeats_sent += 1
        if failure == 'lease' and wall[0] > 2.0:
            drone.iface.companion_lease_ok = False

    monkeypatch.setattr(asyncio, 'sleep', advance)
    ok, reason = asyncio.run(guard._prearm_pad_guard('a'))
    if failure is None:
        assert ok and reason == 'ready'
        assert wall[0] > 100  # 10 s lease plus 3 s settle at 0.13 RTF
        assert drone.sim_time_s >= 13
    else:
        assert not ok
        assert 'stalled' in reason
        assert 7.0 < wall[0] < 8.0
