import math

import pytest

from uavx.flight.chain_executor import return_queue_slack


def test_return_queue_uses_earliest_deadline_and_cumulative_durations():
    # Input order differs from deadline order: 100/20, 150/80, 180/10.
    assert return_queue_slack([180, 100, 150], [10, 20, 80]) == 50
    assert return_queue_slack([100, 150, 180], [20, 80, 10]) == 50


def test_return_queue_empty_and_mismatched():
    assert math.isinf(return_queue_slack([], []))
    with pytest.raises(ValueError):
        return_queue_slack([1], [])


def test_launch_worker_releases_next_takeoff_before_transit_finishes():
    import asyncio
    from types import SimpleNamespace
    from uavx.flight.chain_executor import ChainExecutor

    async def check():
        executor = ChainExecutor.__new__(ChainExecutor)
        executor.order = ['a', 'b']
        executor.active = []
        executor.launching = set()
        executor._launch_tasks = set()
        executor._launch_targets = {}
        executor._climb_releases = {}
        executor.finishing = False
        executor.failure = None
        executor.cfg = SimpleNamespace(rotation_lead_s=1)
        executor.orch = SimpleNamespace(mission_clock=SimpleNamespace(sim_elapsed_s=0),
                                       _progress_stopped=lambda: False, _tick_s=lambda: .01)
        executor._ready_parked = lambda now: next((n for n in executor.order if n not in executor.launching), None)
        executor._slots = lambda count: [(i, 0, 0) for i in range(count)]
        executor._return_slack = lambda *args: 100
        executor._event = lambda *args, **kwargs: None
        started = []
        transit = asyncio.Event()

        async def launch(name, target):
            started.append(name)
            executor._climb_releases[name].set()
            await transit.wait()

        executor._fill_parked = launch
        worker = asyncio.create_task(executor._run_launch_worker())
        for _ in range(100):
            if len(started) == 2:
                break
            await asyncio.sleep(.001)
        assert started == ['a', 'b']
        assert len(executor._launch_tasks) == 2
        worker.cancel()
        transit.set()
        await asyncio.gather(worker, *executor._launch_tasks, return_exceptions=True)

    asyncio.run(check())
