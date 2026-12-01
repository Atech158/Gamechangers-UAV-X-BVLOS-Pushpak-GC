import asyncio

from uavx.swarm_orchestrator import (
    _PadLandingAdmission, _landing_wave_size, _wave_recovery_due,
    landing_concurrency_from_pads,
)


def test_admission_separated_and_conflicting_pads():
    async def run():
        waiting = asyncio.Event()
        proceed = asyncio.Event()

        async def pause(_reason):
            waiting.set()
            await proceed.wait()

        admission = _PadLandingAdmission(30, pause)
        await admission.acquire('a', (0, 0))
        await admission.acquire('b', (30, 0))
        task = asyncio.create_task(admission.acquire('c', (0, 10)))
        await waiting.wait()
        assert not task.done()
        admission.release('a')
        proceed.set()
        await task
        assert set(admission.pads) == {'b', 'c'}

    asyncio.run(run())


def test_release_in_finally_on_exception():
    async def run():
        async def pause(_reason):
            await asyncio.sleep(0)

        admission = _PadLandingAdmission(30, pause)
        try:
            await admission.acquire('a', (0, 0))
            try:
                raise RuntimeError('landing failed')
            finally:
                admission.release('a')
        except RuntimeError:
            pass
        await asyncio.wait_for(admission.acquire('b', (0, 0)), 1)
        assert set(admission.pads) == {'b'}

    asyncio.run(run())


def test_greedy_pad_concurrency():
    assert landing_concurrency_from_pads([], 30) == 1
    assert landing_concurrency_from_pads([(0, 0), (30, 0), (0, 30)], 30) == 3
    assert landing_concurrency_from_pads([(0, 0), (10, 0), (30, 0)], 30) == 2
    assert _landing_wave_size([(0, 0), (30, 0), (60, 0)], 30, 2) == 2
    assert _landing_wave_size([], 30) == 3


def test_queue_uses_pad_concurrency():
    names = ['a', 'b', 'c']
    airtimes = dict.fromkeys(names, 0)
    recovery = dict.fromkeys(names, 1)
    close = _landing_wave_size([(0, 0), (5, 0), (10, 0)], 30)
    separated = _landing_wave_size([(0, 0), (30, 0), (60, 0)], 30)
    assert _wave_recovery_due(airtimes, recovery, 150, 0, 100, names, close)
    assert not _wave_recovery_due(airtimes, recovery, 150, 0, 100, names, separated)
