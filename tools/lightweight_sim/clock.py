"""A manually advanced clock; callbacks observe identical, ordered ticks."""
class VirtualClock:
    def __init__(self):
        self.now = 0.
        self.callbacks = []

    def subscribe(self, callback):
        self.callbacks.append(callback)

    def advance(self, seconds):
        if seconds < 0:
            raise ValueError('clock cannot go backwards')
        self.now += seconds
        for callback in tuple(self.callbacks):
            callback(seconds)


# The selector never waits on real I/O: harness runs must not use network transports.
import asyncio
import selectors
import time
from unittest.mock import patch


class _NoIO(selectors.SelectSelector):
    def select(self, timeout=None):
        return []


class VirtualLoop(asyncio.SelectorEventLoop):
    def __init__(self, clock, limit_s):
        super().__init__(_NoIO())
        self.clock = clock
        self.limit_s = limit_s

    def time(self):
        return self.clock.now

    def _run_once(self):
        if not self._ready and not self._scheduled:
            raise RuntimeError('virtual loop deadlocked with no timers or ready callbacks')
        if not self._ready and self._scheduled:
            next_time = max(self.clock.now, self._scheduled[0]._when)
            if next_time > self.limit_s:
                raise TimeoutError(f'virtual run exceeded {self.limit_s:g} seconds')
            self.clock.advance(next_time - self.clock.now)
        super()._run_once()


def run_virtual(coroutine, clock, limit_s=3600):
    """Run a closed, network-free async workload. Restore global clocks even on failure."""
    loop = VirtualLoop(clock, limit_s)
    # Nonzero epoch makes freshness checks that use zero as sentinel work correctly.
    virtual_epoch = lambda: 1_700_000_000.0 + clock.now
    virtual_mono = lambda: clock.now
    try:
        asyncio.set_event_loop(loop)
        with patch.object(time, 'time', virtual_epoch), patch.object(time, 'monotonic', virtual_mono), patch.object(time, 'perf_counter', virtual_mono):
            try:
                return loop.run_until_complete(coroutine)
            finally:
                # Keep the virtual clock until the watchdog has been stopped.
                # Restoring the real clock first produces a spurious lapse.
                pending = asyncio.all_tasks(loop)
                for task in pending:
                    task.cancel()
                if pending:
                    loop.limit_s = float('inf')
                    loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
    finally:
        loop.close()
        asyncio.set_event_loop(None)
