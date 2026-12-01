"""Wall-clock supervision independent of the asyncio safety loop."""
import logging
import threading
import time

logger = logging.getLogger(__name__)


class SafetyTickWatchdog:
    def __init__(self, loop, recovery, fallback, threshold_s, grace_s):
        self.loop, self.recovery, self.fallback = loop, recovery, fallback
        self.threshold = max(0.05, min(float(threshold_s), 60.0))
        self.grace = max(0.05, min(float(grace_s), 60.0))
        self._lock = threading.Lock()
        self._last = time.monotonic()
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="safety-tick-watchdog", daemon=True)

    def start(self):
        self.thread.start()

    def heartbeat(self):
        with self._lock:
            self._last = time.monotonic()

    def stop(self):
        self._stop.set()
        self.thread.join(timeout=1.0)

    def _run(self):
        while not self._stop.wait(min(self.threshold / 4, 0.1)):
            with self._lock:
                expired = time.monotonic() - self._last >= self.threshold
            if not expired:
                continue
            logger.critical("SafetyTickHang: safety tick completion deadline exceeded")
            acknowledged = threading.Event()

            def recover():
                acknowledged.set()
                self.recovery()

            try:
                self.loop.call_soon_threadsafe(recover)
            except RuntimeError:
                logger.exception("SafetyTickHang: event loop unavailable")
            deadline = time.monotonic() + self.grace
            while not acknowledged.is_set() and not self._stop.is_set() and time.monotonic() < deadline:
                self._stop.wait(min(0.05, max(0.0, deadline - time.monotonic())))
            if not acknowledged.is_set() and not self._stop.is_set():
                try:
                    self.fallback()
                except Exception:
                    logger.exception("SafetyTickHang: fallback failed")
            return  # one alarm and one recovery request per watchdog lifetime
