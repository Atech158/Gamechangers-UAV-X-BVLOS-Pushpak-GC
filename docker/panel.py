"""Serve the disturbance console with an explicitly idle, non-flight state."""
import asyncio
import os
from types import SimpleNamespace

from uavx.disturbance.console_app import start_console, stop_console


class IdleOrchestrator:
    _mission_phase = "IDLE_NO_MISSION"
    _stop_request = None
    drones = {}
    failed_nodes = set()
    demo1_evidence = None

    def __init__(self):
        self.disturbance_manager = SimpleNamespace(records={}, run_id="idle")

    def inject_disturbance(self, request):
        raise RuntimeError("No mission is running")

    def _request_stop(self, *args):
        self._stop_request = "NO_MISSION"


async def main():
    _, server, task = await start_console(
        IdleOrchestrator(), os.environ.get("PANEL_LOG_DIR", "/out/panel"),
        host="0.0.0.0", port=int(os.environ.get("PANEL_PORT", "8765")),
    )
    try:
        await task
    finally:
        await stop_console(server, task)


if __name__ == "__main__":
    asyncio.run(main())
