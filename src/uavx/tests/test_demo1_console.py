"""DEMO1 CHUNK1 Milestone 2: minimal disturbance console. TestClient against a fake orchestrator
that uses the REAL DisturbanceManager (no mocked injection outcomes); only telemetry/state and the
flight-control calls (_request_stop) are faked, since no simulator runs in a unit test.
"""
from __future__ import annotations

import asyncio
import json
import socket
import urllib.request
from types import SimpleNamespace as NS

import pytest
from starlette.testclient import TestClient

from uavx.disturbance.disturbance_manager import DisturbanceManager
from uavx.disturbance.console_app import DisturbanceConsole, start_console, stop_console


def make_console(tmp_path, n=3):
    fleet = [NS(id=f"UAV_{i}") for i in range(1, n + 1)]
    config = NS(fleet=fleet, gcs=NS(id="GCS_0"), safety=NS(geofence=NS(min_x_m=-100, max_x_m=100, min_y_m=-100, max_y_m=100)))
    dm = DisturbanceManager(run_dir=str(tmp_path / "run"), run_id="test_run")
    stop_calls = []

    class FakeOrch:
        def __init__(self):
            self.config = config
            self.drones = {f"UAV_{i}": NS(state=NS(armed=i == 1, flight_mode="GUIDED", relative_altitude_m=20.0 * i,
                                                    local_x_m=1.0, local_y_m=2.0, battery_percentage=90.0))
                           for i in range(1, n + 1)}
            self.failed_nodes = set()
            self.telemetry_map = {}
            self.relay_manager = NS(roles={}, failed_nodes=set(), link_overrides={})
            self.disturbance_manager = dm
            self._mission_phase = "SEARCH"
            self._stop_request = None
            self._current_elapsed_s = 5.0
            self.demo1_evidence = None

        def kill_uav_node(self, uav_id):
            self.failed_nodes.add(uav_id)

        def inject_disturbance(self, command_or_request):
            return self.disturbance_manager.submit_request(command_or_request, self, now_elapsed_s=self._current_elapsed_s)

        def _request_stop(self, reason, detail=""):
            stop_calls.append((reason, detail))
            self._stop_request = reason

    orch = FakeOrch()
    console = DisturbanceConsole(orch, str(tmp_path / "run"))
    return console, orch, stop_calls


def test_console_token_written_and_enforced(tmp_path):
    console, _orch, _ = make_console(tmp_path)
    token_file = tmp_path / "run" / "demo1" / "console_token"
    assert token_file.read_text() == console.token
    client = TestClient(console.app)
    r = client.get("/api/state")
    assert r.status_code == 401
    r = client.get(f"/api/state?token={console.token}")
    assert r.status_code == 200
    r = client.get("/api/state", headers={"X-Demo-Token": console.token})
    assert r.status_code == 200


def test_valid_uav_failure_injection_acks_from_real_manager(tmp_path):
    console, orch, _ = make_console(tmp_path)
    client = TestClient(console.app)
    r = client.post(f"/api/inject?token={console.token}",
                    json={"type": "UAV_FAILURE", "target": "UAV_2", "params": {"mode": "sudden"}})
    assert r.status_code == 200
    body = r.json()
    assert body["lifecycle_state"] in ("ACTIVE", "COMPLETED")
    assert body["target"] == "UAV_2"
    events = (tmp_path / "run" / "demo1" / "disturbance_events.jsonl").read_text().strip().splitlines()
    assert len(events) == 1
    assert json.loads(events[0])["event_id"] == body["event_id"]


def test_invalid_target_is_rejected_with_reason(tmp_path):
    console, orch, _ = make_console(tmp_path)
    client = TestClient(console.app)
    r = client.post(f"/api/inject?token={console.token}",
                    json={"type": "UAV_FAILURE", "target": "UAV_999", "params": {}})
    assert r.status_code == 200
    body = r.json()
    assert body["lifecycle_state"] == "REJECTED"
    assert "Unknown target" in body["error_details"]


def test_unsupported_type_is_rejected(tmp_path):
    console, orch, _ = make_console(tmp_path)
    client = TestClient(console.app)
    r = client.post(f"/api/inject?token={console.token}", json={"type": "WIND", "target": "UAV_1", "params": {}})
    assert r.status_code == 200
    assert r.json()["lifecycle_state"] == "REJECTED"


def test_safe_stop_calls_existing_abort_path_not_motor_kill(tmp_path):
    console, orch, stop_calls = make_console(tmp_path)
    client = TestClient(console.app)
    r = client.post(f"/api/safe_stop?token={console.token}")
    assert r.status_code == 200
    assert r.json()["status"] == "SAFE_STOP_REQUESTED"
    assert stop_calls == [("OPERATOR_SAFE_STOP", "demo1 console")]
    assert orch._stop_request == "OPERATOR_SAFE_STOP"
    events = (tmp_path / "run" / "demo1" / "disturbance_events.jsonl").read_text().strip().splitlines()
    assert len(events) == 1
    row = json.loads(events[0])
    assert row["disturbance_type"] == "SAFE_STOP" and row["lifecycle_state"] == "COMPLETED"


def test_scenario_export_and_state_report_targets(tmp_path):
    console, orch, _ = make_console(tmp_path, n=10)
    client = TestClient(console.app)
    client.post(f"/api/inject?token={console.token}", json={"type": "COMMS_OUTAGE", "target": "UAV_7",
                                                             "params": {"duration_s": 5}})
    r = client.get(f"/api/scenario_export?token={console.token}")
    assert r.status_code == 200
    assert len(r.json()["events"]) == 1
    r = client.get(f"/api/state?token={console.token}")
    telemetry = r.json()["telemetry"]
    assert len(telemetry) == 10 and "UAV_10" in telemetry


def test_frame_endpoint_404_without_evidence(tmp_path):
    console, orch, _ = make_console(tmp_path)
    client = TestClient(console.app)
    r = client.get(f"/demo1/frame/UAV_1?token={console.token}")
    assert r.status_code == 404


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_real_server_starts_before_caller_proceeds_and_stops_cleanly(tmp_path):
    """CHUNK2 fix: the console must be confirmed listening before the caller (the mission) moves
    on, and stop_console must not leave uvicorn's lifespan task cancelled mid-flight (the live
    CancelledError traceback at mission shutdown)."""
    _console, orch, _ = make_console(tmp_path)
    port = _free_port()

    async def scenario():
        console, server, task = await start_console(orch, str(tmp_path / "run2"), port=port)
        assert server.started  # confirmed listening before we do anything else, same as the mission does
        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/state?token={console.token}")

        def fetch():
            with urllib.request.urlopen(req, timeout=2) as resp:
                return resp.status

        # A real blocking HTTP client in the same event loop as the server would deadlock it;
        # off-thread, like any real client would be relative to this process.
        status = await asyncio.get_running_loop().run_in_executor(None, fetch)
        assert status == 200
        await stop_console(server, task)
        assert task.done()
        assert task.exception() is None  # a clean lifespan shutdown, not a bare cancel

    asyncio.run(scenario())
