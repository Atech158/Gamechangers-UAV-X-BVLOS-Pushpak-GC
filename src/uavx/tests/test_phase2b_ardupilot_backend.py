"""
Phase 2B: single-UAV ArduPilot backend integration tests.

Covers backend selection/initialisation, manifest-based discovery, async command handling
and telemetry, and safe return-to-spawn. No SITL, Gazebo or network: the autopilot is
replaced by (a) a fake adapter for the async wrapper and (b) the REAL
ArduPilotFlightInterface driven by a fake pymavlink connection.
"""

from __future__ import annotations

import asyncio
import collections
import copy
import inspect
import json
import threading
import time
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy, local_xy_to_gps
from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
from uavx.flight.backend import FlightBackend, normalize_flight_backend
from uavx.flight.mavsdk_interface import MAVSDKInterface, UAVTelemetryState
from uavx.flight.uavsim_adapter import UAVSimVehicle
from uavx.flight.uavsim_binding import (
    apply_uavsim_manifest_to_config,
    load_uavsim_manifest,
    select_uavsim_vehicle,
)
from uavx.swarm_orchestrator import SwarmOrchestrator

DEFAULT_CONFIG = "config/default_mission.yaml"


# =============================================================================
# Fixtures / fakes
# =============================================================================

def make_manifest():
    """Synthetic manifest in the documented UAVSim schema with deliberately non-default values."""
    return {
        "schema_version": 4,
        "world": {"name": "rescue", "origin": {"latitude_deg": -35.389138, "longitude_deg": 149.219188, "elevation_m": 580.0}},
        "roi": {"size_m": [500, 500], "mission_extent_enu": [-250, 250, -250, 250]},
        "gcs": {"pose_enu": [-365.0, 0.0, 0.0, 0, 0, 0], "pads": 24},
        "targets": {"roi_count": 10},
        "vehicles": [
            {"name": "test_vehicle_b", "sysid": 7, "index": 1, "backend": "ardupilot",
             "spawn": {"enu": [-350.5, 22.0, 0.19, 0, 0, 0.04]},
             "endpoints": {"mavlink": "udp:127.0.0.1:15123"}},
            {"name": "test_vehicle_a", "sysid": 3, "index": 0, "backend": "ardupilot",
             "spawn": {"enu": [-356.0, -15.0, 0.195, 0, 0, 0.04]},
             "endpoints": {"mavlink": "udp:127.0.0.1:15111"}},
        ],
    }


def make_vehicle(**overrides):
    v = dict(name="test_vehicle_a", sysid=3, mavlink_endpoint="udp:127.0.0.1:15111",
             spawn_enu=(-356.0, -15.0, 0.195), backend="ardupilot")
    v.update(overrides)
    return UAVSimVehicle(**v)


@pytest.fixture
def config():
    return load_mission_config(DEFAULT_CONFIG)


class FakeAdapter:
    """Stands in for ArduPilotFlightInterface (same method names/signatures)."""

    def __init__(self, sysid=3):
        self.telemetry = UAVTelemetryState(uav_id="fake")
        self.telemetry.flight_mode = "GUIDED"
        self._target_system = sysid
        self.calls = []
        self.threads = set()
        self.abort = threading.Event()
        self.abort_requests = 0
        self.block_s = 0.0
        self.block_until_abort = False
        self.connect_target_system = sysid
        self.raise_in = None

    # --- abort hook (mirrors the real adapter) ---
    def request_abort(self):
        self.abort_requests += 1
        self.abort.set()

    def clear_abort(self):
        self.abort.clear()

    def _record(self, name, *args, **kwargs):
        self.calls.append((name, args, kwargs))
        self.threads.add(threading.current_thread().name)
        if self.raise_in == name:
            raise RuntimeError(f"simulated {name} failure")
        if self.block_until_abort:
            if self.abort.wait(5.0):
                raise RuntimeError("aborted")
        elif self.block_s:
            time.sleep(self.block_s)

    # --- adapter surface ---
    def connect(self, timeout_s=30.0):
        self._record("connect", timeout_s)
        self._target_system = self.connect_target_system
        return True

    def poll_telemetry(self, timeout_s=0.1):
        self.calls.append(("poll_telemetry", (timeout_s,), {}))
        return self.telemetry

    def takeoff(self, target_altitude_m=15.0, timeout_s=30.0, force_arm=False, arm_timeout_s=45.0, sim_budget_s=None):
        self._record("takeoff", target_altitude_m, timeout_s=timeout_s, force_arm=force_arm)
        return True

    def send_position_target_enu(self, east_m, north_m, up_m, yaw_deg=None):
        self._record("send_position_target_enu", east_m, north_m, up_m, yaw_deg)
        return True

    def land(self, timeout_s=60.0, disarm_on_timeout=True):
        self._record("land", timeout_s=timeout_s)
        return True

    def return_to_spawn(self, spawn_enu=None, return_alt_m=15.0, timeout_s=90.0):
        self._record("return_to_spawn", spawn_enu=spawn_enu, return_alt_m=return_alt_m, timeout_s=timeout_s)
        return True

    def return_to_spawn_guarded(self, spawn_enu=None, return_alt_m=20.0, safe_zone=None, policy=None):
        from uavx.flight.guarded_rts import RtsOutcome, RtsResult
        self._record("return_to_spawn_guarded", spawn_enu=spawn_enu, return_alt_m=return_alt_m,
                     safe_zone=safe_zone, policy=policy)
        return RtsResult(RtsOutcome.LANDED_AT_SPAWN, "fake")

    def close(self):
        self.calls.append(("close", (), {}))

    def names(self):
        return [c[0] for c in self.calls if c[0] != "poll_telemetry"]


def make_backend(adapter=None, **kwargs):
    adapter = adapter or FakeAdapter()
    backend = AsyncArduPilotBackend(make_vehicle(), uav_id="test_vehicle_a", interface=adapter,
                                    telemetry_period_s=0.02, **kwargs)
    return backend, adapter


class FakeOrchestratorBackend:
    """Replaces AsyncArduPilotBackend inside SwarmOrchestrator for selection/initialisation tests."""
    instances = []
    connect_result = True

    def __init__(self, vehicle, uav_id, return_alt_m, max_altitude_m, max_speed_mps, safe_landing_zone=None, **_phase2d):
        self.vehicle, self.uav_id = vehicle, uav_id
        self.kwargs = dict(return_alt_m=return_alt_m, max_altitude_m=max_altitude_m, max_speed_mps=max_speed_mps,
                           safe_landing_zone=safe_landing_zone)
        self.state = UAVTelemetryState(uav_id=uav_id)
        self.rts_requested = False
        self.last_error = None
        self.calls = []
        FakeOrchestratorBackend.instances.append(self)

    async def connect(self, timeout_s=30.0):
        self.calls.append(("connect", timeout_s))
        self.state.connected = self.connect_result
        return self.connect_result

    async def takeoff(self, altitude_m=15.0):
        self.calls.append(("takeoff", altitude_m))

    async def goto_location(self, lat, lon, alt, yaw_deg=0.0):
        self.calls.append(("goto_location", lat, lon, alt))

    async def hold(self):
        self.calls.append(("hold",))

    async def return_to_launch(self):
        self.calls.append(("return_to_launch",))

    async def return_to_spawn(self):
        self.calls.append(("return_to_spawn",))
        self.state.in_air = False
        return True

    async def land(self):
        self.calls.append(("land",))

    async def disconnect(self):
        self.calls.append(("disconnect",))


@pytest.fixture
def fake_orch_backend(monkeypatch):
    FakeOrchestratorBackend.instances = []
    FakeOrchestratorBackend.connect_result = True
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", FakeOrchestratorBackend)

    def _no_mavsdk(*a, **k):
        raise AssertionError("MAVSDKInterface must not be constructed for the ardupilot backend")
    monkeypatch.setattr(orch_mod, "MAVSDKInterface", _no_mavsdk)
    return FakeOrchestratorBackend


def make_orchestrator(config, tmp_path, **kwargs):
    kwargs.setdefault("sim_mode", "sitl")
    # MetricsLogger writes <output_dir>/<summary_file> on shutdown; never let it touch the repo's logs/.
    config.logging.output_dir = str(tmp_path / "metrics")
    return SwarmOrchestrator(config=config, is_smoke_test=True, custom_log_dir=str(tmp_path / "run"), **kwargs)


# =============================================================================
# 1. Backend selection and initialisation
# =============================================================================

def test_default_backend_is_legacy_mavsdk(config, tmp_path):
    assert config.flight_backend.backend == "mavsdk"
    orch = make_orchestrator(config, tmp_path, sim_mode="realtime")
    assert orch.flight_backend == "mavsdk"
    assert orch.uavsim_vehicle is None
    assert [u.id for u in orch.config.fleet] == [f"UAV_{i}" for i in range(1, 9)]


def test_backend_name_validation(config, tmp_path):
    assert normalize_flight_backend(None) == "mavsdk"
    assert normalize_flight_backend(" ArduPilot ") == "ardupilot"
    with pytest.raises(ValueError):
        normalize_flight_backend("px4-native")
    with pytest.raises(ValueError):
        make_orchestrator(config, tmp_path, flight_backend="bogus")


def test_both_backends_satisfy_flight_backend_protocol():
    backend, _ = make_backend()
    assert isinstance(backend, FlightBackend)
    for name in ("connect", "takeoff", "goto_location", "hold", "return_to_launch", "land", "disconnect"):
        assert inspect.iscoroutinefunction(getattr(MAVSDKInterface, name)), name
        assert inspect.iscoroutinefunction(getattr(AsyncArduPilotBackend, name)), name


def test_config_section_selects_ardupilot(tmp_path):
    raw = (open(DEFAULT_CONFIG, encoding="utf-8").read()
           + "\nflight_backend:\n  backend: ardupilot\n  uavsim_vehicle: 7\n  return_alt_m: 25\n")
    p = tmp_path / "mission.yaml"
    p.write_text(raw, encoding="utf-8")
    cfg = load_mission_config(p)
    assert cfg.flight_backend.backend == "ardupilot"
    assert cfg.flight_backend.uavsim_vehicle == "7"
    assert cfg.flight_backend.return_alt_m == 25.0


def test_initialize_creates_only_ardupilot_backend(config, tmp_path, fake_orch_backend):
    config.flight_backend.connect_timeout_s = 12.5
    orch = make_orchestrator(config, tmp_path, flight_backend="ardupilot",
                             uavsim_manifest=make_manifest(), uavsim_vehicle="test_vehicle_b")
    assert asyncio.run(orch.initialize()) is True
    assert list(orch.drones) == ["test_vehicle_b"]
    fake = fake_orch_backend.instances[0]
    assert fake.vehicle.sysid == 7 and fake.vehicle.mavlink_endpoint == "udp:127.0.0.1:15123"
    assert fake.calls == [("connect", 12.5)]
    assert fake.kwargs["max_speed_mps"] == config.safety.max_flight_speed_mps
    assert orch.telemetry_map["test_vehicle_b"] is fake.state


def test_connect_failure_fails_closed_without_takeoff(config, tmp_path, fake_orch_backend):
    fake_orch_backend.connect_result = False
    orch = make_orchestrator(config, tmp_path, flight_backend="ardupilot", uavsim_manifest=make_manifest())
    summary = asyncio.run(orch.run(max_duration_s=5.0))
    fake = fake_orch_backend.instances[0]
    assert ("takeoff", pytest.approx(20.0)) not in fake.calls
    assert [c[0] for c in fake.calls] == ["connect", "disconnect"]
    assert orch.drones == {}
    assert orch._termination_reason == "FLIGHT_BACKEND_CONNECT_FAILED"
    assert summary is not None


@pytest.mark.xfail(raises=AttributeError, strict=True,
                   reason="PRE-EXISTING BUG (not Phase 2B): legacy MAVSDK SITL path reads "
                          "UAVConfig.instance_id, which the dataclass does not define")
def test_legacy_mavsdk_sitl_path_still_selected(config, tmp_path, monkeypatch):
    built = []
    monkeypatch.setattr(orch_mod, "MAVSDKInterface", lambda **kw: built.append(kw))
    orch = make_orchestrator(config, tmp_path)  # default backend, sim_mode="sitl"
    asyncio.run(orch.initialize())


def test_realtime_mode_creates_no_flight_backends(config, tmp_path, monkeypatch):
    monkeypatch.setattr(orch_mod, "MAVSDKInterface", lambda **kw: pytest.fail("no MAVSDK in realtime"))
    orch = make_orchestrator(config, tmp_path, sim_mode="realtime")
    assert asyncio.run(orch.initialize()) is True
    assert orch.drones == {}


# =============================================================================
# 2. Manifest-based UAV discovery
# =============================================================================

def test_manifest_binding_uses_manifest_identity_endpoint_and_spawn(config, tmp_path):
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text(json.dumps(make_manifest()), encoding="utf-8")
    original = copy.deepcopy(config)

    orch = make_orchestrator(config, tmp_path, sim_mode="realtime", flight_backend="ardupilot",
                             uavsim_manifest=str(manifest_path), uavsim_vehicle="7")
    (uav,) = orch.config.fleet
    assert uav.id == "test_vehicle_b"
    assert uav.mavlink_sysid == 7
    assert uav.mavlink_address == "udp:127.0.0.1:15123"
    assert uav.mavlink_udp_port == 15123
    assert (uav.home_position.x, uav.home_position.y, uav.home_position.z) == (-350.5, 22.0, 0.19)
    assert (orch.config.gcs.local_x_m, orch.config.gcs.local_y_m) == (-365.0, 0.0)
    assert orch.config.mesh.gcs_pos[:2] == (-365.0, 0.0)
    gf = orch.config.safety.geofence
    assert gf.min_x_m <= -365.0 and gf.max_x_m >= 250.0 and gf.min_y_m <= -250.0 and gf.max_y_m >= 250.0
    # The caller's config object is not mutated by the binding.
    assert [u.id for u in config.fleet] == [u.id for u in original.fleet]
    assert config.gcs.local_x_m == original.gcs.local_x_m


def test_initial_telemetry_starts_at_manifest_spawn(config, tmp_path):
    orch = make_orchestrator(config, tmp_path, sim_mode="realtime", flight_backend="ardupilot",
                             uavsim_manifest=make_manifest())
    asyncio.run(orch.initialize())
    t = orch.telemetry_map["test_vehicle_a"]
    assert (t.local_x_m, t.local_y_m) == (-356.0, -15.0)
    x, y = gps_to_local_xy(t.latitude_deg, t.longitude_deg)
    assert x == pytest.approx(-356.0, abs=1e-6) and y == pytest.approx(-15.0, abs=1e-6)


def test_vehicle_selection_rules():
    m = load_uavsim_manifest(make_manifest())
    assert select_uavsim_vehicle(m).name == "test_vehicle_a"          # lowest manifest index
    assert select_uavsim_vehicle(m, "test_vehicle_b").sysid == 7      # by name
    assert select_uavsim_vehicle(m, 3).name == "test_vehicle_a"       # by sysid
    with pytest.raises(ValueError, match="not found"):
        select_uavsim_vehicle(m, "ghost")


@pytest.mark.parametrize("mutate,match", [
    (lambda v: v["endpoints"].pop("mavlink"), "no MAVLink endpoint"),
    (lambda v: v.__setitem__("sysid", 0), "invalid sysid"),
])
def test_unsafe_manifest_entries_rejected(mutate, match):
    raw = make_manifest()
    mutate(raw["vehicles"][1])
    with pytest.raises(ValueError, match=match):
        select_uavsim_vehicle(load_uavsim_manifest(raw), "test_vehicle_a")


def test_empty_or_missing_manifest_fails_fast(config, tmp_path):
    with pytest.raises(ValueError, match="no vehicles"):
        select_uavsim_vehicle(load_uavsim_manifest({"vehicles": []}))
    with pytest.raises(FileNotFoundError):
        make_orchestrator(config, tmp_path, flight_backend="ardupilot",
                          uavsim_manifest=str(tmp_path / "absent.json"))


def test_binding_without_gcs_or_roi_keeps_config_and_covers_spawn(config):
    raw = make_manifest()
    raw.pop("gcs")
    raw.pop("roi")
    m = load_uavsim_manifest(raw)
    cfg = apply_uavsim_manifest_to_config(config, m, select_uavsim_vehicle(m))
    assert cfg.gcs.local_x_m == config.gcs.local_x_m
    gf = cfg.safety.geofence
    assert gf.min_x_m <= -356.0 <= gf.max_x_m and gf.min_y_m <= -15.0 <= gf.max_y_m


# =============================================================================
# 3. Async command handling and telemetry
# =============================================================================

def test_blocking_command_runs_off_the_event_loop():
    async def scenario():
        backend, adapter = make_backend()
        adapter.block_s = 0.6
        ticks = 0

        async def ticker():
            nonlocal ticks
            while True:
                ticks += 1
                await asyncio.sleep(0.02)

        t = asyncio.create_task(ticker())
        ok = await backend.takeoff(15.0)
        t.cancel()
        return ok, ticks, adapter

    ok, ticks, adapter = asyncio.run(scenario())
    assert ok is True
    assert ticks >= 15, f"event loop starved during blocking takeoff (ticks={ticks})"
    assert all(name.startswith("mavlink-test_vehicle_a") for name in adapter.threads)
    name, args, kwargs = adapter.calls[0]
    assert name == "takeoff" and args == (15.0,) and kwargs["force_arm"] is False


def test_cancellation_aborts_worker_and_releases_link():
    async def scenario():
        backend, adapter = make_backend()
        adapter.block_until_abort = True
        task = asyncio.create_task(backend.takeoff(15.0))
        await asyncio.sleep(0.2)
        t0 = time.monotonic()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        cancel_latency = time.monotonic() - t0
        error_after_cancel = backend.last_error
        adapter.block_until_abort = False
        follow_up = await backend.goto_location(*local_xy_to_gps(-300.0, 0.0), 20.0)
        return cancel_latency, error_after_cancel, follow_up, adapter

    latency, error_after_cancel, follow_up, adapter = asyncio.run(scenario())
    assert latency < 1.0
    assert adapter.abort_requests == 1
    assert error_after_cancel == "takeoff: cancelled"
    assert follow_up is True, "link lock must be released after cancellation"


def test_timeout_and_exceptions_are_reported():
    async def scenario():
        backend, adapter = make_backend()
        adapter.block_until_abort = True
        timed_out = await backend._command("slow_op", adapter.land, deadline_s=0.2)
        timeout_err = backend.last_error
        adapter.block_until_abort = False
        adapter.raise_in = "land"
        failed = await backend.land()
        return timed_out, timeout_err, failed, backend.last_error, adapter

    timed_out, timeout_err, failed, err, adapter = asyncio.run(scenario())
    assert timed_out is False and "timed out" in timeout_err and adapter.abort_requests == 1
    assert failed is False and "RuntimeError" in err and "simulated land failure" in err


def test_connect_refuses_sysid_mismatch():
    async def scenario():
        backend, adapter = make_backend(FakeAdapter(sysid=3))
        adapter.connect_target_system = 99
        ok = await backend.connect(timeout_s=1.0)
        return ok, backend, adapter

    ok, backend, adapter = asyncio.run(scenario())
    assert ok is False
    assert "SYSID_MISMATCH" in backend.last_error
    assert "close" in [c[0] for c in adapter.calls]
    assert backend.state.connected is False


def test_telemetry_is_projected_into_orchestrator_frame():
    async def scenario():
        backend, adapter = make_backend()
        tel = adapter.telemetry
        tel.local_x_m, tel.local_y_m, tel.local_z_m = -320.0, 12.0, 18.0
        tel.relative_altitude_m = 18.0
        tel.latitude_deg, tel.longitude_deg, tel.absolute_altitude_m = -35.3893, 149.2154, 598.0
        tel.battery_percentage, tel.in_air, tel.armed = 87.0, True, True
        assert await backend.connect(timeout_s=1.0)
        await asyncio.sleep(0.1)  # let the telemetry loop poll + sync
        polls = sum(1 for c in adapter.calls if c[0] == "poll_telemetry")
        await backend.disconnect()
        return backend, polls

    backend, polls = asyncio.run(scenario())
    s = backend.state
    assert polls >= 2
    assert gps_to_local_xy(s.latitude_deg, s.longitude_deg) == pytest.approx((-320.0, 12.0), abs=1e-6)
    assert backend.true_geo == (-35.3893, 149.2154, 598.0)
    assert (s.local_x_m, s.relative_altitude_m, s.battery_percentage, s.in_air) == (-320.0, 18.0, 87.0, True)
    hx, hy = gps_to_local_xy(s.home_latitude_deg, s.home_longitude_deg)
    assert (hx, hy) == pytest.approx((-356.0, -15.0), abs=1e-6) and s.home_is_valid


def test_orchestrator_connected_flag_is_not_overwritten_by_sync():
    backend, adapter = make_backend()
    backend.state.connected = False      # e.g. orchestrator-simulated failure
    adapter.telemetry.connected = True
    backend._sync_state()
    assert backend.state.connected is False


def test_goto_converts_frame_and_clamps_altitude():
    async def scenario():
        backend, adapter = make_backend(max_altitude_m=100.0)
        lat, lon = local_xy_to_gps(-300.0, 10.0)
        for alt in (25.0, 488.0 + 25.0, 150.0, 1.0):
            assert await backend.goto_location(lat, lon, alt) is True
        return [c for c in adapter.calls if c[0] == "send_position_target_enu"]

    sends = asyncio.run(scenario())
    assert [round(c[1][2], 6) for c in sends] == [25.0, 25.0, 100.0, 5.0]
    east, north, _, yaw = sends[0][1]
    assert (east, north) == pytest.approx((-300.0, 10.0), abs=1e-6)
    assert yaw is None


def test_guidance_refused_outside_guided_mode():
    async def scenario():
        backend, adapter = make_backend()
        adapter.telemetry.flight_mode = "LAND"
        backend._sync_state()
        r1 = await backend.goto_location(*local_xy_to_gps(-300.0, 0.0), 20.0)
        r2 = await backend.hold()
        return r1, r2, adapter

    r1, r2, adapter = asyncio.run(scenario())
    assert (r1, r2) == (False, False)
    assert "send_position_target_enu" not in adapter.names()


# =============================================================================
# 4. Safe return-to-spawn
# =============================================================================

def test_return_to_launch_is_explicit_return_to_spawn_and_latches():
    async def scenario():
        backend, adapter = make_backend(return_alt_m=22.0)
        backend._sync_state()
        started = await backend.return_to_launch()
        assert backend.rts_requested is True
        done = await backend.return_to_spawn()          # waits on the same task
        late_goto = await backend.goto_location(*local_xy_to_gps(-200.0, 0.0), 20.0)
        late_hold = await backend.hold()
        return started, done, late_goto, late_hold, adapter

    started, done, late_goto, late_hold, adapter = asyncio.run(scenario())
    assert started is True and done is True
    rts_calls = [c for c in adapter.calls if c[0] == "return_to_spawn_guarded"]  # Phase 2C: guarded procedure
    assert len(rts_calls) == 1, "return-to-spawn must start exactly once"
    assert "return_to_spawn" not in adapter.names(), "legacy land-in-place-on-timeout routine must not be used"
    kwargs = rts_calls[0][2]
    assert kwargs["spawn_enu"] == (-356.0, -15.0, 0.195)
    assert kwargs["return_alt_m"] == 22.0
    assert (late_goto, late_hold) == (False, False)
    assert "send_position_target_enu" not in adapter.names()


def test_shutdown_returns_ardupilot_vehicle_to_spawn_not_land_in_place(config, tmp_path, fake_orch_backend):
    orch = make_orchestrator(config, tmp_path, flight_backend="ardupilot", uavsim_manifest=make_manifest())
    assert asyncio.run(orch.initialize())
    fake = fake_orch_backend.instances[0]
    fake.state.in_air = True
    asyncio.run(orch.shutdown())
    names = [c[0] for c in fake.calls]
    assert "return_to_spawn" in names and "land" not in names
    assert names[-1] == "disconnect"


# ---- REAL ArduPilotFlightInterface driven by a fake pymavlink connection ----

pytest.importorskip("pymavlink")
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface, FlightOperationAborted  # noqa: E402

MODES = {"STABILIZE": 0, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9, "SMART_RTL": 21}


class FakeMavConnection:
    """Minimal pymavlink connection: mode switching, arming state and instant position moves."""

    def __init__(self, enu=(-200.0, 30.0, 20.0), mode="GUIDED", armed=True, confirm_modes=True):
        self.flightmode = mode
        self.armed = armed
        self.confirm_modes = confirm_modes
        self.mode_requests = []
        self.setpoints = []
        self.commands = []
        self.inbox = collections.deque()
        self._push_position(*enu)
        self.mav = SimpleNamespace(command_long_send=self._command_long_send,
                                   set_position_target_local_ned_send=self._setpoint_send)

    def _push(self, mtype, **fields):
        self.inbox.append(SimpleNamespace(get_type=lambda t=mtype: t, **fields))

    def _push_position(self, east, north, up):
        self._push("LOCAL_POSITION_NED", x=north, y=east, z=-up, vx=0.0, vy=0.0, vz=0.0)

    def mode_mapping(self):
        return dict(MODES)

    def set_mode(self, mode_id):
        name = next(k for k, v in MODES.items() if v == mode_id)
        self.mode_requests.append(name)
        if self.confirm_modes:
            self.flightmode = name
            if name == "LAND":
                self.armed = False
            self._push("HEARTBEAT")

    def motors_armed(self):
        return self.armed

    def recv_match(self, blocking=False):
        return self.inbox.popleft() if self.inbox else None

    def _command_long_send(self, *args):
        self.commands.append(args)

    def _setpoint_send(self, *args):
        self.setpoints.append(args)
        north, east, down = args[5], args[6], args[7]
        self._push_position(east, north, -down)

    def close(self):
        pass


def test_real_adapter_return_to_spawn_never_uses_native_rtl():
    async def scenario():
        backend = AsyncArduPilotBackend(make_vehicle(), uav_id="test_vehicle_a", return_alt_m=20.0)
        conn = FakeMavConnection(enu=(-200.0, 30.0, 25.0), mode="GUIDED")
        conn._push("HEARTBEAT")  # Phase 2C: the guarded procedure requires a confirmed armed state
        backend.iface._conn, backend.iface._connected = conn, True
        backend.iface.poll_telemetry()
        ok = await backend.return_to_spawn()
        return ok, conn

    ok, conn = asyncio.run(scenario())
    assert ok is True
    assert "RTL" not in conn.mode_requests and "SMART_RTL" not in conn.mode_requests
    assert conn.mode_requests[-1] == "LAND"
    first = conn.setpoints[0]  # transit setpoint: NED north=spawn_y, east=spawn_x, down=-return_alt
    assert (first[5], first[6], first[7]) == pytest.approx((-15.0, -356.0, -20.0))
    assert all(cmd[2] != 20 for cmd in conn.commands), "MAV_CMD_NAV_RETURN_TO_LAUNCH (20) must never be sent"


def test_real_adapter_abort_interrupts_blocking_loop():
    iface = ArduPilotFlightInterface(uav_id="abort_test", sysid=3, mavlink_endpoint="udp:127.0.0.1:15111",
                                     spawn_enu=(-356.0, -15.0, 0.195))
    iface._conn = FakeMavConnection(mode="STABILIZE", confirm_modes=False)  # GUIDED never confirmed
    threading.Timer(0.2, iface.request_abort).start()
    t0 = time.monotonic()
    with pytest.raises(FlightOperationAborted):
        iface.set_mode("GUIDED", timeout_s=15.0)
    assert time.monotonic() - t0 < 1.0


def test_real_adapter_single_setpoint_mapping():
    iface = ArduPilotFlightInterface(uav_id="sp_test", sysid=3, mavlink_endpoint="udp:127.0.0.1:15111")
    conn = FakeMavConnection()
    iface._conn = conn
    assert iface.send_position_target_enu(-300.0, 10.0, 25.0) is True
    sp = conn.setpoints[-1]
    assert (sp[5], sp[6], sp[7]) == (10.0, -300.0, -25.0)
    from pymavlink import mavutil
    assert sp[4] & mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
