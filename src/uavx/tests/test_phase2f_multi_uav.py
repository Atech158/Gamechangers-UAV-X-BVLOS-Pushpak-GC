"""Phase 2F (progressive multi-UAV), Stage 1: per-vehicle MAVLink isolation. Mocked tests only, no simulator."""

from types import SimpleNamespace

from uavx.flight.ardupilot_interface import ArduPilotFlightInterface


def _hb(sysid, comp=1):
    return SimpleNamespace(get_srcSystem=lambda: sysid, get_srcComponent=lambda: comp, get_type=lambda: "HEARTBEAT")


class _Conn:
    """Minimal pymavlink stand-in: serves queued heartbeats, then queued messages."""

    def __init__(self, heartbeats=(), messages=()):
        self.hbs, self.msgs = list(heartbeats), list(messages)
        self.flightmode, self.target_system, self.target_component = "STABILIZE", 0, 0

    def wait_heartbeat(self, timeout=None):
        return self.hbs.pop(0) if self.hbs else None

    def recv_match(self, blocking=False, **_):
        return self.msgs.pop(0) if self.msgs else None

    def motors_armed(self):
        return False


def _iface(monkeypatch, conn, sysid=2):
    import uavx.flight.ardupilot_interface as mod
    monkeypatch.setattr(mod.mavutil, "mavlink_connection", lambda *a, **k: conn)
    return ArduPilotFlightInterface(uav_id=f"v{sysid}", sysid=sysid, mavlink_endpoint="udp:127.0.0.1:14660")


def test_connect_ignores_foreign_heartbeats_and_binds_to_own_sysid(monkeypatch):
    conn = _Conn([_hb(1), _hb(255, 190), _hb(2, 0), _hb(2, 1)])
    iface = _iface(monkeypatch, conn, sysid=2)
    assert iface.connect(timeout_s=2.0) is True
    assert (iface._target_system, iface._target_component) == (2, 1)
    assert (conn.target_system, conn.target_component) == (2, 1)
    assert sorted(iface.foreign_heartbeats) == [(1, 1), (2, 0), (255, 190)]


def test_connect_fails_closed_when_only_other_vehicles_answer(monkeypatch):
    iface = _iface(monkeypatch, _Conn([_hb(1), _hb(3)]), sysid=2)
    assert iface.connect(timeout_s=0.5) is False
    assert iface.connect_error == "SYSID_MISMATCH"
    assert iface._target_system == 2  # never retargeted to a foreign vehicle


def test_connect_timeout_without_any_heartbeat(monkeypatch):
    iface = _iface(monkeypatch, _Conn([]), sysid=2)
    assert iface.connect(timeout_s=0.2) is False
    assert iface.connect_error == "TIMEOUT"


def test_poll_drops_other_vehicles_telemetry():
    iface = ArduPilotFlightInterface(uav_id="v2", sysid=2, mavlink_endpoint="udp:127.0.0.1:14660")
    pos = lambda sysid, north: SimpleNamespace(get_srcSystem=lambda: sysid, get_type=lambda: "LOCAL_POSITION_NED",
                                              x=north, y=5.0, z=-3.0, vx=0.0, vy=0.0, vz=0.0, time_boot_ms=1000)
    iface._conn = _Conn(messages=[pos(1, 99.0), pos(2, 7.0), pos(3, -50.0)])
    iface._connected = True
    t = iface.poll_telemetry(timeout_s=0.2)
    assert t.local_y_m == 7.0 and t.local_x_m == 5.0
    assert iface.foreign_messages == 2


# =============================================================================
# Phase 2F-1a: multi-vehicle binding, fleet connection check, takeoff gate, isolation. Mocked only.
# =============================================================================

import asyncio
import random

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.config import load_mission_config
from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
from uavx.flight.mavsdk_interface import UAVTelemetryState
from uavx.flight.uavsim_binding import (MAX_FLEET_VEHICLES, load_uavsim_manifest, parse_vehicle_selection,
                                        select_uavsim_vehicles)
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.timebase import FleetSimSource, MissionClock

FLEET_SIZES = (2, 4, 6)


def fleet_manifest(n=6, overrides=None):
    """Synthetic manifest in the documented UAVSim schema: vehicle i -> sysid i+1, port 14650+10i, pads 6 m apart."""
    vehicles = []
    for i in range(n):
        v = {"name": f"ardupilot_iris_gimbal_{i}", "sysid": i + 1, "index": i, "backend": "ardupilot",
             "spawn": {"enu": [-356.0, -15.0 + 6.0 * i, 0.195, 0, 0, 0.04]},
             "endpoints": {"mavlink": f"udp:127.0.0.1:{14650 + 10 * i}"}}
        v.update((overrides or {}).get(i, {}))
        vehicles.append(v)
    return {"schema_version": 4,
            "world": {"name": "rescue", "origin": {"latitude_deg": -35.389138, "longitude_deg": 149.219188,
                                                   "elevation_m": 580.0}},
            "roi": {"size_m": [500, 500], "mission_extent_enu": [-250, 250, -250, 250]},
            "gcs": {"pose_enu": [-365.0, 0.0, 0.0, 0, 0, 0], "pads": 24},
            "vehicles": vehicles}


class FleetFakeBackend:
    """Stands in for AsyncArduPilotBackend. Behaviour per sysid is set through class attributes."""
    instances = []
    connect_behaviour = {}   # sysid -> True | False | "mismatch" | "timeout" | "raise"
    takeoff_result = {}      # sysid -> bool

    def __init__(self, vehicle, uav_id, **_kwargs):
        self.vehicle, self.uav_id = vehicle, uav_id
        self.iface = SimpleNamespace(_target_system=int(vehicle.sysid), sysid=int(vehicle.sysid))
        self.state = UAVTelemetryState(uav_id=uav_id)
        # Sit on the manifest pad, disarmed, like SITL before arm. Launch now
        # fail-closes if the live position is not confirmed on the pad.
        self.state.local_x_m = float(vehicle.spawn_enu[0])
        self.state.local_y_m = float(vehicle.spawn_enu[1])
        self.state.relative_altitude_m = 0.0
        self.state.armed = False
        self.last_error, self.calls, self.rts_requested, self.sim_time_s = None, [], False, None
        FleetFakeBackend.instances.append(self)

    async def connect(self, timeout_s=30.0):
        self.calls.append(("connect",))
        b = self.connect_behaviour.get(int(self.vehicle.sysid), True)
        if b == "raise":
            raise ConnectionError("socket closed")
        if b == "timeout":
            raise asyncio.TimeoutError()
        if b == "mismatch":
            self.iface._target_system = 99  # a stand-in that "connected" to the wrong vehicle
            return True
        if b is False:
            self.last_error = "connect: TIMEOUT no heartbeat"
        self.state.connected = bool(b)
        return bool(b)

    async def takeoff(self, altitude_m=15.0):
        self.calls.append(("takeoff", altitude_m))
        ok = self.takeoff_result.get(int(self.vehicle.sysid), True)
        if ok is True:  # realistic success: armed, airborne at the commanded altitude, over its own pad
            self.state.armed, self.state.in_air, self.state.relative_altitude_m = True, True, float(altitude_m)
            self.state.local_x_m, self.state.local_y_m = self.vehicle.spawn_enu[0], self.vehicle.spawn_enu[1]
        return ok

    async def land(self):
        self.calls.append(("land",))
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
        return True

    async def hold(self):
        self.calls.append(("hold",))

    async def disconnect(self):
        self.calls.append(("disconnect",))

    def names(self):
        return [c[0] for c in self.calls]


@pytest.fixture
def fleet_fake(monkeypatch):
    FleetFakeBackend.instances, FleetFakeBackend.connect_behaviour, FleetFakeBackend.takeoff_result = [], {}, {}
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", FleetFakeBackend)
    monkeypatch.setattr(orch_mod, "MAVSDKInterface",
                        lambda *a, **k: (_ for _ in ()).throw(AssertionError("no MAVSDK on the ardupilot path")))
    return FleetFakeBackend


@pytest.fixture
def cfg():
    return load_mission_config("config/default_mission.yaml")


def make_orch(cfg, tmp_path, n=None, manifest=None, min_connected=None, **kw):
    cfg.logging.output_dir = str(tmp_path / "metrics")
    if min_connected is not None:
        cfg.flight_backend.min_connected_vehicles = min_connected
    return SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             flight_backend="ardupilot", uavsim_manifest=manifest or fleet_manifest(),
                             uavsim_vehicles=n, **kw)


def by_id(fake):
    return {b.uav_id: b for b in fake.instances}


# ----------------------------------------------------------------------------- selection and binding

@pytest.mark.parametrize("n", FLEET_SIZES)
def test_count_selection_binds_unique_identities(cfg, tmp_path, n):
    orch = make_orch(cfg, tmp_path, n=n)
    fleet = orch.config.fleet
    assert [u.id for u in fleet] == [f"ardupilot_iris_gimbal_{i}" for i in range(n)]
    assert [u.mavlink_sysid for u in fleet] == list(range(1, n + 1))
    assert [u.mavlink_udp_port for u in fleet] == [14650 + 10 * i for i in range(n)]
    assert [u.home_position.y for u in fleet] == [-15.0 + 6.0 * i for i in range(n)]
    assert len({u.mavlink_sysid for u in fleet}) == n
    assert [v.name for v in orch.uavsim_vehicles] == [u.id for u in fleet]
    gf = orch.config.safety.geofence
    assert all(gf.min_y_m <= u.home_position.y <= gf.max_y_m for u in fleet)


def test_name_and_sysid_selection_keep_given_order():
    m = load_uavsim_manifest(fleet_manifest())
    assert [v.sysid for v in select_uavsim_vehicles(m, "ardupilot_iris_gimbal_3,ardupilot_iris_gimbal_1")] == [4, 2]
    assert [v.sysid for v in select_uavsim_vehicles(m, ["6", "5"])] == [6, 5]
    assert parse_vehicle_selection("4") == 4 and parse_vehicle_selection(" ") is None
    assert parse_vehicle_selection("1,2") == ["1", "2"]


@pytest.mark.parametrize("selection, message", [
    (15, "at most 14"), ("1,2,3,4,5,6,7,8,9,10,11,12,13,14,15", "at most 14"), (0, "at least 1"),
    ("1,1", "repeats"), ("ardupilot_iris_gimbal_9", "not found"),
])
def test_invalid_selections_rejected(selection, message):
    m = load_uavsim_manifest(fleet_manifest(n=8))
    with pytest.raises(ValueError, match=message):
        select_uavsim_vehicles(m, selection)
    assert MAX_FLEET_VEHICLES == 14


def test_count_beyond_manifest_rejected():
    with pytest.raises(ValueError, match="lists only 2"):
        select_uavsim_vehicles(load_uavsim_manifest(fleet_manifest(n=2)), 4)


@pytest.mark.parametrize("override, what", [
    ({1: {"sysid": 1}}, "Duplicate sysid"),
    ({1: {"endpoints": {"mavlink": "udp:127.0.0.1:14650"}}}, "Duplicate MAVLink endpoint"),
    ({1: {"name": "ardupilot_iris_gimbal_0"}}, "Duplicate name"),
])
def test_duplicate_identities_rejected_before_any_connection(cfg, tmp_path, fleet_fake, override, what):
    with pytest.raises(ValueError, match=what):
        make_orch(cfg, tmp_path, n=4, manifest=fleet_manifest(n=4, overrides=override))
    assert fleet_fake.instances == []  # nothing was ever connected


def test_invalid_sysid_rejected(cfg, tmp_path):
    with pytest.raises(ValueError, match="invalid sysid"):
        make_orch(cfg, tmp_path, n=2, manifest=fleet_manifest(n=2, overrides={1: {"sysid": 300}}))


def test_single_uav_mode_unchanged(cfg, tmp_path, fleet_fake):
    orch = make_orch(cfg, tmp_path, n=None)
    assert [u.id for u in orch.config.fleet] == ["ardupilot_iris_gimbal_0"]
    assert orch.uavsim_vehicles == [orch.uavsim_vehicle]
    assert asyncio.run(orch.initialize()) is True
    assert list(orch.drones) == ["ardupilot_iris_gimbal_0"] and orch.fleet_connection_verified


# ----------------------------------------------------------------------------- fleet connection check

@pytest.mark.parametrize("n", FLEET_SIZES)
def test_all_vehicles_connected_and_verified(cfg, tmp_path, fleet_fake, n):
    orch = make_orch(cfg, tmp_path, n=n)
    assert asyncio.run(orch.initialize()) is True
    assert orch.fleet_connection_verified
    assert len(orch.drones) == n and set(orch.fleet_connection_report.values()) == {"OK"}
    for u_id, backend in orch.drones.items():
        assert backend.uav_id == u_id and backend.vehicle.name == u_id      # own vehicle, own sysid, own port
        assert orch.telemetry_map[u_id] is backend.state
        assert u_id in orch.failsafe_supervisors
    assert len({b.vehicle.mavlink_endpoint for b in orch.drones.values()}) == n


@pytest.mark.parametrize("n", FLEET_SIZES)
@pytest.mark.parametrize("fault", [False, "mismatch", "timeout", "raise"])
def test_any_vehicle_failing_blocks_every_takeoff_by_default(cfg, tmp_path, fleet_fake, n, fault):
    fleet_fake.connect_behaviour = {n: fault}   # the last vehicle: missing heartbeat, wrong sysid, timeout, error
    orch = make_orch(cfg, tmp_path, n=n)
    asyncio.run(orch.run(max_duration_s=5.0))
    assert orch._termination_reason == "FLIGHT_BACKEND_CONNECT_FAILED"
    assert not orch.fleet_connection_verified and orch.drones == {}
    for b in fleet_fake.instances:
        assert "takeoff" not in b.names(), b.uav_id
        assert b.names()[-1] == "disconnect"            # every link closed, including the healthy ones
    bad = f"ardupilot_iris_gimbal_{n - 1}"
    assert orch.fleet_connection_report[bad].startswith("FAILED")
    assert all(v == "OK" for k, v in orch.fleet_connection_report.items() if k != bad)
    if fault == "mismatch":
        assert "SYSID_MISMATCH expected" in orch.fleet_connection_report[bad]


@pytest.mark.parametrize("n", FLEET_SIZES)
def test_partial_fleet_isolates_failed_vehicle_only(cfg, tmp_path, fleet_fake, n):
    fleet_fake.connect_behaviour = {2: False}       # vehicle sysid 2 never sends a heartbeat
    orch = make_orch(cfg, tmp_path, n=n, min_connected=n - 1)
    assert asyncio.run(orch.initialize()) is True
    bad = "ardupilot_iris_gimbal_1"
    assert bad not in orch.drones and bad in orch.failed_nodes
    assert orch.vehicle_outcomes == {bad: "CONNECT_FAILED"}
    assert by_id(fleet_fake)[bad].names() == ["connect", "disconnect"]
    asyncio.run(orch.takeoff_fleet())
    for u_id, b in by_id(fleet_fake).items():
        assert ("takeoff" in b.names()) == (u_id != bad)
    assert not orch.telemetry_map[bad].in_air       # no simulated "airborne" telemetry for the isolated vehicle
    assert orch._termination_reason != "TAKEOFF_FAILED"


def test_partial_fleet_below_minimum_fails_closed(cfg, tmp_path, fleet_fake):
    fleet_fake.connect_behaviour = {1: False, 2: "timeout", 3: "mismatch"}
    orch = make_orch(cfg, tmp_path, n=6, min_connected=4)
    assert asyncio.run(orch.initialize()) is False
    assert orch.drones == {} and all("takeoff" not in b.names() for b in fleet_fake.instances)


# ----------------------------------------------------------------------------- takeoff gate

@pytest.mark.parametrize("n", FLEET_SIZES)
def test_no_takeoff_command_before_fleet_check(cfg, tmp_path, fleet_fake, n):
    orch = make_orch(cfg, tmp_path, n=n)
    # Backends exist (as if connected by someone else) but the fleet check never ran.
    orch.drones = {u.id: FleetFakeBackend(next(v for v in orch.uavsim_vehicles if v.name == u.id), u.id)
                   for u in orch.config.fleet}
    asyncio.run(orch.takeoff_fleet())
    assert orch._termination_reason == "FLEET_NOT_VERIFIED"
    assert all("takeoff" not in b.names() for b in fleet_fake.instances)


@pytest.mark.parametrize("n", (4, 6))
def test_one_failed_takeoff_lands_and_isolates_only_that_vehicle(cfg, tmp_path, fleet_fake, n):
    fleet_fake.takeoff_result = {3: False}
    orch = make_orch(cfg, tmp_path, n=n)
    assert asyncio.run(orch.initialize()) is True
    asyncio.run(orch.takeoff_fleet())
    bad = "ardupilot_iris_gimbal_2"
    assert orch.vehicle_outcomes == {bad: "TAKEOFF_FAILED"} and bad in orch.failed_nodes
    assert by_id(fleet_fake)[bad].names()[-1] == "land"
    assert orch._termination_reason != "TAKEOFF_FAILED"
    assert len(orch._active_vehicle_ids()) == n - 1


def test_all_takeoffs_failing_still_aborts(cfg, tmp_path, fleet_fake):
    fleet_fake.takeoff_result = {1: False, 2: False}
    orch = make_orch(cfg, tmp_path, n=2)
    assert asyncio.run(orch.initialize()) is True
    asyncio.run(orch.takeoff_fleet())
    assert orch._termination_reason == "TAKEOFF_FAILED"


# ----------------------------------------------------------------------------- in-flight loss of one vehicle

def _with_failsafe_outcomes(orch, monkeypatch, outcomes):
    for d in orch.drones.values():
        d.rx_age_s = lambda kind: 0.0

    async def fake_vehicle_tick(u_id, drone, supervisor, sim_s, wall):
        return outcomes.get(u_id)
    monkeypatch.setattr(orch, "_failsafe_tick_vehicle", fake_vehicle_tick)


@pytest.mark.parametrize("n", FLEET_SIZES)
def test_one_vehicle_lost_in_flight_does_not_end_mission(cfg, tmp_path, fleet_fake, monkeypatch, n):
    orch = make_orch(cfg, tmp_path, n=n)
    assert asyncio.run(orch.initialize()) is True
    lost = "ardupilot_iris_gimbal_0"           # the first vehicle, which used to drive the mission clock
    outcomes = {lost: "RETURN_TO_SPAWN_TELEMETRY_LOST"}
    _with_failsafe_outcomes(orch, monkeypatch, outcomes)
    assert asyncio.run(orch._failsafe_tick(1.0)) is None
    assert orch.vehicle_outcomes == {lost: "RETURN_TO_SPAWN_TELEMETRY_LOST"}
    assert lost in orch.failed_nodes and lost not in orch._active_vehicle_ids()
    # Later ticks never evaluate (or command) the isolated vehicle again.
    outcomes[lost] = "SHOULD_NOT_BE_SEEN"
    assert asyncio.run(orch._failsafe_tick(2.0)) is None
    assert orch.vehicle_outcomes[lost] == "RETURN_TO_SPAWN_TELEMETRY_LOST"
    # The mission ends only when the last active vehicle is done.
    outcomes.update({u: "RETURN_TO_SPAWN_COMPLETE" for u in orch._active_vehicle_ids()})
    assert asyncio.run(orch._failsafe_tick(3.0)) == "RETURN_TO_SPAWN_COMPLETE"


def test_single_vehicle_failsafe_still_ends_mission(cfg, tmp_path, fleet_fake, monkeypatch):
    orch = make_orch(cfg, tmp_path, n=None)
    assert asyncio.run(orch.initialize()) is True
    _with_failsafe_outcomes(orch, monkeypatch, {"ardupilot_iris_gimbal_0": "FAILSAFE_FORCED_LANDING"})
    assert asyncio.run(orch._failsafe_tick(1.0)) == "FAILSAFE_FORCED_LANDING"
    assert orch.vehicle_outcomes == {}   # single-UAV path unchanged: no isolation bookkeeping


@pytest.mark.parametrize("n", FLEET_SIZES)
def test_mission_clock_survives_loss_of_first_vehicle(cfg, tmp_path, fleet_fake, n):
    orch = make_orch(cfg, tmp_path, n=n)
    assert asyncio.run(orch.initialize()) is True
    drones = list(orch.drones.values())
    for i, d in enumerate(drones):
        d.sim_time_s = 100.0 + 7.0 * i          # different boot offsets per vehicle
    clock = orch._build_mission_clock()
    clock.start()
    for d in drones:
        d.sim_time_s += 5.0
    clock.update()
    assert clock.sim_elapsed_s == pytest.approx(5.0)
    drones[0].sim_time_s = None                  # first vehicle goes silent
    for d in drones[1:]:
        d.sim_time_s += 3.0
    clock.update()
    assert clock.sim_elapsed_s == pytest.approx(8.0)
    orch._isolate_vehicle(drones[0].uav_id, "LINK_LOST")
    for d in drones[1:]:
        d.sim_time_s += 2.0
    clock.update()
    assert clock.sim_elapsed_s == pytest.approx(10.0) and not clock.is_stalled


def test_fleet_sim_source_ignores_rewinds_and_waits_for_first_sample():
    samples = {"a": None, "b": None}
    src = FleetSimSource(lambda: dict(samples))
    assert src() is None
    samples.update(a=50.0, b=10.0)
    assert src() == 0.0
    samples.update(a=51.0, b=11.0)
    assert src() == pytest.approx(1.0)       # lockstep: advance once, not twice
    samples.update(a=2.0, b=12.0)            # a rebooted
    assert src() == pytest.approx(2.0)
    samples.update(a=3.5, b=None)
    assert src() == pytest.approx(3.5)
    clock = MissionClock(sim_source=src)
    clock.start()
    assert clock.uses_sim_time


# ----------------------------------------------------------------------------- command/telemetry isolation (real classes)

@pytest.mark.parametrize("n", FLEET_SIZES)
def test_real_backends_get_their_own_sysid_and_endpoint(n):
    m = load_uavsim_manifest(fleet_manifest(n=n))
    backends = [AsyncArduPilotBackend(v, uav_id=v.name, return_alt_m=20.0, max_altitude_m=60.0, max_speed_mps=5.0)
                for v in select_uavsim_vehicles(m, n)]
    assert [b.iface.sysid for b in backends] == list(range(1, n + 1))
    assert [b.iface._target_system for b in backends] == list(range(1, n + 1))
    assert len({b.iface._conn_str for b in backends}) == n


@pytest.mark.parametrize("n", FLEET_SIZES)
def test_cross_talk_every_interface_binds_and_polls_only_its_own_vehicle(monkeypatch, n):
    """Worst case: every link hears every vehicle (shuffled), plus MAVProxy/GCS heartbeats."""
    import uavx.flight.ardupilot_interface as mod
    rng = random.Random(1308)
    conns = {}

    def factory(conn_str, **_):
        conns[conn_str] = _Conn(heartbeats=rng.sample([_hb(s) for s in range(1, n + 1)] + [_hb(255, 190)], n + 1))
        return conns[conn_str]
    monkeypatch.setattr(mod.mavutil, "mavlink_connection", factory)
    ifaces = [ArduPilotFlightInterface(uav_id=f"v{s}", sysid=s, mavlink_endpoint=f"udp:127.0.0.1:{14650 + 10 * s}")
              for s in range(1, n + 1)]
    for iface in ifaces:
        assert iface.connect(timeout_s=1.0) is True
        assert (iface._target_system, conns[iface._conn_str].target_system) == (iface.sysid, iface.sysid)

    def pos(sysid):
        return SimpleNamespace(get_srcSystem=lambda: sysid, get_type=lambda: "LOCAL_POSITION_NED",
                               x=float(sysid), y=0.0, z=-float(sysid), vx=0.0, vy=0.0, vz=0.0, time_boot_ms=1000 * sysid)
    for iface in ifaces:
        iface._conn.msgs = rng.sample([pos(s) for s in range(1, n + 1)], n)
        t = iface.poll_telemetry(timeout_s=0.5)
        assert t.local_y_m == float(iface.sysid) and t.relative_altitude_m == float(iface.sysid)
        assert iface.autopilot_time_s == float(iface.sysid)
        assert iface.foreign_messages == n - 1


def test_vehicle_disconnect_mid_mission_does_not_retarget_others(cfg, tmp_path, fleet_fake, monkeypatch):
    orch = make_orch(cfg, tmp_path, n=4)
    assert asyncio.run(orch.initialize()) is True
    before = {u: (b.vehicle.sysid, b.iface._target_system) for u, b in orch.drones.items()}
    _with_failsafe_outcomes(orch, monkeypatch, {"ardupilot_iris_gimbal_2": "OPERATOR_TAKEOVER"})
    asyncio.run(orch._failsafe_tick(1.0))
    after = {u: (b.vehicle.sysid, b.iface._target_system) for u, b in orch.drones.items()}
    assert before == after
    assert orch.vehicle_outcomes == {"ardupilot_iris_gimbal_2": "OPERATOR_TAKEOVER"}
    assert orch._active_vehicle_ids() == ["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1",
                                          "ardupilot_iris_gimbal_3"]


def test_binding_accepts_fourteen_vehicles():
    manifest = load_uavsim_manifest(fleet_manifest(n=14))
    assert len(select_uavsim_vehicles(manifest, 14)) == 14
    assert len(select_uavsim_vehicles(manifest, ','.join(str(i) for i in range(1, 15)))) == 14
