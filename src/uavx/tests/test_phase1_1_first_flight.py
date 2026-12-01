"""
Phase 1.1: first-flight integration. MOCKED ONLY: the real SwarmOrchestrator and the real first-flight configurations
against fake vehicles, plus a local UDP loopback. Nothing here is evidence about a simulated or real aircraft.
"""

import asyncio
import json
import os
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.flight.fleet_safety import FleetSafetyConfig, min_separation_problems
from uavx.flight.recovery_supervisor import Liveness, classify_liveness
from uavx.flight.uavsim_binding import load_uavsim_manifest, select_uavsim_vehicle, select_uavsim_vehicles
from uavx.swarm_orchestrator import SwarmOrchestrator
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of
from uavx.tests.test_phase2f_1c0_safety import SafeFake, all_called, at_phase
from uavx.tests.test_phase2f_1c_b_climb import ClimbFake, cf  # noqa: F401
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: F401

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
ONE, TWO = "config/first_flight_1uav.yaml", "config/first_flight_2uav.yaml"
V0, V5 = "ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_5"


GOOD_PARAMS = {"FS_GCS_ENABLE": 5.0, "MAV_GCS_SYSID": 250.0, "MAV_GCS_SYSID_HI": 0.0, "FS_OPTIONS": 24.0,
               "FS_GCS_TIMEOUT": 5.0, "AHRS_EKF_TYPE": 3.0, "EK3_ENABLE": 1.0, "FS_DR_ENABLE": 1.0,
               "FS_THR_ENABLE": 1.0, "FS_THR_VALUE": 975.0, "RC_OPTIONS": 32.0, "RC_PROTOCOLS": 1.0,
               "RC_FS_TIMEOUT": 1.0, "RCMAP_THROTTLE": 3.0, "SIM_RC_FAIL": 0.0,
               "RTL_ALT_M": 15.0, "RTL_ALT_FINAL_M": 0.0, "RTL_CLIMB_MIN_M": 0.0, "RTL_LOIT_TIME": 5000.0,
               "RTL_ALT_TYPE": 0.0, "RALLY_TOTAL": 0.0}


class Pad(SafeFake):
    """A parked vehicle with the evidence the strict gates need: at its pad, GUIDED, GPS, battery, sim clock running."""
    rtf = 1.0
    flight_rtf = None
    link_loss = "LAND_ON_COMPANION_LOSS"
    params, drill = {}, {"ok": True, "detail": "mock"}
    offset = 0.0

    def __init__(self, vehicle, uav_id, **kw):
        super().__init__(vehicle, uav_id, **kw)
        self.iface.battery_remaining_raw = 100
        self.iface.gcs_failsafe_active, self.iface.renewals = None, 0
        self.iface.renew_companion_lease = lambda *a: setattr(self.iface, "renewals", self.iface.renewals + 1)
        self.iface.foreign_detail, self.iface.failsafe_log, self.iface.failsafe_announcements = {}, [], 0
        self.iface.world_frame_problems = lambda: list(Pad.frame)
        self.kw = kw
        self.state.battery_percentage = 100.0
        self.state.local_x_m, self.state.local_y_m = vehicle.spawn_enu[0] + Pad.offset, vehicle.spawn_enu[1]
        self.failsafe_audit = None

    @property
    def sim_time_s(self):
        self.iface.companion_heartbeats_sent += 1
        if Pad.rtf is None:
            return None
        if not self.state.armed and not self.calls_started():
            return 100.0 + time.monotonic() * Pad.rtf     # ground: the measured real-time factor
        if Pad.flight_rtf is not None:                    # Phase 1.2: a slow simulation once airborne
            return 100.0 + time.monotonic() * Pad.flight_rtf
        return super().sim_time_s

    @sim_time_s.setter
    def sim_time_s(self, value):
        pass

    def calls_started(self):
        return any(c[0] == "takeoff" for c in self.calls)

    async def _run_failsafe_audit(self):
        self.failsafe_audit = SimpleNamespace(link_loss=Pad.link_loss, params=Pad.params)

    async def return_to_spawn(self):
        ok = await super().return_to_spawn()
        if self.kw.get("native_rtl_tolerance_m") is not None:
            self.return_record = None if Pad.rtl_record is None else dict(Pad.rtl_record)
        return ok

    async def link_failsafe_drill(self):
        assert not self.state.armed and not self.calls_started()
        return Pad.drill


class FastRtfClock(orch_mod.MissionClock):
    """Phase 1.2: the real MissionClock with a 0.05 s RTF window instead of 3 s (a test flight lasts about a second)."""
    def __init__(self, *a, rtf_window_wall_s=0.05, **k):
        super().__init__(*a, rtf_window_wall_s=rtf_window_wall_s, **k)


class FakeCamera:
    """Phase 1.2: stands in for FrameReceiver (no socket). Each drain() yields one small frame per manifest vehicle on
    that vehicle's own manifest topic, unless the test changes `topic_of` (identity fault) or sets `silent`."""
    topic_of = staticmethod(lambda name: f"/{name}/gimbal_cam/image_raw")
    silent = False
    no_stamp = False
    names: list = []

    def __init__(self, host="127.0.0.1", port=15800, queue_per_uav=8):
        self.seq, self.frames_received, self.frames_dropped = 0, 0, 0

    def start(self):
        pass

    def stop(self):
        pass

    def drain(self):
        from uavx.perception.camera_pipeline import RawCameraFrame
        if FakeCamera.silent:
            return []
        self.seq += 1
        stamp = float("nan") if FakeCamera.no_stamp else self.seq * 0.05
        out = [RawCameraFrame(n, FakeCamera.topic_of(n), self.seq, stamp, 4, 4, "mono8", 4, bytes(16))
               for n in FakeCamera.names]
        self.frames_received += len(out)
        return out


@pytest.fixture
def pad(monkeypatch, fleet_fake):  # noqa: F811
    FakeCamera.topic_of, FakeCamera.silent = staticmethod(lambda name: f"/{name}/gimbal_cam/image_raw"), False
    FakeCamera.no_stamp = False
    FakeCamera.names = [v["name"] for v in manifest()["vehicles"]]
    monkeypatch.setattr(orch_mod, "FrameReceiver", FakeCamera)
    HopFake.frozen_sysids, HopFake.recovery_order = set(), []
    SafeFake.ages, SafeFake.rts_delay_s, SafeFake.rts_hang, SafeFake.loops = {}, {}, set(), []
    Pad.rtf, Pad.link_loss, Pad.offset, Pad.flight_rtf = 1.0, "LAND_ON_COMPANION_LOSS", 0.0, None
    monkeypatch.setattr(orch_mod, "MissionClock", FastRtfClock)   # Phase 1.2: RTF windows fit a sub-second test flight
    Pad.params, Pad.drill = dict(GOOD_PARAMS), {"ok": True, "detail": "mock"}
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", Pad)
    Pad.pins, Pad.frame = [], []
    Pad.rtl_record = {"method": "RTL", "outcome": "LANDED_AT_SPAWN", "detail": "mock"}
    monkeypatch.setattr(orch_mod, "flight_pin_problems", lambda path: list(Pad.pins))
    return Pad


def manifest(n=6, **kw):
    m = fleet_manifest(n=n, **kw)
    m["ready"] = {v["name"]: True for v in m["vehicles"]}
    import math
    for v in m["vehicles"]:                       # geographic pad, ArduPilot's scaling (the fake manifest states only ENU)
        e, n = v["spawn"]["enu"][:2]
        lat = -35.389138 + n / 111318.84502145034
        v["spawn"]["geo"] = [lat, 149.219188 + e / (111318.84502145034 * math.cos(math.radians((lat - 35.389138) / 2)))]
    return m


def make(tmp_path, path=ONE, mutate=None, man=None, safety=None, **kw):
    cfg = load_mission_config(path)
    cfg.logging.output_dir = str(tmp_path / "metrics")
    cfg.flight_backend.short_hop.update(hold_sim_s=1.0, dwell_sim_s=1.0, safety_tick_wall_s=0.05,
                                        recovery_confirm_wall_s=0.3, leg_timeout_wall_s=5.0)
    cfg.flight_backend.fleet_safety.update(prearm_rtf_window_s=0.3, **(safety or {}))
    if mutate:
        mutate(cfg)
    return SwarmOrchestrator(config=cfg, sim_mode="sitl", is_smoke_test=True, custom_log_dir=str(tmp_path / "run"),
                             uavsim_manifest=man or manifest(), **kw)


def run(orch):
    return asyncio.run(orch.run(max_duration_s=600.0))


def never_commanded(fake):
    return all(set(f.names()) <= {"connect", "disconnect"} for f in fake.instances)


def landed(orch, fake, status="CONFIRMED_LANDED_DISARMED"):
    assert orch.safety_timeline["recovery_status"] == status
    assert all(not f.state.armed and f.state.relative_altitude_m <= 0.5 for f in fake.instances)


# ------------------------------------------------------------------------------------------------ 1, 2, 3 missions
def test_configs_keep_every_approved_limit():
    import yaml
    for path, old in ((ONE, "config/uavsim_1uav_short_hop.yaml"), (TWO, "config/uavsim_2uav_short_hop.yaml")):
        new, base = yaml.safe_load(open(path)), yaml.safe_load(open(old))
        gates = {k: new["flight_backend"]["fleet_safety"].pop(k) for k in (
            "strict_prearm", "min_prearm_rtf", "prearm_rtf_window_s", "enforce_min_separation", "require_link_failsafe",
            "link_failsafe_drill", "require_flight_pins")}
        assert gates == {"strict_prearm": True, "min_prearm_rtf": 0.5, "prearm_rtf_window_s": 15.0,
                         "enforce_min_separation": True, "require_link_failsafe": True, "link_failsafe_drill": True,
                         "require_flight_pins": True}
        assert new["flight_backend"].pop("local_frame") == "manifest_origin"
        assert new["flight_backend"].pop("companion_heartbeat_sysid") == 250
        if path == ONE:
            assert new["flight_backend"]["short_hop"].pop("return_mode") == "rtl"      # Phase 1.2: step 8 is RTL
            assert new["flight_backend"]["short_hop"].pop("require_camera") is True   # Phase 1.2: camera evidenced
            assert new["flight_backend"]["short_hop"].pop("min_rtf") == 0.5            # Phase 1.2: RC1 rtf_gate
            assert new["flight_backend"]["short_hop"].pop("low_rtf_hold_wall_s") == 15.0
            assert new["perception"].pop("camera_pipeline_enabled") is True
            assert base["perception"].pop("camera_pipeline_enabled") is False
            assert "object_detection_enabled" not in new["perception"]               # detector stays off
        for d in (new, base):
            d["mission"].pop("name"), d["flight_backend"].pop("uavsim_vehicles")
        assert new == base


@pytest.mark.parametrize("path,names,sysids", [(ONE, [V0], [1]), (TWO, [V0, V5], [1, 6])])
def test_complete_mission_each_vehicle_gets_only_its_own_commands(pad, tmp_path, path, names, sysids):
    orch = make(tmp_path, path)
    summary = run(orch)
    assert orch._termination_reason == "SHORT_HOP_COMPLETE", orch.preflight_failures
    landed(orch, pad)
    assert [f.uav_id for f in pad.instances] == names                          # parked vehicles never connected
    assert [f.iface._target_system for f in pad.instances] == sysids
    for f in pad.instances:
        layer = orch.altitude_plan.altitude(f.uav_id)
        assert calls_of(f, "takeoff") == [("takeoff", layer)]
        (goto,) = calls_of(f, "goto_location")
        x, y = gps_to_local_xy(goto[1], goto[2])
        assert (round(x, 2), round(y, 2)) == (f.vehicle.spawn_enu[0] + 40.0, f.vehicle.spawn_enu[1])
        assert len(calls_of(f, "return_to_spawn")) == 1
    assert HopFake.recovery_order == names                                      # one descent at a time, lowest first
    run_dir = tmp_path / "run"
    assert list(run_dir.rglob("fleet_telemetry/*")) and list(run_dir.rglob("mission_liveness.json"))
    assert summary.fleet_diagnostics["safety_timeline"]["prearm_gates"]["rtf"].keys() == set(names)
    assert summary.min_inter_uav_separation_m >= 20.0


# ------------------------------------------------------------------------------------------------ 4 gates
@pytest.mark.parametrize("fault,expect", [
    (lambda: setattr(Pad, "rtf", 0.48), "real-time factor 0.4"), (lambda: setattr(Pad, "rtf", None), "UNKNOWN"),
    (lambda: setattr(Pad, "offset", 6.0), "from its manifest pad"),
    (lambda: SafeFake.ages.update({1: {"heartbeat": 9.0}}), "heartbeat age"),
    (lambda: SafeFake.ages.update({1: {"position": None}}), "position age None"),
    (lambda: SafeFake.ages.update({1: {"gps": 9.0}}), "GPS not confirmed"),
    (lambda: SafeFake.ages.update({1: {"battery": None}}), "NO_BATTERY_MESSAGE"),
])
@pytest.mark.parametrize("path", [ONE, TWO])
def test_any_failed_gate_means_no_vehicle_is_commanded(pad, tmp_path, fault, expect, path):
    fault()
    orch = make(tmp_path, path)
    orch.fleet_safety_cfg.prearm_link_wait_wall_s = 0.01  # these faults deliberately never recover
    run(orch)
    # With a stale link the vehicle cannot even be CONFIRMED on the ground, so the final verdict is the stricter one.
    assert (orch.safety_timeline.get("termination_before_recovery") or orch._termination_reason) == "FLEET_PREFLIGHT_FAILED"
    assert any(expect in f for f in orch.preflight_failures), orch.preflight_failures
    assert never_commanded(pad)


def test_rtf_exactly_at_the_floor_is_not_relaxed(pad, tmp_path):
    assert load_mission_config(ONE).flight_backend.fleet_safety["min_prearm_rtf"] == 0.50
    Pad.rtf = 0.499
    orch = make(tmp_path)
    run(orch)
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED" and never_commanded(pad)


def test_manifest_not_ready_for_the_selected_vehicle(pad, tmp_path):
    m = manifest()
    m["ready"][V0] = False
    orch = make(tmp_path, man=m)
    run(orch)
    assert any("not mark it ready" in f for f in orch.preflight_failures) and never_commanded(pad)


def test_stop_request_during_the_gate_window_commands_nothing(pad, tmp_path):
    orch = make(tmp_path)
    at_phase(orch, "TAKEOFF", lambda o: o._request_stop("OPERATOR_SIGINT"))
    run(orch)
    assert orch._termination_reason == "OPERATOR_SIGINT" and never_commanded(pad)


@pytest.mark.parametrize("bad", [{"min_prearm_rtf": -1}, {"prearm_rtf_window_s": 0}, {"min_prearm_rtf": float("nan")},
                                 {"strict_prearm": "yes"}, {"enforce_min_separation": 1}])
def test_gate_settings_are_validated(bad):
    with pytest.raises(ValueError):
        FleetSafetyConfig.from_dict(bad)


# ------------------------------------------------------------------------------------------------ 3 identity
@pytest.mark.parametrize("over,msg", [
    ({"name": None}, "identity"), ({"sysid": None}, "identity|int"), ({"spawn": {}}, "spawn position"),
    ({"sysid": 1.5}, "integer"), ({"sysid": True}, "integer"),
    ({"endpoints": {"mavlink": "udp:127.0.0.1"}}, "port"), ({"endpoints": {"mavlink": "udp:127.0.0.1:70000"}}, "port"),
])
def test_manifest_entries_without_a_stated_identity_are_never_bound(over, msg):
    raw = fleet_manifest(n=2)
    for k, v in over.items():
        raw["vehicles"][0].pop(k) if v is None else raw["vehicles"][0].__setitem__(k, v)
    with pytest.raises(ValueError, match=msg):
        select_uavsim_vehicles(load_uavsim_manifest(raw), 1)


@pytest.mark.parametrize("over", [{"sysid": 1}, {"name": V0}, {"endpoints": {"mavlink": "udp:127.0.0.1:14650"}}])
def test_a_parked_vehicle_may_not_share_the_selected_identity(over):
    m = load_uavsim_manifest(fleet_manifest(n=3, overrides={2: over}))
    with pytest.raises(ValueError, match="Duplicate"):
        select_uavsim_vehicles(m, 1)
    with pytest.raises(ValueError, match="Duplicate"):
        select_uavsim_vehicle(m)


@pytest.mark.parametrize("sysid", [1, 6, 0, 255])
def test_companion_sysid_may_not_be_a_vehicle_or_reserved(pad, tmp_path, sysid):
    with pytest.raises(ValueError, match="companion_heartbeat_sysid"):
        make(tmp_path, mutate=lambda c: setattr(c.flight_backend, "companion_heartbeat_sysid", sysid))


def test_mission_planning_never_reads_manifest_targets(pad, tmp_path):
    class Forbidden(dict):
        def _no(self, *a, **k):
            raise AssertionError("mission code read the manifest targets")
        __getitem__ = get = items = values = keys = __iter__ = _no
    m = load_uavsim_manifest(manifest())
    m.targets = Forbidden(hidden=1)
    orch = make(tmp_path, man=m)
    run(orch)
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"


# ------------------------------------------------------------------------------------------------ 5, 6 navigation, link
def test_leg_timeout_still_recovers(pad, tmp_path):
    HopFake.frozen_sysids = {1}
    orch = make(tmp_path, mutate=lambda c: c.flight_backend.short_hop.update(leg_timeout_wall_s=0.3))
    run(orch)
    assert orch._termination_reason == "SHORT_HOP_PARTIAL"
    landed(orch, pad)


def test_failed_goto_is_not_flown_or_counted_as_arrival(pad, tmp_path, monkeypatch):
    async def refuse(self, *a, **k):
        self.calls.append(("goto_location",))
        return False
    monkeypatch.setattr(Pad, "goto_location", refuse)
    orch = make(tmp_path)
    run(orch)
    assert orch.short_hop_result["legs"][V0]["outcome"] == "NOT_SENT"
    assert orch._termination_reason == "SHORT_HOP_PARTIAL"
    landed(orch, pad)


def test_telemetry_gap_in_flight_sends_nothing_until_the_link_returns(pad, tmp_path):
    orch = make(tmp_path, mutate=lambda c: c.flight_backend.short_hop.update(hold_sim_s=40.0))
    gap = []

    def lose(_o):
        SafeFake.ages[1] = {"position": 20.0, "heartbeat": 20.0}
        f = pad.instances[0]
        gap.append(len(f.calls))
        asyncio.get_running_loop().call_later(0.4, lambda: (gap.append(len(f.calls)), SafeFake.ages.clear()))
    at_phase(orch, "HOLD", lose, when=all_called("takeoff"))
    run(orch)
    assert len(gap) == 2 and gap[0] == gap[1]                     # nothing sent while the link was stale
    landed(orch, pad)


# ------------------------------------------------------------------------------------------------ 7 mission faults
def boom(*_a, **_k):
    raise RuntimeError("injected mission bug")


@pytest.mark.parametrize("path", [ONE, TWO])
@pytest.mark.parametrize("where", ["_hop_wait", "_run_short_hop", "_start_hop_safety"])
def test_mission_exception_in_flight_recovers_every_vehicle(pad, tmp_path, path, where):
    orch = make(tmp_path, path)
    setattr(orch, where, boom)
    summary = run(orch)
    assert summary.termination_reason == "MISSION_FAULT"
    landed(orch, pad)
    assert all(len(calls_of(f, "return_to_spawn")) == 1 and not calls_of(f, "goto_location") for f in pad.instances)
    fault = orch.safety_timeline["mission_fault"]
    assert "injected mission bug" in fault["error"] and "injected" in "".join(fault["traceback"])
    assert classify_liveness(orch.liveness_path).state == Liveness.FINISHED


def test_mission_exception_before_takeoff_commands_nothing(pad, tmp_path):
    orch = make(tmp_path)
    orch._run_fleet_preflight = boom
    assert run(orch).termination_reason == "MISSION_FAULT"
    assert never_commanded(pad)


def test_unconfirmed_recovery_after_a_fault_is_never_reported_as_recovered(pad, tmp_path):
    SafeFake.rts_hang = {1}
    orch = make(tmp_path, safety={"recovery_timeout_wall_s": 0.3})
    orch._hop_wait = boom
    assert run(orch).termination_reason == "RECOVERY_UNCONFIRMED"
    assert orch.safety_timeline["recovery_status"] == "BLOCKED"
    assert orch.safety_timeline["termination_before_recovery"] == "MISSION_FAULT"


def test_fault_inside_recovery_is_raised_and_starts_no_second_recovery(pad, tmp_path):
    orch = make(tmp_path)
    orch._confirm_fleet_recovery = boom
    with pytest.raises(RuntimeError, match="injected"):
        run(orch)
    assert len(calls_of(pad.instances[0], "return_to_spawn")) == 1


def test_climb_supervision_fault_interrupts_the_climb_then_recovers(cf, tmp_path):  # noqa: F811
    orch = make(tmp_path, safety={"strict_prearm": False, "min_prearm_rtf": 0.0, "require_link_failsafe": False,
                                  "require_flight_pins": False})
    # _takeoff_safety_tick also runs during the pre-takeoff pad wait (empty tasks).
    # The fixture's intent is a climb-supervision fault, so only raise once a climb
    # task is being supervised.
    orig = orch._takeoff_safety_tick
    async def boom_once_climbing(tasks, *a, **k):
        if tasks:
            raise RuntimeError("injected mission bug")
        return await orig(tasks, *a, **k)
    orch._takeoff_safety_tick = boom_once_climbing
    run(orch)
    (f,) = cf.instances
    assert orch._termination_reason == "MISSION_FAULT"
    assert "hold" in f.names() or "land" in f.names()
    assert f.aborted and not f.state.armed
    assert orch.safety_timeline["climb_interruptions"][0]["reason"] == "SUPERVISION_FAULT"


def test_vehicle_that_just_lifted_off_is_recovered_before_its_heartbeat_says_airborne(pad, tmp_path):
    orch = make(tmp_path)

    async def scenario():
        assert await orch.initialize()
        (f,) = pad.instances
        f.state.armed, f.state.in_air, f.state.relative_altitude_m = True, False, 1.5
        await orch.shutdown()
        return f
    f = asyncio.run(scenario())
    assert len(calls_of(f, "return_to_spawn")) == 1


def test_hangup_signal_means_recovery_not_death(pad, tmp_path):
    old = signal.signal(signal.SIGHUP, signal.SIG_DFL)            # this test run may itself be under nohup
    orch = make(tmp_path)
    at_phase(orch, "HOLD", lambda o: os.kill(os.getpid(), signal.SIGHUP), when=all_called("takeoff"))
    try:
        run(orch)
    finally:
        signal.signal(signal.SIGHUP, old)
    assert orch._termination_reason == "OPERATOR_SIGHUP"
    landed(orch, pad)


def test_hangup_stays_ignored_under_nohup(pad, tmp_path):
    old = signal.signal(signal.SIGHUP, signal.SIG_IGN)
    try:
        orch = make(tmp_path)
        at_phase(orch, "HOLD", lambda o: os.kill(os.getpid(), signal.SIGHUP), when=all_called("takeoff"))
        run(orch)
        assert orch._termination_reason == "SHORT_HOP_COMPLETE"
        assert signal.getsignal(signal.SIGHUP) == signal.SIG_IGN
    finally:
        signal.signal(signal.SIGHUP, old)


# the process itself dies: what offline tests can establish
def test_link_failsafe_gate_needs_the_autopilot_side(pad, tmp_path):
    orch = make(tmp_path)
    run(orch)
    assert orch._termination_reason == "SHORT_HOP_COMPLETE"
    pad.instances.clear()
    for bad in ("NO_AUTOPILOT_FALLBACK", "LAND_BUT_COMPANION_NOT_WATCHED", "RTL_ON_GCS_LOSS", "UNKNOWN"):
        Pad.link_loss = bad
        orch = make(tmp_path)
        run(orch)
        assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED" and bad in orch.preflight_failures[0]
        assert never_commanded(pad)


def test_link_failsafe_gate_without_a_companion_heartbeat_is_a_configuration_error(pad, tmp_path):
    with pytest.raises(ValueError, match="companion_heartbeat_sysid"):
        make(tmp_path, mutate=lambda c: setattr(c.flight_backend, "companion_heartbeat_sysid", None))


CHILD = """
import os, sys, time
sys.path.insert(0, {src!r})
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.flight.recovery_supervisor import write_liveness
i = ArduPilotFlightInterface("u", sysid=1, mavlink_endpoint="udp:127.0.0.1:{port}")
i.enable_companion_heartbeat(250)
assert i.connect(10.0)
end = time.monotonic() + 3.0
while time.monotonic() < end:
    i.poll_telemetry(0.05)
    write_liveness({live!r}, {{"epoch_s": time.time(), "final": False, "pid": os.getpid(), "vehicles": {{"u": {{"armed": True, "alt_m": 20.0}}}}}})
    time.sleep(0.05)
os._exit(1)      # abrupt death: no cleanup, no recovery, no final record
"""


def test_abrupt_process_death_ends_the_companion_heartbeat_and_is_reported_stale(tmp_path):
    """
    Precondition for the autopilot's FS_GCS landing: heartbeats from sysid 250 flow while the process lives and stop
    when it dies. Whether ArduPilot then LANDS is not testable offline.
    """
    mavutil = pytest.importorskip("pymavlink.mavutil")
    import socket
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    live = str(tmp_path / "mission_liveness.json")
    link = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=1, source_component=1)
    child = subprocess.Popen([sys.executable, "-c", CHILD.format(src=os.path.join(ROOT, "src"), port=port, live=live)],
                             stderr=subprocess.PIPE)
    seen, deadline = [], time.monotonic() + 30.0
    while child.poll() is None and time.monotonic() < deadline:
        link.mav.heartbeat_send(2, 3, 0, 0, 4)
        m = link.recv_match(type="HEARTBEAT", blocking=True, timeout=0.2)
        if m is not None:
            seen.append(m.get_srcSystem())
    assert child.wait(5.0) == 1, child.stderr.read()
    assert seen.count(250) >= 2
    while link.recv_match(type="HEARTBEAT", blocking=False) is not None:
        pass
    end = time.monotonic() + 2.5
    while time.monotonic() < end:
        assert link.recv_match(type="HEARTBEAT", blocking=True, timeout=0.2) is None
    time.sleep(0.1)
    p = subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "check_mission_liveness.py"), live,
                        "--stale-after-s", "2"], capture_output=True, text=True)
    assert p.returncode == 2 and json.loads(p.stdout)["last_seen_armed_or_airborne"] == ["u"]


# ------------------------------------------------------------------------------------------------ command line
def cli(monkeypatch, result, interactive=False):
    sys.path.insert(0, os.path.join(ROOT, "scripts"))
    import run_swarm_mission as rsm

    class Fake:
        safety_timeline, altitude_plan, _running = {"recovery_status": "X"}, object(), True
        origin_cache_cleared_count = node_failure_events_count = data_mule_climbs_count = 0
        data_mule_recoveries_count = data_mule_physical_deliveries_count = 0
        metrics_logger = SimpleNamespace(summary_file="x")

        def __init__(self, **_k):
            pass

        async def run(self, **_k):
            await asyncio.sleep(0.3)
            if isinstance(result, Exception):
                raise result
            rsm._finished = True
            return result
    rsm._finished = False
    monkeypatch.setattr(rsm, "SwarmOrchestrator", Fake)
    monkeypatch.setattr(sys, "argv", ["x", "--config", ONE] + (["--interactive"] if interactive else []))
    return rsm


def test_cli_crash_is_exit_5_not_0(monkeypatch):
    with pytest.raises(SystemExit) as e:
        cli(monkeypatch, RuntimeError("bug")).main()
    assert e.value.code == 5


@pytest.mark.parametrize("reason,code", [("FLEET_PREFLIGHT_FAILED", 2), ("FLEET_NOT_VERIFIED", 2),
                                         ("FLIGHT_BACKEND_CONNECT_FAILED", 2),
                                         ("MISSION_FAULT", 5), ("RECOVERY_UNCONFIRMED", 3),
                                         ("RECOVERY_OPERATOR_INTERVENTION", 4), ("SHORT_HOP_RETURN_NOT_VERIFIED", 6),
                                         ("SHORT_HOP_CAMERA_NOT_VERIFIED", 7), ("SHORT_HOP_RTF_NOT_VERIFIED", 8),
                                         ("SAFETY_RECOVERY_REQUIRED", 4), ("GEOFENCE_VIOLATION", 4),
                                         ("SHORT_HOP_COMPLETE", 0)])
def test_cli_exit_codes(monkeypatch, reason, code):
    from unittest.mock import MagicMock
    from uavx.telemetry.metrics_logger import SwarmMetricsSummary
    s = MagicMock(spec=[f for f in SwarmMetricsSummary.__dataclass_fields__])
    for f, d in SwarmMetricsSummary.__dataclass_fields__.items():
        setattr(s, f, 0)
    s.termination_reason, s.detection_to_gcs = reason, None
    rsm = cli(monkeypatch, s, interactive=True)
    import io
    monkeypatch.setattr(sys, "stdin", io.StringIO(""))            # the console reader ends at once
    monkeypatch.setattr(rsm.logger, "info", lambda *a, **k: None)
    if code:
        with pytest.raises(SystemExit) as e:
            rsm.main()
        assert e.value.code == code
    else:
        assert rsm.main() is None
    assert rsm._finished                  # EOF on stdin did not cancel the flying mission


@pytest.mark.parametrize("timeline,reason,code", [
    ({}, "SAFETY_RECOVERY_REQUIRED", 4),
    ({}, "GEOFENCE_VIOLATION", 4),
    ({"recovery_states": {"u": {"state": "BLOCKED", "reason": "RECOVERY_OPERATOR_OVERRIDE"}}}, "SHORT_HOP_COMPLETE", 4),
    ({"recovery_states": {"u": {"state": "OPERATOR_OVERRIDE", "reason": ""}}}, "SHORT_HOP_COMPLETE", 4),
    ({"autopilot_failsafe_log": [{"text": "Crash: Disarming: AngErr=169>30"}]}, "SHORT_HOP_COMPLETE", 4),
    ({"autopilot_failsafe_log": [{"text": "Crash: Disarming"}]}, "RECOVERY_UNCONFIRMED", 3),
    ({"autopilot_failsafe_log": [{"text": "Crash: Disarming"}]}, "SHORT_HOP_CAMERA_NOT_VERIFIED", 7),
])
def test_cli_recovery_attention_and_precedence(monkeypatch, timeline, reason, code):
    from unittest.mock import MagicMock
    from uavx.telemetry.metrics_logger import SwarmMetricsSummary
    s = MagicMock(spec=list(SwarmMetricsSummary.__dataclass_fields__))
    for f in SwarmMetricsSummary.__dataclass_fields__:
        setattr(s, f, 0)
    s.termination_reason, s.detection_to_gcs = reason, None
    rsm = cli(monkeypatch, s)
    rsm.SwarmOrchestrator.safety_timeline = timeline
    with pytest.raises(SystemExit) as exc:
        rsm.main()
    assert exc.value.code == code


def test_cli_bad_config_is_exit_2_and_builds_no_mission(monkeypatch):
    rsm = cli(monkeypatch, None)
    monkeypatch.setattr(sys, "argv", ["x", "--config", "does/not/exist.yaml"])
    with pytest.raises(SystemExit) as e:
        rsm.main()
    assert e.value.code == 2


def test_cli_first_flight_gate_refusal_exits_2_without_arm_or_takeoff(pad, tmp_path, monkeypatch):
    sys.path.insert(0, os.path.join(ROOT, "scripts"))
    import run_swarm_mission as rsm

    pad.frame = ["local frame is not verified"]
    orch = make(tmp_path)
    monkeypatch.setattr(rsm, "SwarmOrchestrator", lambda **kwargs: orch)
    monkeypatch.setattr(sys, "argv", ["x", "--config", ONE])
    with pytest.raises(SystemExit) as e:
        rsm.main()
    assert e.value.code == 2
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED"
    assert never_commanded(pad)


# ------------------------------------------------------------------------------------------------ 9 camera, reporting
def test_camera_and_reporting_failures_never_end_the_flight_or_lose_the_summary(pad, tmp_path, monkeypatch):
    async def bad_camera(self):
        raise OSError("gimbal")
    monkeypatch.setattr(Pad, "point_camera_nadir", bad_camera, raising=False)
    orch = make(tmp_path)

    async def bad_stop(_summary):
        raise RuntimeError("reporting summary bug")
    orch.reporting = object()
    orch._start_detection_reporting = lambda: None
    orch._stop_detection_reporting = bad_stop
    summary = run(orch)
    # Phase 1.2: the flight still ends normally (landed, summary written); with reporting never started there is no
    # camera evidence, so the first flight is not accepted, which is what the 1-UAV config now requires.
    assert summary.termination_reason == "SHORT_HOP_CAMERA_NOT_VERIFIED"
    landed(orch, pad)
    assert "reporting summary bug" in orch.safety_timeline["reporting_summary_error"]
    assert orch.metrics_logger.summary_file and os.path.exists(orch.metrics_logger.summary_file)


# ------------------------------------------------------------------------------------------------ 10 separation, fence
def test_neighbouring_pads_are_refused_under_the_20_m_rule(pad, tmp_path):
    orch = make(tmp_path, TWO, uavsim_vehicles="1,2")
    run(orch)
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED" and never_commanded(pad)
    assert "6.0 m apart, 22.0 m needed" in orch.preflight_failures[0]


def test_separation_geometry_counts_legs_and_nan_as_a_problem():
    c = FleetSafetyConfig()
    par = {"a": ((0.0, 0.0), (40.0, 0.0)), "b": ((0.0, 30.0), (40.0, 30.0))}
    assert min_separation_problems(par, 20.0, c) == []
    assert min_separation_problems(dict(par, b=((0.0, 30.0), (40.0, 5.0))), 20.0, c)
    assert min_separation_problems(dict(par, b=((0.0, float("nan")), (40.0, 30.0))), 20.0, c)


def test_in_flight_separation_breach_stops_progression_and_recovers(pad, tmp_path):
    orch = make(tmp_path, TWO)

    def approach(_o):
        pad.instances[1].state.local_y_m = pad.instances[0].state.local_y_m + 5.0
    at_phase(orch, "HOLD", approach, when=all_called("takeoff"))
    run(orch)
    assert orch._termination_reason == "SAFETY_RECOVERY_REQUIRED"
    assert {e["uav"] for e in orch.safety_timeline["safety_events"] if e["kind"] == "SEPARATION"} == {V0, V5}
    assert not any(calls_of(f, "goto_location") for f in pad.instances)
    landed(orch, pad, "DISARMED_ATTENTION_REQUIRED")


def test_geofence_breach_stops_progression_and_recovers(pad, tmp_path):
    orch = make(tmp_path)
    at_phase(orch, "HOLD", lambda o: setattr(pad.instances[0].state, "local_y_m", 400.0), when=all_called("takeoff"))
    run(orch)
    assert orch._termination_reason == "SAFETY_RECOVERY_REQUIRED"
    landed(orch, pad, "DISARMED_ATTENTION_REQUIRED")


# ------------------------------------------------------------------------------------------------ Phase 1.2 camera gate
def test_first_flight_camera_is_identity_checked_and_evidenced(pad, tmp_path):
    orch = make(tmp_path)
    summary = run(orch)
    assert summary.termination_reason == "SHORT_HOP_COMPLETE"
    landed(orch, pad)
    cam = orch.short_hop_result["camera"][V0]
    assert cam["verified"] and cam["frames_accepted"] > 0 and cam["expected_topic"] == f"/{V0}/gimbal_cam/image_raw"
    assert orch.camera_router is not None and set(orch.camera_router.health) == {V0}


@pytest.mark.parametrize("fault", ["silent", "swapped_topic", "no_timestamp"])
def test_first_flight_without_its_own_camera_is_not_accepted_but_flies_the_same(pad, tmp_path, fault):
    ref = make(tmp_path / "ref")
    run(ref)
    ref_cmds = [c[0] for c in pad.instances[-1].calls if "camera" not in c[0]]
    if fault == "silent":
        FakeCamera.silent = True
    elif fault == "no_timestamp":
        FakeCamera.no_stamp = True     # frames arrive (no gap) but none is accepted
    else:
        FakeCamera.topic_of = staticmethod(lambda name: f"/{V5 if name == V0 else V0}/gimbal_cam/image_raw")
    orch = make(tmp_path / "bad")
    summary = run(orch)
    assert summary.termination_reason == "SHORT_HOP_CAMERA_NOT_VERIFIED"
    landed(orch, pad)
    assert [c[0] for c in pad.instances[-1].calls if "camera" not in c[0]] == ref_cmds   # same flight commands
    cam = orch.short_hop_result["camera"][V0]
    assert not cam["verified"]
    if fault == "no_timestamp":
        assert cam["problems"] == ["no frame accepted from the vehicle's own camera topic"]
    if fault == "swapped_topic":
        assert cam["rejected"].get("TOPIC_MISMATCH") and any("identity fault" in p for p in cam["problems"])


def test_require_camera_needs_the_pipeline_and_a_boolean(pad, tmp_path):
    from uavx.flight.fleet_safety import ShortHop
    with pytest.raises(ValueError, match="true or false"):
        ShortHop.from_dict({"require_camera": "yes"})

    def off(cfg):
        cfg.perception.camera_pipeline_enabled = False
    with pytest.raises(ValueError, match="camera_pipeline_enabled"):
        make(tmp_path, mutate=off)


# ------------------------------------------------------------------------------------------------ Phase 1.2 RTF gate
def test_clock_records_only_sustained_low_rtf():
    from uavx.timebase import MissionClock
    t = {"wall": 0.0, "sim": 0.0}
    c = MissionClock(sim_source=lambda: t["sim"], wall_source=lambda: t["wall"], rtf_window_wall_s=1.0)
    c.start()
    c.update()
    for rate, seconds in ((1.0, 5), (0.2, 4), (1.0, 3), (0.0, 6), (0.9, 2)):
        for _ in range(seconds):
            t["wall"] += 1.0
            t["sim"] += rate
            c.update()
    assert c.low_rtf_windows == 0 and c.low_rtf_longest_wall_s == 0.0     # off by default: nothing recorded
    c2 = MissionClock(sim_source=lambda: t["sim"], wall_source=lambda: t["wall"], rtf_window_wall_s=1.0)
    c2.low_rtf_floor = 0.5
    c2.start()
    c2.update()
    for rate, seconds in ((1.0, 5), (0.2, 4), (1.0, 3), (0.0, 6), (0.9, 2)):
        for _ in range(seconds):
            t["wall"] += 1.0
            t["sim"] += rate
            c2.update()
    assert c2.low_rtf_windows == 10                    # 4 slow + 6 stalled windows
    assert c2.low_rtf_longest_wall_s == pytest.approx(6.0)   # the longest continuous low run, not the sum


def test_first_flight_rtf_is_evidenced(pad, tmp_path):
    orch = make(tmp_path)
    summary = run(orch)
    assert summary.termination_reason == "SHORT_HOP_COMPLETE"
    rtf = orch.short_hop_result["rtf"]
    assert rtf["verified"] and rtf["min_rtf"] == 0.5 and rtf["hold_wall_s"] == 15.0 and rtf["rtf_min"] >= 0.5


def test_first_flight_with_sustained_low_rtf_is_not_accepted_but_flies_the_same(pad, tmp_path):
    def quick(cfg):           # short waits so a slow simulation still completes the profile in a test
        cfg.flight_backend.short_hop.update(hold_sim_s=0.1, dwell_sim_s=0.1, low_rtf_hold_wall_s=0.3)
    ref = make(tmp_path / "ref", mutate=quick)
    assert run(ref).termination_reason == "SHORT_HOP_COMPLETE"
    ref_cmds = [c[0] for c in pad.instances[-1].calls if "camera" not in c[0]]
    assert ref.short_hop_result["rtf"]["verified"]
    Pad.flight_rtf = 0.1
    orch = make(tmp_path / "slow", mutate=quick)
    summary = run(orch)
    assert summary.termination_reason == "SHORT_HOP_RTF_NOT_VERIFIED"
    assert orch.safety_timeline["termination_before_recovery"] == "SHORT_HOP_COMPLETE"
    landed(orch, pad)
    assert [c[0] for c in pad.instances[-1].calls if "camera" not in c[0]] == ref_cmds   # same flight commands
    rtf = orch.short_hop_result["rtf"]
    assert not rtf["verified"] and rtf["longest_low_wall_s"] >= 0.3 and rtf["rtf_min"] < 0.5


def test_short_hop_rtf_settings_are_validated():
    from uavx.flight.fleet_safety import ShortHop
    assert ShortHop.from_dict({}).min_rtf == 0.0                       # off unless a config asks for it
    for bad in ({"min_rtf": 1.5}, {"min_rtf": -0.1}, {"min_rtf": float("nan")}, {"low_rtf_hold_wall_s": 0},
                {"low_rtf_hold_wall_s": float("inf")}):
        with pytest.raises(ValueError):
            ShortHop.from_dict(bad)
