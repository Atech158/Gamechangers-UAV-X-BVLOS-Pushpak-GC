"""
E-D1: the autopilot lands the vehicle when the mission dies or freezes; the mission refuses to arm unless that is proven.
OFFLINE ONLY. `Copter` below imitates ArduCopter 4.7.1's GCS-failsafe logic (events.cpp); it is NOT ArduPilot.
"""
import asyncio
import json
import os
import socket
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("pymavlink")
from pymavlink import mavutil  # noqa: E402

from uavx.flight.ardupilot_interface import ArduPilotFlightInterface, FlightOperationAborted  # noqa: E402
from uavx.safety.failsafe_audit import gcs_failsafe_action, link_failsafe_problems, prearm_failsafe_problems  # noqa: E402
from uavx.safety.safety_monitor import SafetyMonitor  # noqa: E402
from uavx.tests.test_phase1_1_first_flight import (  # noqa: E402,F401
    GOOD_PARAMS, ONE, ROOT, TWO, Pad, V0, V5, landed, make, manifest, never_commanded, pad, run)
from uavx.tests.test_phase2f_1c0_safety import all_called, at_phase  # noqa: E402
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, calls_of  # noqa: E402
from uavx.tests.test_phase2f_multi_uav import fleet_fake, fleet_manifest  # noqa: E402,F401

VERIFY = os.path.join(ROOT, "scripts", "verify_link_failsafe.py")


# ------------------------------------------------------------------------------ which action the autopilot selects
@pytest.mark.parametrize("args,action", [
    ((5, 16, "GUIDED", True), "LAND"), ((5, 0, "GUIDED", True), "LAND"), ((5, 63, "GUIDED", True), "LAND"),
    ((0, 0, "GUIDED", True), "NONE"), ((1, 0, "GUIDED", True), "RTL"), ((2, 0, "GUIDED", True), "RTL"),
    ((3, 0, "GUIDED", True), "SMARTRTL"), ((4, 0, "GUIDED", True), "SMARTRTL_LAND"),
    ((7, 0, "GUIDED", True), "BRAKE_LAND"), ((99, 0, "GUIDED", True), "RTL"),
    ((5, 2, "AUTO", True), "NONE"), ((5, 16, "LOITER", True), "NONE"), ((5, 8, "LAND", True), "LAND"),
    ((5, 0, "GUIDED", False), "NONE"),
])
def test_action_selection_follows_the_copter_source(args, action):
    assert gcs_failsafe_action(*args) == action


def test_on_the_ground_armed_disarms_and_a_never_seen_heartbeat_does_nothing():
    assert gcs_failsafe_action(5, 0, "GUIDED", True, on_ground=True) == "DISARM"
    assert gcs_failsafe_action(5, 0, "GUIDED", True, seen=False) == "NONE"


def test_good_parameters_have_no_problem():
    assert link_failsafe_problems(GOOD_PARAMS, 250) == []


@pytest.mark.parametrize("change", [
    *[{"FS_GCS_ENABLE": float(v)} for v in (0, 1, 2, 3, 4, 6, 7)], {"MAV_GCS_SYSID": 255.0}, {"MAV_GCS_SYSID_HI": 255.0},
    {"FS_GCS_TIMEOUT": 1.0}, {"FS_GCS_TIMEOUT": 11.0}, {"FS_GCS_TIMEOUT": float("nan")},
    *[{k: None} for k in GOOD_PARAMS]])
def test_anything_unproven_is_a_problem(change):
    assert prearm_failsafe_problems({**GOOD_PARAMS, **change}, 250)
    assert link_failsafe_problems(GOOD_PARAMS, None) and link_failsafe_problems({}, 250)


def test_the_overlay_file_sets_exactly_what_is_required():
    p = {}
    for line in open(os.path.join(ROOT, "config", "uavsim_link_failsafe_overlay.parm")):
        line = line.split("#")[0].split()
        if line:
            p[line[0]] = float(line[1])
    assert link_failsafe_problems({**GOOD_PARAMS, "FS_GCS_ENABLE": 0.0, "MAV_GCS_SYSID": 255.0, **p}, 250) == []


# ------------------------------------------------------------------------------ the lease on the real interface
class Mav:
    def __init__(self):
        self.sent = []

    def __getattr__(self, name):
        return lambda *a, **k: self.sent.append(name)


def leased():
    i = ArduPilotFlightInterface("u", sysid=1)
    i._conn = SimpleNamespace(mav=Mav(), recv_match=lambda **k: None, mode_mapping=lambda: {"GUIDED": 4}, set_mode=lambda m: None)
    i.enable_companion_heartbeat(250)
    return i


def test_without_a_lease_the_legacy_heartbeat_is_unchanged():
    i = leased()
    i.poll_telemetry(0.01)
    assert i._conn.mav.sent == ["heartbeat_send"]


def test_an_expired_lease_stops_the_heartbeat_and_renewal_restores_it():
    i = leased()
    i.renew_companion_lease(0.05)
    i.poll_telemetry(0.01)
    time.sleep(0.1)
    i._companion_hb_last = -1e9
    i.poll_telemetry(0.01)
    i.poll_telemetry(0.01)
    assert i._conn.mav.sent == ["heartbeat_send"] and i.companion_lease_lapses == 1
    i.renew_companion_lease()
    i.poll_telemetry(0.01)
    assert len(i._conn.mav.sent) == 2


def test_an_expired_lease_refuses_to_arm_or_take_off():
    i = leased()
    i._telemetry.flight_mode = "GUIDED"
    i.renew_companion_lease(-1.0)
    with pytest.raises(FlightOperationAborted):
        i.arm(1.0)
    i._telemetry.armed = True
    with pytest.raises(FlightOperationAborted):
        i.takeoff(20.0, timeout_s=0.1)
    assert "command_long_send" not in i._conn.mav.sent


def test_failsafe_text_is_taken_only_from_the_autopilot():
    i = leased()
    msgs = []
    i._conn.recv_match = lambda **k: msgs.pop(0) if msgs else None

    def text(t, sysid=1, comp=1):
        return SimpleNamespace(get_type=lambda: "STATUSTEXT", get_srcSystem=lambda: sysid, get_srcComponent=lambda: comp, text=t)
    msgs += [text("GCS Failsafe", comp=154), text("GCS Failsafe", sysid=2)]
    i.poll_telemetry(0.05)
    assert i.gcs_failsafe_active is None
    msgs += [text("GCS Failsafe")]
    i.poll_telemetry(0.05)
    assert i.gcs_failsafe_active is True
    msgs += [text("GCS Failsafe Cleared")]
    i.poll_telemetry(0.05)
    assert i.gcs_failsafe_active is False and i.gcs_failsafe_events == 1


# ------------------------------------------------------------------------------ a stand-in autopilot over UDP
def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Copter(threading.Thread):
    """ArduCopter 4.7.1 GCS failsafe imitation: own clock, STATUSTEXT, system_status, parameters. Never armed by anyone."""

    def __init__(self, params=None, deaf=False, masked=False, armed=False):
        super().__init__(daemon=True)
        self.port, self.observer = free_port(), free_port()
        self.p = {**GOOD_PARAMS, "FS_GCS_TIMEOUT": 2.0, **(params or {})}
        self.deaf, self.masked, self.armed = deaf, masked, armed
        self.failsafe, self.seen, self.trips, self.senders, self.received = False, None, 0, set(), set()
        self.stop = False

    def run(self):
        a = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}", source_system=1, source_component=1)
        b = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.observer}", source_system=1, source_component=1)
        t0, last = time.monotonic(), 0.0
        while not self.stop:
            now = time.monotonic()
            try:
                m = a.recv_match(blocking=True, timeout=0.02)
            except OSError:                        # nobody listening right now
                m = None
            if m is not None and m.get_type() != "BAD_DATA":
                self.senders.add(m.get_srcSystem())
                self.received.add(m.get_type())
                if m.get_type() == "HEARTBEAT" and m.get_srcSystem() == int(self.p["MAV_GCS_SYSID"]):
                    self.seen = now
                if m.get_type() == "PARAM_REQUEST_READ":
                    k = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
                    if self.p.get(k) is not None:
                        self.out(a, lambda c: c.mav.param_value_send(k.encode(), self.p[k], 9, 1, 0))
            if self.masked:
                self.seen = now                    # another station with the same sysid
            if self.p["FS_GCS_ENABLE"] and not self.deaf and self.seen is not None:
                lost = now - self.seen > self.p["FS_GCS_TIMEOUT"]
                if lost != self.failsafe:
                    self.failsafe = lost
                    self.trips += lost
                    for c in (a, b):
                        self.out(c, lambda c: c.mav.statustext_send(4, b"GCS Failsafe" if lost else b"GCS Failsafe Cleared"))
            if now - last > 0.1:
                last = now
                for c in (a, b):
                    self.out(c, lambda c: c.mav.heartbeat_send(2, 3, 128 if self.armed else 0, 0, 5 if self.failsafe else 3))
                    self.out(c, lambda c: c.mav.local_position_ned_send(int((now - t0) * 1000), 0, 0, 0, 0, 0, 0))

    @staticmethod
    def out(conn, fn):
        try:
            fn(conn)
        except OSError:
            pass


@pytest.fixture
def copter():
    made = []

    def build(**k):
        c = Copter(**k)
        made.append(c)
        c.start()
        return c
    yield build
    for c in made:
        c.stop = True
        c.join(2)


def link(c):
    i = ArduPilotFlightInterface("u", sysid=1, mavlink_endpoint=f"udp:127.0.0.1:{c.port}")
    i.enable_companion_heartbeat(250)
    i.renew_companion_lease(300.0)
    assert i.connect(10.0, request_streams=False)
    return i


def drill(i, **k):
    try:
        return i.link_failsafe_drill(seen_s=1.5, sim_limit_s=6.0, wall_limit_s=8.0, **k)
    finally:
        i.close()


def test_drill_passes_when_the_autopilot_notices_and_sends_only_heartbeats(copter):
    c = copter()
    i = link(c)
    r = drill(i)
    assert r["ok"], r
    assert c.trips == 1 and c.received == {"HEARTBEAT"} and 1.5 <= r["trip_wall_s"] <= 5.0
    assert i.withhold_companion_heartbeat is False


@pytest.mark.parametrize("kw,why", [
    ({"deaf": True}, "did NOT announce"), ({"masked": True}, "did NOT announce"),
    ({"params": {"FS_GCS_ENABLE": 0.0}}, "did NOT announce"), ({"params": {"MAV_GCS_SYSID": 255.0}}, "did NOT announce")])
def test_drill_fails_when_the_loss_would_go_unnoticed(copter, kw, why):
    r = drill(link(copter(**kw)))
    assert not r["ok"] and why in r["detail"]


def test_drill_refuses_an_armed_vehicle_and_never_withholds_there(copter):
    c = copter()
    i = link(c)
    i._telemetry.armed = True
    r = i.link_failsafe_drill()
    i.close()
    assert not r["ok"] and "armed" in r["detail"] and c.trips == 0


def test_drill_stops_at_once_if_the_vehicle_becomes_armed(copter):
    c = copter()
    i = link(c)
    threading.Timer(2.0, lambda: setattr(c, "armed", True)).start()
    r = drill(i)
    assert not r["ok"] and "ARMED" in r["detail"] and i.withhold_companion_heartbeat is False


def verifier(c, tmp_path, *extra):
    m = fleet_manifest(n=1)
    m["vehicles"][0]["endpoints"] = {"mavlink": f"udp:127.0.0.1:{c.port}", "extra_out": [f"127.0.0.1:{c.observer}"]}
    path, out = tmp_path / "m.json", tmp_path / "o.json"
    path.write_text(json.dumps(m))
    p = subprocess.run([sys.executable, VERIFY, "--manifest", str(path), "--vehicle", V0, "--out", str(out),
                        "--limit-s", "20", "--quiet-s", "3", "--observe-s", "3", *extra], capture_output=True, text=True, timeout=170)
    return p.returncode, json.loads(out.read_text()), p.stderr


AUDITED = ("FS_EKF_ACTION", "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT", "FENCE_ENABLE", "ARMING_SKIPCHK")


def load_verifier():
    import importlib.util
    spec = importlib.util.spec_from_file_location("verify_link_failsafe", VERIFY)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_independent_verifier_covers_every_mode(copter, tmp_path, monkeypatch):
    from uavx.safety.failsafe_audit import COMPANION_LEASE_WALL_S
    mod = load_verifier()
    assert mod.LEASE_S == COMPANION_LEASE_WALL_S and mod.OBSERVE_MIN_S == 600.0
    monkeypatch.setattr(mod, "OBSERVE_MIN_S", 3.0)
    c = copter()
    for k in AUDITED:                              # every parameter the audit reads must answer, or the child waits for it
        c.p[k] = 0.0
    m = fleet_manifest(n=1)
    m["vehicles"][0]["endpoints"] = {"mavlink": f"udp:127.0.0.1:{c.port}", "extra_out": [f"127.0.0.1:{c.observer}"]}
    res = mod.run(m, V0, 30.0, 3.0, list(mod.MODES), 3.0)
    assert res["ok"] and res["complete"], res
    assert set(res["modes"]) == {"drill", "exit", "freeze", "stall", "conflict"} and c.trips >= 5
    assert res["modes"]["conflict"]["masked"]["ok"] and res["observe"]["sim_s"] > 2.0
    for k in ("exit", "freeze", "stall", "conflict"):
        assert res["modes"][k]["restored"]["ok"] and res["modes"][k]["detected_sim_s"] > 0.0
    assert c.received <= {"HEARTBEAT", "PARAM_REQUEST_READ"} and c.senders == {250}      # no command of any kind


def test_a_silent_autopilot_is_never_quiet():
    w = load_verifier().Watch(free_port(), 1)
    w.last = time.monotonic() - 9.5                # was heard once, then nothing
    r = w.quiet(3.0)
    assert not r["ok"] and "not heard" in r["detail"]


def test_a_frozen_autopilot_clock_is_never_quiet(copter):
    c = copter()
    w = load_verifier().Watch(c.observer, 1)
    assert w.until(lambda: w.boot is not None, 5.0)
    w.boot += 4.0                                  # the clock does not pass this value during the window
    r = w.quiet(1.0)
    assert not r["ok"] and "clock" in r["detail"]


def test_a_brief_failsafe_between_samples_is_seen():
    w = load_verifier().Watch(free_port(), 1)
    w.last, w.boot, w.status = time.monotonic(), 1.0, 3

    def poll(_):
        w.last, w.trips, w.boot = time.monotonic(), 1, w.boot + 0.2
        time.sleep(0.05)
    w.poll = poll
    r = w.quiet(1.0)
    assert not r["ok"] and "failsafe" in r["detail"]


def test_an_orphaned_child_ends_instead_of_holding_sysid_250(copter, tmp_path):
    c = copter()
    for k in AUDITED:
        c.p[k] = 0.0
    code = ("import subprocess,sys;p=subprocess.Popen([sys.executable,sys.argv[1],'--child',sys.argv[2],'--sysid','1',"
            "'--side',sys.argv[3]]);print(p.pid,flush=True);import os,time\n"
            "t=time.time()\nwhile not os.path.exists(sys.argv[3]) and time.time()-t<30: time.sleep(.1)")
    out = subprocess.run([sys.executable, "-c", code, VERIFY, f"udp:127.0.0.1:{c.port}", str(tmp_path / "s.json")],
                         stdout=subprocess.PIPE, text=True, timeout=60).stdout
    assert (tmp_path / "s.json").exists()
    end = time.monotonic() + 10.0
    while time.monotonic() < end and os.path.exists(f"/proc/{int(out)}"):
        time.sleep(0.2)
    assert not os.path.exists(f"/proc/{int(out)}")


@pytest.mark.parametrize("kw", [{"observe_s": 3.0}, {"modes": ["exit"]}])
def test_a_short_observation_or_missing_mode_is_not_complete(copter, kw):
    mod = load_verifier()
    c = copter()
    for k in AUDITED:
        c.p[k] = 0.0
    m = fleet_manifest(n=1)
    m["vehicles"][0]["endpoints"] = {"mavlink": f"udp:127.0.0.1:{c.port}", "extra_out": [f"127.0.0.1:{c.observer}"]}
    mod.check_mode = lambda *a: {"ok": True, "detail": ""}
    res = mod.run(m, V0, 20.0, 1.0, kw.get("modes", [x for x in mod.MODES if x != "drill"] + ["drill"]), kw.get("observe_s", 0.0))
    assert res["ok"] is False and res["complete"] is False


@pytest.mark.parametrize("kw", [{"deaf": True}, {"masked": True}, {"armed": True}])
def test_independent_verifier_fails_closed(copter, tmp_path, kw):
    c = copter(**kw)
    for k in AUDITED:
        c.p[k] = 0.0
    rc, res, _ = verifier(c, tmp_path, "--modes", "exit")
    assert rc == 1 and res["ok"] is False


def test_a_partial_verification_is_not_a_pass(copter, tmp_path):
    c = copter()
    for k in AUDITED:
        c.p[k] = 0.0
    rc, res, _ = verifier(c, tmp_path, "--modes", "exit")
    assert res["modes"]["exit"]["ok"] and rc == 1 and res["complete"] is False


def backend(c):
    from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
    from uavx.flight.uavsim_binding import load_uavsim_manifest
    m = fleet_manifest(n=1)
    m["vehicles"][0]["endpoints"] = {"mavlink": f"udp:127.0.0.1:{c.port}"}
    return AsyncArduPilotBackend(load_uavsim_manifest(m).vehicles[0], companion_heartbeat_sysid=250)


def test_frozen_event_loop_with_a_live_link_thread_still_trips_the_autopilot(copter):
    """The worst freeze: a long command keeps polling on its own thread while nothing supervises the flight."""
    c = copter()

    async def scenario():
        b = backend(c)
        b.iface.renew_companion_lease(30.0)
        assert await b.connect(10.0)
        b.iface.renew_companion_lease()

        def long_command():                              # like a climb or a guarded return
            end = time.monotonic() + 10.0
            while time.monotonic() < end:
                b.iface.poll_telemetry(0.1)
                b.iface._sleep(0.05)
            return True
        task = asyncio.create_task(b._command("long", long_command, deadline_s=20.0))
        await asyncio.sleep(1.0)
        assert c.trips == 0
        time.sleep(8.5)                                  # event loop frozen; the link thread is not
        trips = c.trips
        await task
        await b.disconnect()
        return trips
    assert asyncio.run(scenario()) == 1


def test_real_backend_runs_the_drill(copter):
    c = copter()

    async def scenario():
        b = backend(c)
        b.iface.renew_companion_lease(300.0)
        assert await b.connect(10.0)
        r = await b.link_failsafe_drill()
        await b.disconnect()
        return r
    r = asyncio.run(scenario())
    assert r["ok"], r


def test_an_audit_that_cannot_be_read_replaces_the_previous_one():
    c = SimpleNamespace(port=free_port())
    b = backend(c)
    b._audit_params, b.failsafe_audit = dict(GOOD_PARAMS), SimpleNamespace(link_loss="LAND_ON_COMPANION_LOSS", params=GOOD_PARAMS)

    def fail(_names):
        raise RuntimeError("link down")
    b.iface.read_params = fail
    asyncio.run(b._run_failsafe_audit())
    assert b.failsafe_audit is None


# ------------------------------------------------------------------------------ the mission gate (real orchestrator)
@pytest.mark.parametrize("path", [ONE, TWO])
@pytest.mark.parametrize("fault", [
    lambda: setattr(Pad, "drill", {"ok": False, "detail": "did NOT announce"}), lambda: setattr(Pad, "drill", {}),
    lambda: Pad.params.update(FS_GCS_ENABLE=7.0), lambda: Pad.params.update(FS_GCS_TIMEOUT=120.0),
    lambda: Pad.params.update(FS_OPTIONS=None), lambda: Pad.params.clear()])
def test_no_vehicle_is_armed_unless_protection_is_proven(pad, tmp_path, path, fault):  # noqa: F811
    fault()
    orch = make(tmp_path, path)
    run(orch)
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED" and never_commanded(pad)


def test_every_vehicle_is_drilled_before_the_first_takeoff(pad, tmp_path):  # noqa: F811
    orch = make(tmp_path, TWO)
    run(orch)
    assert orch._termination_reason == "SHORT_HOP_COMPLETE", orch.preflight_failures
    ev = orch.safety_timeline["prearm_gates"]["link_failsafe"]
    assert {u: e["drill"]["ok"] for u, e in ev.items()} == {V0: True, V5: True}
    assert all(f.iface.renewals > 3 for f in pad.instances) and "lease_lapses" not in orch.safety_timeline
    assert orch._lease_task is None


def test_a_backend_without_a_lease_is_refused(pad, tmp_path, monkeypatch):  # noqa: F811
    orig = Pad.__init__

    def bare(self, *a, **k):
        orig(self, *a, **k)
        del self.iface.renew_companion_lease
    monkeypatch.setattr(Pad, "__init__", bare)
    orch = make(tmp_path)
    run(orch)
    assert any("tied to mission supervision" in f for f in orch.preflight_failures) and never_commanded(pad)


def test_dead_supervision_stops_renewal_while_airborne(pad, tmp_path):  # noqa: F811
    """The safety loop hangs but the event loop lives: heartbeats must stop, not continue on a technicality."""
    orch = make(tmp_path)
    orch.SUPERVISION_STALL_S, orch.LEASE_PERIOD_S = 0.3, 0.05

    async def scenario():
        assert await orch.initialize()
        (f,) = pad.instances
        f.state.armed, f.state.in_air, f.state.relative_altitude_m = True, True, 20.0
        orch._mission_phase = "HOLD"
        await asyncio.sleep(0.6)
        n = f.iface.renewals
        await asyncio.sleep(0.4)
        assert f.iface.renewals == n
        orch._supervised_at = time.monotonic()
        await asyncio.sleep(0.15)
        assert f.iface.renewals > n
        await orch._stop_lease()
    asyncio.run(scenario())


def test_a_thawed_mission_ends_instead_of_carrying_on(pad, tmp_path, monkeypatch):  # noqa: F811
    import uavx.swarm_orchestrator as om
    monkeypatch.setattr(om, "COMPANION_LEASE_WALL_S", 0.6)
    orch = make(tmp_path)
    at_phase(orch, "HOLD", lambda o: time.sleep(1.5), when=all_called("takeoff"))      # the whole process freezes
    run(orch)
    assert orch._termination_reason == "SUPERVISION_LAPSED"
    assert orch.safety_timeline["lease_lapses"] and not calls_of(pad.instances[0], "goto_location")
    landed(orch, pad)


def test_the_autopilots_failsafe_announcement_is_a_safety_event(pad, tmp_path):  # noqa: F811
    orch = make(tmp_path)
    at_phase(orch, "HOLD", lambda o: setattr(pad.instances[0].iface, "gcs_failsafe_active", True), when=all_called("takeoff"))
    run(orch)
    assert orch._termination_reason == "SAFETY_RECOVERY_REQUIRED"
    assert "AUTOPILOT_GCS_FAILSAFE" in {e["kind"] for e in orch.safety_timeline["safety_events"]}
    assert not calls_of(pad.instances[0], "goto_location")


def test_mission_never_commands_a_vehicle_the_autopilot_is_landing(pad, tmp_path):  # noqa: F811
    orch = make(tmp_path)
    seen = []

    def failsafe_land(_o):
        f = pad.instances[0]
        f.state.flight_mode, f.iface.gcs_failsafe_active = "LAND", True
        seen.append(len(f.calls))
        asyncio.get_running_loop().call_later(0.2, lambda: (
            setattr(f.state, "armed", False), setattr(f.state, "in_air", False), setattr(f.state, "relative_altitude_m", 0.0)))
    at_phase(orch, "HOLD", failsafe_land, when=all_called("takeoff"))
    run(orch)
    assert orch._termination_reason != "SHORT_HOP_COMPLETE"
    assert [c for c in pad.instances[0].calls[seen[0]:] if c[0] not in ("disconnect",)] == []


# ------------------------------------------------------------------------------ separation decision
def test_separation_counts_an_armed_vehicle_at_ten_centimetres(pad, tmp_path):  # noqa: F811
    orch = make(tmp_path, TWO)

    async def scenario():
        assert await orch.initialize()
        a, b = pad.instances
        a.state.armed, a.state.in_air, a.state.relative_altitude_m = True, True, 5.0
        b.state.local_x_m, b.state.local_y_m = a.state.local_x_m, a.state.local_y_m + 6.0
        b.state.relative_altitude_m = 0.1
        orch._separation_tick(0.0)
        assert orch.safety_timeline["safety_events"] == []            # grounded and disarmed: excluded
        b.state.armed = True                                          # in_air is still False
        orch._separation_tick(0.0)
        assert {e["uav"] for e in orch.safety_timeline["safety_events"]} == {V0, V5}
        await orch._stop_lease()
    asyncio.run(scenario())


def test_command_line_refuses_two_vehicles_without_enforcement(monkeypatch):
    sys.path.insert(0, os.path.join(ROOT, "scripts"))
    import run_swarm_mission as rsm
    for n, enforced, refused in ((1, False, False), (2, True, False), (2, False, True)):
        o = SimpleNamespace(sim_mode="sitl", fleet_identities=[1] * n, fleet_safety_cfg=SimpleNamespace(enforce_min_separation=enforced))
        if refused:
            with pytest.raises(SystemExit) as e:
                rsm.refuse_unseparated_fleet(o)
            assert e.value.code == 2
        else:
            rsm.refuse_unseparated_fleet(o)


def test_campaign_refuses_the_neighbouring_pad_configuration(tmp_path):
    (tmp_path / "m.json").write_text(json.dumps(manifest(2)))
    p = subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "run_mission_campaign.py"), "--config",
                        "config/uavsim_2uav_campaign.yaml", "--uavsim-manifest", str(tmp_path / "m.json"),
                        "--log-root", str(tmp_path / "log")], capture_output=True, text=True, cwd=ROOT)
    assert p.returncode == 2 and "20 m rule" in p.stderr + p.stdout


@pytest.mark.parametrize('request_streams', [False, True])
def test_connection_stream_requests_can_be_disabled_for_passive_verifier(monkeypatch, request_streams):
    from unittest.mock import Mock
    from uavx.flight import ardupilot_interface as module
    hb = Mock()
    hb.get_srcSystem.return_value = 1
    hb.get_srcComponent.return_value = module.AUTOPILOT_COMPONENT_ID
    conn = Mock()
    conn.wait_heartbeat.return_value = hb
    conn.motors_armed.return_value = False
    monkeypatch.setattr(module.mavutil, 'mavlink_connection', Mock(return_value=conn))
    interface = module.ArduPilotFlightInterface('u', sysid=1, mavlink_endpoint='udp:127.0.0.1:14550')
    monkeypatch.setattr(interface, 'poll_telemetry', Mock())
    assert interface.connect(1., request_streams=request_streams)
    assert conn.mav.request_data_stream_send.called is request_streams
    assert conn.mav.command_long_send.called is request_streams
