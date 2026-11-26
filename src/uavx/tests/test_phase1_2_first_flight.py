"""
Phase 1.2: world frame under EKF3, flight pins, heartbeat impostors, ground-truth guard, autopilot failsafe events, and the
first-flight geometry on the recorded Webots pads. OFFLINE ONLY: fakes and loopback; nothing here is ArduPilot evidence.
"""
import hashlib
import json
import math
import os
import subprocess
import sys
from types import SimpleNamespace

import pytest

from uavx.config import load_mission_config
from uavx.coordinates import gps_to_local_xy
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.flight.uavsim_binding import load_uavsim_manifest, spawn_frame_problems, world_origin_from_manifest
from uavx.safety.flight_pins import ROOT, flight_pin_problems, ground_truth_guard
from uavx.tests.test_phase1_1_first_flight import (  # noqa: F401
    ONE, TWO, Pad, V0, V5, landed, make, manifest, never_commanded, pad, run)
from uavx.tests.test_phase2d_compliance import FakeConn, FakeMsg
from uavx.tests.test_phase2f_1b2_short_hop import calls_of
from uavx.tests.test_phase2f_multi_uav import fleet_fake  # noqa: F401
from uavx.tests.test_phase2f_1c0_safety import all_called, at_phase

LAT0, LON0 = -35.389138, 149.219188
PAD = (-356.0, -15.0)
K = 111318.84502145034


def geo(e, n):
    lat = LAT0 + n / K
    return lat, LON0 + e / (K * math.cos(math.radians((lat + LAT0) / 2)))


# ------------------------------------------------------------------------------------------- world frame (real interface)
class Conn(FakeConn):
    def on_command(self, command, params):
        self.requests = getattr(self, "requests", []) + [(command, params[0] if params else None)]


def iface(world=True):
    i = ArduPilotFlightInterface("t", sysid=1, mavlink_endpoint="udp:127.0.0.1:15999")
    i._conn = Conn()
    i._telemetry.flight_mode = "GUIDED"
    if world:
        i.enable_world_frame(LAT0, LON0)
    return i


def origin(e, n):
    lat, lon = geo(e, n)
    return FakeMsg("GPS_GLOBAL_ORIGIN", latitude=round(lat * 1e7), longitude=round(lon * 1e7), altitude=580000)


def local(e, n, u=0.0):
    return FakeMsg("LOCAL_POSITION_NED", x=n, y=e, z=-u, vx=0.0, vy=0.0, vz=0.0, time_boot_ms=1000)


def fused(e, n):
    lat, lon = geo(e, n)
    return FakeMsg("GLOBAL_POSITION_INT", lat=round(lat * 1e7), lon=round(lon * 1e7), alt=580000, relative_alt=0, hdg=0,
                   time_boot_ms=1000)


def raw_gps(e, n):
    lat, lon = geo(e, n)
    return FakeMsg("GPS_RAW_INT", lat=round(lat * 1e7), lon=round(lon * 1e7), satellites_visible=10, fix_type=3)


def feed(i, *msgs):
    i._conn.queue += msgs
    i.poll_telemetry(0.05)


def sent_positions(i):
    return [m for m in i._conn.sent if "position_target" in m[0]]


@pytest.fixture
def capture(monkeypatch):
    out = []

    def patch(i):
        i._conn.mav.set_position_target_local_ned_send = lambda *a: out.append(a[5:8])
        i._conn.mav.command_long_send = lambda *a: out.append(("cmd", a[2], a[4]))
        return out
    return patch


def test_ekf3_pad_origin_is_converted_both_ways(capture):
    i = iface()
    out = capture(i)
    feed(i, origin(*PAD), local(0.0, 0.0), fused(*PAD), raw_gps(*PAD))
    assert math.dist((i.telemetry.local_x_m, i.telemetry.local_y_m), PAD) < 0.05
    assert i.world_frame_problems() == []
    out.clear()
    assert i.send_position_target_enu(PAD[0] + 40.0, PAD[1], 20.0) is True       # the first-flight leg
    north, east, down = out[0]
    assert abs(east - 40.0) < 0.05 and abs(north) < 0.05 and down == -20.0       # NOT 316 m west of the pad


def test_type_10_world_origin_gives_the_same_numbers_as_before(capture):
    a, b = iface(), iface(world=False)
    oa, ob = capture(a), None
    feed(a, origin(0.0, 0.0), local(*PAD))
    feed(b, local(*PAD))
    assert math.dist((a.telemetry.local_x_m, a.telemetry.local_y_m), (b.telemetry.local_x_m, b.telemetry.local_y_m)) < 0.02
    oa.clear()
    a.send_position_target_enu(-316.0, -15.0, 20.0)
    assert math.dist(oa[0][:2], (-15.0, -316.0)) < 0.02 and ob is None


def test_nothing_is_published_or_sent_before_the_origin_is_known(capture):
    i = iface()
    out = capture(i)
    feed(i, local(0.0, 0.0))
    assert i.position_received is False and i.rx_age_s("position") is None
    assert ("cmd", 512, 49) in out                                                # asked for GPS_GLOBAL_ORIGIN, read-only
    out.clear()
    assert i.send_position_target_enu(0.0, 0.0, 20.0) is False
    assert i.goto_location_enu(0.0, 0.0, 20.0, timeout_s=0.2) is False
    i.hover(0.1)
    assert [m for m in out if m[0] != "cmd"] == []
    assert "not reported" in i.world_frame_problems()[0]


def test_the_frame_is_off_unless_asked_for(capture):
    i = iface(world=False)
    out = capture(i)
    feed(i, origin(*PAD), local(1.0, 2.0))
    assert (i.telemetry.local_x_m, i.telemetry.local_y_m) == (1.0, 2.0) and out == []
    assert i.world_frame_problems() == ["world frame not enabled"]


def test_origin_moving_while_armed_is_a_fault_not_a_jump(capture):
    i = iface()
    out = capture(i)
    feed(i, origin(*PAD), local(0.0, 0.0))
    i._telemetry.armed = True
    feed(i, origin(0.0, 0.0), local(0.0, 0.0))
    assert "moved while armed" in i.world_frame_fault
    assert math.dist((i.telemetry.local_x_m, i.telemetry.local_y_m), PAD) < 0.05  # last good position, not (0, 0)
    out.clear()
    assert i.send_position_target_enu(*PAD, 20.0) is False and out == []


def test_origin_may_settle_before_arming(capture):
    i = iface()
    capture(i)
    feed(i, origin(PAD[0] + 3, PAD[1]), origin(*PAD), local(0.0, 0.0))
    assert i.world_frame_fault is None and math.dist((i.telemetry.local_x_m, i.telemetry.local_y_m), PAD) < 0.05


@pytest.mark.parametrize("msgs,word", [
    ((origin(*PAD), local(-356.0, -15.0), fused(-356.0, -15.0), raw_gps(-356.0, -15.0)), "disagrees"),   # wrong-frame local
    ((origin(*PAD), local(0.0, 0.0), fused(*PAD)), "stale gps"), ((origin(*PAD), local(0, 0), raw_gps(*PAD)), "global_position"),
    ((origin(*PAD), local(0, 0), fused(*PAD), raw_gps(PAD[0] + 9, PAD[1])), "GPS by"),
    ((origin(*PAD), local(0, 0), fused(*PAD), FakeMsg("GPS_RAW_INT", lat=0, lon=0, satellites_visible=0, fix_type=0)), "raw"),
    ((origin(9000.0, 0.0), local(0, 0), fused(*PAD), raw_gps(*PAD)), "not near")])
def test_disagreement_or_silence_refuses(capture, msgs, word):
    i = iface()
    capture(i)
    feed(i, *msgs)
    problems = i.world_frame_problems()
    assert problems and word in " ".join(problems)


@pytest.mark.parametrize("bad", [(0.0, 0.0), (float("nan"), 1.0), (91.0, 0.0), (0.0, 181.0)])
def test_unusable_world_origin_is_rejected(bad):
    with pytest.raises(ValueError):
        ArduPilotFlightInterface("t").enable_world_frame(*bad)


def test_home_is_reported_in_the_world_frame(capture):
    i = iface()
    capture(i)
    home = FakeMsg("HOME_POSITION", x=0.0, y=0.0, z=0.0)
    feed(i, home)
    assert i.home_enu is None                       # unknown frame: no home claimed
    feed(i, origin(*PAD), home)
    assert math.dist(i.home_enu[:2], PAD) < 0.05


# ------------------------------------------------------------------------------------------------ manifest
def test_manifest_origin_must_be_stated():
    for world in ({}, {"origin": {}}, {"origin": {"latitude_deg": 0.0, "longitude_deg": 0.0}},
                  {"origin": {"latitude_deg": "x", "longitude_deg": 1}}):
        m = manifest(n=1)
        m["world"] = {"name": "w", **world}
        with pytest.raises(ValueError, match="origin"):
            world_origin_from_manifest(load_uavsim_manifest(m))


def test_pad_geo_mismatch_is_refused(pad, tmp_path):  # noqa: F811
    m = manifest()
    m["vehicles"][0]["spawn"]["geo"][0] += 0.0001
    orch = make(tmp_path, man=m)
    run(orch)
    assert any("geographic pad differ" in f for f in orch.preflight_failures) and never_commanded(pad)
    del m["vehicles"][0]["spawn"]["geo"]
    assert spawn_frame_problems(load_uavsim_manifest(m), load_uavsim_manifest(m).vehicles[0])


@pytest.mark.parametrize("frame,match", [("legacy", "manifest_origin"), ("other", "not known")])
def test_ekf3_gate_without_the_world_frame_is_a_configuration_error(pad, tmp_path, frame, match):  # noqa: F811
    with pytest.raises(ValueError, match=match):
        make(tmp_path, mutate=lambda c: setattr(c.flight_backend, "local_frame", frame))


# ------------------------------------------------------------------------------------------------ mission gates
@pytest.mark.parametrize("path", [ONE, TWO])
@pytest.mark.parametrize("fault,word", [
    (lambda: setattr(Pad, "pins", ["arducopter: not running here"]), "flight pins"),
    (lambda: setattr(Pad, "frame", ["world frame disagrees with the GPS by 356.0 m"]), "world frame")])
def test_pins_or_frame_problem_means_no_vehicle_is_commanded(pad, tmp_path, path, fault, word):  # noqa: F811
    fault()
    orch = make(tmp_path, path)
    run(orch)
    assert orch._termination_reason == "FLEET_PREFLIGHT_FAILED" and never_commanded(pad)
    assert any(word in f for f in orch.preflight_failures)


@pytest.mark.parametrize("late", [False, True])
def test_another_sender_of_our_heartbeat_sysid_is_refused(pad, tmp_path, monkeypatch, late):  # noqa: F811
    name = "link_failsafe_drill" if late else "_run_failsafe_audit"
    orig = getattr(Pad, name)

    async def hooked(self):
        r = await orig(self)
        self.iface.foreign_detail[(250, 190, "HEARTBEAT", "TELEMETRY_OTHER_SYSID")] = 3
        return r
    monkeypatch.setattr(Pad, name, hooked)
    orch = make(tmp_path)
    run(orch)
    assert any("our heartbeat sysid 250" in f for f in orch.preflight_failures) and never_commanded(pad)
    ev = orch.safety_timeline["prearm_gates"]["link_failsafe"][V0]
    assert (ev["drill"] is None) is (not late)                   # an early impostor is refused before the drill


def test_real_interface_records_an_impostor():
    i = iface(world=False)
    feed(i, FakeMsg("HEARTBEAT", get_srcSystem=lambda: 250, get_srcComponent=lambda: 190))
    detail = {k: v for k, v in i.foreign_detail.items() if k[0] == 250}
    assert list(detail.values()) == [1]


def test_backend_receives_the_manifest_origin(pad, tmp_path):  # noqa: F811
    orch = make(tmp_path)
    run(orch)
    assert pad.instances[0].kw["world_origin_geo"] == (LAT0, LON0)
    assert pad.instances[0].kw["companion_heartbeat_sysid"] == 250


# ------------------------------------------------------------------------------------------------ autopilot failsafe events
@pytest.mark.parametrize("text,counts", [("Radio Failsafe", 1), ("Radio Failsafe - Continuing Landing", 1),
                                         ("Radio Failsafe Cleared", 0), ("EKF Failsafe: changed to LAND Mode", 1),
                                         ("Dead Reckoning started", 1), ("Battery Failsafe", 1), ("GCS Failsafe", 0)])
def test_failsafe_texts_are_logged_with_both_clocks(text, counts):
    i = iface(world=False)
    i.autopilot_time_s = 12.5
    feed(i, FakeMsg("STATUSTEXT", text=text, get_srcSystem=lambda: 1, get_srcComponent=lambda: 1),
         FakeMsg("STATUSTEXT", text=text, get_srcSystem=lambda: 1, get_srcComponent=lambda: 154))   # gimbal: ignored
    (e,) = list(i.failsafe_log)
    assert e["text"] == text and e["autopilot_s"] == 12.5 and e["epoch_s"] > 1e9
    assert i.failsafe_announcements == counts


def test_a_radio_failsafe_in_flight_ends_progression_and_is_timestamped(pad, tmp_path):  # noqa: F811
    orch = make(tmp_path)

    def announce(o):
        for d in o.drones.values():
            d.iface.failsafe_announcements, d.iface.failsafe_log = 1, [{"text": "Radio Failsafe"}]
    at_phase(orch, "HOLD", announce, when=all_called("takeoff"))
    run(orch)
    (ev,) = [e for e in orch.safety_timeline["safety_events"] if e["kind"] == "AUTOPILOT_FAILSAFE"]
    assert ev["epoch_s"] > 1e9 and "autopilot_s" in ev
    assert orch._termination_reason != "SHORT_HOP_COMPLETE"
    assert orch.safety_timeline["autopilot_failsafe_log"] == [{"text": "Radio Failsafe"}]
    landed(orch, pad)


# ------------------------------------------------------------------------------------------------ pins
def sha(b):
    return hashlib.sha256(b).hexdigest()


@pytest.fixture
def pinned(tmp_path):
    root, proc = tmp_path / "repo", tmp_path / "proc"
    for d in ("src", "scripts", "config"):
        (root / d).mkdir(parents=True)
        (root / d / "f.txt").write_text(d)
    ov = b"FS_OPTIONS 24\n"
    (root / "config/uavsim_link_failsafe_overlay.parm").write_bytes(ov)
    (root / "config/one.yaml").write_text("a: 1\n")
    for a in (["init", "-q"], ["add", "."], ["-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qm", "t"]):
        subprocess.run(["git", "-C", str(root), *a], check=True)
    head = subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    man = tmp_path / "m.json"
    man.write_text("{}")
    for pid, name, exe in ((11, "arducopter", b"AP"), (12, "webots-bin", b"WB"), (13, "arducopter", b"AP")):
        d = proc / str(pid)
        (d / "root/params").mkdir(parents=True)
        (d / "comm").write_text(name + "\n")
        (d / "exe").write_bytes(exe)
        (d / "root/params/ov.parm").write_bytes(ov)
        (d / "root/params/iris.parm").write_bytes(b"x")
        (d / "cmdline").write_bytes(b"\0".join([name.encode(), b"--defaults", b"/params/iris.parm,/params/ov.parm", b""]))
    pins = {"mission_commit": head, "processes": {"arducopter": sha(b"AP"), "webots-bin": sha(b"WB")},
            "sitl_last_defaults_sha256": sha(ov), "manifest": str(man), "config": "config/one.yaml",
            "files": {"config/uavsim_link_failsafe_overlay.parm": sha(ov), "config/one.yaml": sha(b"a: 1\n"),
                      str(man): sha(b"{}")}}

    def check(change=None):
        if change:
            change(pins, root, proc, man)
        f = tmp_path / "pins.json"
        f.write_text(json.dumps(pins))
        return flight_pin_problems(str(f), str(root), str(proc))
    return check


def test_matching_pins_pass(pinned):
    assert pinned() == []


@pytest.mark.parametrize("change", [
    lambda p, r, x, m: p.update(mission_commit="0" * 40), lambda p, r, x, m: p.update(mission_commit="short"),
    lambda p, r, x, m: (r / "src/f.txt").write_text("edited"), lambda p, r, x, m: (r / "src/new.py").write_text("x"),
    lambda p, r, x, m: m.write_text("{ }"), lambda p, r, x, m: p["files"].pop(str(m)),
    lambda p, r, x, m: p["files"].pop("config/uavsim_link_failsafe_overlay.parm"), lambda p, r, x, m: p["processes"].pop("webots-bin"),
    lambda p, r, x, m: p["processes"].update(arducopter="z" * 64), lambda p, r, x, m: (x / "13/exe").write_bytes(b"other"),
    lambda p, r, x, m: (x / "12/exe").unlink(), lambda p, r, x, m: (x / "12/comm").write_text("gone\n"),
    lambda p, r, x, m: (x / "13/cmdline").write_bytes(b"arducopter\0--defaults\0/params/ov.parm,/params/iris.parm\0"),
    lambda p, r, x, m: (x / "13/cmdline").write_bytes(b"arducopter\0"), lambda p, r, x, m: (x / "11/root/params/ov.parm").write_bytes(b"FS_OPTIONS 16\n"),
    lambda p, r, x, m: p.update(sitl_last_defaults_sha256="a" * 64), lambda p, r, x, m: p.pop("files")])
def test_any_pin_mismatch_is_a_problem(pinned, change):
    assert pinned(change)


def test_missing_pins_are_a_problem(tmp_path):
    assert flight_pin_problems(None) and flight_pin_problems(str(tmp_path / "none.json"))
    (tmp_path / "bad.json").write_text("[]")
    assert flight_pin_problems(str(tmp_path / "bad.json"))


@pytest.mark.parametrize("name,ok", [("/r/INT.judge/x", False), ("/a/roi_schedule.json", False), ("/w/pushpak.wbt", False),
                                     ("/a/manifest.json", True), ("/logs/run/telemetry.csv", True)])
def test_ground_truth_guard(name, ok):
    if ok:
        ground_truth_guard("open", (name, "r", 0))
    else:
        with pytest.raises(PermissionError):
            ground_truth_guard("open", (name, "r", 0))


def test_ground_truth_guard_blocks_a_real_open(tmp_path):
    f = tmp_path / "ground_truth.json"
    f.write_text("{}")
    code = ("import sys;sys.path.insert(0,%r);from uavx.safety.flight_pins import ground_truth_guard as g;"
            "sys.addaudithook(g);open(%r)" % (os.path.join(ROOT, "src"), str(f)))
    p = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert p.returncode != 0 and "PermissionError" in p.stderr


# ------------------------------------------------------------------------------------------------ geometry (Tasks 2 and 5)
@pytest.mark.parametrize("path,pads", [(ONE, {V0: (-356.0, -15.0)}), (TWO, {V0: (-356.0, -15.0), V5: (-356.0, 15.0)})])
def test_route_on_the_recorded_pads_stays_on_the_apron_and_inside_every_limit(pad, tmp_path, path, pads):  # noqa: F811
    """Pads as in the INT-02 Webots manifest (23 Nov). The forest starts at x = -250."""
    orch = make(tmp_path, path)
    run(orch)
    gf, cfg = orch.config.safety.geofence, orch.config
    ends = {}
    for f in pad.instances:
        assert tuple(f.vehicle.spawn_enu[:2]) == pads[f.uav_id]
        (goto,) = calls_of(f, "goto_location")
        x, y = gps_to_local_xy(goto[1], goto[2])
        ends[f.uav_id] = (x, y)
        assert math.dist((x, y), (pads[f.uav_id][0] + 40.0, pads[f.uav_id][1])) < 0.01
        for t in [k / 20 for k in range(21)]:
            px = pads[f.uav_id][0] + 40.0 * t
            assert gf.min_x_m + 20 <= px <= -250.0 - 50.0 and gf.min_y_m <= y <= gf.max_y_m
            assert math.dist((px, y), (cfg.gcs.local_x_m, cfg.gcs.local_y_m)) < 100.0      # radio range
        alt = orch.altitude_plan.altitude(f.uav_id)
        assert 20.0 <= alt <= 25.0 < cfg.flight_backend.max_altitude_m <= gf.max_alt_m
        assert len(calls_of(f, "return_to_spawn")) == 1
    if len(ends) == 2:
        assert math.dist(*pads.values()) == 30.0 and math.dist(*ends.values()) > 29.9      # parallel legs: 30 m throughout
        assert orch.metrics_logger is not None
    if path == ONE:
        assert orch.altitude_plan.altitude(V0) == 20.0


@pytest.mark.parametrize("sel", ["1,2", "1,3", "1,4", "1,5x", "5,6"])
def test_two_uav_file_refuses_pads_closer_than_the_rule(pad, tmp_path, sel):  # noqa: F811
    sel = sel.replace("5x", "4")
    orch = make(tmp_path, TWO, mutate=lambda c: setattr(c.flight_backend, "uavsim_vehicles", sel))
    run(orch)
    assert never_commanded(pad) and orch._termination_reason == "FLEET_PREFLIGHT_FAILED"


def test_two_uav_recovery_is_one_descent_at_a_time_and_gates_cover_both():
    cfg = load_mission_config(TWO).flight_backend
    assert cfg.fleet_safety["max_concurrent_descents"] == 1 and cfg.fleet_safety["enforce_min_separation"] is True
    assert cfg.uavsim_vehicles == "1,6" and cfg.local_frame == "manifest_origin" and cfg.companion_heartbeat_sysid == 250


def test_first_flight_sequence_is_the_authorized_one():
    cfg = load_mission_config(ONE)
    h, f = cfg.flight_backend.short_hop, cfg.flight_backend.fleet_safety
    assert (f["base_layer_alt_m"], h["hold_sim_s"], h["leg_east_m"], h["leg_north_m"], h["dwell_sim_s"]) == (20.0, 10.0, 40.0, 0.0, 20.0)
    assert cfg.flight_backend.uavsim_vehicles == "1"
    # Phase 1.2 rev 3 (phase card: "correct camera"): live frames are required and identity-checked; the AI detector
    # stays off. Before rev 3 this asserted camera_pipeline_enabled is False.
    assert cfg.perception.camera_pipeline_enabled is True and h["require_camera"] is True
    assert cfg.perception.object_detection_enabled is False
    assert SimpleNamespace(**f).min_prearm_rtf == 0.5
