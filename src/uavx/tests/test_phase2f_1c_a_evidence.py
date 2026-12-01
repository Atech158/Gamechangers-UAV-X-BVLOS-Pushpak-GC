"""
Phase 2F-1c-A: mission-side per-vehicle telemetry log, per-phase altitude statistics, two-source position check and
tlog analysis. MOCKED / SYNTHETIC ONLY: fake backends and hand-built MAVLink packets. Nothing here is evidence about a
real or simulated aircraft.
"""

import asyncio
import csv
import math
import os
import struct
import time
from types import SimpleNamespace

import pytest

import uavx.swarm_orchestrator as orch_mod
from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
from uavx.telemetry import fleet_evidence as ev
from uavx.telemetry import fleet_telemetry_log as tl
from uavx.tests.test_phase2f_1b2_short_hop import HopFake, _msg, calls_of, hop_orch
from uavx.tests.test_phase2f_1c0_safety import SafeFake, fast
from uavx.tests.test_phase2f_multi_uav import _Conn, _hb, fleet_fake  # noqa: F401  (fixture)

V0, V1 = "ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"


# =============================================================================== constants stay tied to the code

def test_evidence_thresholds_equal_the_flight_code_values():
    from uavx.flight.ardupilot_async_backend import LINK_FRESH_WALL_S
    from uavx.flight.fleet_safety import FleetSafetyConfig
    from uavx.flight.guarded_rts import RtsPolicy
    from uavx.safety.failsafe_policy import FailsafePolicy
    assert tl.FRESH_WALL_S == LINK_FRESH_WALL_S == RtsPolicy().telemetry_stale_s
    assert tl.BATTERY_FRESH_WALL_S == FailsafePolicy().battery_stale_wall_s
    assert tl.GPS_MIN_FIX == FailsafePolicy().gps_min_fix
    cfg = FleetSafetyConfig()
    assert ev.ALT_P95_LIMIT_M == cfg.altitude_hold_error_m
    assert math.isclose(ev.H_SEPARATION_M, cfg.required_horizontal_separation_m)
    assert ev.POSITION_AGREEMENT_M == RtsPolicy().pad_tolerance_m


# =============================================================================== interface: raw evidence fields

def _iface(monkeypatch, conn, sysid=1):
    import uavx.flight.ardupilot_interface as mod
    monkeypatch.setattr(mod.mavutil, "mavlink_connection", lambda *a, **k: conn)
    iface = ArduPilotFlightInterface(uav_id=f"v{sysid}", sysid=sysid, mavlink_endpoint="udp:127.0.0.1:14650")
    assert iface.connect(timeout_s=1.0) is True
    return iface


def test_interface_keeps_raw_battery_minus_one_and_landed_state_without_changing_control_values(monkeypatch):
    conn = _Conn(heartbeats=[_hb(1)])
    iface = _iface(monkeypatch, conn)
    sys_status = dict(voltage_battery=12000, current_battery=-1)
    conn.msgs = [_msg(1, 1, "SYS_STATUS", battery_remaining=73, **sys_status)]
    iface.poll_telemetry(timeout_s=0.2)
    assert iface.battery_remaining_raw == 73 and iface.telemetry.battery_percentage == 73.0
    conn.msgs = [_msg(1, 1, "SYS_STATUS", battery_remaining=-1, **sys_status),
                 _msg(1, 1, "EXTENDED_SYS_STATE", landed_state=1, vtol_state=0),
                 _msg(1, 1, "GLOBAL_POSITION_INT", lat=-353891380, lon=1492191880, alt=580000, relative_alt=20000,
                      hdg=65535, time_boot_ms=9000)]
    iface.poll_telemetry(timeout_s=0.2)
    assert iface.battery_remaining_raw == -1                     # now visible as "autopilot does not know"
    assert iface.telemetry.battery_percentage == 73.0            # control value unchanged (existing behaviour)
    assert iface.landed_state_raw == 1 and iface.rx_age_s("extended_sys_state") is not None
    assert iface.rx_age_s("global_position") is not None and iface.rx_age_s("position") is None  # kinds stay distinct


def test_interface_ignores_extended_sys_state_from_another_sysid(monkeypatch):
    conn = _Conn(heartbeats=[_hb(1)])
    iface = _iface(monkeypatch, conn)
    conn.msgs = [_msg(2, 1, "EXTENDED_SYS_STATE", landed_state=1, vtol_state=0)]
    iface.poll_telemetry(timeout_s=0.2)
    assert iface.landed_state_raw is None and iface.rx_age_s("extended_sys_state") is None


def test_attitude_records_roll_pitch_and_rejects_non_autopilot_component():
    conn = _Conn(heartbeats=[_hb(1)])
    iface = ArduPilotFlightInterface(uav_id="v1", sysid=1, mavlink_endpoint="udp:127.0.0.1:14650")
    iface._conn = conn
    conn.msgs = [_msg(1, 2, "ATTITUDE", roll=1.0, pitch=1.0, yaw=0.0, time_boot_ms=1000)]
    iface.poll_telemetry(timeout_s=0.2)
    assert iface.rx_age_s("attitude") is None
    conn.msgs = [_msg(1, 1, "ATTITUDE", roll=0.1, pitch=-0.2, yaw=0.3, time_boot_ms=2000)]
    iface.poll_telemetry(timeout_s=0.2)
    assert iface.telemetry.roll_deg == pytest.approx(math.degrees(0.1))
    assert iface.telemetry.pitch_deg == pytest.approx(math.degrees(-0.2))
    assert iface.rx_age_s("attitude") is not None


# =============================================================================== one row from one backend

class RowBackend:
    def __init__(self, sysid=1, bound=1, uav_id=V0, ages=None, fix="FIX_3"):
        self.uav_id = uav_id
        self.vehicle = SimpleNamespace(sysid=sysid)
        self.iface = SimpleNamespace(_target_system=bound, landed_state_raw=2, battery_remaining_raw=-1)
        self.state = SimpleNamespace(local_x_m=-316.0, local_y_m=-15.0, relative_altitude_m=20.1, armed=True,
                                     flight_mode="GUIDED", battery_percentage=81.0, gps_fix_type=fix,
                                     ground_speed_m_s=0.0, velocity_ned=(3.0, 4.0, 0.0))
        self.true_geo = (-35.3891, 149.2152, 600.1)
        self._ages = {"position": 0.2, "global_position": 0.3, "heartbeat": 0.5, "gps": 0.4, "battery": 1.0,
                      "extended_sys_state": 0.6} if ages is None else ages

    def rx_age_s(self, kind):
        return self._ages.get(kind)


def test_row_is_valid_and_carries_raw_values_and_both_timestamps():
    row = tl.sample_vehicle(V0, 1, RowBackend(), "LEG", "LEG", wall=1000.0, mono=50.0)
    assert row["validity"] == "VALID" and row["identity_ok"] == 1 and row["bound_sysid"] == 1
    assert row["utc"].startswith("1970-01-01T00:16:40") and row["mono_s"] == 50.0
    assert row["battery_autopilot_raw"] == -1 and row["battery_effective_pct"] == 81.0   # both kept, never merged
    assert row["landed_state_raw"] == 2 and row["gps_fix"] == 3 and row["ground_speed_mps"] == 5.0
    assert row["lat_deg"] == -35.3891 and row["enu_y_m"] == -15.0


@pytest.mark.parametrize("backend,reason", [
    (RowBackend(bound=2), "IDENTITY_MISMATCH"),
    (RowBackend(sysid=2), "IDENTITY_MISMATCH"),
    (RowBackend(uav_id=V1), "IDENTITY_MISMATCH"),
    (RowBackend(ages={"heartbeat": 0.1, "gps": 0.1}), "NO_POSITION"),
    (RowBackend(ages={"position": 9.0, "heartbeat": 0.1, "gps": 0.1}), "STALE_POSITION"),
    (RowBackend(ages={"position": 0.1, "heartbeat": 6.0, "gps": 0.1}), "STALE_HEARTBEAT"),
    (RowBackend(fix="FIX_2"), "NO_GPS_FIX"),
    (RowBackend(fix="NONE"), "NO_GPS_FIX"),
])
def test_row_validity_names_every_failure(backend, reason):
    row = tl.sample_vehicle(V0, 1, backend, "HOLD", "HOLD")
    assert row["validity"] != "VALID" and reason in row["validity"].split("|")


def test_log_never_substitutes_another_vehicle_and_flushes_each_row(tmp_path):
    backends = {V0: RowBackend()}                                   # vehicle 1 has no backend at all
    log = tl.FleetTelemetryLog(str(tmp_path), {V0: 1, V1: 2}, backends=lambda: backends,
                               fleet_phase=lambda: "HOLD", vehicle_phase=lambda n: "HOLD", period_s=0.05)

    async def scenario():
        log.start()
        await asyncio.sleep(0.2)
        mid_rows = list(csv.DictReader(open(log.paths[V0])))       # readable while running: nothing buffered away
        await log.stop()
        return mid_rows
    mid = asyncio.run(scenario())
    assert len(mid) >= 2
    assert log.rows[V1] == 0 and log.missing_backend[V1] >= 2
    assert list(csv.DictReader(open(log.paths[V1]))) == []          # header only: no substituted data
    assert all(r["vehicle"] == V0 and r["expected_sysid"] == "1" for r in csv.DictReader(open(log.paths[V0])))


# =============================================================================== mission integration (fake fleet)

class LogFake(SafeFake):
    """SafeFake with the backend attributes the log reads, a visible climb, and a return that goes GUIDED -> LAND."""

    def __init__(self, vehicle, uav_id, **kw):
        super().__init__(vehicle, uav_id, **kw)
        self.iface.landed_state_raw, self.iface.battery_remaining_raw = 1, 90
        self.true_geo = (-35.38 - int(vehicle.sysid) * 1e-4, 149.21, 580.0)
        self.state.gps_fix_type, self.state.battery_percentage = "FIX_3", 90.0
        self.state.local_x_m, self.state.local_y_m = vehicle.spawn_enu[0], vehicle.spawn_enu[1]

    def rx_age_s(self, kind):
        return SafeFake.ages.get(int(self.vehicle.sysid), {}).get(kind, 0.1)

    async def takeoff(self, altitude_m=15.0):
        self.calls.append(("takeoff", altitude_m))
        self.state.armed, self.state.in_air, self.state.flight_mode = True, True, "GUIDED"
        self.state.local_x_m, self.state.local_y_m = self.vehicle.spawn_enu[0], self.vehicle.spawn_enu[1]
        for frac in (0.25, 0.5, 0.75, 1.0):
            self.state.relative_altitude_m = altitude_m * frac
            await asyncio.sleep(0.06)
        return True

    async def goto_location(self, lat, lon, alt, yaw_deg=0.0):
        await asyncio.sleep(0.25)                                  # the leg takes time, so LEG is sampled
        return await super().goto_location(lat, lon, alt, yaw_deg)

    async def return_to_spawn(self):
        self.calls.append(("return_to_spawn",))
        HopFake.recovery_order.append(self.uav_id)
        await asyncio.sleep(0.15)                                  # transit at its layer
        self.state.local_x_m, self.state.local_y_m = self.vehicle.spawn_enu[0], self.vehicle.spawn_enu[1]
        self.state.flight_mode = "LAND"
        for alt in (10.0, 3.0, 0.2):
            self.state.relative_altitude_m = alt
            await asyncio.sleep(0.06)
        self.state.armed, self.state.in_air, self.state.relative_altitude_m = False, False, 0.0
        return True


@pytest.fixture
def logfake(monkeypatch, fleet_fake):
    HopFake.frozen_sysids, HopFake.recovery_order = set(), []
    SafeFake.ages, SafeFake.rts_delay_s, SafeFake.rts_hang, SafeFake.loops = {}, {}, set(), []
    monkeypatch.setattr(orch_mod, "AsyncArduPilotBackend", LogFake)
    return LogFake


def run_hop(tmp_path, **kw):
    orch = hop_orch(tmp_path, fast(**kw))
    asyncio.run(orch.run(max_duration_s=600.0))
    return orch


def test_hop_writes_one_independent_log_per_vehicle_covering_every_phase(logfake, tmp_path):
    orch = run_hop(tmp_path)
    log = orch.telemetry_log
    assert log is not None and log.stopped_utc is not None and log.errors == 0
    for name, sysid, pad_y in ((V0, 1, -15.0), (V1, 2, -9.0)):
        rows = list(csv.DictReader(open(log.paths[name])))
        assert rows and all(r["vehicle"] == name and r["expected_sysid"] == str(sysid) and r["bound_sysid"] == str(sysid)
                            for r in rows)
        assert {float(r["enu_y_m"]) for r in rows} == {pad_y}     # its own lane only: never the other vehicle's data
        phases = [r["vehicle_phase"] for r in rows]
        for wanted in ("CLIMB", "HOLD", "LEG", "DWELL", "RETURN", "LANDING", "LANDED_DISARMED"):
            assert wanted in phases, (name, wanted, sorted(set(phases)))
        order = [p for i, p in enumerate(phases) if i == 0 or p != phases[i - 1]]
        assert order.index("CLIMB") < order.index("HOLD") < order.index("LEG") < order.index("DWELL") \
            < order.index("RETURN") < order.index("LANDING")
    events = list(csv.DictReader(open(log.events_path)))
    assert {e["vehicle"] for e in events} == {V0, V1}
    assert any(e["from_phase"] == "HOLD" and e["to_phase"] == "LEG" for e in events if e["vehicle"] == V0)


def test_hop_summary_has_per_phase_altitude_stats_with_acceptance_verdicts(logfake, tmp_path):
    orch = run_hop(tmp_path)
    diag = orch._fleet_diagnostics()
    assert diag["telemetry_log"]["rows"][V0] > 0 and diag["telemetry_log"]["invalid_rows"] == {V0: 0, V1: 0}
    for name, layer in ((V0, 20.0), (V1, 25.0)):
        stats = diag["altitude_by_phase"][name]
        assert stats["layer_m"] == layer
        for phase in ("HOLD", "LEG", "DWELL"):
            p = stats["phases"][phase]
            assert p["valid_samples"] >= 2 and p["p95_abs_error_m"] == 0.0 and p["verdict"] == "TRUE", (name, phase, p)
        assert stats["phases"]["CLIMB"]["verdict"] == "INFORMATION_ONLY"
        assert stats["altitude_hold_verdict"] == "TRUE"


def test_stale_link_rows_are_marked_and_excluded_from_statistics(logfake, tmp_path):
    SafeFake.ages = {1: {"position": 9.0, "heartbeat": 0.1, "gps": 0.1}}   # vehicle 0's position never fresh
    orch = run_hop(tmp_path)
    rows = list(csv.DictReader(open(orch.telemetry_log.paths[V0])))
    assert rows and all("STALE_POSITION" in r["validity"] for r in rows)
    v0 = orch.altitude_by_phase[V0]
    assert v0["altitude_hold_verdict"] == "UNKNOWN"                  # UNKNOWN is never a pass
    assert all(v0["phases"][p]["valid_samples"] == 0 for p in ("HOLD", "LEG", "DWELL"))
    assert orch.altitude_by_phase[V1]["altitude_hold_verdict"] in ("TRUE", "UNKNOWN")   # not polluted by vehicle 0


def test_single_uav_mission_starts_no_fleet_log(tmp_path):
    from uavx.config import load_mission_config
    from uavx.swarm_orchestrator import SwarmOrchestrator
    cfg = load_mission_config("config/default_mission.yaml")
    cfg.logging.output_dir = str(tmp_path / "m")
    orch = SwarmOrchestrator(config=cfg, sim_mode="realtime", is_smoke_test=True, custom_log_dir=str(tmp_path / "r"))
    orch._start_fleet_telemetry_log()
    assert orch.telemetry_log is None


# =============================================================================== per-phase statistics

def rows_for(phase, alts, sysid=1, start=0.0, step=0.5, validity="VALID", bound=None):
    return [{"vehicle_phase": phase, "expected_sysid": str(sysid), "bound_sysid": str(bound or sysid),
             "rel_alt_m": str(a), "mono_s": str(start + i * step), "validity": validity} for i, a in enumerate(alts)]


def test_phase_stats_values():
    rows = rows_for("HOLD", [20.0, 20.4, 19.8, 21.2]) + rows_for("LEG", [20.1] * 10, start=10) \
        + rows_for("DWELL", [20.0, 20.2], start=20)
    s = ev.phase_altitude_stats(rows, 20.0, 1)
    hold = s["phases"]["HOLD"]
    assert (hold["valid_samples"], hold["min_alt_m"], hold["max_alt_m"]) == (4, 19.8, 21.2)
    assert hold["mean_alt_m"] == 20.35 and hold["mean_abs_error_m"] == 0.45
    assert hold["p95_abs_error_m"] == 1.2 and hold["max_deviation_m"] == 1.2 and hold["verdict"] == "FALSE"
    assert s["phases"]["LEG"]["verdict"] == "TRUE" and s["altitude_hold_verdict"] == "FALSE"


def test_phase_stats_unknown_when_insufficient_or_gappy_or_foreign():
    one = ev.phase_altitude_stats(rows_for("HOLD", [20.0]) + rows_for("LEG", [20.0, 20.0]) + rows_for("DWELL", [20.0, 20.0]), 20.0, 1)
    assert one["phases"]["HOLD"]["verdict"] == "UNKNOWN" and one["altitude_hold_verdict"] == "UNKNOWN"
    gap = ev.phase_altitude_stats(rows_for("HOLD", [20.0, 20.0, 20.0], step=6.0) + rows_for("LEG", [20, 20])
                                  + rows_for("DWELL", [20, 20]), 20.0, 1)
    assert gap["phases"]["HOLD"]["verdict"] == "UNKNOWN" and "gap" in gap["phases"]["HOLD"]["reason"]
    stale = ev.phase_altitude_stats(rows_for("HOLD", [20.0] * 5, validity="STALE_POSITION"), 20.0, 1)
    assert stale["phases"]["HOLD"]["valid_samples"] == 0 and stale["phases"]["HOLD"]["missing_or_stale_samples"] == 5
    foreign = ev.phase_altitude_stats(rows_for("HOLD", [25.0] * 5, sysid=1, bound=2), 20.0, 1)
    assert foreign["identity_rejected_rows"] == 5 and foreign["phases"]["HOLD"]["valid_samples"] == 0
    nothing = ev.phase_altitude_stats([], 20.0, 1)
    assert nothing["altitude_hold_verdict"] == "UNKNOWN"


# =============================================================================== two-source position check

ZONE = (-365.0, -260.0, -250.0, 250.0)
SYSIDS = {V0: 1, V1: 2}


def mrow(sysid, x, y, wall, pos_age=0.2, fix=3, speed=0.0, bound=None):
    return {"wall_epoch_s": str(wall), "position_age_s": str(pos_age), "enu_x_m": str(x), "enu_y_m": str(y),
            "gps_fix": str(fix), "gps_age_s": "0.3", "bound_sysid": str(bound or sysid), "identity_ok": "1" if (bound or sysid) == sysid else "0",
            "ground_speed_mps": str(speed), "validity": "VALID"}


def probe(sysid, x, y, age=0.4, fix=3, speed=0.0):
    return {"sysid": sysid, "x": x, "y": y, "age_s": age, "gps_fix": fix, "speed_mps": speed}


def check(now=1000.0, m0=None, m1=None, p0="d", p1="d", approved=False, zone=ZONE):
    m0 = mrow(1, -316.0, -15.0, now - 0.5) if m0 is None else m0
    m1 = mrow(2, -316.0, -3.0, now - 0.5) if m1 is None else m1
    p0 = probe(1, -316.3, -15.2) if p0 == "d" else p0
    p1 = probe(2, -316.1, -3.1) if p1 == "d" else p1
    return ev.two_source_position_check(V0, V1, SYSIDS, {V0: m0, V1: m1}, {V0: p0, V1: p1}, now, zone,
                                        freshness_threshold_approved=approved)


def test_two_sources_all_true_but_threshold_unapproved_stays_blocked():
    r = check()
    assert r["all_checks_true"] is True and r["decision"] == "BLOCKED"
    assert any("PROVISIONAL" in x for x in r["blocking_reasons"])


def test_two_sources_permitted_only_when_every_check_true_and_threshold_approved():
    r = check(approved=True)
    assert r["decision"] == "PERMITTED" and r["separation"]["worst_pairing"]["effective_m"] >= 4.2


@pytest.mark.parametrize("kw,failing", [
    (dict(m0=mrow(1, -316.0, -15.0, 990.0)), f"{V0}.mission_fresh"),                 # mission row 10 s old
    (dict(p0=probe(1, -316.0, -15.0, age=7.0)), f"{V0}.probe_fresh"),
    (dict(p0=None), f"{V0}.probe_fresh"),
    (dict(p0=probe(1, -310.0, -15.0)), f"{V0}.sources_agree"),                         # 6 m disagreement
    (dict(p0=probe(2, -316.3, -15.2)), f"{V0}.probe_identity"),
    (dict(m0=mrow(1, -316.0, -15.0, 999.5, bound=2)), f"{V0}.mission_identity"),
    (dict(m0=mrow(1, -316.0, -15.0, 999.5, fix=2)), f"{V0}.mission_gps_fix"),
    (dict(p1=probe(2, -316.1, -12.0), m1=mrow(2, -316.0, -12.0, 999.5)), "separation_effective_ge_required"),
    (dict(m1=None, p1=None), "separation_effective_ge_required"),                     # other vehicle unknown
    (dict(m0=mrow(1, -200.0, -15.0, 999.5), p0=probe(1, -200.0, -15.0)), "target.in_open_ground_zone"),
    (dict(zone=None), "target.in_open_ground_zone"),
])
def test_two_source_check_blocks_on_any_missing_stale_or_failing_condition(kw, failing):
    r = check(approved=True, **kw)
    assert r["decision"] == "BLOCKED" and failing in r["blocking_reasons"], r["blocking_reasons"]


def test_two_source_separation_subtracts_drift_from_old_observations():
    # 8 m apart, but the other vehicle moves 3 m/s and its mission position is 2 s old -> effective < 4.2 m
    r = check(approved=True, m1=mrow(2, -316.0, -7.0, 998.2, speed=3.0), p1=probe(2, -316.0, -7.0, speed=3.0))
    assert r["checks"]["separation_effective_ge_required"] == "FALSE" and r["decision"] == "BLOCKED"


# =============================================================================== tlogs

def write_tlog(path, packets):
    with open(path, "wb") as fh:
        t = int(time.time() * 1e6)
        for i, buf in enumerate(packets):
            fh.write(struct.pack(">Q", t + i * 1000) + buf)


def packet(src, comp, msg):
    from pymavlink.dialects.v20 import ardupilotmega as m2
    return msg.pack(m2.MAVLink(None, srcSystem=src, srcComponent=comp))


def cmd(target):
    from pymavlink.dialects.v20 import ardupilotmega as m2
    return m2.MAVLink_command_long_message(target, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)


def sp(target):
    from pymavlink.dialects.v20 import ardupilotmega as m2
    return m2.MAVLink_set_position_target_local_ned_message(0, target, 1, 1, 0, 1.0, 2.0, -3.0, 0, 0, 0, 0, 0, 0, 0, 0)


def test_tlog_isolation_true_false_unknown(tmp_path):
    good = tmp_path / "good.tlog"
    write_tlog(good, [packet(255, 0, cmd(1)), packet(255, 0, sp(1)), packet(255, 230, cmd(0))])
    r = ev.tlog_command_summary(str(good), 1, [2])
    assert r["verdict"] == "TRUE" and r["mission_commands_to_own_sysid"] == 2 and r["broadcast_commands"] == 1
    bad = tmp_path / "bad.tlog"
    write_tlog(bad, [packet(255, 0, cmd(1)), packet(255, 0, sp(2))])
    assert ev.tlog_command_summary(str(bad), 1, [2])["verdict"] == "FALSE"
    only_mavproxy = tmp_path / "mp.tlog"
    write_tlog(only_mavproxy, [packet(255, 230, cmd(1))])
    assert ev.tlog_command_summary(str(only_mavproxy), 1, [2])["verdict"] == "UNKNOWN"   # no mission command seen
    empty = tmp_path / "empty.tlog"
    empty.write_bytes(b"")
    assert ev.tlog_command_summary(str(empty), 1, [2])["verdict"] == "UNKNOWN"


def test_tlog_location_and_discovery(tmp_path):
    paths = ev.expected_tlog_paths("/tmp/uavsim/rescue", [V0, V1])
    assert paths[V0] == f"/tmp/uavsim/rescue/{V0}/mav.tlog"
    (tmp_path / V0).mkdir()
    old, new = tmp_path / V0 / "old.tlog", tmp_path / V0 / "mav.tlog"
    old.write_bytes(b"x")
    os.utime(old, (1000, 1000))
    new.write_bytes(b"x")
    assert ev.find_tlogs([str(tmp_path)], newer_than_epoch=2000) == [str(new)]
    assert ev.find_tlogs([str(tmp_path)]) == sorted([str(old), str(new)])
