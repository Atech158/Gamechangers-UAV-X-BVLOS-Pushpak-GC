"""
Runbook revision 9: EXTENDED_SYS_STATE (MAVLink 245) handling.

The probe, the cleanup gate and the Appendix A allow-list are EXTRACTED FROM THE RUNBOOK. Telemetry is synthetic
MAVLink sent on 127.0.0.1 to the probe's extra_out ports (14750/14751), using the actual official manifest captured
live on 2026-11-19. No simulator, no vehicle, nothing is ever sent to an autopilot. Not evidence of live behaviour.
"""
import csv
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip("pymavlink")
from pymavlink.dialects.v20 import ardupilotmega as m2  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
TEXT = (REPO / "phase_reports" / "phase_2F" / "RUNBOOK_2F_1C_LIVE_2UAV.md").read_text()
LIVE_MANIFEST = REPO / "phase_reports" / "phase_2F" / "evidence" / "live" / "2F1c_20261119T160152Z" / "worker" / "manifest.json"
PORT = {1: 14750, 2: 14751}


def _heredoc(tag):
    a = TEXT.index(f"<<'{tag}'\n") + len(f"<<'{tag}'\n")
    return TEXT[a:TEXT.index(f"\n{tag}\n", a)] + "\n"


PROBE_SRC = _heredoc("__VEHICLE_PROBE_PY__")
GATE_SRC = _heredoc("__CLEANUP_GATE_SH__")
_a4 = TEXT.index("\nA4_ALLOWED=(") + 1
A4_ALLOWED = re.findall(r"'([^']+)'", TEXT[_a4:TEXT.index("\n", _a4)])


def ports_free():
    for p in PORT.values():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(("127.0.0.1", p))
        except OSError:
            return False
        finally:
            s.close()
    return True


needs_ports = pytest.mark.skipif(not ports_free(), reason="extra_out test ports busy on this host")


@pytest.fixture(scope="module")
def assets(tmp_path_factory):
    d = tmp_path_factory.mktemp("assets")
    (d / "vehicle_probe.py").write_text(PROBE_SRC)
    (d / "cleanup_gate.sh").write_text(GATE_SRC)
    return d


# ------------------------------------------------------------------------------ synthetic telemetry source
class _Udp:
    def __init__(self, port):
        self.sock, self.addr = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), ("127.0.0.1", port)

    def write(self, buf):
        self.sock.sendto(buf, self.addr)


class Telemetry(threading.Thread):
    """
    Sends HEARTBEAT, GLOBAL_POSITION_INT, GPS_RAW_INT, SYS_STATUS and (per vehicle) EXTENDED_SYS_STATE at 5 Hz.
    ess[sysid]: True = every cycle, False = never, "once" = exactly one message 2 s after start (then stale).
    landed[sysid]: MAV_LANDED_STATE value. Optional wrong-sysid / wrong-port EXTENDED_SYS_STATE injections.
    """

    def __init__(self, origin, seconds, ess=None, landed=None, armed=None, rel_alt_mm=0,
                 ess_wrong_sysid=False, ess_wrong_port=False):
        super().__init__(daemon=True)
        self.lat, self.lon = int(origin[0] * 1e7), int(origin[1] * 1e7)
        self.seconds, self.rel = seconds, rel_alt_mm
        self.ess = ess or {1: True, 2: True}
        self.landed = landed or {1: 1, 2: 1}
        self.armed = armed or {1: False, 2: False}
        self.wrong_sysid, self.wrong_port = ess_wrong_sysid, ess_wrong_port
        self.mav = {s: m2.MAVLink(_Udp(PORT[s]), srcSystem=s, srcComponent=1) for s in (1, 2)}
        # same sysid, sent to the OTHER vehicle's port (wrong endpoint); other sysid on this port (wrong sysid)
        self.mav_wrong_port = m2.MAVLink(_Udp(PORT[2]), srcSystem=1, srcComponent=1)
        self.mav_wrong_sysid = m2.MAVLink(_Udp(PORT[1]), srcSystem=2, srcComponent=1)

    def run(self):
        start = time.time()
        end, once_sent = start + self.seconds, False
        while time.time() < end:
            once_due = not once_sent and time.time() - start >= 2.0    # after the probe has bound its ports
            for s, mav in self.mav.items():
                mav.heartbeat_send(2, 3, 89 | (128 if self.armed[s] else 0), 0, 3)
                mav.global_position_int_send(0, self.lat, self.lon, 580000, self.rel, 0, 0, 0, 0)
                mav.gps_raw_int_send(0, 6, self.lat, self.lon, 580000, 65535, 65535, 0, 65535, 12)
                mav.sys_status_send(0, 0, 0, 0, 12600, 0, 100, 0, 0, 0, 0, 0, 0)
                if self.ess[s] is True or (self.ess[s] == "once" and once_due):
                    mav.extended_sys_state_send(3, self.landed[s])
            if self.wrong_port:
                self.mav_wrong_port.extended_sys_state_send(3, 1)
            if self.wrong_sysid:
                self.mav_wrong_sysid.extended_sys_state_send(3, 1)
            once_sent = once_sent or once_due
            time.sleep(0.2)


def origin():
    o = json.loads(LIVE_MANIFEST.read_text())["world"]["origin"]
    return o["latitude_deg"], o["longitude_deg"]


def probe_state(assets, seconds=3.0, **telemetry):
    t = Telemetry(origin(), seconds + 1.5, **telemetry)
    t.start()
    time.sleep(0.3)
    r = subprocess.run([sys.executable, "-I", str(assets / "vehicle_probe.py"), "state", "--manifest",
                        str(LIVE_MANIFEST), "--seconds", str(seconds)], capture_output=True, text=True, timeout=60)
    t.join()
    out = json.loads(r.stdout)
    return r.returncode, out, {s: out["vehicles"][str(s)] for s in (1, 2)}


# ------------------------------------------------------------------------------------- 1. received normally
@needs_ports
def test_1_extended_sys_state_received_both_landed_and_disarmed(assets):
    rc, out, v = probe_state(assets)
    assert rc == 0 and out["verdict"] == "TRUE", out
    for s in (1, 2):
        assert v[s]["on_ground_extended_sys_state"] == "TRUE" and v[s]["disarmed"] == "TRUE"
        assert v[s]["landed_and_disarmed"] == "TRUE" and v[s]["ages_s"]["EXTENDED_SYS_STATE"] <= 5.0


# ------------------------------------------------------------------------------------------- 2. missing
@needs_ports
def test_2_missing_extended_sys_state_is_unknown_never_true(assets):
    rc, out, v = probe_state(assets, ess={1: False, 2: False})
    assert rc == 1 and out["verdict"] == "UNKNOWN"
    assert all(v[s]["on_ground_extended_sys_state"] == "UNKNOWN" for s in (1, 2))
    assert all(v[s]["disarmed"] == "TRUE" for s in (1, 2))      # other evidence alone never makes it TRUE


# -------------------------------------------------------------------------------- 3. delayed / stale
@needs_ports
def test_3_stale_extended_sys_state_is_unknown(assets):
    rc, out, v = probe_state(assets, seconds=8.0, ess={1: "once", 2: True})
    assert rc == 1 and out["verdict"] == "UNKNOWN"
    age = v[1]["ages_s"]["EXTENDED_SYS_STATE"]
    assert age is not None and age > 5.0, "the one message must have been received, then gone stale"
    assert v[1]["on_ground_extended_sys_state"] == "UNKNOWN"
    assert v[2]["landed_and_disarmed"] == "TRUE"


# ------------------------------------------------------------------------------------------ 4. wrong sysid
@needs_ports
def test_4_wrong_sysid_on_vehicle_port_is_foreign_not_counted(assets):
    rc, out, v = probe_state(assets, ess={1: False, 2: True}, ess_wrong_sysid=True)
    assert rc == 1 and v[1]["on_ground_extended_sys_state"] == "UNKNOWN"
    assert any(k.startswith("2/1/EXTENDED_SYS_STATE") for k in out["foreign_by_sysid_comp_type"])


# ---------------------------------------------------------------------------------------- 5. wrong endpoint
@needs_ports
def test_5_right_sysid_on_wrong_port_is_foreign_not_counted(assets):
    rc, out, v = probe_state(assets, ess={1: False, 2: True}, ess_wrong_port=True)
    assert rc == 1 and v[1]["on_ground_extended_sys_state"] == "UNKNOWN"
    assert any(k.startswith("1/1/EXTENDED_SYS_STATE") for k in out["foreign_by_sysid_comp_type"])


# ------------------------------------------------------------------- 8. two UAVs verified independently
@needs_ports
def test_8_landed_state_is_per_vehicle_and_independent(assets):
    rc, out, v = probe_state(assets, landed={1: 1, 2: 2})              # vehicle 2 reports IN_AIR
    assert rc == 1 and out["verdict"] == "FALSE"
    assert v[1]["landed_and_disarmed"] == "TRUE" and v[2]["landed_and_disarmed"] == "FALSE"
    rc, out, v = probe_state(assets, landed={1: 0, 2: 1})              # vehicle 1 UNDEFINED
    assert out["verdict"] == "UNKNOWN" and v[1]["on_ground_extended_sys_state"] == "UNKNOWN"
    assert v[2]["landed_and_disarmed"] == "TRUE"
    rc, out, v = probe_state(assets, armed={1: False, 2: True})        # ON_GROUND but armed
    assert out["verdict"] == "FALSE" and v[2]["disarmed"] == "FALSE" and v[1]["landed_and_disarmed"] == "TRUE"


# ------------------------------------------------- 9. cleanup gate refuses incomplete telemetry (real gate)
def gate(assets, tmp_path, telemetry_kwargs):
    rid = "2F1c_TEST_ESS"
    run = tmp_path / rid
    for d in ("run", "probes", "consoles"):
        (run / d).mkdir(parents=True)
    shutil.copy(LIVE_MANIFEST, run / "manifest.json")
    env = dict(os.environ, RUN=str(run), RUN_ID=rid, A=str(assets), PY=sys.executable, PRJ=str(REPO))
    t = Telemetry(origin(), 13.0, **telemetry_kwargs)
    t.start()
    time.sleep(0.3)
    r = subprocess.run(["bash", str(assets / "cleanup_gate.sh"), "never-armed"], env=env, capture_output=True,
                       text=True, timeout=90)
    t.join()
    return r


@needs_ports
def test_9_cleanup_gate_refuses_without_extended_sys_state(assets, tmp_path):
    r = gate(assets, tmp_path, {"ess": {1: False, 2: True}})
    assert r.returncode != 0 and "CLEANUP_REFUSED" in r.stdout + r.stderr


@needs_ports
def test_9_cleanup_gate_permits_with_complete_fresh_telemetry(assets, tmp_path):
    r = gate(assets, tmp_path, {})
    assert r.returncode == 0 and "CLEANUP_PERMITTED" in r.stdout, r.stdout + r.stderr


# ------------------------------------------- 6/7. telemetry request verdict (route --command 511), offline
COLS = ["wall_epoch", "wall_utc", "mono", "port_sysid", "src_sysid", "src_comp", "type", "time_boot_ms",
        "relative_alt_m", "lat_e7", "lon_e7", "vx_cms", "vy_cms", "armed", "custom_mode", "landed_state",
        "battery_remaining", "fix_type", "time_unix_usec", "ack_command", "ack_result"]


def _row(t, sysid, mtype, port=None, **kw):
    r = dict.fromkeys(COLS, "")
    r.update(wall_epoch=f"{t:.3f}", port_sysid=str(port or sysid), src_sysid=str(sysid), src_comp="1", type=mtype)
    r.update({k: str(v) for k, v in kw.items()})
    return r


def route511(assets, tmp_path, ack=(1, "0"), ess_from=1, ess_count=3, landed="1", other_ack=False, ess_port=None):
    t = 1_800_000_000.0
    rows = [_row(t - 2, s, "HEARTBEAT", armed=0, custom_mode=0) for s in (1, 2)]
    if ack:
        rows.append(_row(t + 1, ack[0], "COMMAND_ACK", ack_command=511, ack_result=ack[1]))
    if other_ack:
        rows.append(_row(t + 1.2, 2, "COMMAND_ACK", ack_command=511, ack_result=0))
    for i in range(ess_count if ess_from else 0):
        rows.append(_row(t + 2 + i, ess_from, "EXTENDED_SYS_STATE", port=ess_port, landed_state=landed))
    rows += [_row(t + 3, s, "HEARTBEAT", armed=0, custom_mode=0) for s in (1, 2)]
    p = tmp_path / "a0.csv"
    with open(p, "w", newline="") as fh:
        fh.write("# vehicle_probe record start\n")
        w = csv.DictWriter(fh, fieldnames=COLS)
        w.writeheader()
        w.writerows(sorted(rows, key=lambda r: float(r["wall_epoch"])))
    r = subprocess.run([sys.executable, "-I", str(assets / "vehicle_probe.py"), "route", "--command", "511", "--csv",
                        str(p), "--target", "1", "--since", str(t), "--window", "15"],
                       capture_output=True, text=True, timeout=30)
    return r.returncode, json.loads(r.stdout)


def test_route511_pass(assets, tmp_path):
    rc, out = route511(assets, tmp_path)
    assert rc == 0 and out["verdict"] == "PASS" and out["checks"]["target_extended_sys_state_seen"] is True


@pytest.mark.parametrize("kw, failing", [
    (dict(ack=(1, "3")), "target_ack_accepted"),       # 6. MAV_RESULT_DENIED (e.g. unsupported id / param3)
    (dict(ack=(1, "4")), "target_ack_accepted"),       # 6. MAV_RESULT_FAILED (no ap_message for the id)
    (dict(ack=None), "target_ack_accepted"),           # 7. unanswered
    (dict(ack=(2, "0")), "target_ack_accepted"),       # 7. answered by the wrong vehicle
    (dict(other_ack=True), "other_vehicle_no_ack"),
    (dict(ess_from=None), "target_extended_sys_state_seen"),          # accepted but the stream never came
    (dict(ess_count=1), "target_extended_sys_state_seen"),            # a single message is not a stream
    (dict(ess_from=2), "target_extended_sys_state_seen"),             # the other vehicle's stream
    (dict(ess_port=2), "target_extended_sys_state_seen"),             # right sysid, wrong port
    (dict(landed="0"), "target_extended_sys_state_seen"),             # UNDEFINED landed state
])
def test_route511_fail_cases(assets, tmp_path, kw, failing):
    rc, out = route511(assets, tmp_path, **kw)
    assert rc == 1 and out["verdict"] == "FAIL" and out["checks"][failing] is False


def test_route512_unchanged_has_no_stream_check(assets, tmp_path):
    out = subprocess.run([sys.executable, "-I", str(assets / "vehicle_probe.py"), "route", "--help"],
                         capture_output=True, text=True).stdout
    assert "--command" in out and "{512,511}" in out


# ------------------------------------------------------------- 10. no ARM / LAND / TAKEOFF / mode commands
def test_10_allow_list_is_exactly_two_telemetry_requests():
    assert A4_ALLOWED == ["long REQUEST_MESSAGE 148", "long SET_MESSAGE_INTERVAL 245 1000000"]
    for cmd in A4_ALLOWED:
        assert not re.search(r"(?i)\b(arm|disarm|land|takeoff|mode|guided|rtl|param set|COMPONENT_ARM|NAV_|DO_)",
                             cmd), cmd
    gate_expr = GATE_SRC[GATE_SRC.index("if cmd not in ("):GATE_SRC.index("# rev 8/9/10 allow-list")]
    assert sorted(set(re.findall(r'"(long [^"]+)"', gate_expr))) == sorted(A4_ALLOWED)   # gate and send path agree
    assert '"TELEMETRY_INIT": ("long SET_MESSAGE_INTERVAL 245 1000000",)' in gate_expr  # telemetry init: 245 only


def test_10_probe_never_transmits():
    for forbidden in ("sendto(", ".send(", "_send(", "command_long", "set_mode", "arducopter_arm"):
        assert forbidden not in PROBE_SRC, forbidden


def test_10_step0_is_before_section7_and_uses_route_511():
    a = TEXT.index("## Appendix A.")
    app = TEXT[a:TEXT.index("## Appendix B.", a)]
    assert "then **step 0 = §6b** (telemetry request), then §7" in app                 # rev 10
    s6b = TEXT[TEXT.index("## 6b. Telemetry initialization"):TEXT.index("## 7. Identity")]
    assert "route --command 511" in s6b and '"$TELEMETRY_INIT_CMD"' in s6b
    assert TEXT.index("## 6b. Telemetry initialization") < TEXT.index("## 7. Identity")
