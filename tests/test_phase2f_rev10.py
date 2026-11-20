"""
Runbook revision 10 regression tests: explicit-argument send path (D1), TELEMETRY_INIT class and FLIGHT_AUTHORIZATION,
cleanup-gate behaviour on both paths, recorder-stop file (D2), tlog copy-back (D4), §6b telemetry init (functional,
stubbed), and scripts/rtf_monitor.py (global RTF and the 0.50 / 15 s flight rule).

Code under test is EXTRACTED FROM THE RUNBOOK (and scripts/rtf_monitor.py). Stubs and dummy processes only:
no simulator, no container, no vehicle. Not evidence of live behaviour.
"""
import argparse
import importlib.util
import io
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
TEXT = (REPO / "phase_reports" / "phase_2F" / "RUNBOOK_2F_1C_LIVE_2UAV.md").read_text()
RID = "2F1c_20261120T999999Z"


def _heredoc(tag):
    a = TEXT.index(f"<<'{tag}'\n") + len(f"<<'{tag}'\n")
    return TEXT[a:TEXT.index(f"\n{tag}\n", a)] + "\n"


def _block_containing(marker):
    i = TEXT.index(marker)
    a = TEXT.rindex("```bash\n", 0, i) + len("```bash\n")
    return TEXT[a:TEXT.index("\n```", i)] + "\n"


HELPERS = _heredoc("__HELPERS_SH__")
GATE = _heredoc("__CLEANUP_GATE_SH__")
STOP_BLOCK = _block_containing('R=$(cat $RUN/probes/recorder.pid); kill -TERM $R')
S6B_BLOCK = _block_containing("# [WORKER] §6b telemetry initialization (rev 10)")
COPYBACK = _block_containing("# [MAIN VM] J2 (f) copy-back with receipt")
COMMON = r'''
el() { echo 0; }
oplog() { echo "$(date -u +%FT%TZ) $*" >> "$RUN/operator_log.txt"; }
blocked() { echo "BLOCKED: $*" >> "$RUN/BLOCKED"; }
docker() {
  case "$*" in
    *list-windows*) printf '%s\n' ardupilot_iris_gimbal_0 ardupilot_iris_gimbal_1;;
    *list-panes*) case "$*" in *gimbal_0*) echo "%4";; *) echo "%5";; esac;;
    *capture-pane*) case "$*" in *%4*) printf 'Connect tcp:127.0.0.1:5760\n"--sysid" "1"\n';;
                                 *) printf 'Connect tcp:127.0.0.1:5770\n"--sysid" "2"\n';; esac;;
    *send-keys*) echo "$*" >> "$RUN/../sent_keys.txt";;
  esac
}
'''
pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")


@pytest.fixture
def run(tmp_path):
    R = tmp_path / "runs" / RID
    for d in ("run", "probes", "consoles"):
        (R / d).mkdir(parents=True)
    (R / "manifest.json").write_text((REPO / "phase_reports" / "phase_2F" / "evidence" / "live" / "2F1c_20261120T163226Z" / "worker" / "manifest.json").read_text())   # real 2-vehicle manifest (2F-1s)
    A = tmp_path / "assets"
    A.mkdir()
    (A / "vehicle_probe.py").write_text(   # stub probe for gate tests: both landed and disarmed
        'import json, sys\nprint(json.dumps({"verdict": "TRUE", "vehicles": {"1": {"landed_and_disarmed": "TRUE"},'
        ' "2": {"landed_and_disarmed": "TRUE"}}}))\n')
    env = dict(os.environ, RUN=str(R), RUN_ID=RID, A=str(A), PY=sys.executable, PRJ=str(REPO), C="c", W=str(tmp_path),
               HOME=str(tmp_path))
    return {"R": R, "A": A, "env": env, "tmp": tmp_path}


def bash(script, env, timeout=120):
    return subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True, timeout=timeout)


def recorder_csv(R, armed=("0", "0")):
    now = time.time()
    hdr = ("wall_epoch,wall_utc,mono,port_sysid,src_sysid,src_comp,type,time_boot_ms,relative_alt_m,lat_e7,lon_e7,"
           "vx_cms,vy_cms,armed,custom_mode,landed_state,battery_remaining,fix_type,time_unix_usec,ack_command,ack_result")
    rows = [f"{now:.3f},u,0,{s},{s},1,HEARTBEAT,,,,,,,{a},0,,,,,," for s, a in (("1", armed[0]), ("2", armed[1]))]
    (R / "probes" / "30_record.csv").write_text("# start\n" + hdr + "\n" + "\n".join(rows) + "\n")


def send(run, *args, extra_env=""):
    return bash(HELPERS + COMMON + extra_env + "send_verified " + " ".join(args), run["env"])


def records(R):
    p = R / "manual_commands.log"
    return p.read_text().splitlines() if p.exists() else []


def gate(run, path):
    return subprocess.run(["bash", "-c", GATE, "cleanup_gate.sh", path], env=run["env"], capture_output=True,
                          text=True, timeout=60)


APX = 'user: "Appendix A authorized for run {rid}, disarmed only"\n'
FLT = 'user: "I authorize the first controlled flight test, run {rid}"\n'
TI = "'long SET_MESSAGE_INTERVAL 245 1000000'"
RM = "'long REQUEST_MESSAGE 148'"


# ---------------------------------------------------------------------------- D1: explicit arguments
def test_d1_wrong_argument_count_records_and_sends_nothing(run):
    recorder_csv(run["R"])
    (run["R"] / "APPENDIX_A_AUTHORIZATION.txt").write_text(APX.format(rid=RID))
    r = send(run, "0", "tcp:127.0.0.1:5760", RM)
    assert r.returncode == 2 and "usage" in r.stdout and records(run["R"]) == []


def test_d1_leftover_shell_variables_cannot_change_the_target_or_command(run):
    recorder_csv(run["R"])
    (run["R"] / "APPENDIX_A_AUTHORIZATION.txt").write_text(APX.format(rid=RID))
    leftover = "V=1; EXP_MASTER=tcp:127.0.0.1:5770; EXP_SYSID=2; CMD='mode LAND'; REC_CSV=/nonexistent\n"
    r = send(run, "0", "tcp:127.0.0.1:5760", "1", RM, extra_env=leftover)
    assert r.returncode == 0, r.stdout + r.stderr
    sent = (run["tmp"] / "runs" / "sent_keys.txt").read_text()
    assert "send-keys -t %4 long REQUEST_MESSAGE 148 Enter" in sent and "LAND" not in sent
    assert all("vehicle=0 sysid=1" in l for l in records(run["R"]))


# ------------------------------------------------------------------ TELEMETRY_INIT and authorizations
def test_telemetry_init_with_flight_authorization_only(run):
    recorder_csv(run["R"])
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid=RID))
    r = send(run, "1", "tcp:127.0.0.1:5770", "2", TI)
    assert r.returncode == 0, r.stdout
    assert all("class=TELEMETRY_INIT" in l for l in records(run["R"]))


def test_request_message_needs_appendix_a_authorization_even_with_flight_authorization(run):
    recorder_csv(run["R"])
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid=RID))
    r = send(run, "0", "tcp:127.0.0.1:5760", "1", RM)
    assert r.returncode != 0 and "class=UNAUTHORIZED" in records(run["R"])[0]


def test_telemetry_init_without_any_authorization_is_unauthorized(run):
    recorder_csv(run["R"])
    r = send(run, "0", "tcp:127.0.0.1:5760", "1", TI)
    assert r.returncode != 0 and "class=UNAUTHORIZED" in records(run["R"])[0]
    assert not (run["tmp"] / "runs" / "sent_keys.txt").exists()


def test_telemetry_init_refused_after_mission_start(run):
    recorder_csv(run["R"])
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid=RID))
    (run["R"] / "mission.pid").write_text("1\n")
    r = send(run, "0", "tcp:127.0.0.1:5760", "1", TI)
    assert r.returncode != 0 and "must precede any mission" in r.stdout


# ------------------------------------------------------------------------------ cleanup gate, both paths
def test_gate_normal_path_accepts_telemetry_init_records(run):
    recorder_csv(run["R"])
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid=RID))
    assert send(run, "0", "tcp:127.0.0.1:5760", "1", TI).returncode == 0
    (run["R"] / "mission.pid").write_text("1\n")           # the mission starts after §6b in a flight run
    g = gate(run, "normal")
    assert "ok [normal]: manual command records verified" in g.stdout, g.stdout + g.stderr
    assert "0 authorized Appendix A disarmed command(s), 1 telemetry-init request(s)" in g.stdout
    assert g.returncode != 0 and "mission_exit" in g.stdout + g.stderr   # refused later only for the missing exit


def test_gate_never_armed_accepts_telemetry_init_in_a_stopped_flight_run(run):
    recorder_csv(run["R"])
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid=RID))
    assert send(run, "0", "tcp:127.0.0.1:5760", "1", TI).returncode == 0
    g = gate(run, "never-armed")
    assert g.returncode == 0 and "CLEANUP_PERMITTED" in g.stdout, g.stdout + g.stderr


def test_gate_normal_path_still_refuses_appendix_a_commands(run):
    recorder_csv(run["R"])
    (run["R"] / "APPENDIX_A_AUTHORIZATION.txt").write_text(APX.format(rid=RID))
    assert send(run, "0", "tcp:127.0.0.1:5760", "1", RM).returncode == 0
    g = gate(run, "normal")
    assert g.returncode != 0 and "prohibited in a mission run" in g.stdout + g.stderr


def test_gate_refuses_telemetry_init_without_run_authorization(run):
    recorder_csv(run["R"])
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid=RID))
    assert send(run, "0", "tcp:127.0.0.1:5760", "1", TI).returncode == 0
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid="2F1c_OTHER"))
    g = gate(run, "never-armed")
    assert g.returncode != 0 and "telemetry-init records without" in g.stdout + g.stderr


def test_gate_refuses_telemetry_init_record_rewritten_to_another_command(run):
    import base64
    recorder_csv(run["R"])
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid=RID))
    assert send(run, "0", "tcp:127.0.0.1:5760", "1", TI).returncode == 0
    a, b = (base64.b64encode(x.encode()).decode() for x in ("long SET_MESSAGE_INTERVAL 245 1000000",
                                                             "long REQUEST_MESSAGE 148"))
    for name in ("manual_commands.log", "operator_log.txt"):
        p = run["R"] / name
        p.write_text(p.read_text().replace(f"cmd_b64={a}", f"cmd_b64={b}"))
    g = gate(run, "never-armed")
    assert g.returncode != 0 and "not the allow-listed" in g.stdout + g.stderr


# ------------------------------------------------------------------- D2: recorder stop reads its own CSV
FAKE_RECORDER = r'''
import signal, sys, time
out = sys.argv[1]
def stop(*_):
    open(out, "a").write("# vehicle_probe record end 2026-11-20T00:00:00 reason SIGTERM\n"); sys.exit(0)
signal.signal(signal.SIGTERM, stop)
open(out, "w").write("# vehicle_probe record start\n")
while True: time.sleep(0.1)
'''


def _start_fake_recorder(run, csv_name, write_path_file):
    P = run["R"] / "probes"
    (run["tmp"] / "fake_rec.py").write_text(FAKE_RECORDER)
    # detached like the runbook's `nohup ... &`, so the exited recorder is reaped and not left as our zombie
    pid = subprocess.run(["bash", "-c", f"nohup {sys.executable} {run['tmp'] / 'fake_rec.py'} {P / csv_name} "
                          f"> /dev/null 2>&1 & echo $!"], capture_output=True, text=True).stdout.strip()
    (P / "recorder.pid").write_text(f"{pid}\n")
    if write_path_file:
        (P / "recorder.csv_path").write_text(f"{P / csv_name}\n")
    time.sleep(0.4)
    return int(pid)


def _gone(pid, timeout=10):
    end = time.time() + timeout
    while time.time() < end:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        time.sleep(0.1)
    return False


@pytest.mark.parametrize("csv_name, path_file", [("30_record_T0.csv", True), ("30_record.csv", False)])
def test_d2_stop_block_checks_the_recorders_own_csv(run, csv_name, path_file):
    pid = _start_fake_recorder(run, csv_name, path_file)
    r = bash(COMMON + STOP_BLOCK.replace("source ~/gpu_worker/bench/2f1c/env.sh\n", ""), run["env"])
    assert _gone(pid)
    assert "recorder stopped cleanly" in (run["R"] / "operator_log.txt").read_text(), r.stdout + r.stderr
    assert not (run["R"] / "BLOCKED").exists()


def test_d2_stop_block_blocks_when_the_recorded_csv_has_no_end_marker(run):
    pid = _start_fake_recorder(run, "30_record_T0.csv", True)
    (run["R"] / "probes" / "recorder.csv_path").write_text(str(run["R"] / "probes" / "other.csv") + "\n")
    (run["R"] / "probes" / "other.csv").write_text("no marker\n")
    bash(COMMON + STOP_BLOCK.replace("source ~/gpu_worker/bench/2f1c/env.sh\n", ""), run["env"])
    assert _gone(pid)
    assert "without its end marker" in (run["R"] / "BLOCKED").read_text()


def test_d4_copy_back_also_copies_tlogs():
    assert "--include '*.tlog' --exclude '*'" in COPYBACK
    assert COPYBACK.index("--include '*.tlog'") < COPYBACK.index("copyback_receipt")


# ------------------------------------------------------------------------- §6b telemetry init (functional)
FAKE_PROBE = r'''
import json, os, signal, sys, time
cmd = sys.argv[1]
if cmd == "record":
    out = sys.argv[sys.argv.index("--out") + 1]
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    hdr = "wall_epoch,wall_utc,mono,port_sysid,src_sysid,src_comp,type,time_boot_ms,relative_alt_m,lat_e7,lon_e7,vx_cms,vy_cms,armed,custom_mode,landed_state,battery_remaining,fix_type,time_unix_usec,ack_command,ack_result"
    with open(out, "w", buffering=1) as fh:
        fh.write("# start\n" + hdr + "\n")
        while True:
            for s in ("1", "2"):
                fh.write(f"{time.time():.3f},u,0,{s},{s},1,HEARTBEAT,,,,,,,0,0,,,,,,\n")
            time.sleep(0.5)
if cmd == "route":
    t = sys.argv[sys.argv.index("--target") + 1]
    ok = os.environ.get("FAKE_ROUTE_FAIL") != t
    print(json.dumps({"target_sysid": int(t), "command": 511, "verdict": "PASS" if ok else "FAIL"}))
    sys.exit(0 if ok else 1)
'''


def s6b(run, fail_target=None):
    (run["A"] / "vehicle_probe.py").write_text(FAKE_PROBE)
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(FLT.format(rid=RID))
    env = dict(run["env"], NV="2")                            # 2F-1s: env.sh exports the fleet size
    if fail_target:
        env["FAKE_ROUTE_FAIL"] = fail_target
    stub = 'taskset() { shift 2; "$@"; }\nss() { return 0; }\n'
    body = S6B_BLOCK.replace("source ~/gpu_worker/bench/2f1c/env.sh; cd $RUN/probes", "cd $RUN/probes")
    r = bash(HELPERS + COMMON + stub + body + '\nkill $(cat $RUN/probes/recorder.pid) 2>/dev/null; true', env,
             timeout=180)
    return r


def test_s6b_passes_for_both_vehicles_and_records_telemetry_init_only(run):
    r = s6b(run)
    log = (run["R"] / "operator_log.txt").read_text()
    assert "§6b telemetry init PASS" in log, r.stdout + r.stderr
    recs = records(run["R"])
    assert len(recs) == 4 and all("class=TELEMETRY_INIT" in l for l in recs)
    sent = (run["tmp"] / "runs" / "sent_keys.txt").read_text().splitlines()
    assert sent == ["exec c tmux send-keys -t %4 long SET_MESSAGE_INTERVAL 245 1000000 Enter",
                    "exec c tmux send-keys -t %5 long SET_MESSAGE_INTERVAL 245 1000000 Enter"]
    assert (run["R"] / "probes" / "recorder.csv_path").read_text().strip().endswith("30_record_T0.csv")
    assert not (run["R"] / "BLOCKED").exists()


def test_s6b_failure_on_vehicle_1_blocks_and_never_requests_vehicle_2(run):
    s6b(run, fail_target="1")
    assert "§6b telemetry init FAILED" in (run["R"] / "BLOCKED").read_text()
    sent = (run["tmp"] / "runs" / "sent_keys.txt").read_text().splitlines()
    assert len(sent) == 1 and "%4" in sent[0]


def test_s6b_is_placed_before_section7_and_6c_before_mission_start():
    assert TEXT.index("## 6b.") < TEXT.index("## 6c.") < TEXT.index("## 7. Identity") < TEXT.index("## 9. Mission start")


# --------------------------------------------------------------------------------------------- RTF monitor
spec = importlib.util.spec_from_file_location("rtf_monitor", REPO / "scripts" / "rtf_monitor.py")
rtf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rtf)


def gz_msg(sim_s, real_s, gz_rtf=None, paused=False, header=True):
    def t(name, v):
        sec = int(v)
        return f"{name} {{\n  sec: {sec}\n  nsec: {int(round((v - sec) * 1e9))}\n}}\n"
    out = "header {\n  stamp {\n    sec: 1\n  }\n}\n" if header else ""
    out += t("sim_time", sim_s) + t("real_time", real_s) + t("pause_time", 0.0)
    out += f"real_time_factor: {gz_rtf if gz_rtf is not None else sim_s / max(real_s, 1e-9):.4f}\n"
    out += "iterations: 123\n" + ("paused: true\n" if paused else "") + "\n"
    return out


class FakeHost:
    def cpu_pct(self):
        return 55.5

    def ram(self):
        return 3000, 50000

    def gpu(self):
        return 12.0, 600.0

    def active_uavs(self):
        return 2


def monitor(tmp_path, rtf_of_t, seconds=40.0, dt=0.25, **kw):
    """Feed a /stats stream whose simulated time advances at rtf_of_t(host_t) per host second."""
    msgs, clocks, sim, t = [], [], 0.0, 0.0
    while t <= seconds:
        msgs.append(gz_msg(sim, t, header=kw.pop("header", True)))
        clocks.append(t)
        sim += rtf_of_t(t) * dt
        t += dt
    it = iter(clocks + [clocks[-1]] * 10)
    args = argparse.Namespace(out=str(tmp_path / "rtf.csv"), status=str(tmp_path / "s.json"),
                              fail_file=str(tmp_path / "fail.json"), threshold=0.5, hold_s=15.0, rolling_s=5.0,
                              period=1.0)
    rc = rtf.run(io.StringIO("".join(msgs)), args, host=FakeHost(), clock=lambda: next(it), wall=time.time)
    rows = [l.split(",") for l in (tmp_path / "rtf.csv").read_text().splitlines() if not l.startswith("#")][1:]
    return rc, rows, args


def test_rtf_parser_reads_gz_world_statistics_text():
    p, got = rtf.StatsParser(), []
    for line in (gz_msg(10.5, 30.0, 0.35) + gz_msg(11.0, 31.5, 0.33)).splitlines():
        s = p.feed(line)
        if s:
            got.append(s)
    got.append(p.flush())
    assert got[0]["sim_time"] == pytest.approx(10.5) and got[0]["real_time"] == pytest.approx(30.0)
    assert got[0]["gz_rtf"] == pytest.approx(0.35) and got[1]["sim_time"] == pytest.approx(11.0)


def test_rtf_steady_0_33_fails_after_15_seconds_and_latches(tmp_path):
    rc, rows, args = monitor(tmp_path, lambda t: 0.334)
    gates = [r[-1] for r in rows]
    assert rc == 1 and gates[-1] == "FAIL" and "PASS" not in gates
    first_fail = gates.index("FAIL")
    assert 15 <= first_fail <= 22                              # 5 s rolling warm-up + 15 s hold, 1 row per s
    assert float(rows[-1][3]) == pytest.approx(0.334, abs=0.01) and float(rows[-1][4]) == pytest.approx(0.334, abs=0.01)
    status = json.load(open(args.fail_file))
    assert status["gate"] == "FAIL" and status["active_uavs"] == 2


def test_rtf_steady_0_63_passes(tmp_path):
    rc, rows, _ = monitor(tmp_path, lambda t: 0.633)
    assert rc == 0 and rows[-1][-1] == "PASS" and float(rows[-1][5]) >= 0.6


def test_rtf_short_dip_below_threshold_does_not_fail(tmp_path):
    rc, rows, _ = monitor(tmp_path, lambda t: 0.3 if 12 <= t < 20 else 0.8)
    assert rc == 0 and "FAIL" not in [r[-1] for r in rows]
    assert float(rows[-1][5]) < 0.5                            # the minimum still records the dip


def test_rtf_dip_longer_than_15_seconds_fails(tmp_path):
    rc, rows, _ = monitor(tmp_path, lambda t: 0.3 if 10 <= t < 35 else 0.8, seconds=45)
    assert rc == 1 and rows[-1][-1] == "FAIL"                  # latched although RTF recovered


def test_rtf_paused_samples_and_restart_are_handled():
    g = rtf.Gate(0.5, 15.0, 5.0)
    for i in range(20):
        g.update(float(i), i * 0.8)
    g.update(20.0, 0.0)                                        # simulator restarted: history cleared, no negative RTF
    rolling, avg15, state = g.update(21.0, 0.8)
    assert state == "WARMUP" and rolling is None
    p = rtf.StatsParser()
    for line in gz_msg(5.0, 10.0, paused=True).splitlines():
        p.feed(line)
    assert p.flush()["paused"] is True


def test_rtf_monitor_uses_only_global_sim_time_not_vehicle_rates():
    src = (REPO / "scripts" / "rtf_monitor.py").read_text()
    assert "sim_time" in src and "HEARTBEAT" not in src and "time_boot_ms" not in src
    for forbidden in ("sendto(", "send_keys", "kill(", "docker stop", "SIGKILL", "subprocess.Popen"):
        assert forbidden not in src, forbidden


def test_rtf_host_counts_arducopter_processes(tmp_path):
    proc = tmp_path / "proc"
    for pid, comm in (("10", "arducopter"), ("11", "arducopter"), ("12", "gz"), ("13", "python3")):
        (proc / pid).mkdir(parents=True)
        (proc / pid / "comm").write_text(comm + "\n")
    (proc / "stat").write_text("cpu  100 0 100 800 0 0 0 0 0 0\n")
    (proc / "meminfo").write_text("MemTotal: 1000000 kB\nMemAvailable: 600000 kB\n")
    h = rtf.Host(proc=str(proc), nvidia_smi="/nonexistent/nvidia-smi")
    assert h.active_uavs() == 2 and h.ram() == (390, 585) and h.gpu() == (None, None)


def test_section6c_documents_the_rule_and_the_two_uav_expectation():
    s6c = TEXT[TEXT.index("## 6c."):TEXT.index("## 7. Identity")]
    for needle in ("rtf_avg_15s` < 0.50", "do not start the mission and do not arm", "PERFORMANCE_GATE FAIL",
                   "sends no vehicle command", "0.331", "expected to fail for 2 UAVs", "gz topic -e -t /stats"):
        assert needle in s6c, needle
