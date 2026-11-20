"""
Regression tests for the Phase 2F runbook (revision 7) safety helpers and gates: RV6-1 (evidence freshness),
RV6-2 (Appendix A manual-command records), RV6-3 (surviving mission controller) and the J5-U gate.

The code under test is EXTRACTED FROM THE RUNBOOK ITSELF, so the tests fail if the runbook text drifts.
Everything runs locally with stubbed docker/tmux and controlled dummy processes. No simulator, container,
MAVLink traffic or vehicle is involved, and these tests are NOT evidence of live behaviour.
"""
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
RUNBOOK = REPO / "phase_reports" / "phase_2F" / "RUNBOOK_2F_1C_LIVE_2UAV.md"
TEXT = RUNBOOK.read_text()

pytestmark = pytest.mark.skipif(shutil.which("bash") is None or not sys.platform.startswith("linux"),
                                reason="needs bash and Linux /proc")


def _heredoc(tag: str) -> str:
    start = TEXT.index(f"<<'{tag}'\n") + len(f"<<'{tag}'\n")
    return TEXT[start:TEXT.index(f"\n{tag}\n", start)] + "\n"


def _function(name: str, after: str = "") -> str:
    base = TEXT.index(after) if after else 0
    start = TEXT.index(f"{name}() {{", base)
    return TEXT[start:TEXT.index("\n}\n", start) + 3]


HELPERS = _heredoc("__HELPERS_SH__")
GATE = _heredoc("__CLEANUP_GATE_SH__")
PRESTART = _function("prestart_check")
TEARDOWN = _function("teardown_gate")
TEARDOWN_U = _function("teardown_gate_unresponsive")
A4_START = TEXT.index("# [WORKER] Appendix A step 4 (rev 9")
MREC = _function("mrec", "# [WORKER] Appendix A step 4 (rev 9")
SEND = _function("send_verified", "# [WORKER] Appendix A step 4 (rev 9")
_a4 = TEXT.index("\nA4_ALLOWED=", A4_START) + 1
_a4_end = TEXT.index("\n", TEXT.index("\nREC_CSV=", _a4) + 1)
A4_ALLOWED_LINE = TEXT[_a4:_a4_end] + "\n"           # allow-list array + REC_CSV default (rev 9)
ALLOWED_CMD = "long REQUEST_MESSAGE 148"
_j2 = TEXT.index('S=$RUN/70_snapshot_$E; mkdir "$S"')
J2_FREEZE = TEXT[_j2:TEXT.index("\n```", _j2)] + "\n"

COMMON = r'''
el() { echo 0; }
oplog() { echo "$(date -u +%FT%TZ) $*" >> "$RUN/operator_log.txt"; }
blocked() { echo "BLOCKED: $*" >> "$RUN/BLOCKED"; }
'''


def bash(script: str, env: dict, timeout: float = 60) -> subprocess.CompletedProcess:
    return subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True, timeout=timeout)


@pytest.fixture
def run(tmp_path):
    W = tmp_path / "w"
    runs = W / "bench" / "2f1c" / "runs"
    rid = "2F1c_20261119T000000Z"
    R = runs / rid
    for d in ("run", "probes", "consoles"):
        (R / d).mkdir(parents=True)
    A = tmp_path / "assets"
    A.mkdir()
    (A / "vehicle_probe.py").write_text(  # stub: both vehicles landed and disarmed (only for gate-logic tests)
        'import json\nprint(json.dumps({"verdict": "TRUE", "vehicles": {"1": {"landed_and_disarmed": "TRUE"},'
        ' "2": {"landed_and_disarmed": "TRUE"}}}))\n')
    (R / "manifest.json").write_text("{}\n")
    env = dict(os.environ, RUN=str(R), RUN_ID=rid, W=str(W), A=str(A), PY=sys.executable, PRJ=str(REPO),
               C="meity_uav_challenge", HOME=str(tmp_path))
    return {"R": R, "W": W, "A": A, "rid": rid, "env": env, "tmp": tmp_path}


@pytest.fixture
def procs():
    started = []
    yield started
    for p in started:  # test dummies only; the code under test never signals anything
        try:
            os.kill(p.pid, signal.SIGCONT)
            p.kill()
            p.wait(timeout=5)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass


def dummy_mission(procs, cwd: Path, log_dir: Path, rel: bool = False) -> subprocess.Popen:
    (cwd / "scripts").mkdir(parents=True, exist_ok=True)
    script = "scripts/run_swarm_mission.py" if rel else str(cwd / "scripts" / "run_swarm_mission.py")
    p = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)", script, "--log-dir", str(log_dir),
                          "--deadline-epoch", "1"], cwd=cwd)
    procs.append(p)
    time.sleep(0.3)
    return p


# ------------------------------------------------------------------------------------------- RV6-1 freshness
def snapshot(run, e: int) -> None:
    """The runbook's own J2 freeze lines, with a fixed snapshot id."""
    r = bash(HELPERS + COMMON + f"E={e}\n" + J2_FREEZE, run["env"])
    assert r.returncode == 0, r.stderr
    assert (run["R"] / f"70_snapshot_{e}" / "SHA256SUMS").is_file()


def copy_back_and_receipt(run, e: int, tamper=None):
    local = run["tmp"] / "main_vm_copy"
    if local.exists():
        shutil.rmtree(local)
    shutil.copytree(run["R"], local)
    if tamper:
        tamper(local)
    r = bash(HELPERS + f'copyback_receipt "{local}" "{run["rid"]}" "{e}"', run["env"])
    if r.returncode == 0:
        shutil.copy(r.stdout.strip(), run["R"])
    return r


def verified(run) -> subprocess.CompletedProcess:
    return bash(HELPERS + "copyback_verified_latest", run["env"])


def test_rv61_valid_latest_snapshot_with_receipt(run):
    (run["R"] / "mission_console.txt").write_text("console\n")
    snapshot(run, 1000)
    assert copy_back_and_receipt(run, 1000).returncode == 0
    r = verified(run)
    assert r.returncode == 0 and "snapshot 1000" in r.stdout


def test_rv61_stale_receipt_refused_when_newer_snapshot_exists(run):
    snapshot(run, 1000)
    assert copy_back_and_receipt(run, 1000).returncode == 0
    snapshot(run, 2000)  # newer evidence, not yet copied back
    r = verified(run)
    assert r.returncode != 0 and "no receipt for the latest snapshot 2000" in r.stderr


def test_rv61_missing_receipt_and_missing_snapshot_refused(run):
    assert verified(run).returncode != 0  # nothing recorded at all
    snapshot(run, 1000)
    r = verified(run)
    assert r.returncode != 0 and "no receipt" in r.stderr


def test_rv61_mismatched_run_id_refused(run):
    snapshot(run, 1000)
    assert copy_back_and_receipt(run, 1000).returncode == 0
    env = dict(run["env"], RUN_ID="2F1c_OTHER")
    r = bash(HELPERS + "copyback_verified_latest", env)
    assert r.returncode != 0 and "another run" in r.stderr
    # a receipt requested for a different run id is not even issued
    local = run["tmp"] / "main_vm_copy"
    r2 = bash(HELPERS + f'copyback_receipt "{local}" "2F1c_OTHER" 1000', run["env"])
    assert r2.returncode != 0 and "RUN_ID differs" in r2.stderr


def test_rv61_corrupted_copy_gets_no_receipt(run):
    (run["R"] / "mission_console.txt").write_text("original\n")
    snapshot(run, 1000)
    r = copy_back_and_receipt(run, 1000, tamper=lambda d: (d / "70_snapshot_1000" / "mission_console.txt")
                              .write_text("changed in transit\n"))
    assert r.returncode != 0 and "fails sha256sum -c" in r.stderr
    assert not (run["R"] / "70_copyback_receipt_1000.txt").exists()
    assert verified(run).returncode != 0


def test_rv61_receipt_not_matching_manifest_or_tampered_refused(run):
    snapshot(run, 1000)
    assert copy_back_and_receipt(run, 1000).returncode == 0
    rec = run["R"] / "70_copyback_receipt_1000.txt"
    good = rec.read_text()
    rec.write_text(re.sub(r"MANIFEST_SHA256=\w+", "MANIFEST_SHA256=" + "0" * 64, good))
    assert "does not match the manifest" in verified(run).stderr
    rec.write_text(good.replace("RESULT=VERIFIED", "RESULT=FAILED"))
    assert verified(run).returncode != 0
    rec.write_text(good + "RESULT=VERIFIED\n")
    assert "missing or repeated" in verified(run).stderr


def test_rv61_unfinished_newer_snapshot_dir_refused(run):
    snapshot(run, 1000)
    assert copy_back_and_receipt(run, 1000).returncode == 0
    (run["R"] / "70_snapshot_3000").mkdir()  # a snapshot in progress (no manifest yet)
    assert verified(run).returncode != 0


def test_rv61_teardown_gate_uses_receipt(run):
    R = run["R"]
    (R / "SHUTDOWN_AUTHORIZATION.txt").write_text(f'user: "I authorize a simulator-only teardown of {run["rid"]}"\n')
    snapshot(run, 1000)
    (R / "operator_log.txt").write_text("x copy-back verified\n")  # the old free-text line is no longer evidence
    r = bash(HELPERS + COMMON + TEARDOWN + "teardown_gate", run["env"])
    assert r.returncode != 0 and "not verified" in r.stdout
    assert copy_back_and_receipt(run, 1000).returncode == 0
    r = bash(HELPERS + COMMON + TEARDOWN + "teardown_gate", run["env"])
    assert r.returncode == 0 and "TEARDOWN_PERMITTED" in r.stdout


# ------------------------------------------------------------------------------- RV6-2 manual command records
STUB_DOCKER = r'''
docker() {
  case "$*" in
    *list-windows*) printf '%s\n' ardupilot_iris_gimbal_0 ardupilot_iris_gimbal_1;;
    *list-panes*) echo "%3";;
    *capture-pane*) printf 'Connect tcp:127.0.0.1:5760\nsysid 1\n';;
    *send-keys*) echo "$*" >> "$RUN/../sent_keys.txt";;
  esac
}
'''


def recorder_csv(R: Path, armed=("0", "0")) -> None:
    now = int(time.time())
    hdr = ("wall_epoch,wall_utc,mono,port_sysid,src_sysid,src_comp,type,time_boot_ms,relative_alt_m,lat_e7,lon_e7,"
           "vx_cms,vy_cms,armed,custom_mode,landed_state,battery_remaining,fix_type,time_unix_usec")
    rows = [f"{now},u,0,{s},{s},1,HEARTBEAT,,,,,,,{a},4,,,," for s, a in (("1", armed[0]), ("2", armed[1]))]
    (R / "probes" / "30_record.csv").write_text("# start\n" + hdr + "\n" + "\n".join(rows) + "\n")


def send(run, cmd=ALLOWED_CMD) -> subprocess.CompletedProcess:
    script = HELPERS + COMMON + STUB_DOCKER + A4_ALLOWED_LINE \
        + f"V=0; EXP_MASTER=tcp:127.0.0.1:5760; EXP_SYSID=1; CMD='{cmd}'\n" + MREC + SEND + "send_verified"
    return bash(script, run["env"])


def gate(run, path="never-armed") -> subprocess.CompletedProcess:
    return subprocess.run(["bash", "-c", GATE, "cleanup_gate.sh", path], env=run["env"],
                          capture_output=True, text=True, timeout=60)


def authorize(run) -> None:
    (run["R"] / "APPENDIX_A_AUTHORIZATION.txt").write_text(
        f'user: "Appendix A authorized for run {run["rid"]}, both vehicles disarmed, no mission"\n')


def test_rv62_authorized_disarmed_command_recorded_and_gate_permits(run):
    authorize(run)
    recorder_csv(run["R"])
    r = send(run)
    assert r.returncode == 0, r.stdout + r.stderr
    log = (run["R"] / "manual_commands.log").read_text().splitlines()
    assert [re.search(r"phase=(\w+)", l).group(1) for l in log] == ["ATTEMPT", "SENT"]
    assert all(f"run={run['rid']}" in l and "class=APPENDIX_A_DISARMED" in l for l in log)
    ops = (run["R"] / "operator_log.txt").read_text().splitlines()
    assert set(log) <= set(ops)  # mirrored byte-identically
    assert "send-keys -t %3 long REQUEST_MESSAGE 148 Enter" in (run["W"] / "bench" / "2f1c" / "runs" / "sent_keys.txt").read_text()
    g = gate(run)
    assert g.returncode == 0, g.stdout + g.stderr
    assert "1 authorized Appendix A disarmed command" in g.stdout


def test_rv62_unauthorized_attempt_recorded_not_sent_and_gate_refuses(run):
    recorder_csv(run["R"])
    r = send(run)
    assert r.returncode != 0 and "NO SEND" in r.stdout
    log = (run["R"] / "manual_commands.log").read_text()
    assert "class=UNAUTHORIZED" in log and "phase=ATTEMPT" in log and "phase=NO_SEND" in log
    assert not (run["W"] / "bench" / "2f1c" / "runs" / "sent_keys.txt").exists()
    g = gate(run)
    assert g.returncode != 0 and "not an authorized disarmed validation command" in g.stderr + g.stdout


def test_rv62_armed_vehicle_blocks_send(run):
    authorize(run)
    recorder_csv(run["R"], armed=("0", "1"))
    r = send(run)
    assert r.returncode != 0 and "not confirmed disarmed" in r.stdout
    assert not (run["W"] / "bench" / "2f1c" / "runs" / "sent_keys.txt").exists()


def test_rv62_mission_run_refuses_manual_send(run):
    authorize(run)
    recorder_csv(run["R"])
    (run["R"] / "mission.pid").write_text("1\n")
    r = send(run)
    assert r.returncode != 0 and "mission was started" in r.stdout


@pytest.mark.parametrize("mutation, expect", [
    (lambda l: l[:1], "exactly one ATTEMPT"),                                   # attempt without outcome
    (lambda l: [x.replace("run=2F1c_20261119T000000Z", "run=2F1c_OTHER") for x in l], "run id"),
    (lambda l: [l[0].replace(" utc=", " extra=1 utc="), l[1]], "fields differ"),
    (lambda l: [l[0], l[1].replace("vehicle=0", "vehicle=1")], "vehicle/sysid"),
    (lambda l: l + [l[1]], "exactly one ATTEMPT"),                              # duplicate outcome
])
def test_rv62_inconsistent_records_refused(run, mutation, expect):
    authorize(run)
    recorder_csv(run["R"])
    assert send(run).returncode == 0
    p = run["R"] / "manual_commands.log"
    new = mutation(p.read_text().splitlines())
    p.write_text("\n".join(new) + "\n")
    # keep operator_log consistent with the mutated records, so only the record check can refuse
    (run["R"] / "operator_log.txt").write_text("\n".join(new) + "\n")
    g = gate(run)
    assert g.returncode != 0 and expect in g.stderr + g.stdout


def test_rv62_unrecorded_manual_mention_refused(run):
    (run["R"] / "operator_log.txt").write_text("2026-11-19T00:00:00Z sent mode LAND by hand with send-keys\n")
    g = gate(run)
    assert g.returncode != 0 and "not a MANUAL_CMD record" in g.stderr + g.stdout


def test_rv62_missing_authorization_refused_even_with_valid_records(run):
    authorize(run)
    recorder_csv(run["R"])
    assert send(run).returncode == 0
    (run["R"] / "APPENDIX_A_AUTHORIZATION.txt").unlink()
    g = gate(run)
    assert g.returncode != 0 and "APPENDIX_A_AUTHORIZATION" in g.stderr + g.stdout


def test_rv62_normal_path_refuses_any_manual_record(run):
    authorize(run)
    recorder_csv(run["R"])
    assert send(run).returncode == 0
    g = gate(run, "normal")
    assert g.returncode != 0 and "prohibited in a mission run" in g.stderr + g.stdout


def test_rv62_clean_never_armed_run_still_permits(run):
    g = gate(run)
    assert g.returncode == 0 and "none recorded and none mentioned" in g.stdout


# ---------------------------------------------------------------------------- RV6-3 surviving mission process
def leftover(run) -> subprocess.CompletedProcess:
    return bash(HELPERS + "leftover_mission_check", run["env"])


def test_rv63_clean_host_passes(run):
    r = leftover(run)
    assert r.returncode == 0 and "MISSION_PROCESS_CHECK_OK" in r.stdout, r.stdout


def test_rv63_text_mentioning_the_script_is_not_a_mission(run, procs):
    # a shell (or editor-like process) whose arguments merely mention the script must not be taken for a mission
    procs.append(subprocess.Popen(["bash", "-c", "sleep 30 # python scripts/run_swarm_mission.py --log-dir x"]))
    procs.append(subprocess.Popen(["sleep", "30", "scripts/run_swarm_mission.py"]))
    time.sleep(0.3)
    r = leftover(run)
    assert r.returncode == 0, r.stdout


def test_rv63_live_mission_from_earlier_run_refused_and_not_signalled(run, procs):
    old = run["W"] / "bench" / "2f1c" / "runs" / "2F1c_OLD"
    p = dummy_mission(procs, run["tmp"] / "prj", old / "run")
    r = leftover(run)
    assert r.returncode != 0 and f"pid {p.pid}" in r.stdout
    assert p.poll() is None  # still alive: the check never signals


def test_rv63_hung_stopped_mission_refused(run, procs):
    p = dummy_mission(procs, run["tmp"] / "prj", run["tmp"] / "x" / "run")
    os.kill(p.pid, signal.SIGSTOP)
    time.sleep(0.2)
    r = leftover(run)
    assert r.returncode != 0 and f"pid {p.pid} state T" in r.stdout


def test_rv63_stale_pid_file_of_dead_mission_passes(run):
    old = run["W"] / "bench" / "2f1c" / "runs" / "2F1c_OLD"
    old.mkdir(parents=True)
    q = subprocess.Popen(["true"])
    q.wait()
    (old / "mission.pid").write_text(f"{q.pid}\n")
    r = leftover(run)
    assert r.returncode == 0 and "no longer exists" in r.stdout


def test_rv63_reused_pid_is_not_mistaken_for_a_mission(run, procs):
    old = run["W"] / "bench" / "2f1c" / "runs" / "2F1c_OLD"
    old.mkdir(parents=True)
    q = subprocess.Popen(["sleep", "60"])
    procs.append(q)
    (old / "mission.pid").write_text(f"{q.pid}\n")
    r = leftover(run)
    assert r.returncode == 0 and "PID reused" in r.stdout


def test_rv63_ambiguous_zombie_python_refused(run, procs):
    z = subprocess.Popen([sys.executable, "-c",
                          "import os, time\nif os.fork() == 0:\n    os._exit(0)\ntime.sleep(60)\n"])
    procs.append(z)
    time.sleep(0.5)
    r = leftover(run)
    assert r.returncode != 0 and "zombie python" in r.stdout


def test_rv63_prestart_refuses_and_section5_up_is_gated(run, procs):
    dummy_mission(procs, run["tmp"] / "prj", run["tmp"] / "y" / "run")
    stubs = r'''
docker() { case "$1" in info) return 0;; ps) echo none;; inspect) return 1;; esac; }
ss() { return 0; }
'''
    r = bash(HELPERS + COMMON + stubs + PRESTART + "prestart_check", run["env"])
    assert r.returncode != 0 and "PRESTART_OK" not in r.stdout and "RV6-3" in r.stdout
    sec5 = TEXT[TEXT.index("## 5. Bring-up"):TEXT.index("## 6. CPU affinity")]
    up = sec5.index("./bin/uavsim up")
    assert sec5.rfind("if leftover_mission_check", 0, up) != -1 and sec5.index("\nfi\n", up) > up


# --------------------------------------------------------------------------------------------- J5-U gate
def j5u_setup(run, procs, sigint_age=200, snap_after=130):
    R = run["R"]
    (R / "SHUTDOWN_AUTHORIZATION.txt").write_text(
        f'user: "simulator-only teardown of {run["rid"]} authorized, mission unresponsive"\n')
    dummy_mission(procs, run["tmp"] / "prj", R / "run")
    sig = int(time.time()) - sigint_age
    (R / "SIGINT_SENT").write_text("pid x\n")
    os.utime(R / "SIGINT_SENT", (sig, sig))
    snapshot(run, sig + snap_after)
    assert copy_back_and_receipt(run, sig + snap_after).returncode == 0


def j5u(run) -> subprocess.CompletedProcess:
    return bash(HELPERS + COMMON + TEARDOWN_U + "teardown_gate_unresponsive", run["env"])


def test_j5u_permits_only_with_all_conditions(run, procs):
    j5u_setup(run, procs)
    r = j5u(run)
    assert r.returncode == 0 and "TEARDOWN_U_PERMITTED" in r.stdout, r.stdout


def test_j5u_refusals(run, procs):
    j5u_setup(run, procs)
    R = run["R"]
    auth = (R / "SHUTDOWN_AUTHORIZATION.txt").read_text()
    (R / "SHUTDOWN_AUTHORIZATION.txt").write_text(auth.replace("mission unresponsive", ""))
    assert "mission unresponsive" in j5u(run).stdout
    (R / "SHUTDOWN_AUTHORIZATION.txt").write_text(auth)
    # recovery started and the liveness record is fresh (not STALE): not shown unresponsive
    (R / "mission_console.txt").write_text("Executing graceful swarm shutdown...\n")
    (R / "run" / "mission_liveness.json").write_text(
        '{"pid": 1, "epoch_s": %f, "seq": 1, "final": false, "vehicles": {}}' % time.time())
    assert "not STALE" in j5u(run).stdout
    (R / "mission_console.txt").unlink()
    # a newer snapshot without receipt (stale evidence)
    snapshot(run, int(time.time()))
    assert "not verified" in j5u(run).stdout


def test_j5u_refuses_recent_sigint_and_old_snapshot(run, procs):
    j5u_setup(run, procs, sigint_age=60, snap_after=10)
    assert "SIGINT only" in j5u(run).stdout


def test_j5u_refuses_snapshot_before_unresponsive_period(run, procs):
    j5u_setup(run, procs, sigint_age=400, snap_after=30)
    assert "predates SIGINT+120" in j5u(run).stdout


def test_j5u_refuses_without_sigint_or_without_mission(run, procs):
    j5u_setup(run, procs)
    (run["R"] / "SIGINT_SENT").unlink()
    assert "no verified SIGINT" in j5u(run).stdout
    for p in procs:
        p.kill()
        p.wait()
    assert "no mission process" in j5u(run).stdout


# ----------------------------------------------------------------------------- R2 helpers still intact (rev 6)
def test_r2_pid_verification_unchanged(run, procs):
    R = run["R"]
    p = dummy_mission(procs, run["tmp"] / "prj", R / "run", rel=True)
    (R / "mission.pid").write_text(f"{p.pid}\n")
    r = bash(HELPERS + COMMON + "mission_pid_verified", run["env"])
    assert r.returncode == 0 and r.stdout.strip() == str(p.pid)
    (R / "mission.pid").write_text("1\n")
    r = bash(HELPERS + COMMON + "mission_sigint", run["env"])
    assert r.returncode != 0 and not (R / "SIGINT_SENT").exists() and p.poll() is None


# ------------------------------------------------------------- rev 8: Appendix A command allow-list (non-mutating)
def test_rev8_allow_list_line_is_the_non_mutating_request():
    assert A4_ALLOWED_LINE.startswith("A4_ALLOWED=('long REQUEST_MESSAGE 148' 'long SET_MESSAGE_INTERVAL 245 1000000')")
    assert "CMD='mode LAND'" not in TEXT[A4_START:TEXT.index("send_verified; echo", A4_START)]


@pytest.mark.parametrize("cmd", ["mode LAND", "arm throttle", "long REQUEST_MESSAGE 148 1", "mode GUIDED",
                                 "long SET_MESSAGE_INTERVAL 245 0", "long SET_MESSAGE_INTERVAL 999 1000000",
                                 "long COMPONENT_ARM_DISARM 1", "long NAV_TAKEOFF 0 0 0 0 0 0 10"])
def test_rev8_send_block_refuses_any_other_command(run, cmd):
    authorize(run)
    recorder_csv(run["R"])
    r = send(run, cmd)
    assert r.returncode != 0 and "allow-listed" in r.stdout
    assert not (run["W"] / "bench" / "2f1c" / "runs" / "sent_keys.txt").exists()
    log = (run["R"] / "manual_commands.log").read_text()
    assert "phase=ATTEMPT" in log and "phase=NO_SEND" in log      # the refused attempt is still recorded
    g = gate(run)                                                   # and the gate refuses a non-allow-listed record
    assert g.returncode != 0 and "not the allow-listed" in g.stdout + g.stderr


def test_rev8_gate_refuses_record_rewritten_to_another_command(run):
    import base64
    authorize(run)
    recorder_csv(run["R"])
    assert send(run).returncode == 0
    good = base64.b64encode(ALLOWED_CMD.encode()).decode()
    bad = base64.b64encode(b"mode LAND").decode()
    for name in ("manual_commands.log", "operator_log.txt"):
        p = run["R"] / name
        p.write_text(p.read_text().replace(f"cmd_b64={good}", f"cmd_b64={bad}"))
    g = gate(run)
    assert g.returncode != 0 and "not the allow-listed" in g.stdout + g.stderr
