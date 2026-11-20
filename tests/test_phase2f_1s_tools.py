"""
Phase 2F-1s (runbook revision 11): runbook tools with a fleet of ONE (sysid 1) and their refusals.

Code under test is EXTRACTED FROM THE RUNBOOK. Synthetic MAVLink on 127.0.0.1 and stubs only; no simulator.
Not evidence of live behaviour.
"""
import copy
import csv
import importlib.util
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
TEXT = (REPO / "phase_reports" / "phase_2F" / "RUNBOOK_2F_1C_LIVE_2UAV.md").read_text()
LIVE2 = REPO / "phase_reports" / "phase_2F" / "evidence" / "live" / "2F1c_20261120T163226Z" / "worker" / "manifest.json"
RID = "2F1s_20261120T000000Z"

_ess = importlib.util.spec_from_file_location("ess_tests", REPO / "tests" / "test_phase2f_extended_sys_state.py")
ESS = importlib.util.module_from_spec(_ess)
_ess.loader.exec_module(ESS)          # reuse its synthetic telemetry source (Telemetry) and port check


def _heredoc(tag):
    a = TEXT.index(f"<<'{tag}'\n") + len(f"<<'{tag}'\n")
    return TEXT[a:TEXT.index(f"\n{tag}\n", a)] + "\n"


def _block_containing(marker):
    i = TEXT.index(marker)
    a = TEXT.rindex("```bash\n", 0, i) + len("```bash\n")
    return TEXT[a:TEXT.index("\n```", i)] + "\n"


PROBE = _heredoc("__VEHICLE_PROBE_PY__")
GATE = _heredoc("__CLEANUP_GATE_SH__")
HELPERS = _heredoc("__HELPERS_SH__")
S6B = _block_containing("# [WORKER] §6b telemetry initialization (rev 10)")
_s7 = TEXT.index("$PY -I - $RUN/manifest.json $A <<'EOF' | tee $RUN/probes/20_manifest_identity.txt")
IDENTITY = TEXT[TEXT.index("\n", _s7) + 1:TEXT.index("\nEOF\n", _s7) + 1]


def manifest(n=1, first=0):
    m = json.loads(LIVE2.read_text())
    m["vehicles"] = copy.deepcopy(m["vehicles"][first:first + n])
    return m


@pytest.fixture
def run(tmp_path):
    R = tmp_path / "runs" / RID
    for d in ("run", "probes", "consoles"):
        (R / d).mkdir(parents=True)
    (R / "manifest.json").write_text(json.dumps(manifest(1)))
    A = tmp_path / "assets"
    A.mkdir()
    (A / "vehicle_probe.py").write_text(PROBE)
    env = dict(os.environ, RUN=str(R), RUN_ID=RID, A=str(A), PY=sys.executable, PRJ=str(REPO), C="c", NV="1",
               W=str(tmp_path), HOME=str(tmp_path))
    return {"R": R, "A": A, "env": env, "tmp": tmp_path}


def probe(run, *args, timeout=60):
    return subprocess.run([sys.executable, "-I", str(run["A"] / "vehicle_probe.py"), *args], capture_output=True,
                          text=True, timeout=timeout)


def bash(script, env, timeout=180):
    return subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True, timeout=timeout)


# --------------------------------------------------------------------------------------- probe identity
def test_probe_accepts_exactly_vehicle_0_sysid_1_as_a_fleet_of_one(run):
    spec = importlib.util.spec_from_file_location("vp1s", run["A"] / "vehicle_probe.py")
    vp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vp)
    ports, *_ = vp.load_manifest(str(run["R"] / "manifest.json"))
    assert ports == {1: ("ardupilot_iris_gimbal_0", "127.0.0.1", 14750)}


@pytest.mark.parametrize("m", [manifest(1, first=1),                       # only vehicle 1 (sysid 2): refused
                               {**manifest(2), "vehicles": manifest(2)["vehicles"] + manifest(1)["vehicles"]},
                               {**manifest(1), "vehicles": []}])
def test_probe_refuses_any_other_fleet(run, tmp_path, m):
    p = tmp_path / "m.json"
    p.write_text(json.dumps(m))
    r = probe(run, "state", "--manifest", str(p), "--seconds", "0.2")
    assert r.returncode == 2 and json.loads(r.stdout)["verdict"] == "BLOCKED_UNEXPECTED_FLEET"


def test_manual_land_gate_subcommand_needs_two_vehicles(run):
    r = probe(run, "gate", "--manifest", str(run["R"] / "manifest.json"), "--seconds", "0.2", "--target", "0")
    assert r.returncode == 2 and json.loads(r.stdout)["verdict"] == "BLOCKED_GATE_NEEDS_TWO_VEHICLES"


@ESS.needs_ports
def test_probe_state_single_vehicle_true_with_fresh_on_ground(run):
    t = ESS.Telemetry(ESS.origin(), 4.5)
    t.start()
    time.sleep(0.3)
    r = probe(run, "state", "--manifest", str(run["R"] / "manifest.json"), "--seconds", "3")
    t.join()
    out = json.loads(r.stdout)
    assert r.returncode == 0 and out["verdict"] == "TRUE" and list(out["vehicles"]) == ["1"]


@ESS.needs_ports
def test_probe_state_single_vehicle_unknown_without_extended_sys_state(run):
    t = ESS.Telemetry(ESS.origin(), 4.5, ess={1: False, 2: False})
    t.start()
    time.sleep(0.3)
    r = probe(run, "state", "--manifest", str(run["R"] / "manifest.json"), "--seconds", "3")
    t.join()
    assert r.returncode == 1 and json.loads(r.stdout)["verdict"] == "UNKNOWN"


# -------------------------------------------------------------------------------------------- route
COLS = ESS.COLS


def _route_csv(path, sysids=("1",)):
    t = 1_800_000_000.0
    rows = []
    for s in sysids:
        rows += [ESS._row(t - 2, int(s), "HEARTBEAT", armed=0, custom_mode=0),
                 ESS._row(t + 3, int(s), "HEARTBEAT", armed=0, custom_mode=0)]
    rows.append(ESS._row(t + 1, 1, "COMMAND_ACK", ack_command=511, ack_result=0))
    rows += [ESS._row(t + 2 + i, 1, "EXTENDED_SYS_STATE", landed_state=1) for i in range(3)]
    with open(path, "w", newline="") as fh:
        fh.write("# start\n")
        w = csv.DictWriter(fh, fieldnames=COLS)
        w.writeheader()
        w.writerows(sorted(rows, key=lambda r: float(r["wall_epoch"])))
    return t


@pytest.mark.parametrize("fleet, rc", [("1", 0), ("2", 1)])     # fleet 2 without vehicle 2 heartbeats must FAIL
def test_route_fleet_size(run, tmp_path, fleet, rc):
    since = _route_csv(tmp_path / "a.csv")
    r = probe(run, "route", "--command", "511", "--fleet", fleet, "--csv", str(tmp_path / "a.csv"), "--target", "1",
              "--since", str(since))
    assert r.returncode == rc, r.stdout


def test_route_refuses_target_outside_fleet(run, tmp_path):
    since = _route_csv(tmp_path / "a.csv")
    r = probe(run, "route", "--fleet", "1", "--csv", str(tmp_path / "a.csv"), "--target", "2", "--since", str(since))
    assert r.returncode == 2 and json.loads(r.stdout)["verdict"] == "BLOCKED_TARGET_NOT_IN_FLEET"


# --------------------------------------------------------------------------------------- §7 identity
@pytest.mark.parametrize("nv, n, ok", [("1", 1, True), ("2", 2, True), ("2", 1, False), ("1", 2, False), (None, 1, False)])
def test_section7_identity_requires_the_declared_fleet_size(run, tmp_path, nv, n, ok):
    p = tmp_path / "m.json"
    p.write_text(json.dumps(manifest(n)))
    env = {k: v for k, v in os.environ.items() if k != "NV"}
    if nv:
        env["NV"] = nv
    r = subprocess.run([sys.executable, "-I", "-", str(p), str(run["A"])], input=IDENTITY, capture_output=True,
                       text=True, timeout=30, env=env)
    assert (r.returncode == 0 and "IDENTITY OK" in r.stdout) is ok, r.stdout + r.stderr


# ------------------------------------------------------------------------------------- send_verified
STUB = r'''
el() { echo 0; }
oplog() { echo "$(date -u +%FT%TZ) $*" >> "$RUN/operator_log.txt"; }
blocked() { echo "BLOCKED: $*" >> "$RUN/BLOCKED"; }
docker() {
  case "$*" in
    *list-windows*) echo ardupilot_iris_gimbal_0;;
    *list-panes*) echo "%4";;
    *capture-pane*) printf 'Connect tcp:127.0.0.1:5760\n"--sysid" "1"\n';;
    *send-keys*) echo "$*" >> "$RUN/../sent_keys.txt";;
  esac
}
'''


def _hb_csv(R, sysids=("1",)):
    now = time.time()
    with open(R / "probes" / "30_record.csv", "w") as fh:
        fh.write("# start\n" + ",".join(COLS) + "\n")
        for s in sysids:
            fh.write(f"{now:.3f},u,0,{s},{s},1,HEARTBEAT,,,,,,,0,0,,,,,,\n")


def test_send_verified_single_vehicle_sends_after_its_own_disarmed_check(run):
    _hb_csv(run["R"])
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(f'user: "first single-UAV flight, run {RID}"\n')
    r = bash(HELPERS + STUB + "send_verified 0 tcp:127.0.0.1:5760 1 'long SET_MESSAGE_INTERVAL 245 1000000'",
             run["env"])
    assert r.returncode == 0, r.stdout + r.stderr
    assert "send-keys -t %4" in (run["tmp"] / "runs" / "sent_keys.txt").read_text()


def test_send_verified_refuses_a_vehicle_not_in_the_manifest(run):
    _hb_csv(run["R"], ("1", "2"))
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(f'user: "first single-UAV flight, run {RID}"\n')
    r = bash(HELPERS + STUB + "send_verified 1 tcp:127.0.0.1:5770 2 'long SET_MESSAGE_INTERVAL 245 1000000'",
             run["env"])
    assert r.returncode != 0 and "not a vehicle in the run manifest" in r.stdout
    assert not (run["tmp"] / "runs" / "sent_keys.txt").exists()


# ---------------------------------------------------------------------------------------- cleanup gate
def _stub_probe(run, vehicles):
    (run["A"] / "vehicle_probe.py").write_text(
        "import json\nprint(json.dumps({'verdict': 'TRUE', 'vehicles': "
        + json.dumps({str(i + 1): {"landed_and_disarmed": "TRUE"} for i in range(vehicles)}) + "}))\n")


@pytest.mark.parametrize("reported, ok", [(1, True), (2, False)])
def test_gate_counts_vehicles_from_the_run_manifest(run, reported, ok):
    _stub_probe(run, reported)
    g = subprocess.run(["bash", "-c", GATE, "cleanup_gate.sh", "never-armed"], env=run["env"], capture_output=True,
                       text=True, timeout=60)
    assert (g.returncode == 0) is ok, g.stdout + g.stderr


@ESS.needs_ports
def test_real_gate_with_real_probe_permits_a_landed_single_vehicle(run):
    t = ESS.Telemetry(ESS.origin(), 13.0)
    t.start()
    time.sleep(0.3)
    g = subprocess.run(["bash", "-c", GATE, "cleanup_gate.sh", "never-armed"], env=run["env"], capture_output=True,
                       text=True, timeout=90)
    t.join()
    assert g.returncode == 0 and "CLEANUP_PERMITTED" in g.stdout, g.stdout + g.stderr


# ----------------------------------------------------------------------------------------- §6b, NV, env.sh
def _fake_probe(run):
    (run["A"] / "vehicle_probe.py").write_text(
        (REPO / "tests" / "test_phase2f_rev10.py").read_text().split("FAKE_PROBE = r'''")[1].split("'''")[0])


def test_s6b_single_vehicle_sends_one_request(run):
    _fake_probe(run)
    (run["R"] / "FLIGHT_AUTHORIZATION.txt").write_text(f'user: "first single-UAV flight, run {RID}"\n')
    stub = 'taskset() { shift 2; "$@"; }\nss() { return 0; }\n'
    body = S6B.replace("source ~/gpu_worker/bench/2f1c/env.sh; cd $RUN/probes", "cd $RUN/probes")
    bash(HELPERS + STUB + stub + body + "\nkill $(cat $RUN/probes/recorder.pid) 2>/dev/null; true", run["env"])
    assert "§6b telemetry init PASS (1 vehicle(s))" in (run["R"] / "operator_log.txt").read_text()
    sent = (run["tmp"] / "runs" / "sent_keys.txt").read_text().splitlines()
    assert sent == ["exec c tmux send-keys -t %4 long SET_MESSAGE_INTERVAL 245 1000000 Enter"]


def test_s6b_refuses_when_fleet_size_is_unset(run):
    _fake_probe(run)
    env = {k: v for k, v in run["env"].items() if k != "NV"}
    body = S6B.replace("source ~/gpu_worker/bench/2f1c/env.sh; cd $RUN/probes", "cd $RUN/probes")
    r = bash(HELPERS + STUB + 'ss() { return 0; }\n' + body, env)
    assert "NV (fleet size)" in r.stdout and "telemetry init FAILED" in (run["R"] / "BLOCKED").read_text()
    assert not (run["tmp"] / "runs" / "sent_keys.txt").exists()


@pytest.mark.parametrize("nv", ["1", "2"])
def test_env_sh_carries_fleet_size_and_scenario(tmp_path, nv):
    a = TEXT.index("cat > $LOCAL_EV/env.sh <<EOF\n")
    block = TEXT[a:TEXT.index("\nEOF\n", a) + 5]
    script = f"NV={nv}; RUN_ID=X; LOCAL_EV={tmp_path}\n" + block + f"\nHOME={tmp_path}; . {tmp_path}/env.sh 2>/dev/null; echo \"$NV $SC\""
    out = subprocess.run(["bash", "-c", script.replace(". \\$W/bench/2f1c/helpers.sh", "true")], capture_output=True,
                         text=True).stdout.split()
    assert out == [nv, f"/tmp/uavx_phase2e/official_{nv}uav.yaml"]


def test_single_uav_assets_and_commands():
    assert "198d1dee2604a0d4c1bc8f6922505b1b3b4a2c341f323cf353eb2afe8f63ddfd  official_1uav.yaml" in TEXT
    assert "docker cp $A/official_${NV}uav.yaml $C:$SC" in TEXT
    assert "--config config/uavsim_${NV}uav_short_hop.yaml" in TEXT
    assert (REPO / "config" / "uavsim_1uav_short_hop.yaml").exists()
    import hashlib
    sc = REPO / "phase_reports" / "phase_2E" / "evidence" / "live" / "scenarios" / "official_1uav.yaml"
    assert hashlib.sha256(sc.read_bytes()).hexdigest().startswith("198d1dee")
