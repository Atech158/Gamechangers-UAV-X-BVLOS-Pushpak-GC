"""
Runbook revision 8 regression tests: the embedded vehicle_probe.py (EXTRACTED FROM THE RUNBOOK) and the §7 identity
check against the ACTUAL official manifest structure observed live on 2026-11-19 (run 2F1c_20261119T160152Z), plus
the Appendix A non-mutating routing verdict (`route`).

Local only: synthetic MAVLink on 127.0.0.1, no simulator, no vehicle. Not evidence of live behaviour.
"""
import copy
import csv
import importlib.util
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

pymavlink = pytest.importorskip("pymavlink")
from pymavlink.dialects.v20 import ardupilotmega as m2  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
RUNBOOK = (REPO / "phase_reports" / "phase_2F" / "RUNBOOK_2F_1C_LIVE_2UAV.md").read_text()
LIVE_MANIFEST = REPO / "phase_reports" / "phase_2F" / "evidence" / "live" / "2F1c_20261119T160152Z" / "worker" / "manifest.json"


def _heredoc(tag):
    a = RUNBOOK.index(f"<<'{tag}'\n") + len(f"<<'{tag}'\n")
    return RUNBOOK[a:RUNBOOK.index(f"\n{tag}\n", a)] + "\n"


PROBE_SRC = _heredoc("__VEHICLE_PROBE_PY__")
_s7 = RUNBOOK.index("$PY -I - $RUN/manifest.json $A <<'EOF' | tee $RUN/probes/20_manifest_identity.txt")
IDENTITY_SCRIPT = RUNBOOK[RUNBOOK.index("\n", _s7) + 1:RUNBOOK.index("\nEOF\n", _s7) + 1]


@pytest.fixture(scope="module")
def probe_dir(tmp_path_factory):
    d = tmp_path_factory.mktemp("assets")
    (d / "vehicle_probe.py").write_text(PROBE_SRC)
    return d


@pytest.fixture(scope="module")
def vp(probe_dir):
    spec = importlib.util.spec_from_file_location("vehicle_probe", probe_dir / "vehicle_probe.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def live_manifest():
    return json.loads(LIVE_MANIFEST.read_text())


def write(tmp_path, m, name="manifest.json"):
    p = tmp_path / name
    p.write_text(json.dumps(m))
    return p


def run_probe(probe_dir, *args, timeout=30):
    return subprocess.run([sys.executable, "-I", str(probe_dir / "vehicle_probe.py"), *args],
                          capture_output=True, text=True, timeout=timeout)


def ports_free(*ports):
    for port in ports:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        except OSError:
            return False
        try:
            s.bind(("127.0.0.1", port))
        except OSError:
            return False
        finally:
            s.close()
    return True


# ------------------------------------------------------------------------------------------ manifest parsing
def test_live_manifest_really_uses_a_list():
    eps = [v["endpoints"]["extra_out"] for v in live_manifest()["vehicles"]]
    assert eps == [["127.0.0.1:14750"], ["127.0.0.1:14751"]]


@pytest.mark.parametrize("value, expected", [
    (["127.0.0.1:14651"], ("127.0.0.1", 14651)),      # current official list format
    (["127.0.0.1:14750"], ("127.0.0.1", 14750)),      # historical list format
    ("127.0.0.1:14751", ("127.0.0.1", 14751)),        # older string form
])
def test_parse_extra_out_accepts(vp, value, expected):
    assert vp.parse_extra_out(value, "v") == expected


@pytest.mark.parametrize("value", [
    [], ["127.0.0.1:14750", "127.0.0.1:14760"], [14750], {"a": 1}, None, 14750,
    "127.0.0.1", "127.0.0.1:abc", "127.0.0.1:80", "127.0.0.1:70000", " 127.0.0.1:14750", "127.0.0.1:14750 ",
    "10.0.0.4:14750", "localhost:14750", "udp:127.0.0.1:14750", ["127.0.0.1:14750", ""],
])
def test_parse_extra_out_rejects(vp, value):
    with pytest.raises(ValueError):
        vp.parse_extra_out(value, "v")


def test_load_manifest_live_structure_maps_identity_to_port(vp):
    ports, lat0, lon0, zone = vp.load_manifest(str(LIVE_MANIFEST))
    assert ports == {1: ("ardupilot_iris_gimbal_0", "127.0.0.1", 14750),
                     2: ("ardupilot_iris_gimbal_1", "127.0.0.1", 14751)}


def test_load_manifest_current_official_ports(vp, tmp_path):
    manifest = live_manifest()
    for i, vehicle in enumerate(manifest["vehicles"]):
        vehicle["endpoints"]["extra_out"] = [f"127.0.0.1:{14651 + 10 * i}"]
    ports, *_ = vp.load_manifest(str(write(tmp_path, manifest)))
    assert ports == {1: ("ardupilot_iris_gimbal_0", "127.0.0.1", 14651),
                     2: ("ardupilot_iris_gimbal_1", "127.0.0.1", 14661)}


def _mutated(fn):
    m = copy.deepcopy(live_manifest())
    fn(m)
    return m


@pytest.mark.parametrize("mutate, verdict", [
    (lambda m: m["vehicles"][0]["endpoints"].__setitem__("extra_out", []), "BLOCKED_BAD_EXTRA_OUT"),
    (lambda m: m["vehicles"][0]["endpoints"].__setitem__("extra_out", ["127.0.0.1:14750", "127.0.0.1:14752"]),
     "BLOCKED_BAD_EXTRA_OUT"),
    (lambda m: m["vehicles"][1]["endpoints"].__setitem__("extra_out", ["127.0.0.1:14750"]), "BLOCKED_PORTS_NOT_UNIQUE"),
    (lambda m: m["vehicles"][1]["endpoints"].__setitem__("sysid", 1), "BLOCKED_ENDPOINT_SYSID_MISMATCH"),
    (lambda m: m["vehicles"].reverse(), "BLOCKED_UNEXPECTED_FLEET"),
    (lambda m: m["vehicles"][0]["endpoints"].pop("extra_out"), "BLOCKED_BAD_EXTRA_OUT"),
])
def test_probe_cli_refuses_bad_manifests_cleanly(probe_dir, tmp_path, mutate, verdict):
    r = run_probe(probe_dir, "state", "--manifest", str(write(tmp_path, _mutated(mutate))), "--seconds", "0.2")
    assert r.returncode == 2, r.stdout + r.stderr
    assert json.loads(r.stdout)["verdict"] == verdict          # a JSON verdict, not a traceback
    assert "Traceback" not in r.stderr


# --------------------------------------------------------------------------------------- §7 identity check
def identity(probe_dir, manifest):
    return subprocess.run([sys.executable, "-I", "-", str(manifest), str(probe_dir)], input=IDENTITY_SCRIPT,
                          capture_output=True, text=True, timeout=30, env=dict(os.environ, NV="2"))   # 2F-1s: declared size


def test_section7_identity_accepts_live_manifest(probe_dir):
    r = identity(probe_dir, LIVE_MANIFEST)
    assert r.returncode == 0 and "IDENTITY OK" in r.stdout, r.stderr


@pytest.mark.parametrize("mutate", [
    lambda m: m["vehicles"][0]["endpoints"].__setitem__("extra_out", ["127.0.0.1:14750", "127.0.0.1:14752"]),
    lambda m: m["vehicles"][1]["endpoints"].__setitem__("extra_out", ["127.0.0.1:14750"]),
    lambda m: m["vehicles"][1]["endpoints"].__setitem__("sysid", 1),
    lambda m: m["vehicles"][0].__setitem__("sysid", 3),
])
def test_section7_identity_refuses(probe_dir, tmp_path, mutate):
    r = identity(probe_dir, write(tmp_path, _mutated(mutate)))
    assert r.returncode != 0 and "IDENTITY OK" not in r.stdout


def test_section7_and_probe_share_one_parser():
    assert "from vehicle_probe import parse_extra_out" in IDENTITY_SCRIPT
    gate = _heredoc("__CLEANUP_GATE_SH__")
    assert '"$PY" -I "$A/vehicle_probe.py" state --manifest "$RUN/manifest.json"' in gate


# ------------------------------------------------------------------------------- cleanup-probe behaviour
@pytest.mark.skipif(not ports_free(14750, 14751), reason="extra_out test ports busy on this host")
def test_probe_with_live_manifest_and_no_traffic_is_unknown_not_true(probe_dir):
    r = run_probe(probe_dir, "state", "--manifest", str(LIVE_MANIFEST), "--seconds", "0.5")
    out = json.loads(r.stdout)
    assert r.returncode == 1 and out["verdict"] == "UNKNOWN"   # the gates refuse on anything but TRUE
    assert all(v["landed_and_disarmed"] == "UNKNOWN" for v in out["vehicles"].values())


# ----------------------------------------------------------------------- routing: recorder + route (loopback)
class _Udp:
    def __init__(self, port):
        self.sock, self.addr = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), ("127.0.0.1", port)

    def write(self, buf):
        self.sock.sendto(buf, self.addr)


def _mav(sysid, port):
    return m2.MAVLink(_Udp(port), srcSystem=sysid, srcComponent=1)


def _hb(mav, armed=False, mode=0):
    mav.heartbeat_send(2, 3, 89 | (128 if armed else 0), mode, 3)


@pytest.mark.skipif(not ports_free(14750, 14751), reason="extra_out test ports busy on this host")
def test_recorder_logs_command_ack_and_route_passes_end_to_end(probe_dir, tmp_path):
    csv_path = tmp_path / "30_record.csv"
    rec = subprocess.Popen([sys.executable, "-I", str(probe_dir / "vehicle_probe.py"), "record", "--manifest",
                            str(LIVE_MANIFEST), "--out", str(csv_path), "--max-seconds", "4"])
    time.sleep(1.0)
    v1, v2 = _mav(1, 14750), _mav(2, 14751)
    _hb(v1), _hb(v2)
    time.sleep(0.3)
    since = time.time()
    time.sleep(0.2)
    v1.command_ack_send(512, 0)          # the target answers the REQUEST_MESSAGE
    _hb(v1), _hb(v2)
    rec.wait(timeout=15)
    rows = list(csv.DictReader(l for l in open(csv_path) if not l.startswith("#")))
    acks = [r for r in rows if r["type"] == "COMMAND_ACK"]
    assert acks and acks[0]["ack_command"] == "512" and acks[0]["ack_result"] == "0" and acks[0]["src_sysid"] == "1"
    r = run_probe(probe_dir, "route", "--csv", str(csv_path), "--target", "1", "--since", str(since))
    assert r.returncode == 0 and json.loads(r.stdout)["verdict"] == "PASS", r.stdout


COLS = ["wall_epoch", "wall_utc", "mono", "port_sysid", "src_sysid", "src_comp", "type", "time_boot_ms",
        "relative_alt_m", "lat_e7", "lon_e7", "vx_cms", "vy_cms", "armed", "custom_mode", "landed_state",
        "battery_remaining", "fix_type", "time_unix_usec", "ack_command", "ack_result"]


def _row(t, sysid, mtype, armed="", mode="", ack=("", ""), port=None, comp=1):
    r = dict.fromkeys(COLS, "")
    r.update(wall_epoch=f"{t:.3f}", port_sysid=str(port or sysid), src_sysid=str(sysid), src_comp=str(comp),
             type=mtype, armed=armed, custom_mode=mode, ack_command=ack[0], ack_result=ack[1])
    return r


def route_case(probe_dir, tmp_path, **kw):
    t = 1_800_000_000.0
    opts = dict(ack_sysid=1, ack_result="0", other_ack=False, armed_during=False, mode_during="0", old_csv=False,
                other_port_ack=False)
    opts.update(kw)
    rows = [_row(t - 2, 1, "HEARTBEAT", "0", "0"), _row(t - 2, 2, "HEARTBEAT", "0", "0")]
    if opts["ack_sysid"]:
        rows.append(_row(t + 1, opts["ack_sysid"], "COMMAND_ACK", ack=("512", opts["ack_result"])))
    if opts["other_ack"]:
        rows.append(_row(t + 1.5, 2, "COMMAND_ACK", ack=("512", "0")))
    if opts["other_port_ack"]:                              # sysid 1's ack seen on sysid 2's port: foreign, not counted
        rows.append(_row(t + 1.5, 1, "COMMAND_ACK", ack=("512", "0"), port=2))
    rows += [_row(t + 2, 1, "HEARTBEAT", "1" if opts["armed_during"] else "0", opts["mode_during"]),
             _row(t + 2, 2, "HEARTBEAT", "0", "0")]
    cols = COLS[:-2] if opts["old_csv"] else COLS
    p = tmp_path / "rec.csv"
    with open(p, "w", newline="") as fh:
        fh.write("# vehicle_probe record start\n")
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    r = run_probe(probe_dir, "route", "--csv", str(p), "--target", "1", "--since", str(t), "--window", "15")
    return r.returncode, json.loads(r.stdout)


def test_route_pass(probe_dir, tmp_path):
    rc, out = route_case(probe_dir, tmp_path)
    assert rc == 0 and out["verdict"] == "PASS"


@pytest.mark.parametrize("kw, failing", [
    (dict(ack_sysid=None), "target_ack_accepted"),
    (dict(ack_result="4"), "target_ack_accepted"),                  # MAV_RESULT_FAILED
    (dict(ack_sysid=2), "target_ack_accepted"),                     # wrong vehicle answered
    (dict(other_ack=True), "other_vehicle_no_ack"),                 # both answered: routing not isolated
    (dict(armed_during=True), "sysid1_disarmed_throughout"),
    (dict(mode_during="9"), "sysid1_mode_unchanged"),               # any mode change fails
    (dict(old_csv=True), "csv_has_ack_columns"),                    # pre-rev-8 recorder CSV
])
def test_route_fail_cases(probe_dir, tmp_path, kw, failing):
    rc, out = route_case(probe_dir, tmp_path, **kw)
    assert rc == 1 and out["verdict"] == "FAIL" and out["checks"][failing] is False


def test_route_ignores_foreign_ack_on_other_port(probe_dir, tmp_path):
    rc, out = route_case(probe_dir, tmp_path, other_port_ack=True)
    assert rc == 0 and out["checks"]["other_vehicle_no_ack"] is True


def test_recorder_keeps_existing_column_positions(vp):
    src = PROBE_SRC
    cols = src[src.index('cols = ["wall_epoch"'):src.index("]", src.index('cols = ["wall_epoch"')) + 1]
    order = [c.strip(' "\n') for c in cols.split("[", 1)[1].rstrip("]").split(",")]
    assert order == COLS                                    # indices 0..18 unchanged; ack columns appended
    assert order.index("armed") == 13 and order.index("custom_mode") == 14
