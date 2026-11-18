#!/usr/bin/env python3
"""
LOCAL LOGIC TEST ONLY. Feeds synthetic MAVLink packets over loopback (test ports 39850/39851) to vehicle_probe.py.
No vehicle, simulator, MAVProxy or worker is involved. Shows the probe's fail-closed logic, nothing about a real link.
"""
import json
import math
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as m2

HERE = os.path.dirname(os.path.abspath(__file__))
PY = sys.executable
PROBE = os.path.join(HERE, "vehicle_probe.py")
P0, P1 = 39850, 39851
LAT0, LON0 = -35.389138, 149.219188
PADS = {1: (-356.0, -15.0), 2: (-356.0, -9.0)}
TMP = tempfile.mkdtemp(dir=HERE)
MANIFEST = os.path.join(TMP, "manifest.json")
json.dump({
    "world": {"origin": {"latitude_deg": LAT0, "longitude_deg": LON0}},
    "roi": {"mission_extent_enu": [-250.0, 250.0, -250.0, 250.0]},
    "gcs": {"pose_enu": [-365, 0, 0, 0, 0, 0]},
    "vehicles": [{"name": "ardupilot_iris_gimbal_0", "sysid": 1, "endpoints": {"extra_out": f"127.0.0.1:{P0}"}},
                 {"name": "ardupilot_iris_gimbal_1", "sysid": 2, "endpoints": {"extra_out": f"127.0.0.1:{P1}"}}],
}, open(MANIFEST, "w"))

p = math.radians(LAT0)
M_LAT = 111132.92 - 559.82 * math.cos(2 * p) + 1.175 * math.cos(4 * p)
M_LON = 111412.84 * math.cos(p) - 93.5 * math.cos(3 * p)
TX = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
RESULTS = []


def latlon(x, y):
    return int((LAT0 + y / M_LAT) * 1e7), int((LON0 + x / M_LON) * 1e7)


def packets(sysid, armed=False, landed=1, alt=0.0, xy=None, battery=80, fix=3, include=None, boot_ms=1000, speed=0.0):
    mav = m2.MAVLink(None, srcSystem=sysid, srcComponent=1)
    x, y = xy or PADS[sysid]
    lat, lon = latlon(x, y)
    msgs = {
        "HEARTBEAT": m2.MAVLink_heartbeat_message(2, 3, 128 if armed else 0, 4, 3, 3),
        "EXTENDED_SYS_STATE": m2.MAVLink_extended_sys_state_message(0, landed),
        "GLOBAL_POSITION_INT": m2.MAVLink_global_position_int_message(boot_ms, lat, lon, 0, int(alt * 1000),
                                                                      int(speed * 100), 0, 0, 0),
        "SYS_STATUS": m2.MAVLink_sys_status_message(0, 0, 0, 0, 12000, 0, battery, 0, 0, 0, 0, 0, 0),
        "GPS_RAW_INT": m2.MAVLink_gps_raw_int_message(0, fix, lat, lon, 0, 0, 0, 0, 0, 10),
        "SYSTEM_TIME": m2.MAVLink_system_time_message(0, boot_ms),
    }
    keep = include if include is not None else list(msgs)
    return [msgs[k].pack(mav) for k in keep]


def send(port, bufs):
    for b in bufs:
        TX.sendto(b, ("127.0.0.1", port))


def run_probe(args, feeder, settle=0.4):
    proc = subprocess.Popen([PY, "-I", PROBE] + args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    time.sleep(settle)                         # let it bind
    feeder()
    out, err = proc.communicate(timeout=60)
    try:
        return proc.returncode, json.loads(out)
    except json.JSONDecodeError:
        return proc.returncode, {"raw_stdout": out, "stderr": err[-800:]}


def check(name, cond, detail=""):
    RESULTS.append((name, bool(cond)))
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")


def stream(duration, per_vehicle, rate_hz=5):
    end = time.time() + duration
    while time.time() < end:
        for sysid, port in ((1, P0), (2, P1)):
            if per_vehicle.get(sysid) is not None:
                send(port, per_vehicle[sysid]())
        time.sleep(1.0 / rate_hz)


def state(per, seconds=2.0):
    return run_probe(["state", "--manifest", MANIFEST, "--seconds", str(seconds)],
                     lambda: stream(seconds - 0.6, per))


# 1 both landed, disarmed, fresh -> TRUE, exit 0
rc, r = state({1: lambda: packets(1), 2: lambda: packets(2)})
check("both landed+disarmed fresh -> TRUE exit 0", rc == 0 and r["verdict"] == "TRUE", f"rc={rc}")

# 2 EXTENDED_SYS_STATE missing on vehicle 2 -> UNKNOWN (never ON_GROUND)
rc, r = state({1: lambda: packets(1), 2: lambda: packets(2, include=["HEARTBEAT", "GLOBAL_POSITION_INT", "SYS_STATUS", "GPS_RAW_INT"])})
v2 = r["vehicles"]["2"]
check("missing EXTENDED_SYS_STATE -> UNKNOWN, exit 1",
      rc == 1 and v2["on_ground_extended_sys_state"] == "UNKNOWN" and v2["landed_and_disarmed"] == "UNKNOWN"
      and r["verdict"] == "UNKNOWN", f"rc={rc} v2={v2['landed_and_disarmed']}")

# 3 HEARTBEAT missing -> armed UNKNOWN
rc, r = state({1: lambda: packets(1, include=["EXTENDED_SYS_STATE", "GLOBAL_POSITION_INT"]), 2: lambda: packets(2)})
check("missing HEARTBEAT -> disarmed UNKNOWN, exit 1", rc == 1 and r["vehicles"]["1"]["disarmed"] == "UNKNOWN")

# 4 GLOBAL_POSITION_INT missing -> altitude UNKNOWN
rc, r = state({1: lambda: packets(1, include=["HEARTBEAT", "EXTENDED_SYS_STATE"]), 2: lambda: packets(2)})
check("missing altitude -> below_0_5_m UNKNOWN, exit 1", rc == 1 and r["vehicles"]["1"]["below_0_5_m"] == "UNKNOWN")

# 5 armed -> FALSE
rc, r = state({1: lambda: packets(1, armed=True), 2: lambda: packets(2)})
check("armed vehicle -> FALSE, exit 1", rc == 1 and r["vehicles"]["1"]["landed_and_disarmed"] == "FALSE" and r["verdict"] == "FALSE")

# 6 landed_state UNDEFINED (0) -> UNKNOWN
rc, r = state({1: lambda: packets(1, landed=0), 2: lambda: packets(2)})
check("landed_state UNDEFINED -> UNKNOWN", rc == 1 and r["vehicles"]["1"]["on_ground_extended_sys_state"] == "UNKNOWN")

# 7 stale: everything sent once at the start, evaluated > 5 s later -> UNKNOWN
rc, r = run_probe(["state", "--manifest", MANIFEST, "--seconds", "6.5"],
                  lambda: (send(P0, packets(1)), send(P1, packets(2))))
check("stale (> 5 s old) telemetry -> UNKNOWN, exit 1",
      rc == 1 and r["verdict"] == "UNKNOWN" and r["vehicles"]["1"]["landed_and_disarmed"] == "UNKNOWN",
      f"ages={r['vehicles']['1']['ages_s']}")

# 8 battery -1 -> UNKNOWN; 0..100 valid; out of range -> UNKNOWN; missing -> UNKNOWN
rc, r = state({1: lambda: packets(1, battery=-1), 2: lambda: packets(2, battery=7)})
check("battery_remaining -1 -> UNKNOWN (not critical)",
      r["vehicles"]["1"]["battery"]["status"] == "UNKNOWN" and r["vehicles"]["1"]["battery"]["pct"] is None)
check("battery_remaining 7 -> VALID 7", r["vehicles"]["2"]["battery"] == {**r["vehicles"]["2"]["battery"], "status": "VALID", "pct": 7})
rc, r = state({1: lambda: packets(1, battery=120), 2: lambda: packets(2, include=["HEARTBEAT", "EXTENDED_SYS_STATE", "GLOBAL_POSITION_INT"])})
check("battery_remaining 120 -> UNKNOWN", r["vehicles"]["1"]["battery"]["status"] == "UNKNOWN")
check("battery missing -> UNKNOWN", r["vehicles"]["2"]["battery"]["status"] == "UNKNOWN" and r["vehicles"]["2"]["battery"]["freshness"] == "MISSING")

# 9 foreign sysid on vehicle 0's port is never used as vehicle 0's state
rc, r = state({1: lambda: packets(2), 2: lambda: packets(2)})
check("foreign sysid on port 0 -> vehicle 0 UNKNOWN, counted as foreign",
      rc == 1 and r["vehicles"]["1"]["landed_and_disarmed"] == "UNKNOWN" and any(k.startswith("2/1/") for k in r["foreign_by_sysid_comp_type"]))

# 10 raw values and receive timestamps preserved
rc, r = state({1: lambda: packets(1), 2: lambda: packets(2)})
raw = r["vehicles"]["1"]["raw"]
check("raw fields and received_utc kept for audit",
      "received_utc" in raw["HEARTBEAT"] and "base_mode" in raw["HEARTBEAT"]["fields"] and "landed_state" in raw["EXTENDED_SYS_STATE"]["fields"])

# 11 exclusive port ownership, both directions
holder = mavutil.mavlink_connection(f"udpin:127.0.0.1:{P0}")       # a pymavlink listener (SO_REUSEADDR) owns port 0
rc, r = run_probe(["state", "--manifest", MANIFEST, "--seconds", "1"], lambda: None, settle=0.1)
holder.close()
check("port already owned by a pymavlink listener -> BLOCKED_PORT_IN_USE exit 2", rc == 2 and r["verdict"] == "BLOCKED_PORT_IN_USE", f"rc={rc}")
proc = subprocess.Popen([PY, "-I", PROBE, "state", "--manifest", MANIFEST, "--seconds", "3"], stdout=subprocess.PIPE, text=True)
time.sleep(0.6)
try:
    mavutil.mavlink_connection(f"udpin:127.0.0.1:{P0}")
    second = "BOUND"
except OSError:
    second = "REFUSED"
proc.communicate(timeout=30)
check("while the probe owns the port, a pymavlink listener is refused", second == "REFUSED", second)

# 12 gate: separation and permission
far = {1: lambda: packets(1, alt=20, xy=(-316.0, -15.0)), 2: lambda: packets(2, alt=25, xy=(-316.0, -3.0))}
rc, r = run_probe(["gate", "--manifest", MANIFEST, "--seconds", "2", "--target", "0"], lambda: stream(1.4, far))
check("gate: 12 m apart, fresh, in zone -> L1 probe PASS, L2 PASS, still land_permitted false, exit 1",
      rc == 1 and r["L1_probe_side"] == "PASS" and r["L2"] == "PASS" and r["land_permitted"] is False
      and r["verdict"] == "BLOCKED_L1_SECOND_SOURCE_UNAVAILABLE", json.dumps(r["separation"]))
near = {1: lambda: packets(1, alt=20, xy=(-316.0, -15.0)), 2: lambda: packets(2, alt=25, xy=(-316.0, -11.5))}
rc, r = run_probe(["gate", "--manifest", MANIFEST, "--seconds", "2", "--target", "0"], lambda: stream(1.4, near))
check("gate: 3.5 m apart -> L2 FAIL", r["L2"] == "FAIL" and r["checks"]["separation_effective_ge_required"] is False)
nofix = {1: lambda: packets(1, alt=20, xy=(-316.0, -15.0), fix=1), 2: lambda: packets(2, alt=25, xy=(-316.0, -3.0))}
rc, r = run_probe(["gate", "--manifest", MANIFEST, "--seconds", "2", "--target", "0"], lambda: stream(1.4, nofix))
check("gate: target GPS fix < 3 -> L1 probe FAIL", r["L1_probe_side"] == "FAIL")
outside = {1: lambda: packets(1, alt=20, xy=(-200.0, -15.0)), 2: lambda: packets(2, alt=25, xy=(-316.0, -3.0))}
rc, r = run_probe(["gate", "--manifest", MANIFEST, "--seconds", "2", "--target", "0"], lambda: stream(1.4, outside))
check("gate: target over the forest (x=-200) -> L1 probe FAIL", r["L1_probe_side"] == "FAIL" and r["checks"]["target_in_open_ground_zone"] is False)
flag = os.path.join(TMP, "21_note.txt"); open(flag, "w").write("PROBE_POSITION_UNTRUSTED\n")
rc, r = run_probe(["gate", "--manifest", MANIFEST, "--seconds", "2", "--target", "0", "--untrusted-flag", flag], lambda: stream(1.4, far))
check("gate: probe marked untrusted in §7 -> L1 probe FAIL", r["L1_probe_side"] == "FAIL" and r["checks"]["probe_trusted"] is False)
only_target = {1: far[1], 2: None}
rc, r = run_probe(["gate", "--manifest", MANIFEST, "--seconds", "2", "--target", "0"], lambda: stream(1.4, only_target))
check("gate: other vehicle's position unknown -> L2 FAIL", r["L2"] == "FAIL")

moving = lambda: (send(P0, packets(1, alt=20, xy=(-316.0, -15.0), speed=4.0)), send(P1, packets(2, alt=25, xy=(-316.0, -7.0))))
rc, r = run_probe(["gate", "--manifest", MANIFEST, "--seconds", "3.5", "--target", "0"], lambda: (moving(), time.sleep(1.0), send(P1, packets(2, alt=25, xy=(-316.0, -7.0)))))
check("gate: 8 m apart but target moving 4 m/s with ~3 s old position -> drift subtracted -> L2 FAIL",
      r["L2"] == "FAIL" and r["separation"] and r["separation"]["possible_drift_m"] > 8 - 4.2, json.dumps(r["separation"]))

# 13 record (SIGTERM flush) + analyze
csv_path = os.path.join(TMP, "record.csv")
rec = subprocess.Popen([PY, "-I", PROBE, "record", "--manifest", MANIFEST, "--out", csv_path], stdout=subprocess.PIPE, text=True)
time.sleep(0.5)
t_start = time.time()
boot = {1: 50_000.0, 2: 80_000.0}


def feeder(errs):
    last = time.time()
    end = t_start + 6.0
    i = 0
    while time.time() < end:
        now = time.time()
        for sysid, port, layer in ((1, P0, 20.0), (2, P1, 25.0)):
            boot[sysid] += (now - last) * 1000 * 0.6
            send(port, packets(sysid, armed=True, landed=2, alt=layer + errs[sysid][i % len(errs[sysid])],
                               boot_ms=int(boot[sysid]), include=["GLOBAL_POSITION_INT", "SYSTEM_TIME"]))
        last = now
        i += 1
        time.sleep(0.1)


feeder({1: [0.2, -0.3, 0.1, 0.4], 2: [0.1, -1.6, 0.2, -1.6]})
os.kill(rec.pid, 15)
rec.communicate(timeout=30)
lines = open(csv_path).read().splitlines()
check("record: SIGTERM -> exit 0, end marker written, rows flushed",
      rec.returncode == 0 and lines[-1].startswith("# vehicle_probe record end") and "SIGTERM" in lines[-1] and len(lines) > 50,
      f"rows={len(lines)}")
console = os.path.join(TMP, "mission_console.txt")
fmt = lambda t: time.strftime("%H:%M:%S", time.gmtime(t))
open(console, "w").write(f"{fmt(t_start)} [INFO] (x) Launch complete: 2 vehicle(s) at their layers\n"
                         f"{fmt(t_start + 6.0)} [INFO] (x) Executing graceful swarm shutdown...\n")
t0 = os.path.join(TMP, "T0"); open(t0, "w").write(f"{int(t_start) - 120}\n")
res = subprocess.run([PY, "-I", PROBE, "analyze", "--csv", csv_path, "--console", console, "--t0", t0, "--tz", "+0000"],
                     capture_output=True, text=True)
a = json.loads(res.stdout)
check("analyze: RTF ~0.6 for both, agreement < 1 %, RTF >= 0.20",
      a["clock"].get("agreement_lt_1pct") is True and a["clock"]["airborne_rtf_ge_0_20"] is True
      and abs(a["vehicles"]["1"]["airborne_rtf"] - 0.6) < 0.05, json.dumps(a["clock"]))
check("analyze: vehicle 1 p95 0.4 m WITHIN; vehicle 2 half its samples 1.6 m off -> EXCEEDS; overall not TRUE, exit 1",
      a["vehicles"]["1"]["altitude_hold"] == "WITHIN_ASSUMPTION" and a["vehicles"]["2"]["altitude_hold"] == "EXCEEDS_ASSUMPTION"
      and a["altitude_hold_verdict"] == "EXCEEDS_ASSUMPTION" and a["verdict"] != "TRUE" and res.returncode == 1,
      f"p95 v1={a['vehicles']['1'].get('p95_abs_error_m')} v2={a['vehicles']['2'].get('p95_abs_error_m')} verdict={a['verdict']}")
open(console, "w").write(f"{fmt(t_start)} [INFO] (x) Launch complete: 2 vehicle(s)\n")
res = subprocess.run([PY, "-I", PROBE, "analyze", "--csv", csv_path, "--console", console, "--t0", t0, "--tz", "+0000"],
                     capture_output=True, text=True)
check("analyze: no foreign rows counted on clean synthetic ports", a["foreign_rows_by_port"] == {"1": 0, "2": 0}, json.dumps(a["foreign_rows_by_port"]))
check("analyze: window marker missing -> UNKNOWN, exit 1", res.returncode == 1 and json.loads(res.stdout)["verdict"] == "UNKNOWN")

failed = [n for n, ok in RESULTS if not ok]
print(f"\n{len(RESULTS) - len(failed)} passed, {len(failed)} failed")
sys.exit(1 if failed else 0)
