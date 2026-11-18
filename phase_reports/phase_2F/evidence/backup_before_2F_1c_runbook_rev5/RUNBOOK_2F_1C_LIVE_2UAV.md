# Runbook: Phase 2F-1c, first live two-UAV test (PREPARED; NOT EXECUTED)

**Status:** PLANNED. **Not ready for live use until an independent review of revision 4 is complete**, and live testing then needs separate user authorization. Nothing in this runbook has been run.

**Revision:** 4 (2026-11-12). It fixes seven safety findings from the revision 3 review. `STEP_2F_1C0_SAFETY_REPORT.md` remains the source of truth for the mission code's behaviour.
- The full change record is in `RUNBOOK_2F_1C_REVISION_NOTES.md`.
- Earlier revisions are backed up in `evidence/backup_before_2F_1c_runbook_rev4/` (revision 3), `…_rev3/` (revision 2) and `…_rev/` (revision 1).

**Fixed for this test (unchanged):**
- **Fleet:** exactly 2 UAVs:
  - `ardupilot_iris_gimbal_0`: sysid 1, layer 20 m;
  - `ardupilot_iris_gimbal_1`: sysid 2, layer 25 m.
- **Mission:** the existing short hop, `config/uavsim_2uav_short_hop.yaml`:
  - hold 10 s simulated;
  - one 40 m east leg per vehicle at its own layer;
  - dwell 20 s simulated;
  - staggered recovery.
- **Cameras: OFF.** Camera integration is reserved for 2F-1d.
- **Official environment:** official image, world and physics; official parm (sha `82fca059…`); seed 1308.
- **Companion-loss overlay: OFF.** No overlay file is copied and no parameter is changed.
- **Worker:** `pushpak-spot` (Spot NC8as_T4_v3).

**Time budget:** a 15-minute target from T0 (just before `uavsim up`) to the end of cleanup.
- The mission stops its own progression at T0+12:00 (`--deadline-epoch`; §10). The stop can be delayed by up to 240 s while a climb is in progress.
- Recovery always takes priority over the budget.

**Evidence labels:**

| Label | Meaning |
|---|---|
| VERIFIED (code/mock) | Checked by reading the code or by mocked tests (2F-1c0 suite: 764 passed, 1 xfailed). **Not live-validated** |
| VERIFIED (local) | Checked on the main VM only: syntax, loopback logic tests with synthetic MAVLink packets, a local UDP experiment. **Not against a vehicle or simulator** |
| REPORTED | From earlier live runs |
| PLANNED | Intended, not yet done |
| UNVERIFIED | Not exercised live |
| UNKNOWN | Evidence missing. UNKNOWN never counts as a pass |
| BLOCKED | No safe action can be verified from the existing implementation, so none is prescribed |

**Every 2F-1c0 safety behaviour and every tool in this runbook is UNVERIFIED live.**

## Operator responsibilities (read before starting)

One named operator is responsible for the run from §5 to §13.

1. **Never** stop Gazebo, the container, Docker or the worker while either vehicle may be armed or airborne, or while recovery is uncertain. That rules out:
   - `uavsim down`, `docker stop`, `docker restart`, `docker rm`;
   - `pkill` of gz, arducopter or mavproxy;
   - stopping or deallocating the VM.

   The only path to any of these is a cleanup gate in §13 that **permits** it.
2. **Never send SIGKILL** (`kill -9`) to the mission, the simulator or MAVProxy. Never escalate a stop beyond one SIGINT.
3. Keep one shell following `mission_console.txt` (§9). At T0+12:00, T0+12:30 and T0+16:30, follow the §10 decision table and record its outcome.
4. **Whole-run stop:** one SIGINT to the mission's Python process (§11 B).
5. Record every BLOCKED classification with `blocked "<reason>"`. This appends to `$RUN/BLOCKED`, and while that file is non-empty §13 refuses cleanup. Clearing it needs the user's decision.
6. Record every manual action, with its UTC time, using `oplog` (`$RUN/operator_log.txt`).
7. **Manual LAND is BLOCKED in revision 4** (§11, L1). Do not send any mode or flight command to a vehicle. The only permitted intervention is the single SIGINT.
8. The extra_out UDP ports have **one owner at a time** (§12). Never start a probe while the recorder or another probe is running.
9. If a situation matches a BLOCKED row in §16:
   - do not improvise;
   - keep everything running;
   - record it;
   - escalate to the user.

## 0. Preconditions (stop if any fails)

- [ ] An independent review of revision 4 is complete and its findings are resolved.
- [ ] The user has separately authorized 2F-1c live testing.
- [ ] Run the full suite at the current HEAD and working tree on the main VM. Expected: **764 passed, 1 xfailed**. Any other count means STOP.

  ```bash
  # [MAIN VM], after §1 has defined LOCAL_EV
  cd /home/azureuser/uavx-project
  git rev-parse HEAD > $LOCAL_EV/00_head.txt; git status --short | sha256sum >> $LOCAL_EV/00_head.txt
  PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q > $LOCAL_EV/00_pytest_full.txt 2>&1; echo "rc=$?" >> $LOCAL_EV/00_pytest_full.txt
  tail -2 $LOCAL_EV/00_pytest_full.txt          # must read: 764 passed, 1 xfailed ... rc=0
  sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py src/uavx/perception/camera_router.py \
    src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py scripts/run_swarm_mission.py \
    config/uavsim_2uav_short_hop.yaml > $LOCAL_EV/00_main_sha.txt
  ```
- [ ] Appendix A (the disarmed SITL validation) has been run and passed under its own separate authorization. Until it has, the items it covers stay UNVERIFIED.
- [ ] The worker is running: `ssh pushpak-spot uptime`. No Azure action without approval.

## 1. Run identity and evidence directories (one `$RUN` for the whole test)

- Main-VM blocks are marked **[MAIN VM]**.
- Worker blocks are marked **[WORKER]**. Run them in one tmux session on the worker (`tmux new -s 2f1c`).
- Start every worker block with `source ~/gpu_worker/bench/2f1c/env.sh`.

```bash
# [MAIN VM]
P=/home/azureuser/uavx-project
RUN_ID=2F1c_$(date -u +%Y%m%dT%H%M%SZ)
LOCAL_EV=$P/phase_reports/phase_2F/evidence/live/$RUN_ID
mkdir -p $LOCAL_EV
echo "$RUN_ID" > $P/phase_reports/phase_2F/evidence/live/CURRENT_RUN_ID
cat > $LOCAL_EV/env.sh <<EOF
export RUN_ID=$RUN_ID
export W=\$HOME/gpu_worker
export A=\$W/bench/2f1c/assets
export RUN=\$W/bench/2f1c/runs/$RUN_ID
export PRJ=\$W/uavx-project
export PY=\$HOME/uavx-env/bin/python
export C=meity_uav_challenge
export SC=/tmp/uavx_phase2e/official_2uav.yaml
export PARM=/tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm
el() { echo \$(( \$(date +%s) - \$(cat \$RUN/T0) )); }
oplog() { echo "\$(date -u +%FT%TZ) T0+\$(el)s \$*" | tee -a \$RUN/operator_log.txt; }
blocked() { echo "\$(date -u +%FT%TZ) T0+\$(el)s BLOCKED: \$*" | tee -a \$RUN/BLOCKED \$RUN/operator_log.txt; }
EOF
ssh pushpak-spot "mkdir -p ~/gpu_worker/bench/2f1c/assets ~/gpu_worker/bench/2f1c/runs/$RUN_ID/{run,probes,consoles}"
rsync -a $LOCAL_EV/env.sh pushpak-spot:gpu_worker/bench/2f1c/env.sh       # no delete flag
ssh pushpak-spot 'source ~/gpu_worker/bench/2f1c/env.sh && ls -d $RUN/run $RUN/probes $RUN/consoles'   # all three must exist
```

Layout:
- Worker: `$RUN/` holds:
  - `T0`, `T0_tz`, `T0_deadline.txt`, `manifest.json`;
  - `mission_console.txt`, `mission.pid` (the Python process), `mission_exit.txt`;
  - `operator_log.txt`, `BLOCKED` (only if any condition is BLOCKED);
  - subdirectories `run/`, `probes/` and `consoles/`.
- Main VM: `$LOCAL_EV` holds the preflight records and, after §14, a copy of `$RUN`.

## 2. Stage the official assets and the two runbook tools

Do **not** use `~/meity_grand_challenge/uavsim/config/gazebo-iris-gimbal.parm`. Its sha is `2ce0d349…`: it is the edited workspace copy.

```bash
# [MAIN VM]
SRC_SCENARIO=$P/phase_reports/phase_2E/evidence/live/scenarios/official_2uav.yaml     # official 1-UAV file, only fleet count 1 -> 2
SRC_PARM=$P/phase_reports/phase_2D/evidence/gazebo-iris-gimbal.official.parm
SRC_KEEPER=$P/phase_reports/phase_2E/evidence/fleet_scaling/scripts/affinity_keeper.sh
cat > $LOCAL_EV/02_assets.sha256 <<'EOF'
9ff6c3bfdcfe08da231fdf451f86da6cc522380ad680d7c4f60b8818b3bff55e  official_2uav.yaml
82fca0591f45c5b559aa1b109878b07a5ea332877d15139db90af1047e26282f  gazebo-iris-gimbal.official.parm
43bbb45ad193e9e5132639908536e4ac4ea61ca168187af0f140e83e81c08b1e  affinity_keeper.sh
EOF
mkdir -p $LOCAL_EV/assets
for f in $SRC_SCENARIO $SRC_PARM $SRC_KEEPER; do
  [ -s "$f" ] && cp -p "$f" $LOCAL_EV/assets/ || echo "STOP: missing or empty $f"
done
(cd $LOCAL_EV/assets && sha256sum -c ../02_assets.sha256)            # all three must print OK; otherwise STOP
diff <(sed 's/^  count: 2$/  count: 1/' $SRC_SCENARIO) $P/phase_reports/phase_2E/evidence/live/scenarios/official_1uav.yaml && echo "only fleet count differs"
```

**Tool 1: `vehicle_probe.py`.** It is passive and read-only, and replaces revision 3's `extra_out_probe.py` and the in-flight `cross_vehicle_clocks.py` (see the revision notes).
- It binds both extra_out ports **exclusively**: no `SO_REUSEADDR`, so a competing listener is refused instead of silently stealing datagrams.
- It never sends a byte.
- Missing, stale or out-of-range data gives UNKNOWN, never a pass.
- Status: VERIFIED (local), 27 synthetic loopback checks; UNVERIFIED against a vehicle.

```bash
# [MAIN VM]
cat > $LOCAL_EV/assets/vehicle_probe.py <<'__VEHICLE_PROBE_PY__'
#!/usr/bin/env python3
"""
UAV-X 2F-1c passive extra_out probe (runbook revision 4). UNVERIFIED against a live vehicle.

READ-ONLY. It binds the two MAVProxy extra_out UDP ports named in the manifest EXCLUSIVELY (no SO_REUSEADDR, so a
second listener on the same port is refused instead of silently stealing datagrams) and never sends a byte.

  state   --seconds S                  both vehicles: fail-closed verdicts. Exit 0 only if BOTH landed_and_disarmed TRUE
  gate    --seconds S --target 0|1     probe-side evidence for a manual LAND of one vehicle (L1 probe side, L2)
  record  --out CSV [--max-seconds S]  time series until SIGTERM/SIGINT or max; every row flushed at once
  analyze --csv CSV --console LOG --t0 FILE --tz +HHMM   airborne RTF, clock agreement, altitude-hold error

Exit codes: 0 condition met; 1 condition NOT met or UNKNOWN; 2 BLOCKED (ports in use, bad manifest, bad input).
Verdicts are the strings TRUE, FALSE or UNKNOWN. Missing, stale or out-of-range data is UNKNOWN, never a pass.
"""
import argparse
import csv
import datetime as dt
import json
import math
import os
import re
import select
import signal
import socket
import sys
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

# Thresholds, each taken from existing project code or configuration (nothing new is introduced here):
FRESH_S = 5.0          # ardupilot_async_backend.LINK_FRESH_WALL_S == guarded_rts.RtsPolicy.telemetry_stale_s (wall s)
BATTERY_FRESH_S = 30.0  # failsafe_policy.FailsafePolicy.battery_stale_wall_s
GPS_MIN_FIX = 3        # failsafe_policy.FailsafePolicy.gps_min_fix
H_SEP_M = 4.2          # fleet_safety.FleetSafetyConfig.required_horizontal_separation_m = 2*0.35 + 2*1.0 + 1.5 (ASSUMED parts)
GROUND_ALT_M = 0.5     # orchestrator/LandingScheduler airborne threshold (relative altitude > 0.5 m)
ALT_HOLD_ASSUMED_M = 1.0  # fleet_safety.FleetSafetyConfig.altitude_hold_error_m (ASSUMED; to be measured in 2F-1c)
RTF_MIN = 0.20         # Phase 2F progression rule: airborne RTF >= 0.20 before the next fleet size
RTF_AGREE = 0.01       # Phase 2F clock requirement: < 1 % difference between vehicles
ON_GROUND, LANDED_STATES = 1, {0: "UNDEFINED", 1: "ON_GROUND", 2: "IN_AIR", 3: "TAKEOFF", 4: "LANDING"}
WANTED = ("HEARTBEAT", "GLOBAL_POSITION_INT", "EXTENDED_SYS_STATE", "SYS_STATUS", "GPS_RAW_INT", "SYSTEM_TIME")
EXPECTED = (("ardupilot_iris_gimbal_0", 1), ("ardupilot_iris_gimbal_1", 2))


def utc(ts):
    return dt.datetime.fromtimestamp(ts, dt.timezone.utc).isoformat(timespec="milliseconds")


def die(code, verdict, **detail):
    print(json.dumps({"verdict": verdict, **detail}))
    sys.exit(code)


def load_manifest(path):
    try:
        m = json.load(open(path))
        vehicles = [(v["name"], int(v["sysid"]), v["endpoints"]["extra_out"]) for v in m["vehicles"]]
        o = m["world"]["origin"]
        xmin, _xmax, ymin, ymax = m["roi"]["mission_extent_enu"]
        gcs_x = m["gcs"]["pose_enu"][0]
    except Exception as exc:  # noqa: BLE001
        die(2, "BLOCKED_BAD_MANIFEST", error=repr(exc))
    if [(n, s) for n, s, _ in vehicles] != list(EXPECTED):
        die(2, "BLOCKED_UNEXPECTED_FLEET", vehicles=vehicles)
    ports = {}
    for name, sysid, ep in vehicles:
        host, port = ep.rsplit(":", 1)
        ports[sysid] = (name, host, int(port))
    if len({p for _, _, p in ports.values()}) != 2:
        die(2, "BLOCKED_PORTS_NOT_UNIQUE", ports=ports)
    zone = (float(gcs_x), float(xmin) - 10.0, float(ymin), float(ymax))   # guarded_rts.safe_zone_from_manifest
    return ports, float(o["latitude_deg"]), float(o["longitude_deg"]), zone


class Listener:
    """Both extra_out ports, bound exclusively. Keeps every message of interest with its receive time."""

    def __init__(self, ports):
        self.ports, self.socks = ports, {}
        for sysid, (_name, host, port) in ports.items():
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)      # deliberately NO SO_REUSEADDR
            try:
                s.bind((host, port))
            except OSError as exc:
                for other in self.socks.values():
                    other.close()
                die(2, "BLOCKED_PORT_IN_USE", port=port, error=exc.strerror,
                    detail="another process owns this extra_out port; stop it and confirm the port is free")
            s.setblocking(False)
            self.socks[sysid] = (s, mavlink2.MAVLink(None))
        for _s, parser in self.socks.values():
            parser.robust_parsing = True
        self.last = {sysid: {} for sysid in ports}      # sysid -> type -> (mono, wall, fields)
        self.foreign, self.other_comp = {}, {}

    def close(self):
        for s, _p in self.socks.values():
            s.close()

    def poll(self, timeout, on_msg=None):
        fds = {s.fileno(): (sysid, s, p) for sysid, (s, p) in self.socks.items()}
        ready, _, _ = select.select(list(fds), [], [], timeout)
        for fd in ready:
            port_sysid, s, parser = fds[fd]
            while True:
                try:
                    data = s.recv(65535)
                except BlockingIOError:
                    break
                mono, wall = time.monotonic(), time.time()
                try:
                    msgs = parser.parse_buffer(data) or []
                except Exception:  # noqa: BLE001  (corrupt frame: counted, never trusted)
                    msgs = []
                for msg in msgs:
                    mtype = msg.get_type()
                    src, comp = msg.get_srcSystem(), msg.get_srcComponent()
                    if src != port_sysid:
                        key = f"{src}/{comp}/{mtype}"
                        self.foreign[key] = self.foreign.get(key, 0) + 1
                    elif comp != 1:
                        key = f"{comp}/{mtype}"
                        self.other_comp[key] = self.other_comp.get(key, 0) + 1
                    elif mtype in WANTED:
                        self.last[port_sysid][mtype] = (mono, wall, msg.to_dict())
                    if on_msg is not None and mtype in WANTED:
                        on_msg(port_sysid, src, comp, mtype, mono, wall, msg)

    def listen(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.poll(min(0.5, max(0.0, end - time.monotonic())))


def observation(last, mtype, max_age, now):
    """(fields, age_s, status) with status FRESH, STALE or MISSING."""
    if mtype not in last:
        return None, None, "MISSING"
    mono, _wall, fields = last[mtype]
    age = now - mono
    return fields, round(age, 3), ("FRESH" if age <= max_age else "STALE")


def vehicle_report(listener, sysid, lat0, lon0, zone, now):
    last = listener.last[sysid]
    raw = {t: {"received_utc": utc(w), "age_s": round(now - m, 3), "fields": f} for t, (m, w, f) in last.items()}
    hb, hb_age, hb_st = observation(last, "HEARTBEAT", FRESH_S, now)
    ex, ex_age, ex_st = observation(last, "EXTENDED_SYS_STATE", FRESH_S, now)
    gp, gp_age, gp_st = observation(last, "GLOBAL_POSITION_INT", FRESH_S, now)
    gr, gr_age, gr_st = observation(last, "GPS_RAW_INT", FRESH_S, now)
    ss, ss_age, ss_st = observation(last, "SYS_STATUS", BATTERY_FRESH_S, now)

    disarmed = "UNKNOWN" if hb_st != "FRESH" else ("FALSE" if hb["base_mode"] & 128 else "TRUE")
    if ex_st != "FRESH" or ex["landed_state"] not in (1, 2, 3, 4):
        on_ground = "UNKNOWN"                      # missing, stale or UNDEFINED: never read as ON_GROUND
    else:
        on_ground = "TRUE" if ex["landed_state"] == ON_GROUND else "FALSE"
    rel_alt = None if gp_st != "FRESH" else gp["relative_alt"] / 1000.0
    low = "UNKNOWN" if rel_alt is None else ("TRUE" if rel_alt < GROUND_ALT_M else "FALSE")
    parts = (disarmed, on_ground, low)
    landed = "FALSE" if "FALSE" in parts else ("TRUE" if parts == ("TRUE",) * 3 else "UNKNOWN")

    battery = {"status": "UNKNOWN", "pct": None, "age_s": ss_age, "freshness": ss_st}
    if ss_st == "FRESH":
        value = ss["battery_remaining"]
        if value == -1:
            battery["detail"] = "battery_remaining = -1: autopilot does not know"
        elif 0 <= value <= 100:
            battery.update(status="VALID", pct=value)
        else:
            battery["detail"] = f"battery_remaining = {value}: out of range"

    position = {"freshness": gp_st, "age_s": gp_age, "gps_fix": None, "gps_freshness": gr_st, "valid": False}
    if gr_st == "FRESH":
        position["gps_fix"] = gr["fix_type"]
    if gp_st == "FRESH":
        p = math.radians(lat0)
        m_lat = 111132.92 - 559.82 * math.cos(2 * p) + 1.175 * math.cos(4 * p)
        m_lon = 111412.84 * math.cos(p) - 93.5 * math.cos(3 * p)
        x = (gp["lon"] / 1e7 - lon0) * m_lon
        y = (gp["lat"] / 1e7 - lat0) * m_lat
        position.update(enu_x=round(x, 2), enu_y=round(y, 2), rel_alt_m=round(rel_alt, 2),
                        speed_h_mps=round(math.hypot(gp["vx"], gp["vy"]) / 100.0, 2),
                        in_open_ground_zone=zone[0] <= x <= zone[1] and zone[2] <= y <= zone[3])
        position["valid"] = gr_st == "FRESH" and gr["fix_type"] >= GPS_MIN_FIX
    return {
        "sysid": sysid, "name": listener.ports[sysid][0], "port": listener.ports[sysid][2],
        "disarmed": disarmed, "on_ground_extended_sys_state": on_ground, "below_0_5_m": low,
        "landed_and_disarmed": landed,
        "ages_s": {"HEARTBEAT": hb_age, "EXTENDED_SYS_STATE": ex_age, "GLOBAL_POSITION_INT": gp_age,
                   "GPS_RAW_INT": gr_age, "SYS_STATUS": ss_age},
        "mode": (mavutil.mode_mapping_bynumber(hb["type"]) or {}).get(hb["custom_mode"], f"custom_mode {hb['custom_mode']}")
        if hb_st == "FRESH" else "UNKNOWN",
        "battery": battery, "position": position, "raw": raw,
    }


def cmd_state(args, ports, lat0, lon0, zone):
    listener = Listener(ports)
    listener.listen(args.seconds)
    now = time.monotonic()
    report = {"evaluated_utc": utc(time.time()), "listen_s": args.seconds, "fresh_max_age_s": FRESH_S,
              "vehicles": {str(s): vehicle_report(listener, s, lat0, lon0, zone, now) for s in ports},
              "foreign_by_sysid_comp_type": listener.foreign, "own_other_components": listener.other_comp}
    listener.close()
    verdicts = [v["landed_and_disarmed"] for v in report["vehicles"].values()]
    both = "TRUE" if verdicts == ["TRUE", "TRUE"] else ("FALSE" if "FALSE" in verdicts else "UNKNOWN")
    report["both_landed_and_disarmed"] = both
    report["verdict"] = both
    print(json.dumps(report, default=str))
    sys.exit(0 if both == "TRUE" else 1)


def cmd_gate(args, ports, lat0, lon0, zone):
    listener = Listener(ports)
    listener.listen(args.seconds)
    now = time.monotonic()
    target = EXPECTED[args.target][1]
    other = EXPECTED[1 - args.target][1]
    t = vehicle_report(listener, target, lat0, lon0, zone, now)
    o = vehicle_report(listener, other, lat0, lon0, zone, now)
    listener.close()
    tp, op = t["position"], o["position"]
    checks = {"probe_trusted": not (args.untrusted_flag and os.path.exists(args.untrusted_flag)),
              "target_position_fresh_with_fix": tp["valid"], "other_position_fresh_with_fix": op["valid"]}
    checks["target_in_open_ground_zone"] = bool(tp.get("in_open_ground_zone")) if tp["valid"] else False
    sep = None
    if tp["valid"] and op["valid"]:
        d = math.hypot(tp["enu_x"] - op["enu_x"], tp["enu_y"] - op["enu_y"])
        drift = tp["speed_h_mps"] * tp["age_s"] + op["speed_h_mps"] * op["age_s"]
        sep = {"distance_m": round(d, 2), "possible_drift_m": round(drift, 2), "effective_m": round(d - drift, 2),
               "required_m": H_SEP_M, "observation_skew_s": round(abs(tp["age_s"] - op["age_s"]), 3)}
        checks["separation_effective_ge_required"] = d - drift >= H_SEP_M
    else:
        checks["separation_effective_ge_required"] = False
    l1_probe = all(checks[k] for k in ("probe_trusted", "target_position_fresh_with_fix", "target_in_open_ground_zone"))
    l2 = checks["other_position_fresh_with_fix"] and checks["separation_effective_ge_required"]
    report = {
        "evaluated_utc": utc(time.time()), "target": t["name"], "other": o["name"], "checks": checks,
        "separation": sep, "L1_probe_side": "PASS" if l1_probe else "FAIL", "L2": "PASS" if l2 else "FAIL",
        "L1_mission_side": "UNAVAILABLE: the short-hop and recovery paths log no periodic vehicle position "
                           "(VERIFIED by code review, runbook rev 4 §11)",
        "land_permitted": False,
        "verdict": "BLOCKED_L1_SECOND_SOURCE_UNAVAILABLE" if (l1_probe and l2) else "NOT_PERMITTED",
        "target_state": t, "other_state": o,
    }
    print(json.dumps(report, default=str))
    sys.exit(1)


def cmd_record(args, ports, lat0, lon0, zone):
    stop = {"reason": None}

    def on_signal(signum, _frame):
        stop["reason"] = signal.Signals(signum).name
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    listener = Listener(ports)
    cols = ["wall_epoch", "wall_utc", "mono", "port_sysid", "src_sysid", "src_comp", "type", "time_boot_ms",
            "relative_alt_m", "lat_e7", "lon_e7", "vx_cms", "vy_cms", "armed", "custom_mode", "landed_state",
            "battery_remaining", "fix_type", "time_unix_usec"]
    with open(args.out, "w", newline="", buffering=1) as fh:
        w = csv.writer(fh)
        fh.write(f"# vehicle_probe record start {utc(time.time())} ports {json.dumps(ports)}\n")
        w.writerow(cols)

        def on_msg(port_sysid, src, comp, mtype, mono, wall, msg):
            d = msg.to_dict()
            w.writerow([f"{wall:.3f}", utc(wall), f"{mono:.3f}", port_sysid, src, comp, mtype,
                        d.get("time_boot_ms", ""),
                        f"{d['relative_alt'] / 1000.0:.3f}" if mtype == "GLOBAL_POSITION_INT" else "",
                        d.get("lat", "") if mtype == "GLOBAL_POSITION_INT" else "",
                        d.get("lon", "") if mtype == "GLOBAL_POSITION_INT" else "",
                        d.get("vx", ""), d.get("vy", ""),
                        int(bool(d["base_mode"] & 128)) if mtype == "HEARTBEAT" else "",
                        d.get("custom_mode", ""), d.get("landed_state", ""), d.get("battery_remaining", ""),
                        d.get("fix_type", ""), d.get("time_unix_usec", "")])
        end = time.monotonic() + args.max_seconds
        while stop["reason"] is None and time.monotonic() < end:
            listener.poll(0.5, on_msg)
        listener.close()
        fh.write(f"# vehicle_probe record end {utc(time.time())} reason {stop['reason'] or 'MAX_SECONDS'}\n")
    sys.exit(0)


def console_times(console, t0_epoch, tz):
    """First 'Launch complete' and first 'Executing graceful swarm shutdown' as epochs (HH:MM:SS in worker TZ)."""
    m = re.fullmatch(r"([+-])(\d\d)(\d\d)", tz)
    if not m:
        die(2, "BLOCKED_BAD_TZ", tz=tz)
    sign = 1 if m.group(1) == "+" else -1
    zone = dt.timezone(sign * dt.timedelta(hours=int(m.group(2)), minutes=int(m.group(3))))
    day = dt.datetime.fromtimestamp(t0_epoch, zone).date()
    found = {}
    for line in open(console, errors="replace"):
        hit = re.match(r"(\d\d):(\d\d):(\d\d) ", line)
        if not hit:
            continue
        for key, pattern in (("launch_complete", "Launch complete:"), ("recovery_entry", "Executing graceful swarm shutdown")):
            if key not in found and pattern in line:
                t = dt.datetime.combine(day, dt.time(*map(int, hit.groups())), zone).timestamp()
                while t < t0_epoch - 60:           # past midnight after T0
                    t += 86400
                found[key] = t
    return found


def cmd_analyze(args):
    try:
        t0 = float(open(args.t0).read().strip())
        layers = {int(k): float(v) for k, v in (x.split("=") for x in args.layers.split(","))}
        rows = [r for r in csv.DictReader(line for line in open(args.csv) if not line.startswith("#"))]
    except Exception as exc:  # noqa: BLE001
        die(2, "BLOCKED_BAD_INPUT", error=repr(exc))
    times = console_times(args.console, t0, args.tz)
    out = {"window_source": "console 'Launch complete:' .. 'Executing graceful swarm shutdown' (HOLD+LEG+DWELL "
                            "combined; per-phase boundaries are not logged), each end moved 1 s inward for the "
                            "1 s log resolution", "window": None, "vehicles": {}, "clock": None}
    if set(times) != {"launch_complete", "recovery_entry"}:
        out["verdict"] = "UNKNOWN"
        out["reason"] = f"window markers missing: {sorted(set(['launch_complete', 'recovery_entry']) - set(times))}"
        print(json.dumps(out))
        sys.exit(1)
    start, end = times["launch_complete"] + 1.0, times["recovery_entry"] - 1.0
    out["window"] = {"start_utc": utc(start), "end_utc": utc(end), "seconds": round(end - start, 1)}
    rtf = {}
    verdicts = []
    for sysid, layer in layers.items():
        own = [r for r in rows if int(r["port_sysid"]) == sysid and int(r["src_sysid"]) == sysid
               and int(r["src_comp"]) == 1 and start <= float(r["wall_epoch"]) <= end]
        pos = [r for r in own if r["type"] == "GLOBAL_POSITION_INT"]
        err = sorted(abs(float(r["relative_alt_m"]) - layer) for r in pos)
        v = {"layer_m": layer, "samples": len(err)}
        if err:
            p95 = err[math.ceil(0.95 * len(err)) - 1]                  # nearest-rank 95th percentile
            gaps = [float(b["wall_epoch"]) - float(a["wall_epoch"]) for a, b in zip(pos, pos[1:])]
            v.update(p95_abs_error_m=round(p95, 3), max_abs_error_m=round(err[-1], 3),
                     largest_sample_gap_s=round(max(gaps), 3) if gaps else None,
                     altitude_hold=("WITHIN_ASSUMPTION" if p95 <= ALT_HOLD_ASSUMED_M else "EXCEEDS_ASSUMPTION"))
        else:
            v["altitude_hold"] = "UNKNOWN"
        clock = [r for r in own if r["type"] == "SYSTEM_TIME"] or pos
        if len(clock) >= 2:
            d_sim = (float(clock[-1]["time_boot_ms"]) - float(clock[0]["time_boot_ms"])) / 1000.0
            d_wall = float(clock[-1]["mono"]) - float(clock[0]["mono"])
            rtf[sysid] = d_sim / d_wall if d_wall > 0 else None
        v["airborne_rtf"] = round(rtf[sysid], 4) if rtf.get(sysid) else None
        out["vehicles"][str(sysid)] = v
        verdicts.append(v["altitude_hold"])
    if len(rtf) == 2 and all(rtf.values()):
        a, b = rtf.values()
        diff = abs(a - b) / ((a + b) / 2)
        out["clock"] = {"rtf_relative_difference": round(diff, 5), "agreement_lt_1pct": diff < RTF_AGREE,
                        "airborne_rtf_min": round(min(a, b), 4), "airborne_rtf_ge_0_20": min(a, b) >= RTF_MIN}
    else:
        out["clock"] = {"status": "UNKNOWN", "reason": "fewer than 2 clock samples for a vehicle"}
    out["foreign_rows_by_port"] = {str(s): sum(1 for r in rows if int(r["port_sysid"]) == s and int(r["src_sysid"]) != s)
                                   for s in layers}
    alt = ("UNKNOWN" if "UNKNOWN" in verdicts else
           "EXCEEDS_ASSUMPTION" if "EXCEEDS_ASSUMPTION" in verdicts else "WITHIN_ASSUMPTION")
    out["altitude_hold_verdict"] = alt
    ok = (alt == "WITHIN_ASSUMPTION" and out["clock"].get("agreement_lt_1pct") is True
          and out["clock"].get("airborne_rtf_ge_0_20") is True)
    out["verdict"] = "TRUE" if ok else "FALSE_OR_UNKNOWN"
    print(json.dumps(out))
    sys.exit(0 if ok else 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("state", "gate", "record"):
        p = sub.add_parser(name)
        p.add_argument("--manifest", required=True)
    sub.choices["state"].add_argument("--seconds", type=float, default=10.0)
    sub.choices["gate"].add_argument("--seconds", type=float, default=5.0)
    sub.choices["gate"].add_argument("--target", type=int, choices=(0, 1), required=True)
    sub.choices["gate"].add_argument("--untrusted-flag", default=None)
    sub.choices["record"].add_argument("--out", required=True)
    sub.choices["record"].add_argument("--max-seconds", type=float, default=3600.0)
    an = sub.add_parser("analyze")
    an.add_argument("--csv", required=True)
    an.add_argument("--console", required=True)
    an.add_argument("--t0", required=True)
    an.add_argument("--tz", required=True, help="worker UTC offset at T0, e.g. +0000 (from `date +%%z`)")
    an.add_argument("--layers", default="1=20,2=25")
    args = ap.parse_args()
    if args.cmd == "analyze":
        cmd_analyze(args)
    ports, lat0, lon0, zone = load_manifest(args.manifest)
    {"state": cmd_state, "gate": cmd_gate, "record": cmd_record}[args.cmd](args, ports, lat0, lon0, zone)


if __name__ == "__main__":
    main()
__VEHICLE_PROBE_PY__
```

**Tool 2: `cleanup_gate.sh`.** It is fail-closed and read-only: exit 0 only when every condition of the chosen cleanup path is positively confirmed (§13). Status: VERIFIED (local), 26 fake-run logic checks; UNVERIFIED live.

```bash
# [MAIN VM]
cat > $LOCAL_EV/assets/cleanup_gate.sh <<'__CLEANUP_GATE_SH__'
#!/usr/bin/env bash
# UAV-X 2F-1c cleanup gate (runbook revision 4). FAIL-CLOSED and READ-ONLY: it changes nothing.
# Exit 0 ONLY when every condition of the chosen path is positively confirmed; anything missing, contradictory,
# stale or UNKNOWN exits 1. §13 runs cleanup commands only inside `if bash $A/cleanup_gate.sh <path>; then ... fi`.
# usage: cleanup_gate.sh normal|never-armed        (RUN, A, PY, PRJ come from env.sh)
set -u
GATE_PATH=${1:-}
LOG=${RUN:-/nonexistent}/13_cleanup_gate.txt
refuse() { echo "CLEANUP_REFUSED [$GATE_PATH]: $*" | tee -a "$LOG" >&2; exit 1; }
ok() { echo "ok [$GATE_PATH]: $*" | tee -a "$LOG"; }

[ -n "${RUN:-}" ] && [ -d "$RUN" ] || { echo "CLEANUP_REFUSED: RUN is not set or not a directory" >&2; exit 1; }
[ -n "${A:-}" ] && [ -n "${PY:-}" ] && [ -n "${PRJ:-}" ] || refuse "A, PY or PRJ not set (source env.sh)"
echo "== cleanup gate $(date -u +%FT%TZ) path=$GATE_PATH" >> "$LOG"
case "$GATE_PATH" in normal|never-armed) ;; *) refuse "unknown path (use normal or never-armed)";; esac

# --- common to both paths ------------------------------------------------------------------------------------
[ ! -s "$RUN/BLOCKED" ] || refuse "unresolved safety condition(s) recorded in \$RUN/BLOCKED"
ok "no unresolved safety condition in \$RUN/BLOCKED"
if pgrep -f -- "--log-dir $RUN/run" > /dev/null; then refuse "mission process still running"; fi
ok "no mission process for this run"
if [ -s "$RUN/probes/recorder.pid" ] && kill -0 "$(cat "$RUN/probes/recorder.pid")" 2> /dev/null; then
  refuse "telemetry recorder still running (it owns the extra_out ports); stop it first (§12)"
fi
ok "telemetry recorder not running"
[ -s "$RUN/manifest.json" ] || refuse "no manifest: the vehicles cannot be checked independently"

# --- path-specific evidence --------------------------------------------------------------------------------
CONSOLE=$RUN/mission_console.txt
if [ "$GATE_PATH" = normal ]; then
  [ -s "$RUN/mission_exit.txt" ] || refuse "no mission_exit.txt: exit status unknown"
  grep -Eq '^exit=0 ' "$RUN/mission_exit.txt" || refuse "mission exit is not 0: $(head -1 "$RUN/mission_exit.txt")"
  ok "mission exit 0"
  [ -s "$CONSOLE" ] || refuse "no mission console"
  ! grep -q "RECOVERY NOT CONFIRMED" "$CONSOLE" || refuse "console reports RECOVERY NOT CONFIRMED"
  grep -q "Recovery confirmed: every vehicle landed and disarmed." "$CONSOLE" || refuse "no 'Recovery confirmed' line"
  ok "console: recovery confirmed, no unconfirmed line"
  SUMMARY=$(sed -n 's/.*Summary JSON Log: *//p' "$CONSOLE" | tail -1)
  [ -n "$SUMMARY" ] || refuse "no 'Summary JSON Log:' line"
  case "$SUMMARY" in /*) ;; *) SUMMARY=$PRJ/$SUMMARY;; esac
  "$PY" -I - "$SUMMARY" <<'EOF' || refuse "summary JSON does not confirm recovery (see message above)"
import json, sys
try:
    s = json.load(open(sys.argv[1]))
    tl = s["fleet_diagnostics"]["safety_timeline"]
except Exception as exc:
    sys.exit(f"summary unreadable or without safety_timeline: {exc!r}")
problems = []
if tl.get("recovery_status") != "CONFIRMED_LANDED_DISARMED":
    problems.append(f"recovery_status={tl.get('recovery_status')!r}")
if tl.get("airborne_after_recovery") != []:
    problems.append(f"airborne_after_recovery={tl.get('airborne_after_recovery')!r}")
if tl.get("recovery_completed_epoch_s") is None:
    problems.append("recovery_completed_epoch_s missing")
if s.get("termination_reason") == "RECOVERY_UNCONFIRMED":
    problems.append("termination_reason=RECOVERY_UNCONFIRMED")
if problems:
    sys.exit("summary: " + "; ".join(problems))
print("summary: recovery_status CONFIRMED_LANDED_DISARMED, nobody airborne, termination", s.get("termination_reason"))
EOF
  ok "summary JSON confirms recovery"
else   # never-armed
  if grep -Eqi 'manual|send-keys' "$RUN/operator_log.txt" 2> /dev/null; then
    refuse "operator log records a manual vehicle action: not a never-armed run"
  fi
  if [ -e "$RUN/mission.pid" ] || [ -e "$CONSOLE" ]; then
    [ -s "$RUN/mission_exit.txt" ] || refuse "mission was started but has no mission_exit.txt"
    [ -s "$CONSOLE" ] || refuse "mission was started but its console is empty: no positive evidence"
    ! grep -q "Speed limit configured" "$CONSOLE" || refuse "a takeoff sequence was entered (Speed limit configured)"
    ! grep -q "takeoff refused" "$CONSOLE" || refuse "a takeoff sequence was entered (takeoff refused): use the normal path"
    grep -Eq "Initialization failed|Fleet preflight FAILED; nothing takes off|Takeoff refused: the fleet connection check has not passed|Mission stopped before takeoff|no further launch wave is started" "$CONSOLE" \
      || refuse "no recognised pre-takeoff stop line: no positive evidence that takeoff was never commanded"
    ok "console: takeoff never entered, pre-takeoff stop line present"
  else
    ok "mission never started (no mission.pid, no console)"
  fi
fi

# --- both paths: independent, fresh confirmation of BOTH vehicles -------------------------------------------
"$PY" -I "$A/vehicle_probe.py" state --manifest "$RUN/manifest.json" --seconds 10 > "$RUN/probes/50_state_gate_$GATE_PATH.json"
rc=$?
[ $rc -eq 0 ] || refuse "independent probe did not confirm both vehicles landed and disarmed (exit $rc; verdict $(sed -n 's/.*"verdict": "\([A-Z_]*\)".*/\1/p' "$RUN/probes/50_state_gate_$GATE_PATH.json" | tail -1))"
"$PY" -I -c 'import json,sys; r=json.load(open(sys.argv[1])); sys.exit(0 if r.get("verdict")=="TRUE" and all(v["landed_and_disarmed"]=="TRUE" for v in r["vehicles"].values()) and len(r["vehicles"])==2 else 1)' \
  "$RUN/probes/50_state_gate_$GATE_PATH.json" || refuse "probe report is not TRUE for both vehicles"
ok "independent probe: both vehicles landed and disarmed, telemetry fresh"
echo "CLEANUP_PERMITTED [$GATE_PATH] $(date -u +%FT%TZ)" | tee -a "$LOG"
exit 0
__CLEANUP_GATE_SH__
```

Check the tools, then stage everything:

```bash
# [MAIN VM]
~/uavx-env/bin/python -I -m py_compile $LOCAL_EV/assets/vehicle_probe.py && bash -n $LOCAL_EV/assets/cleanup_gate.sh && echo "tools: syntax OK"
sha256sum $LOCAL_EV/assets/vehicle_probe.py $LOCAL_EV/assets/cleanup_gate.sh    # must equal the shas in the revision notes (rev 4)
rsync -a $LOCAL_EV/assets/ pushpak-spot:gpu_worker/bench/2f1c/assets/             # no delete flag
ssh pushpak-spot 'source ~/gpu_worker/bench/2f1c/env.sh && cd $A && sha256sum official_2uav.yaml gazebo-iris-gimbal.official.parm affinity_keeper.sh vehicle_probe.py cleanup_gate.sh' \
  | tee $LOCAL_EV/02_worker_assets.txt                                              # must equal the main-VM shas
```

## 3. Source synchronisation (NON-destructive)

**Do not use `02_sync_source.sh`**: its `--delete-excluded` deletes worker build, runs and evidence. `meity_grand_challenge` is not re-synced.

```bash
# [MAIN VM]
cd $P
SYNC="rsync -a --itemize-changes --exclude __pycache__/ --exclude '*.pyc'"
for d in src scripts config; do eval $SYNC --dry-run $d/ pushpak-spot:gpu_worker/uavx-project/$d/; done | tee $LOCAL_EV/03_sync_dryrun.txt
grep -c '^\*deleting' $LOCAL_EV/03_sync_dryrun.txt      # must print 0 (no delete flag is used)
for d in src scripts config; do eval $SYNC $d/ pushpak-spot:gpu_worker/uavx-project/$d/; done | tee $LOCAL_EV/03_sync.txt
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py \
  scripts/run_swarm_mission.py config/uavsim_2uav_short_hop.yaml' > $LOCAL_EV/03_worker_sha.txt
diff $LOCAL_EV/00_main_sha.txt $LOCAL_EV/03_worker_sha.txt && echo "worker source == main VM source"   # otherwise STOP
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && ~/uavx-env/bin/python scripts/run_swarm_mission.py --help | grep -c -- --deadline-epoch'   # must print 1 or more (2 on the main VM)
```

## 4. Container start and health

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
bash $W/bench/scripts/04_start_gpu_container.sh 2>&1 | tee $RUN/04_container_start.txt   # rm -f + run --init --network host --gpus all; waits for postCreate
docker ps --format "{{.Names}} {{.Status}}" | tee -a $RUN/04_container_start.txt
nvidia-smi --query-gpu=name,memory.used --format=csv | tee -a $RUN/04_container_start.txt
docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"'                       # must print 0
```

Proceed only after `=== [postCreate] Setup complete ===` and with zero simulator processes.

## 5. Bring-up with 2 vehicles (T0 starts here)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
for f in $A/official_2uav.yaml $A/gazebo-iris-gimbal.official.parm; do [ -s "$f" ] || echo "STOP: missing $f"; done
docker exec $C mkdir -p /tmp/uavx_phase2e
docker cp $A/official_2uav.yaml $C:$SC
docker cp $A/gazebo-iris-gimbal.official.parm $C:$PARM
docker exec $C sha256sum $SC $PARM | tee $RUN/00_parm_sha.txt
#   must show 9ff6c3bf… for the scenario and 82fca059… for the parm; otherwise STOP (nothing has started yet)
docker exec $C grep -n "count:\|official.parm" $SC | tee -a $RUN/00_parm_sha.txt   # fleet count: 2; parm path = $PARM
date +%s > $RUN/T0; date +%z > $RUN/T0_tz
echo "deadline_epoch=$(( $(cat $RUN/T0) + 720 ))  tz=$(cat $RUN/T0_tz)" | tee $RUN/T0_deadline.txt
timeout 420 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; \
  ./bin/uavsim up $SC --team pushpak_2f1c --seed 1308 2>&1" > $RUN/01_up.txt; echo "up rc=$? at $(el)s" | tee -a $RUN/01_up.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json $RUN/manifest.json && ls -l $RUN/manifest.json
```

- `T0_tz` is the worker's UTC offset. The mission console prints `HH:MM:SS` in that zone; `vehicle_probe.py analyze` needs it.
- If `up` fails, or if any later step before the mission STOPs, go to §13, **NEVER-ARMED path**. That path still requires a manifest and a TRUE probe result, so if the manifest is missing, cleanup is refused and the case is BLOCKED.

## 6. CPU affinity (Gazebo main thread on CPU 2)

The keeper runs on the **worker host**. It pins the thread with TID equal to the `gz sim` PID (main thread: SimulationRunner plus DART physics, REPORTED, D1) to CPU 2, and all other container threads to CPUs 3–7.

```bash
# [WORKER], after "up rc=0"
source ~/gpu_worker/bench/2f1c/env.sh
GZN=$(pgrep -fc '^gz sim'); GZ=$(pgrep -f '^gz sim' | head -1); echo "gz_count=$GZN gz_pid=$GZ" | tee $RUN/probes/11_gz_pid.txt
#   STOP unless gz_count=1
nohup bash $A/affinity_keeper.sh $RUN/probes/11_affinity.log 2 3-7 5 > /dev/null 2>&1 & echo $! > $RUN/probes/keeper.pid
sleep 12
GZ=$(pgrep -f '^gz sim' | head -1)
{ echo "== gz main thread (TID == PID $GZ)"; taskset -cp $GZ                 # expect: current affinity list: 2
  ps -L -o tid=,psr=,comm= -p $GZ | awk -v g=$GZ '$1==g {print "main thread tid="$1" running on cpu "$2}'   # expect cpu 2
  echo "== other gz threads (expect 3-7 only)"
  for t in $(ps -L -o tid= -p $GZ); do [ "$t" = "$GZ" ] || taskset -cp $t; done | awk -F': ' '{print $2}' | sort | uniq -c
  echo "== arducopter (expect 3-7)"; for p in $(pgrep -x arducopter); do taskset -cp $p; done
  echo "== keeper log"; tail -3 $RUN/probes/11_affinity.log; } | tee $RUN/probes/11_affinity_verify.txt
```

Pass condition: main thread list `2` with `psr` 2; all other Gazebo threads and every arducopter process `3-7`; the keeper log names the same TID. Otherwise STOP and go to §13, NEVER-ARMED path.

## 7. Identity and pre-takeoff probe (nothing is armed yet)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
$PY -I - $RUN/manifest.json <<'EOF' | tee $RUN/probes/20_manifest_identity.txt
import json, sys; m = json.load(open(sys.argv[1]))
v = [(x["name"], x["sysid"], x["endpoints"]["mavlink"], x["endpoints"]["extra_out"]) for x in m["vehicles"]]
print(v)
assert [x[0] for x in v] == ["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"], "names"
assert [x[1] for x in v] == [1, 2], "sysids"
assert len({x[2] for x in v}) == 2 and len({x[3] for x in v}) == 2, "endpoints not unique"
print("IDENTITY OK")
EOF
taskset -c 0,1 $PY -I $A/vehicle_probe.py state --manifest $RUN/manifest.json --seconds 15 > $RUN/probes/21_state_pretakeoff.json; echo "probe exit $?"
$PY -I - $RUN/probes/21_state_pretakeoff.json <<'EOF' | tee $RUN/probes/21_pretakeoff_summary.txt
import json, math, sys
r = json.load(open(sys.argv[1])); pads = {"1": (-356.0, -15.0), "2": (-356.0, -9.0)}
for s, v in r["vehicles"].items():
    p = v["position"]
    near = p.get("valid") and math.hypot(p["enu_x"] - pads[s][0], p["enu_y"] - pads[s][1]) <= 2.0
    print(s, v["name"], "landed_and_disarmed", v["landed_and_disarmed"], "| battery", v["battery"]["status"], v["battery"]["pct"],
          "| position valid", p.get("valid"), "within 2 m of pad", bool(near), "| ages", v["ages_s"])
print("foreign", r["foreign_by_sysid_comp_type"], "| verdict", r["verdict"])
EOF
```

Expected (REPORTED from the F2 manifest):

| Vehicle | sysid | mavlink | extra_out | Pad (ENU) |
|---|---|---|---|---|
| `ardupilot_iris_gimbal_0` | 1 | `udp:127.0.0.1:14650` | `127.0.0.1:14750` | (−356, −15) |
| `ardupilot_iris_gimbal_1` | 2 | `udp:127.0.0.1:14660` | `127.0.0.1:14751` | (−356, −9) |

**Pass conditions (all required; otherwise STOP before the mission, then §13 NEVER-ARMED path):**
1. Probe exit 0 and `verdict` TRUE: both vehicles `landed_and_disarmed` TRUE, from **fresh** HEARTBEAT, EXTENDED_SYS_STATE and GLOBAL_POSITION_INT.
   - If EXTENDED_SYS_STATE is never received, the result is UNKNOWN and the run must stop here. The §13 cleanup gates need it too, so a flight without it could never be cleaned up.
2. `foreign_by_sysid_comp_type` is `{}`: no other sysid on either vehicle's port.
3. Each position is valid (fresh, GPS fix ≥ 3) and within 2 m of its own pad.
   - If not: `echo PROBE_POSITION_UNTRUSTED > $RUN/probes/21_note.txt`.
   - The flight may still go ahead. The probe-side half of L1 will then fail anyway (§11).
4. Battery: record `status` and `pct`.
   - `UNKNOWN` (including `battery_remaining = -1`) means the probe cannot see battery, and §11 G can only escalate. Record it with `oplog`.
   - The mission's own preflight (at least 60%) uses the mission's telemetry and is unaffected.

## 8. Preflight (automatic in the mission; fails closed)

`takeoff_fleet` runs the fleet connection check and `fleet_preflight` (VERIFIED code/mock). Any failure means no takeoff command and no guidance. It checks:
- sysids;
- unique identities;
- pads at least 2.7 m apart;
- layers 20 m and 25 m, below the 40 m geofence and the backend ceiling;
- pads inside the geofence;
- battery at least 60%;
- neither vehicle armed;
- each recovery destination is that vehicle's own pad.

The camera check does not apply. A deadline already passed, or a SIGINT before takeoff, gives `WALL_CLOCK_DEADLINE` or `OPERATOR_SIGINT` with no takeoff command.

## 9. Mission start and the telemetry recorder

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $PRJ
DEADLINE=$(( $(cat $RUN/T0) + 720 ))                         # T0 + 720 s, T0 taken before `uavsim up` (§5)
( PYTHONDONTWRITEBYTECODE=1 taskset -c 0,1 $PY -u scripts/run_swarm_mission.py \
    --config config/uavsim_2uav_short_hop.yaml --sim-mode sitl --flight-backend ardupilot \
    --uavsim-manifest $RUN/manifest.json --duration 600 --smoke-test --log-dir $RUN/run \
    --deadline-epoch $DEADLINE > $RUN/mission_console.txt 2>&1
  echo "exit=$? at $(date -u +%FT%TZ)" > $RUN/mission_exit.txt ) &
sleep 3
pgrep -f -- "--log-dir $RUN/run" | tee $RUN/mission.pid          # must print exactly ONE pid
ps -o pid=,comm=,args= -p $(cat $RUN/mission.pid) | cut -c1-160      # comm python…; args include --deadline-epoch
taskset -cp $(cat $RUN/mission.pid)                               # expect 0,1
oplog "mission started, pid $(cat $RUN/mission.pid), deadline_epoch $DEADLINE"
```

If `mission.pid` does not hold exactly one PID: STOP before takeoff. Send one SIGINT to each listed PID, wait for `mission_exit.txt`, then go to §13.

**Start the recorder right after.** It becomes the **only** owner of both extra_out ports until §12 stops it.

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $RUN/probes
ss -Hlun 'sport = :14750 or sport = :14751'                       # must print nothing (the §7 probe has exited)
nohup taskset -c 0,1 $PY -I $A/vehicle_probe.py record --manifest $RUN/manifest.json --out $RUN/probes/30_record.csv \
  > 30_record_console.txt 2>&1 & echo $! > recorder.pid
sleep 2; ps -o pid=,comm=,args= -p $(cat recorder.pid) | cut -c1-120; head -2 30_record.csv   # python; header line present
GZ=$(pgrep -f '^gz sim' | head -1)
nohup mpstat -P ALL 5 > 31_mpstat.txt 2>&1 & echo $! >> probes.pids
nohup pidstat -t -u -p $GZ 5 > 32_pidstat_gz_threads.txt 2>&1 & echo $! >> probes.pids
nohup nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used --format=csv -l 2 > 33_gpu.csv 2>&1 & echo $! >> probes.pids
nohup bash -c 'while true; do echo "$(date +%s) $(free -m | awk "/Mem:/{print \$3, \$7}")"; sleep 5; done' > 34_mem.txt 2>&1 & echo $! >> probes.pids
oplog "recorder started, pid $(cat recorder.pid)"
```

Follow the console in a second pane:

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
tail -F $RUN/mission_console.txt | grep --line-buffered -E "Fleet preflight|Speed limit configured|Launch complete|NOT released|STOP REQUESTED|Mission stopped|no further launch wave|SAFETY |FAILSAFE|Short hop rejected|isolated|Executing graceful swarm shutdown|return_to_launch ->|RTS |return-to-spawn finished|Staggered recovery finished|Recovery confirmed|RECOVERY NOT CONFIRMED|Exit 3|deadline reached during|received \(#"
```

What the code does. Every row is VERIFIED (code/mock) and UNVERIFIED live:

| Phase | Behaviour | Wall bound | Safety monitoring |
|---|---|---|---|
| Connect, preflight | Sysid-strict connect, then fleet preflight | Connect timeouts | Gate: failure means no takeoff |
| **Launch (climb)** | One wave. Each vehicle enters `takeoff()`, which logs `Speed limit configured` before arming, then climbs vertically over its own pad to 20 m or 25 m | `climb_timeout_wall_s` **240 s** | **The safety supervisor does NOT monitor the climb.** Only the climb timeout and per-vehicle land-and-isolate apply. A deadline or SIGINT during the climb acts only when the climb command returns: **up to 240 s later** |
| Release | Horizontal movement only when both are at their layer ±1.5 m | 240 s | Stop requests checked every 0.5 s |
| Check, hold, leg, dwell | Static leg check, then hold 10 s simulated; one 40 m east leg per vehicle at its own layer (end points (−316, −15) and (−316, −9), inside the open-ground zone); dwell 20 s simulated. **These phase changes are not logged** | 300 s, 240 s, 300 s | Hop safety loop every 0.5 s: geofence, battery (20% return, 10% critical), FailsafeSupervisor. Stop requests checked continuously |
| Recovery (`shutdown()`) | Logs `Executing graceful swarm shutdown...`; both hold. `LandingScheduler` releases vehicle 0 first (`[…_0] return_to_launch -> explicit return-to-spawn …`): guarded return to its own pad, then descent. The next vehicle is released only after landed and disarmed. Ends with `Staggered recovery finished: {…}` | 900 s per vehicle | Hop safety loop continues. A deadline or signal is recorded only, and never stops recovery |
| Confirmation | Every vehicle, isolated ones included, disarmed and below 0.5 m (mission telemetry) | 120 s | `Recovery confirmed…`, or `RECOVERY NOT CONFIRMED` with exit code 3 |

Safety-event effects during the hop (VERIFIED code/mock):

| Event | Effect |
|---|---|
| Geofence, battery return or critical (with a position), supervisor return request | That vehicle's guidance stops. Fleet progression stops (`SAFETY_RECOVERY_REQUIRED`), then staggered recovery |
| Link lost, GPS | That vehicle is suspended. **The other vehicle continues** |
| Critical battery without a position | The existing `forced_land()` on that vehicle only, as an emergency: zone protected, never re-commanded |
| Operator or mode takeover | That vehicle is isolated. The other continues |

The expected end is `SHORT_HOP_COMPLETE`, exit code 0, and `recovery_status: CONFIRMED_LANDED_DISARMED`.

The summary JSON path is printed on the console line `Summary JSON Log:`. Its `fleet_diagnostics.safety_timeline` holds `deadline_activated`, `stop`, `signals`, `safety_events`, `recovery_started_epoch_s`, `recovery_completed_epoch_s`, `recovery_status`, `airborne_after_recovery` and `termination_before_recovery`.

## 10. Deadline, stop and recovery: seven separate states

Each state needs its own evidence. **A `STOP REQUESTED` line alone is not evidence that recovery has started.** All log lines below are VERIFIED (code) as emitted at INFO level or above, which the console shows.

| # | State | Evidence (console, unless noted) | Not sufficient on its own |
|---|---|---|---|
| S1 | Deadline activated | `=== STOP REQUESTED: WALL_CLOCK_DEADLINE in phase <phase>`. If already in recovery: `Wall-clock deadline reached during RECOVERY` (recorded only). Later also in `safety_timeline.deadline_activated` | The clock passing T0+12:00: during a climb, activation waits up to 240 s |
| S2 | Stop requested (any reason) | `=== STOP REQUESTED: <reason> in phase <phase>`, or before takeoff `Mission stopped before takeoff (<reason>)` | — |
| S3 | Recovery actually started | `Executing graceful swarm shutdown...` **followed by** the first per-vehicle recovery command: `[<vehicle>] return_to_launch -> explicit return-to-spawn`, or, for a vehicle without a confirmed position, `Failsafe LAND at` or `FORCED DESCENT`. If no vehicle was airborne, there is no recovery command and S6 follows directly | `Executing graceful swarm shutdown...` alone: the scheduler may still be waiting |
| S4 | Recovery progressing | New `[<vehicle>] RTS <phase>: …` lines (target, arrived, land) for the vehicle being recovered, then `return-to-spawn finished: <outcome>`, then the next vehicle's `return_to_launch ->` | Silence. The code bounds each vehicle's recovery at 900 s wall |
| S5 | Recovery completed | `Staggered recovery finished: {…}`, with each vehicle's scheduler state | — |
| S6 | Recovery confirmation | `Recovery confirmed: every vehicle landed and disarmed.`, or `RECOVERY NOT CONFIRMED: [...]` (at most 120 s after S5) | S5 without S6 |
| S7 | Mission exited | `$RUN/mission_exit.txt` exists (`exit=<code>`) **and** `pgrep -f -- "--log-dir $RUN/run"` prints nothing | The process disappearing without `mission_exit.txt`: treat as a crash |

State-check command (reprint whenever needed):

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
grep -nE "Speed limit configured|Launch complete|STOP REQUESTED|Mission stopped before takeoff|no further launch wave|deadline reached during|Executing graceful swarm shutdown|return_to_launch ->|Failsafe LAND at|FORCED DESCENT|return-to-spawn finished|Staggered recovery finished|Recovery confirmed|RECOVERY NOT CONFIRMED" $RUN/mission_console.txt | tail -20
cat $RUN/mission_exit.txt 2>/dev/null || echo "no exit file"; pgrep -f -- "--log-dir $RUN/run" || echo "no mission process"
```

**Decision table.** At each time, record the result with `oplog`. "Climb in progress" means `Speed limit configured` is present but neither `Launch complete` nor `NOT released` is.

| Time | Observed | Classification and action |
|---|---|---|
| T0+12:00 | S7 already | Run ended. Go to §12 |
| T0+12:00 | S3 already | Recovery under way. Watch S4–S7 |
| T0+12:00 | S1 or S2 present | Expected. Within a few seconds S3 must follow. Re-check at T0+12:30 |
| T0+12:00 | No S1 and climb in progress | `DEADLINE_PENDING_CLIMB`: expected, up to 240 s. Re-check at T0+12:30 and T0+16:30 |
| T0+12:00 | No S1 and no climb in progress | Re-check at T0+12:30 (the deadline is checked at least every 0.5 s) |
| T0+12:30 | S3, S6 or S7 | Continue to §12 when S7 arrives |
| T0+12:30 | S1 or S2 present but **no S3** and no climb in progress | **BLOCKED**: `blocked "stop requested but recovery not started"`. Do not send SIGINT (it would be ignored as already owned). Do not kill anything. Keep everything running and escalate |
| T0+12:30 | No S1, no S2, no climb in progress | The automatic deadline has not acted. Send **one** SIGINT (§11 B) and `oplog` it. Re-check at T0+13:00: S2 (`OPERATOR_SIGINT`) and then S3 must appear. If S2 is still missing: **BLOCKED**, mission unresponsive |
| T0+12:30 | Climb in progress | Still `DEADLINE_PENDING_CLIMB`. Wait for T0+16:30 |
| T0+16:30 | S3 not reached and S7 not reached | **BLOCKED**: `blocked "recovery not started by T0+16:30"`. Do not send further signals and never SIGKILL. Keep everything running, record, escalate |
| Any time after S3 | No S4 line for the current vehicle for more than 900 s wall, with no S5 | **BLOCKED**: the mission's own 900 s per-vehicle bound should have fired. Record, keep running, escalate |
| Any time | Mission process gone and no `mission_exit.txt` | **BLOCKED**: crash. §11 D |
| S7 with `exit=3` | — | §11 E |

Recovery may run past 15 minutes. Record that as `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY`: a benchmark miss, not a safety failure.

## 11. Stops, emergencies and operator intervention

**Principles:**
- Never broadcast a command.
- Never stop Gazebo, Docker or the worker while either vehicle may be airborne or recovery is uncertain.
- Never SIGKILL.
- No new failsafe behaviour. The companion-loss failsafe stays OFF.

### LAND conditions and why manual LAND is BLOCKED in revision 4

A manual `mode LAND` for one vehicle would need ALL of the conditions below. The age and separation rules use only existing code values (Appendix B).

| # | Condition | How it is checked | Revision 4 status |
|---|---|---|---|
| L1 | The target's current position is confirmed inside the open-ground zone (x −365…−260, y −250…250) by **two current, consistent sources**: the mission's position and the independent probe | Probe side: `vehicle_probe.py gate` gives `L1_probe_side` PASS: probe trusted (§7), GLOBAL_POSITION_INT at most 5 s old, GPS fix at least 3 and at most 5 s old, inside the zone. Mission side: the same position, at most 5 s old, within 2 m | **BLOCKED.** The short-hop and recovery code paths emit **no periodic vehicle position** (VERIFIED by code: the periodic snapshot is only in the search-mission loop; guarded-return lines are event-only). The mission-side source does not exist, so L1 cannot be met |
| L2 | The other vehicle's position is current, and the effective separation from the target is at least 4.2 m. That also clears the descent column | The gate: both positions at most 5 s old with fix; effective separation = distance − (target speed × age + other speed × age); required ≥ 4.2 m (`required_horizontal_separation_m`). Observation skew is reported | Computable by the probe (VERIFIED local); UNVERIFIED live |
| L3 | The mission is not currently landing this vehicle successfully | §10 S4 lines for this vehicle | Operator judgement from the log |
| L4 | The command goes to that vehicle's own MAVProxy console, through tmux `send-keys` | Pane capture shows the expected master port and sysid | **UNVERIFIED** delivery path. Its validation is Appendix A |

**Result: manual LAND is BLOCKED for every case in revision 4.**
- The gate prints `land_permitted: false` with verdict `BLOCKED_L1_SECOND_SOURCE_UNAVAILABLE`, even when the probe-side checks pass.
- Lifting this needs a separate user decision on one of these options. Each would need its own review:
  - (a) an approved code step that logs per-vehicle positions periodically in the hop and recovery paths;
  - (b) a validated near-real-time tlog reader as the second source;
  - (c) explicitly accepting the probe as a single source, after Appendix A validates it.

  This revision implements none of them.

How the gate is run (read-only; the recorder must be stopped first, §12 port handover):

```bash
# [WORKER] probe-side evidence only. It never permits a LAND in revision 4.
source ~/gpu_worker/bench/2f1c/env.sh
taskset -c 0,1 $PY -I $A/vehicle_probe.py gate --manifest $RUN/manifest.json --seconds 5 --target 0 \
  --untrusted-flag $RUN/probes/21_note.txt | tee -a $RUN/probes/40_gate.jsonl
```

### Cases

**A. One vehicle misbehaving, mission alive.**
- The existing per-vehicle handling acts: climb land-and-isolate, link or GPS suspension, geofence or battery recovery.
- Operator: watch §10. If the vehicle endangers the other: one SIGINT (B). Manual LAND is BLOCKED.

**B. Whole-run stop: Ctrl-C (SIGINT).**

```bash
kill -INT $(cat $RUN/mission.pid); oplog "SIGINT sent"
```

- Send it **once**. This is equivalent to Ctrl-C in a foreground terminal.
- Effect (VERIFIED code/mock; UNVERIFIED live): S2 `OPERATOR_SIGINT`, progression ends, and the staggered recovery runs in the same event loop.
- During a climb it acts only when the climb returns (up to 240 s).
- Repeats or SIGTERM are recorded as ignored. **Never SIGKILL.**
- Track S3–S7 (§10).

**C. Both vehicles need to land, mission alive and recovering.**
- Let the staggered recovery work: vehicle 0 first, then vehicle 1.
- If S4 stalls beyond the 900 s bound: BLOCKED.

**D. Mission process dead or unresponsive while a vehicle may be airborne.**
- No companion commands the vehicles, and no companion-loss failsafe acts (it is OFF). ArduPilot keeps the last GUIDED target: REPORTED, not tested here.
- Manual LAND: BLOCKED (L1).
- Mission restart: BLOCKED (untested).
- Action: `blocked "mission dead/unresponsive with vehicles possibly airborne"`. Stop the recorder (§12 handover), run `vehicle_probe.py state` every few minutes to record the vehicles' state, keep everything running, and escalate.

**E. Exit code 3 (`RECOVERY_UNCONFIRMED`).**
- After recovery, at least one vehicle was still armed or above 0.5 m (`airborne_after_recovery`). `recovery_status` is BLOCKED, and the original outcome is in `termination_before_recovery`.
- Action:
  - `blocked "exit 3: <vehicles>"`;
  - **no §13**;
  - stop the recorder (§12) and record `vehicle_probe.py state`;
  - keep everything running and escalate.
- Manual LAND: BLOCKED.

**F. Link loss.**
- During the hop, the link-lost vehicle is suspended and the other continues.
- At recovery its guarded return will probably end `TELEMETRY_LOST`: the zone is locked, giving `RECOVERY_UNCONFIRMED` and exit code 3 (case E). UNVERIFIED: the mocks cannot show it.
- If MAVProxy itself lost the vehicle, the probe shows its HEARTBEAT as missing or stale, so its state is UNKNOWN.
- Manual LAND: BLOCKED.

**G. Low battery while waiting in the landing queue.**
- The `LandingScheduler` order is fixed (vehicle 0 first); a waiting vehicle is not moved forward.
- Critical battery with a position gets no automatic action while waiting. Without a position, the existing forced landing applies.
- Probe battery handling:

  | Reading | Meaning |
  |---|---|
  | 0–100 and at most 30 s old | VALID |
  | −1 | UNKNOWN: the autopilot does not know |
  | Missing, stale or out of range | UNKNOWN |

  UNKNOWN is **never** a critical reading and never a fine reading.
- Action: if a waiting vehicle shows a VALID reading at or below 10% and the hop's own logic has not acted: `blocked "queued vehicle battery <pct>%"` and escalate. Manual LAND: BLOCKED.

**Any airborne vehicle that needs an intervention:** BLOCKED in revision 4. Record it, keep everything running, escalate.

## 12. Monitoring, port handover and the landed-and-disarmed check

### UDP port ownership (one owner at a time)

- Both extra_out ports (14750 and 14751) are owned exclusively by **one** process at a time:
  - the §7 probe;
  - then the recorder, from mission start;
  - then any `state` or `gate` probe.
- `vehicle_probe.py` binds without `SO_REUSEADDR`, so a second owner is refused with `BLOCKED_PORT_IN_USE` and exit code 2.
- Revision 3's pymavlink-based probes used `SO_REUSEADDR`. A local experiment showed that a second listener then binds silently and receives every datagram while the first receives none (VERIFIED local; revision notes).

### Stopping the recorder (required before any `state` or `gate` probe)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
R=$(cat $RUN/probes/recorder.pid); kill -TERM $R
for i in $(seq 1 30); do kill -0 $R 2>/dev/null || break; sleep 1; done
if kill -0 $R 2>/dev/null; then
  blocked "recorder pid $R did not exit after SIGTERM; probes cannot take the ports"     # never SIGKILL; escalate
elif ! tail -1 $RUN/probes/30_record.csv | grep -q "^# vehicle_probe record end .* reason SIGTERM"; then
  blocked "recorder exited without its end marker; recording integrity unknown"
elif [ -n "$(ss -Hlun 'sport = :14750 or sport = :14751')" ] || ! ss -Hlun > /dev/null; then
  blocked "extra_out ports still bound (or ss unavailable) after the recorder exited"
else
  oplog "recorder stopped cleanly; ports 14750/14751 free"
fi
```

- An elapsed duration is **not** evidence that a process has exited. Exit is confirmed by `kill -0`, by the end marker and by `ss`.
- If the recorder has to be stopped in flight (§11), recording resumes afterwards with `--out $RUN/probes/30_record_2.csv`, once the state or gate probe has exited and `ss` shows the ports free.

### After the run

Once S7 has been reached, stop the recorder as above. Then:

```bash
# [WORKER] landed-and-disarmed evidence (fail-closed; recorded, used again by the §13 gate)
source ~/gpu_worker/bench/2f1c/env.sh
taskset -c 0,1 $PY -I $A/vehicle_probe.py state --manifest $RUN/manifest.json --seconds 10 > $RUN/probes/50_state.json; echo "state exit $?"
for i in 0 1; do echo "== v$i"; docker exec $C tmux capture-pane -p -S -20 -t uavsim-rescue:ardupilot_iris_gimbal_$i; done > $RUN/consoles/50_panes_after_landing.txt
# acceptance analysis (window: Launch complete .. Executing graceful swarm shutdown)
$PY -I $A/vehicle_probe.py analyze --csv $RUN/probes/30_record.csv --console $RUN/mission_console.txt \
  --t0 $RUN/T0 --tz $(cat $RUN/T0_tz) --layers 1=20,2=25 | tee $RUN/probes/60_analysis.json
```

**Command isolation (§15)** needs all three of:
1. `fleet_diagnostics.vehicles.<id>.mavlink_isolation` from the summary JSON: `foreign_messages_dropped` 0 or explained, `connect_error` null, no `SYSID_MISMATCH` anywhere.
2. `60_analysis.json` `foreign_rows_by_port` both 0 (the recorder saw no foreign sysid on either vehicle's port).
3. **Tlog evidence:** locate the tlogs (`docker exec $C find / -xdev -name '*.tlog' -newer $SC 2>/dev/null`; the location is UNVERIFIED). Extract `mavlogdump.py --types COMMAND_LONG,SET_POSITION_TARGET_GLOBAL_INT,SET_POSITION_TARGET_LOCAL_NED` and show that every command's `target_system` equals the vehicle's own sysid.
   - If the tlogs cannot be found, or do not contain the mission's commands, command isolation is **UNKNOWN**, not passed.

## 13. Cleanup: two fail-closed paths

The gate script only reads. The cleanup commands exist **only inside** the `if` block, so they run only when the gate exits 0. Paste each block whole. Never run its inner commands separately.

| Path | Use when | The gate requires (all of them; anything missing, contradictory, stale or UNKNOWN refuses) |
|---|---|---|
| **NORMAL COMPLETION** | The mission ran | `$RUN/BLOCKED` empty; no mission process; recorder stopped; manifest present; `mission_exit.txt` = `exit=0`; console has `Recovery confirmed…` and no `RECOVERY NOT CONFIRMED`; summary `recovery_status` = `CONFIRMED_LANDED_DISARMED`, `airborne_after_recovery` = `[]`, termination ≠ `RECOVERY_UNCONFIRMED`; a fresh independent `vehicle_probe.py state` with **both** vehicles `landed_and_disarmed` TRUE (fresh HEARTBEAT, EXTENDED_SYS_STATE ON_GROUND, altitude below 0.5 m) |
| **NEVER-ARMED** | `up` failed after a manifest existed, or a STOP before or at preflight | `$RUN/BLOCKED` empty; no mission process; recorder stopped; manifest present; no manual action in `operator_log.txt`; **positive no-takeoff evidence**: either the mission never started (no `mission.pid`, no console), or it exited with **no** `Speed limit configured` and **no** `takeoff refused` line (every `takeoff()` call logs one of these before arming; VERIFIED code) **and** a recognised pre-takeoff stop line; fresh independent probe: both vehicles `landed_and_disarmed` TRUE |

```bash
# [WORKER] NORMAL COMPLETION (paste as one block)
source ~/gpu_worker/bench/2f1c/env.sh
if bash $A/cleanup_gate.sh normal; then
  oplog "cleanup gate PERMITTED (normal)"
  kill $(cat $RUN/probes/keeper.pid) $(cat $RUN/probes/probes.pids) 2>/dev/null
  docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -60 -t uavsim-rescue:$w; done' > $RUN/consoles/21_consoles_tail.txt 2>&1
  timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/07_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/07_down.txt
  docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' | tee -a $RUN/07_down.txt     # expect 0
  echo "cleanup done at T0+$(el)s" | tee $RUN/13_cleanup_done.txt
else
  oplog "CLEANUP REFUSED (normal): see \$RUN/13_cleanup_gate.txt. Gazebo, Docker and the worker stay running."
fi
```

```bash
# [WORKER] NEVER-ARMED (paste as one block)
source ~/gpu_worker/bench/2f1c/env.sh
if bash $A/cleanup_gate.sh never-armed; then
  oplog "cleanup gate PERMITTED (never-armed)"
  kill $(cat $RUN/probes/keeper.pid) $(cat $RUN/probes/probes.pids) 2>/dev/null
  timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/07_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/07_down.txt
  docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' | tee -a $RUN/07_down.txt     # expect 0
  echo "cleanup done at T0+$(el)s" | tee $RUN/13_cleanup_done.txt
else
  oplog "CLEANUP REFUSED (never-armed): see \$RUN/13_cleanup_gate.txt. Gazebo, Docker and the worker stay running."
fi
```

- A refusal is not an error to work around. Record the reason, keep everything running, and escalate if it cannot be resolved by evidence (for example, by waiting for S7).
- **Never** bypass the gate.
- If simulator processes remain after a **permitted** `uavsim down`: `docker exec $C bash -c 'pkill -TERM -f "[g]z sim|[a]rducopter|[m]avproxy"'`, inside the benchmark container only, bracketed patterns, never `-9`.
- Leave the container idle. Deallocating the worker needs the user's approval.

## 14. Evidence copy-back (no `--delete`)

```bash
# [MAIN VM]
RUN_ID=$(cat $P/phase_reports/phase_2F/evidence/live/CURRENT_RUN_ID); LOCAL_EV=$P/phase_reports/phase_2F/evidence/live/$RUN_ID
rsync -a --exclude '*.tlog*' pushpak-spot:gpu_worker/bench/2f1c/runs/$RUN_ID/ $LOCAL_EV/worker/
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py \
  scripts/run_swarm_mission.py config/uavsim_2uav_short_hop.yaml' | diff $LOCAL_EV/00_main_sha.txt - && echo "worker source unchanged"
```

Copy the tlogs separately.

Evidence set:
- **Records:** `00_*`, `01_up.txt`, `07_down.txt`, `manifest.json`, `T0*`, `13_cleanup_gate.txt`, `13_cleanup_done.txt`.
- **Mission:** `mission_console.txt`, `mission_exit.txt`, `mission.pid`, `operator_log.txt`, `BLOCKED` (if any), the summary JSON and the run dir.
- **Probes:** `11_*`, `20_*`, `21_*`, `30_record*.csv`, `31`–`34`, `40_gate.jsonl` (if any), `50_*`, `60_analysis.json`.
- **Consoles and tlogs.**

## 15. Acceptance criteria

A **successful nominal 2-UAV run** and **permission to scale to 4 UAVs** are separate results.

### 15.1 Nominal 2-UAV mission (2F-1c pass)

All of these are required:
- both vehicles connect with their own sysids and pass preflight;
- they climb to separate layers (20 m and 25 m);
- they fly the hop, independently commanded;
- they return one at a time and land at their own pads;
- exit code 0, `SHORT_HOP_COMPLETE` and `recovery_status: CONFIRMED_LANDED_DISARMED`;
- the §13 NORMAL gate is PERMITTED (this includes the independent fresh landed-and-disarmed probe);
- §6 affinity verified;
- `safety_timeline` complete (any deadline, stop, signal or safety event with its phase and epoch; recovery start and completion epochs).

Results that count as a fail, reported with evidence:
- exit code 3;
- `RECOVERY_UNCONFIRMED`;
- any BLOCKED record;
- a cleanup refusal that evidence does not resolve.

A pass shows only that the nominal path worked live **once**. The failsafe paths (deadline, SIGINT, battery, link loss, geofence, recovery timeout) stay mocked-only unless they actually occur and are recorded.

### 15.2 Evidence required before any fleet expansion (2 → 4)

Each item must be measured. **UNKNOWN fails.**

| Check | Rule | Source |
|---|---|---|
| Altitude-hold error | For **each** vehicle independently: the 95th-percentile \|relative altitude − layer\| (nearest rank) over the window from `Launch complete` to `Executing graceful swarm shutdown`, i.e. HOLD + LEG + DWELL combined, each end moved 1 s inward for the 1 s log resolution. Must be ≤ 1.0 m, the `altitude_hold_error_m` the 5 m spacing assumes. If larger: do **not** approve the 5 m spacing for expansion. A separate HOLD/LEG/DWELL breakdown is **UNKNOWN**: the phase changes are not logged (VERIFIED code). Combined is the only defensible window | `60_analysis.json` `vehicles.<id>.p95_abs_error_m`, `altitude_hold_verdict` |
| Airborne RTF | ≥ **0.20** for each vehicle (the Phase 2F progression rule) | `60_analysis.json` `clock.airborne_rtf_ge_0_20` |
| Clock agreement | RTF difference between the vehicles **< 1%** | `clock.agreement_lt_1pct` |
| Command isolation | Own sysid per vehicle, no foreign commands, no identity faults, **tlog evidence inspected** (§12) | Summary, `60_analysis.json`, tlogs. Without tlogs: UNKNOWN, which fails |
| Nominal run | §15.1 passed | — |

A 2F-1c pass with any 15.2 item UNKNOWN or failing **does not** permit 4 UAVs. Scaling also needs its own approval.

Recorded separately:
- time budget: `WITHIN_15_MIN` or `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY`;
- deadline: `NOT_REACHED` or `ACTIVATED_IN_<phase>`;
- every safety event, signal and BLOCKED record.

## 16. BLOCKED and UNKNOWN conditions

| Item | Status |
|---|---|
| Every 2F-1c0 safety behaviour (deadline, hop safety loop, SIGINT recovery, recovery confirmation, exit code 3) | VERIFIED (code/mock); **UNVERIFIED live** |
| `vehicle_probe.py` and `cleanup_gate.sh` | VERIFIED (local) logic; **UNVERIFIED** against a vehicle (Appendix A) |
| **Manual LAND (any vehicle, any case)** | **BLOCKED:** L1 has no mission-side position source (VERIFIED code). Needs a user decision on options (a), (b) or (c) in §11 |
| Manual command delivery via tmux `send-keys` to MAVProxy | **UNVERIFIED.** Validation is defined in Appendix A, which needs separate authorization |
| Deadline or SIGINT during the climb | Delayed until the climb returns (≤ 240 s). Mid-climb cancellation: **BLOCKED** |
| Safety supervisor during the climb | **Not monitored.** Climb timeout and per-vehicle land-and-isolate only |
| Stop requested but no recovery start; no recovery start by T0+16:30; recovery silent beyond 900 s; mission crash | **BLOCKED** (§10). No SIGKILL. Escalate |
| Exit code 3 / `RECOVERY_UNCONFIRMED` | **BLOCKED:** no cleanup. Escalate |
| Link-lost vehicle at recovery | Expected exit code 3. **BLOCKED** |
| Low battery in the landing queue | No reordering. A VALID reading of 10% or less means **BLOCKED** and escalate. A battery reading of −1, missing or stale is UNKNOWN |
| EXTENDED_SYS_STATE availability on extra_out | **UNKNOWN** until §7 or Appendix A. If absent, the run stops at §7, because cleanup could never be permitted |
| Per-phase (HOLD/LEG/DWELL) altitude statistics | **UNKNOWN:** not logged. Combined window used |
| Tlog location and content (command isolation) | **UNKNOWN** until located. Without it, isolation is UNKNOWN |
| Cleanup after a failed `up` with no manifest | **BLOCKED:** the gate cannot check the vehicles. User decision |
| Process killed with SIGKILL, process crash, worker eviction | No companion recovery possible. The overlay stays OFF. **BLOCKED** |
| Freshness and drift thresholds for manual decisions (Appendix B) | Taken from existing code; their adequacy for **manual** decisions **needs approval** |
| Two camera streams; camera → detection → GCS | Not part of 2F-1c (cameras off); planned for 2F-1d |

## Appendix A. Future disarmed SITL validation (needs its own authorization; NOT part of 2F-1c; not run)

**Purpose:** move the UNVERIFIED tool and command-delivery items to VERIFIED, with **both vehicles disarmed on the ground** for the whole test. This means `uavsim up` with the official 2-UAV scenario and parm, **no mission process**, and no arming or takeoff command.

1. **Ports:** `ss -Hlun 'sport = :14750 or sport = :14751'` is empty. Start `vehicle_probe.py record`; a second `vehicle_probe.py state` must exit 2 with `BLOCKED_PORT_IN_USE`. Stop the recorder with SIGTERM; it must exit with its end marker, and `ss` must show both ports free.
2. **Streams:** `state` for 15 s shows, per vehicle and fresh:
   - HEARTBEAT;
   - **EXTENDED_SYS_STATE** with landed_state ON_GROUND;
   - GLOBAL_POSITION_INT;
   - GPS_RAW_INT fix ≥ 3;
   - SYS_STATUS (record whether `battery_remaining` is VALID or −1).

   Measure each message's receive interval from a 60 s `record` CSV, so the freshness values in Appendix B can be compared with the real rates.
3. **Positions:** each probe position is within 2 m of its pad; foreign map `{}`.
4. **Command delivery (the only commands in this test, to disarmed vehicles):**
   1. Capture each console pane and confirm window `uavsim-rescue:ardupilot_iris_gimbal_0` shows master `tcp:127.0.0.1:5760` and sysid 1, and `_1` shows 5770 and sysid 2.
   2. Run `record`.
   3. `docker exec $C tmux send-keys -t uavsim-rescue:ardupilot_iris_gimbal_0 'mode LAND' Enter`.
   4. Within 10 s, the recorder CSV must show sysid 1 HEARTBEAT `custom_mode` 9 (LAND), while sysid 2 keeps its previous `custom_mode` and both stay disarmed.
   5. Restore vehicle 0's previous mode the same way, then repeat for vehicle 1.
   6. Any mode change on the wrong vehicle, or any arming, is a FAIL: stop and record.
5. **Cleanup gate:** with the vehicles disarmed, `cleanup_gate.sh never-armed` (mission never started) must PERMIT. Writing a line into `$RUN/BLOCKED` must make it REFUSE.
6. **Tlogs:** locate the MAVProxy tlogs, confirm they grow during the test, and check whether they contain the commands sent from the console in step 4. This decides whether tlogs can serve as command-isolation evidence (§12) and as option (b) in §11.
7. Analyse the evidence and write a short report. Only then can the items above be re-labelled VERIFIED (live, disarmed).

## Appendix B. Thresholds and their provenance (nothing new is invented)

| Value | Used for | Source | Status |
|---|---|---|---|
| 5.0 s wall | Maximum age of HEARTBEAT, EXTENDED_SYS_STATE, GLOBAL_POSITION_INT and GPS_RAW_INT for a fresh observation | `LINK_FRESH_WALL_S` (`ardupilot_async_backend.py`) = `RtsPolicy.telemetry_stale_s` (`guarded_rts.py`): what the code itself treats as a current position | VERIFIED (code). Adequacy for **manual** decisions **needs approval**. Real stream rates are UNKNOWN until Appendix A |
| 30 s wall | Maximum age of SYS_STATUS (battery) | `FailsafePolicy.battery_stale_wall_s` | VERIFIED (code) |
| fix ≥ 3 | Position validity | `FailsafePolicy.gps_min_fix` | VERIFIED (code) |
| 4.2 m | Required effective horizontal separation (L2) | `required_horizontal_separation_m` = 2 × 0.35 footprint + 2 × 1.0 position error + 1.5 margin | Value VERIFIED (code); its components are ASSUMED |
| speed × age | Drift subtracted from the measured separation | GLOBAL_POSITION_INT `vx`, `vy` and the observation age | Kinematic, no new constant |
| 0.5 m | On-ground altitude | Shutdown confirmation / LandingScheduler airborne threshold | VERIFIED (code) |
| 1.0 m | Altitude-hold P95 limit for the 5 m spacing | `FleetSafetyConfig.altitude_hold_error_m` | ASSUMED value, to be measured here |
| 0.20 | Airborne RTF for the next fleet size | Phase 2F progression rule | Project rule |
| 1% | RTF agreement between vehicles | Phase 2F clock requirement | Project rule |
| 2 m | Pad check (§7); mission/probe position agreement (L1) | `RtsPolicy.pad_tolerance_m` | VERIFIED (code) |
| 120 s, 900 s, 240 s | Confirmation wait; per-vehicle recovery bound; climb bound | `ShortHop.recovery_confirm_wall_s`, `recovery_timeout_wall_s`, `climb_timeout_wall_s` | VERIFIED (code) |
| 30 s | Wait for the recorder to exit after SIGTERM | Procedural only: the recorder polls every 0.5 s. Not a safety threshold | PLANNED |
