#!/usr/bin/env python3
"""
UAV-X 2F-1c passive extra_out probe (runbook revision 9). UNVERIFIED against a live vehicle.

READ-ONLY. It binds the two MAVProxy extra_out UDP ports named in the manifest EXCLUSIVELY (no SO_REUSEADDR, so a
second listener on the same port is refused instead of silently stealing datagrams) and never sends a byte.

  state   --seconds S                  both vehicles: fail-closed verdicts. Exit 0 only if BOTH landed_and_disarmed TRUE
  gate    --seconds S --target 0|1     probe-side evidence for a manual LAND of one vehicle (L1 probe side, L2)
  record  --out CSV [--max-seconds S]  time series until SIGTERM/SIGINT or max; every row flushed at once
                                       (rev 8: COMMAND_ACK rows carry ack_command/ack_result in two trailing columns)
  route   --csv CSV --target 1|2 --since EPOCH [--window S] [--command 512|511]   offline verdict from a CSV:
          512 = Appendix A routing (REQUEST_MESSAGE); 511 = rev 9 telemetry request (SET_MESSAGE_INTERVAL 245)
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
WANTED = ("HEARTBEAT", "GLOBAL_POSITION_INT", "EXTENDED_SYS_STATE", "SYS_STATUS", "GPS_RAW_INT", "SYSTEM_TIME",
          "COMMAND_ACK")   # rev 8: COMMAND_ACK only for the Appendix A routing check; never used for a verdict
REQUEST_MESSAGE_CMD = 512    # MAV_CMD_REQUEST_MESSAGE (pymavlink ardupilotmega dialect)
SET_MESSAGE_INTERVAL_CMD = 511   # rev 9: MAV_CMD_SET_MESSAGE_INTERVAL (used only for EXTENDED_SYS_STATE, id 245)
EXTRA_OUT_RE = re.compile(r"(127\.0\.0\.1):([0-9]{1,5})")
EXPECTED = (("ardupilot_iris_gimbal_0", 1), ("ardupilot_iris_gimbal_1", 2))


def utc(ts):
    return dt.datetime.fromtimestamp(ts, dt.timezone.utc).isoformat(timespec="milliseconds")


def die(code, verdict, **detail):
    print(json.dumps({"verdict": verdict, **detail}))
    sys.exit(code)


def parse_extra_out(value, name):
    """
    rev 8. The official UAVSim manifest gives endpoints.extra_out as a LIST of "host:port" strings (observed live
    2026-11-19: ["127.0.0.1:14750"]); older manifests gave one string. Exactly ONE loopback endpoint is accepted.
    An empty list, several entries (never silently pick one), a non-string entry, another host, a malformed
    address or a port outside 1024..65535 raises ValueError. Returns (host, port).
    """
    if isinstance(value, str):
        items = [value]
    elif isinstance(value, list) and all(isinstance(x, str) for x in value):
        items = value
    else:
        raise ValueError(f"{name}: extra_out must be a string or a list of strings, got {type(value).__name__}")
    if len(items) != 1:
        raise ValueError(f"{name}: extra_out has {len(items)} entries; exactly one is required (none is chosen)")
    hit = EXTRA_OUT_RE.fullmatch(items[0])
    if hit is None:
        raise ValueError(f"{name}: extra_out {items[0]!r} is not 127.0.0.1:<port>")
    port = int(hit.group(2))
    if not 1024 <= port <= 65535:
        raise ValueError(f"{name}: extra_out port {port} outside 1024..65535")
    return hit.group(1), port


def load_manifest(path):
    try:
        m = json.load(open(path))
        vehicles = [(v["name"], int(v["sysid"]), v["endpoints"]) for v in m["vehicles"]]
        o = m["world"]["origin"]
        xmin, _xmax, ymin, ymax = m["roi"]["mission_extent_enu"]
        gcs_x = m["gcs"]["pose_enu"][0]
    except Exception as exc:  # noqa: BLE001
        die(2, "BLOCKED_BAD_MANIFEST", error=repr(exc))
    if not 1 <= len(vehicles) <= len(EXPECTED) or [(n, s) for n, s, _ in vehicles] != list(EXPECTED[:len(vehicles)]):
        # 2F-1s: a fleet of ONE (gimbal_0 / sysid 1) or TWO (+ gimbal_1 / sysid 2); anything else is refused
        die(2, "BLOCKED_UNEXPECTED_FLEET", vehicles=[(n, s) for n, s, _ in vehicles])
    ports = {}
    for name, sysid, eps in vehicles:
        if "sysid" in eps and eps["sysid"] != sysid:           # rev 8: endpoint block must belong to this vehicle
            die(2, "BLOCKED_ENDPOINT_SYSID_MISMATCH", vehicle=name, sysid=sysid, endpoint_sysid=eps["sysid"])
        try:
            host, port = parse_extra_out(eps.get("extra_out"), name)
        except ValueError as exc:
            die(2, "BLOCKED_BAD_EXTRA_OUT", error=str(exc))
        ports[sysid] = (name, host, port)
    if len({p for _, _, p in ports.values()}) != len(ports):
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
    both = "TRUE" if verdicts and verdicts == ["TRUE"] * len(verdicts) else ("FALSE" if "FALSE" in verdicts else "UNKNOWN")
    report["both_landed_and_disarmed"] = both
    report["verdict"] = both
    print(json.dumps(report, default=str))
    sys.exit(0 if both == "TRUE" else 1)


def cmd_gate(args, ports, lat0, lon0, zone):
    listener = Listener(ports)
    listener.listen(args.seconds)
    now = time.monotonic()
    if len(ports) != 2:                                       # 2F-1s: the manual-LAND gate needs two vehicles
        die(2, "BLOCKED_GATE_NEEDS_TWO_VEHICLES", vehicles=len(ports))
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
            "battery_remaining", "fix_type", "time_unix_usec", "ack_command", "ack_result"]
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
                        d.get("fix_type", ""), d.get("time_unix_usec", ""),
                        d.get("command", "") if mtype == "COMMAND_ACK" else "",
                        d.get("result", "") if mtype == "COMMAND_ACK" else ""])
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


def cmd_route(args):
    """
    rev 8, offline. Appendix A command-routing verdict from a recorder CSV. PASS only if, in [since, since+window]:
    the TARGET sysid (own port, component 1) sent COMMAND_ACK for MAV_CMD_REQUEST_MESSAGE with result 0; the OTHER
    sysid sent none; both vehicles had a HEARTBEAT within 5 s before `since` and at least one in the window; every
    such HEARTBEAT is disarmed; and each vehicle's custom_mode never differs from its value before `since`.
    """
    try:
        rows = [r for r in csv.DictReader(line for line in open(args.csv) if not line.startswith("#"))]
    except Exception as exc:  # noqa: BLE001
        die(2, "BLOCKED_BAD_INPUT", error=repr(exc))
    t0, t1 = args.since, args.since + args.window
    target, other = args.target, 3 - args.target
    fleet = range(1, args.fleet + 1)                          # 2F-1s: sysids that must be present (1, or 1 and 2)
    if target not in fleet:
        die(2, "BLOCKED_TARGET_NOT_IN_FLEET", target=target, fleet=args.fleet)

    def own(s):
        return [r for r in rows if r.get("port_sysid") == str(s) and r.get("src_sysid") == str(s)
                and r.get("src_comp") == "1"]

    def acks(s):
        return [r for r in own(s) if r["type"] == "COMMAND_ACK" and r.get("ack_command") == str(args.command)
                and t0 <= float(r["wall_epoch"]) <= t1]
    checks = {"csv_has_ack_columns": bool(rows) and "ack_command" in rows[0] and "ack_result" in rows[0]}
    checks["target_ack_accepted"] = checks["csv_has_ack_columns"] and any(r["ack_result"] == "0" for r in acks(target))
    checks["other_vehicle_no_ack"] = checks["csv_has_ack_columns"] and not acks(other)   # absent vehicle: none
    for s in fleet:
        hb = [r for r in own(s) if r["type"] == "HEARTBEAT"]
        before = [r for r in hb if t0 - 5.0 <= float(r["wall_epoch"]) < t0]
        during = [r for r in hb if t0 <= float(r["wall_epoch"]) <= t1]
        ref = before[-1]["custom_mode"] if before else None
        checks[f"sysid{s}_heartbeat_before_and_during"] = bool(before) and bool(during)
        checks[f"sysid{s}_disarmed_throughout"] = bool(before) and bool(during) and all(
            r["armed"] == "0" for r in before[-1:] + during)
        checks[f"sysid{s}_mode_unchanged"] = ref is not None and bool(during) and all(
            r["custom_mode"] == ref for r in during)
    if args.command == SET_MESSAGE_INTERVAL_CMD:      # rev 9: the requested stream must now arrive from the TARGET
        ess = [r for r in own(target) if r["type"] == "EXTENDED_SYS_STATE" and t0 <= float(r["wall_epoch"]) <= t1
               and r.get("landed_state") in ("1", "2", "3", "4")]
        checks["target_extended_sys_state_seen"] = len(ess) >= 2
    out = {"target_sysid": target, "command": args.command, "since_utc": utc(t0), "window_s": args.window, "checks": checks,
           "target_acks": len(acks(target)) if checks["csv_has_ack_columns"] else None,
           "other_acks": len(acks(other)) if checks["csv_has_ack_columns"] else None,
           "verdict": "PASS" if all(checks.values()) else "FAIL"}
    print(json.dumps(out))
    sys.exit(0 if out["verdict"] == "PASS" else 1)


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
    ro = sub.add_parser("route")
    ro.add_argument("--csv", required=True)
    ro.add_argument("--target", type=int, choices=(1, 2), required=True, help="target sysid")
    ro.add_argument("--since", type=float, required=True, help="epoch of the ATTEMPT record")
    ro.add_argument("--window", type=float, default=15.0)
    ro.add_argument("--fleet", type=int, choices=(1, 2), default=2, help="number of vehicles in the run (2F-1s)")
    ro.add_argument("--command", type=int, choices=(512, 511), default=512,
                    help="512: Appendix A routing check; 511: EXTENDED_SYS_STATE telemetry request check (rev 9)")
    args = ap.parse_args()
    if args.cmd == "analyze":
        cmd_analyze(args)
    if args.cmd == "route":
        cmd_route(args)
    ports, lat0, lon0, zone = load_manifest(args.manifest)
    {"state": cmd_state, "gate": cmd_gate, "record": cmd_record}[args.cmd](args, ports, lat0, lon0, zone)


if __name__ == "__main__":
    main()
