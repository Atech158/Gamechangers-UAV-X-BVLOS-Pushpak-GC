#!/usr/bin/env python3
"""Accel-cal all 10 SITL vehicles from the official manifest, then wait for GPS fix_type=6."""
from __future__ import annotations
import json, os, sys, time
from datetime import datetime, timezone
from pathlib import Path
from pymavlink import mavutil

MANIFEST = Path("/tmp/uavsim/rescue/manifest.json")
OUT = Path(os.environ.get("CAL_OUTPUT", "/output/cal_gps.json"))
HB_TIMEOUT = 90.0
ACK_TIMEOUT = 15.0
CAL_BUDGET = 90.0
GPS_WALL_S = 240.0
SOURCE_SYS, SOURCE_COMP = 250, 192

def ist():
    # report in Asia/Kolkata later; timestamps here are ISO local via TZ
    return time.strftime("%Y-%m-%dT%H:%M:%S")

def connect(ep: str):
    return mavutil.mavlink_connection(ep, source_system=SOURCE_SYS, source_component=SOURCE_COMP)

def cal_one(ep: str, sysid: int) -> dict:
    rec = {"endpoint": ep, "sysid": sysid, "ok": False, "ack_result": None, "saved": {}, "error": None}
    m = None
    try:
        m = connect(ep)
        # An early SITL heartbeat can report BOOT before the inertial sensor
        # scheduler is initialized. Sending simple accel calibration then can
        # trap SITL inside wait_for_sample before it can finish booting.
        deadline = time.monotonic() + HB_TIMEOUT
        ready = None
        while time.monotonic() < deadline:
            hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=min(2.0, max(0.0, deadline - time.monotonic())))
            if hb and hb.get_srcSystem() == sysid and hb.system_status not in (mavutil.mavlink.MAV_STATE_UNINIT, mavutil.mavlink.MAV_STATE_BOOT, mavutil.mavlink.MAV_STATE_CALIBRATING):
                ready = hb
                break
        if ready is None:
            rec["error"] = "no ready heartbeat"
            return rec
        rec["hb_sysid"] = int(getattr(m, "target_system", 0) or 0)
        deadline = time.monotonic() + CAL_BUDGET
        while time.monotonic() < deadline:
            m.mav.command_long_send(sysid, 1, mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
                                    0, 0, 0, 0, 0, 4, 0, 0)
            ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=ACK_TIMEOUT)
            if ack and ack.command == mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION:
                rec["ack_result"] = int(ack.result)
                if rec["ack_result"] == mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED:
                    time.sleep(2)
                    continue
                break
        if rec["ack_result"] != 0:
            rec["error"] = ("no COMMAND_ACK" if rec["ack_result"] is None
                            else f"COMMAND_ACK result {rec['ack_result']}")
            return rec
        for p in ("INS_ACCOFFS_X", "INS_ACCOFFS_Y", "INS_ACCOFFS_Z",
                  "AHRS_EKF_TYPE", "FS_GCS_ENABLE", "MAV_GCS_SYSID",
                  "MOT_THST_EXPO", "ATC_ANG_RLL_P", "ATC_RAT_YAW_P", "ATC_RAT_RLL_P", "FRAME_TYPE"):
            m.mav.param_request_read_send(sysid, 1, p.encode(), -1)
            r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
            if r:
                rec["saved"][str(r.param_id).strip("\x00")] = float(r.param_value)
        rec["ok"] = True
        return rec
    except Exception as exc:
        rec["error"] = f"{type(exc).__name__}: {exc}"
        return rec
    finally:
        if m is not None:
            try:
                m.close()
            except Exception:
                pass

def poll_gps(ep: str, sysid: int, budget: float) -> dict:
    rec = {"endpoint": ep, "sysid": sysid, "ok": False, "fix_type": None, "sats": None,
           "lat": None, "lon": None, "ekf": None, "error": None, "wait_s": None}
    m = None
    t0 = time.monotonic()
    try:
        m = connect(ep)
        if m.wait_heartbeat(timeout=HB_TIMEOUT) is None:
            rec["error"] = "no heartbeat"
            rec["wait_s"] = round(time.monotonic() - t0, 2)
            return rec
        # Ask for GPS stream just in case
        try:
            m.mav.request_data_stream_send(sysid, 1, mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2, 1)
            m.mav.request_data_stream_send(sysid, 1, mavutil.mavlink.MAV_DATA_STREAM_POSITION, 2, 1)
        except Exception:
            pass
        deadline = time.monotonic() + budget
        last_fix = None
        while time.monotonic() < deadline:
            msg = m.recv_match(type=["GPS_RAW_INT", "EKF_STATUS_REPORT", "GLOBAL_POSITION_INT"],
                               blocking=True, timeout=1.0)
            if msg is None:
                continue
            typ = msg.get_type()
            if typ == "GPS_RAW_INT":
                last_fix = int(msg.fix_type)
                rec["fix_type"] = last_fix
                rec["sats"] = int(getattr(msg, "satellites_visible", 0) or 0)
                rec["lat"] = msg.lat / 1e7
                rec["lon"] = msg.lon / 1e7
            elif typ == "EKF_STATUS_REPORT":
                rec["ekf"] = int(getattr(msg, "flags", 0) or 0)
            if last_fix is not None and last_fix >= 6:
                rec["ok"] = True
                break
        if not rec["ok"]:
            rec["error"] = f"no fix_type=6 (last={rec['fix_type']})"
        rec["wait_s"] = round(time.monotonic() - t0, 2)
        return rec
    except Exception as exc:
        rec["error"] = f"{type(exc).__name__}: {exc}"
        rec["wait_s"] = round(time.monotonic() - t0, 2)
        return rec
    finally:
        if m is not None:
            try:
                m.close()
            except Exception:
                pass

def main() -> int:
    m = json.loads(MANIFEST.read_text())
    vehicles = m.get("vehicles") or []
    if len(vehicles) != int(os.environ.get("FLEET_SIZE", "10")):
        print("FAIL: unexpected vehicle count in manifest", len(vehicles), flush=True)
        return 2
    print(f"IST_START={ist()} n={len(vehicles)}", flush=True)
    cals = []
    for v in vehicles:
        ep = (v.get("endpoints") or {}).get("mavlink")
        sysid = int(v.get("sysid"))
        print(f"CAL start {v.get('name')} sysid={sysid} {ep} IST={ist()}", flush=True)
        rec = cal_one(ep, sysid)
        rec["name"] = v.get("name")
        cals.append(rec)
        print(f"CAL done  {v.get('name')} ok={rec['ok']} ack={rec['ack_result']} saved={rec['saved']} err={rec['error']}", flush=True)
    cal_ok = all(r["ok"] for r in cals)
    gps = []
    if cal_ok:
        # Sequential GPS wait; remaining budget shrinks but each gets at least 30s
        leftover = GPS_WALL_S
        for v, cal in zip(vehicles, cals):
            if leftover < 30:
                leftover = 30
            ep = (v.get("endpoints") or {}).get("mavlink")
            sysid = int(v.get("sysid"))
            print(f"GPS start {v.get('name')} sysid={sysid} budget={leftover:.0f}s IST={ist()}", flush=True)
            t0 = time.monotonic()
            rec = poll_gps(ep, sysid, leftover)
            rec["name"] = v.get("name")
            gps.append(rec)
            leftover -= (time.monotonic() - t0)
            print(f"GPS done  {v.get('name')} ok={rec['ok']} fix={rec['fix_type']} sats={rec['sats']} ekf={rec['ekf']} wait={rec['wait_s']} err={rec['error']}", flush=True)
    gps_ok = bool(gps) and all(r["ok"] for r in gps)
    out = {
        "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "cal_ok": cal_ok,
        "gps_ok": gps_ok,
        "cals": cals,
        "gps": gps,
    }
    OUT.write_text(json.dumps(out, indent=2) + "\n")
    print(f"IST_END={ist()} cal_ok={cal_ok} gps_ok={gps_ok} wrote={OUT}", flush=True)
    return 0 if (cal_ok and gps_ok) else 1

if __name__ == "__main__":
    raise SystemExit(main())
