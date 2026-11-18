#!/usr/bin/env python3
"""Controlled simultaneous-airborne fleet benchmark (benchmark only, not the mission stack).

usage: fleet_hover.py <out dir> <N> <wall deadline, unix s> [hover_sim_s=60] [alt_m=10]

Per vehicle i: control on udpin:127.0.0.1:(14650+10*i), sysid i+1 (UAVSim defaults, see manifest).
Phases (wall-clock bounded throughout; never waits on sim time alone):
  INIT    heartbeat + GPS 3D fix from every vehicle; idle RTF over the first 60 s wall after all heartbeats.
  ARM     GUIDED, arm (retried every 5 s wall until accepted), NAV_TAKEOFF to alt_m. Vertical only, each over
          its own pad (pads 6 m apart), so paths never cross.
  HOVER   once all are above 0.8*alt (or 120 s wall after the first takeoff, with whoever is up),
          hold for hover_sim_s of vehicle 0's autopilot time. Airborne RTF = d(time_boot)/d(wall) per vehicle.
  LAND    LAND mode for all; completed = disarmed on the ground.
Early stop: sustained RTF < 0.10 over a 60 s wall window, a vehicle silent for 30 s wall, or the deadline.
On stop, every vehicle that is armed is sent LAND before exit. Writes summary.json and events.log.
RTF is from SYSTEM_TIME.time_boot_ms against host monotonic time (the established method).
"""
import json
import os
import signal
import statistics
import sys
import time

from pymavlink import mavutil

out, N, deadline = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
HOVER_SIM = float(sys.argv[4]) if len(sys.argv) > 4 else 60.0
ALT = float(sys.argv[5]) if len(sys.argv) > 5 else 10.0
os.makedirs(out, exist_ok=True)
ev = open(os.path.join(out, "events.log"), "a")
mono0 = time.monotonic()


def log(msg):
    line = f"{time.strftime('%H:%M:%S', time.gmtime())} +{time.monotonic() - mono0:7.1f}s {msg}"
    ev.write(line + "\n"); ev.flush(); print(line, flush=True)


class V:
    def __init__(self, i):
        self.i, self.sysid = i, i + 1
        self.c = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14650 + 10 * i}", source_system=255, source_component=190)
        self.clock = []          # (wall, time_boot_s)
        self.hb = self.fix = self.armed = False
        self.mode = None; self.alt = 0.0; self.last = None
        self.took_off = self.airborne_reached = self.completed = False
        self.max_alt = 0.0; self.texts = []; self.last_arm_try = 0.0; self.arm_tries = 0

    def pump(self):
        while True:
            m = self.c.recv_match(blocking=False)
            if m is None:
                return
            if m.get_srcSystem() != self.sysid:
                continue
            now = time.monotonic(); self.last = now; t = m.get_type()
            if t == "HEARTBEAT" and m.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.hb = True
                self.armed = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED); self.mode = m.custom_mode
            elif t == "SYSTEM_TIME":
                self.clock.append((now, m.time_boot_ms / 1000.0))
            elif t == "GPS_RAW_INT":
                self.fix = self.fix or m.fix_type >= 3
            elif t == "GLOBAL_POSITION_INT":
                self.alt = m.relative_alt / 1000.0; self.max_alt = max(self.max_alt, self.alt)
            elif t == "STATUSTEXT":
                txt = m.text.strip("\x00").strip(); self.texts.append(txt)
                if any(k in txt.lower() for k in ("crash", "lock", "ekf", "fail", "error", "prearm")):
                    log(f"v{self.i} STATUSTEXT {txt}")

    def cmd(self, command, *p):
        p = list(p) + [0] * (7 - len(p))
        self.c.mav.command_long_send(self.sysid, 1, command, 0, *p)

    def set_mode(self, mode_id):
        self.c.mav.set_mode_send(self.sysid, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)


def rtf(clock, a, b):
    seg = [s for s in clock if a <= s[0] <= b]
    if len(seg) < 2 or seg[-1][0] - seg[0][0] < 5:
        return None
    return (seg[-1][1] - seg[0][1]) / (seg[-1][0] - seg[0][0])


vs = [V(i) for i in range(N)]
state = {"phase": "INIT", "result": None, "reason": None}
stop = {"flag": False}
signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
win = {}


def pump_all(dt=0.05):
    for v in vs:
        v.pump()
    time.sleep(dt)


def watch():
    """Returns a stop reason or None. Checked every loop in every phase."""
    now = time.monotonic()
    if stop["flag"]:
        return "SIGNAL"
    if time.time() >= deadline:
        return "DEADLINE"
    for v in vs:
        if v.hb and v.last and now - v.last > 30:
            return f"VEHICLE_{v.i}_SILENT_30S"
    if now - mono0 > 120:   # sustained collapse: every vehicle's RTF over the last 60 s wall below 0.10
        r = [rtf(v.clock, now - 60, now) for v in vs if v.clock]
        r = [x for x in r if x is not None]
        if r and max(r) < 0.10:
            return f"RTF_COLLAPSE_{max(r):.3f}"
    return None


def land_all(why):
    log(f"LAND all ({why})")
    for v in vs:
        if v.hb:
            v.set_mode(9)


reason = None
# INIT
t_all_hb = None
while reason is None:
    pump_all()
    reason = watch()
    if t_all_hb is None and all(v.hb for v in vs):
        t_all_hb = time.monotonic(); log(f"all {N} heartbeats; sysids {[v.sysid for v in vs]}")
    if t_all_hb and time.monotonic() - t_all_hb >= 60 and all(v.fix for v in vs):
        break
    if t_all_hb is None and time.monotonic() - mono0 > 240:
        reason = "INIT_TIMEOUT_HEARTBEAT"
if t_all_hb:
    win["idle"] = (t_all_hb, time.monotonic())
init_ok = [v.i for v in vs if v.hb and v.fix]
log(f"initialized {len(init_ok)}/{N}")
# ARM + TAKEOFF
state["phase"] = "ARM"
t_arm0 = time.monotonic(); first_takeoff = None
while reason is None:
    pump_all()
    reason = watch()
    now = time.monotonic()
    for v in vs:
        if v.took_off or not v.fix:
            continue
        if not v.armed and now - v.last_arm_try > 5:
            v.set_mode(4); v.cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1); v.last_arm_try = now; v.arm_tries += 1
        elif v.armed and v.mode == 4:
            v.cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, ALT); v.took_off = True
            first_takeoff = first_takeoff or now; log(f"v{v.i} armed after {v.arm_tries} tries; takeoff sent")
    for v in vs:
        if not v.airborne_reached and v.alt > 0.8 * ALT:
            v.airborne_reached = True; log(f"v{v.i} airborne {v.alt:.1f} m")
    if all(v.airborne_reached for v in vs):
        break
    if first_takeoff and now - first_takeoff > 120:
        log("takeoff window over (120 s wall); hovering with those up"); break
    if now - t_arm0 > 300:
        reason = "ARM_TAKEOFF_TIMEOUT"
up = [v for v in vs if v.airborne_reached]
open(os.path.join(out, "ALL_AIRBORNE" if len(up) == N else "SOME_AIRBORNE"), "w").write(f"{len(up)}\n")
# HOVER
state["phase"] = "HOVER"
if reason is None and up:
    t_h0 = time.monotonic(); s0 = vs[0].clock[-1][1] if vs[0].clock else None
    while reason is None:
        pump_all()
        reason = watch()
        if vs[0].clock and s0 is not None and vs[0].clock[-1][1] - s0 >= HOVER_SIM:
            break
    win["airborne"] = (t_h0, time.monotonic())
    log(f"hover window {win['airborne'][1] - t_h0:.1f} s wall; in air now {sum(1 for v in up if v.alt > 0.5 * ALT)}")
stayed_up = [v.i for v in up if v.alt > 0.5 * ALT]
# LAND
state["phase"] = "LAND"
land_all(reason or "hover complete")
t_l0 = time.monotonic()
while time.monotonic() - t_l0 < 180 and time.time() < deadline + 60:
    pump_all()
    for v in vs:
        if v.took_off and not v.completed and not v.armed and v.alt < 1.0:
            v.completed = True; log(f"v{v.i} landed and disarmed")
    if all(v.completed for v in vs if v.took_off):
        break

res = {"requested": N, "heartbeat": sum(v.hb for v in vs), "initialized": len(init_ok),
       "armed_and_took_off": sum(v.took_off for v in vs), "reached_altitude": len(up),
       "airborne_through_hover": len(stayed_up) if "airborne" in win else 0,
       "landed_disarmed": sum(v.completed for v in vs), "stop_reason": reason,
       "hover_sim_s_target": HOVER_SIM, "alt_m": ALT, "per_vehicle": {}}
for k, (a, b) in win.items():
    per = [rtf(v.clock, a, b) for v in vs]
    vals = [x for x in per if x is not None]
    res[f"{k}_rtf"] = {"wall_s": round(b - a, 1), "mean": round(statistics.mean(vals), 4) if vals else None,
                       "min": round(min(vals), 4) if vals else None, "max": round(max(vals), 4) if vals else None,
                       "per_vehicle": [None if x is None else round(x, 4) for x in per]}
    # 30 s windows on vehicle 0, for min/max over time
    w, t = [], a
    while t + 30 <= b:
        x = rtf(vs[0].clock, t, t + 30); t += 30
        if x is not None:
            w.append(round(x, 4))
    res[f"{k}_rtf"]["v0_window30"] = w
for v in vs:
    res["per_vehicle"][v.i] = {"sysid": v.sysid, "fix": v.fix, "arm_tries": v.arm_tries, "took_off": v.took_off,
                               "max_alt": round(v.max_alt, 2), "completed": v.completed,
                               "notable_texts": [t for t in v.texts if any(k in t.lower() for k in ("crash", "lock", "fail", "error"))][:10]}
done = reason is None and res["landed_disarmed"] == N and res["airborne_through_hover"] == N
res["result"] = "COMPLETED" if done else ("TIMEOUT" if reason in ("DEADLINE", "SIGNAL") else ("FAILED" if reason else "PARTIAL"))
json.dump(res, open(os.path.join(out, "summary.json"), "w"), indent=2)
log(f"RESULT {res['result']} reason={reason}")
