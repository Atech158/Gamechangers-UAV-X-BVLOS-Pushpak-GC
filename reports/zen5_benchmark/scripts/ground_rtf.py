#!/usr/bin/env python3
"""Disarmed, ground-only RTF benchmark controller (PASSIVE: sends no MAVLink at all).

usage: ground_rtf.py <out dir> <N> <wall deadline unix s> [min_steady_sim_s=120] [max_steady_wall_s=420]

Derived from Phase 2E fleet_hover.py INIT phase, with every command path removed.
Per vehicle i: listens on udpin:127.0.0.1:(14650+10*i), sysid i+1 (UAVSim defaults).
RTF = d(SYSTEM_TIME.time_boot_ms)/d(host monotonic), the Phase 2E method.

Windows (all measured from the moment every vehicle has sent a HEARTBEAT, "t_hb"):
  baseline   t_hb .. t_hb+60 s wall           identical to Phase 2E "idle_rtf" (comparable)
  steady     t_hb+60 .. until vehicle 0 has advanced >= min_steady_sim_s of autopilot time,
             capped at max_steady_wall_s wall (then marked PARTIAL)
Writes clock.csv (wall, vehicle, boot_s), summary.json, events.log; creates STEADY_DONE when finished.
Safety: the script never transmits. If any vehicle ever reports ARMED it records ARMED_OBSERVED (a
finding, since nothing here can arm) and the wrapper stops the run.
"""
import json
import os
import signal
import statistics
import sys
import time

from pymavlink import mavutil

out, N, deadline = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
MIN_SIM = float(sys.argv[4]) if len(sys.argv) > 4 else 120.0
MAX_WALL = float(sys.argv[5]) if len(sys.argv) > 5 else 420.0
INIT_TIMEOUT = float(os.environ.get("GROUND_RTF_INIT_TIMEOUT_S", "240"))   # heartbeat wait; 2E value 240
BASE = float(os.environ.get("GROUND_RTF_BASELINE_S", "60"))   # 60 in every benchmark run; override only in offline tests
os.makedirs(out, exist_ok=True)
ev = open(os.path.join(out, "events.log"), "a")
clk = open(os.path.join(out, "clock.csv"), "w")
clk.write("wall_mono,vehicle,boot_s\n")
mono0 = time.monotonic()


def log(msg):
    line = f"{time.strftime('%H:%M:%S', time.gmtime())} +{time.monotonic() - mono0:7.1f}s {msg}"
    ev.write(line + "\n"); ev.flush(); print(line, flush=True)


class V:
    def __init__(self, i):
        self.i, self.sysid = i, i + 1
        # input-only socket; nothing is ever sent on it
        self.c = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14650 + 10 * i}", source_system=255,
                                            source_component=191)
        self.clock = []
        self.hb = self.fix = False
        self.armed_seen = False
        self.last = None
        self.max_gap = 0.0          # largest wall gap between SYSTEM_TIME messages (telemetry stability)
        self.texts = []
        self.foreign = {}

    def pump(self):
        while True:
            m = self.c.recv_match(blocking=False)
            if m is None:
                return
            src = m.get_srcSystem()
            if src != self.sysid:
                self.foreign[src] = self.foreign.get(src, 0) + 1
                continue
            now = time.monotonic(); t = m.get_type()
            if t == "HEARTBEAT" and m.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.hb = True
                if m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED and not self.armed_seen:
                    self.armed_seen = True; log(f"v{self.i} ARMED_OBSERVED")
            elif t == "SYSTEM_TIME":
                if self.clock:
                    self.max_gap = max(self.max_gap, now - self.clock[-1][0])
                self.clock.append((now, m.time_boot_ms / 1000.0))
                clk.write(f"{now:.3f},{self.i},{m.time_boot_ms / 1000.0:.3f}\n")
            elif t == "GPS_RAW_INT":
                self.fix = self.fix or m.fix_type >= 3
            elif t == "STATUSTEXT":
                txt = m.text.strip("\x00").strip(); self.texts.append(txt)
                if any(k in txt.lower() for k in ("crash", "lock", "ekf", "fail", "error", "prearm")):
                    log(f"v{self.i} STATUSTEXT {txt}")
            self.last = now


def rtf(clock, a, b):
    seg = [s for s in clock if a <= s[0] <= b]
    if len(seg) < 2 or seg[-1][0] - seg[0][0] < 5:
        return None
    return (seg[-1][1] - seg[0][1]) / (seg[-1][0] - seg[0][0])


def sim_adv(clock, a, b):
    seg = [s for s in clock if a <= s[0] <= b]
    return (seg[-1][1] - seg[0][1], seg[-1][0] - seg[0][0]) if len(seg) >= 2 else (0.0, 0.0)


def series(clock, a, b, w=10.0):
    out_, t = [], a
    while t + w <= b:
        r = rtf(clock, t, t + w)
        if r is not None:
            out_.append(r)
        t += w
    return out_


def stats(xs):
    if not xs:
        return None
    return {"n": len(xs), "mean": round(statistics.fmean(xs), 4), "median": round(statistics.median(xs), 4),
            "min": round(min(xs), 4), "max": round(max(xs), 4)}


vs = [V(i) for i in range(N)]
stop = {"flag": False}
signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
reason, t_hb, t_steady_end, partial, base_logged = None, None, None, False, False
while True:
    for v in vs:
        v.pump()
    time.sleep(0.05)
    now = time.monotonic()
    if stop["flag"]:
        reason = "SIGNAL"; break
    if time.time() >= deadline:
        reason = "DEADLINE"; break
    if any(v.armed_seen for v in vs):
        reason = "ARMED_OBSERVED"; break
    if any(v.hb and v.last and now - v.last > 30 for v in vs):
        reason = "VEHICLE_SILENT_30S"; break
    if t_hb is None:
        if all(v.hb for v in vs):
            t_hb = now; log(f"all {N} heartbeats; sysids {[v.sysid for v in vs]}")
        elif now - mono0 > INIT_TIMEOUT:
            reason = "INIT_TIMEOUT_HEARTBEAT"; break
        continue
    if now - t_hb >= BASE and not base_logged:
        base_logged = True; log(f"baseline window done; v0 rtf {rtf(vs[0].clock, t_hb, t_hb + BASE)}")
    if now - t_hb >= BASE:
        adv, _ = sim_adv(vs[0].clock, t_hb + BASE, now)
        if adv >= MIN_SIM:
            t_steady_end = now; log(f"steady window done: {adv:.1f} sim-s"); break
        if now - (t_hb + BASE) >= MAX_WALL:
            t_steady_end = now; partial = True; log(f"steady window CAPPED at {MAX_WALL:.0f} s wall: {adv:.1f} sim-s"); break

clk.flush()
summ = {"N": N, "passive": True, "stop_reason": reason, "steady_partial": partial,
        "min_steady_sim_s": MIN_SIM, "max_steady_wall_s": MAX_WALL,
        "heartbeat": sum(v.hb for v in vs), "fix": sum(v.fix for v in vs),
        "armed_observed": [v.i for v in vs if v.armed_seen],
        "per_vehicle": {}}
if t_hb is not None:
    b1 = min(t_hb + BASE, time.monotonic())
    base = [rtf(v.clock, t_hb, b1) for v in vs]
    summ["baseline_rtf"] = {"wall_s": round(b1 - t_hb, 1), "per_vehicle": base,
                            "mean": round(statistics.fmean([x for x in base if x]), 4) if any(base) else None}
    if t_steady_end:
        a = t_hb + BASE
        st = [rtf(v.clock, a, t_steady_end) for v in vs]
        adv, wall = sim_adv(vs[0].clock, a, t_steady_end)
        summ["steady_rtf"] = {"wall_s": round(wall, 1), "sim_s_v0": round(adv, 1), "per_vehicle": st,
                              "mean": round(statistics.fmean([x for x in st if x]), 4) if any(st) else None,
                              "v0_10s_windows": stats(series(vs[0].clock, a, t_steady_end))}
    v0 = vs[0].clock
    if v0:
        summ["v0_first_boot_s"] = v0[0][1]; summ["v0_last_boot_s"] = v0[-1][1]
        summ["t_hb_offset_s"] = round(t_hb - mono0, 1)
        summ["t_hb_mono"] = round(t_hb, 3)
for v in vs:
    summ["per_vehicle"][v.i] = {"sysid": v.sysid, "hb": v.hb, "fix": v.fix, "samples": len(v.clock),
                                "max_system_time_gap_wall_s": round(v.max_gap, 2), "foreign_src": v.foreign,
                                "notable_texts": [t for t in v.texts if any(k in t.lower() for k in
                                                  ("crash", "lock", "ekf", "fail", "error", "prearm"))][:10]}
ok = reason is None and t_steady_end is not None
summ["result"] = ("COMPLETED_PARTIAL" if partial else "COMPLETED") if ok else f"INCOMPLETE_{reason}"
json.dump(summ, open(os.path.join(out, "summary.json"), "w"), indent=1)
open(os.path.join(out, "STEADY_DONE"), "w").write(summ["result"] + "\n")
log(f"result {summ['result']}")
sys.exit(0 if ok else 3)
