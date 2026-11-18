#!/usr/bin/env python3
"""RTF windows from a bench_1uav.sh run directory.
usage: analyze_rtf.py <run dir>
Idle = from first SYSTEM_TIME sample to mission start. Airborne = from 'Motors successfully ARMED' to the first
disarm/landed line in the mission console. RTF = d(time_boot_ms)/d(host monotonic). Also windowed min/max (30 s)
and Gazebo stats mean, GPU and VRAM peaks."""
import csv
import datetime as dt
import json
import re
import statistics
import sys
from pathlib import Path

run = Path(sys.argv[1])
times = {}
for line in (run / "00_times.txt").read_text().splitlines():
    k, v = line.split()[0], line.split()[1]
    times[k] = v
off = float(times["unix_minus_monotonic"])


def utc_to_mono(stamp):
    return dt.datetime.fromisoformat(stamp.replace("Z", "+00:00")).timestamp() - off


rows = [(float(r["wall"]), float(r["time_boot_s"])) for r in csv.DictReader(open(run / "clock_timeline.csv"))
        if r["type"] == "SYS" and r["time_boot_s"]]


def rtf(a, b):
    seg = [r for r in rows if a <= r[0] <= b]
    if len(seg) < 2:
        return None
    (w0, s0), (w1, s1) = seg[0], seg[-1]
    out = {"wall_s": round(w1 - w0, 1), "sim_s": round(s1 - s0, 2), "rtf": round((s1 - s0) / (w1 - w0), 4), "samples": len(seg)}
    win = []
    t = w0
    while t + 30 <= w1:
        sub = [r for r in seg if t <= r[0] <= t + 30]
        if len(sub) >= 2:
            win.append((sub[-1][1] - sub[0][1]) / (sub[-1][0] - sub[0][0]))
        t += 30
    if win:
        out.update(window30_min=round(min(win), 4), window30_max=round(max(win), 4), window30_median=round(statistics.median(win), 4))
    return out


res = {"run": str(run)}
mission_start = utc_to_mono(times["mission_start"]) if "mission_start" in times else rows[-1][0]
res["idle"] = rtf(rows[0][0], mission_start)
con = run / "mission_console.txt"
if con.exists():
    day = times["mission_start"][:10]
    arm = land = None
    for line in con.read_text(errors="replace").splitlines():
        m = re.match(r"(\d\d:\d\d:\d\d) ", line)
        if not m:
            continue
        t = utc_to_mono(f"{day}T{m.group(1)}Z")
        if arm is None and "Motors successfully ARMED" in line:
            arm = t
        if arm is not None and land is None and re.search(r"DISARMED|[Dd]isarmed|LANDED_AT_SPAWN|Landed", line):
            land = t
    if arm:
        res["airborne"] = rtf(arm, land or rows[-1][0])
        res["airborne_window"] = {"armed_mono": arm, "landed_mono": land}
    fs = run / "run" / "flight_summary.json"
    if fs.exists():
        j = json.loads(fs.read_text())
        res["stack_flight_summary"] = {k: j.get(k) for k in ("rtf_mean", "rtf_min", "rtf_max", "wall_clock_duration_s")}
        for k in ("rtf_mean", "rtf_min", "rtf_max"):
            if k not in j:
                for v in j.values():
                    if isinstance(v, dict) and k in v:
                        res["stack_flight_summary"][k] = v[k]
gz = [float(m.group(1)) for m in re.finditer(r"real_time_factor: ([0-9.e-]+)", (run / "gz_stats_rtf.txt").read_text())] \
    if (run / "gz_stats_rtf.txt").exists() else []
if gz:
    res["gz_stats"] = {"n": len(gz), "mean": round(statistics.mean(gz), 4), "median": round(statistics.median(gz), 4)}
g = run / "gpu_util.csv"
if g.exists():
    util, mem = [], []
    for line in g.read_text().splitlines()[1:]:
        p = [x.strip() for x in line.split(",")]
        try:
            util.append(float(p[1].rstrip(" %")))
            mem.append(float(p[3].split()[0]))
        except (IndexError, ValueError):
            pass
    if util:
        res["gpu"] = {"util_mean_pct": round(statistics.mean(util), 1), "util_max_pct": max(util), "vram_max_mib": max(mem)}
print(json.dumps(res, indent=2))
