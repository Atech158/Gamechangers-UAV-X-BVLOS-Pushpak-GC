#!/usr/bin/env python3
"""Summarise a post-resize benchmark series (copied back from the worker) into one CSV row per run.

usage: analyze.py <series dir> <out csv>
Reads only files written by bench_ground.sh / ground_rtf.py / cam_stamps.py.
"""
import csv
import glob
import json
import os
import re
import statistics
import sys

S, OUT = sys.argv[1], sys.argv[2]


def mean(xs):
    return round(statistics.fmean(xs), 3) if xs else None


def rd(p):
    try:
        return open(p, errors="replace").read()
    except OSError:
        return ""


rows = []
for d in sorted(glob.glob(os.path.join(S, "[0-9][0-9]_N*_r*"))):
    if not os.path.isdir(d):
        continue
    name = os.path.basename(d)
    m = re.match(r"(\d+)_N(\d+)_r(\d+)", name)
    r = {"run": name, "order": int(m.group(1)), "uav_count": int(m.group(2)), "repetition": int(m.group(3))}
    w = rd(os.path.join(d, "10_wrapper.txt"))
    r["result"] = (re.findall(r"RESULT=(\S+)", w) or ["NO_RESULT"])[-1]
    r["fleet_count_ok"] = "FLEET_COUNT_OK" in w
    r["elapsed_wall_s"] = int((re.findall(r"elapsed_s=(\d+)", w) or [0])[-1]) or None
    r["up_rc"] = (re.findall(r"up rc=(\d+)", w) or [None])[0]
    r["down_rc"] = (re.findall(r"down rc=(\d+)", w) or [None])[-1]
    r["leftover_after_down"] = "leftover" in w
    mono0 = float((re.findall(r"mono0=([\d.]+)", w) or [0])[0])
    try:
        s = json.load(open(os.path.join(d, "ctrl", "summary.json")))
    except (OSError, ValueError):
        s = {}
    b, st = s.get("baseline_rtf") or {}, s.get("steady_rtf") or {}
    win = st.get("v0_10s_windows") or {}
    r.update({"baseline60s_rtf_mean": b.get("mean"), "steady_rtf_mean": st.get("mean"),
              "steady_rtf_median_10s": win.get("median"), "steady_rtf_min_10s": win.get("min"),
              "steady_rtf_max_10s": win.get("max"), "steady_sim_s": st.get("sim_s_v0"),
              "steady_wall_s": st.get("wall_s"), "steady_partial": s.get("steady_partial"),
              "armed_observed": len(s.get("armed_observed", [])) if s else None,
              "max_system_time_gap_wall_s": max([v.get("max_system_time_gap_wall_s", 0)
                                                 for v in (s.get("per_vehicle") or {}).values()] or [None]),
              "foreign_src": sum(sum(v.get("foreign_src", {}).values())
                                 for v in (s.get("per_vehicle") or {}).values()) if s else None})
    # startup-inclusive: autopilot time reached at steady end / wall from `uavsim up` start
    t_hb, tail = s.get("t_hb_mono"), None
    if t_hb and st.get("wall_s") is not None and mono0:
        end = t_hb + 60 + st["wall_s"]
        tail = s.get("v0_first_boot_s", 0)
        clk = [l.split(",") for l in rd(os.path.join(d, "ctrl", "clock.csv")).splitlines()[1:]]
        v0 = [(float(a), float(c)) for a, v, c in clk if v == "0" and float(a) <= end + 0.5]
        if v0:
            r["startup_incl_rtf"] = round(v0[-1][1] / (v0[-1][0] - mono0), 3)
    # Gazebo's own RTF (/stats) over the steady window
    g = []
    for l in rd(os.path.join(d, "gz_stats.txt")).splitlines():
        mm = re.match(r"([\d.]+) \S+ .*real_time_factor: ([\d.e-]+)", l)
        if mm and t_hb and t_hb + 60 <= float(mm.group(1)) <= t_hb + 60 + (st.get("wall_s") or 0):
            g.append(float(mm.group(2)))
    r["gz_stats_rtf_steady_mean"] = mean(g)
    r["gz_vs_ardupilot_rtf_diff"] = round(r["gz_stats_rtf_steady_mean"] - st["mean"], 3) if g and st.get("mean") else None
    # CPU: mpstat interval rows inside the steady window (HH:MM:SS, worker clock is UTC)
    t0 = int((re.findall(r"t0=(\d+)", w) or [0])[0])
    ws = we = None
    if t0 and t_hb and st.get("wall_s") is not None:
        ws = t0 + (t_hb - mono0) + 60; we = ws + st["wall_s"]
    import datetime as _dt
    day = _dt.datetime.fromtimestamp(t0, _dt.timezone.utc).date() if t0 else None
    acc, steal = {}, []
    for l in rd(os.path.join(d, "12_mpstat.txt")).splitlines():
        p = l.split()
        if len(p) == 12 and re.match(r"\d\d:\d\d:\d\d$", p[0]) and p[1] != "CPU" and day:
            ts = _dt.datetime.combine(day, _dt.time.fromisoformat(p[0]), _dt.timezone.utc).timestamp()
            if ws and ws <= ts <= we:
                acc.setdefault(p[1], []).append(100 - float(p[-1]))
                if p[1] == "all":
                    steal.append(float(p[8]))
    avg = {k: round(statistics.fmean(v), 1) for k, v in acc.items()}
    r["cpu_total_util_pct"] = avg.get("all")
    r["cpu_steal_pct"] = mean(steal)
    r["cpu_per_core_util_pct"] = ";".join(f"{k}:{v}" for k, v in sorted(avg.items()) if k != "all")
    r["cpu_max_core_util_pct"] = max([v for k, v in avg.items() if k != "all"] or [None]) if avg else None
    # gz threads (pidstat -t): mean %CPU per thread, the busiest = main simulation thread candidate
    th = {}
    for l in rd(os.path.join(d, "13_pidstat_gz_threads.txt")).splitlines():
        p = l.split()
        if len(p) >= 10 and p[0] != "Average:" and re.match(r"\d", p[0]) and p[2] == "-" and p[3].isdigit():
            try:
                th.setdefault((p[3], p[-1]), []).append(float(p[-3]))
            except ValueError:
                pass
    tm = sorted(((statistics.fmean(v), k) for k, v in th.items()), reverse=True)
    r["gz_busiest_thread_pct"] = round(tm[0][0], 1) if tm else None
    r["gz_busiest_thread_name"] = tm[0][1][1] if tm else None
    gzpid = (re.findall(r"gz_pid=(\d+)", w) or [None])[0]
    mt = [v for k, v in th.items() if k[0] == gzpid]
    r["gz_main_thread_pct"] = round(statistics.fmean(mt[0]), 1) if mt else None
    llv = [statistics.fmean(v) for k, v in th.items() if "llvmpipe" in k[1]]
    r["llvmpipe_threads"] = len(llv); r["llvmpipe_total_pct"] = round(sum(llv), 1) if llv else 0
    non_main = [(statistics.fmean(v), k) for k, v in th.items() if k[0] != gzpid and "llvmpipe" not in k[1]]
    nm = max(non_main) if non_main else None
    r["gz_render_thread_pct_est"] = round(nm[0], 1) if nm else None
    r["gz_process_total_pct"] = round(sum(statistics.fmean(v) for v in th.values()), 1) if th else None
    r["gz_top3_threads"] = ";".join(f"{k[1]}:{v:.0f}" for v, k in tm[:3])
    ap = [float(l.split()[-3]) for l in rd(os.path.join(d, "13_pidstat_arducopter.txt")).splitlines()
          if l.split() and re.match(r"\d", l.split()[0]) and "arducopter" in l]
    r["arducopter_mean_pct"] = mean(ap)
    bp = {}
    for l in rd(os.path.join(d, "13_pidstat_bridge_mavproxy.txt")).splitlines():
        q = l.split()
        if len(q) >= 9 and re.match(r"\d", q[0]) and q[0] != "Average:" and q[2].isdigit():
            try:
                bp.setdefault(q[-1], []).append(float(q[-3]))
            except ValueError:
                pass
    r["bridge_mavproxy_pct_by_cmd"] = ";".join(f"{k}:{statistics.fmean(v):.1f}" for k, v in sorted(bp.items()))
    sw = [l.split() for l in rd(os.path.join(d, "12_vmstat.txt")).splitlines() if l.split() and l.split()[0].isdigit()]
    r["swap_in_out_total"] = sum(int(x[6]) + int(x[7]) for x in sw) if sw else None
    r["cpu_steal_vmstat_max"] = max(int(x[16]) for x in sw) if sw and len(sw[0]) > 16 else None
    try:
        r["oom_events_during_run"] = int(rd(os.path.join(d, "09_oom_after.txt")).strip() or 0) - int(rd(os.path.join(d, "09_oom_before.txt")).strip() or 0)
    except ValueError:
        r["oom_events_during_run"] = None
    mhz = []
    mems = []
    for l in rd(os.path.join(d, "12_mem_mhz.txt")).splitlines():
        mm = re.search(r"used_mib=(\d+).*mhz=([\d,]+)", l)
        if mm:
            mems.append(int(mm.group(1))); mhz += [int(x) for x in mm.group(2).split(",") if x]
    r["cpu_mhz_reported_mean"] = round(statistics.fmean(mhz)) if mhz else None
    r["ram_used_peak_mib"] = max(mems) if mems else None
    pf = rd(os.path.join(d, "14_perf.txt"))
    mm = re.search(r"([\d.]+)\s+GHz", pf)
    r["gz_effective_ghz_perf"] = float(mm.group(1)) if mm else None
    mm = re.search(r"([\d.]+)\s+insn per cycle", pf)
    r["gz_ipc_perf"] = float(mm.group(1)) if mm else None
    mm = re.search(r"([\d.]+) K/sec\s*\n\s*(\d+)\s+cpu-migrations\s+#\s+([\d.]+) K/sec", pf)
    cs = re.search(r"context-switches\s+#\s+([\d.]+) K/sec", pf)
    el_ = re.search(r"([\d.]+) seconds time elapsed", pf)
    if not cs and el_:
        c1 = re.search(r"(\d+)\s+context-switches", pf); c2 = re.search(r"(\d+)\s+cpu-migrations", pf)
        if c1: r["gz_ctx_switches_k_per_s"] = round(int(c1.group(1)) / float(el_.group(1)) / 1000, 2)
        if c2: r["gz_cpu_migrations_k_per_s"] = round(int(c2.group(1)) / float(el_.group(1)) / 1000, 2)
    elif cs:
        r["gz_ctx_switches_k_per_s"] = float(cs.group(1))
    if mm: r["gz_cpu_migrations_k_per_s"] = float(mm.group(3))
    cu = re.search(r"([\d.]+) CPUs utilized", pf)
    r["gz_process_cpus_utilized"] = float(cu.group(1)) if cu else None
    gu, gm = [], []
    for l in rd(os.path.join(d, "gpu_util.csv")).splitlines()[1:]:
        p = [x.strip() for x in l.split(",")]
        try:
            gu.append(float(p[1].split()[0])); gm.append(float(p[2].split()[0]))
        except (IndexError, ValueError):
            pass
    r.update({"gpu_util_mean_pct": mean(gu), "gpu_util_peak_pct": max(gu) if gu else None,
              "gpu_mem_used_peak_mib": max(gm) if gm else None})
    ren = rd(os.path.join(d, "18_renderer.txt"))
    r["renderer"] = (re.findall(r"GL_RENDERER = (.+)", ren) or ["UNKNOWN"])[-1].strip()
    r["nvidia_egl_loaded"] = "libEGL_nvidia" in ren
    r["mesa_swrast_loaded"] = bool(re.search(r"swrast|llvmpipe|libEGL_mesa", ren))
    try:
        cam = json.load(open(os.path.join(d, "16_camera.json")))["vehicles"]
        fs = [v.get("fps_sim") for v in cam.values() if v.get("fps_sim")]
        r.update({"camera_vehicles_with_frames": sum(1 for v in cam.values() if v.get("frames", 0) > 1),
                  "camera_fps_sim_mean": mean(fs), "camera_fps_sim_min": min(fs) if fs else None,
                  "camera_fps_wall_mean": mean([v.get("fps_wall") for v in cam.values() if v.get("fps_wall")]),
                  "camera_missing_frames_est": sum(v.get("missing_frames_est", 0) for v in cam.values()),
                  "camera_resolution": ";".join(sorted({f"{v.get('width')}x{v.get('height')}" for v in cam.values()})),
                  "camera_size_ok": all(v.get("size_ok") for v in cam.values()),
                  "camera_frames_total": sum(v.get("frames", 0) for v in cam.values()),
                  "camera_max_gap_sim_s": max([v.get("max_gap_s", 0) for v in cam.values()] or [None]),
                  "camera_pixel_std_min": min([v.get("pixel_std", 0) for v in cam.values() if "pixel_std" in v] or [None])})
    except (OSError, ValueError, KeyError):
        r["camera_vehicles_with_frames"] = None
    wsum = rd(os.path.join(d, "22_warnings_summary.txt"))
    r["console_warning_lines"] = sum(int(l.split()[0]) for l in wsum.splitlines() if l.split() and l.split()[0].isdigit())
    rows.append(r)

keys = []
for r in rows:
    keys += [k for k in r if k not in keys]
with open(OUT, "w", newline="") as f:
    wr = csv.DictWriter(f, fieldnames=keys); wr.writeheader(); wr.writerows(rows)
for r in rows:
    print(r["run"], r["result"], "base", r["baseline60s_rtf_mean"], "steady", r["steady_rtf_mean"],
          "gz", r["gz_stats_rtf_steady_mean"], "cam", r.get("camera_fps_sim_mean"), "thr", r["gz_busiest_thread_pct"])
