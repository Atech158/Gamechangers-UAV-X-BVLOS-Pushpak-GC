#!/usr/bin/env python3
"""
UAV-X simulator RTF monitor (Phase 2F runbook revision 10). READ-ONLY: it reads Gazebo's global world statistics
from stdin and host counters from /proc and nvidia-smi. It sends nothing to any vehicle, simulator or process.

Input (stdin): the text stream of `gz topic -e -t /stats` (gz.msgs.WorldStatistics, gz-sim 8 in the official image),
e.g. on the worker host:

    docker exec meity_uav_challenge bash -lc 'gz topic -e -t /stats' \\
      | python3 -I scripts/rtf_monitor.py --out $RUN/probes/80_rtf.csv --status $RUN/probes/80_rtf_status.json

RTF is GLOBAL simulator time progress: delta sim_time / delta host monotonic time (not any vehicle's message rate).
Gazebo's own published `real_time_factor` is logged alongside for comparison only.

Per sample (at most one CSV row per --period seconds):
  wall_utc, sim_time_s, rtf_instant (since previous row), rtf_rolling (last --rolling-s), rtf_avg_15s, rtf_min,
  gz_real_time_factor, cpu_pct (host, all CPUs), gpu_util_pct, gpu_mem_mib, ram_used_mib, ram_avail_mib,
  active_uavs (arducopter processes visible on the host), gate.

Performance gate (Phase 2F flight RTF rule): FAIL when rtf_rolling stays below --threshold (0.50) continuously for
--hold-s (15) seconds; it is latched (never resets to PASS in the same run). Before enough data exists: WARMUP.
On the first FAIL a single line "PERFORMANCE_GATE FAIL ..." is printed and --fail-file is written. The monitor
takes NO action itself; the runbook says what the operator may do.
"""
import argparse
import collections
import csv
import datetime as dt
import json
import os
import re
import subprocess
import sys
import time

TOP_TIME_FIELDS = ("sim_time", "real_time", "pause_time")


def utc(ts):
    return dt.datetime.fromtimestamp(ts, dt.timezone.utc).isoformat(timespec="milliseconds")


class StatsParser:
    """Incremental parser for the protobuf text format printed by `gz topic -e` for gz.msgs.WorldStatistics."""

    def __init__(self):
        self.depth, self.block, self.cur = 0, None, {}

    def feed(self, line):
        """Returns a completed sample dict when one ends, else None."""
        s = line.strip()
        done = None
        if not s:
            return None
        if s.endswith("{"):
            name = s[:-1].strip()
            if self.depth == 0 and name in ("header", "sim_time") and "sim_time" in self.cur:
                done, self.cur = self._finish(), {}
            if self.depth == 0:
                self.block = name
            self.depth += 1
            return done
        if s == "}":
            self.depth = max(0, self.depth - 1)
            if self.depth == 0:
                self.block = None
            return None
        m = re.fullmatch(r"([a-z_]+):\s*(\S+)", s)
        if not m:
            return None
        key, val = m.group(1), m.group(2)
        if self.depth == 1 and self.block in TOP_TIME_FIELDS and key in ("sec", "nsec"):
            self.cur.setdefault(self.block, [0, 0])[0 if key == "sec" else 1] = int(val)
        elif self.depth == 0:
            self.cur[key] = val
        return None

    def flush(self):
        return self._finish() if "sim_time" in self.cur else None

    def _finish(self):
        out = {k: v[0] + v[1] / 1e9 for k, v in self.cur.items() if k in TOP_TIME_FIELDS}
        if "real_time_factor" in self.cur:
            try:
                out["gz_rtf"] = float(self.cur["real_time_factor"])
            except ValueError:
                pass
        out["paused"] = self.cur.get("paused") == "true"
        return out


class Gate:
    """Rolling-RTF performance gate, latched on FAIL."""

    def __init__(self, threshold, hold_s, rolling_s):
        self.threshold, self.hold_s, self.rolling_s = threshold, hold_s, rolling_s
        self.samples = collections.deque()      # (host_mono, sim_time)
        self.below_since = None
        self.failed_at = None
        self.min_rtf = None

    def _rate(self, window_s, now):
        pts = [p for p in self.samples if p[0] >= now - window_s]
        if len(pts) < 2 or pts[-1][0] - pts[0][0] < 0.5 * window_s:
            return None
        return (pts[-1][1] - pts[0][1]) / (pts[-1][0] - pts[0][0])

    def update(self, mono, sim_time):
        if self.samples and sim_time < self.samples[-1][1]:   # simulator restarted: never mix two runs
            self.samples.clear()
        self.samples.append((mono, sim_time))
        while self.samples and self.samples[0][0] < mono - max(60.0, self.hold_s + self.rolling_s):
            self.samples.popleft()
        rolling = self._rate(self.rolling_s, mono)
        avg15 = self._rate(15.0, mono)
        if rolling is not None:
            self.min_rtf = rolling if self.min_rtf is None else min(self.min_rtf, rolling)
            if rolling < self.threshold:
                self.below_since = self.below_since if self.below_since is not None else mono
                if self.failed_at is None and mono - self.below_since >= self.hold_s:
                    self.failed_at = mono
            else:
                self.below_since = None
        if self.failed_at is not None:
            state = "FAIL"
        elif rolling is None:
            state = "WARMUP"
        else:
            state = "BELOW_THRESHOLD" if self.below_since is not None else "PASS"
        return rolling, avg15, state


class Host:
    """CPU from /proc/stat deltas, RAM from /proc/meminfo, GPU from nvidia-smi (if present), UAVs from /proc."""

    def __init__(self, proc="/proc", nvidia_smi="nvidia-smi"):
        self.proc, self.nvidia_smi, self.prev = proc, nvidia_smi, None

    def cpu_pct(self):
        try:
            f = [int(x) for x in open(f"{self.proc}/stat").readline().split()[1:]]
        except (OSError, ValueError):
            return None
        idle, total = f[3] + (f[4] if len(f) > 4 else 0), sum(f)
        prev, self.prev = self.prev, (idle, total)
        if prev is None or total == prev[1]:
            return None
        return round(100.0 * (1 - (idle - prev[0]) / (total - prev[1])), 1)

    def ram(self):
        try:
            info = {l.split(":")[0]: int(l.split()[1]) for l in open(f"{self.proc}/meminfo") if ":" in l}
            return (info["MemTotal"] - info["MemAvailable"]) // 1024, info["MemAvailable"] // 1024
        except (OSError, KeyError, ValueError, IndexError):
            return None, None

    def gpu(self):
        try:
            out = subprocess.run([self.nvidia_smi, "--query-gpu=utilization.gpu,memory.used",
                                  "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=5)
            u, m = out.stdout.strip().splitlines()[0].split(",")
            return float(u), float(m)
        except Exception:  # noqa: BLE001  (no GPU or no driver: UNKNOWN, never a failure of the monitor)
            return None, None

    def active_uavs(self):
        n = 0
        for p in os.listdir(self.proc):
            if p.isdigit():
                try:
                    if open(f"{self.proc}/{p}/comm").read().strip() == "arducopter":
                        n += 1
                except OSError:
                    pass
        return n


COLS = ["wall_utc", "sim_time_s", "rtf_instant", "rtf_rolling", "rtf_avg_15s", "rtf_min", "gz_real_time_factor",
        "cpu_pct", "gpu_util_pct", "gpu_mem_mib", "ram_used_mib", "ram_avail_mib", "active_uavs", "gate"]


def fmt(v, nd=3):
    return "" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def run(stream, args, host=None, clock=time.monotonic, wall=time.time):
    host = host or Host()
    parser, gate = StatsParser(), Gate(args.threshold, args.hold_s, args.rolling_s)
    last_row, prev_pt, announced = None, None, False
    status = {}
    with open(args.out, "w", newline="", buffering=1) as fh:
        w = csv.writer(fh)
        fh.write(f"# rtf_monitor start {utc(wall())} threshold {args.threshold} hold_s {args.hold_s} "
                 f"rolling_s {args.rolling_s}\n")
        w.writerow(COLS)
        for line in stream:
            sample = parser.feed(line)
            if sample is None or sample.get("paused"):
                continue
            mono = clock()
            rolling, avg15, state = gate.update(mono, sample["sim_time"])
            if last_row is not None and mono - last_row < args.period:
                continue
            inst = None
            if prev_pt is not None and mono > prev_pt[0] and sample["sim_time"] >= prev_pt[1]:
                inst = (sample["sim_time"] - prev_pt[1]) / (mono - prev_pt[0])
            prev_pt, last_row = (mono, sample["sim_time"]), mono
            used, avail = host.ram()
            gu, gm = host.gpu()
            row = [utc(wall()), fmt(sample["sim_time"]), fmt(inst), fmt(rolling), fmt(avg15), fmt(gate.min_rtf),
                   fmt(sample.get("gz_rtf")), fmt(host.cpu_pct(), 1), fmt(gu, 0), fmt(gm, 0), fmt(used), fmt(avail),
                   host.active_uavs(), state]
            w.writerow(row)
            status = dict(zip(COLS, row))
            if args.status:
                tmp = args.status + ".tmp"
                with open(tmp, "w") as sf:
                    json.dump(status, sf)
                os.replace(tmp, args.status)
            if state == "FAIL" and not announced:
                announced = True
                print(f"PERFORMANCE_GATE FAIL {status['wall_utc']}: rolling RTF below {args.threshold} for "
                      f"{args.hold_s:.0f} s; current {status['rtf_rolling']}, 15 s avg {status['rtf_avg_15s']}, "
                      f"min {status['rtf_min']}, UAVs {status['active_uavs']}, CPU {status['cpu_pct']} %, "
                      f"GPU {status['gpu_util_pct']} %", flush=True)
                if args.fail_file:
                    with open(args.fail_file, "w") as ff:
                        json.dump(status, ff)
        tail = parser.flush()
        if tail is not None and not tail.get("paused"):
            gate.update(clock(), tail["sim_time"])
        fh.write(f"# rtf_monitor end {utc(wall())} gate {'FAIL' if gate.failed_at is not None else 'NOT_FAILED'}\n")
    return 1 if gate.failed_at is not None else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, help="CSV output")
    ap.add_argument("--status", default=None, help="latest row as JSON (atomically replaced)")
    ap.add_argument("--fail-file", default=None, help="written once when the gate first FAILs")
    ap.add_argument("--threshold", type=float, default=0.50)
    ap.add_argument("--hold-s", type=float, default=15.0)
    ap.add_argument("--rolling-s", type=float, default=5.0)
    ap.add_argument("--period", type=float, default=1.0, help="seconds between CSV rows")
    args = ap.parse_args(argv)
    return run(sys.stdin, args)


if __name__ == "__main__":
    sys.exit(main())
