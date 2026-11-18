#!/usr/bin/env python3
"""
Scores the S3 live test after the run. The expected plates come from the test-only scenario and seed; the stack never sees
this file. usage: score_s3.py <S3 dir> <expected json>
"""
import csv
import glob
import json
import math
import re
import sys

s3, expected_path = sys.argv[1], sys.argv[2]
expected = {e["marker"]: e for e in json.load(open(expected_path))}
summary_path = glob.glob(f"{s3}/run/**/reporting/reporting_summary.json", recursive=True)[0]
summary = json.load(open(summary_path))
events = [json.loads(line) for line in open(summary_path.replace("reporting_summary.json", "reporting_events.jsonl"))]
end_s = summary["clock_now_s"]
targets = {t["marker_id"]: t for t in summary["targets"]["targets"]}
detections = {e["marker_id"]: e for e in events if e["event"] == "TargetDetection"}
timings = {t["detection_id"]: t for t in summary["detection_to_gcs"]["timings"]}

print(f"clock at end of run: {end_s:.1f} s simulated")
print("camera:", json.dumps(summary["camera"]))
print("link:", json.dumps(summary["link"]))
print("coverage:", json.dumps(summary["coverage"]))
print("detection_to_gcs:", {k: v for k, v in summary["detection_to_gcs"].items() if k != "timings"})
print()
print("marker appear_s detected_s after_appear_s err_first_m err_refined_m conf side_px off_nadir area_surveyed status latency_s")
errors = []
for marker, e in sorted(expected.items()):
    plate = e["plate_enu"]
    d = detections.get(marker)
    if d is None:
        should = e["appear_s"] <= end_s
        print(f"{marker:>6} {e['appear_s']:>8} {'-':>10}  NOT DETECTED ({'MISSED: it existed' if should else 'correct: did not exist yet'})")
        continue
    t = targets[marker]
    first = math.dist(d["estimated_enu"], plate)
    refined = math.dist(t["estimated_enu"], plate)
    errors.append(refined)
    at = d["detected_at"]["seconds"]
    timing = timings.get(d["detection_id"], {})
    phantom = "  PHANTOM: detected before it existed" if at < e["appear_s"] else ""
    print(f"{marker:>6} {e['appear_s']:>8} {at:>10.2f} {at - e['appear_s']:>14.2f} {first:>11.2f} {refined:>13.2f} {d['confidence']:>5} "
          f"{d['details']['marker_side_px']:>7} {d['details']['off_nadir_deg']!s:>9} {t['area_previously_surveyed']!s:>13} "
          f"{timing.get('status')} {timing.get('latency_s')}{phantom}")
wrong = sorted(set(detections) - set(expected))
print("\nmarker ids outside the scenario:", wrong)
if errors:
    print(f"refined position error: max {max(errors):.2f} m, mean {sum(errors) / len(errors):.2f} m, n={len(errors)}")
same = [d for d in detections.values()]
if same:
    d = same[0]["details"]
    print("sample pose:", d["uav_enu"], "yaw", d["uav_yaw_deg"], "pixel", d["pixel_center"])

try:
    console = open(f"{s3}/06_roi_spawner_console.txt").read()
    print("\nspawner console vs prediction from the seed:")
    for t_s, name in re.findall(r"sim t = (\d+) s, spawned (\S+)", console):
        print(f"  t={t_s}  {name}")
except OSError:
    print("no spawner console captured")

gaps = []
last = None
with open(f"{s3}/03_clock_timeline.csv") as f:
    for row in csv.DictReader(f):
        if row["type"] == "SYS" and row["time_boot_s"]:
            boot = float(row["time_boot_s"])
            if last is not None and boot - last > 1.0:
                gaps.append((round(last, 1), round(boot, 1)))
            last = boot
print("\ntelemetry gaps over 1 simulated second on the second MAVLink output:", gaps)
