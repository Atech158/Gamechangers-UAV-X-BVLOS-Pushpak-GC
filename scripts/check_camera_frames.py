#!/usr/bin/env python3
"""
Phase 2G live-search pre-mission camera check (runbook RUNBOOK_2G_LIVE_SEARCH_1UAV.md §G3). Read-only.

Listens on the camera port for a bounded time, BEFORE the mission starts (the mission's own receiver uses the same port,
so this must have exited first; the bridge reconnects by itself every second). It sends nothing, to anyone.

PASS requires, for every expected vehicle:
  * at least --min-frames frames, each attributed to that vehicle (uav_id) on exactly its manifest camera topic;
  * the UAVSim camera format: 640 x 480, a non-empty encoding, size == step x height;
  * strictly increasing simulated stamps (the world clock).
Any frame from an unexpected vehicle or topic, or any protocol error, is a FAIL. Output: one JSON object; exit 0 = PASS.

usage: check_camera_frames.py --manifest manifest.json --vehicles 1 [--port 15800] [--seconds 30] [--min-frames 5]
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from typing import Dict, Iterable, List, Mapping

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from uavx.perception.camera_source import FrameReceiver  # noqa: E402

EXPECTED_SIZE = (640, 480)        # UAVSim gimbal camera (manual section 5.2; gimbal_small_3d/model.sdf)


def expected_topics(manifest: Mapping, count: int) -> Dict[str, str]:
    """name -> camera topic for the `count` lowest-index manifest vehicles, read with the mission's own parser."""
    from uavx.flight.uavsim_binding import load_uavsim_manifest
    vehicles = sorted(load_uavsim_manifest(dict(manifest)).vehicles, key=lambda v: v.index)[:count]
    if len(vehicles) != count:
        raise ValueError(f"manifest has {len(vehicles)} vehicle(s), {count} expected")
    return {v.name: v.camera_ros_topic for v in vehicles}


def evaluate(frames: Iterable, expected: Mapping[str, str], min_frames: int, protocol_errors: int = 0) -> Dict:
    per: Dict[str, Dict] = {u: {"topic": t, "frames": 0, "bad_format": 0, "non_increasing": 0, "last_stamp": None}
                            for u, t in expected.items()}
    foreign: List[str] = []
    for f in frames:
        rec = per.get(f.uav_id)
        if rec is None or f.topic != rec["topic"]:
            foreign.append(f"{f.uav_id}:{f.topic}")
            continue
        rec["frames"] += 1
        if (f.width, f.height) != EXPECTED_SIZE or not f.encoding or len(f.data) != f.step * f.height:
            rec["bad_format"] += 1
        if rec["last_stamp"] is not None and f.stamp_s <= rec["last_stamp"]:
            rec["non_increasing"] += 1
        rec["last_stamp"] = f.stamp_s
    problems = []
    for u, r in per.items():
        if r["frames"] < min_frames:
            problems.append(f"{u}: {r['frames']} frame(s), need {min_frames}")
        if r["bad_format"]:
            problems.append(f"{u}: {r['bad_format']} frame(s) not 640x480 / size != step x height / no encoding")
        if r["non_increasing"]:
            problems.append(f"{u}: {r['non_increasing']} stamp(s) not increasing")
    if foreign:
        problems.append(f"{len(foreign)} frame(s) from an unexpected vehicle or topic: {sorted(set(foreign))[:5]}")
    if protocol_errors:
        problems.append(f"{protocol_errors} protocol error(s)")
    return {"verdict": "PASS" if not problems else "FAIL", "problems": problems, "vehicles": per,
            "foreign_frames": len(foreign)}


def collect(receiver: FrameReceiver, seconds: float, enough, poll_s: float = 0.2) -> List:
    """Drain the receiver until `enough(frames)` or the time is up (wall clock; nothing here depends on sim speed)."""
    frames: List = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        frames += receiver.drain()
        if enough(frames):
            break
        time.sleep(poll_s)
    return frames + receiver.drain()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--vehicles", type=int, default=1)
    ap.add_argument("--port", type=int, default=15800)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--min-frames", type=int, default=5)
    a = ap.parse_args(argv)
    expected = expected_topics(json.load(open(a.manifest)), a.vehicles)
    rx = FrameReceiver(port=a.port, queue_per_uav=1000)
    rx.start()
    try:
        counts = lambda fs: all(sum(1 for f in fs if f.uav_id == u) >= a.min_frames for u in expected)  # noqa: E731
        frames = collect(rx, a.seconds, counts)
    finally:
        rx.stop()
    out = evaluate(frames, expected, a.min_frames, rx.protocol_errors)
    out.update(port=a.port, seconds=a.seconds, frames_received=rx.frames_received, frames_dropped=rx.frames_dropped)
    print(json.dumps(out, default=str))
    return 0 if out["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
