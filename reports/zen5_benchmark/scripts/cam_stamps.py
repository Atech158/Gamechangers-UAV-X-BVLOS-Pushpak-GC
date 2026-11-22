#!/usr/bin/env python3
"""Read-only camera-rate check (runs inside the UAVSim container, ROS 2 Humble).

usage: cam_stamps.py <N> <wall seconds> <out json>
Subscribes to /ardupilot_iris_gimbal_<i>/gimbal_cam/image_raw for i < N and records, per frame, the
header stamp (simulated time) and the wall arrival time. Reports frames per SIMULATED second
(expected 10 Hz), stamp gaps (> 0.15 s = at least one missing 0.1 s frame), duplicate or decreasing
stamps, resolution and encoding. Publishes nothing.
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

N, SECS, OUT = int(sys.argv[1]), float(sys.argv[2]), sys.argv[3]
EXPECTED_HZ, PERIOD = 10.0, 0.1


class Cam(Node):
    def __init__(self):
        super().__init__("pushpak_cam_rate_probe")
        self.rec = {i: [] for i in range(N)}
        self.meta = {}
        for i in range(N):
            self.create_subscription(Image, f"/ardupilot_iris_gimbal_{i}/gimbal_cam/image_raw",
                                     lambda m, i=i: self.cb(i, m), qos_profile_sensor_data)

    def cb(self, i, m):
        self.rec[i].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.monotonic()))
        if i not in self.meta:
            b = bytes(m.data); smp = b[::97]
            mu = sum(smp) / len(smp); sd = (sum((x - mu) ** 2 for x in smp) / len(smp)) ** 0.5
            try:
                if m.encoding in ("rgb8", "bgr8"):
                    px = b if m.encoding == "rgb8" else bytes(v for k in range(0, len(b), 3) for v in (b[k + 2], b[k + 1], b[k]))
                    with open(f"{OUT}.v{i}.ppm", "wb") as f:
                        f.write(f"P6 {m.width} {m.height} 255\n".encode()); f.write(px[:m.width * m.height * 3])
            except Exception:
                pass
            self.content = getattr(self, "content", {}); self.content[i] = {"pixel_mean": round(mu, 1), "pixel_std": round(sd, 1),
                                                                         "distinct_values_sampled": len(set(smp))}
            self.meta[i] = {"width": m.width, "height": m.height, "encoding": m.encoding, "step": m.step,
                            "bytes": len(m.data), "size_ok": len(m.data) == m.step * m.height}


rclpy.init()
n = Cam()
t0 = time.monotonic()
while time.monotonic() - t0 < SECS:
    rclpy.spin_once(n, timeout_sec=0.1)
res = {"wall_s": round(time.monotonic() - t0, 1), "expected_hz_sim": EXPECTED_HZ, "vehicles": {}}
for i, r in n.rec.items():
    st = [s for s, _ in r]
    d = {"frames": len(r), **n.meta.get(i, {})}
    if len(st) >= 2:
        span = st[-1] - st[0]
        diffs = [b - a for a, b in zip(st, st[1:])]
        wall = r[-1][1] - r[0][1]
        d.update({"sim_span_s": round(span, 3), "wall_span_s": round(wall, 2),
                  "fps_sim": round((len(st) - 1) / span, 3) if span > 0 else None,
                  "fps_wall": round((len(st) - 1) / wall, 3) if wall > 0 else None,
                  "expected_frames_in_span": int(round(span / PERIOD)) + 1,
                  "missing_frames_est": max(0, int(round(span / PERIOD)) + 1 - len(st)),
                  "gaps_gt_0p15s": sum(1 for x in diffs if x > 0.15),
                  "max_gap_s": round(max(diffs), 3),
                  "dup_or_decreasing": sum(1 for x in diffs if x <= 0)})
    d.update(getattr(n, "content", {}).get(i, {}))
    res["vehicles"][i] = d
json.dump(res, open(OUT, "w"), indent=1)
print(json.dumps({i: {k: v.get(k) for k in ("frames", "fps_sim", "fps_wall", "missing_frames_est", "width",
                                             "height")} for i, v in res["vehicles"].items()}))
n.destroy_node(); rclpy.shutdown()
