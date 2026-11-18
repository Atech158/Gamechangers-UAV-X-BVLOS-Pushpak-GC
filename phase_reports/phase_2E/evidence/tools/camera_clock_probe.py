#!/usr/bin/env python3
"""
Passive probe for the live simulator: receives frames from uavsim_camera_bridge and reads GPS_RAW_INT from the second
MAVLink output of each drone. Transmits nothing to the autopilot. Measures camera rate, image stamp behaviour, stamp to
GPS time offset, GPS message rate and resolution, and (with 2+ drones) GPS time agreement between vehicles.

usage: camera_clock_probe.py <out.json> <wall seconds> <frame port or 0> <udpin:127.0.0.1:14750> [more endpoints...]
"""
import json
import socket
import struct
import sys
import threading
import time

from pymavlink import mavutil

out, duration, port, endpoints = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), sys.argv[4:]
frames, gps, boot, stop = [], {e: [] for e in endpoints}, {e: [] for e in endpoints}, threading.Event()
latest = {}
meta = {}


def recv_exact(conn, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(min(1 << 20, n - len(buf)))
        if not chunk:
            raise ConnectionError
        buf += chunk
    return bytes(buf)


def serve():
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen(4)
    srv.settimeout(1.0)
    while not stop.is_set():
        try:
            conn, _ = srv.accept()
        except socket.timeout:
            continue
        try:
            conn.settimeout(5.0)
            while not stop.is_set():
                size = struct.unpack(">I", recv_exact(conn, 4))[0]
                header = json.loads(recv_exact(conn, size))
                recv_exact(conn, header["size"])
                now = time.monotonic()
                meta.update({k: header[k] for k in ("topic", "width", "height", "encoding", "step", "frame_id", "size")})
                frames.append({"uav": header["uav_id"], "seq": header["seq"], "stamp": header["stamp_s"], "wall": now,
                               "gps": latest.get(endpoints[0])})
        except (ConnectionError, OSError):
            continue


def listen(endpoint):
    conn = mavutil.mavlink_connection(endpoint, source_system=253)
    end = time.monotonic() + duration
    while time.monotonic() < end:
        msg = conn.recv_match(type=["GPS_RAW_INT", "SYSTEM_TIME"], blocking=True, timeout=1.0)
        if msg is None:
            continue
        now = time.monotonic()
        if msg.get_type() == "GPS_RAW_INT":
            gps[endpoint].append((now, msg.time_usec / 1e6))
            latest[endpoint] = msg.time_usec / 1e6
        else:
            boot[endpoint].append((now, msg.time_boot_ms / 1e3, msg.time_unix_usec / 1e6))


threads = [threading.Thread(target=listen, args=(e,), daemon=True) for e in endpoints]
if port:
    threads.append(threading.Thread(target=serve, daemon=True))
for t in threads:
    t.start()
time.sleep(duration + 1.5)
stop.set()

report = {"camera_meta": meta, "frames": len(frames), "endpoints": {}}
for e in endpoints:
    samples = gps[e]
    if len(samples) < 2:
        report["endpoints"][e] = {"samples": len(samples)}
        continue
    wall = samples[-1][0] - samples[0][0]
    sim = samples[-1][1] - samples[0][1]
    steps = [b[1] - a[1] for a, b in zip(samples, samples[1:]) if b[1] != a[1]]
    report["endpoints"][e] = {"gps_samples": len(samples), "wall_s": round(wall, 2), "gps_span_s": round(sim, 3),
                              "rtf": round(sim / wall, 4), "gps_msgs_per_wall_s": round(len(samples) / wall, 2),
                              "gps_time_step_s": {"min": round(min(steps), 4), "max": round(max(steps), 4)} if steps else None,
                              "boot_samples": len(boot[e])}
if frames:
    ff = sorted(frames, key=lambda f: f["wall"])
    wall = ff[-1]["wall"] - ff[0]["wall"]
    stamp_span = ff[-1]["stamp"] - ff[0]["stamp"]
    offsets = [f["gps"] - f["stamp"] for f in ff if f["gps"] is not None]
    report["frame_stats"] = {
        "wall_s": round(wall, 2), "frames_per_wall_s": round(len(ff) / wall, 3) if wall else None,
        "stamp_span_s": round(stamp_span, 3), "frames_per_stamp_s": round(len(ff) / stamp_span, 3) if stamp_span else None,
        "stamp_first": ff[0]["stamp"], "stamp_last": ff[-1]["stamp"],
        "seq_gap": ff[-1]["seq"] - ff[0]["seq"] + 1 - len(ff),
        "stamp_non_monotonic": sum(1 for a, b in zip(ff, ff[1:]) if b["stamp"] <= a["stamp"]),
    }
    if offsets:
        report["gps_minus_stamp_s"] = {"min": round(min(offsets), 3), "max": round(max(offsets), 3),
                                       "first": round(offsets[0], 3), "last": round(offsets[-1], 3)}
if len(endpoints) > 1:
    # GPS time between vehicles, compared on nearly simultaneous wall-clock samples.
    base = gps[endpoints[0]]
    for other in endpoints[1:]:
        diffs = []
        for wall, value in gps[other]:
            near = min(base, key=lambda s: abs(s[0] - wall)) if base else None
            if near and abs(near[0] - wall) < 0.5:
                diffs.append(value - near[1])
        if diffs:
            report.setdefault("gps_vs_first_vehicle_s", {})[other] = {
                "samples": len(diffs), "min": round(min(diffs), 3), "max": round(max(diffs), 3),
                "mean": round(sum(diffs) / len(diffs), 3)}
        b0 = boot[endpoints[0]]
        b1 = boot[other]
        if b0 and b1:
            report.setdefault("boot_ms_difference_s", {})[other] = round(b1[-1][1] - b0[-1][1], 3)
open(out, "w").write(json.dumps(report, indent=2) + "\n")
print(json.dumps(report, indent=2))
