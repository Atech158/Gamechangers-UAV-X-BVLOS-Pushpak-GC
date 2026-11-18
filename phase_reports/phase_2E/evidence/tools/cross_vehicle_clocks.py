#!/usr/bin/env python3
"""
Passive. For each vehicle: GPS_RAW_INT.time_usec, SYSTEM_TIME (boot and unix), and its camera's image stamps, all against
one wall clock. Each series is interpolated at common wall times, so clocks are compared at the same instant.
usage: cross_vehicle_clocks.py <out.json> <wall s> <frame port> <name=udpin:host:port> [...]
"""
import json
import socket
import struct
import sys
import threading
import time

from pymavlink import mavutil

out, duration, port = sys.argv[1], float(sys.argv[2]), int(sys.argv[3])
vehicles = dict(arg.split("=", 1) for arg in sys.argv[4:])
series = {v: {"gps": [], "boot": [], "unix": [], "stamp": []} for v in vehicles}
stop = threading.Event()


def recv_exact(conn, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(min(1 << 20, n - len(buf)))
        if not chunk:
            raise ConnectionError
        buf += chunk
    return bytes(buf)


def client(conn):
    conn.settimeout(10.0)
    try:
        while not stop.is_set():
            size = struct.unpack(">I", recv_exact(conn, 4))[0]
            header = json.loads(recv_exact(conn, size))
            recv_exact(conn, header["size"])
            if header["uav_id"] in series:
                series[header["uav_id"]]["stamp"].append((time.monotonic(), header["stamp_s"]))
    except (ConnectionError, OSError):
        pass


def serve():
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen(8)
    srv.settimeout(1.0)
    while not stop.is_set():
        try:
            conn, _ = srv.accept()
        except socket.timeout:
            continue
        threading.Thread(target=client, args=(conn,), daemon=True).start()


def listen(name, endpoint):
    conn = mavutil.mavlink_connection(endpoint, source_system=253)
    while not stop.is_set():
        msg = conn.recv_match(type=["GPS_RAW_INT", "SYSTEM_TIME"], blocking=True, timeout=1.0)
        if msg is None:
            continue
        now = time.monotonic()
        if msg.get_type() == "GPS_RAW_INT":
            series[name]["gps"].append((now, msg.time_usec / 1e6))
        else:
            series[name]["boot"].append((now, msg.time_boot_ms / 1e3))
            series[name]["unix"].append((now, msg.time_unix_usec / 1e6))


threading.Thread(target=serve, daemon=True).start()
for name, endpoint in vehicles.items():
    threading.Thread(target=listen, args=(name, endpoint), daemon=True).start()
time.sleep(duration)
stop.set()
time.sleep(1.2)


def interp(data, wall):
    if len(data) < 2 or wall < data[0][0] or wall > data[-1][0]:
        return None
    lo, hi = 0, len(data) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if data[mid][0] <= wall:
            lo = mid
        else:
            hi = mid
    (w0, v0), (w1, v1) = data[lo], data[hi]
    return v0 + (v1 - v0) * (wall - w0) / (w1 - w0) if w1 > w0 else v0


def stats(values):
    values = sorted(values)
    return None if not values else {"n": len(values), "min": round(values[0], 3), "median": round(values[len(values) // 2], 3),
                                    "max": round(values[-1], 3)}


names = list(vehicles)
report = {"vehicles": {}, "between_vehicles": {}}
for name in names:
    s = series[name]
    if len(s["boot"]) < 2:
        report["vehicles"][name] = {"samples": len(s["boot"])}
        continue
    w = s["boot"][-1][0] - s["boot"][0][0]
    sim = s["boot"][-1][1] - s["boot"][0][1]
    gaps = [b[1] - a[1] for a, b in zip(s["boot"], s["boot"][1:])]
    report["vehicles"][name] = {
        "rtf": round(sim / w, 4), "last_boot_s": s["boot"][-1][1], "last_unix_s": s["unix"][-1][1],
        "frames": len(s["stamp"]), "stamp_first": s["stamp"][0][1] if s["stamp"] else None,
        "stamp_last": s["stamp"][-1][1] if s["stamp"] else None,
        "largest_telemetry_gap_sim_s": round(max(gaps), 3),
        "gps_minus_boot_s": stats([v - interp(s["boot"], wall) for wall, v in s["gps"] if interp(s["boot"], wall) is not None]),
        "boot_minus_stamp_s": stats([interp(s["boot"], wall) - v for wall, v in s["stamp"] if interp(s["boot"], wall) is not None]),
    }
for other in names[1:]:
    a, b = series[names[0]], series[other]
    row = {}
    for kind in ("boot", "gps", "unix", "stamp"):
        values = []
        for wall, value in b[kind]:
            ref = interp(a[kind], wall)
            if ref is not None:
                values.append(value - ref)
        row[kind] = stats(values)
    report["between_vehicles"][f"{other} minus {names[0]}"] = row
open(out, "w").write(json.dumps(report, indent=2) + "\n")
print(json.dumps(report, indent=2))
