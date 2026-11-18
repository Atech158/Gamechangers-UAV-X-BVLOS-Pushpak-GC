#!/usr/bin/env python3
"""Passive: logs each GPS_RAW_INT.time_usec / SYSTEM_TIME / fix type next to wall time, as CSV.
usage: clock_timeline.py <out.csv> <wall seconds> <udpin endpoint>"""
import sys
import time

from pymavlink import mavutil

out, duration, endpoint = sys.argv[1], float(sys.argv[2]), sys.argv[3]
conn = mavutil.mavlink_connection(endpoint, source_system=253)
end = time.monotonic() + duration
with open(out, "w") as f:
    f.write("wall,type,time_usec_s,fix,time_boot_s,unix_s\n")
    while time.monotonic() < end:
        msg = conn.recv_match(type=["GPS_RAW_INT", "SYSTEM_TIME", "MOUNT_STATUS", "GIMBAL_DEVICE_ATTITUDE_STATUS",
                                    "MOUNT_ORIENTATION"], blocking=True, timeout=1.0)
        if msg is None:
            continue
        now = round(time.monotonic(), 3)
        kind = msg.get_type()
        if kind == "GPS_RAW_INT":
            f.write(f"{now},GPS,{msg.time_usec / 1e6:.3f},{msg.fix_type},,\n")
        elif kind == "SYSTEM_TIME":
            f.write(f"{now},SYS,,,{msg.time_boot_ms / 1e3:.3f},{msg.time_unix_usec / 1e6:.3f}\n")
        else:
            f.write(f"{now},{kind},,,,{msg.to_dict()}\n")
        f.flush()
