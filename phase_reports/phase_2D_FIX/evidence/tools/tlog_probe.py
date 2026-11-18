"""Read-only: heartbeat and message senders, modes and failsafe text from a raw telemetry log. Usage: tlog_probe.py <tlog>"""
import sys
from collections import Counter
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], robust_parsing=True, dialect="ardupilotmega")
hb, senders, batt, ekf = Counter(), Counter(), Counter(), Counter()
first_last, modes, texts, homes = {}, [], [], []
mode = None
while True:
    x = m.recv_match()
    if x is None:
        break
    t, ts, src = x.get_type(), x._timestamp, (x.get_srcSystem(), x.get_srcComponent())
    senders[src] += 1
    if t == "HEARTBEAT":
        hb[src] += 1
        a = first_last.setdefault(src, [ts, ts]); a[1] = ts
        if src == (1, 1) and x.autopilot == 3:
            cur = (mavutil.mode_string_v10(x), bool(x.base_mode & 128))
            if cur != mode:
                modes.append((round(ts, 1), *cur)); mode = cur
    elif t == "STATUSTEXT" and any(w in x.text for w in ("Fail", "fail", "Dead", "RTL", "Arming", "Disarm", "EKF3 IMU0 stopped")):
        texts.append((round(ts, 1), x.severity, x.text))
    elif t == "HOME_POSITION":
        homes.append((round(ts, 1), round(x.y, 2), round(x.x, 2)))
    elif t == "SYS_STATUS":
        batt[(x.battery_remaining, round(x.voltage_battery / 1000, 2))] += 1
    elif t == "EKF_STATUS_REPORT":
        ekf[hex(x.flags)] += 1
print("Heartbeat counts by sender:", dict(hb))
print("Heartbeat first/last time by sender:", {k: [round(v[0], 1), round(v[1], 1)] for k, v in first_last.items()})
print("Message senders:", dict(senders))
print("Mode and armed transitions:", modes)
print("Failsafe, arming text:", texts)
print("HOME_POSITION (time, east, north):", homes)
print("SYS_STATUS (remaining, V):", dict(batt))
print("EKF_STATUS flags:", dict(ekf))
