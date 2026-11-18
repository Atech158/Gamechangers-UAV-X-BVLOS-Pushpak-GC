"""Read-only: does each candidate time source follow simulated time or wall time? From a raw telemetry log."""
import sys
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], robust_parsing=True, dialect="ardupilotmega")
first, last = {}, {}
while True:
    x = m.recv_match()
    if x is None:
        break
    t = x.get_type()
    if x.get_srcSystem() != 1 or x.get_srcComponent() != 1:
        continue
    if t == "LOCAL_POSITION_NED":
        k, v = "boot_ms(LOCAL_POSITION_NED)", x.time_boot_ms / 1e3
    elif t == "GPS_RAW_INT" and x.fix_type >= 3:
        k, v = "GPS_RAW_INT.time_usec", x.time_usec / 1e6
    elif t == "SYSTEM_TIME" and x.time_unix_usec:
        k, v = "SYSTEM_TIME.time_unix_usec", x.time_unix_usec / 1e6
    else:
        continue
    first.setdefault(k, (x._timestamp, v))
    last[k] = (x._timestamp, v)
base = None
for k in first:
    dw, dv = last[k][0] - first[k][0], last[k][1] - first[k][1]
    print(f"{k:32} first={first[k][1]:.3f} span={dv:10.1f} s over {dw:8.1f} s wall  rate={dv/dw:.4f}")
