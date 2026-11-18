"""Speed in one UTC window of a tlog. Usage: stagec_window.py <tlog> <HH:MM:SS> <HH:MM:SS>"""
import calendar, math, sys, time
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], dialect="ardupilotmega")
day = None; rows = []
while True:
    msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=False)
    if msg is None: break
    if msg.get_srcSystem() == 1 and -msg.z > 0.5:
        ts = time.strftime("%H:%M:%S", time.gmtime(msg._timestamp))
        if sys.argv[2] <= ts <= sys.argv[3]: rows.append(math.hypot(msg.vx, msg.vy))
print(f"window {sys.argv[2]}..{sys.argv[3]} airborne samples {len(rows)} max_h={max(rows):.3f} >5.0:{sum(r>5.0 for r in rows)} >5.1:{sum(r>5.1 for r in rows)}")
