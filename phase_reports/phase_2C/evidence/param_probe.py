"""Read-only parameter probe (PARAM_REQUEST_READ only)."""
import sys, time
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], source_system=250)
m.wait_heartbeat(timeout=30)
names = sys.argv[2:]
for n in names:
    m.mav.param_request_read_send(m.target_system, 1, n.encode(), -1)
got, end = {}, time.time() + 8
while time.time() < end and len(got) < len(names):
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
    if msg and msg.param_id in names:
        got[msg.param_id] = msg.param_value
for n in names:
    v = got.get(n)
    print(f"{n:18s} = {int(v) if v is not None and float(v).is_integer() else v}" + (f"  (0x{int(v) & 0xffffffff:08x})" if v and n.endswith('_ID') else ""))
