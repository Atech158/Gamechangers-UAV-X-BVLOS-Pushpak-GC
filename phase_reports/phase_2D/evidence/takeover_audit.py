"""After the operator's LAND: count every message the companion (sysid 255 via MAVProxy) sent to the vehicle."""
import collections, sys, time
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], dialect="ardupilotmega")
land_t = None; last_sp = None; after = collections.Counter(); before = collections.Counter(); final = None
while True:
    msg = m.recv_match(blocking=False)
    if msg is None: break
    t = msg.get_type()
    if t == "HEARTBEAT" and msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1 and m.flightmode == "LAND" and land_t is None:
        land_t = msg._timestamp
    if t in ("SET_POSITION_TARGET_LOCAL_NED", "COMMAND_LONG", "COMMAND_INT", "SET_MODE", "PARAM_SET") and msg.get_srcSystem() != 1:
        key = t + (f":{msg.command}" if hasattr(msg, "command") else "")
        (after if land_t else before)[key] += 1
        if land_t and t == "SET_POSITION_TARGET_LOCAL_NED": last_sp = msg._timestamp
        if land_t: print("after LAND:", time.strftime("%H:%M:%S", time.gmtime(msg._timestamp)), f"+{msg._timestamp-land_t:.1f}s", key, "src", msg.get_srcSystem())
print("LAND first seen", time.strftime("%H:%M:%S", time.gmtime(land_t)))
print("uplink before LAND:", dict(before)); print("uplink after LAND:", dict(after))
