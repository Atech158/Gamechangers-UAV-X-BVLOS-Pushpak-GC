import time
from pymavlink import mavutil

conn = mavutil.mavlink_connection('udpin:127.0.0.1:14650')
hb = conn.wait_heartbeat(timeout=10)
sysid = conn.target_system if conn.target_system != 0 else 1
compid = conn.target_component if conn.target_component != 0 else 1

conn.mav.request_data_stream_send(
    sysid, compid,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)

start = time.time()
while time.time() - start < 6:
    msg = conn.recv_match(blocking=True, timeout=1.0)
    if msg:
        mtype = msg.get_type()
        if mtype == 'LOCAL_POSITION_NED':
            print(f"LOCAL_POSITION_NED: x={msg.x:.2f}, y={msg.y:.2f}, z={msg.z:.2f} (alt={-msg.z:.2f}m), vz={msg.vz:.2f}")
        elif mtype == 'GLOBAL_POSITION_INT':
            print(f"GLOBAL_POSITION_INT: relative_alt={msg.relative_alt/1000.0:.2f}m, vx={msg.vx/100.0:.2f}, vy={msg.vy/100.0:.2f}, vz={msg.vz/100.0:.2f}")
        elif mtype == 'HEARTBEAT':
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            print(f"HEARTBEAT: armed={armed}, custom_mode={msg.custom_mode}")
