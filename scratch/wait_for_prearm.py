import time
from pymavlink import mavutil

print("Connecting to UAV 0...")
conn = mavutil.mavlink_connection('udpin:127.0.0.1:14650')
conn.wait_heartbeat(timeout=10)
sysid = conn.target_system if conn.target_system != 0 else 1
compid = conn.target_component if conn.target_component != 0 else 1

conn.mav.request_data_stream_send(
    sysid, compid,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)

conn.set_mode('GUIDED')
time.sleep(1)

print("\nWaiting for pre-arm checks to pass (polling normal ARM every 3s)...")
start = time.time()
armed = False

while time.time() - start < 120:
    # Send normal ARM
    conn.mav.command_long_send(
        sysid, compid,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1, 0, 0, 0, 0, 0, 0
    )
    
    t_wait = time.time() + 3
    while time.time() < t_wait:
        msg = conn.recv_match(type=['COMMAND_ACK', 'STATUSTEXT', 'HEARTBEAT'], blocking=True, timeout=0.5)
        if msg:
            if msg.get_type() == 'STATUSTEXT':
                print(f"  [{time.strftime('%H:%M:%S')}] STATUSTEXT: {msg.text}")
            elif msg.get_type() == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                if msg.result == 0:
                    print(f"  [{time.strftime('%H:%M:%S')}] ARM ACCEPTED (result=0)! Pre-arm checks PASSED!")
                    armed = True
                    break
                else:
                    print(f"  [{time.strftime('%H:%M:%S')}] ARM rejected (result={msg.result})")
            elif msg.get_type() == 'HEARTBEAT':
                if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                    print(f"  [{time.strftime('%H:%M:%S')}] Heartbeat indicates ARMED!")
                    armed = True
                    break
    if armed:
        break

if armed:
    print("\nSending TAKEOFF 10.0m...")
    conn.mav.command_long_send(
        sysid, compid,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0,
        10.0
    )
    for _ in range(5):
        msg = conn.recv_match(type=['COMMAND_ACK', 'STATUSTEXT'], blocking=True, timeout=2)
        if msg:
            if msg.get_type() == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                print(f"  TAKEOFF ACK: result={msg.result}")
                break
            elif msg.get_type() == 'STATUSTEXT':
                print(f"  STATUSTEXT: {msg.text}")
                
    print("\nMonitoring ascent for 30s...")
    t_end = time.time() + 30
    while time.time() < t_end:
        msg = conn.recv_match(type=['LOCAL_POSITION_NED'], blocking=True, timeout=1)
        if msg:
            print(f"  Alt: {-msg.z:.2f}m | Vz: {msg.vz:.2f}m/s | ENU: ({msg.y:.1f}, {msg.x:.1f})")
        time.sleep(1)
else:
    print("\nPre-arm checks did not pass within timeout.")
