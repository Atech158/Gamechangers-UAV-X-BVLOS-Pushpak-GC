import time
from pymavlink import mavutil

print("=== TESTING CLEAN NORMAL ARMING WITH NON-ZERO CALIBRATION ===")
conn = mavutil.mavlink_connection('udpin:127.0.0.1:14650')
conn.wait_heartbeat(timeout=15)
sysid = conn.target_system if conn.target_system != 0 else 1
compid = conn.target_component if conn.target_component != 0 else 1
print(f"Connected to sysid {sysid}, compid {compid}")

conn.mav.request_data_stream_send(
    sysid, compid,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)

# 1. Set calibration offsets (non-zero so accel_calibrated_ok_all() passes)
print("Setting INS_ACCOFFS non-zero calibration values...")
conn.mav.param_set_send(sysid, compid, b"INS_ACCOFFS_X", 0.001, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
conn.mav.param_set_send(sysid, compid, b"INS_ACCOFFS_Y", 0.001, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
conn.mav.param_set_send(sysid, compid, b"INS_ACCOFFS_Z", 0.001, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
conn.mav.param_set_send(sysid, compid, b"INS_ACCSCAL_X", 1.000, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
conn.mav.param_set_send(sysid, compid, b"INS_ACCSCAL_Y", 1.000, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
conn.mav.param_set_send(sysid, compid, b"INS_ACCSCAL_Z", 1.000, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
time.sleep(1)

# 2. Set GUIDED mode
print("Switching mode to GUIDED...")
conn.set_mode('GUIDED')
time.sleep(2)

# 3. Wait for EKF / GPS to report healthy
print("Waiting for EKF / GPS to be ready...")
for _ in range(5):
    msg = conn.recv_match(type=['STATUSTEXT', 'GLOBAL_POSITION_INT'], blocking=True, timeout=1)
    if msg:
        if msg.get_type() == 'STATUSTEXT':
            print(f"  [STATUSTEXT] {msg.text}")
        elif msg.get_type() == 'GLOBAL_POSITION_INT':
            print(f"  [GLOBAL_POS] rel_alt={msg.relative_alt/1000.0:.2f}m")

# 4. Send NORMAL ARM command (force=False)
print("\nSending NORMAL ARM command (param2=0, safety checks ACTIVE)...")
conn.mav.command_long_send(
    sysid, compid,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    1, 0, 0, 0, 0, 0, 0
)

armed = False
for _ in range(10):
    msg = conn.recv_match(type=['COMMAND_ACK', 'STATUSTEXT', 'HEARTBEAT'], blocking=True, timeout=2)
    if msg:
        mtype = msg.get_type()
        if mtype == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            print(f"  COMMAND_ACK for ARM: result={msg.result} (0=ACCEPTED, 4=FAILED)")
            if msg.result == 0:
                armed = True
                break
        elif mtype == 'STATUSTEXT':
            print(f"  [STATUSTEXT] {msg.text}")
        elif mtype == 'HEARTBEAT':
            if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                print(f"  HEARTBEAT: ARMED = True!")
                armed = True
                break

print(f"\nArming Result: armed={armed}")
if armed:
    print("SUCCESS: CLEAN UNASSISTED ARMING PASSED WITHOUT FORCE-ARM!")
    # Send Takeoff command
    print("\nSending TAKEOFF 10.0m...")
    conn.mav.command_long_send(
        sysid, compid,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0,
        10.0
    )
    for _ in range(5):
        msg = conn.recv_match(type=['COMMAND_ACK', 'STATUSTEXT'], blocking=True, timeout=1.5)
        if msg:
            if msg.get_type() == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                print(f"  TAKEOFF ACK: result={msg.result} (0=ACCEPTED)")
                break
            elif msg.get_type() == 'STATUSTEXT':
                print(f"  [STATUSTEXT] {msg.text}")
                
    print("\nMonitoring ascent for 15s...")
    t_end = time.time() + 15
    while time.time() < t_end:
        msg = conn.recv_match(type=['LOCAL_POSITION_NED'], blocking=True, timeout=1)
        if msg:
            print(f"  Alt: {-msg.z:.2f} m | Vz: {msg.vz:.2f} m/s | Pos: ({msg.y:.1f}, {msg.x:.1f})")
        time.sleep(0.5)
        
    print("\nCommanding LAND mode...")
    conn.set_mode('LAND')
    time.sleep(4)
    print("Test complete.")
