import time
from pymavlink import mavutil

print("=== TESTING INS_USE2 PARAMETER FIX ===")
conn = mavutil.mavlink_connection('udpin:127.0.0.1:14650')
conn.wait_heartbeat(timeout=10)
sysid = conn.target_system if conn.target_system != 0 else 1
compid = conn.target_component if conn.target_component != 0 else 1
print(f"Connected to sysid {sysid}")

# Request streams
conn.mav.request_data_stream_send(
    sysid, compid,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)

# 1. Read current INS_USE2
print("Requesting param INS_USE2...")
conn.mav.param_request_read_send(
    sysid, compid,
    b"INS_USE2", -1
)
time.sleep(1)
while True:
    msg = conn.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
    if not msg:
        break
    p_id = msg.param_id
    if isinstance(p_id, bytes):
        p_id = p_id.decode('utf-8', errors='ignore').strip('\x00')
    print(f"  Current {p_id} = {msg.param_value}")
    if p_id == "INS_USE2":
        break

# 2. Set INS_USE2 = 0 and INS_USE3 = 0
print("\nSetting INS_USE2 = 0...")
conn.mav.param_set_send(
    sysid, compid,
    b"INS_USE2", 0.0,
    mavutil.mavlink.MAV_PARAM_TYPE_REAL32
)
time.sleep(0.5)

print("Setting INS_USE3 = 0...")
conn.mav.param_set_send(
    sysid, compid,
    b"INS_USE3", 0.0,
    mavutil.mavlink.MAV_PARAM_TYPE_REAL32
)
time.sleep(1)

# Set GUIDED mode
print("\nSwitching to GUIDED mode...")
conn.set_mode('GUIDED')
time.sleep(2)

# 3. Try NORMAL ARMING (force=False)
print("\nSending NORMAL ARM command (param2=0, pre-arm checks ACTIVE)...")
conn.mav.command_long_send(
    sysid, compid,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    1, 0, 0, 0, 0, 0, 0
)

# Listen for ACK and STATUSTEXT
armed = False
for _ in range(8):
    msg = conn.recv_match(type=['COMMAND_ACK', 'STATUSTEXT', 'HEARTBEAT'], blocking=True, timeout=1.5)
    if msg:
        mtype = msg.get_type()
        if mtype == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            print(f"  ACK for ARM: result={msg.result} (0=ACCEPTED, 4=FAILED)")
            if msg.result == 0:
                armed = True
        elif mtype == 'STATUSTEXT':
            print(f"  STATUSTEXT: {msg.text}")
        elif mtype == 'HEARTBEAT':
            if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                print(f"  HEARTBEAT: ARMED = True!")
                armed = True

print(f"\nFinal Arming Status: armed={armed}")
if armed:
    print("SUCCESS: Normal arming PASSED with safety checks enabled!")
    # Disarm cleanly
    conn.mav.command_long_send(sysid, compid, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
    print("Disarmed cleanly.")
else:
    print("Still failed. Check STATUSTEXT above.")
