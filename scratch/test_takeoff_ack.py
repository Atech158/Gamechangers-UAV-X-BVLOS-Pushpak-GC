import sys
import time
from pymavlink import mavutil

print("Connecting to UAV 0 at udpin:127.0.0.1:14650...")
conn = mavutil.mavlink_connection('udpin:127.0.0.1:14650')
conn.wait_heartbeat(timeout=10)
print(f"Heartbeat received from sysid {conn.target_system}, compid {conn.target_component}")

# Request streams
conn.mav.request_data_stream_send(
    conn.target_system, conn.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1
)

# Set GUIDED mode
print("Setting mode to GUIDED...")
conn.set_mode('GUIDED')
time.sleep(1)

# Check telemetry
pos = conn.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=5)
if pos:
    print(f"GLOBAL_POSITION_INT: alt (AMSL mm)={pos.alt}, relative_alt (mm)={pos.relative_alt}")

# Arm with force parameter 21196
print("Sending FORCE-ARM command (param2=21196)...")
conn.mav.command_long_send(
    conn.target_system, conn.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    1, 21196, 0, 0, 0, 0, 0
)

# Wait for ARM ack
for _ in range(5):
    ack = conn.recv_match(type='COMMAND_ACK', blocking=True, timeout=2)
    if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
        print(f"ACK for ARM: result={ack.result} (0=ACCEPTED)")
        break

# Poll heartbeat to check if armed
hb = conn.recv_match(type='HEARTBEAT', blocking=True, timeout=3)
if hb:
    armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    print(f"Vehicle armed status: {armed}")

# Now test TAKEOFF
print("\n--- Testing MAV_CMD_NAV_TAKEOFF with param7=10.0 ---")
conn.mav.command_long_send(
    conn.target_system, conn.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
    0,
    0, 0, 0, 0, 0, 0,
    10.0
)

t_end = time.time() + 5
while time.time() < t_end:
    msg = conn.recv_match(type=['COMMAND_ACK', 'STATUSTEXT'], blocking=True, timeout=1)
    if msg:
        if msg.get_type() == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
            print(f"Got TAKEOFF ACK: result={msg.result} (0=ACCEPTED, 4=FAILED, 2=DENIED)")
        elif msg.get_type() == 'STATUSTEXT':
            print(f"STATUSTEXT: {msg.text}")

print("\nDone testing.")
