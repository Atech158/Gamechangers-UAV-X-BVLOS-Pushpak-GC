import sys
import time
from pymavlink import mavutil

print("=== CLEAN ARDUPILOT TAKEOFF & FLIGHT TEST ===")
print("Connecting to UAV 0 at udpin:127.0.0.1:14650...")
conn = mavutil.mavlink_connection('udpin:127.0.0.1:14650')
hb = conn.wait_heartbeat(timeout=15)
sysid = conn.target_system if conn.target_system != 0 else 1
compid = conn.target_component if conn.target_component != 0 else 1
print(f"Connected to sysid {sysid}, compid {compid}")

# Request telemetry streams
conn.mav.request_data_stream_send(
    sysid, compid,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)

# Step 1: Wait for EKF and sensors to stabilize (warmup ~10s)
print("\n[STEP 1] Waiting for EKF stabilization and telemetry...")
warmup_end = time.time() + 15
while time.time() < warmup_end:
    msg = conn.recv_match(type=['STATUSTEXT', 'GLOBAL_POSITION_INT', 'LOCAL_POSITION_NED'], blocking=True, timeout=1)
    if msg:
        mtype = msg.get_type()
        if mtype == 'STATUSTEXT':
            print(f"  [STATUSTEXT] {msg.text}")
        elif mtype == 'GLOBAL_POSITION_INT':
            print(f"  [GLOBAL_POS] alt_amsl={msg.alt/1000.0:.2f}m, rel_alt={msg.relative_alt/1000.0:.2f}m")
        elif mtype == 'LOCAL_POSITION_NED':
            print(f"  [LOCAL_NED] x={msg.x:.2f}, y={msg.y:.2f}, z={msg.z:.2f} (alt={-msg.z:.2f}m)")
            break

# Step 2: Switch to GUIDED
print("\n[STEP 2] Setting mode to GUIDED...")
conn.set_mode('GUIDED')
time.sleep(2)

# Step 3: Normal Arming (force=False)
print("\n[STEP 3] Arming motors (normal arming, force=False)...")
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
        if msg.get_type() == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            print(f"  ACK for ARM: result={msg.result} (0=ACCEPTED, 4=FAILED)")
            if msg.result == 0:
                armed = True
                break
        elif msg.get_type() == 'STATUSTEXT':
            print(f"  [STATUSTEXT] {msg.text}")
        elif msg.get_type() == 'HEARTBEAT':
            if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                armed = True
                break

print(f"Arming Result: armed={armed}")

# Step 4: Takeoff Command
print("\n[STEP 4] Sending Takeoff Command (target_altitude=10.0m)...")
conn.mav.command_long_send(
    sysid, compid,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
    0,
    0, 0, 0, 0, 0, 0,
    10.0
)

# Wait for ACK
for _ in range(5):
    msg = conn.recv_match(type=['COMMAND_ACK', 'STATUSTEXT'], blocking=True, timeout=2)
    if msg:
        if msg.get_type() == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
            print(f"  ACK for TAKEOFF: result={msg.result} (0=ACCEPTED, 4=FAILED)")
            break
        elif msg.get_type() == 'STATUSTEXT':
            print(f"  [STATUSTEXT] {msg.text}")

# Step 5: Monitor ascent for 15 seconds
print("\n[STEP 5] Monitoring ascent...")
t_end = time.time() + 20
while time.time() < t_end:
    msg = conn.recv_match(type=['LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT'], blocking=True, timeout=1)
    if msg:
        if msg.get_type() == 'LOCAL_POSITION_NED':
            print(f"  Altitude: {-msg.z:.2f} m | Vz: {msg.vz:.2f} m/s | Pos: ({msg.y:.2f}, {msg.x:.2f})")
        time.sleep(0.5)

print("\n=== TEST COMPLETED ===")
