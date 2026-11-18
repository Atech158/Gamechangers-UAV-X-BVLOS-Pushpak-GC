"""Phase 2C PASSIVE MAVLink monitor (evidence only). Binds the vehicle's SECOND output
(manifest endpoints.extra_out) and never transmits. Logs mode/arm transitions, COMMAND_ACKs,
STATUSTEXT, and a 1 Hz position + autopilot boot time (sim time, lock-step) vs wall clock."""
import sys
import time

from pymavlink import mavutil

ep, out_path, seconds = sys.argv[1], sys.argv[2], float(sys.argv[3])
m = mavutil.mavlink_connection(ep)
t0 = time.time()
last_mode = last_armed = None
last_pos = 0.0
with open(out_path, "a", buffering=1) as f:
    def log(s):
        f.write(f"{time.strftime('%H:%M:%S')} wall+{time.time()-t0:7.1f}s {s}\n")
    log(f"passive monitor on {ep}; no messages are sent")
    while time.time() - t0 < seconds:
        msg = m.recv_match(blocking=True, timeout=1.0)
        if not msg or msg.get_srcSystem() != 1:
            continue
        t = msg.get_type()
        if t == "HEARTBEAT" and msg.get_srcComponent() == 1:
            mode, armed = m.flightmode, bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if (mode, armed) != (last_mode, last_armed):
                log(f"MODE={mode} ARMED={armed}")
                last_mode, last_armed = mode, armed
        elif t == "COMMAND_ACK":
            log(f"COMMAND_ACK command={msg.command} result={msg.result}")
        elif t == "STATUSTEXT":
            log(f"STATUSTEXT {msg.text}")
        elif t == "LOCAL_POSITION_NED" and time.time() - last_pos >= 1.0:
            last_pos = time.time()
            log(f"sim_t={msg.time_boot_ms/1000:8.1f}s ENU=({msg.y:8.2f},{msg.x:8.2f},{-msg.z:6.2f}) "
                f"v=({msg.vy:5.2f},{msg.vx:5.2f},{-msg.vz:5.2f})")
    log("monitor end")
