"""Phase 2D READ-ONLY probe: reads INS/SIM/WP parameters and watches pre-arm health. Sends only
PARAM_REQUEST_READ. Never arms, never writes a parameter. Usage: probe.py <endpoint> <seconds>"""
import json, sys, time
sys.path.insert(0, "/home/azureuser/uavx-project/src")
from pymavlink import mavutil
from uavx.flight.accel_preflight import diagnose_accel_calibration
ep, secs = sys.argv[1], float(sys.argv[2])
m = mavutil.mavlink_connection(ep, source_system=250)
hb = m.wait_heartbeat(timeout=60)
print(f"heartbeat sysid={m.target_system} mode={m.flightmode} armed={bool(m.motors_armed())}")
names = ["SIM_IMU_COUNT", "INS_ENABLE_MASK", "INS_USE", "INS_USE2", "INS_USE3", "INS_ACC_ID", "INS_ACC2_ID", "INS_ACC3_ID",
         "ARMING_SKIPCHK", "WP_SPD", "WP_SPD_UP", "WP_SPD_DN", "SIM_ACC2_BIAS_X", "SIM_ACC1_BIAS_X", "FS_GCS_ENABLE", "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT", "FS_EKF_ACTION", "FS_DR_ENABLE", "FENCE_ENABLE"]
for p in ("INS_ACC", "INS_ACC2", "INS_ACC3"):
    names += [f"{p}OFFS_{a}" for a in "XYZ"] + [f"{p}SCAL_{a}" for a in "XYZ"]
vals = {}
for n in names:
    for _ in range(3):
        m.mav.param_request_read_send(m.target_system, 1, n.encode(), -1)
        end = time.time() + 8
        while time.time() < end and n not in vals:
            r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if r:
                vals[r.param_id] = r.param_value
        if n in vals:
            break
print(json.dumps(vals, indent=1, sort_keys=True))
d = diagnose_accel_calibration(vals)
print("diagnosis:", d)
PRE = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
t0, healthy_at, last_text = time.time(), None, set()
last_boot = None
while time.time() - t0 < secs:
    r = m.recv_match(type=["SYS_STATUS", "STATUSTEXT", "SYSTEM_TIME", "ATTITUDE"], blocking=True, timeout=1)
    if not r:
        continue
    t = r.get_type()
    if t == "ATTITUDE":
        last_boot = r.time_boot_ms / 1000
    elif t == "STATUSTEXT":
        if r.text not in last_text:
            last_text.add(r.text)
            print(f"wall+{time.time()-t0:6.1f}s boot={last_boot} STATUSTEXT {r.text}", flush=True)
    elif t == "SYS_STATUS" and r.onboard_control_sensors_present & PRE:
        h = bool(r.onboard_control_sensors_health & PRE)
        if h and healthy_at is None:
            healthy_at = time.time() - t0
            print(f"wall+{healthy_at:6.1f}s boot={last_boot} PREARM health bit TRUE", flush=True)
            break
print(f"RESULT prearm_healthy={healthy_at is not None} boot={last_boot}")
