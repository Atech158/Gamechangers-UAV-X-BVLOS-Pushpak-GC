"""Phase 2C runtime fix (non-persistent across `arducopter -w`): clear calibration values on the
UNUSED accel slot 2 (INS_ENABLE_MASK=1 leaves one accel), which stock copter.parm populates and
AP_InertialSensor::accel_calibrated_ok_all() rejects. No arming check is disabled."""
import sys, time
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], source_system=250)
m.wait_heartbeat(timeout=30)
print(f"heartbeat sysid={m.target_system} mode={m.flightmode} armed={bool(m.motors_armed())}")
assert not m.motors_armed(), "refusing: vehicle armed"
target = {"INS_ACC2OFFS_X": 0.0, "INS_ACC2OFFS_Y": 0.0, "INS_ACC2OFFS_Z": 0.0,
          "INS_ACC2SCAL_X": 1.0, "INS_ACC2SCAL_Y": 1.0, "INS_ACC2SCAL_Z": 1.0}
for n in target:
    m.mav.param_request_read_send(m.target_system, 1, n.encode(), -1)
before, confirmed = {}, {}
end = time.time() + 6
while time.time() < end and len(before) < len(target):
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
    if msg and msg.param_id in target:
        before[msg.param_id] = msg.param_value
print("before:", before)
for n, v in target.items():
    m.mav.param_set_send(m.target_system, 1, n.encode(), v, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
end = time.time() + 8
while time.time() < end and len(confirmed) < len(target):
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
    if msg and msg.param_id in target:
        confirmed[msg.param_id] = msg.param_value
print("after (PARAM_VALUE echo):", confirmed)
PREARM = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
end, ok = time.time() + 20, None
while time.time() < end:
    msg = m.recv_match(type=["SYS_STATUS", "STATUSTEXT"], blocking=True, timeout=1)
    if not msg:
        continue
    if msg.get_type() == "STATUSTEXT":
        print("STATUSTEXT", msg.text)
    elif msg.onboard_control_sensors_present & PREARM:
        ok = bool(msg.onboard_control_sensors_health & PREARM)
        if ok:
            break
print(f"SYS_STATUS prearm-check health bit: {ok}")
sys.exit(0 if ok and all(abs(confirmed.get(n, 99) - v) < 1e-6 for n, v in target.items()) else 1)
