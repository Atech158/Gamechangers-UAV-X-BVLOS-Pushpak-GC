"""Read-only MAVLink probe: GPS_RAW_INT, EKF_STATUS_REPORT, SYS_STATUS health, prearm STATUSTEXT, GPS params.
Sends only PARAM_REQUEST_READ and REQUEST_MESSAGE-free reads; no mode/arm/setpoint commands."""
import sys
import time

from pymavlink import mavutil

ep, seconds = sys.argv[1], float(sys.argv[2])
m = mavutil.mavlink_connection(ep, source_system=250)
hb = m.wait_heartbeat(timeout=30)
print(f"heartbeat sysid={m.target_system} mode={m.flightmode} armed={bool(m.motors_armed())}")
params = ["GPS1_TYPE", "GPS_TYPE", "SIM_GPS1_ENABLE", "SIM_GPS_DISABLE", "EK3_SRC1_POSXY", "AHRS_EKF_TYPE", "ARMING_CHECK"]
for p in params:
    m.mav.param_request_read_send(m.target_system, 1, p.encode(), -1)
end = time.time() + seconds
last_gps = 0.0
while time.time() < end:
    msg = m.recv_match(blocking=True, timeout=1.0)
    if not msg:
        continue
    t = msg.get_type()
    if t == "PARAM_VALUE":
        print(f"param {msg.param_id} = {msg.param_value}")
    elif t == "GPS_RAW_INT" and time.time() - last_gps > 5:
        last_gps = time.time()
        print(f"{time.strftime('%H:%M:%S')} GPS_RAW_INT fix={msg.fix_type} sats={msg.satellites_visible} lat={msg.lat/1e7} lon={msg.lon/1e7} eph={msg.eph}")
    elif t == "EKF_STATUS_REPORT" and time.time() - last_gps < 0.2:
        print(f"   EKF flags=0x{msg.flags:04x}")
    elif t == "STATUSTEXT":
        print(f"{time.strftime('%H:%M:%S')} STATUSTEXT {msg.text}")
    elif t == "SYS_STATUS" and time.time() - last_gps < 0.2:
        print(f"   SYS_STATUS present=0x{msg.onboard_control_sensors_present:08x} health=0x{msg.onboard_control_sensors_health:08x}")
m.close()
