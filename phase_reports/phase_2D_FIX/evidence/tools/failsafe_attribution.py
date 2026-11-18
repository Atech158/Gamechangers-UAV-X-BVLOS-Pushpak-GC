"""Phase 2D-FIX: what caused the LAND in a raw telemetry log? Independent of the companion and the driver.
Usage: failsafe_attribution.py <tlog>. Reports heartbeats from sysid 250 and 255, every mode-changing command by
sender, and the autopilot's mode, armed state, position and failsafe text around the first in-flight LAND."""
import sys
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], robust_parsing=True, dialect="ardupilotmega")
hb = {250: [], 255: []}; cmds = []; texts = []; modes = []; pos = []; other_refresh = []
mode = None; boot = None
while True:
    x = m.recv_match()
    if x is None:
        break
    t, ts, src = x.get_type(), x._timestamp, x.get_srcSystem()
    if t == "HEARTBEAT" and src in hb:
        hb[src].append(ts)
    elif t == "HEARTBEAT" and src == 1 and x.get_srcComponent() == 1 and x.autopilot == 3:
        cur = (mavutil.mode_string_v10(x), bool(x.base_mode & 128))
        if cur != mode:
            modes.append((ts, boot, *cur)); mode = cur
    elif t in ("RC_CHANNELS_OVERRIDE", "MANUAL_CONTROL"):
        other_refresh.append((ts, t, src))
    elif t == "SET_MODE" or (t == "COMMAND_LONG" and x.command in (176, 21, 20, 22)):
        cmds.append((ts, t, src, getattr(x, "command", None), getattr(x, "custom_mode", getattr(x, "param2", None))))
    elif t == "STATUSTEXT":
        texts.append((ts, boot, x.text))
    elif t == "LOCAL_POSITION_NED":
        boot = x.time_boot_ms / 1e3
        pos.append((ts, boot, x.y, x.x, -x.z))
land = next(r for r in modes if r[2] == "LAND" and r[3])
disarm = next(r for r in modes if r[0] > land[0] and not r[3])
last250 = [h for h in hb[250] if h <= land[0]][-1]
gaps = [b - a for a, b in zip(hb[250], hb[250][1:]) if b <= last250]
def near(ts):
    return min(pos, key=lambda p: abs(p[0] - ts))
print("mode transitions (sim s, mode, armed):", [(r[1], r[2], r[3]) for r in modes])
print(f"sysid 250 heartbeats: {len(hb[250])}, up to LAND {sum(h <= land[0] for h in hb[250])}; largest gap before LAND {max(gaps):.1f}s wall")
print(f"sysid 255 (MAVProxy) heartbeats between the last 250 heartbeat and LAND: {sum(last250 < h <= land[0] for h in hb[255])}")
print(f"last sysid 250 heartbeat -> LAND: {land[0] - last250:.1f}s wall, {near(land[0])[1] - near(last250)[1]:.2f}s sim (FS_GCS_TIMEOUT 5 s sim)")
print("RC_CHANNELS_OVERRIDE / MANUAL_CONTROL in the log:", other_refresh)
print("mode-changing or arming commands after the last 250 heartbeat and up to disarm:", [c for c in cmds if last250 < c[0] <= disarm[0]])
print("all LAND/mode commands in the flight (time relative to LAND, type, sender, command, arg):", [(round(c[0] - land[0], 1), c[1], c[2], c[3], c[4]) for c in cmds if c[3] == 176 or c[1] == "SET_MODE"])
print("failsafe text:", [(round(t[0] - land[0], 1), t[1], t[2]) for t in texts if "ailsafe" in t[2] or "Dead" in t[2]])
p = near(land[0]); q = near(disarm[0]); r = near(last250)
print(f"position at the stop ({r[2]:.2f},{r[3]:.2f},{r[4]:.2f}); at LAND ({p[2]:.2f},{p[3]:.2f},{p[4]:.2f}); at disarm ({q[2]:.2f},{q[3]:.2f},{q[4]:.2f})")
print(f"LAND -> disarm: {disarm[0] - land[0]:.1f}s wall, {near(disarm[0])[1] - near(land[0])[1]:.1f}s sim")
print(f"max horizontal movement after LAND: {max(((a[2]-p[2])**2+(a[3]-p[3])**2)**.5 for a in pos if land[0] <= a[0] <= disarm[0]):.2f} m")
