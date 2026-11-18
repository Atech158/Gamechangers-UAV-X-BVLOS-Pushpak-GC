"""Phase 2D offline audit of a MAVProxy tlog, independent of the orchestrator. Usage: tlog_audit.py <tlog> [t_start_utc_epoch]
Reports horizontal/vertical speed by mode, commands sent, parameter writes, DO_CHANGE_SPEED ACKs, mode sequence, RTL audit."""
import collections, json, math, sys, time
from pymavlink import mavutil
m = mavutil.mavlink_connection(sys.argv[1], dialect="ardupilotmega")
mode = None; armed = False; modes = []; rows = []; cmds = collections.Counter(); acks = collections.Counter(); psets = []; n = 0; first = last = None
while True:
    msg = m.recv_match(blocking=False)
    if msg is None: break
    t = msg.get_type(); n += 1; ts = msg._timestamp; first = first or ts; last = ts
    if t == "COMMAND_LONG": cmds[(msg.get_srcSystem(), msg.command)] += 1
    elif t == "SET_MODE": cmds[(msg.get_srcSystem(), f"SET_MODE:{msg.custom_mode}")] += 1
    elif t == "PARAM_SET": psets.append((time.strftime("%H:%M:%S", time.gmtime(ts)), msg.param_id, round(msg.param_value, 4)))
    elif t == "COMMAND_ACK": acks[(msg.command, msg.result)] += 1
    elif t == "HEARTBEAT" and msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1:
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if m.flightmode != mode:
            mode = m.flightmode; modes.append(f"{mode}@{time.strftime('%H:%M:%S', time.gmtime(ts))}")
    elif t == "LOCAL_POSITION_NED" and msg.get_srcSystem() == 1:
        rows.append((ts, msg.time_boot_ms / 1000, mode, armed, math.hypot(msg.vx, msg.vy), msg.vz, msg.y, msg.x, -msg.z))
air = [r for r in rows if r[3] and r[8] > 0.5]
print(f"tlog messages {n}, span {time.strftime('%H:%M:%S', time.gmtime(first))}..{time.strftime('%H:%M:%S', time.gmtime(last))}")
print("COMMAND_LONG (src, cmd): count ->", dict(cmds))
print("COMMAND_ACK (cmd, result): count ->", dict(acks))
print("PARAM_SET:", psets)
print("mode sequence:", " -> ".join(modes))
print("MAV_CMD_NAV_RETURN_TO_LAUNCH sent:", any(k[1] == 20 for k in cmds), "; RTL/SMART_RTL entered:", any(s.startswith(("RTL", "SMART_RTL")) for s in modes))
print(f"airborne samples {len(air)}")
for md in sorted({r[2] for r in air}):
    rr = [r for r in air if r[2] == md]
    print(f"  {md:8s} n={len(rr):4d} max_h={max(r[4] for r in rr):.3f} max_climb={max(-r[5] for r in rr):.3f} max_descent={max(r[5] for r in rr):.3f}")
if not air:
    sys.exit("NO AIRBORNE SAMPLES: wrong or stale tlog, audit invalid")
hs = [r[4] for r in air]
print(f"overall max_h={max(hs):.3f}; samples >5.0: {sum(h > 5.0 for h in hs)}; >5.1: {sum(h > 5.1 for h in hs)}; >4.8: {sum(h > 4.8 for h in hs)}")
pl = [h for h in hs if h > 4.5]
if pl:
    pl.sort(); print(f"plateau >4.5 n={len(pl)} median={pl[len(pl)//2]:.3f} max={pl[-1]:.3f}")
xs = [r[6] for r in air]; ys = [r[7] for r in air]
print(f"track x[{min(xs):.1f},{max(xs):.1f}] y[{min(ys):.1f},{max(ys):.1f}] max_alt={max(r[8] for r in air):.2f}")
if air:
    print(f"airborne: wall {air[-1][0]-air[0][0]:.1f}s, sim {air[-1][1]-air[0][1]:.1f}s, RTF {(air[-1][1]-air[0][1])/(air[-1][0]-air[0][0]):.3f}; final ENU ({rows[-1][6]:.2f},{rows[-1][7]:.2f},{rows[-1][8]:.2f})")
