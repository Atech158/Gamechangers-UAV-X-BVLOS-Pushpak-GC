"""Phase 2D-FIX live fault driver. Plays the operator and injects one approved fault into a practice flight.
Reads the passive monitor file; acts only over open ground (x > -340, altitude > 15 m, GUIDED, armed).
  gps  <monitor> <pid> : `param set SIM_GPS1_ENABLE 0` in the MAVProxy console, restored after 35 s of simulated time
  link <monitor> <pid> : SIGSTOP the mission process for 25 s wall, resume, later 75 s wall, resume
  overlay <monitor> <pid>: gates, SIGSTOP 10 s wall (below FS_GCS_TIMEOUT), resume, then stay stopped until LAND and disarm.
     Operator takeover (`mode land`) on any other mode, leaving the open-ground zone, or no LAND within 180 s wall.
Signals only ever go to the given mission PID. It always resumes the process before exiting."""
import os, re, signal, subprocess, sys, time
mode, path, pid = sys.argv[1], sys.argv[2], int(sys.argv[3])
POS = re.compile(r"sim_t=\s*([\d.]+)s ENU=\(\s*(-?[\d.]+),\s*(-?[\d.]+),\s*(-?[\d.]+)\)")
f = open(path); f.seek(0, 2)
state = dict(mode=None, armed=False, sim=0.0, x=0.0, y=0.0, z=0.0)
def log(*a): print(time.strftime("%H:%M:%S"), *a, flush=True)
def alive():
    try:
        os.kill(pid, 0); return True
    except OSError:
        return False
def pump():
    line = f.readline()
    if not line:
        time.sleep(0.2); return
    m = re.search(r"MODE=(\w+) ARMED=(\w+)", line)
    if m: state["mode"], state["armed"] = m.group(1), m.group(2) == "True"; log("monitor:", line.strip())
    p = POS.search(line)
    if p: state["sim"], state["x"], state["y"], state["z"] = float(p.group(1)), float(p.group(2)), float(p.group(3)), float(p.group(4))
    if "STATUSTEXT" in line and re.search(r"Failsafe|Dead|EKF Fail|GPS|RTL", line): log("monitor:", line.strip())
def wait(cond, wall_s):
    end = time.time() + wall_s
    while time.time() < end and alive():
        pump()
        if cond(): return True
    return False
def over_open_ground():
    return state["mode"] == "GUIDED" and state["armed"] and state["x"] > -340.0 and state["z"] > 15.0
def console(cmd):
    subprocess.run(["docker", "exec", "meity_uav_challenge", "tmux", "send-keys", "-t",
                    "uavsim-rescue:ardupilot_iris_gimbal_0", cmd, "Enter"], check=True)
    log("MAVProxy console:", cmd)
def stop_for(wall_s):
    os.kill(pid, signal.SIGSTOP); log(f"SIGSTOP {pid}, sim {state['sim']:.1f}s, x {state['x']:.1f}")
    try:
        end = time.time() + wall_s
        while time.time() < end: pump()
    finally:
        os.kill(pid, signal.SIGCONT); log(f"SIGCONT {pid}, sim {state['sim']:.1f}s, x {state['x']:.1f}, mode {state['mode']}")
if not wait(over_open_ground, 600):
    log("trigger condition never met; no fault injected"); sys.exit(1)
if mode == "gps":
    t0 = state["sim"]
    console("param set SIM_GPS1_ENABLE 0")
    try:
        wait(lambda: state["sim"] - t0 >= 35.0, 600)
        log(f"GPS window over: sim {state['sim'] - t0:.1f}s, mode {state['mode']}, x {state['x']:.1f}")
    finally:
        console("param set SIM_GPS1_ENABLE 1")
elif mode == "link":
    stop_for(25.0)
    t0 = state["sim"]
    if wait(lambda: state["sim"] - t0 >= 4.0, 120) and over_open_ground():
        stop_for(75.0)
    else:
        log(f"second window skipped: mode {state['mode']}, armed {state['armed']}, x {state['x']:.1f}")
elif mode == "overlay":
    # Staged once. Gates first: the fault is only meaningful if the companion is really the watched heartbeat.
    OPERATOR_LAND = "mode land"     # documented takeover, MAVProxy console of this vehicle
    in_zone = lambda: -365.0 <= state["x"] <= -260.0 and abs(state["y"]) <= 100.0
    def verdict(text):
        log("VERDICT:", text)
    audit_ok = "link loss LAND_ON_COMPANION_LOSS" in open("mission_console.txt", errors="ignore").read()
    log("gate: companion audit reports LAND_ON_COMPANION_LOSS:", audit_ok)
    tlog = "gate_mav.tlog"
    subprocess.run(["docker", "cp", "-q", "meity_uav_challenge:/tmp/uavsim/rescue/ardupilot_iris_gimbal_0/mav.tlog", tlog], check=True)
    from pymavlink import mavutil
    t = mavutil.mavlink_connection(tlog, robust_parsing=True, dialect="ardupilotmega")
    last = {}
    while True:
        x = t.recv_match(type="HEARTBEAT")
        if x is None:
            break
        last[x.get_srcSystem()] = x._timestamp
    age = time.time() - last.get(250, 0)
    log(f"gate: heartbeat senders in the raw log {sorted(last)}, sysid 250 last seen {age:.1f}s ago")
    if not audit_ok or age > 30.0 or not over_open_ground() or not in_zone():
        verdict(f"BLOCKED: gate failed, no fault injected (x {state['x']:.1f}, y {state['y']:.1f}, mode {state['mode']})")
        sys.exit(2)
    stop_for(10.0)     # well under FS_GCS_TIMEOUT (5 simulated s is about 33 s wall): must NOT trigger
    transient_ok = state["mode"] == "GUIDED"
    log("negative control: mode after the short stop:", state["mode"])
    t0 = state["sim"]
    wait(lambda: state["sim"] - t0 >= 2.0, 120)
    if not transient_ok or not over_open_ground() or not in_zone():
        verdict(f"BLOCKED: not in a safe state for the main stop (mode {state['mode']}, x {state['x']:.1f}, y {state['y']:.1f})")
        sys.exit(2)
    os.kill(pid, signal.SIGSTOP); t_stop = time.time()
    log(f"SIGSTOP {pid} (left stopped), sim {state['sim']:.1f}s, x {state['x']:.1f}, y {state['y']:.1f}")
    sim_stop, land_at, failsafe_text, operator = state["sim"], None, False, False
    try:
        end = t_stop + 900.0
        while time.time() < end:
            line_mark = f.tell()
            pump()
            if f.tell() != line_mark:
                f.seek(line_mark)
                if "GCS Failsafe" in f.readline():
                    failsafe_text = True
                    log("autopilot text: GCS Failsafe")
            if state["mode"] not in ("GUIDED", "LAND") or not in_zone():
                log(f"CRITICAL: mode {state['mode']}, x {state['x']:.1f}, y {state['y']:.1f}: operator takeover")
                console(OPERATOR_LAND); operator = True
                break
            if state["mode"] == "LAND" and land_at is None:
                land_at = time.time()
                log(f"LAND {land_at - t_stop:.1f}s wall and {state['sim'] - sim_stop:.1f}s sim after the stop, "
                    f"x {state['x']:.1f}, y {state['y']:.1f}")
            if land_at and not state["armed"]:
                log(f"disarmed: sim {state['sim']:.1f}s, x {state['x']:.1f}, y {state['y']:.1f}")
                break
            if land_at is None and time.time() - t_stop > 180.0:
                log("no LAND within 180 s wall: operator takeover")
                console(OPERATOR_LAND); operator = True
                break
    finally:
        os.kill(pid, signal.SIGCONT); log(f"SIGCONT {pid}")
    if operator:
        verdict("BLOCKED: landing came from the operator procedure, not an autopilot failsafe")
    elif land_at and failsafe_text and not state["armed"]:
        verdict("AUTOPILOT FAILSAFE CANDIDATE: GCS Failsafe text, then LAND, while the companion was stopped. Confirm in the raw log")
    else:
        verdict(f"BLOCKED: inconclusive (land {bool(land_at)}, failsafe text {failsafe_text}, armed {state['armed']})")
log("driver done")
