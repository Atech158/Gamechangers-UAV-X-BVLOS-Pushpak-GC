"""Phase 2D: plays the operator. Reads the passive monitor file; once the vehicle is in GUIDED transit over open
ground (x > -340, alt > 15 m), types the documented `mode land` into the vehicle's MAVProxy console. Sends one command."""
import re, subprocess, sys, time
path, end = sys.argv[1], time.time() + float(sys.argv[2])
pat = re.compile(r"sim_t=\s*([\d.]+)s ENU=\(\s*(-?[\d.]+),\s*(-?[\d.]+),\s*(-?[\d.]+)\) v=\(\s*(-?[\d.]+),\s*(-?[\d.]+)")
mode, armed = None, False
with open(path) as f:
    while time.time() < end:
        line = f.readline()
        if not line:
            time.sleep(0.2); continue
        m = re.search(r"MODE=(\w+) ARMED=(\w+)", line)
        if m: mode, armed = m.group(1), m.group(2) == "True"
        p = pat.search(line)
        if p and mode == "GUIDED" and armed and float(p.group(2)) > -340.0 and float(p.group(4)) > 15.0 and abs(float(p.group(5))) > 1.0:
            print(time.strftime("%H:%M:%S"), "TRIGGER at:", line.strip(), flush=True)
            subprocess.run(["docker", "exec", "meity_uav_challenge", "tmux", "send-keys", "-t", "uavsim-rescue:ardupilot_iris_gimbal_0", "mode land", "Enter"], check=True)
            print(time.strftime("%H:%M:%S"), "operator `mode land` sent", flush=True)
            sys.exit(0)
print("no trigger", flush=True); sys.exit(1)
