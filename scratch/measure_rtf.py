import subprocess
import time
import json
import re

print("=== MEASURING REAL-TIME FACTOR & BOTTLENECK ANALYSIS ===")

def get_gz_stats():
    cmd = ["docker", "exec", "meity_uav_challenge", "gz", "topic", "-e", "-t", "/stats", "-n", "1"]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
    out = res.stdout
    
    sim_sec = re.search(r"sim_time\s*\{\s*sec:\s*(\d+)\s*nsec:\s*(\d+)", out)
    real_sec = re.search(r"real_time\s*\{\s*sec:\s*(\d+)\s*nsec:\s*(\d+)", out)
    iters = re.search(r"iterations:\s*(\d+)", out)
    rtf_field = re.search(r"real_time_factor:\s*([\d\.e\-]+)", out)
    
    s_time = float(sim_sec.group(1)) + float(sim_sec.group(2)) * 1e-9 if sim_sec else None
    r_time = float(real_sec.group(1)) + float(real_sec.group(2)) * 1e-9 if real_sec else None
    it = int(iters.group(1)) if iters else None
    rtf = float(rtf_field.group(1)) if rtf_field else None
    
    return s_time, r_time, it, rtf

# Sample 1
t0_wall = time.time()
s0, r0, it0, rtf_raw0 = get_gz_stats()
print(f"Sample 0: sim_time={s0:.3f}s, real_time={r0:.3f}s, iterations={it0}, gz_rtf_field={rtf_raw0}")

# Wait interval
interval = 10.0
print(f"Sampling simulation progress over {interval:.1f} wall-clock seconds...")
time.sleep(interval)

# Sample 2
t1_wall = time.time()
s1, r1, it1, rtf_raw1 = get_gz_stats()
print(f"Sample 1: sim_time={s1:.3f}s, real_time={r1:.3f}s, iterations={it1}, gz_rtf_field={rtf_raw1}")

delta_wall = t1_wall - t0_wall
delta_sim = s1 - s0
delta_iters = it1 - it0
actual_rtf = delta_sim / delta_wall if delta_wall > 0 else 0

print(f"\n--- EMPIRICAL RTF RESULTS ---")
print(f"Elapsed Wall Time : {delta_wall:.2f} s")
print(f"Advanced Sim Time : {delta_sim:.3f} s")
print(f"Advanced Iterations: {delta_iters} steps")
print(f"Empirical RTF     : {actual_rtf:.4f} ({actual_rtf*100:.2f}%)")
print(f"Time Ratio        : 1 simulated second = {1.0/actual_rtf:.2f} wall-clock seconds" if actual_rtf > 0 else "Sim halted")

# Process CPU Breakdown
print("\n--- PROCESS CPU UTILIZATION BREAKDOWN ---")
ps_cmd = ["docker", "exec", "meity_uav_challenge", "ps", "-eo", "pid,%cpu,%mem,comm,args", "--sort=-%cpu"]
ps_res = subprocess.run(ps_cmd, capture_output=True, text=True, timeout=10)
lines = ps_res.stdout.strip().split("\n")
for l in lines[:15]:
    print("  " + l[:100])

# System Load & Core Count
l_cmd = ["docker", "exec", "meity_uav_challenge", "nproc"]
cores = subprocess.run(l_cmd, capture_output=True, text=True).stdout.strip()
u_cmd = ["docker", "exec", "meity_uav_challenge", "uptime"]
uptime = subprocess.run(u_cmd, capture_output=True, text=True).stdout.strip()
print(f"\nCPU Cores: {cores}")
print(f"Uptime / Load Average: {uptime}")
