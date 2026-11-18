# PUSHPAK UAV-X: CPU Multicore Optimization Report (Phase 2E)

**Date:** 2026-11-08, 17:13–17:32 UTC. **Worker:** `pushpak-spot`, Standard_NC8as_T4_v3 (EPYC 7V12, 8 vCPU, no SMT, one NUMA node, one 16 MiB L3), Tesla T4, driver 580.178.04.
**Evidence:** `evidence/fleet_scaling/` (`runs/B0_baseline`, `runs/O1_affinity`, `scripts/`). Fleet results: `FLEET_SCALING_REPORT.md`.
**Tags:** VERIFIED (measured here), PLAUSIBLE, UNKNOWN.

## 1. Result

| Single UAV, F1 mission, same image, commit, scenario, seed 1308, official parm and timing | Previous report (G1) | Fresh baseline B0 | **Optimized O1** |
|---|---|---|---|
| Idle RTF | 0.495 | 0.466 | **0.518** |
| Airborne RTF (MAVLink clock) | 0.761 | 0.691 | **0.792** |
| Airborne, 30 s windows min–max | 0.723–0.785 | 0.659–0.713 | **0.744–0.827** |
| Stack's own `rtf_mean` | 0.785 | 0.707 | 0.810 |
| Camera, `ros2 topic hz`, in flight | not measured | 6.73 Hz | 7.54 Hz |
| Flight | `LANDED_AT_SPAWN` 0.03 m | `LANDED_AT_SPAWN` 0.06 m, COMPLIANT | `LANDED_AT_SPAWN` 0.05 m, COMPLIANT |

- **Speedup, new airborne / previous airborne:** 0.792 / 0.761 = **1.04×** against the last report; 0.792 / 0.691 = **1.15×** against the same-boot baseline B0. The second is the fair A/B; the VM rebooted (Spot) between G1 and B0, and B0 came in 9% below G1 on identical settings. VERIFIED, n = 1 each. The 30 s window ranges of B0 and O1 don't overlap.
- **Entry gate (airborne ≥ 0.50×, stable flight): PASSED** at 0.792×.
- The camera keeps its official 10 Hz in sim time: 7.54 Hz wall ÷ 0.79 RTF ≈ 9.5 Hz.

## 2. What was changed: CPU affinity only

`scripts/affinity_keeper.sh`, started after `uavsim up`, re-applied every 5 s because Gazebo and ROS create threads later:

| CPUs | Assigned to |
|---|---|
| 0–1 | Not assigned to the simulator: host OS, interrupts, sshd, Docker, and our host-side mission and probes (launched with `taskset -c 0,1`) |
| 2 | **Gazebo server main thread only** (TID = PID of `gz sim`): `SimulationRunner` + DART physics |
| 3–7 | Every other thread in the simulator container: other Gazebo threads (render/sensors, transport, barrier workers), `arducopter`, `mavproxy`, ROS 2 bridges, spawner |

**Not changed:** world, collision meshes, physics step (1 ms), gravity, solver, physics engine (DART), flight dynamics, parm (sha `82fca059…`, checked on every run), camera rate and resolution, mission rules, scoring. No simulator file was edited.

**Rollback:** stop the keeper, then `taskset -a -cp 0-7 <pid>` per process, or simply `uavsim down`. Affinity disappears with the processes; nothing persists across restarts or reboots. The baseline configuration is the one without the keeper (B0).

## 3. Stage 1 findings (before changes)

| Check | Finding | Tag |
|---|---|---|
| Topology | 8 cores, 1 thread per core, 1 NUMA node, shared L3; no cpufreq governor or cpuidle driver exposed (Hyper-V guest) | VERIFIED |
| Other activity | Both VMs idle at start (the worker had rebooted), no unfinished benchmark | VERIFIED |
| Processes | One `gz sim` (Gazebo server, ruby launcher) with ~88 threads; `arducopter` ~7%; `mavproxy` ~8%; ROS `parameter_bridge` ~6%; spawner and probes ~2–4% | VERIFIED |
| Per-core load, B0 | Spread evenly: **all 8 cores 22–25% busy**. A single saturated thread looks like low average use | VERIFIED |
| Gazebo scheduling, B0 | 1.38 CPUs idle / 1.60 airborne; **~15–16 K context switches/s and 5.9–6.2 K CPU migrations/s** (`perf stat`) | VERIFIED |
| Thread roles (gdb, D1 profile) | One thread does the step: main thread inside DART collision and constraint solving, or waiting at the system barrier; a render/sensors thread runs ~25% of the time; the rest are blocked | VERIFIED (small sample) |
| GPU | ~5–6% use, 252 MiB VRAM, NVIDIA EGL; hardware rendering confirmed | VERIFIED |

The bottleneck is a **serial per-step pipeline**: DART physics on the main thread plus handoffs to other threads at a barrier, 1,000 times per simulated second. The scheduler was moving those threads between cores about 6,000 times per second.

## 4. Stage 2 findings, by workload

| Item | Finding | Tag |
|---|---|---|
| A. Physics multithreading | **Not supported.** gz-sim 8.15 / gz-physics 7.8 / DART 6.13 step one world on one thread; no thread option exists in `gz sim --help` or the physics system. Alternative engines (Bullet, Bullet-Featherstone, TPE) would change physics and are excluded. `--network-role`/`--levels` (distributed simulation) splits the world into processes; it is experimental and changes how the official world runs, so it was not tested. Affinity does **not** parallelise the physics thread, and this report does not claim that it does | VERIFIED |
| B. Scheduling | Pinning the main thread alone (O1) cut migrations to ~3.6 K/s idle and raised idle and airborne RTF 11–15%. Effect: the main thread keeps a warm core and isn't displaced by other threads. Core 2 then runs 76–85% busy; the remainder is barrier waiting | VERIFIED (mechanism PLAUSIBLE) |
| C. ArduPilot SITL | Separate processes, `--speedup 1`, lock-stepped to Gazebo through the JSON interface. Each uses ~6.5% of a core at 4 UAVs; on cores 3–7 they run concurrently with each other. Each keeps its own sysid, ports (14650+10i, 1475i) and `-I i` instance directory | VERIFIED |
| D. Rendering | Hardware rendering on the T4 confirmed (`libEGL_nvidia` mapped, GPU busy, VRAM used). Sensors and rendering already run on their own thread, concurrently with physics within each step's barrier | VERIFIED |
| E. Preservation | Only scheduler affinity changed; see section 2 | VERIFIED |

Not done: real-time priority (`chrt`) and `nice`. Both were left out to keep one variable per A/B; they are candidates (section 6).

## 5. Before and after, scheduler metrics

| | B0 idle | O1 idle | B0 airborne | O1 airborne |
|---|---|---|---|---|
| Gazebo CPUs used | 1.38 | 1.40 | 1.60 | 1.63 |
| Context switches/s | 16.0 K | 12.6 K | 15.1 K | 16.9 K |
| CPU migrations/s | 6.2 K | 3.6 K | 5.9 K | 4.8 K |
| Per-core | 22–25% all cores | cpu2 85%, cpu3–7 ~20%, cpu0–1 3–4% | | |

Migrations that remain are threads moving within cores 3–7, which is allowed by design.

## 6. Limitations and next options

- n = 1 per configuration; Spot host placement alone moved the baseline 9%. Repeat B0/O1 pairs would firm up the 15%.
- Untested options, all reversible: pin the render/sensors thread to its own core; `nice -n -5` or `SCHED_FIFO` for the main thread; give cpu0–1 to the simulator as well.
- Per-core speed remains the ceiling: the main thread is the critical path.

## 7. Commands

```bash
# main VM: sync source and scripts to the worker
phase_reports/phase_2E/evidence/gpu_benchmark/scripts/02_sync_source.sh
rsync -a phase_reports/phase_2E/evidence/fleet_scaling/scripts/ pushpak-spot:~/gpu_worker/bench/fleet_scripts/
# worker
bash ~/gpu_worker/bench/scripts/04_start_gpu_container.sh
bash ~/gpu_worker/bench/fleet_scripts/bench_single_opt.sh ~/gpu_worker/bench/fleet/B0_baseline baseline
bash ~/gpu_worker/bench/fleet_scripts/bench_single_opt.sh ~/gpu_worker/bench/fleet/O1_affinity affinity
# analysis (main VM)
~/uavx-env/bin/python phase_reports/phase_2E/evidence/gpu_benchmark/scripts/analyze_rtf.py <run dir>
~/uavx-env/bin/python phase_reports/phase_2E/evidence/fleet_scaling/scripts/mpstat_summary.py <run>/12_mpstat.txt
```
