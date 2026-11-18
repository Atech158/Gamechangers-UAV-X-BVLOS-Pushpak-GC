# PUSHPAK UAV-X: Phase 2E GPU Benchmark Report

**Date:** 2026-11-08 (runs between 08:59 and 09:16 UTC). **Status: COMPLETE for a single UAV.** Multi-UAV on the GPU has not been measured.
**Evidence:** `evidence/gpu_benchmark/`. **Tags:** VERIFIED (measured here), PLAUSIBLE (consistent with evidence, not proven), UNKNOWN.

## 1. Result

| Measure, same script, commit, scenario, seed and mission | Main VM, CPU (C1) | GPU worker, T4 (G1) | Speedup |
|---|---|---|---|
| **Idle RTF** (disarmed on pad; MAVLink `time_boot_ms` / wall) | 0.154 | **0.495** | **3.2×** |
| **Airborne RTF** (arm to landed, same method) | 0.174 | **0.761** | **4.4×** |
| Airborne RTF, stack's own `flight_summary.rtf_mean` | 0.150 | 0.785 | 5.2× |
| F1 mission wall time (`wall_clock_duration_s`) | 503 s | 116 s | 4.3× |
| Outcome | `LANDED_AT_SPAWN` 0.05 m, COMPLIANT | `LANDED_AT_SPAWN` 0.03 m, COMPLIANT | |

Measured against the requested reference, `Speedup = GPU RTF / 0.154`: idle **3.21×**, airborne **4.94×** (MAVLink method), or 5.10× by the stack's own measure. All VERIFIED, n = 1 run per configuration.

**The worker is faster than the main VM.** On the GPU, rendering is no longer the limit. **The new limit is single-thread CPU physics** (section 5).

**Caveat on attribution:** the two VMs also have different CPUs (main: EPYC 7763, 16 vCPU with SMT; worker: EPYC 7V12, 8 vCPU). The speedup measures this worker against the main VM, not GPU rendering alone. A software-rendering run on the worker would isolate the GPU's share; it was not run (section 8).

## 2. Reference run identified (Task 1)

- The **0.154×** figure is Phase 2D-FIX session B, **idle**, disarmed vehicle: 8.6 s simulated over 55.7 s wall, 35 samples (`phase_2D_FIX/evidence/live/sessionB/03_rtf_before_flight.txt`). It ran on UAVSim **`ed8037a`**, with an overlay parm and the 2D-FIX scenario.
- The current code is UAVSim workspace **`d42d39e`** (official `a09359a`). Its last flight benchmark was Phase 2E S1 F1: stack `rtf_mean` 0.148.
- The fresh CPU baseline C1 on `d42d39e` measured **0.1537 idle**, matching the historical 0.154, and 0.150 stack mean airborne, matching S1's 0.148. Both references therefore still hold on the current commit (VERIFIED).

## 3. Benchmark configuration (identical on both VMs)

| Item | Value |
|---|---|
| Simulator image | `theamanansari/meity-uav-challenge@sha256:fffd75d1b83d…0b22b` (same ID on both) |
| UAVSim workspace | `~/meity_grand_challenge` at `d42d39e`, with the same local edits (headless, scenario count). Copied to the worker by rsync |
| Gazebo / physics | gz-sim 8.15.0 (Harmonic), DART 6.13.2, ODE collision detector, 1 ms step, RTF target 1.0 |
| ArduPilot | ArduCopter SITL from the same image (V4.7.1 per Phase 2E records) |
| Scenario | `evidence/gpu_benchmark/assets/official_1uav.yaml`: official forest world, 10 sites, 1 × `ardupilot_iris_gimbal`, headless, ROS 2 bridge and clock on. Seed **1308** |
| Parm | Official `gazebo-iris-gimbal.parm`, sha256 `82fca059…282f`, checked in the container on both runs |
| Camera | Official gimbal camera, 10 Hz, unchanged |
| Mission | F1 `assets/nominal.yaml` via `scripts/run_swarm_mission.py --duration 300 --smoke-test`, ArduPilot backend |
| Timing | `clock_timeline.py`: SYSTEM_TIME `time_boot_ms` against host monotonic clock, MAVLink port 14750. Idle window = first sample to mission start (~186 s wall). Airborne window = "Motors successfully ARMED" to landed. Gazebo `/world/rescue/stats` sampled every 10 s as a cross-check only; never fed to the stack |
| Script | `evidence/gpu_benchmark/scripts/bench_1uav.sh`, analysed with `scripts/analyze_rtf.py` |

**Physics settings, collision geometry, camera and world were not modified on either VM.**

## 4. Measurements

| | C1 main VM | G1 GPU worker |
|---|---|---|
| Idle RTF, 30 s windows | 0.152–0.156 (115 samples) | 0.490–0.502 (375 samples) |
| Airborne RTF, 30 s windows | 0.149–0.203, median 0.168 | 0.723–0.785, median 0.782 |
| Gazebo stats RTF | 0.002 (implausible; see section 7) | mean 0.586, median 0.539 |
| Gazebo process CPU | 170–194% total; **busiest thread 93–95%, not the main thread**; llvmpipe threads ~3–5% each | ~141% total; **main simulation thread 89%** |
| Host CPU idle | 84–87% of 16 vCPU | 77% of 8 vCPU |
| Memory used (host) | ~3.6 GB of 64 GB | ~3.0 GB of 56 GB |
| Rendering backend | Mesa `swrast_dri.so`, `libEGL_mesa` (llvmpipe, `LIBGL_ALWAYS_SOFTWARE=1`) | **NVIDIA** `libEGL_nvidia` / `libGLX_nvidia` 580.178.04 loaded by `gz sim`; `/dev/nvidia0` open |
| GPU utilisation | n/a | mean **6.1%**, max 11% |
| VRAM | n/a | **252 MiB** of 16 GiB |

Hardware rendering on the T4 is VERIFIED from the libraries mapped into the `gz sim` process (`runs/G1_gpu/02_gz_loaded_gl_libs.txt`) and from nonzero GPU use and VRAM while it ran.

A profiling run, D1 (identical to G1, plus gdb sampling), also landed at spawn, 0.05 m, COMPLIANT. Its RTF (0.467 idle, 0.671 airborne) is lowered by the gdb pauses and is **not used as a benchmark figure**.

## 5. Diagnosis (Task 5)

| Candidate | Finding | Tag |
|---|---|---|
| Gazebo rendering | **The limit on the main VM.** The busiest thread there is not the simulation thread, and llvmpipe (software GL) is loaded. On the GPU this disappears and RTF rises 3–5× | PLAUSIBLE (thread role from comparison, not named in `top`) |
| GPU driver or rendering setup | Working: NVIDIA EGL in use, GPU at 6%. Not a limit | VERIFIED |
| CPU physics | **The limit on the GPU worker.** The main thread is at 89% of one core. gdb samples of that thread were inside DART `World::step` (collision `OdeCollisionDetector::collide`, `ConstraintSolver`, LCP) in **5 of 8 idle** and **5 of 12 airborne** samples | VERIFIED (small sample) |
| Single-core speed | Physics runs on one core, so per-core speed sets RTF. The worker's 7V12 (Zen 2) is older than the main VM's 7763 (Zen 3). A faster core should raise RTF further | PLAUSIBLE, not measured |
| ArduPilot synchronisation | `arducopter` uses ~7.5% CPU. The main thread waited at `gz::sim::Barrier::Wait` in 2 of 8 idle and 4 of 12 airborne samples: it is waiting on another system each step (ArduPilot lock-step, sensors or bridge). Which one is UNKNOWN | Secondary |
| Camera sensors | 10 Hz camera; GPU at 6%, so rendering the camera is cheap on the T4 | VERIFIED not limiting on GPU |
| Logging overhead | mavproxy ~8%, our Python probes ~2–4%; all on other cores | VERIFIED not limiting |

**Idle is slower than airborne on the GPU (0.49 against 0.76).** The likely cause is ground contact: the vehicle resting on the pad creates contacts that DART must solve every 1 ms step. The profile is consistent with this, and C1 shows the same direction, but weaker (0.154 idle against 0.174 airborne). PLAUSIBLE, not proven.

**Multi-threading physics is not available.** gz-sim steps one world's physics on one thread, and the DART and Bullet plugins don't parallelise a step. Vehicles share one world, so physics cost grows with fleet size on that same core. Options that change physics fidelity (larger step, simpler collisions) were **not** applied, per instruction.

**Configuration fixes applied:** none to the simulator. Infrastructure fixes are in section 7.

## 6. Worker setup (Task 2 and Task 3), reproducible

Scripts are in `evidence/gpu_benchmark/scripts/`, in order:

1. `01_install_worker.sh`: NVIDIA **580.178.04** server driver, graphics-capable, with prebuilt kernel modules for 6.8.0-1070-azure; no reboot needed, Secure Boot off. **Docker 29.9.3**, **NVIDIA Container Toolkit 1.20.1** (`nvidia-ctk runtime configure`). Image pulled **by digest**. Log: `install.log`.
2. `02_sync_source.sh`: rsync from the main VM (authoritative) to the isolated `~/gpu_worker/` on the worker. Includes uncommitted working-tree changes. Excludes `.git`, plugin and MCP manifests, `.env`/keys, logs, outputs, datasets, media, caches, run archives, historical live evidence, and simulator `build/` and `uavsim_runs/`. Output: `02_sync_output.txt`.
3. `03_python_env.sh`: Python **3.14.10** via uv (main VM: 3.14.4), packages pinned to the main VM's versions (`main_vm_pip_freeze.txt`). Needs `build-essential` for pymavlink. Log: `pyenv.log`.
4. `04_start_gpu_container.sh`: the official `start_container.sh` with `--gpus all`, `NVIDIA_DRIVER_CAPABILITIES=all`, `LIBGL_ALWAYS_SOFTWARE=0` (the image bakes in `=1`), glvnd vendor forced to NVIDIA, `-d` instead of `-it`, and `--init` (added after the runs).
5. `bench_1uav.sh`; profiling: `pmp_profile.sh`, `pmp_summary.py`.

ROS 2 Humble, Gazebo Harmonic and ArduPilot SITL come from the official image; nothing was built on the host. Versions: `versions_and_state_worker.txt`, `versions_main_vm.txt`.

## 7. Errors and how they were handled

- `nvidia-driver-570-server` is now a transitional package that installs 580-server. The loaded module and userspace both ended up at 580.178.04 and matched; the 570 packages are inert.
- pymavlink failed to build without a C compiler: added `build-essential`.
- gdb attach was refused by Yama `ptrace_scope=1`. The host setting was left unchanged; only the profiler's exec ran with `--privileged -u root`.
- The first idle profile in D1 was empty: I replaced `pmp_profile.sh` while it ran. A fresh idle set (`pmp_idle2.txt`) was taken in the same idle window.
- `uavsim down` on the worker warned "ruby still alive" and "mavproxy still alive". These were **zombies** (state Z), because PID 1 in the container was `sleep infinity`, which doesn't reap. No CPU or GPU use; `--init` was added to the start script. The main VM's container doesn't have this issue.
- **The "airborne" resource samples on G1 and D1 were taken after landing**: they fire 150 s after mission start, but those flights took 116–133 s. GPU in-flight CPU use comes from the gdb profile and the GPU monitor, not from `top`. C1's airborne sample was taken in flight.
- **Gazebo stats on the main VM read 0.002**, against 0.154 by the MAVLink clock and 0.54–0.59 on the worker. Cause UNKNOWN. The stats are a cross-check only; all figures here use the MAVLink clock.

## 8. Limitations

- One run per configuration; no run-to-run variance measured. The 30 s windows were tight (±1–3%).
- Single UAV only. Multi-UAV RTF on the GPU has not been measured; physics cost will grow with fleet size on one core.
- **GPU's share of the speedup is not isolated** from the different CPU (section 1).
- Worker Python env is 3.14.10 with a subset of packages; enough for the mission and probes. The full test suite has not been run on the worker.
- The 0.154 reference itself comes from an older commit, but was re-measured at 0.1537 on the current one.

## 9. Recommendations

1. **Use the GPU worker for development flights.** A 10-minute F1 runs in about 2 minutes; S3-type camera sessions would shrink similarly.
2. **Next benchmark (about 20 minutes): 2-UAV and 4-UAV RTF on the worker**, plus one software-rendering run on the worker to isolate the GPU's contribution. Only then judge a 10-UAV mission; don't start one before.
3. If more speed is needed, choose a **GPU VM with a faster per-core CPU** rather than more cores or a bigger GPU: the T4 is ~6% used, and Gazebo uses ~1.5 cores.
4. Keep physics, collision and camera official for anything reported as validated.

## 10. GPU worker deallocation

**The worker can be safely deallocated.** All evidence is on the main VM: run directories, logs, profiles and install logs. Both worker run archives were copied, and their sha256 matched on both sides:
- `18f342ea…0c813` (G1)
- `55651df4…bd33` (D1)

No process is running on the worker except the idle container; the GPU uses 0 MiB. Nothing on it is unique: source came from the main VM and setup is scripted.

**Deallocate (stop) keeps the OS disk**: driver, Docker, the 18 GB image and the env are kept, so the next session resumes in minutes. **Deleting** the VM means repeating `01`–`04`: roughly 15 minutes plus an 18 GB pull.
