# PUSHPAK UAV-X: Fleet Scaling Report (Phase 2E)

**Dates:** 2026-11-08 17:37–18:47 UTC (F1–F8) and 2026-11-09 09:34–09:53 UTC (F1r, F8b, F10, after a Spot reboot).
**Worker:** `pushpak-spot`, Standard_NC8as_T4_v3 (EPYC 7V12, 8 vCPU, no SMT), Tesla T4, hardware rendering.
**Configuration:** official image, world, physics (DART, 1 ms step), parm sha `82fca059…` checked on every run, seed 1308. Only `fleet.count` changes. CPU affinity on, as in `CPU_MULTICORE_OPTIMIZATION_REPORT.md`: Gazebo main thread on cpu2, the rest of the simulator on cpu3–7, host and probes on cpu0–1.
**Evidence:** `evidence/fleet_scaling/runs/F*`. Each run folder has `ctrl/summary.json`, `ctrl/events.log`, `10_wrapper.txt`, mpstat, pidstat, memory, GPU and camera-rate files. Scripts: `evidence/fleet_scaling/scripts/bench_fleet.sh` and `fleet_hover.py`.
**Tags:** VERIFIED (measured here), PLAUSIBLE (inferred), UNKNOWN.

## 1. Method

Each fleet benchmark ran inside a hard 15-minute wall budget that includes launch and cleanup. There was a 12-minute check, the controller deadline was at 12:30 and a watchdog at 13:00. A run was then shut down with `uavsim down`, and any leftover simulator processes in the benchmark container were force-killed.

The controller is `fleet_hover.py`. It is a benchmark, not the mission stack. It runs four phases:

1. **INIT.** It waits for a heartbeat and a 3D GPS fix from every vehicle, then measures 60 s of wall time with all vehicles on the ground. That gives the idle RTF.
2. **ARM.** Each vehicle is put in GUIDED mode, armed, and told to take off vertically to 10 m over its own pad.
3. **HOVER.** All vehicles hold for 60 s of vehicle 0's simulated time. That gives the airborne RTF.
4. **LAND.** All vehicles land. A run counts as COMPLETED when every vehicle has landed and disarmed.

RTF (real-time factor: simulated seconds per wall-clock second) is the autopilot clock (`SYSTEM_TIME.time_boot_ms`) divided by host monotonic time, measured per vehicle.

The brief's stop and advance rules were applied:

- **Stop early** if every vehicle's RTF stays below 0.10 for 60 s, if a vehicle is silent for 30 s, or if the deadline is reached.
- **Advance to the next fleet size** only if the run COMPLETED with airborne RTF of at least 0.20.

## 2. Results

| UAVs | Spawned | Airborne | Completed | Idle RTF | Airborne RTF | CPU bottleneck (Gazebo main thread, in flight) | GPU usage (mean / peak) | RAM peak | Wall time | Result |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | 1 | 1 | 0.523 | **0.837** | 81% of one core | 7% / 11% | 2.7 GB | 202 s | COMPLETED |
| 1 (F1r, re-check after reboot) | 1 | 1 | 1 | 0.538 | 0.866 | 73% | 7% / 12% | 2.8 GB | 210 s | COMPLETED |
| 2 | 2 | 2 | 2 | 0.331 | **0.633** | 80% | 13% / 30% | 2.9 GB | 254 s | COMPLETED |
| 4 | 4 | 4 | 4 | 0.192 | **0.422** | 79% | 18% / 43% | 3.2 GB | 389 s | COMPLETED |
| 6 | 6 | 6 | 6 | 0.132 | **0.304** | 78% | 12% / 60% | 3.4 GB | 536 s | COMPLETED |
| 8 (F8, 2026-11-08) | 8 | 8 | 8 landed | 0.102 | 0.235 (partial) | 77% | 15% / 59% | 3.7 GB | n/a | USER-STOPPED mid-hover; superseded by F8b |
| 8 (F8b) | 8 | 8 | 8 | 0.101 | **0.247** | 73% | 13% / 45% | 3.7 GB | 671 s | COMPLETED |
| 10 | 10 | 0 | 0 | **0.082** | not reached | n/a (on the ground) | 8% / 58% | 3.9 GB | 216 s | FAILED: early stop, RTF below 0.10 (`RTF_COLLAPSE_0.082`) |

Notes on the table:

- **Airborne RTF is consistent within each run.** In every run, all vehicles' airborne RTF fell within ±0.001 of each other. The 30 s windows on vehicle 0 never varied by more than ±0.01. VERIFIED.
- **Days are comparable to within about 3%.** F1r on 2026-11-09 came in about 3% faster than F1 on 2026-11-08, on a different Spot host. Rows from the two days are comparable to within about that margin. VERIFIED.
- **The 10-UAV result is measured with all vehicles on the ground only.** At 10 UAVs, the idle RTF of 0.082 stayed below the brief's 0.10 floor for the 60 s window while the vehicles were arming, so the controller landed or disarmed them as the rule requires. Its airborne RTF was therefore never measured.
  - Extrapolating the airborne trend (section 4) gives about 0.20. That is PLAUSIBLE, not measured.
  - Measuring it would need a waiver of the 0.10 rule for the ground phase.
- **Camera rate, measured in wall time on vehicle 0:**

  | UAVs | Camera rate (wall time) |
  |---|---|
  | 1 | 7.5 Hz |
  | 2 | 5.8 Hz |
  | 4 | 3.4 Hz |
  | 6 | 2.1 Hz |
  | 8 | 1.1–1.9 Hz |

  At 8 UAVs, 1.9 Hz wall ÷ 0.247 RTF ≈ 7.7 Hz of simulated time against an official 10 Hz. So at large fleets, sensor delivery also starts to lag in simulated time. PLAUSIBLE; there is one sample per run.
- **No flight problems in any completed run.** None reported a crash, an EKF failure or a pre-arm failure. Every vehicle that took off landed and disarmed. VERIFIED.

## 3. Separate maxima

| Question | Answer | Evidence |
|---|---|---|
| Largest fleet initialised (heartbeat and 3D fix on every vehicle) | **10** | F10 |
| Largest fleet simultaneously airborne | **8** | F8b, and F8 |
| Largest fleet completed (all took off, hovered and landed) | **8** | F8b |
| Largest fleet with airborne RTF ≥ 0.50× | **2** (0.633; 4 UAVs reached 0.422) | F2, F4 |
| Largest fleet with airborne RTF ≥ 0.20× | **8** (0.247) | F8b |

## 4. Bottleneck analysis

- **One thread sets the speed.** At every fleet size, the Gazebo main thread uses 73–81% of its own core; the rest of its time is spent waiting at the per-step barrier. The render and sensors thread uses 26–37%. Each `arducopter` uses about 6.5% and each `mavproxy` about 8.5%, spread over cpu3–7. The host is never CPU-saturated overall: cores 3–7 and 0–1 have spare capacity. VERIFIED.
- **Cost grows linearly with each UAV.** The wall time needed per simulated second is 1/RTF:

  | UAVs | Airborne (s) | Idle, on the ground (s) |
  |---|---|---|
  | 1 | 1.19 | 1.91 |
  | 2 | 1.58 | 3.02 |
  | 4 | 2.37 | 5.20 |
  | 6 | 3.29 | 7.59 |
  | 8 | 4.05 | 9.94 |
  | 10 | not measured | 12.2 |

  Each extra UAV adds about **0.41 s** of wall time per simulated second when airborne and about **1.15 s** on the ground. Ground contact is expensive in DART: on the ground, each vehicle costs about three times as much as in the air. VERIFIED (fitted from the measurements above).
- **Implication for missions.** A fleet should spend as little time as possible on the ground with the simulator running. With 10 or more UAVs, the launch phase itself falls below 0.10×. PLAUSIBLE.
- **Not the bottleneck:** GPU (averages 7–18%, 252–600 MiB VRAM), RAM (under 4 GB of 55 GB), disk and network. VERIFIED.
- **Why more cores do not help.** Physics for one world runs on one thread in this Gazebo and DART build (see the CPU report, section 4A). Extra vCPUs at the same clock speed would not raise the RTF. VERIFIED for the software; the hardware conclusion is PLAUSIBLE.

## 5. Is the Spot VM sufficient?

| Use | Sufficient? |
|---|---|
| 1–2 UAV development and mission testing at ≥ 0.6× | **Yes** |
| 4–8 UAV fleet tests | **Works but slow.** At 8 UAVs, a 10-minute simulated mission takes about 40 minutes of wall time, plus about 10 s of wall time per simulated second while on the ground |
| 10 UAVs | **No**, under the 0.10 rule: the fleet cannot get through the ground phase |
| Reliability | **Spot evictions:** the worker rebooted twice during this work. Long runs need `nohup` and resumable scripts, which are now in place |

## 6. Hardware recommendation (decision gate: requires approval; nothing was purchased, resized, created or deleted)

1. **Keep GPU rendering.** The same single-UAV run on the CPU-only main VM reached 0.174× airborne, against 0.79–0.87× on the T4. VERIFIED (GPU benchmark report). The T4 itself is far from saturated, so a bigger GPU is **not** needed.
2. **What would help is a faster single core, not more cores.** The critical path is one thread, and the EPYC 7V12 (Zen 2, up to 3.3 GHz) sets its speed.
   - Candidates are a GPU VM with a newer, higher-clocked CPU, such as the NVadsA10 v5 family (EPYC 74F3, Zen 3, up to about 4.0 GHz), or a high-clock CPU VM paired with GPU rendering.
   - The expected gain, from Zen 2 to Zen 3 at a higher clock, is roughly 1.3–1.5× in RTF at every fleet size. PLAUSIBLE: estimated from clock speed and IPC, **not measured**. It should be confirmed with one F1 and one F8 run on any candidate before committing.
   - Even at 1.5×, 10 UAVs would idle at about 0.12× and fly at about 0.30×. The ground-contact cost per UAV remains the limiting factor.
3. **Other options, not hardware:** these would raise fleet RTF without changing any official physics, and none has been tested.
   - Run 1–2 UAV development on this VM and keep large-fleet runs for validation.
   - Launch the fleet promptly to cut ground time.
   - Try the remaining reversible scheduling options from the CPU report, section 6 (pin the render thread, raise the main thread's priority).
4. **Cost and availability.** Spot pricing, quota and region availability for any new SKU are UNKNOWN and need the owner's decision.

## 7. Timeouts, failures and incidents

| Incident | What happened | Effect |
|---|---|---|
| 6→8→10 loop | The loop was attached to the ssh session and died with it (SIGPIPE) after F6 | Restarted detached with `nohup`; about 40 min lost |
| F8, 2026-11-08 | Stopped by the user for a VM shutdown, mid-hover | All 8 landed and disarmed; `uavsim down` rc=0. Kept as evidence, superseded by F8b |
| Spot reboot overnight | The worker rebooted | Container recreated with `04_start_gpu_container.sh`; F1r re-check run |
| F10 | Early stop by the brief's RTF < 0.10 rule (0.082) before takeoff | No crash, all 10 initialised; `uavsim down` rc=0 at 216 s |
| Budget | No benchmark exceeded the 15-minute budget. Longest: F8b at 671 s, including cleanup | None |

No physics, world, collision, timestep, gravity, solver, dynamics, sensor or scoring setting was changed. CPU affinity is the only change, and it disappears when the simulator processes exit.

## 8. Commands

```bash
# worker (detached, survives ssh loss)
bash ~/gpu_worker/bench/scripts/04_start_gpu_container.sh
cd ~/gpu_worker/bench/fleet && nohup setsid bash run_resume.sh > run_resume.out 2>&1 < /dev/null &
# one size by hand
bash ~/gpu_worker/bench/fleet_scripts/bench_fleet.sh ~/gpu_worker/bench/fleet/F<N> <N> affinity
# main VM: copy back (tlogs excluded)
rsync -a --exclude '*.tlog*' pushpak-spot:gpu_worker/bench/fleet/F<N> phase_reports/phase_2E/evidence/fleet_scaling/runs/
```

**Stopped at the hardware and fleet-size decision gate.** The next development phase has not been started.
