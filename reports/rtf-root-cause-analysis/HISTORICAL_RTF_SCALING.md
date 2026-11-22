# Historical RTF and Fleet Scaling

| | |
|---|---|
| Date | 2026-11-22 |
| Mode | Analysis of existing evidence only. Nothing was run; the Spot worker was not accessed |
| Base | `main` `21ae30f`; organizer UAVSim `TheAmanAnsari/meity_grand_challenge` `d42d39e` (tree `6b1dcf02…`) |
| Labels | VERIFIED (read from the original logs), STRONGLY SUPPORTED, INFERRED (model or extrapolation), UNKNOWN, BLOCKED |

## 1. Sources and whether the runs are comparable

| Campaign | Worker | Evidence | Method |
|---|---|---|---|
| Phase 2E fleet scaling (2026-11-08/09) | `Standard_NC8as_T4_v3`: EPYC 7V12 (Zen 2), 8 vCPU, **no SMT**, T4 | `phase_reports/phase_2E/evidence/fleet_scaling/runs/F*/ctrl/summary.json` | `fleet_hover.py`. Idle RTF = autopilot `SYSTEM_TIME` versus host monotonic time over the **first 60 s wall after all heartbeats**. Affinity on (main thread on cpu2). Then the vehicles armed and hovered |
| Post-resize A10 (2026-11-22, `PR_20261122`) | `Standard_NV6ads_A10_v5`: EPYC 74F3 (Zen 3), **6 vCPU = 3 cores with SMT**, 1/6 A10 (GRID 595.91.07) | `reports/post_resize_benchmark/PR_20261122/runs/`; `evidence/a10_runs.csv` | `ground_rtf.py` (passive, sends no MAVLink): the **same 60 s window**, plus a steady window of 120 simulated seconds. No affinity |
| Zen 5 CPU-only (2026-11-22, `Z5_20261122`) | `Standard_F16as_v7`: EPYC 9V45 (Zen 5), 16 vCPU, no SMT, **no GPU** | `reports/zen5_benchmark/Z5_20261122/runs/01_N1_r1`; `evidence/zen5_runs.csv` | Same as A10. Cameras on Mesa llvmpipe |
| Fresh T4 baselines (2026-11-21) | T4, a different Spot host | `perf/rtf-investigation` commit `c3bca15` | Profiled: 1 UAV 0.451–0.461, 2 UAVs 0.304 |

**The same in all of them** (VERIFIED):
- Official scenario `official_1uav.yaml` (sha `198d1dee…`), with only `fleet.count` changed.
- Official parm (sha `82fca059…`, identical to upstream `d42d39e`) and seed 1308.
- World `rescue.sdf` with a 1 ms step; image `fffd75d1…`; gz-sim 8.15.0; DART 6.13.2; cameras 640×480, 2.0 rad, 10 Hz; vehicles disarmed on their pads during the window.

**What differs:**
- **Affinity:** on for T4, off for A10 and Zen 5. Phase 2E measured affinity at +11–15%.
- **Host:** Spot host placement alone moved the T4 1-UAV figure by about 9% (0.523 / 0.538 against 0.451–0.461 on another host).
- **SMT:** none on the T4 and Zen 5 workers; SMT on the A10 worker.
- **Rendering:** the Zen 5 worker rendered on the CPU, so its cameras were starved; see §4.

So comparisons between T4 and A10 are **approximate, about ±10%**. The Zen 5 figure is **not comparable**.

## 2. Measurements (VERIFIED)

**Ground RTF, 60 s window** (steady 120-simulated-second figure in brackets where measured):

| UAVs | T4 | A10 | Zen 5 CPU-only |
|---|---|---|---|
| 1 | 0.523 (F1); 0.538 (F1r) | 0.738 (0.740) | 0.587 (0.595), **cameras at 0.16 Hz: not full fidelity** |
| 2 | 0.331 | 0.487 (0.489) | run finished; evidence left on the worker: **BLOCKED** |
| 4 | 0.192 | 0.279 (0.283; capped at 118.7 sim-s) | not run |
| 6 | 0.132 | — | — |
| 8 | 0.101 (F8b) | — | — |
| 10 | **0.082** (F10) | — | — |

**Airborne RTF, T4:**

| UAVs | RTF |
|---|---|
| 1 | 0.837 |
| 2 | 0.633 |
| 4 | 0.422 |
| 6 | 0.304 |
| 8 | 0.247 |
| 10 | never airborne (`RTF_COLLAPSE_0.082` on the ground) |

**A10 camera rate, simulated time** (`16_camera.json`):

| UAVs | Mean frames per simulated second | Slowest camera |
|---|---|---|
| 1 | 9.66 | — |
| 2 | 8.72 | 7.87 |
| 4 | 8.84 | 8.27 |

## 3. Scaling model (fit to the measurements above; `evidence/fleet_scaling_fit.txt`)

The wall time per simulated second (1/RTF) is linear in the fleet size N, with a fixed part a and a per-UAV part b:

| Worker, state | a (fixed, s) | b (per UAV, s) | Max residual | Label |
|---|---|---|---|---|
| T4, ground (N = 1–10, 6 points) | 0.717 | **1.147** | 0.104 | VERIFIED fit |
| T4, airborne (N = 1–8, 5 points) | 0.764 | **0.412** | 0.048 | VERIFIED fit |
| A10, ground (N = 1, 2, 4) | 0.608 | **0.729** | 0.021 | VERIFIED fit (3 points) |

Reading:
- **Linear, not super-linear.** Every extra UAV adds a constant cost. No growth in N², which pair-wise contact checks between UAVs would produce, is visible up to 10. The UAVs stand 6 m apart and never touch one another. STRONGLY SUPPORTED.
- **On the ground a UAV costs about 2.8× as much as in the air** (1.147 against 0.412). The extra 0.735 s per simulated second per UAV appears only with ground contact. STRONGLY SUPPORTED, and consistent with the profile: on the ground the LCP constraint solve per island reaches 35% at 8 UAVs, against 0.9% in the air (`DART_PHYSICS_AND_COLLISION_AUDIT.md`).
- **The fixed part (0.6–0.8 s per simulated second)** is the cost of an empty step: the ODE broadphase over about 830 static world geoms, the ECS and systems, and one rendering request every 100 sim-ms. It is independent of N.
- **The A10 sped up the per-UAV term 1.57× but the fixed term only 1.18×.** The A10's ground per-UAV cost is lower than the T4's even though its worker has only 3 physical cores. A faster core therefore helps the per-UAV work (dynamics, contacts, plugins) more than the fixed part. **Hypothesis** (INFERRED): the fixed part contains latency-bound waiting (lock-step round trips, the PostUpdate barrier, the render handshake) that a faster core does not shorten.

**Extrapolation to 10 UAVs** (INFERRED, model only):

| Case | 10-UAV RTF | Speed-up needed for 0.70 |
|---|---|---|
| T4, ground | 0.082 (equals the measured F10) | 8.5× |
| T4, airborne | 0.205 | 3.4× |
| A10, ground | 0.127 | 5.5× |
| A10, airborne | **not measured** | — |

The A10 airborne figure would be about 0.29–0.32 if the airborne terms improve the way the ground terms did. That is an assumption, not data.

## 4. Which scaling explanations fit the evidence

| Explanation | Fits? | Why |
|---|---|---|
| Linear growth of per-UAV work | **Yes** (STRONGLY SUPPORTED) | Fits with residual ≤ 0.10 s; the profile grows in the per-skeleton stages |
| More collision or contact processing | **Yes, on the ground only** (STRONGLY SUPPORTED) | Ground costs 2.8× air; the LCP share grows with N on the ground. In the air there are no contacts, and the collision cost is the fixed broadphase |
| Repeated per-vehicle plugin overhead | **Part of b** (INFERRED) | At 1 UAV in the air, gz-sim ECS, systems and plugins take 14% of the main thread. Each vehicle adds ArduPilotPlugin (JSON state built and sent every 1 ms), 3 JointPositionControllers and IMU, magnetometer, barometer and navsat sensors. Its share of b is UNKNOWN |
| ArduPilot lock-step wait | **Not the scaling cause** (STRONGLY SUPPORTED) | The main thread stays 77–92% busy at every N (T4 73–89%, A10 88–92%). If waits grew with N, the busy share would fall. It does not. See `ARDUPILOT_LOCKSTEP_ANALYSIS.md` |
| CPU scheduling contention | **No** (VERIFIED for T4 and A10) | Host CPU 32–35% on A10, ≤ 35% on T4; run-queue wait 0.1%; steal 0 (though Hyper-V hides real steal) |
| Camera rendering or transport | **Small on GPU; dominant on CPU** | GPU 2–18% busy; camera at 8.7–9.7 Hz in simulated time on A10. On llvmpipe, rendering starves; see the camera audit |
| Synchronization barriers | **In the fixed part** (INFERRED) | The PostUpdate barrier and the sensors handshake occur once per step, not per vehicle. The split is UNKNOWN (no `perf sched` data) |

## 5. Uncertainties

- **Airborne:** no airborne A10 or Zen 5 data exists, so the 10-UAV airborne figures are extrapolations.
- **A10 fit:** it rests on 3 points, the 4-UAV one capped at 118.7 simulated seconds, and the A10 worker had only 3 physical cores.
- **Spot variance:** ±9% between Spot hosts with the same SKU; no repetitions exist for A10 2 and 4 UAVs.
- **Zen 5 2-UAV run:** finished, but its evidence remains on the worker (BLOCKED while Grokbot holds it).
