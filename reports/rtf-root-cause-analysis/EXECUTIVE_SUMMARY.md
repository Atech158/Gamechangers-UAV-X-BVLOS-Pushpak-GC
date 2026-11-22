# RTF Root-Cause Analysis: Executive Summary

| | |
|---|---|
| Date | 2026-11-22 |
| Mode | Read-only investigation. No simulator, test or benchmark was run; the Spot worker was not accessed; no Azure action; no configuration was changed. Python was used only for arithmetic on recorded logs and counting asset files |
| Base | `main` `21ae30f`; organizer UAVSim `d42d39e` (tree `6b1dcf02…`); gz-sim 8.15.0, gz-physics 7.8.0, DART 6.13.2 with the ODE detector and Dantzig LCP; ArduCopter SITL (JSON FDM, `lock_step: true`); 1 ms step |
| Reports | `HISTORICAL_RTF_SCALING`, `DART_PHYSICS_AND_COLLISION_AUDIT`, `ARDUPILOT_LOCKSTEP_ANALYSIS`, `CAMERA_RENDERING_PIPELINE_AUDIT`, `MULTICORE_CPU_UTILIZATION_ANALYSIS`, `SIMULATOR_ENGINE_COMPARISON`, `AZURE_GPU_VM_RESEARCH`, `ROOT_CAUSE_EVIDENCE_MATRIX`, `OPTIMIZATION_ROADMAP`, `FUTURE_PROFILING_EXPERIMENTS`. Data in `evidence/` |

## 1. Top five bottlenecks

1. **One serial Gazebo main thread sets the RTF** (VERIFIED). Physics, ECS, plugins and the lock-step receive all run on it. It is 77–92% busy at every fleet size, and the host is never more than 35% busy. More cores do not help; faster cores do (T4 → A10: 1.41–1.47×).
2. **Per-UAV physics work grows linearly, about 2.8× higher on the ground** (STRONGLY SUPPORTED). Wall time per simulated second:

   | Worker, state | Fit |
   |---|---|
   | T4, ground | 0.717 + 1.147·N |
   | T4, air | 0.764 + 0.412·N |
   | A10, ground | 0.608 + 0.729·N |

   The ground share is the DART LCP contact solve (35% of the step at 8 UAVs on the ground, 0.9% in the air).
3. **A fixed ODE broadphase cost over about 830 static collision shapes every 1 ms step** (VERIFIED as a cost: 24.7% of the main thread in the air, 13.9% on the ground at 1 UAV). The reason inside the broadphase is INFERRED.
4. **DART 6.13 heap-allocator overhead: 12–17% of the main thread** (VERIFIED share).
5. **Lock-step plus barrier latency** inside the fixed per-step cost (VERIFIED: 0.36–0.39 ms per step). The split between ArduPilot, the barrier and the sensors wait is UNKNOWN. It is **not** what makes fleets slow: the main thread's busy share does not fall with N.

**Separately, CPU-only rendering is a hard blocker** (VERIFIED): cameras at 0.16 Hz instead of 10 Hz on the Zen 5 VM. A GPU is mandatory.

## 2. What is actually VERIFIED

**VERIFIED:**
- The serial main thread (B1).
- The profile shares (B3, B4).
- The lock-step mechanism and total wait (B5).
- CPU-rendering starvation (B6).
- The gimbal collision meshes are **not** a cost here (disproved: narrowphase < 0.2%).
- Low host contention.
- UAV visual meshes of about 0.38 M triangles each (counted).

**Not VERIFIED:**
- **STRONGLY SUPPORTED:** linear scaling and the ground penalty (B2).
- **UNKNOWN:** the wait split, contacts per grounded UAV, where the A10's missing frames are lost, render time per camera on a GPU, and any airborne number on the A10 or newer CPUs.

## 3. Why fleet scaling degrades so severely

Every UAV adds a fixed slice of serial work on the one main thread. That is dynamics, contacts, plugins and sensors: about 1.15 ms of wall time per simulated millisecond on the ground, and about 0.41 ms in the air, on the T4.

- Nothing in that path is parallel.
- Ten UAVs therefore need about 12 s of wall time per simulated second on the ground (measured 0.082 RTF) and about 4.9 s in the air (extrapolated 0.205).
- The growth is linear, not quadratic. UAV–UAV contact plays no part.

## 4. Identifiable inefficiencies in our Gazebo installation

Nothing is misconfigured on our side (affinity aside). The inefficiencies are structural to Harmonic + DART 6.13:
- a per-step rehash of the static forest geoms;
- per-step heap allocations;
- a fully solved resting contact for every grounded UAV;
- a one-thread step.

Two asset-level facts matter only for rendering:
- about 0.38 M triangles per UAV of visual mesh;
- shadows on for about 1,500 shadow-casting visuals.

Neither may be changed without organizer approval.

**An execution-level gap exists on SMT VMs:** the unpinned main thread migrated 7.4k times per second on the A10.

## 5. Can newer DART help?

**Partly; not enough.**
- 6.19–6.20 target the same hot spots: allocations, the constraint-solver hot path, ODE pair lookups, contact-heavy scenes, sleeping.
- The Amdahl bound is ≤ 1.4× on the ground and ≤ 1.2× in the air.
- It does not touch the static broadphase.
- It requires rebuilding the Harmonic dartsim plugin (only Jetty ships DART 6.16.6).
- It is a physics change: sleeping must be off, and it needs validation.

## 6. Do Bullet or Webots offer a credible advantage?

**Not established.**
- **Bullet collision detector:** the most interesting physics experiment, because its AABB tree may remove the static rehash cost. It changes contact generation, so validation is needed.
- **Bullet-Featherstone engine:** high risk. Support for our nested gimbal, its limits-based fixed joint and the infinite plane is unverified.
- **Webots:** a flat-world 2-UAV smoke test only. There is no forest, gimbal or POI spawning, and it is not the organizers' simulator. Not viable for competition equivalence today.

## 7. Strongest Azure CPU + GPU candidates

| Rank | SKU | CPU and GPU | Spot price | Main caveat |
|---|---|---|---|---|
| 1 | `Standard_NV12ads_V710_v5` | EPYC 9V64F, Zen 4, **4.3 GHz all-core**, ½ V710 | $0.185/h East US; not offered in Central India | AMD GPU: OpenGL/EGL in the container unverified |
| 2 | `Standard_NC24lds_xl_RTXPRO6000BSE_v6` | Xeon 6, up to 4.2 GHz, ¼ RTX PRO 6000 (NVIDIA path) | $0.292/h Central India | vGPU driver and EGL unverified |
| 3 | `Standard_NV12ads_A10_v5` | Same per-core speed as the measured NV6 | $0.235/h Central India | Proven driver and EGL path |

- **CPU-only SKUs** (for example the Zen 5 Fasv7) are unusable at full fidelity.
- **A bare-metal desktop with a Zen 5 or i9 at 5+ GHz and an NVIDIA GPU** is plausibly 1.6–1.9× faster per core than the A10 worker. That makes it the best performance reference (INFERRED).

## 8. Highest-value fixes to test first

1. Profiling that resolves the unknowns (E1 off-CPU split, E2 contact count, E3 broadphase attribution, E5 camera loss point and render time).
2. Main-thread pinning with an idle SMT sibling (I-1).
3. A drop-in allocator (E4).
4. Shorter grounded phases in mission design (I-2, our code).
5. One fast-hardware calibration run (E7 / E9) including 10 UAVs (E10).

## 9. Measurements still required

- E1, E2, E3 and E5.
- Airborne RTF on the A10 or a newer CPU at N = 4 and 10.
- A per-core benchmark on a candidate VM or a bare-metal desktop.
- The Zen 5 2-UAV evidence still on the worker (BLOCKED).

## 10. Is there a credible path to RTF ≥ 0.70 with 10 UAVs?

**Not with current evidence while keeping full fidelity** (INFERRED).

| Case | Speed-up needed beyond the A10 | Achievable with the safe levers |
|---|---|---|
| Airborne | ≈ 2.35× | ≈ 1.9–2.3× (desktop-class core, pinning, allocator) |
| On the ground | ≈ 5.5× | well short |

- **Airborne:** borderline, and only on the fastest bare-metal hardware.
- **On the ground:** out of reach.
- **Azure VMs alone:** about 1.05–1.25× over the A10, so they cannot reach it.
- **Larger gains need physics changes** (collision detector, newer DART), each requiring validation and organizer agreement, and their size is UNKNOWN until measured.

**Practical target:** fast hardware plus prompt take-off and landing so UAVs spend little time grounded. That plausibly gives about 0.3–0.5 airborne at 10 UAVs on Azure-class hardware (INFERRED). Use 1–4 UAVs for day-to-day development.

## Uncertainties stated openly

- All 10-UAV and airborne figures beyond the T4 are extrapolations.
- The A10 comparison is approximate (±10%: affinity, SMT, Spot host).
- The vendor clock and IPC figures are not measured on our workload.
- The organizers' desktop reference is unsourced.
