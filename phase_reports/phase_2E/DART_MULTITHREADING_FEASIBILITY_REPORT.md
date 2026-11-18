# PUSHPAK UAV-X: DART 6.20 Multithreaded Physics Feasibility (Phase 2E)

**Date:** 2026-11-09, 16:45–17:35 UTC. A Spot eviction happened during the session.
**Worker:** `pushpak-spot` (NC8as_T4_v3, EPYC 7V12, 8 vCPU, Tesla T4).
**Official environment:** unchanged. Image `theamanansari/meity-uav-challenge@sha256:fffd75d1…`. Official world `rescue.sdf`, official parm, seed 1308, CPU affinity as in the CPU report.
**Evidence:** `evidence/dart_multithreading/`.
- `runs/P8`, `runs/P1`, `runs/P8a`: fleet runs with a `perf` side profiler.
- `analysis/stage_breakdown.txt`, `analysis/flat_all.txt`: profiles.
- `analysis/source_checkouts.txt`: upstream source revisions inspected.
- `scripts/`.

**Tags:**
- VERIFIED: checked here, in the binaries, the source or a measurement.
- REPORTED: stated upstream and not checked here.
- PLANNED: not done yet.
- BLOCKED: cannot be done as things stand.
- UNKNOWN: not established.

## Summary

**As released, DART 6.20.3's `World::setNumSimulationThreads()` would not run any part of our physics step in parallel at 1–10 UAVs.** VERIFIED from source.
- Every parallel path in 6.20.3 has a minimum workload size, and a 10-UAV world is far below each of them:
  - at least 128 skeletons or constraint islands;
  - at least 512 contacts and 64 colliding pairs;
  - at least 1024 contact pairs for the surface prepass.
- The parallel collision path only applies to DART's own collision detector. Gazebo uses the ODE detector.

**Profiling the real simulator shows the cost is in different places on the ground and in the air.** VERIFIED, measured. These are shares of the Gazebo physics thread's time.
- **On the ground with 8 UAVs:** the per-island constraint (LCP) solve dominates at about 35%. This part could in principle run in parallel, because UAVs on the shared static ground are separate islands.
- **In flight with 1 UAV:** ODE collision detection dominates at about 46%, mostly the broadphase over the world's 830 collision shapes. Constraint solving is only about 1%. DART 6.20 threading does not touch the ODE detector at all.

**Conclusion.** Running DART 6.20 as released would give no in-flight gain and no ground-phase gain at our fleet sizes. A gain needs a patched DART (lower thresholds) and a rebuilt gz-physics plugin, and it would mainly help the ground phase. That also changes the physics library version, which counts as a change to official physics behaviour (section 11).

**Stopped at the feasibility gate.** No isolated build or threaded benchmark was run (PLANNED, needs approval). The reasons are in section 7.

## 1. Exact current dependency versions (VERIFIED, inside the official image)

| Component | Version / value | Source |
|---|---|---|
| OS | Ubuntu 22.04.5 | `/etc/os-release` |
| Gazebo Sim | 8.15.0 (`libgz-sim8 8.15.0-1~jammy`) | `gz sim --version`, dpkg |
| gz-physics | 7.8.0 (`libgz-physics7-dartsim 7.8.0-1~jammy`) | dpkg |
| DART | **6.13.2** (`libdart-core+collisions+odelcpsolver6.13 6.13.2+ds1-1~osrf2~jammy`) | dpkg, `libdart.so.6.13.2` |
| Physics plugin | `libgz-physics7-dartsim-plugin.so.7.8.0` | file, `ldd` |
| Plugin links to | `libdart.so.6.13`, `libdart-collision-ode.so.6.13`, `libdart-collision-bullet.so.6.13`, `libdart-external-odelcpsolver.so.6.13`, `libode.so.8`, `libBulletCollision.so.3.05`, `libfcl.so.0.7`, `libccd.so.2`, `libgomp.so.1` | `ldd` |
| Collision detector | **ODE**: `GzOdeCollisionDetector`, the gz-physics dartsim default. The world's `<physics type="ignore">` sets no detector | gz-physics `WorldFeatures.cc`, `WorldFeatures_TEST.cc`; `rescue.sdf` lines 12–15 |
| Constraint solver | `BoxedLcpConstraintSolver` with `DantzigBoxedLcpSolver` (ODE LCP code) | plugin strings; profile symbols `dart::external::ode::dSolveLCP` |
| Step | 1 ms, `real_time_factor 1.0`, gravity −9.8 | `rescue.sdf` |
| World size | 830 `<collision>` elements, 1 ground `<plane>` (the only plane collision) | `rescue.sdf` |
| Does gz-sim link DART? | **No.** Only the dartsim engine plugin links DART | `ldd libgz-sim8.so`, `libgz-sim-physics-system.so` |
| Threading API in DART 6.13.2 | **None.** No `setNumSimulationThreads`, no thread pool, no OpenMP use in `libdart.so.6.13.2` | `nm -DC` on `libdart.so.6.13.2`; v6.13.2 source |

**Correction to the brief:** the installed DART is 6.13.**2**, not 6.13.0.

## 2. Upstream DART multithreading implementation

Source inspected at tag **v6.20.3** in a clone of `dartsim/dart`.

| PR | Title | State | Where |
|---|---|---|---|
| #3071 | Expose opt-in simulation threading controls | merged 2026-06-21, commit `0350480` | REPORTED (GitHub) and VERIFIED (git) |
| #3111 | Constrain unsafe parallel island solves | merged 2026-06-20, commit `d93fc05` | REPORTED and VERIFIED |
| #3149 | Parallelize default contact constraint rebuilds | merged 2026-06-25 into `release-6.20`, commit `e1dc1f3`; in v6.20.0–v6.20.3 | REPORTED and VERIFIED (git) |

### API (VERIFIED)

```
World::setNumSimulationThreads(n)   // default 1 = historical serial path; 0 = hardware_concurrency
  -> creates World::mSimulationThreadPool (n-1 workers)
  -> ConstraintSolver::setNumSimulationThreads(n)
       -> mConstraintThreadPool (n-1 workers)
       -> configureDARTCollisionThreads(detector, n)   // only if dynamic_cast<DARTCollisionDetector*>
```

### What can run concurrently, and when (VERIFIED, v6.20.3 source)

| Stage | Parallel path | Condition for it to run in parallel | Our case (≤ 10 UAVs, ODE detector) |
|---|---|---|---|
| Per-skeleton forward dynamics and velocity/position integration (`World::step`) | `parallelForIndexRange` | threads > 1 **and at least 128 skeletons** (`World.cpp:1236`) | about 13–15 skeletons in total: **serial** |
| Clearing skeleton constraint state | `mConstraintThreadPool` | at least 128 skeletons (`ConstraintSolver.cpp:1417`) | **serial** |
| Collision detection | DART collision thread pool | **only for `DARTCollisionDetector`** (`configureDARTCollisionThreads`) | ODE detector: **never** |
| Contact constraint rebuild (#3149) | constraint pool | at least 512 contact candidates **and** at least 64 colliding pairs, built-in contacts only, no shared non-skipped body | 8 UAVs ≈ 8–10 pairs: **serial** |
| Default contact-surface prepass | constraint pool | at least 1024 pairs (`ConstraintSolver.cpp:2333`) | **serial** |
| Constraint-island (LCP) solve (#3111) | `solveConstrainedGroups` → `parallelFor` | threads > 1, **at least 128 constrained groups**, no manual constraints, built-in deterministic solver (Dantzig qualifies), no custom contact constraint, no shared non-reactive dependency | at most 10 groups: **serial** |
| Collision broadphase, island building, constraint-group construction | none | always serial | serial |

The 128, 512, 64 and 1024 values are hard-coded `constexpr` literals with no runtime setting. VERIFIED.

### Determinism (VERIFIED, by reading the code; not tested)

Parallel island solves are limited to deterministic built-in solvers. PGS with randomisation is excluded (`isParallelSafeBuiltInBoxedSolver`). Each island is solved independently, so results should not depend on thread count. #3149 adds tests comparing serial and threaded results (REPORTED).

### Thread synchronisation

Persistent worker pools are joined with a barrier on every `parallelFor` call. That happens up to 4–6 times per 1 ms step when the paths are active. VERIFIED that the structure exists; the cost at 1 ms steps is UNKNOWN.

## 3. Gazebo Harmonic compatibility

| Question | Finding | Tag |
|---|---|---|
| Is DART 6.20 binary-compatible with the installed plugin? | **No.** The plugin needs the `libdart.so.6.13` soname, and the 6.13.2→6.20.3 source diff is 902 files. Replacing the library underneath would not load or would be ABI-unsafe | VERIFIED (soname); ABI-unsafe is PLAUSIBLE |
| Does gz-physics7 support DART 6.20? | **Yes, at source level, from gz-physics 7.9.0.** It carries the DART 6.20.0 compatibility backport #1127 (`8d46344c`, TriMesh in `CustomMeshShape`), released 2026-10-29. The image ships 7.8.0, which does not have it | VERIFIED (git tags) |
| Does gz-sim8 need a rebuild? | **No.** gz-sim does not link DART; only the dartsim engine plugin does | VERIFIED (`ldd`) |
| Can the thread count be set from SDF? | **No.** Neither gz-physics7 nor gz-sim8 reads any DART thread setting. `WorldFeatures.cc` only handles the collision detector and the solver | VERIFIED |
| Isolated loading | Possible without touching `/usr`: put the rebuilt plugin and DART in a separate prefix and select it through `GZ_SIM_PHYSICS_ENGINE_PATH`, or the Physics system's `<engine><filename>` in a **copy** of the world, plus `LD_LIBRARY_PATH` | PLAUSIBLE (standard gz mechanism; not tried here) |

## 4. Required integration modifications (PLANNED; none done)

1. Build DART **v6.20.3** into an isolated prefix (for example `/opt/dart620` in a throwaway container, or a derived image). It needs the collision-ode and collision-bullet components and the same ODE (libode8) and Bullet.
2. Rebuild the **gz-physics7 7.9.0** dartsim plugin only, against that prefix.
3. **Patch the plugin** so it calls `world->setNumSimulationThreads(N)`, with N taken from an environment variable, for example `GZ_DARTSIM_THREADS`. It would go in `SDFFeatures::ConstructSdfWorld` or `EntityManagementFeatures::ConstructEmptyWorld`. This is about 10 lines.
4. **Patch DART** to lower the hard-coded 128 / 512 / 64 / 1024 thresholds, or to make them configurable. Without this, steps 1–3 run exactly the serial path. This is a non-upstream DART modification.
5. **Turn off the new 6.20 default behaviours** so the physics matches the official 6.13 behaviour as closely as possible. Resting-body deactivation (sleeping, #3086) is **on by default** in 6.20: `DeactivationOptions::mEnabled = true` (VERIFIED). The plugin patch must set it to `false`. Other default changes between 6.13 and 6.20 (contact budget, warm starting, contact-surface caching) are UNKNOWN until diffed.
6. No change to the official world SDF is needed. Use an alternate engine path or a world copy, and never touch the official file.

Estimated effort: about 1 phase (45 min) for steps 1–3 and 5, which compile on 8 cores (DART about 15–25 min, the plugin about 5 min). Step 4, plus a correctness comparison, is a second phase. PLAUSIBLE.

## 5. Independent-island analysis (VERIFIED, source)

- Islands are union-find groups of skeletons joined by active constraints. `ContactConstraint::uniteSkeletons()` returns early unless **both** bodies are reactive (mobile). This holds in v6.13.2 (`ContactConstraint.cpp:830`) and v6.20.3 (`:1393`).
- Each UAV model (body, rotors, gimbal: one articulated skeleton) is one island when it touches only static geometry.
- Two UAVs fall into one island only if they touch each other, which a fleet should never do.

## 6. Shared-ground contact analysis

**8 UAVs on the same static ground plane are 8 independent islands; the shared ground does not force serial execution.** VERIFIED (source).
- The ground is a static, non-reactive skeleton, so it is never united into an island.
- v6.20.3 explicitly exempts a shared fixed contact support from the "shared dependency" serial fallback (`sharedFixedContactSupport`, `ConstraintSolver.cpp:3501`). So many islands resting on one static body may still be solved in parallel, **as long as there are at least 128 groups.**
- Experimental check of island count at runtime: **not done.** It needs the instrumented build (PLANNED).

## 7. Prototype results

**No threaded prototype was built or run.** PLANNED, needs approval. The reasons:
1. The source shows the released 6.20.3 thread setting is a no-op for our scene sizes (section 2). Benchmarking 1/2/4/8 threads unpatched would only measure the 6.13→6.20 version change, not threading.
2. A useful prototype needs a non-upstream DART patch (section 4, step 4) and changes the physics library version. That should be the user's decision.
3. The phase budget (30–45 min) and a Spot eviction during this session. P8a, the 8-UAV in-flight profile, was lost while `uavsim up` was running.

What was measured instead is the **profile of the official, unmodified simulator**. It bounds what any DART threading could gain.

| Run | UAVs | Phase | Result | RTF (with profiler) | Notes |
|---|---|---|---|---|---|
| P8 | 8 | ground | FAILED early stop `RTF_COLLAPSE_0.097` before takeoff | idle 0.097 | F8b, without the profiler, idled at 0.101. The profiler overhead (~4–10%) pushed it just under the brief's 0.10 floor. Ground profile captured |
| P1 | 1 | ground and air | COMPLETED | idle 0.498, air 0.777 | F1r, without the profiler: 0.538 / 0.866 |
| P8a | 8 | air | LOST (Spot eviction during `up`) | n/a | No data |

### Main physics thread breakdown

`perf record -F 499 -t <gz main TID>`, 20 s, self time. Exported symbols are resolved exactly. Internal DART symbols are assigned to the nearest exported symbol, so the split between categories is approximate (PLAUSIBLE ±5 points). The per-library totals are exact (VERIFIED).

| Stage | 8 UAVs, ground | 1 UAV, ground | 1 UAV, air |
|---|---|---|---|
| Constraint / LCP solve (per island) | **35.4%** | 24.8% | 0.9% |
| Other DART dynamics and kinematics (forward dynamics, integration, frames) | 23.5% | 19.4% | 13.2% |
| Collision detection (ODE hash-space broadphase and narrowphase) | 8.8% | 26.4% | **45.7%** (`dxHashSpace::collide` alone 24.7%) |
| Contact constraint build | 5.5% | 4.4% | 1.4% |
| libc allocator (DART per-step allocations) | 11.9% | 13.7% | 16.6% |
| gz-sim ECS, systems and plugins (ArduPilot, sensors, lift-drag) | 10.3% | 5.8% | 14.1% |
| Kernel and other | 2.9% | 3.8% | 6.3% |

Exact per-library totals for 8 UAVs on the ground: `libdart` 52.8%, `odelcpsolver` 13.9%, libc 12.1%, `libode` 6.0%, `libgz-sim8` 5.3%, physics-system 2.4%, dartsim plugin 1.4%.

### Reading of the breakdown

- **In flight, the step is collision-bound.** The ODE broadphase rescans the whole hash space of the world's 830 static collision shapes every 1 ms. In DART 6.20 that runs serially, threads or not.
- **On the ground, the step is constraint-bound.** The LCP per island grows with the number of UAVs. This is consistent with the earlier finding that on the ground each UAV costs about three times as much as in the air (`FLEET_SCALING_REPORT.md` §4).

### Upper bound (PLAUSIBLE, Amdahl, not measured)

This assumes a patched DART, 4 threads, perfect scaling of the per-island LCP and per-skeleton dynamics, and zero synchronisation cost.

| Case | Parallel fraction of physics-thread time | Maximum physics-thread speedup |
|---|---|---|
| 8 UAVs, ground | about 35–55% | 1.4–1.7× |
| 8 UAVs, air | not profiled. From 1 UAV it is probably about 10–25%, mainly per-skeleton dynamics | about 1.1–1.2× |

Real gains would be lower. At a 1 ms step, the barrier cost of 4–6 `parallelFor` calls per step (tens of µs each) is significant against a step of about 1–4 ms of wall time.

## 8. Per-core utilisation

Not measured for a threaded build (BLOCKED, no prototype). For the official build, see `FLEET_SCALING_REPORT.md` §4: one physics thread at 73–81% of its core, with spare capacity on cpu3–7 and cpu0–1. Per-core `mpstat` for P1 and P8 is in `runs/P*/12_mpstat.txt`.

## 9. RTF comparison

| UAVs | Official baseline, air | DART 6.20 unpatched | DART 6.20 patched |
|---|---|---|---|
| 1 | 0.866 | not run: expected about the same (serial path) | not run |
| 2 | 0.633 | not run | not run |
| 4 | 0.422 | not run | not run |
| 8 | 0.247 | not run | not run; upper bound in §7 |
| 10 | not reached (idle 0.082) | not run | not run |

## 10. Numerical correctness

Not tested (PLANNED). A comparison would need:
- the same seed and the `fleet_hover.py` profile;
- tlogs from DART 6.13 single-threaded, 6.20 with 1 thread, and 6.20 with N threads.

It would then compare:
- position, velocity, attitude and rates in `LOCAL_POSITION_NED` and `ATTITUDE`;
- takeoff, hover and landing times;
- contact forces at touchdown.

The 6.13→6.20 comparison is the critical one. 6.20 with 1 thread against 6.20 with N threads is expected to match, because the island solves are independent and the solver is deterministic (PLAUSIBLE).

## 11. Limitations

- **A version change is a physics change.** DART 6.20 differs from 6.13.2 in 902 source files, including contact handling, warm-starting and deactivation defaults. Any 6.20 result is not "official physics" and cannot be used for competition-equivalence claims without a validation run against 6.13.2.
- The thresholds that would make threading useful at our sizes are hard-coded upstream. Lowering them is a local fork that upstream does not test at 1 ms with fewer than 128 islands.
- **The in-flight bottleneck (ODE broadphase over static world geometry) is outside DART's threading entirely.** Switching to DART's own collision detector, which is threaded, would change collision results and is **not allowed** under the brief's rule on official physics.
- The category split is approximate (stripped DART symbols). The 8-UAV in-flight profile was lost to an eviction. The profiler itself costs about 4–10% RTF.

## 12. Recommended production implementation

1. **Do not adopt DART 6.20 threading for production.**
   - As released it gives no gain at our scale (VERIFIED from the thresholds).
   - The patched version changes the physics library, and so the official physics.
   - The in-flight bottleneck it cannot touch.
2. If the user still wants the experiment, run it as **one isolated phase, "2E-DART"** (PLANNED, needs approval):
   1. In a throwaway container from the same image, build DART 6.20.3 and gz-physics 7.9.0 into `/opt/dart620`.
   2. Patch the plugin so `GZ_DARTSIM_THREADS` sets the thread count, with deactivation off.
   3. Build a second DART with the 128/512/64 thresholds lowered to 2.
   4. Run F1 and F8 with 1 and 4 threads, using unchanged scripts and the 15-minute budget.
   5. Compare tlogs against the 6.13.2 baseline.
   6. Do 10 UAVs only if F8 passes.
3. **Options with better expected value for the same effort** (all need approval; none tested):
   - Shorten the ground phase in missions. Ground contact is the costly part.
   - Use a faster single-core VM, as in `FLEET_SCALING_REPORT.md` §6. It speeds up every stage, including the serial ODE broadphase.
   - Investigate why the ODE hash space rescans the static trees each step. This could be a gz-physics or ODE space-configuration issue, worth a read-only look. It must not change world geometry.

**Stopped at the feasibility and benchmark decision gate.** Nothing in the official environment, the competition physics or Azure was changed. The upstream clones (`~/dartmt/dart`, `~/dartmt/gz-physics`) and the symbol copy (`~/dartmt/symfs`) are on the worker only and can be removed.
