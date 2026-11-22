# Root-Cause Evidence Matrix

**Labels:**

| Label | Meaning |
|---|---|
| VERIFIED | Measured or read from source |
| STRONGLY SUPPORTED | Several independent measurements agree |
| INFERRED | Model or reasoning, not measured |
| UNKNOWN | — |
| BLOCKED | — |

CPU utilisation percentages alone were never used as proof; every claim names its source.

| # | Suspected bottleneck | Existing evidence | Confidence | How to verify | Potential fix | Fidelity risk |
|---|---|---|---|---|---|---|
| B1 | **The Gazebo main thread is serial and sets RTF** | Busy 77–92% on its own core at every N; host ≤ 35%; DART 6.13 and gz-physics have no threading API; extra cores did not help (A10 with 3 cores beat T4 with 8) | **VERIFIED** | — | Faster per-core CPU; pinning | None |
| B2 | **Per-UAV main-thread compute grows linearly; on the ground about 2.8× the airborne cost** | Fits 0.717 + 1.147 N (ground) and 0.764 + 0.412 N (air), residual ≤ 0.10; profile: LCP 0.9% in the air → 25% (1 UAV) → 35% (8 UAVs) on the ground | **STRONGLY SUPPORTED** | E2 (contact count) | Faster core; shorter ground phase in missions; newer DART (validated) | None / none / **yes** |
| B3 | **A fixed per-step ODE broadphase over about 830 static geoms** | `dxHashSpace::collide` 24.7% self in the air, 13.9% on the ground (1 UAV); the fixed term 0.6–0.8 s per simulated second; 827 cylinders in one static link (counted) | VERIFIED (cost); the cause within the broadphase (static–static pairs, D1b) INFERRED | E3 | A different detector (Bullet AABB tree) in a copy | **Yes**: collision generation changes |
| B4 | **Heap-allocator overhead in DART 6.13** | `malloc`/`free` 11.9–16.6% of the main thread (P8, P1) | VERIFIED (share) | E4 | jemalloc/mimalloc preload; DART ≥ 6.19.1 | None / yes |
| B5 | **Lock-step and barrier latency (part of the fixed term)** | Off-CPU 8–23%; measured 0.36–0.39 ms per step of lock-step plus barrier wait (`c3bca15`); the fixed term sped up only 1.18× from T4 to A10 against 1.57× per UAV; dedicated `arducopter` core: no gain | Mechanism VERIFIED (source); total VERIFIED; **split UNKNOWN** | E1 | Pinning, an idle SMT sibling; batching receives (organizer plugin change) | None / needs approval |
| B6 | **CPU software rendering starves cameras** | Zen 5: 0.156 frames per simulated second; render thread 83%; llvmpipe rasterisers about 10% each; `/stats` RTF alternates 1.0 / 0.015 | **VERIFIED** (starvation); the single-thread vertex-bound mechanism STRONGLY SUPPORTED; the skip pattern UNKNOWN | E6 (only if CPU-only matters) | GPU rendering (mandatory) | None |
| B7 | **Heavy UAV visual meshes (≈ 0.38 M triangles per UAV, own UAV in view)** | Triangle counts from the assets; the Zen 5 frame shows its own gimbal | VERIFIED (counts); RTF impact on GPU UNKNOWN, likely small (GPU 2% busy) | E5 | Visual LOD meshes | **Yes**: image content, organizer approval |
| B8 | **Camera frames lost at ≥ 2 cameras on the A10 (8.7 Hz simulated)** | `16_camera.json`: 9.66 / 8.72 / 8.84 Hz; GPU idle; the Sensors source waits rather than skips | Loss VERIFIED; location UNKNOWN (transport or probe hypothesis C2 INFERRED) | E5 | Transport or subscriber fix | None |
| B9 | **Gimbal collision meshes (the community-reported Iris-gimbal issue)** | Trimesh narrowphase < 0.2% in every profile | **Disproved** for this world (VERIFIED) | — | None needed | — |
| B10 | **CPU scheduling contention or steal** | Host ≤ 35%; run-queue wait 0.1%; steal 0 (but Hyper-V hides steal); ±9% between Spot hosts | VERIFIED low contention; host noise VERIFIED | Repetitions | Pin; repeat runs | None |
| B11 | **SMT sibling interference on the A10 worker** | 3 cores × 2 threads; 7.4k migrations/s unpinned | UNKNOWN | E6 | Pin with an idle sibling | None |
| B12 | **No sleeping or deactivation of resting UAVs (DART 6.13)** | Not present in 6.13; on by default in ≥ 6.19 | VERIFIED (absence); gain UNKNOWN | E11 | Newer DART | **Yes** |
| B13 | **Memory capacity or bandwidth** | RAM ≤ 4.8 GB of 55–64; no swap; 0 OOM; cache metrics unavailable in Hyper-V | Capacity VERIFIED not limiting; bandwidth UNKNOWN | Bare-metal E9 | — | — |
| B14 | **The ROS image bridge and our camera bridge** | `parameter_bridge` 3.9% and MAVProxy 3.4% CPU (Zen 5, 1 UAV); scales with cameras | VERIFIED small at N = 1; N = 10 UNKNOWN | E5 | C++ bridge | None |

## Missing instrumentation (why some rows are not VERIFIED)

1. **Off-CPU attribution** of the Gazebo main thread (E1): splits B5.
2. **A contact count per grounded UAV** (E2): explains B2's 0.7 ms per UAV per step.
3. **Broadphase call-graph attribution** (E3): tests D1b in B3.
4. **Per-stage camera stamp counts and render time per camera** (E5): B7, B8, and whether 10 cameras fit.
5. **Any airborne measurement on the A10 or a newer CPU**: every 10-UAV airborne figure is extrapolated.
