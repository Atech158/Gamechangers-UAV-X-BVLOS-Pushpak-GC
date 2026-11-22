# DART Physics and Collision Audit

Static audit of the organizer world and models at `d42d39e`, of the installed physics stack, and of the Phase 2E main-thread profiles. Nothing was run. Paths are in `~/meity_grand_challenge/uavsim/` unless stated.

## 1. Configuration in use (VERIFIED)

| Item | Value | Evidence |
|---|---|---|
| Simulator | gz-sim **8.15.0** (Harmonic) | `zen5 05_container_env.txt`; Phase 2E inventory |
| Physics plugin | `gz-sim-physics-system`, **no `<engine>`**, so the default `dartsim` (gz-physics **7.8.0**) | `worlds/templates/base_world.sdf.j2:23` |
| DART | **6.13.2** (`libdart.so.6.13.2`) | profile symbols, `analysis/flat_all.txt` |
| Collision detector | **ODE** (`GzOdeCollisionDetector`, the dartsim default) | `DART_MULTITHREADING_FEASIBILITY_REPORT.md` §1; `libode.so.8.0.2` in the profile |
| Constraint solver | `BoxedLcpConstraintSolver` + **Dantzig** (`dart::external::ode::dSolveLCP`) | profile symbols |
| Step | `max_step_size` 0.001 s, `real_time_factor` 1.0, `<physics type="ignore">` (the SDF type is ignored; the default engine applies) | `base_world.sdf.j2:14-17` |
| Threading | none: DART 6.13 has no threading API; gz exposes no physics-thread setting | Phase 2E report §1, §3 |

## 2. World collision content (VERIFIED, counted from `worlds/fragments/roi_forest.sdf`)

| Element | Count | Collision geometry |
|---|---|---|
| Oak trunks | 436 | cylinder |
| Pine trunks | 290 | cylinder |
| Boundary posts | 101 | cylinder |
| Grass tiles | 1,156 | **visual only** |
| Ground | 1 | infinite `<plane>`, the only plane (`base_world.sdf.j2`, comment at line 66) |

- All **827 forest collision cylinders belong to one static link** (`forest_scenery::link`). The generator's own comment says separate models were "far heavier to load and simulate".
- **No tree uses a mesh collision.** Forest collision geometry is already as cheap as possible per shape; the trees' detail is visual only.

## 3. UAV collision geometry (VERIFIED, `models/`)

**Iris** (`iris_with_standoffs/model.sdf`):

| Collision | Geometry | Location |
|---|---|---|
| `base_collision` | **triangle mesh** `iris_collision.stl`, 2,884 triangles | lines 22-26 |
| 4 landing legs | cylinders r 0.005 m, length 0.17 m, centred at z −0.11, so the bottom is at −0.195 m = `spawn_z_m` 0.195 | lines 44-121 |
| 4 rotors | cylinders r 0.1 m | lines 286-465 |

**Gimbal** (`gimbal_small_3d/model.sdf`):

| Collision | Geometry | Location |
|---|---|---|
| `base_collision` | box | line 29 |
| `yaw_collision` | **visual mesh** `yaw_arm.dae`, 20,008 triangles | line 63 |
| `roll_collision` | **visual mesh** `roll_arm.dae`, 18,544 triangles | line 111 |
| `pitch_collision` | **visual mesh** `camera_enclosure.dae`, 12,256 triangles | line 160 |
| `camera_collision` | cylinder | line 182 |

**Assembly** (`registry/payloads/gimbal_camera_3axis/fragment.sdf.j2`):
- The gimbal is a **nested model**.
- It is attached by a **revolute joint with limits [0, 0]**, a "fixed" joint expressed through limits.
- Its three axes are driven by `JointPositionController` systems.

No `<self_collide>` is set (default false). No `max_contacts` is set.

### Does the "expensive gimbal collision mesh" problem apply here?

The gimbal's collision shapes do reuse high-detail visual meshes (about 51,000 triangles together). That is the pattern community reports blame for slow Iris-gimbal models. But in **this** stack the profiles show it costs almost nothing:

| Profile | Main-thread time in trimesh and narrowphase functions |
|---|---|
| P1 air | `dxTriMesh::computeAABB` 0.03% |
| P8 ground | `dxTriMesh::computeAABB` 0.03%, `dClipPolyToPlane` 0.10% |
| P1 ground | `dClipPolyToPlane` 0.09%, `dCollideCylinderBox` 0.01% |

No triangle-mesh-versus-triangle-mesh or mesh-versus-plane function appears in any profile.

**Verdict: the gimbal collision meshes are NOT a measurable cost here** (VERIFIED for the P1 and P8 conditions). They never come close enough to another shape to reach the narrowphase:
- the gimbal is not reported to touch the ground;
- self-collision is off;
- the UAVs are 6 m apart.

This could change only if a gimbal touched the ground or a tree, for example after a crash. Do not change the meshes on the strength of community reports.

## 4. Where the main physics thread spends time (VERIFIED, Phase 2E `perf record`, self time)

Source: `phase_reports/phase_2E/evidence/dart_multithreading/analysis/stage_breakdown.txt`, `flat_all.txt`.

| Stage | P8: 8 UAVs ground | P1: 1 UAV ground | P1: 1 UAV air |
|---|---|---|---|
| LCP and constraint solve | **35.4%** | 24.8% | 0.9% |
| Other DART dynamics and kinematics | 23.5% | 19.4% | 13.2% |
| ODE collision (broadphase + narrowphase) | 8.8% | 26.4% | **45.7%** |
| libc allocator (`malloc` / `free`) | 11.9% | 13.7% | **16.6%** |
| gz-sim ECS, systems, plugins | 10.3% | 5.8% | 14.1% |
| Contact constraint build | 5.5% | 4.4% | 1.4% |
| Kernel and other | 2.9% | 3.8% | 6.3% |

Top single symbol in the air: `dxHashSpace::collide` at **24.7%**. That is the ODE **broadphase**, not the narrowphase.

### Findings

**D1. A fixed broadphase cost over static geometry** (VERIFIED as a cost; the mechanism is INFERRED).
- ODE's hash space rehashes every geom every step: about 827 cylinders, the plane and each UAV's shapes.
- Rehashing static geometry each step is how ODE's `dHashSpace` works; DART 6.13's `OdeCollisionDetector` keeps all objects in one space.
- This is part of the fixed term a ≈ 0.6–0.8 s per simulated second (`HISTORICAL_RTF_SCALING.md`). In the air it is the largest single cost at small N.
- **Hypothesis D1b** (INFERRED, unverified): tree cylinders stand on z = 0 and overlap the ground plane's AABB. The broadphase may report about 827 static–static pairs every step, which are then rejected by the contact filter. The symbols `BodyNode::isReactive` (1.4%), `getSkeleton` (1.6%) and `BitmaskContactFilter::ignoresCollision` (0.4%) are consistent with that.
  - **Verify:** count callback invocations or caller attribution with `perf record -g` on the main thread (`FUTURE_PROFILING_EXPERIMENTS.md` E3).

**D2. Ground contact costs about 2.8× the airborne per-UAV work** (STRONGLY SUPPORTED: fit plus profile).
- The extra per-UAV cost on the ground (0.735 s per simulated second on T4) is mostly the LCP per island plus the contact build.
- **The number of contacts per grounded UAV is UNKNOWN.** No contact count was ever recorded. The geometry suggests 4 leg cylinders on the plane, but the ODE cylinder–plane routine and DART's per-pair contact cap set the real count.
- A large contact count would explain why a small articulated body costs about 0.7 ms per step on the ground.
- **Verify:** the contacts topic or a contact sensor in a copy of the world (E2).

**D3. Allocator overhead is 12–17% of the main thread** (VERIFIED). DART 6.13 allocates on the heap inside the step. Newer DART releases target exactly this (§5). A drop-in allocator is an execution-level lever that does not change physics (`OPTIMIZATION_ROADMAP.md` I-3).

**D4. No sleeping or deactivation of resting bodies in 6.13** (VERIFIED: not present in 6.13; sleeping arrived in 6.19). Disarmed UAVs on their pads are solved in full every step. **Note:** sleeping changes physics behaviour, for example wake-up latency on takeoff, so it needs validation.

**D5. No multithreaded physics in 6.13** (VERIFIED). With ≤ 10 UAVs, the 6.20 thresholds keep everything serial anyway: ≥ 128 groups, ≥ 512 contacts or ≥ 64 pairs (Phase 2E report §2).

## 5. Newer DART: what exists and whether it applies

**Sources:**
- DART `CHANGELOG.md` (main) and the Gazebo Discourse post "DART upgraded from 6.13 to 6.16.6 in Linux Gazebo Jetty (gz-physics9)" (2026-03-03).
- The Phase 2E source audit of v6.20.3.

| Version | Relevant change (REPORTED) | Applies to us? |
|---|---|---|
| 6.14.0 | "Improved performance in constructing LCP problem" | Yes, ground LCP. Size UNKNOWN |
| 6.16.0–6.16.6 | Servo joints recover from position limits (gz-sim#1684); passive joint actuation limits; ODE box–cylinder stability | Behaviour fixes. **This is the version Gazebo Jetty ships**; Harmonic keeps 6.13 |
| 6.18.0 | Stabilise ODE capsule and cylinder resting contacts (#2902) | Ground contact behaviour changes: a fidelity change |
| 6.19.0 / 6.19.1 | Automatic deactivation, **on by default**; optimised constraint-solver hot path (#3023); faster forward dynamics (#3028); fewer heap allocations in ContactConstraint and force aggregation (#3033, #3037, #3040) | Yes: dynamics, ground LCP, allocator. Sleeping must be switched **off** for equivalence |
| 6.19.5 | "Speed up the ODE collision detector in contact-heavy scenes" (#3555, #3329) | Possibly, on the ground. The broadphase mechanism is not described |
| 6.20.0 | Contact-heavy performance (#3140–#3151); ODE pair lookups through sorted indexes (#3574); opt-in allocation-free stepping; opt-in threading; matrix-free contact solver (opt-in); the DART detector with an AABB-tree broadphase (opt-in, **not ODE**) | Partly. Threading is serial at our N (D5). The AABB-tree broadphase needs a **detector change**. Allocation-free stepping targets D3 |

**No release changes ODE's static-geometry broadphase** (D1). Searched for: separate static space, `dSpaceCollide2`, a different space type. NOT FOUND in the changelog portions read.

**Compatibility with Harmonic** (VERIFIED and REPORTED):
- Harmonic's gz-physics 7 is built against DART 6.13.
- Only Jetty (gz-physics 9) moved to 6.16.6, after its test suites passed.
- Using 6.16–6.20 in Harmonic means rebuilding gz-physics7's dartsim plugin against a new DART in an isolated prefix. The ABI changes with the soname, so the plugin must be rebuilt, not just swapped.
- That is a derived image and **a physics change**: validation is required (`SIMULATOR_ENGINE_COMPARISON.md`).

**Can it plausibly help?** (Amdahl, INFERRED)

| Case | Stages addressed | Upper bound |
|---|---|---|
| 1 UAV ground | allocator (≈ 14%), LCP construction and solve (≈ 25%), dynamics (≈ 19%); 6.19.5 ODE work possibly on collision | Even if those three stages halved, the main thread would save about 29% ⇒ ≤ 1.4× |
| Air | broadphase not addressed (45.7%); allocator and dynamics ≈ 30% | ≤ 1.15–1.2× |

The 0.70-at-10-UAVs target needs 3.4–8.5× (`HISTORICAL_RTF_SCALING.md`). **Newer DART alone cannot reach it.**

## 6. Alternative collision detectors and solvers in the installed gz-physics 7

| Option | How it would be selected | Status |
|---|---|---|
| DART collision detector variants (`bullet`, `fcl`, `dart`) | `<physics><dart><collision_detector>`, read by the gz-sim Physics system (REPORTED from gz-sim documentation; whether 8.15 accepts it is **not verified on our image**) | Contact generation and broadphase differ from ODE, so **collision behaviour changes**. A world edit is needed: **organizer approval** |
| DART solver variants (`dantzig` / `pgs`) | `<physics><dart><solver><solver_type>` | PGS is iterative and approximate: different contact forces, so a **fidelity change** |
| Bullet / Bullet-Featherstone engines | `<engine><filename>gz-physics-bullet-featherstone-plugin</filename>` in the Physics system | See `SIMULATOR_ENGINE_COMPARISON.md`: feature gaps and different dynamics |

**None of these has been measured on this world.** Expected gains are UNKNOWN. The broadphase cost (D1) is the main reason to test the `bullet` detector, whose dynamic AABB tree does not rehash static objects each step. That is a hypothesis to measure, not a recommendation.

## 7. Unsafe or not allowed without organizer approval

- **Out of the question:** simplifying the tree, ground or UAV collision geometry, merging or removing trees, changing the step size or the solver tolerance.
- **Allowed only if behaviour stays the same:** changing the engine or detector, in an isolated copy, with validation (`OPTIMIZATION_ROADMAP.md`). Changing the official world requires organizer approval.
