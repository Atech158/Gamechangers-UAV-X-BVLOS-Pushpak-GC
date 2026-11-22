# Gimbal Collision Meshes: Root-Cause Assessment

| | |
|---|---|
| Date | 2026-11-22 |
| Mode | Static analysis of the organizer assets at `d42d39e` and of existing profiles. **Nothing was run**; the Spot worker was not accessed |
| Labels | VERIFIED, STRONGLY SUPPORTED, INFERRED, UNKNOWN |
| Trigger | ArduPilot developer Rhys Mainwaring, https://discuss.ardupilot.org/t/gazebo-harmonic-slow-real-time-factor-on-baylands-world/125284 (2024-10-23) and ardupilot_gazebo issue #115 |

## 1. Is this gimbal in our benchmark aircraft? Yes (VERIFIED)

**Assembly chain:**

| Step | Source |
|---|---|
| Vehicle type `ardupilot_iris_gimbal` | `registry/vehicles/ardupilot_iris_gimbal.yaml` |
| Airframe `iris` (`model://iris_with_standoffs`) + payload `gimbal_camera_3axis` (id `gimbal_cam`, mount `belly`) | same |
| The payload fragment includes `model://gimbal_small_3d` as nested model `gimbal_cam` | `registry/payloads/gimbal_camera_3axis/fragment.sdf.j2:4-8` |
| Fixed to `iris_with_standoffs::base_link` by a revolute joint with limits [0, 0] | `fragment.sdf.j2:10-20` |
| Mount pose 0, −0.01, −0.124923 m, rpy 90° 0 90° | `registry/airframes/iris/airframe.yaml` |
| The ArduPilot binding adds only plugins (8 LiftDrag, 4 ApplyJointForce, ArduPilotPlugin with gimbal channels 8/9/10), no geometry | `registry/airframes/iris/bindings/ardupilot.sdf.j2` |
| Rendered by `uavsim/sdf.py:render_model` | — |

**Overrides and substitutions:** none.
- `model://` resolution puts `uavsim/models` **first**; any pre-existing `GZ_SIM_RESOURCE_PATH` is appended after it (`uavsim/orchestrator.py:106` and `gazebo_env()` at line 151).
- The ArduPilot adapter adds no model path.
- `models/gimbal_small_3d/model.sdf` is unmodified from `d42d39e` (sha `d1b64a41…`). The main VM's checkout has local edits only to the parm, the scenario and `start_container.sh`.
- The worker images used the same commit (tree `6b1dcf02…`).

**Live confirmation:**
- The A10 run manifest lists the camera at `/world/rescue/model/ardupilot_iris_gimbal_0/model/gimbal_cam/link/pitch_link/sensor/camera/image`, and frames were received on it (`reports/post_resize_benchmark/PR_20261122/runs/01_N1_r1/manifest.json`, `16_camera.json`).
- The Zen 5 camera frame shows the gimbal arms.

## 2. Complete collision inventory of one assembled aircraft (VERIFIED, parsed from the model files)

| Model / link | Mass (kg) | Collision | Geometry | Complexity |
|---|---|---|---|---|
| iris `base_link` | 1.5 | `base_collision` | **mesh** `iris_collision.stl` | **2,884 triangles** |
| iris `base_link` | — | 4 × `*_leg_collision` | cylinder r 0.005 m, length 0.17 m, bottom at z −0.195 m | primitive |
| iris `imu_link` | 0.15 | none | — | — |
| iris `rotor_0..3` | 0.025 each | `collision` | cylinder r 0.1 m, length 0.005 m | primitive |
| gimbal `base_link` | 0.2 | `base_collision` | box 0.10 × 0.05 × 0.15 m | primitive |
| gimbal `yaw_link` | 0.01 | `yaw_collision` | **mesh** `yaw_arm.dae` (the visual mesh) | **20,008 triangles**, 9,998 vertices |
| gimbal `roll_link` | 0.01 | `roll_collision` | **mesh** `roll_arm.dae` (the visual mesh) | **18,544 triangles**, 9,272 vertices |
| gimbal `pitch_link` | 0.01 | `pitch_collision` | **mesh** `camera_enclosure.dae` (the visual mesh) | **12,256 triangles**, 6,122 vertices |
| gimbal `pitch_link` | — | `camera_collision` | cylinder r 0.025 m, length 0.05 m | primitive |

**Totals per aircraft:**
- 15 collision shapes: 4 meshes (53,692 triangles) and 11 primitives.
- 10 links: Iris 6, gimbal 4.

**Joints:**

| Joint | Type | Detail |
|---|---|---|
| `imu_joint` | revolute | limits [0, 0], damping 1.0 |
| 4 rotor joints | revolute | limits ±1e16, damping 0.004 |
| `gimbal_cam_joint` | revolute | limits [0, 0] |
| `yaw_joint` | revolute | axis y, ±π, damping 0.01 |
| `roll_joint` | revolute | axis z, ±π |
| `pitch_joint` | revolute | axis x through a 90° joint frame, ±π |

`self_collide` is unset (false) in both models. No `<surface>` on the gimbal collisions.

## 3. Which shapes could cause narrowphase or contact cost

Ranked by **potential**: triangle count times the chance of being in a broadphase overlap.

1. **`yaw_collision` (20k triangles), `roll_collision` (18.5k), `pitch_collision` (12.3k):** any overlap with another shape triggers a trimesh test against a mesh of tens of thousands of triangles. The lowest point over the commanded ranges (Iris frame) is −0.139 / −0.158 / −0.165 m. With the vehicle at rest that is 5.6 / 3.7 / 3.0 cm above the ground.
2. **`iris base_collision` (2.9k triangles):** contacts the ground only in a hard or tilted landing, or a tree in a crash.
3. **Leg cylinders:** the only shapes that touch the ground at rest. Cheap primitives, but they carry the per-UAV ground contact cost (`rtf-root-cause-analysis/DART_PHYSICS_AND_COLLISION_AUDIT.md` D2).

## 4. Does the reported problem apply to our world? Evidence says: not measurably, under the conditions profiled

**What the ArduPilot thread established** (REPORTED):
- World: `baylands`, a Fuel model; vehicle `iris_with_gimbal` with the 2-axis gimbal; 4 ms step; RTF about 5% against about 90% for `iris_runway`.
- Diagnosis by **A/B model swap**, not profiling. With `iris_with_ardupilot` (primitive collisions, no gimbal) the slowdown disappeared.
- Rhys Mainwaring: "the slowdown is caused by the collision mesh of the gimbal"; the 3-axis gimbal "will be worse as it has an additional high poly collision mesh".
- Issue #115 calls the cost "significant … in complex worlds".
- **No after-fix RTF and no fix PR** are in the thread.

**What our profiles show** (VERIFIED: Phase 2E `perf` on the Gazebo main thread, `phase_reports/phase_2E/evidence/dart_multithreading/analysis/flat_all.txt`):

| Condition | Trimesh-related functions | Narrowphase routines |
|---|---|---|
| P1, 1 UAV in the air | `dxTriMesh::computeAABB` 0.03% | none |
| P1, 1 UAV on the ground | — | `dClipPolyToPlane` 0.09%, `dCollideCylinderBox` 0.01% |
| P8, 8 UAVs on the ground | `dxTriMesh::computeAABB` 0.03% | `dClipPolyToPlane` 0.10% |

- No triangle-mesh-versus-anything narrowphase routine appears in any profile.
- The collision cost that does exist is the **broadphase** (`dxHashSpace::collide` 13.9–24.7%), which does not depend on triangle counts.

**Why the two worlds differ** (INFERRED; consistent with every measurement above):
- **Our ground is one infinite `<plane>`.** ODE gives a z-up plane at z = 0 a bounding box that ends at z = 0. The gimbal stays at least 3 cm above the ground over all commanded poses, so its meshes never reach the plane's narrowphase. The 827 trees are primitive cylinders, and the UAVs stand 6 m apart.
- **Baylands is a large Fuel model world.** It is **UNVERIFIED** whether its terrain collision is a mesh; the thread does not say. If it is, the gimbal meshes sit permanently inside the terrain mesh's bounding box, which forces mesh-versus-mesh narrowphase every step. That would explain a 5% RTF there and near-zero cost here.
- Issue #115's wording ("in complex worlds") fits this reading.

**Verdict:**
- **Root cause of our poor RTF: NOT the gimbal collision meshes** during ground rest and free flight (VERIFIED by profile for P1 and P8).
- **Where they could matter** (INFERRED, unmeasured):
  - a gimbal-first contact with a tree trunk or the ground (crash, tilted landing, flight within centimetres of a trunk);
  - flight over mesh terrain, which does not exist in the official world.
- **Expected RTF gain from replacing them: UNKNOWN, likely very small (< 1%)** under normal flight. The measured trimesh share is ≤ 0.2%.
- **One possible negative:** the variant adds 3 geoms per UAV (3 meshes → 6 boxes) to a hash space of about 830 geoms, about +0.4% broadphase input at N = 1.
- The A/B benchmark (`GIMBAL_COLLISION_OPTIMIZATION_PLAN.md`) is the only way to settle the real effect, and it should include a contact scenario.

## 5. What remains UNKNOWN

1. Whether the gimbal shapes are ever in a broadphase pair during an actual mission: near-trunk passes, landings. To measure, count dCollide calls by geom class on the main thread (`perf`, uprobes).
2. The behaviour of Baylands-type terrain (irrelevant to the official world).
3. Whether DART filters Iris-base versus gimbal-base pairs (same model, `self_collide` false). The profile shows no box–trimesh narrowphase, so either they are filtered or they never overlap.
