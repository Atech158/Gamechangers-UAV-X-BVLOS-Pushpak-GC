# Gimbal Collision Optimisation Plan (EXPERIMENTAL / UNTESTED)

| | |
|---|---|
| Date | 2026-11-22 |
| Status | Variant **prepared, not run**. No RTF improvement is claimed. Expected effect under ground rest and free flight: **likely < 1%**, from profile evidence (`GIMBAL_COLLISION_ROOT_CAUSE.md` §4). The real effect is UNKNOWN until measured |
| Variant | `experiments/gimbal_collision_primitives/` (model, patch, scripts). Applied only inside an **isolated clone** of the organizer workspace. The official checkout, `main` and the organizer assets are unchanged |

## 1. The change

The three mesh collisions of the moving gimbal links each become **two axis-aligned boxes**. The boxes enclose all mesh vertices: they come from a 2-means split of each mesh's vertices, with each half's axis-aligned bounds rounded **outward** to 1 mm.

| Link | Original collision | Variant collisions (pose xyz in the link frame / size, m) |
|---|---|---|
| `yaw_link` | `yaw_arm.dae`, 20,008 triangles | `yaw_collision_0`: (0.0095, 0.009, −0.051) / 0.035 × 0.048 × 0.028; `yaw_collision_1`: (0.0105, 0.0615, −0.0035) / 0.041 × 0.021 × 0.043 |
| `roll_link` | `roll_arm.dae`, 18,544 triangles | `roll_collision_0`: (0.0535, 0.0025, 0.006) / 0.015 × 0.029 × 0.056; `roll_collision_1`: (0.012, 0.0025, −0.0425) / 0.034 × 0.029 × 0.031 |
| `pitch_link` | `camera_enclosure.dae`, 12,256 triangles | `pitch_collision_0`: (0.035, 0.005, 0.0175) / 0.040 × 0.034 × 0.059; `pitch_collision_1`: (0.007, 0.0235, 0.0175) / 0.050 × 0.035 × 0.059 |

**Preserved, byte-identical outside the three hunks of `gimbal_small_3d_primitive_collisions.patch`:**
- visual meshes;
- `base_collision` (box) and `camera_collision` (cylinder);
- masses and inertias, joint poses, axes, limits and damping;
- gimbal controls: the 3 JointPositionControllers and ArduPilot RC channels 8/9/10;
- the camera sensor (640×480, 2.0 rad, 10 Hz) and its plugins;
- every model, link and joint name, so topics and the manifest are identical.

**Also unchanged:** the forest, POIs, world physics (1 ms, DART/ODE), the Iris airframe and the ArduPilot parameters.

### Why two boxes per mesh, not one

A single box per link pushed the camera enclosure's worst-case lowest point to −0.1876 m, only 7.4 mm above the ground plane at rest. That invites new ground contacts.

## 2. Collision-envelope differences (VERIFIED statically: `static_geometry_check.json`, `verify_envelopes.py`)

| Link | Vertices enclosed | Box-union volume (upper bound) against mesh AABB volume | Max / median box overshoot beyond the mesh* | Worst-case lowest point, mesh → boxes (Iris frame; ground at rest = −0.195 m) | Clearance, boxes |
|---|---|---|---|---|---|
| yaw | 100% | 84.1 / 279.9 cm³ | 15.9 / 6.1 mm | −0.1393 → −0.1399 m | 55.1 mm |
| roll | 100% | 54.9 / 164.6 cm³ | 13.7 / 5.5 mm | −0.1576 → −0.1606 m | 34.4 mm |
| pitch | 100% | 183.5 / 218.0 cm³ | 24.5 / 9.4 mm | −0.1647 → −0.1801 m | **14.9 mm** |

\* The distance from sampled box-surface points to the nearest mesh **vertex**. It is an upper bound on the gap to the true surface.

**Sweep ranges:** yaw ±160°, roll ±30°, pitch −135° to +45° (the ArduPilot channel ranges in `backends/ardupilot.sdf.j2`), chained through the actual joint frames and the mount pose.

**Consequences:**
- **The variant is a superset envelope.** A gimbal-first contact (tree trunk, ground in a tilted landing) can start **up to about 25 mm earlier** and at a different point and normal than with the mesh.
- **Contact forces:** box faces are flat, mesh contacts follow curved surfaces, so the force direction can differ.
- **Ground clearance:** 15 mm at the worst gimbal pose, against 30 mm for the mesh.
- **What is unaffected:** free-flight dynamics (collision shapes carry no mass), the camera image (visuals unchanged) and ground rest on the legs (gimbal shapes stay ≥ 15 mm above the ground).

## 3. Accuracy-validation procedure (needed before any result is trusted)

The reference is A (official). Same image, seed 1308, scenario and hardware; vehicles disarmed unless a separate flight authorisation exists.

| # | Check | Method | Pass criterion |
|---|---|---|---|
| V1 | Static envelope | `verify_envelopes.py` (done) | 100% vertex coverage; clearance > 10 mm at all commanded poses ✔ |
| V2 | Model loads; names and topics identical | Spawn 1 UAV in B; compare the `manifest.json` vehicle block and `gz topic -l` with A | Identical, except for timestamps |
| V3 | Ground rest | Passive `ground_rtf.py` run; record the base pose (`/world/rescue/pose/info` or `gz model -p`) over 120 sim-s | z = 0.195 ± 0.001 m, tilt ≤ 0.1°, drift ≤ 1 mm, the same as A |
| V4 | Contact set at rest | Contacts topic in a world **copy** with the gz-sim Contact system, or contact sensors on the legs and gimbal links | B has the same contacts as A: legs ↔ ground only; **no gimbal contact** |
| V5 | Gimbal motion | Publish `/<uav>/gimbal_cam/cmd_{roll,pitch,yaw}` steps (disarmed vehicle; gimbal only) and log the joint states | Step response (rise, overshoot, final angle) identical within 0.5°. Collision shapes do not enter the gimbal dynamics, so a difference indicates an unintended contact |
| V6 | Camera | 40 s `cam_stamps.py` | Same frame rate in simulated time and pixel statistics (±1%), identical frame from the same pose |
| V7 | Contact stress (gimbal-first) | Physics-only harness in a **copy** of the world: the vehicle dropped from 0.3 m with a 35° roll so the gimbal reaches a test box; no ArduPilot, no arming | Report contact onset time, rebound and final pose for A and B. A difference is expected (§2); **document it, do not hide it** |
| V8 | (Authorised flight only) Hover, take-off, landing | Same command script on A and B | Take-off time ±5%, hover RMS ±10%, touchdown speed ±10%, landing pad error ±10% |

**Decision rule:**
- If V2–V6 pass and V7 shows only the expected envelope effect, B is physically equivalent except for gimbal-first contacts.
- It still differs from the organizer's assets. Using it for competition evidence needs organizer approval.

## 4. A/B benchmark: reproducible commands (NOT RUN)

**Preconditions:**
- the owner has released a GPU-equipped worker (`<worker>` = its SSH alias);
- the worker has the official checkout at `d42d39e`, the GPU container start script and the post-resize scripts;
- no other session holds `SIM_LOCK`.

**Identical hardware:** A and B run interleaved on the **same VM in one session** (order A B B A per fleet size). Host drift and Spot placement then affect both equally.

```bash
# On techfest-Main: stage the experiment (no execution on this machine)
cd ~/uavx-project
sha256sum experiments/gimbal_collision_primitives/{gimbal_small_3d_primitive_collisions.patch,model_variant/gimbal_small_3d/model.sdf}
#   expect 0b288818…3374 and a668acae…3176
ssh <worker> 'mkdir -p ~/gpu_worker/bench/gimbal_exp ~/gpu_worker/bench/post_resize'
scp -r experiments/gimbal_collision_primitives/* <worker>:gpu_worker/bench/gimbal_exp/
scp reports/post_resize_benchmark/scripts/{ground_rtf.py,cam_stamps.py,bench_ground.sh} <worker>:gpu_worker/bench/post_resize/
ssh <worker> 'cd ~/gpu_worker/bench/post_resize && sha256sum ground_rtf.py cam_stamps.py bench_ground.sh'
#   compare with reports/post_resize_benchmark/SHA256SUMS_scripts.txt

# On the worker: isolated variant clone (refuses if the target exists; never touches the official checkout)
ssh <worker> 'bash ~/gpu_worker/bench/gimbal_exp/prepare_variant_checkout.sh \
    ~/gpu_worker/meity_grand_challenge ~/gpu_worker/meity_grand_challenge_gimbal_exp ~/gpu_worker/bench/gimbal_exp'

# Pilot (one A B B A pair per size, about 2.5 h), detached; takes SIM_LOCK, interleaves, releases the lock
ssh -n <worker> 'cd ~/gpu_worker/bench/gimbal_exp && (setsid nohup bash run_ab.sh GAB_PILOT "1 2 4 10" 1 > GAB_PILOT.nohup 2>&1 < /dev/null &)'
# Full series (two pairs per size: A B B A A B B A, about 5 h)
ssh -n <worker> 'cd ~/gpu_worker/bench/gimbal_exp && (setsid nohup bash run_ab.sh GAB_01 "1 2 4 10" 2 > GAB_01.nohup 2>&1 < /dev/null &)'
# Stop cleanly after the current run:
ssh <worker> 'touch ~/gpu_worker/bench/gimbal_exp/STOP'

# Copy back and analyse on techfest-Main
rsync -a <worker>:gpu_worker/bench/gimbal_exp/runs/GAB_01/ reports/gimbal_ab/GAB_01/
python3 reports/post_resize_benchmark/scripts/analyze.py reports/gimbal_ab/GAB_01 reports/gimbal_ab/GAB_01_raw.csv
```

**Optional main-thread collision profile**, the decisive mechanism check. Run once per arm at N = 1 during a run's steady window, with `GZ` = the gz-sim server PID:

```bash
sudo -n perf record -F 499 -g -t "$(ps -L -o tid= -p $GZ | head -1)" -o perf_<A|B>.data -- sleep 20
sudo -n perf report -i perf_<A|B>.data --no-children --sort sym | grep -E "dxTriMesh|dCollide|dxHashSpace|Box"
```

**Analysis rule:**
- For each N, compare the mean of the B runs with the mean of the A runs: 60 s window, steady window, Gazebo `/stats` RTF and camera rate in simulated time.
- A difference counts only if it exceeds 2× the spread between same-arm repetitions **and** has the same sign in every A–B pair.
- Report the measured delta with its spread. If it is within noise, record "no measurable effect".

**10 UAVs:**
- The bench scripts cap the steady window at 420 s wall, so N = 10 runs end `COMPLETED_PARTIAL` in both arms (about 50–60 sim-s on A10-class hardware).
- They are still comparable A against B, because the window is the same.
- Raise the cap only with the owner's agreement on wall time.

## 5. What would justify adopting the variant

All three are required:
1. A measured RTF gain beyond noise at some N, with a mechanism shown in the profile (trimesh narrowphase time removed).
2. V2–V6 passed, with V7's difference documented.
3. Organizer approval, since it changes an official asset.

Without (1), keep the official model.
