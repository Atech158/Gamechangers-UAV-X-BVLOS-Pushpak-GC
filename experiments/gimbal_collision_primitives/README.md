# EXPERIMENTAL / UNTESTED: `gimbal_small_3d` with primitive collisions

**Status: EXPERIMENTAL, UNTESTED.**
- No simulator, test or benchmark has run with this variant.
- **No RTF improvement is claimed.**
- It is not for competition evidence unless the organizers approve.

| File | Purpose |
|---|---|
| `model_variant/gimbal_small_3d/model.sdf` | Drop-in replacement for the organizer's `uavsim/models/gimbal_small_3d/model.sdf` at `d42d39e`. sha256 `a668acae…3176` |
| `gimbal_small_3d_primitive_collisions.patch` | The same change as a reviewable patch against `d42d39e`. sha256 `0b288818…3374` |
| `envelopes.json`, `fit_envelopes.py` | Box fit from the mesh vertices (2-means split per mesh; axis-aligned bounds) |
| `verify_envelopes.py`, `static_geometry_check.json` | Static check: vertex coverage, overshoot, lowest point over the joint ranges |
| `joint_sweep_lowest_point.json` | First sweep: single box against two boxes against the mesh |
| `prepare_variant_checkout.sh` | Builds an **isolated clone** of the organizer workspace with the patch applied, after checksum checks. Never touches the official checkout |
| `run_ab.sh` | Interleaved A/B ground benchmark (A B B A per fleet size) on one GPU worker. **NOT RUN** |

## What changed

Only the three mesh collisions of the moving gimbal links are replaced:

| Link | Removed | Added |
|---|---|---|
| `yaw_link` | `yaw_collision` (mesh `yaw_arm.dae`, 20,008 triangles) | `yaw_collision_0`, `yaw_collision_1` (boxes) |
| `roll_link` | `roll_collision` (mesh `roll_arm.dae`, 18,544 triangles) | `roll_collision_0`, `roll_collision_1` (boxes) |
| `pitch_link` | `pitch_collision` (mesh `camera_enclosure.dae`, 12,256 triangles) | `pitch_collision_0`, `pitch_collision_1` (boxes) |

**Unchanged** (verified by `diff`: only these three hunks):
- every visual mesh;
- `base_collision` (already a box in the original) and `camera_collision` (cylinder);
- all masses, inertias, joint poses, axes, limits and damping;
- the camera sensor (640×480, 2.0 rad, 10 Hz);
- `CameraZoomPlugin`, `GstCameraPlugin`;
- the model name and every link and joint name, so all topics, the UAVSim manifest and the ArduPilot gimbal channels are identical.

**Not touched:**
- the Iris airframe (its `base_collision` stays a 2,884-triangle mesh);
- the world, forest, POIs, step and parameters.
