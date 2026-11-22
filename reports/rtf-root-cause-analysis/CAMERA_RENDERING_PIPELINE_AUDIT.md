# Camera Rendering Pipeline Audit

## 1. Pipeline (VERIFIED from configuration and code)

| Stage | Component | Evidence |
|---|---|---|
| Sensor | `gimbal_small_3d` camera: 640×480, `horizontal_fov` 2.0 rad, `update_rate` 10, clip 0.05–**15,000 m**, `always_on`, `visualize`; plugins `CameraZoomPlugin` and `GstCameraPlugin` (UDP 5600, idle until enabled) | `models/gimbal_small_3d/model.sdf:191-223` |
| Scheduling | gz-sim Sensors system: due-ness is decided in **simulated time** by `NextDataUpdateTime()`; one render thread | `Sensors.cc` (gz-sim8), fetched 2026-11-22 |
| Rendering | ogre2 (`base_world.sdf.j2:24-25`); `<shadows>true</shadows>` (line 49); directional sun `cast_shadows` true (line 55) | world template |
| Backend | NVIDIA EGL on T4 and A10 (`GL_RENDERER = NVIDIA A10-4Q`); Mesa **llvmpipe** (LLVM 15) on Zen 5 | `18_renderer.txt` of each run |
| Publication | gz-transport topic `/world/rescue/model/<uav>/model/gimbal_cam/link/pitch_link/sensor/camera/image` | `registry/payloads/gimbal_camera_3axis/payload.yaml` |
| ROS bridge | `ros_gz` `parameter_bridge`, GZ→ROS `sensor_msgs/Image` on `/<uav>/gimbal_cam/image_raw` | same; `ros2: bridge: true` in the scenario |
| Our side | `scripts/uavsim_camera_bridge.py` (in the container) → TCP 127.0.0.1:15800 → `FrameReceiver` → ArUco pipeline | `src/uavx/perception/` |

## 2. Render load in the scene (VERIFIED by counting the asset files)

| Content | Visuals | Triangles | Casts shadows |
|---|---|---|---|
| Oak trees (Fuel `oak tree` v7, 948 triangles each) | 872 (2 submeshes per tree) | ≈ 413,000 | yes (default) |
| Pine trees (Fuel `pine tree` v6, 676 each) | 580 | ≈ 196,000 | yes |
| Grass tiles (boxes) | 1,156 | ≈ 14,000 | no |
| Boundary posts | 101 | small | yes |
| **One UAV** | `iris.dae` 261,030; propellers ≈ 16,500; gimbal 98,795 (`base_plate` 47,987, `yaw_arm` 20,008, `roll_arm` 18,544, `camera_enclosure` 12,256) | **≈ 376,000 per UAV** | yes |

**Finding C1** (VERIFIED: counts; impact INFERRED):
- **Each UAV's visual geometry (~0.38 M triangles) equals about 60% of the whole forest (~0.61 M).**
- With 10 UAVs the scene holds about 4.4 M triangles, 85% of them in UAV meshes.
- Each camera sits inside its own UAV's gimbal. The Zen 5 frame (`reports/zen5_benchmark/Z5_20261122/runs/01_N1_r1/16_camera_v0.png`) shows the gimbal arm and the pad in view, so the camera's own UAV is drawn at least partly in every frame. The UAV is also a shadow caster.
- Frustum culling removes UAVs outside a camera's view, but not its own.

## 3. Measured camera behaviour

| Worker | UAVs | Frames per simulated second (target 10) | Evidence |
|---|---|---|---|
| A10 (GPU) | 1 | **9.66** (10 of 129 missing in 12.8 sim-s) | `PR_20261122/runs/01_N1_r1/16_camera.json` |
| A10 | 2 | 8.72 mean, 7.87 slowest | `02_N2_r1` |
| A10 | 4 | 8.84 mean, 8.27 slowest | `03_N4_r1` |
| Zen 5 (llvmpipe) | 1 | **0.156** (3 frames in 40 s wall; gaps up to 11.5 sim-s) | `Z5_20261122/runs/01_N1_r1` |
| T4 (2E, wall-time rate only) | 1 / 2 / 4 / 8 | 7.5 / 5.8 / 3.4 / 1.1–1.9 Hz wall | `FLEET_SCALING_REPORT.md` §2 |

- **GPU load:** A10 utilisation 1.7–2.4% mean, peak 26–28%, video memory 285–385 MB. The GPU is idle (VERIFIED).
- **Zen 5 threads** (`15_top_gz_threads.txt`, pidstat):
  - the Gazebo render or sensors thread is **83%** busy;
  - the physics main thread is 55%;
  - each of 16 `llvmpipe-N` rasteriser threads is about **10%** (156% in total);
  - host CPU 22%.
- **Zen 5 Gazebo `/stats`:** RTF alternates between about 1.0 (the cap) and about 0.015 (VERIFIED, `gz_stats.txt`).

## 4. Explanations

### 4.1 Why the CPU-only worker starved the cameras

**What the thread data shows** (STRONGLY SUPPORTED):
- A single thread, the render thread, is close to saturation, while the 16 rasteriser threads are mostly idle.
- In Mesa llvmpipe, fragment rasterisation is spread over `LP_NUM_THREADS` worker threads. Vertex processing (the draw module) and all GL state work run on the **calling thread**, here Gazebo's render thread.
- Each frame submits about 2,700 visuals and about 1 M triangles once the own UAV and the shadow-caster pass are included. That is **vertex- and draw-call-bound on one thread**, so 16 cores do not help.
- The mechanism is documented for Mesa (REPORTED). Its share in our case is INFERRED from the thread profile.

**What the time series shows:**
- **Blocked phases (RTF about 0.015):** consistent with gz-sim 8 `Sensors::PostUpdate`. When a sensor is due and the previous render request is still in progress, the main thread waits on `renderCv` for `updateAvailable` to clear, which happens only at the **end** of `RunOnce` (source read 2026-11-22). Rendering time therefore lands directly on the physics critical path (VERIFIED, source).
- **Free-running phases (RTF 1.0, no frames for up to 11.5 sim-s): UNKNOWN.** The source as read waits rather than skips, which would give evenly spaced frames at very low RTF. The observed pattern implies frames are skipped or the sensor is not due during those phases.
  - Candidates: the gz-sensors `NextDataUpdateTime` logic when the update overruns several periods (not fetched); one long first-render or shader-compile stall; the GL readback.
  - **Do not cite the Zen 5 1-UAV RTF (0.587) as a physics result:** it mixes uncapped physics with render stalls.

**Conclusion:** CPU-only rendering cannot run this scene at 10 Hz per camera (VERIFIED at 1 UAV). That makes the full-fidelity workload BLOCKED on any GPU-less VM. A side observation: in the free-running phases, 1-UAV ground physics plus lock-step on a Zen 5 core ran at **≥ 1.0 RTF**, the cap (VERIFIED, `/stats`). It is the only direct sign of how fast physics is without rendering.

### 4.2 Why the A10 reached 9.66 Hz with one camera but about 8.7 Hz with two

- Missing frames in **simulated time** with an idle GPU and a busy-but-not-saturated host. Given the Sensors source (waits, does not skip), the most likely loss is **downstream of rendering**:
  - the `parameter_bridge` → DDS → subscriber path;
  - our probe `cam_stamps.py`, which subscribes with `qos_profile_sensor_data` (best effort, depth 5) and deserialises each 921.6 KB image in Python (rclpy).
- **Hypothesis C2** (INFERRED): drops in transport or in the probe, not in the renderer. One camera already lost 3% (10 of 129).
- **Not excluded:** sensor-side skipping (same unknown as §4.1).
- **Verify (E5):** at the same time, count stamps on the **gz-transport** topic (`gz topic -e` or a C++ subscriber), on the ROS topic with a C++ subscriber, and in the probe. Where the count first drops is where frames are lost.
- 4 cameras were not worse than 2 (8.84 against 8.72), which does not fit a per-camera render limit (INFERRED).

### 4.3 Is GPU rendering on the critical path?

**GPU workers:**
- On the A10 the render thread runs in parallel with physics. The main thread waits only when a new request is due while the previous one is unfinished.
- With GPU utilisation at 2%, rendering is **not** the bottleneck at 1–4 UAVs (STRONGLY SUPPORTED: the main thread is 88–92% busy, GPU idle).
- How long the render thread takes per camera on the GPU is UNKNOWN.

**10 cameras:**
- The cameras render **serially in one render thread** (gz-sensors #81, REPORTED). Per 100 simulated ms the render thread must render 10 cameras.
- At RTF 0.7, 100 simulated ms is 143 ms of wall time, so each camera must take ≤ 14 ms of render-thread time to stay off the critical path.
- Achievable on a GPU (INFERRED), **unmeasured** (E5).

## 5. Optimisations that keep 640×480 RGB, 10 Hz simulated, the FOV, geometry, content and timestamps

| Option | Keeps fidelity? | Expected effect | Label |
|---|---|---|---|
| **GPU rendering (required)** | Yes | CPU-only: 0.16 Hz camera and stalls. GPU: 9.7 Hz with an idle GPU. Phase 2E: GPU gave 4–5× RTF over the CPU-only main VM | VERIFIED |
| Any NVIDIA partition with EGL in the container | Yes | The A10 at 1/6 is enough at ≤ 4 UAVs (2% busy) | VERIFIED (≤ 4 UAVs) |
| Pin the render thread to its own physical core, away from the main thread | Yes (execution only) | Avoids contention with physics; gain UNKNOWN | INFERRED |
| Fix the frame-loss point found by E5 (for example a C++ subscriber, `reliable` QoS with depth > 1, or bridging on gz-transport directly) | Yes (transport only) | Restores 10 Hz delivery if C2 is right | INFERRED |
| Ogre2 settings without asset changes (shadow-map resolution, PSSM split count) | **Changes image content** (shadows) | UNKNOWN | **Organizer approval** |
| Visual LOD meshes for `iris.dae` and the gimbal (about 0.38 M triangles per UAV) | Changes what the camera sees of its own airframe | Large on CPU rendering; small on GPU | **Organizer approval** |
| Lower `update_rate`, lower resolution, shadows off, a shorter far clip | **No** | — | Not acceptable |

## 6. Open questions and the measurements that settle them

1. **Render time per camera on the GPU and the main thread's `renderCv` wait per step** (E1, E5). GZ profiler (`GZ_PROFILER_ENABLE`), or `perf sched` / `offcputime` on the main thread.
2. **Where A10 frames are lost** (E5).
3. **The llvmpipe skip/stall pattern** (E6, only if a CPU-only reference is ever needed).
