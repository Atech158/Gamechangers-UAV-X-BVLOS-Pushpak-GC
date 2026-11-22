# Future Profiling Experiments (PREPARED, NOT RUN)

**Preconditions for every experiment:**
- The owner releases a simulation worker.
- The experiment runs on that worker only, under `SIM_LOCK`, disarmed.
- The controller is passive (`reports/zen5_benchmark/scripts/ground_rtf.py`, sends no MAVLink).
- Official scenario and parm (sha `198d1dee…`, `82fca059…`), seed 1308.
- Same 60 s and 120-simulated-second windows.
- No SIGKILL; clean `uavsim down`.

Airborne variants need an explicit flight authorisation and are listed separately.

**Ordered by information gain per hour, then risk.**

| ID | Question it settles | Variable changed | Baseline | Method | Success / decision criterion | Accuracy guard | Effort | Rollback |
|---|---|---|---|---|---|---|---|---|
| **E1** | How the main thread's off-CPU time (8–23%) splits between the ArduPilot `recvfrom`, the PostUpdate barrier and the Sensors `renderCv` wait | None (instrumentation only) | GPU worker, N = 1 and 4, ground | `perf sched record` on the main TID, or BCC `offcputime -t <tid>` with kernel+user stacks for 60 s. Optionally a run with `GZ_PROFILER_ENABLE=1` in a *copy* of the image built with the profiler | Each wait attributed to a code site (± 5%) | None (read-only) | 0.5 day | None needed |
| **E2** | Contacts per grounded UAV and their LCP size | None | N = 1, ground | Subscribe to `/world/rescue/physics/contacts` (gz-sim Contact system in a **copy** of the world), or log the DART constraint-group size with `gdb` breakpoint counts at `solveConstrainedGroup` | Contact count known; explains the 0.7 ms per UAV per step ground term | Copy of the world only | 0.5 day | Discard the copy |
| **E3** | Does the ODE broadphase spend its time on static–static pairs (hypothesis D1b)? | None | N = 1, air-equivalent (can be measured on the ground) | `perf record -g --call-graph dwarf` on the main thread; attribute time under `dxHashSpace::collide` to the near-callback and filter frames; count callback invocations with `uprobe` | Fraction of broadphase time spent on pairs later filtered | Read-only | 0.5 day | — |
| **E4** | Drop-in allocator gain | `LD_PRELOAD` of jemalloc or mimalloc into `gz sim` only | N = 1, 2, 4, ground, 3 repetitions each | Same windows as `PR_20261122` | ≥ 5% RTF gain, outside run-to-run noise | Bitwise-identical trajectories are not guaranteed, but the arithmetic is the same: compare ground rest height and EKF state over 120 s | 0.5 day | Remove the preload |
| **E5** | Where camera frames are lost (render or transport) and the render time per camera | None | N = 1, 2, 4, 10 on a GPU | Count stamps simultaneously on the gz topic (C++ or `gz topic -e`), on the ROS topic (C++ subscriber) and in the probe; render time from the GZ profiler or `perf` on the render thread | Loss point identified; per-camera render ms known; whether 10 cameras fit in ≤ 14 ms each | Read-only | 1 day | — |
| **E6** | Main-thread pinning on SMT workers | `taskset` main TID → physical core with an idle sibling | N = 1, 2, 4 | as `PR_20261122` | Gain versus unpinned | Execution only | 0.25 day | Unpin |
| **E7** | Per-core speed of candidate VMs | VM SKU (needs owner approval and cost) | A10 `PR_20261122` | The identical script set (`reports/zen5_benchmark/scripts/*`, with the GPU start script) on NV12ads_V710_v5 and NC24lds_xl_RTXPRO6000BSE_v6; first verify EGL in the container (`GL_RENDERER`) | RTF at N = 1, 2, 4, 10 ground; camera ≥ 9.5 Hz simulated | Same assets; renderer recorded | 1 day each | Delete the VM (owner) |
| **E8** | Engine, detector and solver compatibility | `<engine>` or `<dart><collision_detector>` / `<solver>` in a **copy** of the world | DART 6.13 + ODE | Load-test only: does the world load, do vehicles spawn, does ArduPilot connect, are joints, limits, nested gimbal and plane supported? Then the §4 validation protocol of `SIMULATOR_ENGINE_COMPARISON.md`, airborne parts only with authorisation | Every feature present; validation within tolerances | Full validation protocol | 1–3 days | Discard the copy |
| **E9** | Desktop-class per-core reference | Hardware (a bare-metal Ryzen 9 / i9 with an NVIDIA GPU) | A10 | Same scripts, same image | Calibrates every per-core estimate | Same assets | 1 day | — |
| **E10** | 10-UAV ground and airborne RTF on the best candidate | N = 10 (airborne needs authorisation) | T4 F10 0.082 ground; T4 F8b 0.247 air | Ground: passive script. Air: an authorised hover script (Phase 2E `fleet_hover.py` pattern) | Measured, not extrapolated | — | 0.5 day | — |
| **E11** | Newer DART in Harmonic | A rebuilt gz-physics7 dartsim plugin against DART 6.19.x/6.20.x, **sleeping off**, in a derived image | DART 6.13 | Same windows plus the validation protocol | ≥ 15% gain and validation pass | Full validation protocol | 3–5 days | Use the original image |

**Execution order once a worker is released:**

| Order | Experiments | Effort | What it gives |
|---|---|---|---|
| 1 | E1 → E2 → E3 → E5 | ≈ 2.5 days | Cheap and read-only. Answers the main open questions |
| 2 | E4, E6 | — | Cheap execution levers |
| 3 | E7 or E9 | — | Hardware calibration |
| 4 | E10 | — | The 10-UAV ground and airborne numbers |
| 5 | E8, E11 | — | Only if the earlier results justify a fidelity-changing path |
