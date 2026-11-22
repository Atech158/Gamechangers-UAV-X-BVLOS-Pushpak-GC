# ArduPilot Lock-Step Analysis

Source: the organizer plugin `uavsim/gz_plugins/src/ArduPilotPlugin.cc` at `d42d39e` (2,043 lines) and `registry/backends/ardupilot/backend.yaml`. Measurements are from Phase 2E, `c3bca15` and the 2026-11-22 runs. Nothing was run.

## 1. Configuration (VERIFIED)

| Item | Value | Where |
|---|---|---|
| Lock-step | `lock_step: true` | `backend.yaml:17` |
| SITL | ArduCopter (`sim_vehicle.py`, JSON FDM), one process per vehicle; MAVProxy per vehicle | `backend.yaml` |
| FDM ports | `fdm_base` 9002 + 10·index, UDP on 127.0.0.1 | `backend.yaml` |
| Physics step | 1 ms, so the FDM exchange runs at **1 kHz of simulated time** | world |
| Receive timeout | 10 ms per attempt once online, 1 ms before | `ArduPilotPlugin.cc:1471-1484` |

## 2. The timing path of one 1 ms step (VERIFIED from source; ordering per gz-sim 8)

1. **PreUpdate, main thread, systems in order.** In each vehicle's `ArduPilotPlugin::PreUpdate`, lock-step mode loops `while (!ReceiveServoPacket() && arduPilotOnline)` (lines 1204-1215). The main thread **blocks** until that vehicle's servo packet for this step arrives. It then runs `ApplyMotorForces` (line 1228).
2. **Update:** physics (DART) steps 1 ms.
3. **PostUpdate:**
   - each vehicle's `ArduPilotPlugin::PostUpdate` builds the state JSON (`CreateStateJSON`) and `SendState()` (lines 1235-1251);
   - gz-sim 8 runs PostUpdate systems on worker threads and then waits at a barrier (`gz::sim::Barrier::Wait`, seen in Phase 2E gdb samples);
   - the Sensors system's PostUpdate may also wait for the render thread; see `CAMERA_RENDERING_PIPELINE_AUDIT.md`.
4. **SITL:** each `arducopter` receives its state, runs one scheduler loop and replies with servo PWM. Gazebo picks that up in step 1 of the next iteration.

## 3. Answers

| Question | Answer | Label |
|---|---|---|
| Does every physics step wait for SITL? | **Yes.** One request–reply per vehicle per simulated millisecond | VERIFIED (source) |
| Do 10 SITL processes advance independently? | Each is a separate process advancing on its own FDM input. All N states are sent in PostUpdate **before** the next PreUpdate waits. So the N SITL loops compute **concurrently**, and the waits in PreUpdate overlap: vehicle k's reply has usually arrived while vehicle k−1 was being waited for | VERIFIED (code order); the overlap in practice is INFERRED |
| Does the slowest aircraft limit the whole simulation? | **Yes, by construction.** The step cannot complete until every vehicle's reply has arrived. Per-step wait ≈ max over vehicles of (SITL loop time + wake-up and UDP latency) − the time Gazebo spends in between | VERIFIED (mechanism) |
| Network and IPC overhead | UDP loopback, 2 datagrams per vehicle per step; JSON text built every 1 ms per vehicle (`CreateStateJSON`). Cost per vehicle UNKNOWN; part of the 14% "ECS, systems, plugins" share in the air | INFERRED |
| Controller update frequency | 1 kHz simulated (the FDM rate equals the physics rate) | VERIFIED |
| CPU scheduling and context switches | Gazebo: 17.7k switches/s and 7.4k migrations/s on the unpinned A10 worker; 27.6k switches/s on Zen 5. **0 migrations when pinned** (T4, `c3bca15`). `arducopter` uses 3–8% of a core each | VERIFIED |
| Affinity | Phase 2E: pinning the main thread gave +11–15%. Giving `arducopter` a dedicated core gave **no further gain** (0.444 against 0.451–0.461, `c3bca15`) | VERIFIED |
| Clock synchronization | ArduPilot `SYSTEM_TIME` versus Gazebo `/stats`: they agree within 0.013 RTF (A10) and 0.04 (Zen 5) over the steady window. Lock-step holds | VERIFIED |
| Synchronization stalls | The main thread is 77–92% busy on-CPU and **8–23% off-CPU** per step. Measured lock-step plus barrier wait: **0.36–0.39 ms per step** on T4 (`c3bca15`, `perf sched`). The split between SITL wait, PostUpdate barrier and sensors wait is **UNKNOWN** | VERIFIED (total); split UNKNOWN |

## 4. Is lock-step what makes fleets slow? No (STRONGLY SUPPORTED)

- If the lock-step wait added up per vehicle, the main thread's busy share would fall as N grows. **It does not:**
  - T4: 84% at 1 UAV, 83.5% at 2, 78% at 8;
  - A10: 87.6% at 1, 90.6% at 2, 91.9% at 4.
- The growth in wall time per simulated second (1.147 s per UAV on the ground on T4) is therefore **main-thread compute**, not waiting.
- `arducopter` at 3–8% of a core per instance means each SITL loop costs about 0.1 ms of CPU per step. The loops run in parallel on other cores.
- **Where lock-step does cost:** a fixed part. Roughly 0.2–0.4 ms of each step is latency (UDP wake-up and the scheduler), not compute. A faster core shortens it only partly.
  - This matches the fixed term improving only 1.18× from T4 to A10, against 1.57× for the per-UAV term (`HISTORICAL_RTF_SCALING.md`).
  - INFERRED: no per-component wait breakdown exists.

## 5. What could safely run in parallel

| Candidate | Safe? | Comment |
|---|---|---|
| The N SITL loops | **Already parallel** (separate processes, sent before waiting) | — |
| Overlapping SITL compute with Gazebo physics of the same step | No | Each step's motor forces depend on the reply to the previous state. Pipelining by one step changes control timing: a fidelity change |
| Doing several vehicles' receives at once (`poll` on N sockets) instead of one blocking receive per plugin | **Yes, in principle.** Semantics stay the same; only wake-ups are batched. Gain is bounded by the wait share (8–23%) and probably much smaller, because waits already overlap | INFERRED; needs a change to the organizer plugin, so **organizer approval** |
| Cheaper state serialization (binary instead of JSON) | Changes the protocol on both sides (ArduPilot `SIM_JSON`) | Not allowed |
| Raising SITL or main-thread priority, or pinning | **Yes** (execution only) | Pinning measured +11–15%; a further `arducopter` core gave 0 |

## 6. Bottom line

Lock-step is **required for fidelity and is not the fleet-scaling bottleneck**. It contributes part of a fixed, latency-bound cost per step. The largest safe lever on it is low wake-up latency, which means pinned cores and no SMT sibling contention on the main thread.

Not allowed:
- disabling lock-step;
- changing the 1 kHz FDM rate;
- replacing ArduPilot.

**Missing measurement:** `perf sched` / `offcputime` attribution of the main thread's off-CPU time to (a) `recvfrom` in `ArduPilotPlugin`, (b) the PostUpdate barrier, and (c) the Sensors `renderCv` wait, at N = 1 and N = 4 (E1).
