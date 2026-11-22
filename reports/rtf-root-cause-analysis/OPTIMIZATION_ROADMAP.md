# Optimisation Roadmap

**Every quantitative effect below is an estimate unless marked VERIFIED.** "UNKNOWN" means no defensible number exists yet.

**Target:** 10 UAVs at sustained RTF ≥ 0.70. This is an engineering target. No organizer document in our repositories states it as a minimum (UNKNOWN source).

**Gap** (`HISTORICAL_RTF_SCALING.md`, INFERRED):

| Case | Speed-up needed from the T4 | From the A10 |
|---|---|---|
| Airborne | 3.4× | ≈ 2.35× |
| On the ground | 8.5× | 5.5× |

## 1. Effect of each technique

| Technique | Fidelity class | Estimated effect | Basis |
|---|---|---|---|
| GPU rendering (keep) | Safe | Required. CPU-only: cameras at 0.16 Hz, stalls | VERIFIED |
| Faster per-core CPU (A10 → V710 or Xeon 6) | Safe | ≈ 1.05–1.25× | INFERRED, vendor clocks |
| Desktop-class bare metal (Zen 5 / i9 at 5+ GHz) | Safe | ≈ 1.6–1.9× over the A10 | INFERRED |
| T4 → A10 (already done) | Safe | 1.41–1.47× | VERIFIED |
| Main-thread pinning, idle SMT sibling | Safe | +11–15% on T4; UNKNOWN on SMT VMs | VERIFIED (T4) |
| `arducopter` dedicated cores | Safe | 0 | VERIFIED |
| Drop-in allocator | Safe | ≤ 1.1–1.18× (Amdahl on 12–17%) | INFERRED |
| Shorter ground phase in missions (launch promptly, land and stop) | Safe (mission logic, not simulator) | Removes the 2.8× ground penalty from most of the mission | STRONGLY SUPPORTED |
| Camera transport fix (if the loss is in transport) | Safe | Restores 10 Hz delivery; no RTF effect | INFERRED |
| Newer DART (6.19/6.20, sleeping off) | Needs validation | ≤ 1.4× ground, ≤ 1.2× air | INFERRED, Amdahl |
| Bullet / FCL collision detector | Needs validation | UNKNOWN (targets the 25–46% broadphase share). Upper bound ≈ 1.3–1.8× in the air if the broadphase cost vanished | INFERRED |
| PGS solver | Needs validation | ground-only; UNKNOWN | — |
| Bullet-Featherstone engine | High risk | UNKNOWN; feature support unverified | — |
| Visual LOD for UAV meshes, shadow settings | Organizer approval | Large on CPU rendering; small on GPU | INFERRED |
| Webots migration | High risk | UNKNOWN for the official scenario (only a flat-world 2-UAV figure exists) | — |
| Distributed gz-sim | Rejected | Slower (+0.72 ms per step) | VERIFIED |
| Fewer cameras, lower rate or resolution, simplified collisions, fewer trees, a larger step, lock-step off | **Unacceptable** | — | — |

**Combining the safe levers** (INFERRED):
- desktop-class CPU (1.6–1.9×) × pinning (1.1×) × allocator (1.1×) ≈ **1.9–2.3× over the A10**;
- that is about the airborne gap (≈ 2.35×) and far below the ground gap (5.5×).

So **10 UAVs at 0.70 airborne is borderline reachable only on the fastest bare-metal hardware, and not on the ground.** No Azure SKU alone gets there.

## 2. Immediate (low risk, supported by existing evidence)

| # | Change | Hypothesis | Variable | Baseline | Measurement | Success | Accuracy criterion | Effort | Rollback |
|---|---|---|---|---|---|---|---|---|---|
| I-1 | Pin the Gazebo main thread to a dedicated physical core; keep its SMT sibling idle; other processes elsewhere | Fewer migrations and less interference | CPU affinity (`taskset`) | `PR_20261122` (unpinned) | Same windows, 3 repetitions | ≥ 5% RTF | None (execution only) | 2 h | Remove the affinity |
| I-2 | Mission design: minimise grounded time with the simulator running (staggered but prompt take-off; land, disarm, stop the simulator) | The ground costs 2.8× per UAV | Mission timeline (our code) | Current runbooks | Mission wall time | Wall time per mission ↓ | No simulator change | 1–2 days | Revert the mission configuration |
| I-3 | Measure a drop-in allocator (E4) | 12–17% allocator share | `LD_PRELOAD` | Same | Same | ≥ 5% | Ground rest and EKF unchanged within noise | 0.5 day | Remove the preload |
| I-4 | Run the read-only profiling E1, E2, E3, E5 | Resolves the UNKNOWN rows of the evidence matrix | None | — | — | Every wait and contact attributed | None | 2 days | — |
| I-5 | Choose hardware by **per-core speed + an NVIDIA GPU with EGL + no SMT on the main core** | B1 | VM | A10 | E7 | Per-UAV term ↓ | Same image | — | Keep the A10 |

## 3. Experimental (isolated copy, validation required)

| # | Change | Hypothesis | Baseline | Success | Accuracy criterion | Effort | Rollback |
|---|---|---|---|---|---|---|---|
| X-1 | Bullet collision detector with the DART dynamics (`<dart><collision_detector>bullet</collision_detector>`) in a world copy | The AABB-tree broadphase removes the static rehash cost (B3) | DART + ODE | ≥ 20% in the air, ≥ 10% on the ground | `SIMULATOR_ENGINE_COMPARISON.md` §4 protocol, all pass | 2 days | Original world |
| X-2 | DART 6.19/6.20 build of gz-physics7 dartsim, sleeping **off**, threads 1 | Allocation and LCP hot-path work (B2, B4) | DART 6.13 | ≥ 15% | Same protocol | 3–5 days | Original image |
| X-3 | Camera transport fix (C++ subscriber, QoS) if E5 shows a transport loss | B8 | Probe at 8.7 Hz | ≥ 9.8 Hz at 4 cameras | Image content and stamps unchanged | 1 day | Revert the bridge |
| X-4 | Batched FDM receive in a **copy** of ArduPilotPlugin | Fewer wake-ups (part of B5) | Original plugin | ≥ 5% at N ≥ 4 | Identical servo or state sequence (log comparison) | 2 days | Original plugin; **organizer approval for any official use** |

## 4. High risk

| # | Change | Why high risk | Precondition |
|---|---|---|---|
| H-1 | Bullet-Featherstone engine | Different dynamics; feature support unverified (gimbal limits joint, nested model, plane) | E8 load test passes; full validation; organizer approval |
| H-2 | Webots migration | No forest, gimbal or POI spawning yet; not the organizers' simulator | All 7 items in `SIMULATOR_ENGINE_COMPARISON.md` §3, plus equivalence validation |
| H-3 | Visual LOD or shadow changes to official assets | Changes camera images | Organizer approval |
| H-4 | Gazebo Jetty (DART 6.16.6) | Not the official release | Organizer approval |

## 5. Recommended order

1. **I-4** (profiling) and **I-1** (pinning), as soon as a worker is released.
2. **I-2** in mission code now (development-only work, no simulator needed).
3. **E7 / E9:** calibrate the hardware on one fast candidate.
   - Prefer a bare-metal desktop-class reference if one is obtainable.
   - Otherwise `NC24lds_xl_RTXPRO6000BSE_v6` (NVIDIA, Central India) or `NV12ads_V710_v5` (fastest published clock; AMD EGL unverified).
4. **E10:** the 10-UAV ground and airborne numbers on that hardware.
5. **X-1 / X-2** only if steps 1–4 leave a gap that the validated physics change could close, and only with organizer agreement for anything used in competition evidence.
