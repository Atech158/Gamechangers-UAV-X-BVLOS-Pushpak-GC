# Simulator and Engine Comparison

**Rule applied:** a candidate is viable only if it reproduces the **whole official scenario and its interfaces**:
- the organizer world (500 m forest, 726 trees, 827 collision cylinders, the ground plane);
- the ArduPilot Iris + gimbal models and parameters;
- lock-step SITL at 1 kHz;
- 640×480 / 10 Hz / 2.0 rad cameras;
- dynamic POI spawning by UAVSim;
- the UAVSim manifest, logging (`uavsim down` packing) and the Docker image.

## 1. Summary

| Candidate | Physics fidelity versus the reference | Integration effort | Measured gain | Verdict |
|---|---|---|---|---|
| **Gazebo Harmonic + DART 6.13 (reference)** | The reference | — | — | Keep as the competition baseline |
| Harmonic + newer DART (6.16–6.20, rebuilt plugin) | **Changes physics**: contact, cylinder resting, joint-limit recovery, sleeping on by default in ≥ 6.19 | Rebuild gz-physics7 dartsim against a new DART in a derived image | None measured. Amdahl bound ≤ 1.4× on the ground, ≤ 1.2× in the air | **Experimental**, validation required. Cannot reach the 10-UAV target alone |
| Harmonic + DART with the Bullet or FCL **collision detector** | Changes contact generation; dynamics unchanged | World edit (`<dart><collision_detector>`); parsing in 8.15 unverified | None. Hypothesis: helps the static-geometry broadphase (D1) | **Experimental**; organizer approval needed for any competition use |
| Harmonic + DART **PGS** solver | Approximate LCP: different contact forces | World edit | None | Low priority: the solver matters only on the ground |
| Harmonic + **Bullet-Featherstone** engine | A different dynamics engine (Featherstone articulated bodies) | Engine selection in the Physics system; **feature support for our models unverified** | None | **High risk** |
| Harmonic + **Bullet** (rigid-body, non-Featherstone) | Different engine; weaker articulation support in gz-physics (REPORTED) | As above | None | **Likely INCOMPATIBLE**: verify first |
| Newer Gazebo (Ionic / Jetty) | Jetty brings DART 6.16.6 plus other changes | The organizer image is Harmonic (`GZ_VERSION=harmonic`); a different simulator release from the organizers' | None | Not the official environment |
| **Webots** (branch `experiment/webots-full-migration`) | Different engine (ODE in Webots), different models, **no forest, no gimbal, flat world** | Weeks (§3) | Disarmed 2 UAVs on a flat floor: ≈ 0.8× realtime-capped, 5.8× unthrottled | **Not viable** for competition equivalence today |

## 2. Bullet engines: required feature checklist (all UNVERIFIED on our image)

To be checked by loading the plugin against the world in an isolated copy (`FUTURE_PROFILING_EXPERIMENTS.md` E8) before any benchmark.

| Requirement | Why | Bullet-Featherstone | Bullet |
|---|---|---|---|
| Link force and torque application (`ExternalWorldWrenchCmd`) | ArduPilotPlugin `ApplyMotorForces`; lift and drag | Expected (REPORTED in gz-physics feature lists) | Expected |
| Revolute joints with velocity or force commands | Rotor joints, 3 gimbal `JointPositionController`s | Expected | Limited (REPORTED) |
| Revolute joint with limits [0, 0] used as a fixed joint | Gimbal mount (`fragment.sdf.j2`) | UNKNOWN | UNKNOWN |
| Nested models | The gimbal is a nested model | UNKNOWN for gz-physics 7 | UNKNOWN |
| Mesh collisions (STL, DAE) | Iris base, gimbal arms | Expected | Expected |
| Infinite plane collision | Ground | UNKNOWN | UNKNOWN |
| A static link with 827 cylinders | Forest | Expected | Expected |
| Inertia and gravity semantics | All | Engine-specific integrators: **trajectories will differ** | Same |

Any engine swap changes take-off, landing and ground-contact behaviour, the very phase that dominates fleet cost. A swap needs organizer approval and a validation against the reference (§4).

## 3. Webots: state of the branch and what equivalence would need

**Branch `experiment/webots-full-migration`** (head `daad379`, 2026-11-21), from its own handoff and TODO.

VERIFIED by its authors:
- 1 and 2 Iris UAVs lock-stepped with ArduCopter 4.7.1 (`SIM_Webots_Python`); disarmed HEARTBEATs on manifest sysids;
- a 640×480 camera at 10.0 Hz simulated reaching our `FrameReceiver`;
- coordinate chain error 5 mm;
- `SwarmOrchestrator` preflight passes;
- Docker reproducibility from a fresh clone.

Missing for equivalence, per the branch's own list plus this audit:
1. **The official forest:** 726 trees with matching collision, the ground, the GCS apron, boundary posts and ROI. The branch has a flat world only.
2. **The gimbal model**, with ArduPilot mount control. The branch has a fixed nadir camera.
3. **Dynamic POI spawning:** UAVSim places sites and schedules late appearances, up to t = 1800 s. Not ported.
4. **UAVSim manifest semantics, run logging and packing** (`uavsim up/down`), and the scoring inputs. Only the manifest is generated.
5. **Vehicle dynamics parity:** Webots' Iris proto against the Gazebo Iris. Never compared; the RTF was measured disarmed on the ground only.
6. **The ArduPilot parameter set and the `SIM_Webots_Python` timestamp bug**, mitigated by a keep-alive.
7. **A rendering comparison:** shadows, lighting and ArUco detectability.

**Performance evidence:** the 5.8× unthrottled figure is for 2 idle UAVs on a flat floor with no forest. It says nothing about the official scenario (the rule "no migration on a simple-world benchmark" applies).

**Verdict:** Webots is a plausible research path, but not a competition-equivalent one. The organizers judge on their Gazebo environment. Migration is **high risk**, with an effort of weeks (INFERRED). It can deliver 10-UAV speed only by giving up equivalence.

## 4. Validation protocol for any engine or solver change (needed before trusting a speed-up)

The reference is DART 6.13 with ODE, the same seed and the same commands. Compare, on an isolated copy:

| Check | Pass criterion |
|---|---|
| Free fall | Error ≤ 1 cm over 0.2 s |
| Hover thrust | PWM at hover within ±2% |
| Take-off climb | Time to 10 m within ±5% |
| Hover position hold | RMS within ±10% |
| Landing | Touchdown vertical speed and final pad error within ±10% |
| Ground rest | z = 0.195 ± 0.005 m; drift ≤ 1 cm per 60 s |
| Tree contact | A scripted vehicle reaches a trunk with the same contact time (±1 step) and a similar rebound |
| Gimbal | Commanded angles reached with the same settle time |
| Camera | Footprint identical, since geometry is unchanged |

**Any failure means the engine is not equivalent.**
