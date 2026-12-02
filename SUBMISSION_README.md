# PUSHPAK UAV-X BVLOS — Techfest IIT Bombay, Stage 2 submission

**Source revision:** `8b8f480` (`fix(l-chain): relaunch climb-state fix + vertical-split parallel returns`, L-chain rolling-recharge line) plus a docs/assets-only commit. Tag: `stage2-submission`. Later work lives on `dev/post-submission`; the tag is never moved.
Predecessor submission base `9fcb36f` is an ancestor of this tree; the earlier docs commit `e9a0876` is carried forward (cherry-picked).
Rejected, not included: `ad31b9f` (hung ~3080 sim-s), `361ceb3` and `834d815` (two-layer return lane; airborne min separation 16.0 m).

## READ THIS FIRST — evidence classes (measured results only)

| Class | Environment | What it is | What it can prove |
|---|---|---|---|
| **A** | **ASEE** research simulator, synthetic perception | Strategy-level search/rotation evaluation (scenario `GCSEQ:nominal_official:screening:230100`) | Search *strategy* only. Not physics, not the production controller. |
| **B** | **Lightweight sim — OFFLINE SYNTHETIC** (`tools.lightweight_sim`, virtual clock, synthetic camera, no YOLO) | Runs the production L-chain controller code against a fast model | Scheduling / launch / recovery behaviour only. **Not** SITL, **not** physics, **not** detector validation. |
| **C** | **Webots + ArduPilot SITL** (UAVSim) | Full-physics 14-UAV run RUN23 at `e478ef5` | The only physics evidence. **`8b8f480` was NOT flown in Webots** (RUN24 not flown). |

Anything not measured is **NOT EVALUATED**. Nothing below is a projection.

### Headline numbers for this revision (Class B, OFFLINE SYNTHETIC, 14 UAV, 1 km², 2 m cells)
| Run (evidence/lightsim/…) | Commit | Coverage | Launched | Rotations / launches | Min airborne sep (summary) | Safety events logged | Termination |
|---|---|---|---|---|---|---|---|
| `fix3_8b8f480` (no instant recharge) | 8b8f480 | 8.28 % (20,699/250,000) | 14/14 | 21 / 24 | 12.0 m (SEPARATION event 12.20 m < 20 m at 3228 s, UAV1/UAV3, UAV3 UNEXPECTED_LANDED/DISARM) | 4 | `CHAIN_RELAUNCH_FAILED` at 3369.8 sim-s |
| `fix3ir_8b8f480_instant` (organiser instant recharge) | 8b8f480 | 8.24 % (20,604/250,000) | 14/14 | 21 / 24 | summary `min_pairwise_airborne_3d` 22.85 m; but SEPARATION event 12.02 m < 20 m at 3212 s was also logged (UAV1/UAV3) | 4 | `CHAIN_RELAUNCH_FAILED` at 3350.4 sim-s |
| `run24_9fcb36f_full` (previous base) | 9fcb36f | 2.37 % | 14/14 | 15 rotations | 42.05 m | UNEXPECTED_LANDED in recovery at 5412 s | `CHAIN_RELAUNCH_FAILED` at 5416.6 sim-s |

Common to both `8b8f480` runs: 0 battery RTH/critical events, 0 geofence violations, all 14 landed on their own pad, min battery 42.97 %, max 4 simultaneously surveying, full 14-UAV formation time **not reached** (null), POIs **not seeded** (0 POIs; detection NOT EVALUATED), connectivity ≈ 39.4–39.7 % of samples all-airborne-linked-to-GCS (lightsim link model is coarse). Both runs ended on a relaunch failure and the logged separation event above; we report it rather than hide it.

Full-physics (Class C) reference: RUN23 `e478ef5`, 2.65 % frame coverage, min separation 30.51 m, 0 collisions, 14/14 back on pads, ended `CHAIN_RELAUNCH_FAILED`, safety compliance `UNVERIFIED`; 8 verified object reports to GCS.
ASEE (Class A) reference: 95.5 % coverage, 10/10 synthetic POIs reported on time, 14/14 recovered, min separation 20.57 m — a strategy model result, **not** flight.

Full 17-metric table with run IDs, commits, evidence paths and methods: [`evidence/final/FINAL_METRICS.md`](evidence/final/FINAL_METRICS.md) / `.json` (generated against `9fcb36f`/RUN23; rows for `8b8f480` are the lightsim runs above, and this README supersedes the `9fcb36f` lightsim rows for the submitted revision).

## Contents (paths)
| Item | Path | Size |
|---|---|---|
| L-chain mission source | `src/uavx/flight/chain_executor.py`, `src/uavx/swarm_orchestrator.py`, `src/uavx/safety/` | – |
| **UAVSim compatibility adapter** | `src/uavx/flight/uavsim_adapter.py`, `src/uavx/flight/uavsim_binding.py`, `config/uavsim/pushpak_forest_rescue_10.yaml`, `config/uavsim_*.yaml`, `config/uavsim_iris_gimbal_mount.parm`, `config/uavsim_link_failsafe_overlay.parm` | – |
| **Configuration files** | `config/l_chain_14uav.yaml` (sha256 `7b462b23583bebaa650688d38a9086e37f8c7e3fdf120dafa213f82c13faa8db`), `config/competition_constraints.yaml`, `config/sample_disturbances.yaml`, `config/fleet_10uav.yaml`, `config/*` | – |
| **Model weights (M001 detector, 5 classes)** | `models/m001/best.pt` (sha256 `c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586`) | 5.5 MB |
| Metrics / evidence | `evidence/final/` (FINAL_METRICS.md/.json, metrics_RUN23.json), `evidence/lightsim/` (summaries of fix3, fix3-instant-recharge, run24), `evidence/lawnmower/` (lawnmower metrics incl. `metrics_LAWNMOWER-FINAL-01_partial.json`, STATUS.md) | ≈ 9 MB |
| Videos | `evidence/videos/` (see below) | 2.3 MB |
| Docker recipe | `docker/build_lchain.sh <sha>` (image not built/published; lawnmower image `pushpak:lawnmower-final` built on the team host) | – |
| Reproduction | [`REPRODUCE_SUBMISSION.md`](REPRODUCE_SUBMISSION.md) | – |

## Demo videos (all rendered only from recorded telemetry; nothing synthetic added)
| File | Environment label |
|---|---|
| `evidence/videos/RUN23_LCHAIN_webots.mp4` | **Webots + ArduPilot SITL** (Class C), RUN23, commit `e478ef5` |
| `evidence/videos/LIGHTSIM_run24_9fcb36f.mp4` | **Lightweight sim, OFFLINE SYNTHETIC** (Class B), run24 on `9fcb36f` — *not* the submitted revision's run, and not physics |
| ASEE mission video | **NOT FOUND on the build host at packaging time — NOT INCLUDED.** The ASEE result is reported as numbers only (Class A). Older Sept-2026 2D renders exist on the build host but are from a different (pre-ASEE) project stage and are not used here. |

## Architecture (src/uavx)
- `swarm_orchestrator` — mission state machine; runs the L-chain executor for the 14-UAV config.
- L-chain executor — serialized safe arming/takeoff from designated pads, L-shaped relay chain back to GCS, sweep advancement, rotation to own pad for organiser-approved instantaneous recharge, queue-aware staggered returns, rolling replacement launches, vertical-split parallel returns.
- `flight/` — ArduPilot MAVLink async backend and `uavsim_adapter` / `uavsim_binding` (Webots UAVSim vehicles).
- `safety/` — separation (20 m), geofence, altitude, speed governor (5 m/s), battery monitor (RTH 20 %, critical 10 %), failsafe policy; no safety threshold was weakened in this revision.
- Comms/DTN, `disturbance/`, perception (camera bridge, frame-coverage accounting, detection-to-GCS reporting), `telemetry/`.

## Known limitations (honest status)
- `8b8f480` has only lightsim (Class B) evidence; no Webots flight. Both lightsim runs end `CHAIN_RELAUNCH_FAILED` with a logged 12 m separation event around 3.2 ks sim-time; full 14-UAV formation time is not reached; coverage is ≈8.3 % of 1 km² in the sim, far below full coverage.
- Detection/POI performance on this revision: NOT EVALUATED. The 8 Webots reports (RUN23) and the ASEE 10/10 synthetic POIs are from other revisions/environments.
- Disturbance results exist only in lightsim panel tests (`088146b`, in `evidence/final`); no disturbance was injected in any Webots chain run.
