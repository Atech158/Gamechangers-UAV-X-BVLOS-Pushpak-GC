# UAV-X Search, Coverage and Task-Allocation Strategies: Comparison

Written 2026-11-17. This document belongs with `PUSHPAK_UAVX_COMPLETE_DEVELOPMENT_HANDOFF.md`, and its status labels have the same meaning.

**Bottom line.**
- **No strategy has run end to end:** no search strategy has been run in the official UAVSim forest, by any number of UAVs, while the mission stack also detected markers and reported them.
- **No comparison exists:** no comparative benchmark exists, so **no strategy can be called best**.
- **What runs live:** the only allocation logic that runs live assigns **supplied coordinates** (test waypoints), which is not search.

## 1. Constraints any strategy must meet (from sources actually read)

| Fact | Source | Implication |
|---|---|---|
| Forest 500 × 500 m, x and y ∈ [−250, 250]; GCS and apron at x ≈ −356/−365 | UAVSim MANUAL §1 (VERIFIED) | About 100 m of open ground before the forest. Every vehicle starts west |
| 10 sites with markers 0–9; random layout each run | MANUAL §1 | Search is needed; positions cannot be remembered |
| Sites appear between 30 s and 30 min; **last at exactly 30 min sim** | MANUAL §1 | One sweep is not enough. Revisiting and persistence are needed |
| 20 min endurance (T_MAX_BATTERY 20) | `test/params.yaml`, brief | A single vehicle cannot cover the whole 30 min window. Staggered launches or relaunch are needed (not designed) |
| Camera 640×480, about 115° HFOV (2.0 rad); footprint 47 m at 15 m and 62 m at 20 m | MANUAL §5.2, §6 | Lane spacing can be wide. The Phase 1 planner's 60° HFOV assumption is wrong |
| Marker detection 30/30 at 15–30 m, 12/30 at 35 m, camera held still | MANUAL §6 (REPORTED by organisers) | Search at 15–25 m. Slow down or hover to confirm |
| Trees reach about 7 m; collision shapes 6.5 m; cruise ≥ 10 m | MANUAL §1 | The 20/25 m layers are clear of trees |
| R_SAFE 20 m; R_COMM 50 m (official file), 100 m (brief) | `test/params.yaml`; brief | Partitioning and relays depend on which value is right. **Conflict open** |
| Simulator speed | Phase 2E benchmarks | A full 30-min-sim run takes about 1–3.3 h of wall time, so strategy comparison must also use a cheaper kinematic harness |

## 2. Strategies

### S-A. Known-POI priority allocation (Stage 1 MissionPlanner)
- **Status: implemented; used live only with supplied test waypoints (2C, 2D, 2D-FIX, 2E). Not a search.**
- **Algorithm:**
  - The pending POIs are sorted by priority.
  - At the start, the top-N tasks are matched to surveyors by sorting both on Y (non-crossing corridors).
  - Each idle surveyor then takes the next highest-priority task.
  - `inject_dynamic_poi` adds tasks at runtime, with preemption.
- **Waypoints:** supplied in the config or by injection, with coordinates known beforehand. Not legitimate under fair play for discovering sites.
- **How tasks reach a UAV:** the orchestrator's guidance tick.
- **Coverage tracking:** a task is either complete or not. There is no area coverage.
- **Overlap handling:** a task held by one UAV is excluded for the others.
- **Communication constraints:** none in the allocation itself.
- **Failure response:** Stage 1 reclaims the tasks of a UAV that returns home (REPORTED, Phase 4). Not exercised on the ArduPilot path.
- **Advantages:** simple, and live-proven to fly waypoints accurately (0.04–0.09 m closest approach in 2C).
- **Disadvantages:** needs known targets; task timestamps use wall `time.time()`.
- **Evidence:** live 2-waypoint missions; Stage 1 unit tests.
- **Limitations:** not a search algorithm.

### S-B. Chunk grid, hierarchical chunk selector, boustrophedon lanes and GCS validation (Stage 2 Phase 1)
- **Status: implemented and unit-tested; NOT wired into the mission loop** (VERIFIED: constructed in `SwarmOrchestrator.__init__` at about lines 397–440 and never called after that).
- **Algorithm:**
  - The GCS holds 100 chunks of 50 × 50 m, with leases (120 s), versions and states.
  - Each UAV picks a chunk by a weighted score: distance, expected coverage, connectivity (western priority), priority, and a hard battery gate at 25%.
  - Inside a chunk, a boustrophedon sweep runs at 22 m with 25% lane overlap. An unverified ArUco candidate pre-empts the sweep for an inspection at 16 m.
  - A private 2 m subcell map records footprint coverage.
  - The GCS accepts a chunk at ≥ 90% coverage, mean quality ≥ 0.5 and ≤ 25 gap cells; otherwise it marks `RESCAN_REQUIRED`.
- **How tasks reach a UAV:** a chunk lease.
- **Coverage tracking:** the subcell map, with a compact summary sent to the GCS.
- **Overlap handling:** exclusive leases; versioned updates reject stale data.
- **Communication constraints:** a connectivity term in the score, the 100 m mesh, and the 10 s isolation state machine (which interrupts the scan).
- **Failure response:** an expired lease becomes `INTERRUPTED` and can be reassigned (unit test 22).
- **Advantages:** complete, auditable coverage; explicit rescan; tolerant of disconnection.
- **Disadvantages:**
  - static chunks ignore that sites appear over time (`COMPLETED` chunks never reopen);
  - the 60°/45° FOV assumption is wrong for the official 115° camera;
  - a 50 m chunk is about one footprint wide at 20 m, so the sweep inside it is almost redundant.
- **Evidence:**
  - 25 unit tests (`test_phase1_swarm_autonomy.py`);
  - the legacy kinematic harness `scripts/chunk_scan_integration.py` (REPORTED in the Phase 2 report; no output located).
- **Limitations:** never flown; never compared against another strategy.

### S-C. Directional score fusion (Stage 2 Phase 1)
- **Status: implemented and unit-tested; not wired.**
- **Algorithm:**
  1. A hard filter removes candidates that break the geofence or the 20 m 3D separation.
  2. A weighted score ranks the rest: coverage gain 0.40, AI interest 0.25, distance 0.15, connectivity 0.15, overlap penalty 0.05.
  3. A heading-hysteresis bonus of up to 0.15 favours the current heading.
- **AI input:** `NullAIGuidanceModel` returns 0, so the AI term contributes nothing today.
- **Advantages:** safety comes first; it can take an AI prior.
- **Disadvantages:** the weights are untuned; no AI model provides directional interest.
- **Evidence:** unit test 9 only.

### S-D. CAAFS: Connectivity-Aware Adaptive Frontier Search
- **Status: proposed only.** It was declared to replace S-B for "Phase 3" (Phase 2 report §5, 2026-10-23). No code exists: no `caafs` or `frontier` symbol in `src/` (VERIFIED by grep).
- **Intended design** (one diagram, no spec): a continuous coverage-confidence belief map, information-theoretic frontier selection and connectivity-constrained trajectories.
- **Evidence:** none.
- **Note:** this decision was never revisited after the 30-minute dynamic-spawn rule became known (2D-FIX). A belief map would need to decay coverage confidence over time.

### S-E. Coverage grid and target registry (Phase 2E)
- **Status: data structures implemented and live-exercised during hover; no allocation or search algorithm** (`target_registry.py` docstring: "The adaptive search and the allocation algorithm are later work").
- **Algorithm:**
  - `CoverageGrid` marks the cells under the camera footprint of the vehicle's actual pose.
  - `TargetRegistry` keeps discovered targets separate from planner tasks, with reporting state and task candidates for confirmation.
- **Advantages:** fair-play clean (only own camera and pose); credits coverage only where the camera actually looked.
- **Disadvantages:** nothing chooses where to fly from it yet.
- **Evidence:** live S3/S3b (single UAV, hover over open-ground plates); mocked tests in `test_phase2e_targets_and_integration.py`.

### S-F. Partitioned CAAFS coverage for 4 UAVs (Phase 2F-2a)
- **Status: planned only** (2F audit-and-plan §6). Not designed in detail.

### S-G. 2-UAV short hop (Phase 2F-1b2)
- **Status: implemented, mocked only. A separation test, not a search.**
- **What it does:** each vehicle climbs at its own layer (20 m or 25 m), flies 40 m east of its own pad, dwells, and returns in a staggered order.
- **Value:** it tests the multi-vehicle flight-safety layers that any search will need.

## 3. Comparison table

| Strategy | Status class | Waypoint source | Task delivery | Coverage tracking | Overlap handling | Comms awareness | Failed UAV | Live evidence |
|---|---|---|---|---|---|---|---|---|
| S-A Known-POI allocation | Implemented and tested (live with test waypoints) | Supplied coordinates | Guidance tick | Task done or not | Task ownership | None | Task reclaim (Stage 1, not on ArduPilot) | 2C/2D waypoint flights |
| S-B Chunk grid + boustrophedon | Implemented, not tested in realistic simulation, **not wired** | Chunk lanes | Chunk lease | 2 m subcells + GCS audit | Exclusive leases | Score term + isolation SM | Lease expiry → reassign | None |
| S-C Directional scoring | Implemented, not wired | Candidate headings | — | Coverage-gain term | Overlap penalty | Score term | — | None |
| S-D CAAFS | **Proposed only** | Frontiers (intended) | — | Belief map (intended) | — | Connectivity constraint (intended) | — | None |
| S-E Coverage grid + registry | Partially implemented (data only) | — | — | Footprint cells from actual pose | — | — | — | Hover only (2E) |
| S-F Partitioned 4-UAV CAAFS | Planned | — | — | — | Partitions | — | Reassignment (planned) | None |
| S-G Short hop | Implemented, mocked | Own pad + 40 m E | Per-vehicle profile | n/a | Altitude layers | n/a | Per-vehicle isolation | None (mocked) |

**Abandoned:**
- S-B was declared superseded by S-D, but its code is kept.
- The Stage 1 known-POI framing has been abandoned as a search method; its code is still used for test waypoints.

## 4. What a fair comparison needs (proposed, not done)
1. **Harness.** A kinematic harness that uses the official geometry:
   - 500 m forest and 115° camera;
   - the detection-vs-altitude curve from MANUAL §6;
   - the official dynamic-spawn distribution: sample seeds offline. 2E generated 2,000 throwaway seeds, so the distribution is known (VERIFIED in 2E).
2. **Metrics:**
   - markers found;
   - time to find, measured from spawn;
   - localisation error;
   - coverage over time;
   - revisit latency;
   - energy use;
   - reports delivered within 10 s under R_COMM 50 m and 100 m;
   - robustness to losing one UAV.
3. **Candidates:**
   - S-B, fixed to the true FOV and with chunks that reopen;
   - lane sweeps by vertical strip per UAV;
   - an S-D frontier search with confidence decay.
4. **Live check.** Live confirmation of the best two on the worker, at 1 and then 2 UAVs.
