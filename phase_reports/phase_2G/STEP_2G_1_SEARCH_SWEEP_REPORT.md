# Step 2G-1: Autonomous Search Sweep on the Hardened Fleet Path (MOCKED ONLY)

| | |
|---|---|
| Date | 2026-11-21 |
| Milestone | Roadmap #3, "first single-UAV search mission" (`CURRENT_BLOCKERS_AND_ROADMAP.md`); closes the code side of blocker **K1** (no search in the live mission loop) for the hardened path |
| Scope | Code plus mocked tests. **Nothing was flown, no simulator was started, no gate was changed.** The 0.50 pre-arm RTF rule still blocks live flight (run `2F1s_FIRST_FLIGHT_01`) |
| Labels | VERIFIED (code, test), PLANNED, BLOCKED, UNKNOWN |

## Why this step

The hardened Phase 2F fleet path (deadline, climb monitor, command gate, recovery supervisor, strict confirmation) could only fly the fixed `ShortHop` test profile. The search objects in the legacy path are constructed but never used (K1). The first autonomous rescue mission therefore needed a search profile on the hardened path, so that it inherits every 2F safety behaviour instead of using the unhardened legacy loop.

## What was built (VERIFIED: code and tests)

1. **`src/uavx/flight/search_sweep.py`** (new, simulator-independent, pure geometry). `SearchSweep`:
   - **Search area:** the profile's `extent`, else the manifest's public `roi.mission_extent_enu`. Hidden rescue-site positions are never an input.
   - **Fleet strips:** N vehicles get N equal east-west strips, assigned in pad order. Each vehicle sweeps its own strip **at its own altitude layer**, so the validated layer separation still holds where transits cross other strips.
   - **Lanes:** north-south boustrophedon lanes.
     - Spacing = the **shorter** camera footprint side × (1 − overlap), so it does not depend on heading. The camera is the UAVSim one: 640×480, 2.0 rad horizontal FOV.
     - At 20 m the footprint is 62.3 × 46.7 m and the spacing 37.4 m at 20% overlap.
     - Lanes are spread evenly, so no gap exceeds the spacing, and the sweep starts at the corner nearest the pad.
   - **Plan checks before any movement:** every waypoint inside the geofence less a margin, and a lane-count ceiling. A failed check rejects the plan.
   - **Leg timeouts** scale with distance: dist / (cruise × RTF floor), with a minimum.
   - **Coverage fraction** counts only fully flown lanes.
2. **Orchestrator** (`swarm_orchestrator.py`):
   - `flight_backend.search_sweep` selects `_run_search_sweep()`, and is mutually exclusive with `short_hop`.
   - A `flight_profile` property shares deadline, safety tick and recovery confirmation between both profiles.
   - Sequence: CHECK (plan) → HOLD → SEARCH. In SEARCH, each waypoint goes through `_dispatch` (the 2F-1c-D command gate), with progress checks on arrival, leg timeout, the simulated sweep budget, stop requests (deadline, SIGINT, safety event) and per-vehicle withdrawal (isolation or safety event). Any vehicle not complete gets a `hold`. The **existing** `shutdown()` then does the staggered return to its own pad, landing and confirmed disarm.
   - Termination reasons: `SEARCH_COMPLETE`, `SEARCH_BUDGET_EXHAUSTED`, `SEARCH_PARTIAL`, `SEARCH_PLAN_REJECTED`, or the stop reason.
   - The summary gains `fleet_diagnostics.search`: per-vehicle plan statistics, outcome, waypoints reached and coverage.
   - Camera detection and GCS reporting already ran independently (`_reporting_loop`) and are unchanged.
3. **Config** `config/uavsim_1uav_search_sweep.yaml`: the approved 1-UAV config with only the name, the profile and perception changed.
   - **Area:** `[-250, -130, -100, 100]`, the west edge of the official ROI nearest the pads.
   - **Plan:** 4 lanes, 1,038 m including the transit from the pad, about 208 sim-s at 5 m/s.
   - **Limits:** budget 600 sim-s; deadline 1,800 wall-s.
   - **Camera:** pipeline on.
4. **Bug fix (VERIFIED, real defect found by the new tests): the camera topic was never attributed on the fleet path.**
   - `UAVSimVehicle` stores the manifest topic as `camera_ros_topic`, but `fleet_safety.identities_from_vehicles` read `camera_topic`. That gave `None` for every real manifest vehicle.
   - **Effect before the fix:** with the camera pipeline on, the fleet preflight (`camera topic None not attributable`) would have refused every live camera mission on the hardened path, at 1 or 2 UAVs.
   - The 2-UAV `FleetCameraRouter` construction read `v.camera_topic` on `UAVSimVehicle` and would have raised.
   - **Fixed** in both places. The existing test `test_preflight_requires_attributable_camera_topics_when_camera_enabled` only passed *because of* the bug: its comment said the manifest had no camera sensors, but the parser always derives `/<name>/gimbal_cam/image_raw`. It now tests the real intent, a manifest topic that names another vehicle.
   - **Mutation check:** with the fix reverted, 3 of the new camera tests fail.

## Tests

| Suite | Result |
|---|---|
| `src/uavx/tests/test_phase2g_1_search_sweep.py` (new, 29 tests) | **29 passed** |
| `src/uavx/tests/test_phase2f_1b_fleet_safety.py` (one test corrected, see 4) | passed |
| Full offline suite (main VM) | **1274 passed, 1 xfailed**, rc 0, 712 s (was 1245 + 1; the difference is the 29 new tests). Evidence: `evidence/pytest_full_after_2G_1.txt`. Runbook §0 expected count updated to 1274 |

The new tests cover:
- **Geometry:** footprint, lane spacing and full strip coverage, start corner and alternation, fleet strips (disjoint, ordered, covering), geofence and lane-count rejection, area fallback and refusal, 9 bad-setting refusals, coverage fraction, leg timeout.
- **Orchestrator** (real `SwarmOrchestrator`, fake vehicles):
  - complete sweep in exact waypoint order at the own layer, then return and confirmed landing;
  - commands only to the own sysid, and no LAND, arm or mode commands;
  - budget exhausted, leg timeout, deadline in SEARCH, safety event in SEARCH, plan outside the geofence (no waypoint sent);
  - 2 vehicles each staying in their own strip and layer;
  - reporting active during SEARCH;
  - camera-enabled preflight passing with real manifest topics for 1 and 2 UAVs, and the router using per-vehicle topics.

## What is still not done (PLANNED or BLOCKED)

1. **Live flight: BLOCKED** by the unchanged 0.50 pre-arm RTF rule. 1 UAV on the ground measured 0.451–0.483. Any live attempt needs your decision on the gate (with evidence) and a new authorization.
2. **Runbook revision for a search run (PLANNED):**
   - add the camera bridge (`scripts/uavsim_camera_bridge.py` inside the container) and the search config to §2/§9;
   - change the expected end state from `SHORT_HOP_COMPLETE` to `SEARCH_COMPLETE`;
   - add §0 checksums for the new files;
   - update the §0 suite count (it changes with these tests).
3. **Coverage of the full ROI with one UAV is not possible in one sortie.** The full 500 × 500 m area needs 14 lanes, about 7.7 km and about 1,546 sim-s at 5 m/s and 20 m, more than the 18-minute endurance. The planned answers are a higher layer (wider footprint), 2 or more UAVs (strips already supported), and sortie rotation. A strategy comparison (roadmap #4) is not done.
4. **Detection quality while moving at 5 m/s** is unverified live (UNKNOWN). Phase 2E detected markers only at hover (S3).
5. **The 30-minute dynamic target spawning** (rescue sites appearing up to t = 1800 s) is not addressed by a single sweep. It needs a revisit policy (PLANNED).
