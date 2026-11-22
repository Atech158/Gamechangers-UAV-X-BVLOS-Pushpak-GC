# Step 2H-1: Communication Relay Stations for the Search Sweep (DEVELOPMENT ONLY)

| | |
|---|---|
| Date | 2026-11-22 |
| Base | `main` `21ae30f` (step 2G-3), uncommitted working tree |
| Mode | **Development-only** (user instruction 2026-11-22): nothing executed — no simulator, no tests, no Spot worker. Only `py_compile` and a YAML parse were run |
| Labels | IMPLEMENTED (code written), REVIEWED (inspected statically), UNTESTED (execution pending), BLOCKED |

## 1. Why

Step 2G-3 found that the search area is 115–295 m from the GCS at (−365, 0), while the radio range is 100 m in our config and 50 m in the official `params.yaml` (blocker K5). A lone searcher therefore holds every report and delivers it on return, about 30 s or more late. The 10 s detection-to-GCS requirement needs vehicles that stay in place as relays. This is roadmap milestone 7 (multi-UAV detection mission with relay). It is pure planning, so it can be built without a simulator.

## 2. What was built

| Item | Files | Status |
|---|---|---|
| Relay planner: chain stations, roles, 3-D connectivity, path connectivity profile | `src/uavx/flight/relay_plan.py` (new) | IMPLEMENTED, REVIEWED, UNTESTED |
| Settings `relays`, `relay_comm_range_m`, `relay_safety_margin` with validation; default 0 relays = unchanged 2G behaviour | `src/uavx/flight/search_sweep.py` | IMPLEMENTED, REVIEWED, UNTESTED |
| Orchestrator: relay plan in CHECK (rejects before any movement), relay endurance check, relays fly to station through the same gated `fly_to` and hold until the searchers finish, degraded-relay record | `src/uavx/swarm_orchestrator.py` (`_run_search_sweep`) | IMPLEMENTED, REVIEWED, UNTESTED |
| 16 planner tests (expected values derived by hand) | `src/uavx/tests/test_phase2h_1_relay_plan.py` (new) | WRITTEN, **NOT RUN** |
| 2-UAV config: 1 relay plus 1 searcher | `config/uavsim_2uav_search_relay.yaml` (new) | WRITTEN, NOT FLOWN |

**Design rules:**
- **Same radio model as `ReportLink`:** a link exists when the 3-D distance is at most the range. Stations are planned at range × 0.9, so position error cannot break a planned link. The chain invariant (each link ≤ safe range in 3-D) is asserted, not assumed.
- **Altitude layers:** each relay keeps its own layer, so vertical separation still holds. The chain is computed at each relay's true altitude.
- **Roles:** the vehicles whose pads are nearest the GCS become relays; the rest search the whole area with the unchanged 2G strips. Coverage is not reduced; relays only add connectivity.
- **Degraded relays:** if a relay cannot reach its station, the search continues. Reports fall back to store-and-carry, which already exists, and `search.relay.degraded` records it. Recovery brings every vehicle back to its own pad through the existing staggered recovery.
- **Simulator-agnostic:** no simulator- or MAVLink-specific code in the planner, consistent with the current Gazebo/Webots evaluation.

## 3. What the geometry implies (INFERRED, derived by hand, not executed)

Area x[−250, −130] y[−100, 100]; GCS z 1.5 m; relay at 20 m, searcher at 25 m.

| Radio range | Relays | Station(s) | Searcher path connected |
|---|---|---|---|
| 100 m | 0 | — | only the transit near the pads (area unreachable) |
| 100 m | 1 | about (−277, 0) | about the western half of the area (x ≤ about −188 near y = 0) |
| 100 m | 2 (needs 3 UAVs) | about (−277, 0), (−190, 0) | most of the area |
| **50 m (official)** | 1 | about (−324, 0) | **area not reached** |

**Finding:** at the official 50 m range, roughly 4–5 relays would be needed to reach the area. With fewer vehicles, the 10 s requirement can only be met for detections inside relay coverage. K5 (50 m or 100 m) has become decision-critical: it sets how many vehicles must relay instead of search.

## 4. Pending tests (NOT RUN)

1. `pytest src/uavx/tests/test_phase2h_1_relay_plan.py`: the 16 planner tests.
2. The full suite, to confirm 2G behaviour is unchanged with `relays: 0`; 1317 passed and 1 xfailed are expected, plus the new tests.
3. **Not yet written:** a mocked orchestrator test with 2 vehicles and `relays: 1` (relay reaches station; searcher completes; `degraded` false; relay outcome `ON_STATION`; plan rejected when fleet = relays; endurance rejection). Next step.
4. **Live, later and only with authorisation:** a disarmed plan check, then a 2-UAV flight on the selected simulator.

## 5. Integration risks

- **Camera bridge:** with 2 vehicles the bridge must serve the searcher's camera; whether to bridge the relay's camera too is undecided. Two camera streams are untested live (2F note).
- **Hover endurance:** the relay hovers about 670 sim-s of the 840 usable. Real hover consumption is unmeasured.
- **Link model:** reports take the planned hops only if `ReportLink`'s live positions match the plan. The relay's position-holding accuracy in GUIDED is unmeasured.
- **Radio range:** the range is still undecided between 50 m and 100 m (K5); see §3.
- **Simulator choice:** the backend is still undecided (Gazebo or Webots). The planner is backend-free, but `fly_to` and the hold depend on the existing ArduPilot path.

## 6. Update 2026-11-22 (step 2H-1b, development-only; IMPLEMENTED, REVIEWED, UNTESTED)

**Refactor:** the CHECK-phase relay logic moved out of `_run_search_sweep` into `relay_plan.plan_search_with_relays()` and `relay_summary()`. It covers roles, stations, the relay endurance check, searcher plans and connectivity.
- **Behaviour:** unchanged for `relays: 0`, which is exactly `sweep.plan()`. One error path differs: an undeterminable search area is now reported once instead of twice, and is still rejected.
- **G4 checker:** `scripts/search_plan_check.py` now calls the same function. Before this, a relay config would have been checked as if every vehicle searched, a mismatch with the mission found during this review. The checker also prints the relay block with each station's layer and geofence margin.

**Tests written, not run** (`reports/DEFERRED_TESTS.md` DT-102, DT-105): `src/uavx/tests/test_phase2h_1b_relay_mission.py`, 7 tests:
- the mocked 2-vehicle relay mission (happy path);
- 1-vehicle rejection;
- endurance rejection;
- a frozen relay: the search still completes and the run is marked degraded;
- `relays: 0` unchanged;
- the config check;
- the G4 plan check on the real committed 2-UAV manifest from Phase 2E run F2.


## 7. Update 2026-11-22: radio range settled at 100 m

Organizer clarification (user-reported): the radio range is **100 m**, and K5 is resolved. The 50 m row in §3 is kept as history. The 100 m rows describe the competition case.
