# Deferred Tests Ledger (execution queue)

| | |
|---|---|
| Created | 2026-11-22, development-only mode |
| Purpose | Every implemented-but-unverified change and every pending verification, in **dependency order**, for the testing workstream to run once testing is authorised |
| Relationship | `TEST_AND_EVIDENCE_REGISTER.md` (2026-11-17/18) remains the record of tests **already run**. Its open items are carried here (§5) and cross-referenced. When a DT entry is executed, record the result here **and** add a row to the register |
| Rules | Status is one of NOT RUN, BLOCKED, RUNNING, PASS, FAIL. Nothing is PASS from code inspection. Evidence location is filled only when results exist |
| Branch state | All entries marked "uncommitted" are in the working tree of `main` at base `21ae30f`. **No commit or branch has been authorised** in development-only mode (commit requires approval; `github-backup-every-task` is suspended meanwhile) |

## Execution order (tiers)

| Tier | Scope | Infrastructure | Gate |
|---|---|---|---|
| **T0** | Offline regression on the main VM (pytest), smallest blast radius first | techfest-Main, no simulator | Owner authorises testing |
| **T1** | Disarmed live checks on a GPU worker under `SIM_LOCK` | A released GPU worker | Owner releases a worker; per-run authorisation |
| **T2** | Armed flights | GPU worker | Verbatim flight authorisation per run |
| **T3** | Performance experiments | GPU worker | Owner releases a worker; isolated from the baseline |

**Run T0 completely before any T1; stop on the first FAIL in a tier and report.**

---

## T0: offline regression (main VM, no simulator)

### DT-001: full offline suite with the uncommitted 2H-1 changes

| Field | Value |
|---|---|
| Feature | Whole `src/uavx` stack after the 2H-1 edits to `search_sweep.py` and `swarm_orchestrator.py` |
| Implementation | Relay settings added to `SearchSweep` (default 0); relay planning, role, endurance check and hold added to `_run_search_sweep` |
| Files | `src/uavx/flight/search_sweep.py`, `src/uavx/swarm_orchestrator.py`, `src/uavx/flight/relay_plan.py` (new) |
| Commit / branch | Uncommitted (working tree on `main`, base `21ae30f`) |
| Static review | DONE (`phase_reports/phase_2H/STEP_2H_1_RELAY_REPORT.md` §2; `py_compile` only) |
| Test type | Regression (unit + mocked integration) |
| Procedure | `cd ~/uavx-project && ~/uavx-env/bin/python -m pytest -q src/uavx/tests 2>&1 \| tee phase_reports/phase_2H/evidence/pytest_full_after_2H_1.txt` |
| Expected | The 1,317 existing tests pass with 1 xfailed (the 2G-3 baseline), plus the new 2H tests (DT-101, DT-102) |
| Acceptance | rc 0; no previously passing test fails; the xfail is still only the legacy MAVSDK `instance_id` one |
| Risk | **HIGH** if it fails: the orchestrator change touches the live search path. With `relays: 0` the path must be behaviourally unchanged |
| Dependencies | None |
| Status | **NOT RUN** |
| Evidence | — |

### DT-101: relay planner unit tests

| Field | Value |
|---|---|
| Feature | `flight/relay_plan.py`: chain stations, roles, 3-D connectivity, path profile, settings validation |
| Files | `src/uavx/tests/test_phase2h_1_relay_plan.py` (16 tests, expected values derived by hand) |
| Commit / branch | Uncommitted |
| Static review | DONE: each expectation hand-checked; two wrong expectations and a wrong area corrected before writing (2H-1 report) |
| Test type | Unit |
| Procedure | `~/uavx-env/bin/python -m pytest -q src/uavx/tests/test_phase2h_1_relay_plan.py` |
| Expected | 16 passed |
| Acceptance | All pass. On a failure, check the hand derivation in the test docstrings **before** changing code |
| Risk | MEDIUM (pure geometry) |
| Dependencies | None |
| Status | **NOT RUN** |
| Evidence | — |

### DT-102: relay roles in the mocked mission

| Field | Value |
|---|---|
| Feature | Orchestrator integration of 2H-1: CHECK-phase rejection, relay hold, degraded relay, `relays: 0` unchanged |
| Files | `src/uavx/tests/test_phase2h_1b_relay_mission.py` (7 tests: 6 mocked-mission tests and 1 G4 plan check on the real committed 2-UAV manifest `phase_2E/.../F2/manifest.json`), `config/uavsim_2uav_search_relay.yaml`, `src/uavx/flight/relay_plan.py` (`plan_search_with_relays`, `relay_summary`), `scripts/search_plan_check.py` |
| Commit / branch | Uncommitted |
| Static review | DONE (2026-11-22): the CHECK-phase relay logic moved into one shared function used by both the orchestrator and the G4 checker, so the check plans what is flown; with `relays: 0` it calls `sweep.plan()` unchanged. Also checked: rejection message text, empty-searcher path, endurance arithmetic (≈ 662 > 165 sim-s), frozen-relay leg timeout, JSON-safe connectivity |
| Test type | Mocked integration (SafeFake / HopFake) |
| Procedure | `~/uavx-env/bin/python -m pytest -q src/uavx/tests/test_phase2h_1b_relay_mission.py` |
| Expected | 7 passed. V1 relays at the station from `relay_plan` at its own layer; V0 flies all lanes of x[-250, -130] y[-100, 100]; both recover `CONFIRMED_LANDED_DISARMED` |
| Acceptance | All pass. The mission path sends no `land`, `arm`, `set_mode` or `goto_local`; commands go to own sysids only |
| Risk | **HIGH** (live search path) |
| Dependencies | DT-101 |
| Status | **NOT RUN** |
| Evidence | — |

### DT-105: G4 plan check unchanged for 2G configs after the refactor

| Field | Value |
|---|---|
| Feature | `scripts/search_plan_check.py` now plans through `plan_search_with_relays` |
| Procedure | `~/uavx-env/bin/python -m pytest -q src/uavx/tests/test_phase2g_2_revisit.py -k plan_check` |
| Expected | The 3 existing plan-check tests pass unchanged (1-UAV run-01 manifest: 4 lanes, PASS; geofence FAIL; legacy-path FAIL) |
| Risk | MEDIUM: G4 is a flight gate |
| Dependencies | None (part of DT-001) |
| Status | **NOT RUN** |

### DT-110 to DT-118: K15 battery rotation (step 2H-2), unit and mocked

**Common to all nine:**

| Field | Value |
|---|---|
| Files | `src/uavx/flight/rotation_plan.py` (new); `src/uavx/config.py` (`flight_backend.rotation`); `src/uavx/swarm_orchestrator.py` (CHECK-phase report only); tests `src/uavx/tests/test_phase2h_2_rotation.py` (28) |
| Branch | `dev/2h-relay` (committed with this step) |
| Static review | DONE: 7 defects fixed before the tests were written (`phase_reports/phase_2H/STEP_2H_2_BATTERY_ROTATION_REPORT.md` §4); every expected number hand-derived in the test docstrings and comments |
| Type | Unit (planner, supervisor) and mocked integration (orchestrator report) |
| Status | **NOT RUN** |
| Risk | MEDIUM, except DT-118, which is HIGH because it touches the mission path |

| ID | Verifies | Procedure (`pytest -q src/uavx/tests/test_phase2h_2_rotation.py -k …`) | Expected / acceptance |
|---|---|---|---|
| DT-110 | Settings validation and the conservative energy model | `bad_settings or recharge_must or energy_is` | Invalid settings refused; no instant recharge; telemetry used only when fresh and only if more conservative |
| DT-111 | Staggered launches, relief overlap, 3 sorties per slot | `one_relay_slot or relays_are_planned_first` | Launches at 0 / 748 / 1496 s; relief arrives 30 s before the incumbent leaves |
| DT-112 | Reserve enforcement: only completable sorties | `never_given_a_sortie or relief_without_enough_energy` | Tired or flat vehicles never assigned; energy needed ≤ available for every sortie |
| DT-113 | Infeasibility reported, not hidden | `cannot_hold_one_slot or optional_search_gap or unusable_vehicles` | Gap (1572, 1920) for 2 vehicles; verdict INFEASIBLE; optional slots shown but not failing |
| DT-114 | Relay handover continuity | `withdraws_only_after_the_relief` | No WITHDRAW until the relief is ON_STATION; then the relief becomes incumbent |
| DT-115 | Failed, unreachable or insufficient relief | `failed_relief or loses_its_link or no_relief_available` | Replacement launched; with none, HOLD_EXTENDED once, then a FORCED return and a GAP |
| DT-116 | Simultaneous withdrawal gate; forced returns never blocked | `gated_but_forced or simultaneous_planned or horizon_ends` | One planned withdrawal at a time; 2 forced returns at once allowed |
| DT-117 | Late targets and the horizon; search handover; recharge realism; assignment invariants | `late_window or search_progress or recharge or no_vehicle_ever_holds` | `late_window_covered` correct; progress handed over; recharge only after turnaround + recharge; no double assignment |
| DT-118 | Integration with step 2H-1b (report only, nothing actuated) | `mission_records or cannot_extend or cannot_loosen` | `search.rotation` present with status PLANNED_ONLY and verdict INFEASIBLE for 2 vehicles (relay takes both sorties); each vehicle takes off exactly once; bad rotation blocks refused |

**Dependencies:** DT-001 (full suite) and DT-102 (relay mission).

### DT-119: K15 actuation (mid-mission relief launches): NOT YET IMPLEMENTED

| Field | Value |
|---|---|
| Feature | Step 2H-3 (planned): `RotationSupervisor` actions executed through the existing command gate, launch gate, altitude layers, LandingScheduler and recovery |
| Required tests once written | Mocked first (a relief take-off while others fly; withdrawal after the relief is ON_STATION; a relief take-off refused); then a live 3-vehicle disarmed-to-armed rotation under its own flight authorisation |
| Status | **BLOCKED** (not implemented) |

### DT-120: full 30-minute mission coverage (live)

| Field | Value |
|---|---|
| Procedure | ≥ 1920 sim-s mission with rotation on the selected simulator; sites at random, last at 1800 s; seeds recorded |
| Acceptance | Rotation schedule followed; relay continuity (no reporting gap while a relay is planned); every vehicle lands with ≥ reserve; the late site detected or the coverage gap explained by the INFEASIBLE verdict |
| Dependencies | DT-119, DT-301 and DT-303, a worker, a flight authorisation; about 1–3 h of wall time per run at the measured RTF |
| Status | **BLOCKED** |

### DT-130 to DT-136: step 2H-4 mission campaign (late-POI coverage) and the 2026-11-22 clarifications

**Common to all seven:**

| Field | Value |
|---|---|
| Files | `src/uavx/mission_campaign.py` (new); `scripts/run_mission_campaign.py` (new); `src/uavx/perception/camera_pipeline.py` and `src/uavx/reporting/service.py` (`known_reported_marker_ids`); `src/uavx/swarm_orchestrator.py` (kwarg plus `autopilot_time_boot_end_s` in diagnostics); `src/uavx/competition.py` (`clarification_findings`); `config/campaign_default.yaml`, `config/uavsim_2uav_campaign.yaml`; tests `src/uavx/tests/test_phase2h_4_campaign.py` (21) |
| Branch | `dev/2h-relay` |
| Static review | DONE: 4 defects fixed before the tests (`phase_reports/phase_2H/STEP_2H_4_MISSION_CAMPAIGN_REPORT.md` §4); every scenario number hand-derived |
| Status | **NOT RUN** |

| ID | Verifies | Procedure | Expected / acceptance | Risk | Depends |
|---|---|---|---|---|---|
| DT-130 | Campaign settings, completion rule (all markers **and** sim ≥ 1800 s) | `pytest -q src/uavx/tests/test_phase2h_4_campaign.py -k "settings or defaults or before_spawning"` | Bad settings refused; all markers at 1500 s → one more wave, then COMPLETE | MEDIUM | DT-001 |
| DT-131 | Fleet exhaustion and realistic recharge | `-k "without_recharge or realistic_recharge or waits_for_recharge or without_a_sim_clock"` | 4 vehicles, no recharge → FLEET_EXHAUSTED with markers 8 and 9 missing; with 600 s recharge → v0, v1 fly again → COMPLETE; a wait resumes at 1700 s; no clock → exhaustion reported | MEDIUM | DT-130 |
| DT-132 | **Safety stops** | `-k "unconfirmed_recovery or missing_recovery or raises or operator_stop or max_waves or isolated"` | Any recovery other than CONFIRMED_LANDED_DISARMED → STOPPED_UNSAFE with no further wave; an isolated vehicle never flies again | **HIGH** | DT-130 |
| DT-133 | **No duplicate reports across waves** (real ArUco rendering) | `-k already_delivered` | Delivered marker 2 suppressed, new marker 5 detected once | **HIGH** | DT-001 |
| DT-134 | Summary adapter | `-k summary_adapter` | Only GCS_CONFIRMED and LATE count as delivered; latest clock used; missing data is conservative | MEDIUM | — |
| DT-135 | Orchestrator wiring (mocked) | `-k two_waves_through_the_real_orchestrator`: a two-wave campaign with `run_wave` building a real `SwarmOrchestrator` against SafeFake (pattern from `test_phase2h_1b_relay_mission.py`) | Wave 2 receives wave 1's delivered markers; each wave recovers; `autopilot_time_boot_end_s` present | HIGH | DT-102 |
| DT-136 | Clarification findings | `-k clarification_findings`: `clarification_findings(EvaluationParams(20, 50, 1200))` returns one finding; at 100 m none. Also `pytest -q src/uavx/tests/test_phase2e_targets_and_integration.py` still passes (the `apply_evaluation_params` contract is unchanged) | As stated | LOW | DT-001 |

### DT-137: live two-wave campaign (T1 then T2)

| Field | Value |
|---|---|
| Procedure | T1: disarmed check that a second orchestrator binds the same manifest vehicles after a first run's clean recovery, with no flight. T2 (authorised): `scripts/run_mission_campaign.py --config config/uavsim_2uav_campaign.yaml --campaign config/campaign_default.yaml --uavsim-manifest /tmp/uavsim/rescue/manifest.json --log-root logs/campaign_<RUN_ID>` with 4+ vehicles |
| Acceptance | Each wave recovers CONFIRMED_LANDED_DISARMED; wave k+1 gets wave k's delivered markers; zero `duplicate_target_reports` across waves; the campaign record matches the logs |
| Dependencies | DT-130 to DT-135, DT-301, a worker, a flight authorisation; Grokbot's adapter if run on Webots |
| Status | **BLOCKED** |

### DT-140 to DT-149: step 2H-5 persistent coverage across waves

**Common to all ten:**

| Field | Value |
|---|---|
| Files | `src/uavx/coverage_history.py` (new); `src/uavx/flight/search_sweep.py` (`lane_last_seen`); `src/uavx/flight/relay_plan.py` (pass-through); `src/uavx/swarm_orchestrator.py` (`coverage_history` kwarg, `observed_lanes`); `src/uavx/mission_campaign.py` (merge, unresolved, clock check, schema 2, `resume_campaign`); `scripts/run_mission_campaign.py` (`--resume`); tests `src/uavx/tests/test_phase2h_5_coverage.py` (21 functions) |
| Branch | `dev/2h-relay` |
| Static review | DONE, 4 findings fixed (`phase_reports/phase_2H/STEP_2H_5_PERSISTENT_COVERAGE_REPORT.md` §3) |
| Status | **NOT RUN** (or BLOCKED where stated) |

Procedure for all except DT-147: `pytest -q src/uavx/tests/test_phase2h_5_coverage.py -k <selector>`.

| ID | Verifies | Selector | Expected / acceptance | Risk | Depends |
|---|---|---|---|---|---|
| DT-140 | History unit: forward-only credit, stalest cell decides, unresolved flags, round-trip, **corrupt or stale state rejected** (7 cases) | `credit_only or unresolved_detection_makes or roundtrip or corrupt_or_stale` | As in the test docstrings | MEDIUM | DT-001 |
| DT-141 | Lane order: identical with no history; stalest first; **no starvation** (round robin over 8 one-lane waves) | `boustrophedon or never_observed_first or starves` | Exact waypoint lists | **HIGH** (search efficiency for late POIs) | DT-140 |
| DT-142 | Orchestrator: staleness order flown; corrupt history rejects the plan before movement; **no camera → nothing credited** | `staleness_order_from_history or corrupt_history or without_a_camera` | As named; recovery confirmed | **HIGH** | DT-001, DT-102 |
| DT-143 | Real frames: an imaged lane is credited with absolute times; **a blind lane is never credited** | `credited_with_absolute or flown_blind` | As named | **HIGH** | DT-001 |
| DT-144 | Campaign: second wave gets the first wave's observations (start-time credit); invalid observations rejected (5 kinds) | `receives_the_first or invalid_observations` | merged 1, rejected 5 | HIGH | DT-130 |
| DT-145 | **Simulated clock regression** → STOPPED_INCONSISTENT, nothing merged | `clock_regression` | As named | **HIGH** | DT-130 |
| DT-146 | **Unresolved detection** kept, not suppressed, flagged, cleared on delivery; continuation past 30 min until complete; **failure to reconnect** to a landed UAV stops launches | `unresolved_detection_is_kept or past_minute_30 or failure_to_reconnect` | As named | **HIGH** | DT-130 |
| DT-147 | **Live: reconnection to previously landed UAVs** in the same simulator session (MAVLink rebinding, EKF origin, camera bridge restart) | T1 disarmed: run two consecutive orchestrator CHECK/connect phases on the same manifest without arming; then T2 under DT-137 | Clean connect and preflight on the second run; no stale state | **HIGH** | A worker; Grokbot's adapter if on Webots |
| DT-148 | **Restart recovery:** resume restores state and wave numbering; refused for unsafe or corrupt records (7 cases plus unreadable) | `resume_restores or resume_is_refused or unreadable` | As named | **HIGH** | DT-144 |
| DT-149 | Sector starvation in a live multi-wave run | During DT-137: `campaign_record.json` coverage stats per wave | `cells_never_observed` falls to 0 when resources allow; the oldest-observation age stays bounded by about 2 waves | MEDIUM | DT-137 |

### DT-150 to DT-154: step 2H-6 connectivity monitor and relay recovery

> **Update 2026-11-24 (Phase 1.1):** DT-150 to DT-153 have been run offline and PASS as of commit `34f0560` (24 of 24 in `test_phase2h_6_connectivity.py`). That commit also changed the rule: only an unbroken suspension of `suspend_confirm_s` (15 s), telemetry loss or isolation counts as a relay failure. DT-154 (live) is still NOT RUN. The text below is the original entry.

**Common to all five:**

| Field | Value |
|---|---|
| Files | `src/uavx/connectivity_monitor.py` (new); `src/uavx/swarm_orchestrator.py` (monitor task, reassignment path); `src/uavx/config.py` (`flight_backend.connectivity`); tests `src/uavx/tests/test_phase2h_6_connectivity.py` (13 functions) |
| Branch | `dev/2h-relay` |
| Static review | DONE, 4 findings fixed (`phase_reports/phase_2H/STEP_2H_6_CONNECTIVITY_MONITOR_REPORT.md` §3) |
| Status | **NOT RUN** (or BLOCKED where stated) |

Procedure for DT-150 to DT-153: `pytest -q src/uavx/tests/test_phase2h_6_connectivity.py -k <selector>`.

| ID | Verifies | Selector / procedure | Expected / acceptance | Risk | Depends |
|---|---|---|---|---|---|
| DT-150 | Settings validation; the range is always the mission's 100 m; recovery off by default | `bad_connectivity or range_comes` | As named | LOW | DT-001 |
| DT-151 | Link states over multi-hop routes; **transient staleness is not a relay failure, confirmed loss is**; inactive and off-station relays; events only on change; disconnection time | `out_of_gcs_range or transient or inactive_relay or only_on_changes or disconnection_time` | As in the docstring geometry | **HIGH** | DT-150 |
| DT-152 | Recovery decisions: none unless configured; nearest fresh searcher, once per station; never the last searcher; a healthy relay never replaced | `no_recovery or nearest_fresh or last_searcher or healthy_relay` | As named | **HIGH** | DT-150 |
| DT-153 | Mocked mission: the monitor is recorded and changes nothing by default; **a failed relay is replaced by a searcher through the normal command path** (station at its own layer, SEARCH_PARTIAL, confirmed recovery, no land/arm/mode commands) | `recorded_and_changes_nothing or failed_relay_is_replaced` | As named. If the second test is flaky (monitor ticks after the strips finish), record it as a timing finding and do not loosen the assertions | **HIGH** | DT-102 |
| DT-154 | **Live:** relay loss and recovery on the simulator | T1: confirm `rx_age_s("position")` stays ≤ 5 s on every airborne vehicle during a disarmed-then-hover run (no reassignment). T2 (authorised, `relay_replacement: nearest_searcher`, 3 vehicles): withdraw the relay's guidance by the operator path and confirm a searcher takes the station; reports continue | No reassignment without a failure; one reassignment after it; recovery confirmed | **HIGH** | DT-153, DT-303, a worker, a flight authorisation |

### DT-103: script syntax and asset checksums (static, allowed now but recorded)

| Field | Value |
|---|---|
| Feature | `experiments/gimbal_collision_primitives/*.sh`, `reports/zen5_benchmark/scripts/*`, `reports/post_resize_benchmark/scripts/*` |
| Procedure | `bash -n <script>`; `sha256sum -c experiments/gimbal_collision_primitives/SHA256SUMS` |
| Expected | No syntax errors; checksums OK |
| Static review | `bash -n` already done for these scripts on 2026-11-22 (not a functional test) |
| Risk | LOW |
| Status | **NOT RUN** (the checksum verification; syntax already checked) |

---

## T1: disarmed live checks (GPU worker, `SIM_LOCK`, no arming)

### DT-201: re-run the disarmed rehearsal G1–G5 (`2G1_REHEARSAL_01`)

| Field | Value |
|---|---|
| Feature | 2G search runbook rev 2 steps G1–G5: lock, camera bridge and G3 frame check, G4 plan check, telemetry init, ≥ 120 s pre-arm RTF |
| Files | `phase_reports/phase_2G/RUNBOOK_2G_LIVE_SEARCH_1UAV.md`; partial evidence `phase_reports/phase_2F/evidence/live/2G1_REHEARSAL_01/` (uncommitted) |
| Commit / branch | Runbook `21ae30f`; partial run evidence uncommitted |
| Static review | Runbook reviewed in 2G-3 |
| Test type | Live, disarmed |
| Procedure | Runbook rev 2 §0–§3 then G1–G5 with `NV=1`; NEVER-ARMED cleanup |
| Expected | G3 verdict PASS (≥ 5 frames, 640×480, correct topic); G4 PASS; telemetry route PASS; RTF recorded |
| Acceptance | Every applicable gate PASS. **RTF ≥ 0.50 is the unchanged flight gate.** A10-class hardware measured about 0.74 for 1 UAV on the ground (`reports/post_resize_benchmark`) |
| Risk | MEDIUM |
| Dependencies | DT-001; a worker; **a new authorisation**: the earlier one named `pushpak-spot`, now deleted; the worker identity changed |
| Status | **BLOCKED** (worker reserved for Grokbot; authorisation references a deleted VM). Previous attempt stopped by the user at §0 |
| Evidence | — |

### DT-202: gimbal primitive-collision variant, static and disarmed validation (V2–V6)

| Field | Value |
|---|---|
| Feature | EXPERIMENTAL `gimbal_small_3d` variant (6 boxes replace 3 meshes) |
| Files | `experiments/gimbal_collision_primitives/` (uncommitted) |
| Static review | DONE: 100% vertex coverage, max overshoot ≤ 24.5 mm, worst-case ground clearance 14.9 mm (`static_geometry_check.json`); `bash -n` OK; an array/env name bug fixed in `run_ab.sh` |
| Test type | Live, disarmed, isolated clone (never the official checkout) |
| Procedure | `reports/GIMBAL_COLLISION_OPTIMIZATION_PLAN.md` §3 V2–V6, after `prepare_variant_checkout.sh` |
| Expected / acceptance | Identical names and topics; rest pose ±1 mm and ±0.1°; only leg–ground contacts; gimbal step response ±0.5°; camera rate and pixel statistics ±1% |
| Risk | LOW for the baseline (isolated) |
| Dependencies | A worker; T0 not required (assets only) |
| Status | **BLOCKED** (worker) |

### DT-203: gimbal A/B RTF benchmark (1, 2, 4, 10 UAVs)

| Field | Value |
|---|---|
| Procedure | `run_ab.sh GAB_PILOT "1 2 4 10" 1`, then `GAB_01 … 2` (plan §4) |
| Expected | **No improvement claimed.** The profile predicts < 1% |
| Acceptance | A difference is real only if > 2× the within-arm spread and of the same sign in every pair |
| Dependencies | DT-202 |
| Status | **BLOCKED** (worker) |

### DT-204: relay plan check on a live manifest (disarmed)

| Field | Value |
|---|---|
| Feature | 2H-1 relay planning against a live 2-UAV manifest; no movement |
| Procedure | On the worker after `uavsim up` with 2 UAVs: `~/uavx-env/bin/python scripts/search_plan_check.py --config config/uavsim_2uav_search_relay.yaml --manifest /tmp/uavsim/rescue/manifest.json` (tool written 2026-11-22; offline version covered by DT-102) |
| Expected | Relay = sysid 2 (pad nearest the GCS); station near (−277, 0) at its layer; no problems |
| Dependencies | DT-101, DT-102; a worker |
| Status | **NOT RUN** |

### DT-205: recover the Zen 5 2-UAV evidence

Not a test; a blocked evidence task.

| Field | Value |
|---|---|
| Procedure | Copy `~/gpu_worker/bench/zen5/runs/Z5_20261122/02_N2_r1` from the Zen 5 worker; analyse with `reports/zen5_benchmark/scripts/analyze.py` |
| Status | **BLOCKED** (worker reserved for Grokbot; it may have been rebuilt) |

---

## T2: armed flights (verbatim authorisation per run)

| ID | Flight | Procedure | Acceptance | Depends on | Status |
|---|---|---|---|---|---|
| DT-301 | First autonomous single-UAV search flight | 2G runbook rev 2 G6–G10; `FIRST_SEARCH_FLIGHT_ACCEPTANCE_CHECKLIST.md` items 1–8 | All 8 items | DT-001, DT-201 PASS (RTF ≥ 0.50) | **BLOCKED** |
| DT-302 | First live 2-UAV short hop (2F-1c) | `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | As in the runbook. Ground RTF for 2 UAVs was 0.49 on the A10, so the unchanged 0.50 gate is still expected to block (decision needed) | DT-001, DT-201 | **BLOCKED** |
| DT-303 | 2-UAV search with one relay | `config/uavsim_2uav_search_relay.yaml` on the 2G runbook pattern (a runbook delta is still to be written) | Relay ON_STATION; searcher SEARCH_COMPLETE; reports from inside relay coverage within 10 s; both recovered | DT-101, DT-102, DT-204, DT-302 | **BLOCKED** (runbook delta not written) |

---

## T3: performance experiments (isolated)

**E1–E11** in `reports/rtf-root-cause-analysis/FUTURE_PROFILING_EXPERIMENTS.md` are tracked there:
- E1 off-CPU split;
- E2 contact count;
- E3 broadphase attribution;
- E4 allocator;
- E5 camera loss point;
- E6 pinning;
- E7 / E9 hardware;
- E10 10-UAV;
- E8 / E11 physics changes.

All **NOT RUN / BLOCKED** (worker). They do not gate T0–T2.

---

## §5. Carried over from `TEST_AND_EVIDENCE_REGISTER.md`

| Register ID | State there | Disposition here |
|---|---|---|
| L-2E-S3b | NOT COMPLETE (stopped during return; unscored) | Superseded by DT-301 for detection while flying. Scoring S3b from the existing logs (`phase_2E/evidence/tools/score_s3.py`) is offline: queue as **DT-104 (NOT RUN, T0, LOW)** |
| L-2E-S3c | NOT RUN (landing on the final 2E code) | Superseded by the 2F/2G recovery path; covered by DT-301 item 8 |
| L-2F-1c | NOT RUN | = DT-302 |
| §3 "never run" categories | — | Multi-UAV flight → DT-302 / DT-303; search flight → DT-301; two camera streams → DT-303; real GCS link, comms-failure and UAV-failure injection, 10 m/s, a 30-minute mission → **not yet planned**, pending development of K8 / K9 / K15 features |

### DT-104: score run S3b from existing logs (offline)

| Field | Value |
|---|---|
| Procedure | `~/uavx-env/bin/python phase_reports/phase_2E/evidence/tools/score_s3.py phase_reports/phase_2E/evidence/live/S3b` (check its argument format first) |
| Expected | A score file `08_score.txt` for S3b |
| Risk | LOW |
| Status | **NOT RUN** |
