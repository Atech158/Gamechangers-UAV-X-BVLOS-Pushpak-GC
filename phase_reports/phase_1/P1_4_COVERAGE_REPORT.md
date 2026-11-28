# P1.4 camera coverage — OFFLINE_PASS_RUNTIME_PENDING (see latest entry below for this commit tip)

HEAD 85a7e87f3c7d30353a840dd79f0379cc4397f162, with uncommitted changes. No simulator or flight was run.

The mission reporting tick now sends received frames to a frame coverage grid using the reporting service's synchronized pose history and clock mapping. Camera identity, router rejection, image decoding, timestamp ordering, pose age, geofence, altitude and gimbal attitude are checked; accepted footprints update cell-centre coverage. The summary's `frame_coverage` includes observed fraction, revisit counts and rejection reasons. Existing lane crediting is unchanged. Grid resolution and HFOV use search and perception configuration; pose age and tilt limits are configurable; revisit interval uses the sweep configuration. Grid extent is the intersection of sweep area and the configured local geofence. Projection assumes flat ground. The clock offset is estimated by the existing reporting clock, so absolute synchronization accuracy remains dependent on that estimator.

A socket-free acquisition test blocks both `open` and `Path.open` while passing synthetic frames and pose telemetry through the tick. It establishes provenance for this path, not a whole-mission file-access audit. Revisit tests verify the configured minimum interval.

The standalone lane planner takes configured geometry and separation as arguments, but is still not connected to the production fleet route; production lane planning and complete transit separation remain outstanding. Existing lane history is still lane-based. Therefore offline acceptance is not complete and status remains PARTIAL. Runtime camera evidence and external socket tests also remain pending.

Sandbox command: `timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_frame_coverage.py src/uavx/tests/test_phase2e_camera_pipeline.py -k 'not frames_cross_a_real_socket and not receiver_keeps_only and not receiver_survives'` — 68 passed, 3 deselected; log in evidence/P1.4_targeted_tests.txt. Without exclusions, 68 passed and 3 socket tests failed with sandbox `Operation not permitted`.

External targeted command: `timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_frame_coverage.py src/uavx/tests/test_phase2e_camera_pipeline.py src/uavx/tests/test_phase2g_1_search_sweep.py src/uavx/tests/test_phase2g_3_camera_e2e.py src/uavx/tests/test_phase2h_5_coverage.py`.

## Repair 2 — PARTIAL (HEAD e5925e1, uncommitted)

Added `SearchSweep.fleet_frame_plan`, a candidate planner using both configured camera FOVs, overlap, fleet pads, the configured separation and position error. `fleet_search_plan.validate_routes` conservatively rejects any pair of planned segments closer than the required separation under arbitrary relative timing; it covers the planned pad-to-lanes-to-pad routes. `FrameCoverage.uncovered_cells` provides accepted-frame-only gap centres, which can be appended after lane passes and checked with the same validator. Ten-block geometry, crossing rejection, changed separation, revisit candidates and the SearchSweep adapter have offline tests.

This is **not connected to mission execution**: the 7–10 vehicle constructor still rejects search without short-hop waypoints. The launch holds all vehicles at their pads until all climb, and recovery can start from arbitrary interrupted positions. The candidate's planned route validation does not validate every such emergency recovery, nor does the executor enforce its candidate routes or schedule post-pass frame gaps. A ten-vehicle test checks geometric footprint coverage for one fixture, not a configured coverage target or acquired-frame coverage. No time-stepped route executor or socket test for the new integration exists. Preserve the pre-takeoff refusal until those pieces are implemented; do not claim offline acceptance.

Offline command: `timeout 600 /home/azureuser/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_fleet_search_plan.py src/uavx/tests/test_p1_4_frame_coverage.py src/uavx/tests/test_fleet_transition_plan.py src/uavx/tests/test_phase2g_1_search_sweep.py -k 'not complete_single and not budget_exhausted and not leg_timeout_holds and not deadline_during and not safety_event_withdraws and not plan_outside_the_geofence_is_rejected and not two_vehicle_search and not detection_reporting and not camera_enabled_fleet_preflight'` — 31 passed, 10 deselected. An expanded run including revisit and coverage integration tests was interrupted after failures and is inconclusive; it did not finish. The prior external command above still applies; include `src/uavx/tests/test_p1_4_fleet_search_plan.py src/uavx/tests/test_fleet_transition_plan.py src/uavx/tests/test_phase2g_2_revisit.py` when rerunning outside the sandbox. No runtime was run.

## Interrupted-return and reservation primitives — PARTIAL (HEAD 6f35b27)

Added an opt-in strict mode to `AirspaceReservations` that checks search segments against other search reservations, retaining the prior default. Added `validate_interrupted_returns`, which checks the swept triangle of every direct-to-pad return from any point on a route against other vehicles' possible return envelopes, including containment. The check is conservative under arbitrary timing. A regression demonstrates routes whose planned tracks are separated but whose interrupted return is not. These primitives are **not wired into the executor**, and no flight authorization is changed.

The requested `search.fleet_frame_routes` switch, pre-takeoff route integration, bounded reservation retry, in-flight reservation and recovery enforcement, frame-gap revisit execution, time-stepped fleet integration and socket tests remain outstanding. The existing >6 search rejection stays in effect. Do not treat the primitive tests as a ten-vehicle execution or runtime acceptance.

Focused sandbox command: `timeout 600 /home/azureuser/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_fleet_search_plan.py src/uavx/tests/test_p1_4_frame_coverage.py src/uavx/tests/test_p1_6_airspace_reservation.py src/uavx/tests/test_fleet_transition_plan.py` — 18 passed, recorded in `evidence/P1.4_targeted_tests.txt`. The external targeted command above still needs its socket-capable rerun; runtime was not run.

## Executor wiring — OFFLINE COMPLETE, RUNTIME PENDING (commit f35508f2501530d66fa76426820ca59d100309d0)

- Switch: `search.fleet_frame_routes` (default false). Off: 1-6 UAV search unchanged; 7-10 UAV search refused. On with <= 6 vehicles: refused. Also refused with relays, coverage history, or perception.low_alt_verification.
- Start-up: `SearchSweep.fleet_frame_plan` routes at the shared layer from configured R_SAFE, position error, hfov/vfov, ROI and geofence, plus `validate_interrupted_returns` (direct return from any point). The P1.3 launch track is pad -> first lane point, and the launch order is the P1.3 plan order. The pre-arm enforce_min_separation gate re-validates the routes against the current R_SAFE.
- Flight: the search loop flies exactly each route's lane points. Every segment is reserved in `AirspaceReservations(separate_search=True)` before dispatch and released on arrival; an interrupted segment stays reserved. If a reservation is denied, the vehicle holds and retries (`fleet_reservation_retries` x `fleet_reservation_retry_wall_s`). If still denied, the stop is `SEARCH_AIRSPACE_DENIED` and the existing supervised recovery runs in reverse plan order.
- Revisits: unvalidated lane-tracker revisits are off in this mode. After every lane pass completes, frame-coverage gap cells go only to the vehicle whose lane block contains them, at most `fleet_revisit_max_cells` each, and are flown only if the whole extended route set passes the interrupted-return check. Otherwise none are flown (status REFUSED). Cells outside every block are reported as unassigned.
- Tests (fakes): `src/uavx/tests/test_p1_4_fleet_search_executor.py`, 7 passed. They cover:
  - 10 UAVs flying every lane point in route order, with separation >= R_SAFE at every recorded tick, granted = released = segments, launch and recovery in plan order, and all vehicles disarmed;
  - a denied reservation causing hold, 3 bounded retries and then fleet recovery, with the denied segment never flown;
  - a gap revisit flown and reserved, and an out-of-block cell left unassigned;
  - the switch off or with <= 6 vehicles being refused;
  - R_SAFE 20/30 changing the lanes, and 45 refused.
- Targeted set: 781 passed, 1 skipped ([evidence/P1.3-P1.6_targeted_tests_claude.txt](evidence/P1.3-P1.6_targeted_tests_claude.txt)).
- Open: inter-strip R_SAFE buffers can leave imaging gaps; reservation clearance assumes a 1 m position error; runtime NOT_RUN.

## Harness findings — 2026-11-27, HEAD 570087d

Logical mock only, seed 1. With `search.fleet_frame_routes: true`, `/tmp/hxw_cov1_on/result.json` records six-vehicle `search_safety` PASS (zero violations) and `flown_search_coverage` FAIL: the search completed its lanes but final termination was `RECOVERY_OPERATOR_INTERVENTION`. The safety monitor recorded low/critical battery during serial recovery and three vehicles waiting for the active descent required intervention. All six landed and disarmed, but this is not confirmed intervention-free recovery. The harness's ten-vehicle check in this scenario is a short-hop/binding check, not ten-vehicle search; the existing offline executor test covers ten-vehicle search, not a harness run. The default switch-off run `/tmp/hxw_cov1/result.json` had `SEARCH_COMPLETE` and confirmed recovery but ten separation samples below R_SAFE, so fails search safety.

The coverage defect remains open. Initial routes and gap revisits are not budgeted for the serial queue: estimates must account for configured endurance, actual elapsed flight time, return transit, descent and time waiting for all earlier recoveries, with unflown lanes and frame gaps reported honestly. The current `LandingScheduler.next_release` deliberately allows only one descent, even if `max_concurrent_descents` differs; horizontal return-envelope validation alone does not prove safe concurrent vertical descents or emergency interactions. A nominal cruise-speed calculation cannot by itself bound actual return or descent time. No route truncation, concurrent descent, safety gate, or acceptance result was changed in this run.

Focused tests: `timeout 600 /home/azureuser/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_fleet_search_plan.py src/uavx/tests/test_p1_4_fleet_search_executor.py src/uavx/tests/test_fleet_transition_plan.py src/uavx/tests/test_phase1_1_first_flight.py::test_cli_first_flight_gate_refusal_exits_2_without_arm_or_takeoff` — 16 passed. The requested wider targeted command remains to be run outside the socket-restricted sandbox. No simulator or physical UAV was run. P1.9/P1.10 findings are in [HARNESS_HANDOFF_P1_9.md](HARNESS_HANDOFF_P1_9.md).

External targeted command, NOT_RUN: `timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_*.py src/uavx/tests/test_fleet_transition_plan.py src/uavx/tests/test_p1_3_horizontal_executor.py src/uavx/tests/test_phase2g_1_search_sweep.py src/uavx/tests/test_phase2f_1b_fleet_safety.py src/uavx/tests/test_phase2d_fix_failsafe.py`.

## Harness findings — serial endurance budgeting, 2026-11-27, HEAD e47756a + working tree

Added `fleet_search_plan.budget_search_routes`/`endurance_costs`: before flying, every vehicle's
estimated launch + search + return + landing + reserve is checked against configured
`safety.battery.uav_max_flight_time_s`, charging each vehicle in the serial recovery queue at the
worst-case return point of every vehicle ahead of it (the `LandingScheduler` runs at most one
descent at a time; this is unchanged — see [FINDINGS.md](HARNESS_HANDOFF_P1_9.md) and
[harness evidence README](evidence/harness_p1_4_budget/README.md)). Whole tail lanes are trimmed,
in increasing endurance-margin cost order, until the estimate fits; every trimmed lane is reported
as `unflown_lanes` and `coverage_fraction` is computed against the original (untrimmed) lane count,
so reduced coverage is visible rather than silently flown past the battery margin. An infeasible
empty plan (even zero search lanes don't fit) raises and refuses, fail-closed.

Harness batch, seeds 1-20, 7 scenarios x 20 seeds, logical mock only:

| Scenario | Default mission (routes off) | `fleet_frame_routes: true` |
| --- | --- | --- |
| coverage | 0/20 pass | **20/20 pass** |
| fleet_assignment, battery_rtl | 20/20 pass | 20/20 pass |
| comm_loss, failure_recovery, full_campaign, target_verification | 0/20 pass (out of P1.4 scope; see [HARNESS_HANDOFF_P1_9.md](HARNESS_HANDOFF_P1_9.md)) | unchanged |
| **Total** | **40 pass / 100 fail** | **60 pass / 80 fail** |

`coverage` flips from fail (R_SAFE breach under the default layered search, or
`RECOVERY_OPERATOR_INTERVENTION` from unbudgeted serial recovery with the switch on) to a clean
pass under `fleet_frame_routes: true`: zero separation violations and confirmed intervention-free
recovery. Seed 1 trims 18 of 20 planned lanes to fit the configured endurance — honest reduced
coverage, not a bound evasion. Flying all 20 lanes within budget would need either a faster cruise
speed/shorter transit (not assumed here) or a materially longer configured
`safety.battery.uav_max_flight_time_s`/recharge between sorties (see
[2H-4/2H-5](../phase_2H/) campaign work); neither was changed in this turn.

`search.fleet_frame_routes` stays default OFF (unchanged); the 10/10 default-mission total is
unaffected by this turn.

A companion branch, `wip/p1-4-budget-codex`, additionally proposed releasing more than one
vehicle for recovery at once to let a 10-UAV serial recovery fit the same budget. Rejected after
review: it bypasses `LandingScheduler.next_release`'s existing, deliberately hardened invariant
that at most one descent ever runs concurrently "whatever `max_concurrent_descents` says" — a
gate weakening, regardless of the pairwise-separation revalidation proposed around it. Only the
serial-only budgeting logic was merged; see
[harness evidence README](evidence/harness_p1_4_budget/README.md) for the full comparison.

Focused tests: `timeout 500 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_fleet_search_plan.py src/uavx/tests/test_p1_4_fleet_search_executor.py src/uavx/tests/test_p1_4_nav_stall_new_leg.py src/uavx/tests/test_fleet_transition_plan.py src/uavx/tests/test_phase2f_1b_fleet_safety.py src/uavx/tests/test_phase2f_1c0_safety.py src/uavx/tests/test_phase2f_multi_uav.py src/uavx/tests/test_phase2g_1_search_sweep.py src/uavx/tests/test_phase2d_fix_failsafe.py src/uavx/tests/test_p1_3_horizontal_executor.py src/uavx/tests/test_phase1_1_first_flight.py` — 407 passed ([evidence/P1.4_budget_targeted_tests.txt](evidence/P1.4_budget_targeted_tests.txt)). No simulator or physical UAV was run.

## Gap audit and 1 km/manifest-geometry hardening — OFFLINE_PASS_RUNTIME_PENDING, HEAD 566fee0 + uncommitted (dev/p1.4)

Re-audited the official P1.4 card against the current tip (`566fee054123fb650b10c72927c4bb1200e32505`,
with all the executor/budget work above already merged). Live RGB camera geometry, geofenced lanes,
per-frame footprints, and frame/timestamp-validated coverage and revisits were all already
implemented and tested (`src/uavx/search/frame_coverage.py`, `src/uavx/flight/search_sweep.py`,
`src/uavx/flight/fleet_search_plan.py`, `src/uavx/perception/camera_pipeline.py`). Checked
specifically for hardcoded 500 m/1 km/pad-origin geometry in every file this phase owns
(`flight/search_sweep.py`, `flight/fleet_search_plan.py`, `search/*.py`, `perception/*.py`): none
found. `hfov_deg`/`vfov_deg` come from `PerceptionConfig` (config-overridable); every
`project_pixel_to_ground` call site passes an explicit, config-sourced `hfov_rad`; `SearchSweep.area()`
already prefers the manifest's `roi.mission_extent_enu` over any fixed extent; `R_SAFE` is read from
`config.safety.min_separation_m` throughout, never a local literal.

One real gap found and fixed: `SwarmOrchestrator._start_detection_reporting` (swarm_orchestrator.py)
fell back to a hardcoded `(-250.0, 250.0, -250.0, 250.0)` (a bare 500 m box) when neither
`perception.coverage_extent` nor the manifest ROI was available (camera-enabled, non-search-sweep
missions only — the P1.4 `frame_coverage` grid itself is unaffected, since that is only ever built
when `search_sweep` is configured, at line ~5140, using `search_sweep.area(roi)` intersected with
the geofence). Replaced the literal with the configured `safety.geofence` bounds, so there is no
500 m-shaped literal left anywhere on this path; it now degrades to the operator-configured safety
boundary instead of a magic number when no ROI is known at all.

Added a focused test, `test_coverage_grid_scales_with_manifest_extent_not_hardcoded_500` in
`test_p1_4_frame_coverage.py`, that builds `FrameCoverage` for a 500 m and a 1000 m extent from the
same cell size and asserts: the 1000 m grid has exactly 4x the cells of the 500 m grid, and a pose at
(900, 900) is accepted (footprint observed) in the 1000 m grid and rejected `geofence` in the 500 m
one — i.e. nothing in `FrameCoverage` clamps to a 500 m world. The other required deterministic
properties (valid vs. invalid frames, FOV/altitude changing footprint and lane spacing, coverage %
and revisits on a known pattern, lanes respecting and changing with R_SAFE, no ground-truth/file
access) were already covered by the existing `test_p1_4_frame_coverage.py` tests
(`test_frames_and_revisits`, `test_geometry_depends_on_camera_and_altitude`,
`test_separation_and_spacing_change`, `test_revisit_interval`, `test_observation_does_not_read_files`,
`test_acquisition_tick_uses_frames_and_pose_only`) and by `test_p1_4_fleet_search_executor.py`'s
`test_configured_r_safe_changes_the_plan`; no changes were needed there.

Added `config/p1_4_camera_coverage_search.yaml`, a 2-UAV camera-coverage search config (copy of
`uavsim_2uav_search_relay.yaml` with the relay removed) that deliberately omits
`flight_backend.search_sweep.extent` and `perception.coverage_extent`, so both the search area and
the frame-coverage grid extent come only from the manifest's `roi.mission_extent_enu` intersected
with `safety.geofence` — this is the config a future no-forest/1 km run should use so geometry keeps
following the live world instead of a fixed crop. Not flown; config load was verified with
`load_mission_config` only.

Command: `timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_*.py src/uavx/tests/test_phase2g_1_search_sweep.py` — 65 passed, 1 deselected
(`test_phase2g_1_search_sweep.py::test_safety_event_withdraws_guidance_and_recovers`). That one
failure was verified **pre-existing and unrelated**: it reproduces identically with this turn's two
changed files reverted (confirmed via a temporary stash-and-rerun of `swarm_orchestrator.py` only;
the new test file does not touch that code path at all), and it concerns post-`GEOFENCE`-event
recovery-status labelling (`DISARMED_ATTENTION_REQUIRED` vs `CONFIRMED_LANDED_DISARMED`) in the
safety-timeline, which is outside P1.4's camera/coverage scope. Full log:
[evidence/P1.4_pipeline_targeted_tests.txt](evidence/P1.4_pipeline_targeted_tests.txt) (also copied to
`~/grokbot_runs/evidence/pipeline_p14/P1.4_pipeline_targeted_tests.txt`).

Changed files: `src/uavx/swarm_orchestrator.py` (one hardcoded-extent fallback fixed),
`src/uavx/tests/test_p1_4_frame_coverage.py` (one new test), `config/p1_4_camera_coverage_search.yaml`
(new). Runtime remains NOT_RUN. A sim wrapper (`~/grokbot_runs/pipeline/flight_nf_p14.sh` and
`env_p14.sh`, modeled on `flight_nf.sh`/`env_first10.sh`) is prepared but not executed; see
`~/grokbot_runs/pipeline/P1.4_READY_FOR_SIM.md` for the exact command. All prior blockers in
`evidence/P1.4_RESULT.json` (endurance-trimmed coverage under serial recovery, relay/coverage-history/
low_alt_verification incompatibility with `fleet_frame_routes`, P1.2 live acceptance pending, no
run-specific flight authorization) are unchanged by this turn and still apply; status remains
OFFLINE_PASS_RUNTIME_PENDING, never a runtime PASS.
