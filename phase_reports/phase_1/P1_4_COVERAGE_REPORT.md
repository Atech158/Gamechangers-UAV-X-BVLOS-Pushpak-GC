# P1.4 camera coverage — PARTIAL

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
