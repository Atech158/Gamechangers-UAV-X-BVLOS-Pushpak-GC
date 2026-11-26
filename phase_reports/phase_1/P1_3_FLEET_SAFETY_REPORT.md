# P1.3 fleet safety — offline pass, runtime pending

The accepted 7–10 vehicle horizontal plan now uses the existing shared-altitude plan and serial launch waves in plan order. It enables the configured minimum-separation check, checks the launched fleet on every supervised launch tick, and requires fresh, finite telemetry and the preceding climbs at their assigned altitude before the next wave. A delay of at least the planner's `step_s` is applied between waves; the planner does not currently expose a separate start-delay field. The same gate checks the final wave. A climb that fails or is not confirmed within `climb_timeout_wall_s` stops progression and enters the existing supervised recovery; stale telemetry and separation events are recorded in the safety timeline. Recovery uses reverse plan order, subject to the existing battery-priority and safety checks. The short-hop legs may run concurrently after all climbs: the planner accepts only complete, disjoint tracks, including the configured position-error margin, so arbitrary progress and stalls remain geometrically separated.

The ordinary layered constructor and at-most-six path remain unchanged. The normal 6 m synthetic pad spacing is rejected for the usual R_SAFE; accepting a larger fleet requires actually separated tracks. The tests use a modified synthetic ten-vehicle manifest with 27 m spacing, not a deployable or verified runtime manifest. Larger R_SAFE rejects that geometry. No simulator or aircraft was operated.

Focused offline command (82 passed):

```sh
timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_3_horizontal_executor.py src/uavx/tests/test_shared_altitude_plan.py src/uavx/tests/test_fleet_transition_plan.py src/uavx/tests/test_phase1_3_fleet.py src/uavx/tests/test_phase2f_1b_fleet_safety.py
```

The fake-backed tests cover ten launches and shared altitude, measured airborne pair distances on recorded ticks, ordered recovery and disarming, stalled climb, stale telemetry, and R_SAFE rejection. Existing layered fleet tests also pass. The expanded run below was interrupted after 156 tests had reported progress and stopped producing output in this socket-restricted sandbox; there is no final result for it. Re-run outside the sandbox:

```sh
timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_3_horizontal_executor.py src/uavx/tests/test_shared_altitude_plan.py src/uavx/tests/test_fleet_transition_plan.py src/uavx/tests/test_phase1_3_fleet.py src/uavx/tests/test_phase2f_multi_uav.py src/uavx/tests/test_phase2f_1b_fleet_safety.py src/uavx/tests/test_phase2f_1b2_short_hop.py src/uavx/tests/test_phase2f_1c0_safety.py
```

Evidence: [test log](evidence/P1.3_targeted_tests.txt). Live telemetry, vehicle dynamics, actual ten-vehicle geometry and runtime acceptance remain unverified. Runtime prerequisites include P1.2 live acceptance, RC1 provenance, W-DISARM-01 and W-E-D1-01. The referenced AGENT_CONSTITUTION.md was absent from the supplied package; official written separation provenance remains unresolved.

## Claude review and merge — OFFLINE COMPLETE, RUNTIME PENDING (commit f35508f2501530d66fa76426820ca59d100309d0, dev/2h-relay)

Codex's dev/codex-p1x (28747cc) was reviewed and fast-forward merged into dev/2h-relay. No failsafe, geofence or separation gate is weakened: the >6 path forces enforce_min_separation on, R_SAFE is always safety.min_separation_m (the evaluation-params path), the 1-6 UAV layered path is unchanged, and there are no ground-truth reads. config/fleet_10uav.yaml is an offline planner fixture only (its 20 m is fixture data, not used by production code). The previous evidence/P1.3_RESULT.json was **schema-invalid** (verdict/evidence_grade values not in the schema); it is replaced by a valid one (verdict PARTIAL, status label OFFLINE_PASS_RUNTIME_PENDING).

7-10 vehicles may now fly either short_hop or a search_sweep with search.fleet_frame_routes (P1.4); anything else is still refused. Targeted set: **781 passed, 1 skipped, 0 failed** (timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider <29 files listed in the log header>; log [evidence/P1.3-P1.6_targeted_tests_claude.txt](evidence/P1.3-P1.6_targeted_tests_claude.txt)). Acceptance (ten identities and >= R_SAFE separation in telemetry through transitions) needs a live run: NOT_RUN.
