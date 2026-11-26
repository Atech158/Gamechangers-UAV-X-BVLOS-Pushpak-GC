# P1.3 fleet safety — PARTIAL

Source: 7a16783c1bb7933028f3112b0dc5a5a2d62fdad4, dev/codex-p1x. No simulator, sockets or aircraft were used. P1.2 remains offline complete and runtime pending.

## Findings

The binding limit is ten and existing binding checks reject duplicate sysids and ports. The existing executor requires a separate altitude layer per vehicle and rejects ten layers within the 40 m ceiling. This refusal is unchanged. The existing manifest convention uses 6 m pad spacing; that geometry cannot automatically satisfy the horizontal safety margin.

A deterministic offline planner now builds serial launches, waypoint holds, reverse-order returns and serial landings. It requires complete disjoint ground tracks separated by configured R_SAFE plus two position errors, a conservative condition that covers every point between samples and a stalled vehicle. It validates stepped positions, ceiling, identities, ports and missing pads. The example configuration is a synthetic planner fixture with 30 m track spacing, not an official UAVSim manifest. A stricter R_SAFE rejects it. A pre-flight feasibility gate for more than six selected vehicles uses the configured mission safety separation and the short-hop geometry; the existing altitude executor remains the final independent gate.

The fault rehearsal models a mid-climb or transit failure by freezing the state, aborting the schedule and withholding further launches. It does not command or test a live emergency response. The planner is not connected to an executor capable of flying the horizontal schedule. Therefore ten-vehicle offline execution is not established and the result remains PARTIAL. The synthetic fixture is not a deployable mission configuration. Live telemetry and acceptance are NOT_RUN.

Runtime requires P1.2 live acceptance, RC1 provenance, W-DISARM-01, W-E-D1-01, and a run-specific authorization and pinned configuration. The referenced AGENT_CONSTITUTION.md was absent from the supplied package; official written separation provenance remains unresolved.

## Verification

The requested expanded [targeted test run](evidence/P1.3_targeted_tests.txt) was interrupted after one failure and prolonged lack of output; it produced no traceback or final count. The previously reported 147 passes were from a smaller test selection and do not establish the current run as passing. No full suite was run. Tests exercise nominal stepped positions, takeoff and landing, separation parameter changes, duplicates, and fault aborts. They do not exercise actual flight commands or a telemetry-driven backend.

SHA-256 of changed source and fixture files:

- src/uavx/flight/fleet_transition_plan.py: 01419f51ab4dc178218fa816ba6f22a2ff8d1a60efbe790e2193565d389c824c
- src/uavx/swarm_orchestrator.py: e00cf888664fa8a210c823d095894a4dd7f2cb2e6ac3927ad366d63c5f6e69ff
- src/uavx/tests/test_fleet_transition_plan.py: 10540f022f633db39234dddd51b04ec37a66aad71f8933fbc10d0b9f7f561aa5
- config/fleet_10uav.yaml: 4381ce789b8eb692b77eb5bfa8c45f1e2e788aa412cf25c3695297cce6937bea

## Repair turn 2 assessment

No executor changes were made. The plan provides stepped states, but no start-time schedule; the existing launch preflight validates distinct altitude layers, while the landing scheduler orders recovery by layer and sysid. Connecting a shared altitude safely requires integrating live position freshness and error margins, bounded progress, and ordered recovery into those gates. The requested ten-vehicle fake-backend execution and fault-recovery tests have not been implemented.

## Executor work update

Added an explicit shared-altitude plan with ceiling, minimum altitude and override validation, and preserved locking and pre-takeoff removal. It is not connected to flight execution: the greater-than-six refusal remains in place. The executor still needs telemetry-gated serial launch, bounded stall detection, enforced separation, plan-ordered recovery and the requested ten-vehicle fake-backend scenarios. The planner has no explicit start-delay field, and its serial transit model differs from the current launch loop, which holds all aircraft at their pads until all climbs finish.

Offline command: `timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_shared_altitude_plan.py src/uavx/tests/test_fleet_transition_plan.py src/uavx/tests/test_phase2f_1b_fleet_safety.py` — 72 passed.

Requested socket-dependent regression command (not run): `timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_phase2f_1b2_short_hop.py src/uavx/tests/test_phase2f_1c0_safety.py src/uavx/tests/test_phase2f_multi_uav.py src/uavx/tests/test_shared_altitude_plan.py src/uavx/tests/test_fleet_transition_plan.py`. The requested new executor tests have not been written.
