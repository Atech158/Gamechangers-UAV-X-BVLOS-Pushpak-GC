# Chunk 1 handoff — BLOCKED

PROVISIONAL — pending organizer written confirmation. The staged profile is not authorized to fly. Existing staged preflight deliberately continues to reject it.

## Completed

- The original focused WIP suite passes (42 tests); the two previously reported failures did not reproduce in this checkout.
- Added a pure draft serial decision engine and stopping-distance formula in `src/uavx/flight/staged_departure.py`, with tests for serial arrival, freshness, health, margin and abort latching. This engine is not connected to flight commands and must not be treated as flight-ready.
- Added nullable measured stopping-budget settings and a placeholder evidence path to the ten-vehicle profile. Staged preflight reports a missing file or incomplete settings and still rejects the unimplemented executor and monitored recovery.
- The existing geometry and live guard remain in place; no reduction to the separation floor was made.

## Focused verification

`timeout 300 pytest -q src/uavx/tests/test_staged_departure.py src/uavx/tests/test_staged_geometry.py src/uavx/tests/test_staged_live_guard.py src/uavx/tests/test_oa04_flight_integrity.py` — 50 passed. The geometry tests use the requested real ten-vehicle manifest, which was present.

## Required before completion

- Implement and test a supervised flight-command integration. `ArduPilotAsyncBackend.takeoff()` combines arm and takeoff inside one backend operation, so a decision after confirmed arming cannot currently gate the subsequent takeoff. Establish an appropriate existing-backend command boundary without bypassing strict pre-arm, command ownership, or failsafes.
- Wire fresh, positively confirmed EKF and GPS health and all position/velocity ages into the decisions; connect hold to the existing command path and supervise the full exit and subsequent recovery. The current live guard is not the requested stopping-budget guard. A constant-velocity forecast alone does not bound arbitrary acceleration of other aircraft.
- Establish a measurement file schema and verify that configured values match trustworthy measured evidence; file existence alone does not establish provenance. Populate conservative measured values and validate full-trajectory and physical-obstacle clearance with the stopping margin. Existing approximately 23.74 m geometry has not been shown to meet the added margin; redesign within the geofence if necessary.
- Complete the real-manifest ten-departure integration tests, missing-measurement preflight test, and explicit unchanged <=6 regression tests. Recheck every arm, takeoff, and movement dispatch against a current snapshot, including command failures and the period while a combined takeoff call is in progress.
- Review the draft sequencer's state and command acknowledgement semantics before connecting it; in particular, no physical obstacle or acceleration bound is established by the draft alone. Do not remove the staged preflight block until the executor and guarded recovery are complete.
