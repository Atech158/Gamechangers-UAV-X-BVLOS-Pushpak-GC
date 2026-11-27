# Chunk 1b handoff — DONE

PROVISIONAL — pending organizer written confirmation. This completes the departure integration only. The staged profile remains refused by `STAGED_RECOVERY_NOT_IMPLEMENTED` and `STAGED_BUDGET_NOT_IMPLEMENTED`; no flight is authorized by this chunk.

## Implementation

- The opt-in staged path runs a sysid-ordered sequencer through the existing combined arm/takeoff dispatch, an exit waypoint, and the holding point. A fresh full-trajectory gate runs immediately before combined takeoff dispatch. The next vehicle is not released until the preceding vehicle is confirmed holding.
- The live guard uses the configured measured stopping budget and the full organizer separation floor, inflates stationary holder positions, and checks holder speed and drift. Fresh predicted breaches use the existing cooperative climb interruption and gated hold dispatch. Stale or degraded inputs latch degraded and allow the mover to reach its already-cleared target without a blind hold; existing emergency and link supervision remains in force.
- The ArduPilot receive loop exposes position/velocity receive times, EKF flags and horizontal variance alongside existing GPS data. The staged snapshot requires fresh, positive GPS/EKF and position/velocity evidence.
- Preflight checks the measurement schema, finite positive evidence bounds and raw-trial SHA-256, and compares measured and configured bounds. Geometry is generated within the geofence and validated at the full threshold, including holder inflation, non-crossing exit tracks, and parked-aircraft clearance. The conservative synthetic budget passes for the real ten-vehicle manifest.
- `measure_climb_abort` measures the same orchestrator cooperative interruption and gated hold path at approximately 10 m; it does not produce or assert any real-world measurement. The template intentionally contains no measured budget.

## Verification

`timeout 300 pytest -q src/uavx/tests/test_staged_executor.py src/uavx/tests/test_staged_measurement.py src/uavx/tests/test_staged_departure.py src/uavx/tests/test_staged_geometry.py src/uavx/tests/test_staged_live_guard.py src/uavx/tests/test_phase1_3_fleet.py src/uavx/tests/test_phase2f_1b_fleet_safety.py src/uavx/tests/test_oa04_flight_integrity.py` — **142 passed**; fake backends, no sockets. Coverage includes ten serial departures, fresh predicted-breach cooperative abort and hold, stale/GPS/EKF/drift degradation, and missing/hash/optimistic measurement refusals. The existing CLI mapping of `FLEET_PREFLIGHT_FAILED` to exit 2 is in `scripts/run_swarm_mission.py`; a separate targeted CLI test was interrupted after it did not complete promptly, so it is not counted as passed.

## Open items for subsequent chunks

- Chunk 2: implement and verify staged return/landing before removing `STAGED_RECOVERY_NOT_IMPLEMENTED`.
- Chunk 3: establish and verify the battery timeline before removing `STAGED_BUDGET_NOT_IMPLEMENTED`. The generated conservative fan can be long; its actual time and energy must be included.
- Obtain organizer written confirmation and real measured stopping evidence, including the climb-abort trial; no such evidence is fabricated here. Validate the profile end to end before any flight.
