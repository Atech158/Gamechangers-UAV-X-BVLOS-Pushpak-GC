# P1.4 COVERAGE-05 preparation

PREFLIGHT GATES DISABLED (owner t166u) unchanged in the P1.4 yaml. This note is preparation, not an official coverage PASS.

## Launch clearance
Climb is no longer marked CLIMBED when the takeoff dispatch returns; the vehicle must be armed and at its layer (within tolerance). `_airborne_near_pads` is fail-closed on stale/invalid telemetry or if the previous vehicle is not yet armed and above 0.5 m. The next wave stays grounded/disarmed until the previous airborne vehicle is more than 22 m from the next wave's pads (past the clearance gate). The live takeoff safety tick remains on. Official 6 m pads stay one vehicle per wave.

Fleet executor fakes now sit on their manifest pads, disarmed, before arm, so the pad-confirmation gate can be tested honestly.

## FrameCoverage
Pose samples prefer the LOCAL_POSITION_NED boot timestamp (`position_time_s`) over a later attitude-derived `sim_time_s`. The autopilot is asked to stream GIMBAL_DEVICE_ATTITUDE_STATUS; a nadir quaternion is not invented. Search lanes outside the coverage extent, and laneless coverage plans, are rejected. Live accepted_frames still require the simulator to publish gimbal attitude and aligned clocks; that is unverified until the flight.

## Budget
If a full 1 km strip legally trims to zero lanes, `budget_search_routes` tries shortened lane segments (0.5 … 0.05) under the same 25% reserve and 22 m interrupted-return validation, and fails closed if no non-empty legal lane fits. An offline official-pad case at 1200 s / 25% reserve retains a shortened lane. This is heuristic; it may fail closed even if some other subset would fit. Do not lower the reserve or R_SAFE.

## Tests
`pytest -q -p no:cacheprovider src/uavx/tests/test_p1_4_*.py src/uavx/tests/test_fleet_transition_plan.py`: **46 passed**.
