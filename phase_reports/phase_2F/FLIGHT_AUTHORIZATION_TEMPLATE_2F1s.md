# Flight authorization template: first single-UAV autonomous simulator flight (2F-1s)

**This file is a TEMPLATE. It is not an authorization.** Only the user can authorize the flight. The operator copies the user's words verbatim into `$RUN/FLIGHT_AUTHORIZATION.txt` on the worker before runbook §6b. Neither the operator nor the assistant may write it on the user's behalf.

## Run identity (fixed in advance so the authorization can name it)

- **Planned `RUN_ID`:** `2F1s_FIRST_FLIGHT_01`.
- **Setup:** on the main VM, before §1: `export NV=1 RUN_ID=2F1s_FIRST_FLIGHT_01`. §1 keeps a pre-set `RUN_ID`.
- **Use once.** If this ID has already been used (its directory exists), choose `…_02` and the user must re-authorize with that ID.

## Exact text required from the user

> I authorize ONE single-UAV autonomous simulator flight, run 2F1s_FIRST_FLIGHT_01, on the Azure worker pushpak-spot, using the official UAVSim 1-UAV scenario and vehicle ardupilot_iris_gimbal_0 (sysid 1) only. Procedure: Phase 2F runbook revision 11 with NV=1, including the §6b EXTENDED_SYS_STATE telemetry request. Mission: config/uavsim_1uav_short_hop.yaml (arm, take off to 20 m, hold, one 40 m east waypoint, return to its own pad, land, confirm disarmed and on ground). Conditions: all existing gates, limits and timeouts apply; the §6c RTF rule applies (do not arm if the 15-s RTF is below 0.50; if RTF stays below 0.50 for 15 s in flight, start nothing further, send no vehicle command, and report); no manual LAND or other manual flight command; cleanup only through the documented gates. A blocked-run teardown (§11 J5) needs my separate authorization.

## What this authorization does NOT cover

- A second vehicle, a second flight, or a repeat of this flight.
- Search or other missions, or any change to limits.
- A teardown under §11 J5 or J5-U.
- Any Azure start, stop, resize or deallocation.
