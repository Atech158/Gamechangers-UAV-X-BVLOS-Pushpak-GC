# PREFLIGHT GATES DISABLED (owner t166u)

Revisit these preflight gates after Phase 1. Both flags default to `true` when omitted.

- `prearm_enforce_min_separation`: `false` at `config/p1_4_camera_coverage_search.yaml:32` skips the pre-arm route and separation validation.
- `abort_on_pre_takeoff_telemetry_stale`: `false` at `config/p1_4_camera_coverage_search.yaml:34` waits up to the climb timeout for a commandable vehicle before dispatching takeoff; timeout on the ground does not request safety recovery for stale telemetry. The default waits up to five seconds before the existing safety abort.

`enforce_min_separation` remains true (line 30). Live separation guard, geofence, battery RTH, organizer limits, and armed or airborne link/GPS stale handling remain enabled. Takeoff is not dispatched until the wave is commandable, including fresh heartbeat and position.
