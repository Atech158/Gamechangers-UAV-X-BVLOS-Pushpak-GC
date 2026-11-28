# P1.4 official 6 m pad plan (grounded/pad exemption, 22 m airborne)

Status: offline unit tests passing on this tree. R_SAFE is unchanged
(`safety.min_separation_m` = 20 m, need = 22 m with `position_error_m` = 1 m).
PREFLIGHT GATES DISABLED (owner t166u) remains in the P1.4 sim yaml only.

## Why the 3ed0ad8 flight failed

Official N=2 pads are 6.000 m apart at ENU (-606.0, -15.0) and (-606.0, -9.0).
`validate_routes` / `validate_interrupted_returns` treated pad endpoints as
concurrent airborne tracks, so any 2-UAV fleet-frame plan including both pads
raised `ValueError: routes violate separation 22 m` during
`SwarmOrchestrator.__init__`. Offline tests had missed this because they used
30 m synthetic pads. `plan_launch` previously used only the ~4.2 m footprint
budget, so 6 m pads could share a climb wave.

Organizer rule: grounded/disarmed UAVs are exempt from separation. Do not
lower R_SAFE. Airborne segments, including near the pads, still need the full
22 m. Takeoff and landing through the pad cluster must be staggered.

## What this change does

1. **Launch waves** (`plan_launch`) use `max(footprint budget, min_separation_m + 2*position_error_m)` so official 6 m pads are one vehicle per wave. The hard pad floor `min_pad_distance_m` is unchanged (must not reject official 6 m pads). `LandingScheduler.column_clear` uses the same 22 m airborne budget.

2. **Takeoff** (`_takeoff_fleet_multi`) waits for the previous wave to clear the pad-cluster bubble before the next wave starts (`_clear_previous_wave`), instead of holding every vehicle over its pad until the whole layer is filled.

3. **Route validation** exempts only the portion of each track inside that vehicle's own clearance disk (radius = need). Concurrent airborne segments still have to clear 22 m. An airborne track may not enter another vehicle's clearance disk (that would thread a pad whose in-disk stub is exempt).

4. **Official close pads cannot form 22 m pad-bands.** After the usual x-block and pad-band attempts fail, `make_search_routes` places diverging clearance gates (south of the south pad, north of the north pad), crops each vehicle's lanes 22 m clear of the other's transit edge, and routes pad → gate → south/north edge → lanes and back the same way. Interrupted returns for close pads follow that corridor, not a straight triangle through the other swath. Well-spaced pads still use the existing triangle check.

5. **Horizontal launch `validate_plan`** applies the same pad-cluster exemption to pad → first-waypoint tracks so official N=2 can pass `make_plan` at init. Airborne parts still need 22 m.

6. **Wrapper** catches `FleetRoutePlanningError` and exits 2 (unplannable routes). Official 6 m N=2 must not take this path.

## Tests

- `test_official_close_pads_require_separate_launch_waves`
- `test_official_6m_pads_plan_exempts_grounded_segments` — pad-only routes pass; crossing airborne lanes still fail at 22 m; `make_search_routes` on extent (-500, 500, -500, 500) from the official pads is plannable; airborne segments stay ≥ 22 m from their own pads and from each other; `make_plan` accepts pad → first clearance waypoint.
- Existing crossing / hidden-return tests use geometry that leaves the clearance disk so they still enforce airborne 22 m (or the configured need).
- `test_p1_4_*.py` + `test_fleet_transition_plan.py`: 43 passed.

## Residual (not a lowered R_SAFE)

Mid-mission guarded RTS (`return_to_spawn`) is still a straight climb-and-transit to the pad. A completed search follows the planned corridor home, and landing is already one-at-a-time. In-flight `brake_backoff`, geofence, and battery RTH remain on. A mid-mission abort could still command a straight return that approaches the other track; that hook is the next follow-up and is not a reason to lower R_SAFE.
