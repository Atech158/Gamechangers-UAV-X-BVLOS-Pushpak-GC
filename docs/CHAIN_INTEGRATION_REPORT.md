# L-chain integration report

## Status

**Implemented; UNVALIDATED IN SITL.** The `l_chain` mission branch now runs fleet preflight and `ChainExecutor`, including guarded per-leg clearance, a side-lane rejoin, root-first contraction, and distal-first own-pad recovery with confirmation. Offline tests exercise these paths; no simulator or SITL run was performed. Remaining risks include unvalidated live telemetry and timing, routes that may wait indefinitely for clearance, and contraction stopping early when further movement would violate separation or link limits. A later owner-budgeted multi-UAV SITL run is required for flight validation.

The owner authorizes the legal geofenced corridor and apron between the GCS and search extent. `ChainGeometry.slots` now routes via `(xmin + 30, gcs_y)` and accepts a pose validator for the actual geofence. Without a validator, it continues to restrict targets to the search extent. The 14-vehicle offline test checks all targets with `SafetyMonitor.check_geofence` using the configured local and GPS limits; the first slot is in the corridor and within the 95 m link budget. This validates sampled poses, not the flight paths between them.

## Owner decisions and implemented work

The following sections document the earlier pre-executor state and historical test results; their statements that the executor or mission wiring are missing are superseded by the status above.

1. The owner directs per-aircraft launch through the existing guarded arm/link/EKF/takeoff path and own-pad recovery through existing guarded recovery, with landed and disarmed confirmation; minimal equivalent guard-preserving steps may be written where reuse is insufficient. This is not yet integrated. `takeoff_fleet(ids=...)` does not filter its real multi-aircraft path; `_fly_fanout_vehicle` uses `_dispatch`, but also relies on fanout schedules, safety supervision and state. `_recover_fanout_search_tiered` is guarded but requires integration that keeps other airborne aircraft as obstacles.
2. The owner makes order preferred, with individual deadlines and existing critical battery/RTH failsafes overriding order. A negative strict-order estimate is advisory, not a launch veto. The sweep should pause for rotation, with root-first re-spacing or shortening, and the cycle estimate must be the maximum of configured and measured landing-to-rejoin durations. `select_rotation` implements the offline choice only; it does not initiate or supervise a return, rejoin, or immediate override. `l_chain.rotation_cycle_estimate_s` defaults to 130 seconds and is validated positive. No runtime measurement or run-summary estimate exists yet.
3. The owner sets the competition binding maximum to 14; `uavsim_binding.MAX_FLEET_VEHICLES` is now 14. Selection still rejects more than 14, repeated/unknown selectors and duplicate identities. The unrelated `fleet_transition_plan` limit remains unchanged. The requested chain path does not yet exist, so its avoidance of that planner has not been established for all configurations.

The prior strict 14-vehicle queue estimate remains negative: 13 × 130 × 1.35 = 2,281.5 seconds of inflated queue delay versus 840 seconds after the configured reserve and fixed 60 seconds, before recovery or live airborne time. This observation must not become a new launch refusal under the owner's decision.

## Safety mapping and remaining work

- `chain_executor.measured_separation_holds` identifies all members of measured separation violations; it does not send holds or freeze a sweep.
- `chain_executor.root_can_reach_extent` performs the static reachability check above. It does not validate paths or connectivity during motion.
- `chain_executor.select_rotation` uses `ordered_rotation_decision` and individual `recovery_deadline` margins. It surfaces an individual deadline even during a handover; conflict resolution, physical release and the authoritative existing failsafes remain to be integrated.
- `SwarmOrchestrator._dispatch`, `_hop_safety_tick`, `_fanout_recovery_leg_guard`, `_recover_fanout_search_tiered`, `_confirm_fleet_recovery`, `_reporting_tick`, and `route_dtn_packets_and_process_acks` are existing integration points, not connected to an L-chain loop. Reporting and YOLO/ArUco behavior are unchanged.
- No speed clipping, geofence/altitude command gate, sim-time sweep, structured run log, campaign recharge, one-at-a-time final recovery, or measured landing-to-rejoin cycle update has been implemented in the new module.

The radio, pad, coordinate and recharge assumptions in the prior readiness document remain assumptions, not moving-flight evidence. The existing predictive checks are configured as `warn`; no safety gate or threshold was weakened in this change. Fourteen-vehicle launch and recovery planning, manifest identity/pads, live separation and timebase behavior remain unvalidated.

## Tests

`timeout 900 python3 -m pytest src/uavx/tests/test_l_chain_executor.py src/uavx/tests/test_chain_strategy_integration_skeleton.py -q -p no:cacheprovider`: **18 passed**. These are offline tests, not flight verification.

A wider run of the same three files before correcting a stale binding-limit assertion reported **62 passed, 15 failed**. Five failures were the stale assertion, since corrected. A subsequent run of `src/uavx/tests/test_phase2f_multi_uav.py` reported **50 passed, 10 failed**. Those failures involve mock connection/pre-arm interfaces (including missing mock `mav` or `rx_age_s`); their baseline status has not been independently verified.

## Proposed 14-UAV command

This is a proposal only; the executor is still missing:

```sh
python3 scripts/run_swarm_mission.py --config config/l_chain_14uav.yaml --sim-mode sitl --flight-backend ardupilot --num-uavs 14 --uavsim-manifest /tmp/uavsim/rescue/manifest.json --uavsim-vehicles 1,2,3,4,5,6,7,8,9,10,11,12,13,14 --duration 2700
```
