# L-chain integration report

## Status

**Incomplete; not flight-ready.** `SwarmOrchestrator._run_mission` still refuses `l_chain` before initialization. The requested `ChainExecutor` class, mission wiring, live flight loop and handover machinery are not implemented. `src/uavx/flight/chain_executor.py` currently contains offline decision helpers only. No simulator, SITL, Webots, or mission was run.

There is an additional configuration conflict requiring resolution: the GCS is at (-615, 0, 1.5), and the search extent is [-500, 500] in x and y. The nearest point in that extent at 25 m AGL is approximately 117.4 m from the GCS, beyond the 100 m GCS range and 95 m target link. Therefore no first chain target can simultaneously be inside this extent and connected to the GCS. A geofenced transit corridor or a changed extent is needed if the target-extent restriction is retained. The geofence includes that corridor, but the request also requires targets to be inside the extent.

## Owner decisions and implemented work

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

`timeout 900 python3 -m pytest src/uavx/tests/test_l_chain_executor.py src/uavx/tests/test_chain_strategy_integration_skeleton.py src/uavx/tests/test_phase2f_multi_uav.py -q -p no:cacheprovider -k 'chain or binding or invalid_selections or multi_selection'`: **23 passed, 54 deselected**. These are offline tests, not flight verification.

A wider run of the same three files before correcting a stale binding-limit assertion reported **62 passed, 15 failed**. Five failures were the stale assertion, since corrected. A subsequent run of `src/uavx/tests/test_phase2f_multi_uav.py` reported **50 passed, 10 failed**. Those failures involve mock connection/pre-arm interfaces (including missing mock `mav` or `rx_age_s`); their baseline status has not been independently verified.

## Proposed 14-UAV command

This is a proposal only; do not run until the missing executor, geometry conflict, and flight readiness are resolved:

```sh
python3 scripts/run_swarm_mission.py --config config/l_chain_14uav.yaml --sim-mode sitl --flight-backend ardupilot --num-uavs 14 --uavsim-manifest /tmp/uavsim/rescue/manifest.json --uavsim-vehicles 1,2,3,4,5,6,7,8,9,10,11,12,13,14 --duration 2700
```
