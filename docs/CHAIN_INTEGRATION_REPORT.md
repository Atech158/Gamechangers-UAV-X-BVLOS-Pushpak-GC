# L-chain integration report

## Status

Incomplete. The requested execution adapter, ordered airborne handovers and recharge are not implemented. `_run_mission` continues to reject `l_chain` before initialization. The 14-aircraft configuration is for offline validation only and is not flight-ready. No simulator, SITL, Webots or mission was run.

## Implemented offline

`src/uavx/strategy/l_chain.py:ordered_rotation_decision` calculates the fleet's worst live-airtime margin using each remaining aircraft's recovery estimate, its fixed-order queue position, at least 1.35 inflation, the greater reserve and critical-RTH fraction, and the fixed 60 seconds. It signals recovery if the margin is already negative, and does not release another aircraft while one is in transit. This is a decision primitive, not a rotation state machine or a safety proof. `src/uavx/config.py:load_mission_config` validates the chain configuration; `config/l_chain_14uav.yaml` records the intended parameters and 14 manifest selectors.

The base configuration's `recovery_cycle_sim_s: 130` makes the requested rotation infeasible under the requested queue rule: for UAV index 13, queue wait alone is 13 × 130 × 1.35 = 2,281.5 seconds; available time after 25% reserve and 60 seconds is 840 seconds. This ignores additional recovery and airborne time, so is optimistic. An independently substantiated, much shorter upper-bound cycle estimate or a changed operating requirement would be needed for this exact 14-vehicle rotation. The planner must not substitute a faster estimate without evidence.

## Safety gates and remaining work

- `SwarmOrchestrator._run_fleet_preflight` and `_takeoff_fleet_multi` supervise existing departures; `takeoff_fleet(ids=...)` does not restrict the real multi-aircraft path to those IDs. A per-aircraft re-launch adapter must retain all arm, link, EKF, pad and corridor gates.
- `SwarmOrchestrator._dispatch` provides command ownership and commandability. No chain targets are dispatched. A real chain executor still needs measured separation, geofence, AGL, velocity, connectivity and transition gates, plus a sim-time watchdog.
- `_hop_safety_tick` and `_staged_live_guard` supervise existing missions; integration with chain handovers and loss of a member is missing.
- `_fanout_recovery_leg_guard`, `_recover_fanout_search_tiered` and `_confirm_fleet_recovery` provide existing guarded recovery and confirmation. Their interfaces do not constitute an ordered recharge/relaunch protocol. Own-pad confirmation, recharge bookkeeping, and no off-pad normal landing must be implemented and tested.
- `_object_worker`, `DetectionReportingService.tick`, and `route_dtn_packets_and_process_acks` remain unchanged. A chain loop must drive the required reporting and routing ticks.
- The geometry primitive does not yet implement a validated full sweep, east continuation, moving handover re-spacing or final shortening. The strategy hooks remain empty. Static slot checks do not prove safe motion.

`src/uavx/flight/uavsim_binding.py:MAX_FLEET_VEHICLES` is 10 and rejects 14 before `_run_mission`; `fleet_transition_plan.py` also limits its plans to ten. The manifest must supply 14 unique identities, sysids, endpoints and verified official pads; departure, recovery, and pad-planning limits and performance require review. In the separate Docker checkout, `docker/launch.py:configure` already derives scenario count and selectors from `FLEET_SIZE`/`--fleet-size` but defaults to 10. Its `docker/parameters.py` parser already accepts up to 14 and accepts `--config`; the image must include or mount the new config and explicitly select it. The launcher and manifest/pad generator must be validated for 14 before use. No Docker files were changed.

## Owner assumptions

- UAV/UAV and UAV/GCS range 100 m; 20 m in the base config is legacy and the Docker entrypoint overrides it. Target links at most 95 m.
- Runtime local metres; GCS at configured (-615, 0), search extent [-500, 500]², chain altitude 25 m AGL, ceiling 40 m AGL.
- Own official GCS-apron pad landing, confirmed landed and disarmed, permits immediate campaign bookkeeping recharge; telemetry is never fabricated.
- The sweep pauses during a fixed 0..N-1 one-at-a-time rotation. At least N-1 remain airborne and connected, re-spacing or shortening first; each rejoins before the next release.
- AI-06 reported 686 s actual versus 527 s estimated recovery. Use live airtime and at least 1.35 inflation including ordered queue position; retain the existing reserve, critical RTH and 60-second allowance. Live failsafes remain authoritative.

## Offline validation and intended command

`timeout 900 python3 -m pytest src/uavx/tests/test_l_chain_executor.py src/uavx/tests/test_chain_strategy_integration_skeleton.py src/uavx/tests/test_staged_return_executor.py -q -p no:cacheprovider`: 23 passed. These tests do not validate chain execution.

`timeout 900 python3 -m pytest src/uavx/tests/test_l_chain_executor.py src/uavx/tests/test_chain_strategy_integration_skeleton.py -q -p no:cacheprovider`: 14 passed. These tests do not demonstrate a working executor or validate flight.

A prospective direct invocation, after all missing implementation and 14-vehicle blockers are resolved, is:

```sh
python3 scripts/run_swarm_mission.py --config config/l_chain_14uav.yaml --sim-mode sitl --flight-backend ardupilot --num-uavs 14 --uavsim-manifest /tmp/uavsim/rescue/manifest.json --uavsim-vehicles 1,2,3,4,5,6,7,8,9,10,11,12,13,14 --duration 2700
```

The corresponding Docker invocation, once a suitable image is built and identified, is:

```sh
docker run --rm -v "$PWD/config/l_chain_14uav.yaml:/tmp/l_chain_14uav.yaml:ro" "$PUSHPAK_IMAGE" --mission --fleet-size 14 --config /tmp/l_chain_14uav.yaml --endurance-s 1200 --comm-range-m 100 --r-safe 20
```

`PUSHPAK_IMAGE` must name the locally built image. These commands are illustrative only and cannot succeed safely in the current state: the binding rejects fourteen vehicles and the mission adapter does not exist.
