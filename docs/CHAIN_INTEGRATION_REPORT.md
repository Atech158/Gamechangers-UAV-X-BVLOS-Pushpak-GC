# L-chain integration report

## Status and design

**UNVALIDATED IN SITL.** `SwarmOrchestrator._run_mission` initializes the fleet, runs preflight and readiness checks, constructs `ChainGeometry`, and runs `ChainExecutor` for `l_chain`. The executor launches aircraft individually, moves the chain through the search area, rotates aircraft through recovery and recharge, and contracts before final recovery. It records events in `l_chain_events.jsonl`. No simulator was run for this report.

## Safety-gate mapping

- `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._run_mission` invokes fleet preflight, strict pre-arm checks and fanout readiness before starting the executor and hop safety supervision.
- `src/uavx/flight/chain_executor.py:ChainExecutor._allowed` checks finite targets, altitude below 40 m and the configured geofence; `_slots` applies that check to chain geometry. This checks poses, not entire paths.
- `src/uavx/flight/chain_executor.py:ChainExecutor._wait_leg_clear` checks each launch leg against armed or airborne peers, checks the side lane when applicable, and runs safety and reporting ticks while waiting. `_launch_one` uses the existing fanout launch path with this leg guard.
- `src/uavx/flight/chain_executor.py:ChainExecutor._hold_separation` commands holds for commandable members of a measured separation violation. `_tick` runs the hop safety tick and staged live guard. `_move_chain` limits movement steps to `min(5.0, max_speed_mps)` per second, checks target and next pose, and dispatches movement commands.
- `src/uavx/flight/chain_executor.py:select_rotation` prioritizes individual recovery deadlines over the preferred order. `_tick` starts one rotation task; `_rotate_one` uses tiered recovery, confirms landing and disarm, waits for campaign recharge, and relaunches via a guarded side lane. It updates the in-memory cycle estimate to the maximum of its current value and measured rotation duration.
- `src/uavx/flight/chain_executor.py:ChainExecutor._contract` moves root-first subject to link and separation constraints. `_recover_all` recovers launched aircraft in reverse order, one at a time, stopping further release on unconfirmed recovery. `_confirm` requires on-pad, landed and disarmed status.
- `src/uavx/flight/chain_executor.py:ChainExecutor._report` runs DTN routing and reporting; `_tick` and leg waits continue safety supervision. Existing battery and RTH failsafes retain authority.

## Owner decisions and remaining risks

The owner authorized the geofenced corridor and apron, individual guarded launch and own-pad recovery, and a maximum binding of 14 vehicles. Rotation order is preferred; individual deadlines and existing critical battery/RTH failsafes override it, and a negative strict-order estimate is advisory rather than a launch veto.

For 14 vehicles, the strict-order queue estimate is 13 × 130 × 1.35 = **2,281.5 s**, versus **840 s** after the configured reserve and fixed 60 s, before recovery or live airborne time. Individual-deadline overrides and existing battery failsafes will likely govern rotation. Aircraft launched within a few minutes of one another will reach their individual deadlines close together. `SwarmOrchestrator._run_fleet_preflight` skips the departure-budget wave check for `l_chain`.

The configured `rotation_cycle_estimate_s` initializes the executor's in-memory estimate; completed rotations update that estimate from measured duration, but do not update the configuration. Live telemetry, timing, movement paths, recharge and recovery remain unvalidated in SITL. Leg clearance can wait until stopped; contraction can stop when separation or link constraints prevent further movement. The 14-vehicle manifest, pad identities and world remain unvalidated.

## Proposed 14-UAV command

```sh
python3 scripts/run_swarm_mission.py --config config/l_chain_14uav.yaml --sim-mode sitl --flight-backend ardupilot --num-uavs 14 --uavsim-manifest /tmp/uavsim/rescue/manifest.json --uavsim-vehicles 1,2,3,4,5,6,7,8,9,10,11,12,13,14 --duration 2700
```

## Tests

`timeout 300 python3 -m pytest src/uavx/tests/test_strategy_registry.py src/uavx/tests/test_l_chain_executor.py src/uavx/tests/test_chain_strategy_integration_skeleton.py -q -p no:cacheprovider`: **43 passed** (offline).
