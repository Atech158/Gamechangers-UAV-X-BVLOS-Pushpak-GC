# UAVSIM-LCHAIN-01 offline investigation

Evidence paths below refer to `spot_evidence/mission_console.log` (console) and `spot_evidence/run14_fix/mission_logs/l_chain_events.jsonl` (events). The events file is appended: lines 3–4 are this run; lines 1–2 are earlier. Source line references describe the working tree including the changes below.

## (a) Three-minute gap and failed launch

**VERIFIED:** Console lines 106–112 show a 15 m takeoff, completion at 13.56 m at 10:54:12, and the overshoot stop at 10:57:14. Events line 3 records launch `success=false` at sim 194.796. The executor launches sequentially before its main tick loop (`src/uavx/flight/chain_executor.py:503`); hence the executor's normal `_tick` at line 386 was not yet driving search. The fanout launch returns false on a stop or failed clearance/arrival (`src/uavx/swarm_orchestrator.py:2245`, `:2313`, `:2320`, `:2326`); `_launch_one` records that result (`src/uavx/flight/chain_executor.py:260`). The safety stop explains the unsuccessful launch, but the logs do not identify the precise false-return branch.

**HYPOTHESIS:** The cause of the CPU use and silence is unknown. A single sample in `EpollSelector.select` with idle MAVLink workers does not identify the CPU-consuming thread or prove event-loop starvation. The clearance wait explicitly sleeps (`src/uavx/flight/chain_executor.py:178` and `:200`); fanout arrival and launch-clearance loops also sleep (`src/uavx/swarm_orchestrator.py:2221`, `:2292`), so a simple no-yield spin is not established. Slot generation is bounded to 14 vehicles (`src/uavx/strategy/l_chain.py:23`), but synchronous safety, routing, reporting and geometry work exists in the launch/tick paths (`src/uavx/flight/chain_executor.py:119`, `:178`, `:386`); profiling over the whole interval is needed to identify a culprit. A cooperative tick budget is now present, with the limitations described below.

## (b) Altitude

**VERIFIED:** The configuration sets staged base layer 15 m and L-chain altitude 25 m (`config/l_chain_14uav.yaml:34`, `:150`). The original staged branch selected the base layer for `AltitudePlan`; the executor builds geometry at L-chain altitude (`src/uavx/swarm_orchestrator.py:7770`), whereas takeoff and overshoot checks both use the altitude plan (`src/uavx/swarm_orchestrator.py:2300`, `:2965`). Console lines 106, 110–112 confirm 15 m commanded and 16.5 m measured against 15 + 1.5. This was a real layer mismatch.

**HYPOTHESIS:** The logs do not prove whether the 16.5 m resulted from flight dynamics, a later 25 m waypoint command, stale setpoint, or delayed supervision. No waypoint command or setpoint history in the cited evidence establishes a specific mechanism. The guard compares actual altitude with the layer plus the unchanged configured tolerance (`src/uavx/swarm_orchestrator.py:2841`).

## (c) Pad

**VERIFIED:** Console line 98 identifies own pad (-606,-15), and line 145 records release to (-610.2857,-81.7143). The original `_plan_recovery_release_wave` calculated free official and generated spare pads, and selected the assignment with more vehicles (`src/uavx/swarm_orchestrator.py:3392`, `:3434` onward). It did not generally reserve the owner's pad; the spare coordinates arise from its fleet-pad center and radius/bearing construction. The exact choice depends on occupied pads and assignment inputs; the log alone does not capture all planner inputs.

## (d) Recovery termination

**VERIFIED:** Console lines 140–150 show retries and release; line 195 shows eventual landing/disarming. Originally `pause` escalated on no progress, but after an escalation it raised terminal stall only when predictive warnings were disabled (`src/uavx/swarm_orchestrator.py:3632`); progress resets the timer, and several recovery loops retry through `pause`. Thus termination was not guaranteed, including predictive-warning mode or recurring progress. Timeout reporting alone did not terminate recovery. The existing `_recover_fanout_search` terminal path records safety and attempts holds (`src/uavx/swarm_orchestrator.py:3498`).

## Changes and limitations

The staged L-chain altitude plan now uses configured L-chain altitude; the existing fanout planner, climb command and monitor consume that plan. L-chain recovery proposes the owner's pad and retains the existing leg and landing gates; if no safe corridor exists it must not substitute field landing. L-chain invokes the existing recovery wrapper, which applies a wall-time bound and escalates through the existing terminal hold path. The bound applies to cooperative asynchronous recovery, not code that blocks the event loop or suppresses cancellation. Physical failsafes and overshoot tolerance were not changed.

## Offline profiling and remaining uncertainty

**VERIFIED (offline measurement):** `PYTHONPATH=src /home/azureuser/uavx-env/bin/python scripts/diag/profile_l_chain.py` constructs the real configuration, 14-pad geometry, a fanout plan, a fake-orchestrator first launch with gimbal_0 at its pad at 13.6 m, and 100 14-aircraft ticks. In one run cProfile recorded 1.501 s CPU overall. The top application functions by cumulative time were `plan_fanout_launch` (`src/uavx/flight/fanout_launch.py:261`): 1.250 s; `closest_approach` (`src/uavx/flight/fanout_launch.py:82`): 1.186 s; `select_route` (`src/uavx/flight/fanout_launch.py:133`): 0.633 s; and `_tick` (`src/uavx/flight/chain_executor.py:406`): 0.239 s over 100 logical ticks, including coroutine resumptions. `_move_chain` (`src/uavx/flight/chain_executor.py:280`) took 0.220 s cumulatively. Fanout planning normally occurs before launch (`src/uavx/swarm_orchestrator.py:1227`), so this result does not account for the post-takeoff gap. The diagnostic uses fabricated holding destinations and mocked flight, telemetry, reporting, safety and communications functions; it cannot reproduce the live workload or attribute its CPU use. The planner's predictive warnings are generated by the existing code for this diagnostic geometry, not new safety behavior.

**HYPOTHESIS:** No tested computation reproduced seconds to minutes of CPU, and the measured planner cannot explain the observed timing. The real post-takeoff CPU consumer remains unidentified. In particular the offline fake does not exercise the real safety supervisor, telemetry, reporting, fan-in planning, or an extended clearance wait. The one py-spy sample cannot exclude another busy thread.

The executor now uses a 50 ms wall budget at cooperative boundaries, yields between vehicles, rechecks measured separation after each yield, and stops progression before further movement commands when the budget has expired (`src/uavx/flight/chain_executor.py:77`, `:280`, `:406`). The 14-aircraft unit test verifies a normal tick completes inside that budget and a concurrent coroutine runs; another test verifies budget exhaustion stops movement. **Limitation:** this is not a hard upper bound on whole-tick latency: synchronous safety, reporting, route and geometry calls cannot be preempted, and awaited command/safety operations can take longer. On return from those operations, the budget check fails closed. No thread or simulator is used. The original stall is not proven fixed.

The altitude test now constructs the same staged altitude plan from the real config, exercises the fanout takeoff dispatch, and invokes the actual climb safety monitor at 26.51 m. It asserts a 25 m target and layer and the unchanged 1.5 m tolerance.

Offline tests: `/home/azureuser/uavx-env/bin/python -m pytest -q src/uavx/tests/test_l_chain_executor.py src/uavx/tests/test_chain_strategy_integration_skeleton.py src/uavx/tests/test_fanout_executor.py src/uavx/tests/test_p1_10_repair5_fanin.py` — 57 passed in 5.06 seconds. No simulator was run.

An expanded run adding `test_fanout_launch.py` and `test_phase2f_1b_fleet_safety.py` did not finish promptly and was interrupted; it produced no final result. The 57-test result above completed independently.
