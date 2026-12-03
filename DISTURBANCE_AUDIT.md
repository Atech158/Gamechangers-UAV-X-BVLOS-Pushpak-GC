# Disturbance management audit — phase 1

Scope: branch `dev/disturbance-management`, HEAD `17c7e94`; static inspection plus the focused offline tests below. Status describes the requested end-to-end capability, not whether an individual helper exists. IMPLEMENTED means supported with relevant evidence; PARTIAL means some pieces exist but the full path has material gaps; MISSING means absent; UNVERIFIED means code exists without relevant test or runtime evidence. No flight-runtime acceptance is claimed.

## A. UAV failure — PARTIAL

* Injection: `src/uavx/disturbance/disturbance_manager.py:392` invokes `kill_uav_node` for sudden failure; comm-loss and battery-drain variants mutate different state. `src/uavx/fault/fault_injector.py:94` and `:152` provide separate scenario injection. A simulator-side crash or actual companion-process kill is not demonstrated by this injection.
* Detection: `src/uavx/swarm_orchestrator.py:5349` uses connected telemetry and three missed intervals; `_declare_uav_failure` at `:5379` invokes role-specific reallocation. It is not an independently established physical crash diagnosis. Critically, sudden injection adds the UAV to `failed_nodes` immediately (`disturbance_manager.py:416`), so heartbeat logic skips it (`swarm_orchestrator.py:5356`); the manager records this pre-populated set as detection (`disturbance_manager.py:319`), not an observed heartbeat loss. It can also bypass the heartbeat reallocation path. Do not interpret that timestamp as measured detection.
* Recovery: surveyor reassignment and relay promotion are initiated by the orchestrator (`swarm_orchestrator.py:5399`); separate `src/uavx/reconfig/reconfig_handler.py:55` and `src/uavx/relay/role_reallocator.py:53` have reallocation logic. Manager's recovery heuristic (`disturbance_manager.py:326`) only checks absence of in-progress tasks assigned to the failed UAV: it does not prove replacement, actual route restoration, or mission continuation. Records exist in `models.py:69`, but response timestamp and verified outcomes are absent.
* Tests: `test_disturbance_injection.py` (12 passed), `test_p1_10_repair4_heartbeat.py` (3 passed); these are offline, not physical crash/companion-kill acceptance.

## B. Comms outage — PARTIAL

* Injection is a relay graph override for a link or node (`disturbance_manager.py:446`, `relay/relay_manager.py:212`); HTTP console explicitly says this does not impair the SITL MAVLink socket (`disturbance/console_app.py:14`). It is therefore not evidence of an actual GCS/MAVLink link failure.
* `connectivity_monitor.py:92` tracks topology and `:167` proposes relay recovery; mission integration is conditional (`swarm_orchestrator.py:7021`). `safety/failsafe_policy.py:282` evaluates link/heartbeat freshness; stale heartbeat intentionally commands nothing when mode is unknown. Autopilot companion heartbeat is leased (`flight/ardupilot_interface.py:338`, `swarm_orchestrator.py:1515`); configured sysid 250 is in `config/l_chain_14uav.yaml:13`, and must match the autopilot overlay (`config/uavsim_link_failsafe_overlay.parm:4`). This autopilot GCS failsafe is distinct from report-network outage. Actual outage-to-failsafe behavior requires a live test.
* Relay graph routing (`relay_manager.py:334`), DTN buffering and acknowledgements (`:550`, `:579`, `:649`), mesh route/buffer (`mesh/mesh_network.py:149`, `:247`), relay handover (`mesh/relay_chain.py:138`) and isolation state machine (`mesh/isolation_recovery.py:37`) are reusable pieces. `network/ns3_client.py:101` offers simulation/analytical links and `network/los_calculator.py:90` line-of-sight. Restoration (`disturbance_manager.py:548`) records expiration, not demonstrated recovery. There is no unified outage detection/response/recovery outcome.
* Tests: `test_p1_9_link_failsafe.py` (5 passed), `test_phase2_dtn_routing.py` (8 passed), `test_phase2h_6_connectivity.py` (see test table); offline behavior only.

## C. Packet loss — PARTIAL

* Fraction/percent parsing is in `disturbance/command_parser.py:40`; `disturbance_manager.py:473` injects a loss-rate relay override. This models the report network, not actual MAVLink packet loss. PDR is delivered/generated and explicitly unavailable for zero generated (`telemetry/pdr.py:14`, `relay/relay_manager.py:168`). `reporting/link.py:395` resends unacknowledged reports and `:330` queues ACKs; DTN has a separate ACK path. A general measured PDR threshold-driven disturbance detector, attributable mitigation, and verified per-event outcome were not found. Thresholds would need sample windows, minimum counts, and hysteresis.
* Tests: `test_disturbance_injection.py`, `test_phase2_dtn_routing.py`, `test_phase2e_reporting.py` (49 passed); these do not establish live physical radio loss recovery.

## D. New emergency task — PARTIAL; ground-truth boundary violated by legacy paths

* **FLAG:** if supplied coordinates represent hidden simulator ground truth, `disturbance_manager.py:500-536` directly passes them to `planner.inject_dynamic_poi`, which stores them and uses them to select/preempt a surveyor (`planner/mission_planner.py:117`, `:166`). Separately scheduled `unspawned_dynamic_pois` are passed straight to the same planner by `swarm_orchestrator.py:8194-8211`. These paths expose hidden positions to autonomy and cannot be used as perception-based discovery. A genuinely operator-provided known location is a different case and must be explicitly labelled with provenance.
* The planner has priority preemption (`planner/mission_planner.py:166`). The perception/reporting path processes frames (`reporting/service.py:145`), handles detections and evidence (`:234`), sends via report link and handles ACK (`reporting/link.py:214`, `:330`); the GCS receiver verifies evidence (`reporting/gcs_receiver.py:62`, `:81`) and timing/clock validity is in `reporting_contract.py:122`, `:145`. Contract explicitly forbids hidden simulator truth (`reporting_contract.py:16`). A single end-to-end emergency event tying appearance, visual discovery, verification, prioritisation, GCS receipt/ACK and timings is not established. Existing report detection timing is not a substitute for appearance-to-detection unless appearance is independently recorded on the evaluator side.
* Tests: `test_phase2e_reporting.py` (49 passed), perception and verification tests below; synthetic camera tests do not establish YOLO performance.

## E. Evaluator interfaces and records — PARTIAL

* `scripts/run_swarm_mission.py:98` accepts startup commands/files, `:317` interactive mid-mission input, and `:302` optional console. `disturbance/console_app.py:105` exposes authenticated runtime injection and `:163` routes it; it delegates to `swarm_orchestrator.py:5726`. Current HTTP accepts type and target strings, passes types through parser, including emergency; unlike prior panel it lacks that panel's specialized validation and GPS conversion. `openapi.yaml` contains no `/api/inject` declaration (text search); console endpoint is not documented there.
* `disturbance/models.py:69` holds event ID, type, target, scheduled/applied/detection/recovery timestamps and state, and `scenario_manifest.py:27` collects records and mission summary. There is no response timestamp, consistent independently measured recovery status, or event-attributed mission impact; only UAV_FAILURE gets manager detection/recovery bookkeeping. `scenario_manifest.py:37` hard-codes a source revision, so verify provenance rather than trust it. `DISTURBANCE_FRAMEWORK.md:50` and `:92` overstate end-to-end detection and recovery relative to current code.
* Tests: `test_disturbance_injection.py` 12 passed; console test attempt hung and was interrupted, so its result is unverified (no socket failure message was observed).

## F. Lifecycle, duplicates, timeout, repetition — PARTIAL

`models.py:22` defines SCHEDULED/ACTIVE/COMPLETED/CANCELLED/REJECTED/FAILED, not detection/response and verified terminal outcomes. Validation checks event IDs (`disturbance_manager.py:96`), but duplicate rejection subsequently writes the rejected record into the same `records[event_id]` (`:218`), replacing the original: scheduled duplicates can corrupt association. Restore clears a link override (`:548`) without reference counting, so overlapping outages/loss on the same endpoints can clear one another early. There is duration expiry but no general response/recovery timeout transition, despite an error-code constant. Repeated distinct events have no demonstrated correlation/debounce policy. Tests: `test_disturbance_injection.py` passes; these edge cases need explicit tests.

## G. Recovery versus safe termination — PARTIAL

`swarm_orchestrator.py:7234` requests mission progression stop and schedules safety recovery; `:7500-7566` distinguishes unconfirmed/blocked, intervention/attention and landed-disarmed fleet outcomes. `scripts/run_swarm_mission.py:422-451` distinguishes exit codes. These are mission-level safety outcomes, not an event-level proof that the disturbed mission recovered and continued. Landed/disarmed alone must map to SAFE_TERMINATED when progression stopped, not RECOVERED. `telemetry/metrics_logger.py:264` aggregates reconfiguration recovery; `metrics_verifier.py:93` checks report data, and `fleet_evidence.py:115` checks identity/freshness, but none proves the requested event-level causal outcome.

## H. Flight command ownership — IMPLEMENTED for existing controller boundary; new integration UNVERIFIED

The authoritative orchestrator owns mission progression, safety and dispatch (`swarm_orchestrator.py:2789`, `:7234`, `:7455`); chain executor and flight backends execute under their existing command/owner rules. `failsafe_policy.py:111` evaluates policy, while orchestrator dispatches actions. A new disturbance supervisor must only emit typed, idempotent REQUESTS and consume controller decisions/results; it must not call backend flight APIs, dispatch, mutate planner assignments or alter owned files. Preserve safety precedence and single recovery ownership.

## Prior work and simulator

* `git show 32dfac8`: panel, CLI, Docker launcher, four injections and offline panel tests. Reusable ideas: authenticated request validation, `scripts/panel_inject.py`, panel UI, token file permissions and focused test fixtures. Emergency panel directly injects coordinates into the existing planner path; it does not solve the truth leak. It also changes console, runner and manager, so requires careful selective review. `git show d3519fc` adds Starlette/Uvicorn to panel image. Neither was applied. A read-only `git merge-tree` of 32dfac8 against HEAD showed no conflict markers, but this is only a merge-tree observation, not proof of a clean cherry-pick, runtime compatibility, or semantic safety. The commit is not an ancestor of HEAD. Its `test_disturbance_panel.py` is not present here and was not run.
* `git log -5 dev/p1-disturbance-console` inspected; its tip is `412e3e7`. `git diff 17c7e94 dev/p1-disturbance-console --stat -- src/uavx/disturbance` shows `console_app.py` deleted (294 lines). It is not a drop-in console upgrade; divergent branch content needs selective review, no application attempted.
* `/home/azureuser/uavx-wt-lightsim-recovery/tools/lightweight_sim/README.md:13`, `__main__.py:13`, `runner.py:23`: `--src` prepends another checkout's `src` and loads its chain config; real orchestrator/chain with mock backend and virtual clock. `backend.py:34` exposes programmatic stuck/disconnect/command-reject injection, but runner/CLI have no scheduled or mid-run failure control. `environment.py:38` has a seeded loss-probability model, but no runner CLI wiring for mid-run outage/loss was found. `--pois` loads camera-only targets with `spawn_s` (`README.md:14`, `runner.py:36`), allowing preconfigured late appearance without planner truth injection; no interactive new-POI API. Synthetic camera and range model are diagnostic, not flight or YOLO validation. Directory was read-only.

## Tests and limitations

Each selected file was invoked as `python3 -m pytest -q -x <file>` in a separate process. Tests exercise mocked/offline behavior; no live simulator was run. Results below are recorded from this worktree, not historical claims.

| Direct test file | Result |
|---|---|
| `src/uavx/tests/test_disturbance_injection.py` | 12 passed |
| `src/uavx/tests/test_demo1_console.py` | interrupted after hanging; no result and no observed socket error |
| `src/uavx/tests/test_p1_9_link_failsafe.py` | 5 passed |
| `src/uavx/tests/test_phase2_dtn_routing.py` | 8 passed |
| `src/uavx/tests/test_p1_10_repair4_heartbeat.py` | 3 passed |
| `src/uavx/tests/test_phase2e_reporting.py` | 49 passed |
| `src/uavx/tests/test_phase1_2_perception.py` | 60 passed |
| `src/uavx/tests/test_phase1_6_mission_verification.py` | 10 passed |
| `src/uavx/tests/test_phase2h_6_connectivity.py` | 21 passed, 1 failed after 20 s timeout sent SIGTERM during relay replacement; inconclusive, rerun without this limit |
| `src/uavx/tests/test_p1_9_resilience_offline.py` | 18 passed, 1 expected failure |

Test discovery also searched `src/uavx/tests` and `tests` for disturbance, fault, heartbeat, packet, outage, emergency, inject, failsafe, resilience and dynamic POI. Many broad flight and staged tests contain those terms; they were not all run because they are not directly scoped to this audit. The timed invocation wrapped each of the last eight files in `timeout 20s`; the console run was manually interrupted. No socket denial was captured, so no sandbox socket failure is asserted.

## Other agents' owned files and exclusions

Never edit in this workstream: `src/uavx/flight/chain_executor.py`, `src/uavx/tests/test_l_chain_executor.py`, `src/uavx/swarm_orchestrator.py`, `config/l_chain_14uav.yaml`, `src/uavx/logging/flight_recorder.py`, `src/uavx/tests/test_chain_strategy_integration_skeleton.py`, `src/uavx/tests/test_l_chain_evidence.py`, `src/uavx/tests/test_wait_intervals.py`, and new files in `tools/`. Search strategy and YOLO/detector code must not change. Orchestrator integration hooks below are requests for its owner, not changes authorized here.

## Summary table

| Capability | Status | Key evidence |
|---|---|---|
| A UAV failure | PARTIAL | `disturbance_manager.py:392`, `swarm_orchestrator.py:5349`; injected failed set is not independent detection |
| B outage | PARTIAL | `disturbance_manager.py:446`, `connectivity_monitor.py:118`, `failsafe_policy.py:282`; logical links differ from MAVLink |
| C packet loss | PARTIAL | `disturbance_manager.py:473`, `telemetry/pdr.py:14`, `reporting/link.py:395`; no event-level threshold/outcome |
| D emergency task | PARTIAL | `disturbance_manager.py:536`, `swarm_orchestrator.py:8211`: hidden coordinates leak if used for simulated hidden targets |
| E interface and records | PARTIAL | `console_app.py:105`, `models.py:69`; incomplete timing and impact |
| F lifecycle | PARTIAL | `disturbance_manager.py:96`, `:218`, `:548`; duplicate overwrite and overlapping overrides |
| G safe termination | PARTIAL | `swarm_orchestrator.py:7500`; mission safety outcomes not event-level recovery proof |
| H command ownership | IMPLEMENTED | `swarm_orchestrator.py:2789`, `:7455`; supervisor hook remains unwired |

## Proposed isolated disturbance-management layer

Add `src/uavx/disturbance/supervisor.py`, `observations.py`, `controller_protocol.py`, and `event_store.py` as isolated, dependency-injected modules. An adapter translates independently observed telemetry/heartbeat freshness, autopilot failsafe, report-link/connectivity and windowed PDR, and perception/verified report events into immutable timestamped observations. Separate evaluator injection metadata from autonomy observations, including hidden target locations; never publish hidden coordinates to planner or steering. Record clock domain, source, confidence, event ID and correlation key; distinguish injection ground truth from observed detection. Unsolicited real faults must also be representable with no injection timestamp.

Track `INJECTED -> DETECTED -> RESPONDING -> RECOVERED | SAFE_TERMINATED | FAILED | TIMED_OUT`, allowing observation-origin events to start at DETECTED, with scheduled/rejected injection tracked separately. Use monotonic time within one clock domain, explicit bounded timeout and stale/insufficient evidence states, no inferred zero latency. Debounce repeated observations, preserve event identity on duplicates, serialize decisions, make request IDs idempotent, and handle overlapping disturbances with independently owned overrides. Verify recovery through controller-reported task/relay outcomes plus fresh connectivity/report ACK or other relevant observable evidence; safe termination requires confirmed safety outcome and is not successful mission recovery. Store per-event type, target, injected/detected/response/recovery timestamps, request and decision, terminal outcome, source/evidence references, mission impact and uncertainty. Reuse parser, manager and manifest cautiously, PDR and reporting contract, connectivity monitor, reallocation/DTN mechanisms and safety outcome evidence; do not treat manager SUCCESS as recovery.

Narrow `ControllerProtocol`: submit an immutable `RecoveryRequest(event_id, request_id, kind, target, reason, evidence_refs)` and receive accepted/rejected/deferred plus asynchronous progress/result observations. Suggested kinds are reclaim/reassign task, evaluate relay replacement/reroute, preserve/deliver buffered reports, and request safe termination. The controller alone arbitrates priority, checks flight safety, issues commands and confirms outcomes. Supervisor has no references to flight backends or mutable planner/relay internals.

Later scheduler-owner hooks in `swarm_orchestrator.py`: (1) construct supervisor and request adapter alongside existing manager around `:671-696`; (2) feed actual heartbeat/failure observations at `process_heartbeats_and_detect_failures`/`_declare_uav_failure` (`:5349`) without treating injector-set flags as observations; (3) feed link, PDR and relay/connectivity observations near `:7021` and the mission loop `:8230-8238`; (4) feed perception detection, verification and GCS ACK from the actual reporting callbacks, plus externally timestamped target appearance without coordinates; (5) poll supervisor after observations and pass requests to the existing controller arbitration/dispatch at `:2789`, returning acceptance and completion evidence; (6) feed `_request_stop` and `_confirm_fleet_recovery` outcomes at `:7234` and `:7500` and flush event records beside existing finalization at `:9307`. The owner must verify equivalent hook points for the actual chain and staged mission paths; the legacy loop alone is not proof of coverage. These are proposals only; no owned file was modified.

## Round 2 implementation plan

1. Define immutable observations, clock/provenance and protocol types; implement a standalone supervisor and append-only event store with idempotent IDs, valid transitions and independent injection metadata.
2. Add detectors for fresh heartbeat loss, connectivity loss, windowed PDR with minimum sample/hysteresis, and perception/report events. Define verified recovery and timeout criteria per type; distinguish safe termination and unknown evidence.
3. Implement request-only controller adapter with fake controller tests; reuse existing reporting, PDR, connectivity and manifest primitives without invoking flight commands. Fix duplicate/overlap behavior only within permitted disturbance-owned files after careful compatibility review.
4. Add evaluator interface contracts and records, explicitly label known operator coordinates versus hidden simulator truth. Route hidden-target appearance solely through evaluator/sensor simulation; do not change search strategy or detector code.
5. Tests: lifecycle and invalid transitions; duplicate IDs preserving original, concurrent repeated events and overlapping overrides; timeout/clock mismatch/stale telemetry; false versus observed heartbeat detection; relay and task request idempotence, rejection and confirmed completion; loss threshold/hysteresis and no-packet PDR; retransmit/ACK and outage recovery; emergency no-coordinate-leak, detection/verification/report/ACK timing; safe termination versus actual recovery; protocol proving no direct flight commands; manifest provenance and impact; console validation and OpenAPI contract. Re-run focused existing tests, with connectivity test without artificial 20 s cutoff and console in an environment that supports its test transport. Scheduler owner subsequently wires and tests all mission paths; validate live SITL/flight separately.
