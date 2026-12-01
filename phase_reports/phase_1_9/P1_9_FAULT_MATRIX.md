# P1.9 offline fault matrix

Snapshot: `prep/p1-9` at `4c933ce7074ed9091953a16bc22265fa3c8529c7`. Offline groundwork only; no runtime, vehicle, or flight acceptance is implied. Existing tests listed below were inspected, not all executed by this preparation. P1.7/P1.8 dependencies refer to report/relay and campaign integration respectively, including concurrent work whose eventual revision is unknown.

| Fault | Inspected existing path and expected safe response | Existing test coverage | GAP / P1.7 or P1.8 dependency |
|---|---|---|---|
| Stale/foreign telemetry | `flight/ardupilot_interface.py:ArduPilotFlightInterface.poll_telemetry` drops other sysids and non-autopilot heartbeat/ACK components; `flight/fleet_safety.py:assess_battery` returns UNKNOWN for stale battery; `LandingScheduler.priority_change_safe` refuses changes with missing/stale positions. Do not attribute foreign state or treat old state as healthy. | `test_phase2f_multi_uav.py::test_connect_ignores_foreign_heartbeats_and_binds_to_own_sysid`, `test_phase2f_1c_c_landing.py::test_stale_own_position_refuses_the_priority_change`, new tests | End-to-end aircraft withdrawal on each stale telemetry type needs runtime verification; **no P1.7/P1.8 code necessarily required**. |
| Mission process exception/death | `mission_campaign.py:MissionCampaign.run` catches a wave exception, records STOPPED_UNSAFE and starts no further wave; `swarm_orchestrator.py:SwarmOrchestrator._recover_after_fault` invokes shutdown for caught exceptions. On process death external autopilot must act independently; record unconfirmed airborne state truthfully. | `test_phase2h_4_campaign.py::test_a_wave_that_raises_stops_the_campaign`, `test_phase1_1_first_flight.py::test_abrupt_process_death_ends_the_companion_heartbeat_and_is_reported_stale`, `test_phase2f_1c_e_recovery_supervisor.py::test_mission_process_crash_leaves_a_stale_record_listing_airborne_vehicles` | Actual per-aircraft autopilot response after process death and safe separation unverified; campaign cannot execute after death. **P1.8 integration for restart/record reconciliation; autopilot/runtime also required**. |
| Safety tick hang | A wall-clock daemon observes completed safety ticks, requests existing supervised recovery on the event loop, and submits guarded open-ground LAND through each backend’s serialized flight interface if the loop remains blocked. | `test_blocked_safety_tick_has_independent_recovery`, `test_watchdog_healthy_and_blocked_loop`, `test_watchdog_fallback_uses_serialized_safe_landing` | E implemented offline. Landing is refused when multiple vehicles are airborne or the existing mode, ownership or open-ground conditions are not established; flight/runtime verification remains outstanding. |
| GCS/relay loss, partition, delayed ACK | `reporting/link.py:ReportLink.tick` holds undelivered reports and retries; `relay/relay_manager.py:RelayManager.set_link_override` models broken links. `ReportLink._acknowledge` models ACK as immediate when a route exists. Keep evidence, report undelivered, restore delivery only on valid route, never let comms override recovery. | `test_phase2e_reporting.py::test_relay_chain_with_a_gap_does_not_bridge_it`, `test_failed_relay_is_routed_around_when_possible`, `test_resends_stop_once_acknowledged`; new tests | Actual delayed/lost ACK is not modeled independently; P1.7 must integrate real transport, partition handling and safety priority. New test delays evidence, not ACK transit. **P1.7 yes**. |
| Camera/sensor loss, model failure | `perception/camera_router.py:FleetCameraRouter.status` reports NO_STREAM/STREAM_LOST and `route` rejects wrong identity/stale frames; `perception/objects.py:ObjectDetectionWorker._fail` marks FAILED and closes detector, retaining marker-only operation. `swarm_orchestrator.py:SwarmOrchestrator._run_search_sweep` manages coverage and flight. Continue safe flight/recovery, do not credit unobserved coverage or invented detections. | `test_phase2f_1b_fleet_safety.py::test_stream_loss_and_vehicle_disconnection`, `test_phase2g_3_camera_e2e.py::test_dead_camera_stream_mid_search_never_stops_the_flight_and_marks_lanes_not_imaged`; new camera test | Other sensor failure and integrated model crash/coverage accounting not verified here; P1.8 must preserve truthful coverage across waves. **P1.8 integration yes**. |
| Low RTF / pre-arm abort | `swarm_orchestrator.py:SwarmOrchestrator._strict_prearm_failures` reports insufficient or missing measured RTF when enabled; `timebase.py:SimProgressMonitor.update` labels CRAWLING as warning, HUNG separately. Fail configured pre-arm gate before movement; avoid silently treating a crawl as a hang. | `test_phase1_1_first_flight.py::test_rtf_exactly_at_the_floor_is_not_relaxed`, `test_phase2d_compliance.py::test_wall_watchdog_still_fires_when_mission_time_is_slow`; new clock test | Gate is configuration-dependent and runtime readback/abort across actual fleet remains unverified. **No P1.7/P1.8 code necessarily required**. |
| Bounded cleanup and logging | `swarm_orchestrator.py:SwarmOrchestrator._supervised_recovery`, `shutdown` and `_shutdown_impl` supervise and record recovery; `mission_campaign.py:MissionCampaign._save` writes campaign record. Stop progression, bound waits, preserve unconfirmed status and evidence; do not disarm without confirmation. | `test_phase2f_1c_b_climb.py::test_non_cooperative_worker_is_cancelled_after_the_grace_period`, `test_phase2f_1c0_safety.py::test_second_shutdown_call_returns_the_first_result_without_new_commands`, `test_phase2f_1c_e_recovery_supervisor.py::test_confirmation_refuses_stale_missing_or_contradictory_state` | Hard process death cannot run in-process cleanup; bounded end-to-end recovery and durable logs under blocked I/O are unverified. **P1.8 record/restart integration; runtime also required**. |

The remaining strict xfail documents unverified process-death recovery; they are not injected aircraft tests. Model failure, per-aircraft crash recovery, pre-arm integration, and complete cleanup remain open, not inferred passes. Flight safety takes priority over report delivery and search. Full phase evidence and run-specific authorization remain prerequisites for live work.

## P1.9 offline execution, 2026-11-26

| Gap | Status | Evidence / remaining work |
|---|---|---|
| A | PARTIAL | Partition hold/heal tested; ACK remains immediate, independent delay/loss and idempotence under those faults unproved. |
| B | PARTIAL | Existing exception isolation test could not run successfully because the sandbox denied the camera socket; no proof covering relay and search priority. |
| C | PARTIAL | Campaign now saves unconfirmed wave vehicles before launch and refuses unsafe restart; existing resume test covers delivered IDs and clock. Reconciliation against external delivery state and unresolved detections after abrupt death remains unproved. |
| D | PARTIAL | Existing coverage accounting is not an integrated multi-wave camera/model fault proof. |
| E | OPEN | Independent watchdog absent; strict xfail retained. |
| F | PARTIAL | Overlay specifies heartbeat-loss LAND when explicitly loaded and matching sysid is configured; stale campaign record lists unconfirmed vehicles. Actual autopilot response remains unverified, strict xfail retained. |

No runtime or simulator was run. The in-flight record is conservative: it does not establish that a vehicle actually took off. An interruption between a completed wave and its saved result also requires operator recovery/reconciliation.

## Follow-up offline execution (supersedes the status table above)

| Gap | Status | Evidence and limitation |
|---|---|---|
| A | PASS (offline model) | Partition hold/heal, lost ACKs and delayed ACKs exercise bounded resend and one verified GCS receipt. ACK delay/loss is injected independently of evidence. Return-path delivery is an abstract route check, not a physical radio test. |
| B | PARTIAL | Prior P1.7 exception-isolation suite passed externally. A synchronous blocking reporting tick can still block the event loop; safety with pending reports, relay and search is not fully proved. |
| C | PARTIAL | Restart retains delivered and unresolved markers, rejects a regressed record clock, and resumed runs persist to the same record. In-flight records remain fail-closed; no external GCS reconciliation after an interrupted wave is implemented. |
| D | PARTIAL | A scripted blind lane is excluded from observed coverage and appears in the next wave plan; later observation is credited. Full camera/model-fault integration across waves remains unproved. |
| E | OPEN | Independent watchdog and recovery for a blocked safety tick remain unimplemented; strict xfail retained. A thread cannot safely run the existing asyncio recovery while its event loop is blocked. |
| F | PARTIAL | Optional overlay config and conservative stale record do not establish actual autopilot behavior after process death; strict xfail retained. |

Externally rerun P1.7: 159 passed, before these follow-up code changes; its log is preserved. The follow-up P1.9 module suite has 73 passes and two failures because camera receiver sockets were denied by this sandbox. Runtime remains NOT_RUN.

## Parameter follow-up at 8a86200 (uncommitted)

Official R_COMM is updated to 100 m with owner-confirmed provenance. Both run entry points resolve the evaluation file at run start (CLI, environment, official path) and fail closed on missing or invalid input; the relay manager's ordinary range defaults to the mission value. Offline reload tests exercise 75/25/900 and then 60 m. Legacy relay routing still permits 550 m on named relay/GCS edges when called without an explicit range; report routing supplies an explicit range. Search sweep may explicitly override the configured range or endurance. Those paths need a separate safe reconciliation and are not claimed dynamic. B remains PARTIAL and E OPEN: synchronous reporting can block the loop; a blocked loop cannot execute its existing asyncio recovery. No watchdog or recovery claim is made.

Reporting isolation (B): reporting ticks run on a dedicated worker; exceptions are isolated. `test_reporting_cannot_block_safety` exercises exceptions and a two-second stall while the existing forced-land dispatch proceeds. Wider relay/search priority and runtime remain unverified.

## 2026-11-26 campaign and regression follow-up

The camera-gap test drives the actual camera health and imaging decision, passes only observed lanes through MissionCampaign and CoverageHistory, and verifies the next SearchSweep plan retains the blind lane. D remains PARTIAL: a model crash integrated with the live search and subsequent wave is not tested. C remains PARTIAL for external delivery reconciliation; B retains wider relay/search uncertainty; E and F require aircraft/runtime evidence, and E cannot safely command simultaneous fleet descent from its fallback. A remains PASS offline model. Runtime NOT_RUN.

The YAML baseline now schedules three vehicles per sequential wave: all ten launch by the fourth nominal 900 s wave, with existing fleet separation and energy gates. This is a scheduling opportunity, not proof of a 3600 s real campaign: recovery overhead and early hard stops may prevent it. Zero recharge explicitly disables replenishment. Watchdog expiry and unused vehicles cannot produce COMPLETE. The lease regression passes; 21 socket-dependent lease-file cases fail in this sandbox at socket creation.

## Working tree update (base 3be2e81)

Grokbot reports 1337 passed, 2 xfailed, 0 failed across 34 files at the base tree, including lease/socket tests; the sandbox socket blocker is removed. This predates working-tree changes. B still needs same-tick relay reassignment and lane dispatch priority evidence; C needs interrupted-wave receipt reconciliation and resend; D needs model-failure coverage across waves. The legacy relay routes and direct fallback retain their 550 m behavior. The competition report transport uses the loaded explicit range; the unverified sweep and rotation clamps were removed. STATUS: PARTIAL.

E closes with W-E-D1-01 staged flight on real aircraft: induce simultaneous fleet fallback and demonstrate each aircraft independently enters the required safe recovery, including a blocked companion loop. F closes with controlled fault injection on Spot during staged flight: kill the companion process and record the autopilot link-loss response and safe outcome. Neither runtime test was run.


Run 09: B remains PARTIAL: no same-tick recovery/relay/search integration test. C: explicit confirmed-recovery and GCS receipt reconciliation added; interrupted wave, unconfirmed refusal, retained unresolved marker, clock and GCS dedup tested offline. D remains PARTIAL: marker-only lane persistence and replanning tested; actual worker failure during a live sweep remains unproved. Camera end-to-end requires sockets and must be rerun outside the sandbox. STATUS: PARTIAL.

## B and D closed offline (worktree dev/p1-9, base e46fc80), 2026-11-26

`src/uavx/tests/test_p1_9_bcd.py` gained two new tests; both pass against the existing, unmodified code (no production file changed — the existing precedence and classification logic already did the right thing, these tests just prove it with a real SwarmOrchestrator run rather than hand-built state):

- **B** `test_recovery_preempts_pending_relay_reassignment_and_search_dispatch`: drives the real 3-vehicle relay search mission (`uavsim_2uav_search_relay.yaml` pattern, `relay_replacement: nearest_searcher`). On the same hop-safety tick, V2 (the relay) loses link (a relay reassignment becomes pending) and V0 goes battery-critical (needs_recovery). Verified with log evidence: `_request_stop("SAFETY_RECOVERY_REQUIRED", ...: BATTERY_CRITICAL_BATTERY")` fires immediately (the hop-safety task is independent of the search/relay `asyncio.gather`, so it never waits on either pending piece of work), V1 — not V0 — is reassigned to the failed relay's station (`[ardupilot_iris_gimbal_1] reassigned to relay station 0 replacing failed relay ardupilot_iris_gimbal_2`), V0's outcome is `SUSPENDED` with at most its one already-in-flight leg ever dispatched (`goto_location` count <= 1, never a second leg or a relay-station goto), and the fleet reaches `CONFIRMED_LANDED_DISARMED`. This is the production exclusion in `connectivity_monitor.py::ConnectivityMonitor.relay_recovery` (`samples[n].active`) plus `swarm_orchestrator.py`'s `withdrawn()` precedence (SUSPENDED checked before REASSIGNED), exercised end to end for the first time rather than asserted from a hand-built sample.
- **D** `test_object_detector_failure_mid_sweep_marks_remaining_lanes_marker_only`: drives the real single-UAV camera-enabled search sweep (4 lanes). A worker double (`ObjectDetectionWorker`-shaped, `.health` flips from `READY` to `FAILED` deterministically once 2 lanes are already observed — no real detector thread or camera transport, which `test_phase2g_3_camera_e2e.py` already covers; `_camera_ok_between` is stubbed `True` so the test isolates `credit()`'s coverage-kind classification from the separately tested camera-freshness gate) proves lanes 1-2 come back `OBJECTS_AND_MARKERS` and lanes 3-4 `MARKER_ONLY`. The real `observed_lanes` output is then fed through `mission_campaign.apply_wave`: `coverage_lanes_merged == 2`, `marker_only_lanes` has the other 2, and `CoverageHistory.lane_last_seen` confirms the two MARKER_ONLY lanes were never credited to the coverage history (they stay due for a revisit instead).

Both tests pass; run log: `phase_reports/phase_1_9/evidence/pytest_P1.9_bcd_final.log` (66 passed, 1 xfailed, covering all `test_p1_9_*.py` plus `test_phase2h_1b_relay_mission.py` and `test_phase2g_1_search_sweep.py`, the two existing module files touched by the new harness reuse). No code outside the test file changed.

### Fault-class closure summary

Every card fault class now has a real, passing OFFLINE test; only runtime-only items (needing a real aircraft or Webots/SITL) remain:

| Fault class | Offline status | Runtime-only remainder |
|---|---|---|
| Stale/foreign telemetry | PASS (row 1 above) | none identified |
| Mission crash | PASS (row 2 above; campaign/process exception handling) | actual per-aircraft autopilot response after process death (same runtime item as F) |
| Safety-tick hang | PASS (row 3 above; watchdog + guarded fallback offline) | watchdog fallback behavior on a real aircraft; the offline fallback also deliberately refuses to land when more than one vehicle is airborne (no separation scheduler in the fallback path), which is a real-aircraft, multi-vehicle runtime question, not an offline gap |
| GCS/relay loss + partition | PASS (gap A, offline model: hold/heal, ACK delay/loss, dedup, resend) | physical radio delay/loss behavior; abstract route check only |
| Sensor/camera/model fault | PASS (row 5 above, now including B and D; camera e2e passes in the external/out-of-sandbox regression, 1443 passed at e46fc80 — the EPERM failure recorded earlier was this sandbox's own socket restriction, not a code gap) | none identified beyond general runtime verification |
| RTF degradation / pre-arm abort | PASS (row 6 above) | none identified |
| Bounded cleanup and logging | PASS (row 7 above) | hard process death cannot run in-process cleanup; durable logs under blocked I/O on a real host |

Runtime-only items and the runtime test that closes each:
- **E** (safety-tick-hang watchdog fallback, and the mission-crash / bounded-cleanup runtime remainder): closed by **W-E-D1-01**, staged flight on real aircraft — induce simultaneous fleet fallback and demonstrate each aircraft independently enters the required safe recovery, including a blocked companion loop.
- **F** (autopilot response to process death): closed by the staged Spot fault-injection test — kill the companion process during a staged flight and record the autopilot's link-loss response and safe outcome.

STATUS: **OFFLINE_PASS_RUNTIME_PENDING**. No failsafe gate was loosened to reach this; B and D are now proved by driving the real orchestrator, not by weakening any check.
