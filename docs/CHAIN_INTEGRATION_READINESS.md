# Chain integration readiness

Status key: **VERIFIED** means read in code; **UNKNOWN** means not established by this review. References are repository-relative `file:function`. This is an integration map, not flight approval.

## 1. Strategy interface

**VERIFIED** `src/uavx/strategy/base.py:StrategyPlugin` defines pure `select_search_waypoints`, `allocate_tasks`, `order_verification`, and `propose_relay_roles` proposal hooks; plugins must not command aircraft. `src/uavx/strategy/registry.py:StrategyRegistry.get_strategy` instantiates registered factories; only lawnmower is registered by default. `src/uavx/strategy/lawnmower.py:LawnmowerStrategy.select_search_waypoints` wraps `SearchSweep.plan`. `src/uavx/swarm_orchestrator.py:SwarmOrchestrator.__init__` loads the configured strategy, but a repository search found no orchestrator invocation of any of the four hooks: all are proposal-only today, including search. Existing planning remains in `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._run_search_sweep` and `_plan_fleet_frame_routes`. **UNKNOWN** contract for validating and safely executing chain proposals.

## 2. Endurance and recovery estimates

**VERIFIED** Shared preflight `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._departure_budget_failures` calculates per-aircraft arm, climb, departure, return-to-hold, fan-in, landing, slack and queue costs. `src/uavx/flight/fanout_launch.py:normal_operation_budget` uses 75% of endurance minus 60 s; `planned_search_budget_s` subtracts fixed costs and queue wait. `recovery_queue_wait_s` estimates `(priority index // modeled wave size) * cycle`; preflight order is nominal layer/sysid, while live battery priority may reorder it. Predictive warnings are not themselves universal hard refusals; the caller's safety mode matters.

**VERIFIED** `src/uavx/flight/fleet_search_plan.py:endurance_breakdown` provides route-based shared flight and recovery costs. `src/uavx/swarm_orchestrator.py:max_airborne_for_reserve` sizes serial-recovery waves using the greater of configured reserve and critical RTH percentage; `_run_search_waves` further tests candidate departure budgets. In `_run_search_sweep`, non-wave live deadlines replace planned phase duration with elapsed simulation time; the fanout wave path calculates arm-to-now airtime, distance bound, landing allowance, modeled queue and the greater reserve plus fixed 60 s via `_wave_recovery_due`. Live battery/failsafe checks remain separate in `_hop_safety_tick`. These thresholds and clocks are not interchangeable.

## 3. Flight command path

**VERIFIED** `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._run_mission` invokes staged/fanout launch and search; `_takeoff_fanout`, `_fly_fanout_vehicle`, and `_run_search_sweep` execute the existing path. Fleet commands pass through `_dispatch`, which checks commandability and ownership, records delivery status, and calls the backend; returned commands do not prove arrival. `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._staged_live_guard` and `_hop_safety_tick` are among the independent live guards. **UNKNOWN** how chain transitions will be admitted through those gates.

## 4. Perception and reporting

**VERIFIED** `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._object_worker` optionally starts an off-loop sidecar object detector; model path and hash come from configuration. `src/uavx/reporting/service.py:DetectionReportingService.process_frame` processes frames, while `_handle_detection` and `_handle_object_detection` handle marker and object reports; object verification is separately configurable. `src/uavx/perception/aruco_detector.py:ArUcoDetector.detect_markers` decodes markers. `src/uavx/reporting/service.py:DetectionReportingService.tick` advances reporting. **UNKNOWN** whether a deployed model is YOLO11n: code reviewed selects a configured model, and a case-insensitive search of `src/uavx` and `config` did not establish that name. **UNKNOWN** chain-specific POI coverage and delivery guarantees.

## 5. Comms and relay

**VERIFIED** `src/uavx/relay/relay_manager.py:RelayManager.update_connectivity_graph`, `find_route_to_gcs`, and `route_packets_tick` maintain connectivity and route packets; buffering is supported by `enqueue_dtn_packet`. `src/uavx/swarm_orchestrator.py:SwarmOrchestrator.route_dtn_packets_and_process_acks` drives routing and acknowledgements. `_run_search_waves` explicitly chooses store-and-carry for multiple waves. **UNKNOWN** continuous 100 m link availability and multi-hop continuity during an ordered chain handover; packet routing or buffering alone does not prove either.

## 6. Recovery and recharge

**VERIFIED** `src/uavx/flight/fanout_recovery.py:plan_fanin` plans returns and `plan_recovery_wave` packs pads. `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._plan_recovery_release_wave` selects free official pads, considers parked aircraft, and requires separate leg safety checks; `_recover_fanout_search_tiered` executes recovery and `_confirm_fleet_recovery` checks landed/disarmed status. `src/uavx/mission_campaign.py:apply_wave`, `refresh_charge`, and `eligible` gate reuse on recovery outcome, retirement, turnaround, recharge timing and usable energy; `choose_wave` orders by usable energy, sorties and sysid, not a prescribed chain rotation. **UNKNOWN** whether a particular official recovery pad constitutes the required GCS landing for recharge; this must be established before reuse.

## 7. Mission termination

**VERIFIED** `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._run_mission` handles POI completion after communications flush, time ceilings and stop requests. `_run_search_waves` stops on failed recovery or stopped progression; `shutdown` and `_confirm_fleet_recovery` preserve recovery and can report unconfirmed recovery instead of success. `src/uavx/mission_campaign.py:evaluate` supplies campaign-level outcomes. **UNKNOWN** chain-specific completion criteria, including loss of continuous connectivity and rotation exhaustion.

## 8. Assumptions not to inherit

**VERIFIED** `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._run_search_waves` computes K, partitions the fleet, recovers each wave before the next and uses store-and-carry; `_departure_budget_failures` assigns per-drone queue positions. `_run_fleet_preflight` and `_plan_fanout_departure` plan existing holding/fan-in geometry, not a continuously occupied L. `_clear_previous_wave` and `_wait_wave_on_pad` encode wave transition checks; a wave-2 relaunch is not an ordered replacement proof. `src/uavx/mission_campaign.py:choose_wave` is energy-ranked, not fixed rotational order. These assumptions must be revalidated for 14 aircraft, continuous 100 m connectivity, 20 m separation and ordered recharge at GCS. **UNKNOWN** a specific production fleet-size-10 hard limit: the reviewed orchestrator describes fleet routes as 7–10 UAV, but that comment is not proof of a hard cap. `src/uavx/mission_campaign.py:CampaignConfig` defaults to ten marker IDs, which must not be mistaken for fleet sizing. Audit configuration, identity, route and pad limits for 14 before integration. Existing staged own-pad recovery and fan-in pad assignment must not be assumed to implement GCS-only recharge.

## 9. AI-06 recovery underestimate

**UNKNOWN** The reported UAV4 ~686 s actual versus ~527 s estimate is user-supplied; the run evidence and precise interval definitions were not verified here. **VERIFIED** The relevant preflight estimate is `src/uavx/swarm_orchestrator.py:SwarmOrchestrator._departure_budget_failures`, with `src/uavx/flight/fanout_launch.py:recovery_queue_wait_s` and `normal_operation_budget`; live wave prediction is `_run_search_sweep` / `_wave_recovery_due`. Plausible contributors, not established causes of this run, include nominal speed and fixed landing/slack, modeled concurrent pad packing and slot durations, priority reorder, and actual hold, clearance, retries or leg progress. Recovery execution and safety guards in `_recover_fanout_search_tiered` / `_fanout_recovery_leg_guard` can impose delays absent from a simple distance/speed estimate. Instrument comparable per-leg, queue and landing simulation-time distributions, use conservative measured upper bounds plus explicit margin, and update predictions from live elapsed progress; stop earlier when bounds are threatened. Retain or increase existing reserves and safety gates; do not trade them for the margin.

## 10. Top integration risks

1. **VERIFIED** Proposal hooks are not execution wiring; unsafe or ignored chain plans are possible without a validated adapter (`src/uavx/strategy/base.py:StrategyPlugin`, `src/uavx/swarm_orchestrator.py:SwarmOrchestrator.__init__`).
2. **UNKNOWN** Continuous connectivity through every rotation is unproved; existing waves can store and carry (`src/uavx/swarm_orchestrator.py:SwarmOrchestrator._run_search_waves`).
3. **VERIFIED** Modeled recovery slots and actual dynamic priority differ, threatening endurance forecasts (`src/uavx/swarm_orchestrator.py:SwarmOrchestrator._departure_budget_failures`, `_fanout_recovery_order`).
4. **UNKNOWN** Fourteen-aircraft geometry, 20 m separation, pad capacity and moving handovers have not been validated (`src/uavx/flight/fleet_search_plan.py:validate_routes`, `src/uavx/flight/fanout_recovery.py:plan_recovery_wave`).
5. **VERIFIED** Campaign selection and recharge are wave-oriented, not ordered GCS rotation (`src/uavx/mission_campaign.py:choose_wave`, `apply_wave`); **UNKNOWN** safe chain-specific termination and replacement policy.

## 11. Known pre-existing test failure

**UNKNOWN** User reports `src/uavx/tests/test_phase2g_1_search_sweep.py::test_two_vehicle_search_each_flies_only_its_own_strip_at_its_own_layer` as the one failure in a 28-pass/1-fail run. This review did not rerun it or independently verify the result.

## Integration status

**VERIFIED** The `l_chain` registry entry exposes pure opening-polyline and conservative recovery-deadline primitives. Selecting it for a mission fails before initialization: there is no chain flight executor. The closest production configuration specifies a 20 m direct GCS range and a GCS local altitude of 1.5 m, which cannot reach a 25 m AGL chain slot directly. The geometry primitive rejects this mismatch.

**UNKNOWN** Safe moving handovers, continuous connectivity during transitions, ordered pad recharge and redeployment, and full integrated mission performance. The primitives do not constitute a flight-ready integration; see `CHAIN_INTEGRATION_REPORT.md`.
