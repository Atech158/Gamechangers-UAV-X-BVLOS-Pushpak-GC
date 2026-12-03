# Disturbance integration handoff

This layer is isolated and is to be wired by the scheduler owner after its acceptance. It emits requests only; it does not command aircraft or mutate controller state. The existing controller retains ownership of arbitration, dispatch, and safety. Controller safety gates always win over supervisor requests.

## Controller port

`RecoveryRequest` contains event ID, stable request ID, kind, target, reason, evidence references and creation timestamp. `MissionControllerPort.submit_request` returns a `Decision` with accepted, rejected or deferred status and evidence references. Later `ControllerResult` observations carry the request ID, accepted/rejected/deferred/completed/failed status, evidence, completion details, and optional measured mission impact. A request ID is submitted once; asynchronous updates use the same ID. The first accepted decision/result sets response time. Rejection or deferral alone is not recovery. The controller must supply the evidence details required for each outcome.

Suggested owner mappings, subject to scheduler review:

- `REASSIGN_TASKS`: existing failure declaration and role/task reallocation around `swarm_orchestrator.py:5379` and `:5399`.
- `REPLACE_RELAY_OR_REROUTE`: existing connectivity monitoring and relay replacement/routing near `:7021`.
- `BUFFER_AND_RETRY_REPORTS`: existing reporting/link and relay DTN buffering, retry and acknowledgement paths.
- `PRIORITISE_EMERGENCY_TASK`: existing planner priority/preemption path, invoked only from verified, autonomy-visible information.
- `REQUEST_SAFE_TERMINATION`: existing controller safety stop and recovery paths around `:7234` and `:7500`, subject to all existing safety gates.

These are integration candidates, not new direct calls from the supervisor. Controller completion must describe actual results, not just dispatch. Outage recovery requires restored connectivity and delivered/acknowledged buffered reports; emergency recovery requires verified perception, GCS receipt/ACK and controller task completion. A mission-stopped safety outcome is `SAFE_TERMINATED`, not `RECOVERED`.

## Observation feed and ownership

Line references are to the current `src/uavx/swarm_orchestrator.py` and must be rechecked by the owner when wiring:

- Construct the supervisor and controller adapter alongside existing components around lines 671–696.
- Feed observed heartbeat freshness around line 5349 and `_declare_uav_failure`; do not feed injector-set failed flags as independent detection.
- Feed link/connectivity and measured windowed PDR around line 7021 and the mission loop around 8230. Supply reporting perception/verification and GCS receipt/ACK from actual callbacks in `reporting/service.py` and `reporting/link.py`.
- Feed safety stop and confirmed fleet recovery outcomes around lines 7234 and 7500. Flush event records alongside finalization around line 9307. Verify equivalent paths for every scheduler/mission mode.

The legacy scheduled dynamic POI path at `swarm_orchestrator.py:8194-8211` passes coordinates directly to the planner. The owner must close this truth-leak path for hidden simulator targets: appearance and hidden coordinates remain evaluator/sensor-side, and autonomy gets only perception-derived or explicitly operator-provided information. The manager rejects emergency coordinates without `operator_known_location` provenance. Existing injection flags and injection completion are not detection or recovery evidence.

## Records and clocks

`EventRecord` snapshots contain event ID, type, target, origin, clock domain, injection/detection/response/recovery timestamps, recovery status, mission impact and its missing-data reason, evidence references, transition history, and latency values with missing-data reasons. Impact comes only from `ControllerResult.mission_impact`. Detection latency is detection minus injection; response latency is first acceptance minus detection; recovery latency is terminal outcome minus detection. Missing or out-of-order endpoints yield null; supervisor transitions reject cross-domain timestamps. Timestamps must be actual observations in the declared clock domain, never fabricated. A terminal timestamp records the terminal status and does not imply successful recovery.

`EvaluatorInjectionRegistry` keeps hidden truth and injection parameters evaluator-side and exports JSON joining metadata with supervisor outcomes by event ID. Its caller supplies the injection timestamp; it is not inferred from manager application time. Do not expose the evaluator report or registry to the controller or autonomy. Simultaneous injections of the same type and target are debounced into the first active supervisor event; subsequent injection metadata therefore may have no separate outcome. Observed events without injection metadata are included in the report.

Defaults: three stale heartbeat samples following a previously fresh sample; two down link samples; PDR threshold 0.8 with at least 10 generated packets and recovery hysteresis 0.1; zero generated packets means unavailable; 120 seconds per disturbance type. Timeouts are configurable per type.

## Live validation

Offline mocks do not establish actual simulator or flight behavior. After owner integration, validate on live SITL all mission paths: independent heartbeat failure detection and task/relay reassignment; real connectivity and report buffering/ACK across outages and packet loss; measured PDR windows; perception-to-verification-to-GCS ACK and emergency completion without truth exposure; controller rejection/deferral and safety precedence; clock-domain alignment, event evidence, timeouts and safe termination. The existing logical relay overrides are not proof of physical MAVLink or radio failure.

### Lightweight simulator observation feed

Run with a JSON scenario, for example:

```sh
python3 scripts/disturbance_lightsim_run.py --num-uavs 3 --max-sim-s 600 --out /tmp/dist_run --disturbances /tmp/dist_scenario.json
```

The scenario is a JSON list such as `[{"event_id":"f1","type":"UAV_FAILURE","target":"UAV_1","at_s":200},{"event_id":"c1","type":"COMMS_OUTAGE","target":"UAV_2","at_s":300,"duration_s":60}]`. `UAV_1` etc. alias the sorted lightsim vehicle names; actual names also work. Packet loss uses `loss_rate` and `duration_s`. An emergency target must match an ID in the camera-only `--pois` file; it appears at `at_s` and its coordinates are never passed to the planner. A fresh output directory is required. The runner emits observations, evaluator injections, live deferred requests, and checker events, summary and evaluator report. The checker can also replay a feed independently with `python3 scripts/disturbance_lightsim_check.py OUT` after moving its three output files.

Heartbeat observations use backend `rx_age_s`; links use the relay graph when populated, otherwise the simulator range model (including relay overrides), labelled in each observation. PDR uses actual relay packet counter deltas over a 30-second window when meaningful; delayed deliveries crossing that window are omitted. There is no fabricated perception, acknowledgement or traffic evidence; the current adapter does not export reporting callbacks, and MockRadio is not connected to this runner. Consequently packet loss and emergency detection may have no observations, and deferred requests cannot establish recovery or mission impact. The simulator may terminate before scheduled injections, or exceed its virtual limit while recovering; inspect its summary as well as the evaluator report.
