# P1.10 staged simulation plan

Stage A (3-UAV fan-out/search/fan-in smoke) is offline-ready: PENDING_ORCHESTRATOR_COMMIT (see
`phase_reports/phase_1/evidence/P1.10_RESULT.json`). Runtime (Spot) is still **NOT_RUN** — no
simulation has been launched by this document or by the scripts it names. Stage B (ten-UAV
official world) remains **refused** at the planner (`area too narrow for separated strips`); see
"Stage B" below for the quantitative reason and what would need to change. The generator's
official pad layout starts at (-606, -15) m with 6 m spacing, six pads per row and a second row
6 m west.

## Stage A — 3-UAV integration smoke

Config: `config/p1_10_smoke_minimal.yaml` (`search.fleet_frame_routes: true`,
`flight_backend.fleet_safety.departure: fanout`, `search_sweep.relays: 1`). Offline-proven
lifecycle: concurrent fan-out launch to 3 holding points -> validated shared-altitude (15 m,
the official UAVSim search-altitude floor) fleet-frame search routes (2 searchers, 1 relay,
2 real camera-footprint-spaced lanes per searcher strip) -> in-place ArUco confirmation at the
camera's nadir view (the perception stack's `verify_max_alt_m`/`confirm_frames` gate, not a
separate low-altitude descent in this fan-out mode) -> multi-hop report delivery to the GCS
through the on-station relay -> serial reverse fan-out (fan-in) recovery to the holding points,
then landing/disarm. Proven offline by:
`src/uavx/tests/test_p1_10_fanout_execution.py::test_fanout_search_smoke_kinematic` (both the
clean run and the mid-search battery-interrupt run) and
`src/uavx/tests/test_p1_10_fanout_planning.py::test_smoke_plan_relay_connectivity_is_full_and_lanes_are_real`
(100% planned-path relay connectivity for both searchers' complete hold-to-hold routes, 2 lanes
each - see the geometry derivation comment at the top of `config/p1_10_smoke_minimal.yaml`).

Runtime invocation (NOT YET RUN; precheck first):
```
MODE=precheck N_SPAWN=3 FLIGHT_ID=P1.10-3UAV-SMOKE-00 WAITN=60 bash ~/grokbot_runs/pipeline/flight_nf_p110.sh
MODE=flight   N_SPAWN=3 FLIGHT_ID=P1.10-3UAV-SMOKE-01 WAITN=600 bash ~/grokbot_runs/pipeline/flight_nf_p110.sh
```
(`~/grokbot_runs/pipeline/env_p110.sh`, `make_pins_p110.sh`; scene
`scenes/pushpak_test_scene_p1_10_smoke.json`, 3 planted ArUco markers inside the smoke
`search_sweep.extent`, must be copied to `${NF_GEN:-$W}/webots/scene/` on Spot before the flight
script's scene lookup resolves there — see the comment in `env_p110.sh`.)

Pass criteria (all required):
- `GATE`, `UP`, `READY`, all `FRAME_i` (i = 0, 1, 2) and `PAD_SPACING` steps exit 0.
- Fleet preflight passes: fan-out launch clears the 36.47 m launch-separation floor for all 3
  vehicles, and the fleet-frame search routes (`fanout_fleet_routes` in the safety timeline)
  validate at 22 m (`safety.min_separation_m` + 2x`position_error_m`).
- All 3 vehicles reach their holding points before search starts (`fanout_search_gate.passed`).
- Both searchers fly their full, real (nonzero-spacing) lane set; the relay reaches and holds its
  station (`search_result.relay.legs[...].outcome == 'ON_STATION'`).
- At least one planted marker is detected, confirmed (2 ArUco sightings) and reported; the report
  reaches the GCS through the relay within `safety.max_poi_reporting_latency_s` (10 s) of
  confirmation — `detection_to_gcs.reports_created >= 1` and a `GcsReceipt` with
  `evidence_received: true` in `mission/reporting/reporting_events.jsonl`.
- No `SEPARATION` safety event; fan-in (`fanout_recovery.status == 'COMPLETED'`,
  `recovery_status == 'CONFIRMED_LANDED_DISARMED'`) lands and disarms every vehicle in the
  reverse fan-out order, all back inside their holding-point clearance disks.
- `MISSION_EXIT` 0.

Abort criteria (any one): a `GATE`/`FRAME_i`/`PAD_SPACING`/`MANIFEST_READY` step fails; any
`SEPARATION`, geofence, link-failsafe or watchdog safety event; a vehicle fails to reach its
holding point or its station within `climb_timeout_wall_s`/`recovery_timeout_wall_s`; the relay
goes `OFF_STATION` during search; `MISSION_EXIT` not in `{0,2,4,6,7}` (left running — operator
must check `post_probe.json` before any further action, never re-launch over a live sim).

Expected wall time: ~2-3 min setup (accel cal 45 s + 20 s prearm probe + frame checks) plus the
mission itself. The smoke config's `mission.allotted_time_s` is 300 s (sim); with both searchers'
lane legs at ~20-29 sim-s each, fan-out, and the 3-deep serial fan-in queue (landing_s = 30 s per
the conservative estimate in `flight/fanout_launch.py`), the flown mission is on the order of
5-10 minutes wall time at real-time-or-faster RTF. `WAITN=600` (s, polled every 5 s) budgets for
that plus margin; a precheck-only run (`MODE=precheck`) is under 2 minutes.

## Stage B — ten-UAV official 1 km world: still refused, with the specific gap

`config/p1_10_ten_uav_1km.yaml` currently inherits its `search_sweep.extent` directly from the
P1.7 two-vehicle (1 searcher + 1 relay) derivation: `[-575, -525, -44, 44]` (50 m wide) with
`relays: 2`. With 10 vehicles and 2 relays that leaves 8 searchers sharing that 50 m width: each
strip is 50/8 = 6.25 m gross, below `safety.min_separation_m` (20 m) outright, so
`flight/search/frame_coverage.plan_lanes` refuses immediately
(`'area too narrow for separated strips'` -
`test_p1_10_fanout_planning.py::test_ten_vehicle_current_extent_is_refused_after_fanout_proof`).
This extent was never rescaled for 8 searchers; it is not a close call.

Rescaling it is not a one-line extent edit. Two numbers that do not change (organizer limits,
per the hard rules this phase runs under) bound what is reachable:
- Clearing the width floor alone (`plan_lanes`'s hard `width >= min_separation_m` check, plus
  enough net width per strip for the plan to keep any lane at all) needs roughly
  8 x (20 + 22) =~ 336 m of total x-extent at a bare minimum - before asking for the 2
  real lanes/strip the smoke config proved, which would need roughly 8 x 78 =~ 624 m (see the
  per-strip arithmetic in `config/p1_10_smoke_minimal.yaml`'s geometry comment).
- A 300-600+ m wide searcher fan, even with `search_sweep.relays: 2` (one more chain hop than
  Stage A's single relay, each hop capped at `comms.max_range_m` x `relay_safety_margin`, with
  the first hop additionally capped at `gcs.comm_range_m` x the same margin), still has to keep
  EVERY searcher's full route within that chain's reach of the GCS. A wide, short fan does not
  dodge this by choosing the chain's direction: reach from any one relay station is a radius
  (Pythagorean in x and y both), not an axis-aligned budget, exactly as the smoke config's own
  box-vs-reach derivation shows for 2 searchers. Whether an 8-searcher fan can be covered by a
  2-hop chain within the official geofence at all, or needs more relays (fewer searchers per
  wave), more hops, or multiple waves, is not yet established and is the real Stage B blocker -
  not the extent number by itself.

Stage B remains not ready: no extent, hold-point layout or relay count for 10 vehicles has been
proven to pass the fleet-frame-routes gate, let alone with full planned-path connectivity. Until
that proof exists, apply Stage A's pass/abort criteria and additionally show, before any launch
command is written here, a ten-vehicle plan budget, relay connectivity (per searcher, not just
"a relay exists") and interrupted-return validation - the same offline proof pattern Stage A now
has, scaled up and re-verified, never assumed from the 3-UAV result.

## Final acceptance

Final P1.10 acceptance (beyond Stage A/B passing) also requires P1.5, P1.7, P1.8 and P1.9 passes.
Stage A may precede them once its own prerequisites pass; it does not substitute for them.

Before either stage: an operator must prepare pinned binaries and configuration (exact commit in
`env_p110.sh`'s `NF_MISSION_COMMIT`, currently `PIN_ME` - the orchestrator pins this when the
mission checkout commit is known), acquire the exclusive slot (`grokbot-p110` in
`MISSION_NEEDS_SPOT`), perform the busy check and flight gates, and use the cleanup trap and
evidence directory the scripts already implement
(`~/grokbot_runs/pipeline/env_p110.sh`, `flight_nf_p110.sh`, `make_pins_p110.sh`). No command in
this document has been run; none should be mistaken for a validated launch record until
`phase_reports/phase_1/evidence/P1.10_RESULT.json` says `stage_a_smoke.ready_for_sim: true` AND a
real Spot run's evidence directory exists under `~/grokbot_runs/evidence/p1_10_smoke/`.

## Offline integration status

The fan-out constructor rejects the explicitly requested fleet-route and low-altitude
verification combination (closing a bypass of the existing planner gate) and cannot bypass the
`fleet_frame_routes`/`low_alt_verification` gate; both stay enforced with regression tests. The
fan-out -> holding-point fleet-frame search -> fan-in recovery lifecycle is implemented and
offline-tested for 3 vehicles (Stage A); it has not been proven at 10 vehicles (Stage B). The
smallest safe Stage B change cannot yet be established without that proof (see "Stage B" above).
