# P1.7 GCS link: offline preparation

Verdict: PARTIAL; runtime NOT_RUN; acceptance NOT_DEMONSTRATED (offline model only, no simulator); **ready_for_sim:
true** (same convention as the P1.6 report: the documented software blockers below are closed with passing
offline tests; runtime still has not been attempted). This is not a flight PASS and not flight authorization.
Source HEAD `4d0a8f1a992753f991bccc7b0dd499145cf245d4`, branch `dev/p1.7-1km`. The working tree is **dirty**: this
update (link.py, competition.py, config.py, swarm_orchestrator.py, the P1.7 yaml comment, two peer test fixes, and
a new focused test file) is uncommitted, left for review per instructions.

## What changed since the last PARTIAL (2ec7c9d)

The prior report listed five blockers. Four are closed in this update with code + passing offline tests; one
(direct-GCS radius in this specific 1 km flyable config) is intentionally left open with a documented reason,
because closing it naively would create a worse, silent bug elsewhere. Details:

1. **Direct-GCS rule vs inter-UAV R_COMM — capability implemented and tested, not yet dialled into this config.**
   `uavx.reporting.link.ReportLinkConfig` now has an explicit `gcs_range_m` field (defaults to `None`, i.e. equal
   to `max_range_m`, so every existing caller's behaviour is unchanged). `ReportLink._graph()`/`_limit_for()`
   apply that tighter radius to any link touching the GCS node and `max_range_m` (R_COMM) to every other hop, in
   routing, transfer completion, and the greedy store-and-carry fallback alike. `uavx.config.GCSConfig.comm_range_m`
   is a pre-existing, now clearly documented field defaulted to a new `DIRECT_GCS_RANGE_M = 20.0` (the organizer
   meeting-REPORTED 20 m direct radius; written confirmation still pending) instead of the old default that
   silently equalled R_COMM (100 m). `uavx.competition.apply_evaluation_params` no longer overwrites
   `mission.gcs.comm_range_m` from `R_COMM` — no known evaluation-file field defines the direct-GCS radius
   separately, so it is left at whatever the mission configured; a new `gcs_direct_range_findings()` reports
   when a mission's value differs from the 20 m clarification, the same pattern as the existing
   `clarification_findings()` for R_COMM. Proven in `test_p1_7_multihop_gcs_link.py::test_direct_gcs_radius_is_a_separate_tighter_cutoff_than_uav_to_uav_r_comm`
   (a UAV at 82 m from the GCS — inside R_COMM=100 m, outside a configured 20 m GCS radius — cannot deliver
   directly, but the same 82 m is a valid *UAV-UAV* hop once a relay sits within 20 m of the GCS) and
   `test_gcs_range_defaults_to_max_range_when_not_configured_separately` (back-compat).

   **Left open for this specific 1 km config**: `config/p1_7_multihop_1km.yaml`'s `gcs.comm_range_m` is still
   `100.0`, equal to R_COMM, with a comment explaining why. `flight/relay_plan.py`'s `chain_stations` places every
   relay station — including the one nearest the GCS — using one shared `comm_range_m` for the whole chain; it
   has no GCS-specific cutoff. Tightening only `gcs.comm_range_m` in this flyable config, without also teaching
   the relay planner about the separate radius, would make the planner accept a relay station the reporting layer
   would then reject on its final hop to the GCS — a planning/execution mismatch, which is a worse bug than the
   conflation it would "fix". This is a genuine remaining blocker to flying the *tighter* radius in this config
   (not to the capability itself, which is implemented and tested); see Remaining blockers below.

2. **Actual GCS ACK — now hop-traced.** `ReportLink._acknowledge()` no longer credits an ACK as soon as a reverse
   route merely exists; it queues a real `_Message(kind="ACK")` at the GCS, destined for the source UAV, which
   must then travel the same hop-by-hop machinery (range/loss/failed-node rules, simulated transfer time) via a
   new point-to-point Dijkstra (`ReportLink._point_to_point_route`, independent of `RelayManager`'s GCS-only
   router). `stats()["acknowledged"]` and `self._acked[packet_id]` are only set in `_ack_delivered()`, on actual
   arrival — never on send. An isolated or permanently-disconnected reverse path means the ACK is never credited;
   it is a single attempt, not retried (undocumented retries were judged out of scope; see Remaining blockers).
   ACK hops are tracked in separate counters (`ack_hops`, `ack_hop_aborts`, `ack_lost_in_transit`,
   `ack_range_violations`, `ack_store_and_carry_ticks`) so they can never be mistaken for, or inflate, the
   report/evidence hop evidence this card is about (`self.hops` is unchanged and still exactly REPORT+EVIDENCE
   hops — verified in `test_ack_is_hop_traced_and_tracked_separately_from_report_evidence`). An isolated-ACK case
   (`test_isolated_ack_fails_honestly_even_though_the_report_itself_is_compliant`) confirms the report itself
   still correctly reports `WITHIN_DEADLINE` while the ACK honestly stays at 0.

3. **Store-forward** was already implemented (a message with no live route to the GCS moves to a closer carrier,
   never crediting delivery until actual GCS receipt) and is now additionally covered by a P1.7-focused test
   (`test_store_and_forward_survives_a_missing_relay_without_crediting_early`) that also exercises a relay
   disappearing (`failed_nodes`) mid-carry and later resuming.

4. **Legacy RelayManager packet path separation.** `RelayManager.route_packets_tick`/`generate_poi_packets`/
   `SwarmPacket` (the 550 m relay exception, synthetic end-to-end ACKs) is a separate, older data-mule pipeline
   used elsewhere in `swarm_orchestrator.py` for generic PoI survey packets; `DetectionReportingService` /
   `ReportLink` / `GcsReportReceiver` (this card's path) never calls it. A new test,
   `test_card_evidence_path_is_reportlink_not_the_legacy_relay_packet_queue`, asserts that a successful
   marker-evidence delivery through `ReportLink` leaves `RelayManager.pending_packets`, `.delivered_packets` and
   `.gcs_acked_packet_ids` untouched, so that pipeline's output can never be mistaken for this card's evidence.
   `ReportLink` reuses `RelayManager` only for its graph router (`find_route_to_gcs`, `link_overrides`,
   `failed_nodes`), and always passes an explicit `max_range_m`, so the router's own 550 m legacy branch (which
   only triggers when `max_range_m=None`) is never reached from this path — unchanged from the prior report, now
   with a test proving it.

5. **Offline unit tests.** New file `src/uavx/tests/test_p1_7_multihop_gcs_link.py` (10 tests): one hop, multiple
   hops, an isolated/out-of-range link FAILing honestly (never falsely credited), a late packet FAILing honestly,
   store-and-forward surviving a missing relay without early credit, the direct-GCS-vs-R_COMM cutoff, back-compat
   when `gcs_range_m` is unset, the hop-traced ACK (including its separate counters), an isolated ACK FAILing
   honestly while the report itself stays compliant, and the legacy-path separation check. All pass.

6. **Two peer-owned tests updated.** `test_phase1_3_fleet.py::test_evaluation_parameters_change_track_refusal_and_ranges`
   and `test_phase2e_targets_and_integration.py::test_evaluation_values_reach_the_mission_and_leave_speed_alone`
   asserted the old conflated behaviour (`mission.gcs.comm_range_m` tracking `R_COMM`). Updated to assert the
   corrected, de-conflated behaviour instead of the bug description in blocker 1; this is the smallest change that
   keeps them accurate after the fix in `uavx.competition.apply_evaluation_params`.

## Offline tests

251 passed (targeted set below); exact command and output in `evidence/P1.7_offline_tests.txt`:
`PYTHONPATH=/home/azureuser/uavx-wt-p1.7-1km/src:/home/azureuser/uavx-wt-p1.7-1km /home/azureuser/uavx-env/bin/python
-m pytest -q src/uavx/tests/test_p1_7_1km_config.py src/uavx/tests/test_p1_7_multihop_gcs_link.py
src/uavx/tests/test_phase2e_reporting.py src/uavx/tests/test_phase2h_1_relay_plan.py
src/uavx/tests/test_phase1_3_fleet.py src/uavx/tests/test_phase1_2_perception.py
src/uavx/tests/test_phase2e_targets_and_integration.py src/uavx/tests/test_phase2d_fix_competition.py`.
A broader sweep of `src/uavx/tests` was also run for regression; the only failure observed
(`test_phase1_1_first_flight.py::test_climb_supervision_fault_interrupts_the_climb_then_recovers`) is a climb/
takeoff-supervision fault-recovery test unrelated to reporting, relay routing or competition config — this change
touches none of that code path (its only edit to `swarm_orchestrator.py` is one added keyword argument inside
`_start_detection_reporting`'s `ReportLinkConfig(...)` construction). No simulator or vehicle was started.

## Remaining blockers (honest, not forced to PASS)

- `flight/relay_plan.py`'s `chain_stations` has no GCS-specific range cutoff, so `config/p1_7_multihop_1km.yaml`'s
  `gcs.comm_range_m` is deliberately still `100.0` (equal to R_COMM), not the clarified `20.0`. The *capability* to
  enforce a separate, tighter direct-GCS radius is implemented in `ReportLink` and proven by test; wiring a
  tighter value into this flyable config safely needs the relay planner to place the GCS-facing station within
  that tighter radius too, which is out of this update's scope.
- The ACK is a single attempt with no retry: if lost in transit (loss, disconnection, a failed relay), the source
  never learns the GCS already has the report. This does not affect the 10 s deadline compliance measurement
  (which is independent of ACK, per `evaluate_report`/`GcsReceipt`), but it is a known gap if ACK reliability
  itself is ever scored.
- The written organizer clarification for the direct-GCS 20 m radius is still pending (meeting-REPORTED only, per
  `reference_original_kit/context/COMPETITION_RULES.md`); `CLARIFIED_DIRECT_GCS_RANGE_M`/`DIRECT_GCS_RANGE_M` and
  `gcs_direct_range_findings()` surface any mismatch rather than silently enforcing it.
- The card's referenced `policies/AGENT_CONSTITUTION.md`, `context/RECENT_2026_11_25_HANDOFF.md`,
  `policies/DECISION_AUTHORITY.md` and `schemas/phase_result.schema.json` are still absent from this worktree (as
  in the prior report); this `RESULT.json` is hand-shaped to match the schema's documented fields, not validated
  against it.
- Flight additionally requires the card's run-specific authorization, watchdog and pinned binary/config, and
  actual Webots/UAVSim runtime validation. No simulator, vehicle, dataset ground truth or organizer world file was
  touched by this update.

No dataset ground truth was imported. No t166u preflight flags were changed beyond what the prior report already
disabled, in this phase's yaml only; code defaults remain ON.
