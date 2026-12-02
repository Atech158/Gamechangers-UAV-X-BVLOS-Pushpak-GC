#!/usr/bin/env python3
"""Generate FINAL_METRICS.json/.md from values read out of logged evidence (2 Dec 2026). No values invented."""
import json, os
H = os.path.expanduser("~")
A = dict(cls="A", label="ASEE strategy evaluation (research model, SYNTHETIC perception, nominal)", run="GCSEQ:nominal_official:screening:230100 (ordered_rotation_continuation_extra, rules 5fdd68a64de3c463)",
         commit="ASEE workspace ~/pushpak-asee-complete (not a git commit of mission code)",
         ev=f"{H}/pushpak-asee-complete/reports/l_shape_opening_20261201/ordered_rotation_continuation_extra_results.json (+ ORDERED_ROTATION_STRATEGY.md)")
B = dict(cls="B", label="Lightweight production-controller sim (OFFLINE SYNTHETIC, not SITL/Webots acceptance)", run="lightsim run24_9fcb36f_full",
         commit="9fcb36f", ev=f"{H}/grokbot_runs/pipeline/logs/lightsim/run24_9fcb36f_full/{{summary.json,flight_summary.json}}")
Bf = dict(B, run="lightsim fix2_aa6f4aa (rolling-recharge WIP, dev branch)", commit="aa6f4aa", ev=f"{H}/grokbot_runs/pipeline/logs/lightsim/fix2_aa6f4aa.out + fix2_aa6f4aa/flight_summary.json")
Bp = dict(B, run="panel lightsim run_expiry (disturbance injection, 14 UAV)", commit="088146b (test/panel-on-ai-strategy)", ev=f"{H}/grokbot_runs/panel/PANEL_TEST_ON_CURRENT.md; ~/grokbot_runs/panel_test/run_expiry/")
C = dict(cls="C", label="Webots + ArduPilot SITL flight (genuine full-physics)", run="UAVSIM-LCHAIN-01 RUN23 (mission dir run_022_20261202_205210_IST, 14 UAV, 20:52-21:41 IST 2 Dec)",
         commit="e478ef5 (dev/ai-strategy)", ev=f"{H}/grokbot_runs/pipeline/logs/UAVSIM-LCHAIN-01/run23/mission_metrics.json (+ mission_console.log, run_022_*/fleet_telemetry, metrics_RUN23.json)")
def r(src, value, method, scenario="baseline"):
    return dict(evidence_class=src["cls"], class_label=src["label"], run_id=src["run"], source_commit=src["commit"], evidence_path=src["ev"], scenario=scenario, value=value, method=method)
NE = "NOT EVALUATED"
M = {}
M["1_mission_completion_rate_pct"] = [
 r(A, "10/10 synthetic POIs received on time = 100%; evaluator overall success=False (coverage_complete failed)", "result.poi_received/poi_total; result.success, result.failures"),
 r(B, NE, "flight_summary.mission_completion_rate_pct=null (0/0 POIs configured)"),
 r(C, NE, "mission_metrics.mission_completion_rate_pct=null; completed_pois 0 / total_pois 0 (no POI list in config); termination CHAIN_RELAUNCH_FAILED")]
M["2_mission_completion_time_s"] = [
 r(A, "3468.5 s (end_reason COMPLETED, all 14 grounded)", "result.t_end"),
 r(B, "Not completed: terminated CHAIN_RELAUNCH_FAILED at 5416.6 sim-s", "summary.simulated_s, termination_reason"),
 r(Bf, "Not completed: terminated CHAIN_RELAUNCH_FAILED at 2325.6 sim-s", "summary.simulated_s"),
 r(C, "Not completed: terminated CHAIN_RELAUNCH_FAILED; elapsed 2944.774 s (wall_clock_duration_s), sim_mission_duration_s 2037.453 s, RTF mean 0.692", "mission_metrics fields as logged")]
M["3_priority_weighted_score"] = [r(A, NE, "no priority-weighted score field in ASEE result"), r(B, NE, "priority_weighted_score=null"), r(C, NE, "priority_weighted_score=null (N/A, no POIs)")]
M["4_packet_delivery_ratio_pct"] = [
 r(A, NE + " as packet PDR (POI report receipt 10/10 = 100%)", "result.poi_received/poi_detected"),
 r(B, NE, "packet_delivery_status=UNDEFINED_NO_PACKETS"),
 r(C, NE, "total_packets_generated=0 -> packet_delivery_status UNDEFINED_NO_PACKETS")]
M["5_communication_latency_ms"] = [
 r(A, "POI detection->GCS receipt: mean 1045 ms, max 1500 ms", "result.latency_det_to_rx_mean/max x1000"),
 r(B, NE, "0 packets; no reports"),
 r(C, "DTN hop latency NOT EVALUATED (0 packets; logged 0.00 ms is a no-data default). Detection-to-GCS report latency: mean 32,926 ms, max 95,703 ms; 2/8 within 10 s deadline, 6 LATE (hop model, bandwidth assumed)", "detection_to_gcs.latency_mean_s/latency_max_s/status_counts x1000")]
M["6_connectivity_availability_pct"] = [
 r(A, "100% (fleet_uptime_frac 1.0, min individual uptime 1.0, 0 interruption events)", "result.fleet_uptime_frac, indiv_uptime_min"),
 r(B, NE, "lightsim has no RF link model output used for availability"),
 r(C, "100.0% for each of 14 UAVs (MAVLink GCS/companion link only; mesh relay graph NOT EVALUATED)", "per UAV: telemetry samples after first heartbeat with heartbeat_age_s <= 5.0 s / samples (run_metrics.py -> metrics_RUN23.json)")]
M["7_communication_downtime_s"] = [r(A, "0.0 s", "result.fleet_downtime_s"), r(B, "0.0 s (logged; no link model)", "comms_downtime_s"), r(C, "0.0 s (logged; 0 link-lost events, no link disturbance injected)", "comms_downtime_s; console count 'link lost'=0")]
M["8_relay_reallocations"] = [r(A, NE, "no field"), r(B, "0", "relay_reallocations"), r(C, "0 (no failures to trigger reallocation; active_relays_count 0)", "relay_reallocations")]
M["9_recovery_time_s"] = [
 r(A, NE, "no failure injected in reference run"), r(C, NE, "total_failure_events=0, so average_recovery_time_s=0.0 is a no-data default"),
 r(Bp, "Disturbance clearance (not node recovery): PACKET_LOSS 60 s -> COMPLETED 60.2 s after apply; COMMS_OUTAGE 30 s -> COMPLETED 30.2 s after apply", "completed_time_s - applied_time_s from panel API", scenario="disturbance")]
M["10_network_reconfiguration_efficiency"] = [r(A, NE, "-"), r(B, NE, "-"), r(C, NE, "no reconfiguration events")]
M["11_performance_after_uav_link_failures"] = [
 r(A, NE, "reference run is nominal (no disturbance)"),
 r(C, NE, "no disturbance injected in RUN23"),
 r(Bp, "EMERGENCY_TASK dispatched to UAV1 at T+903.6 s; PACKET_LOSS (50%/60 s, UAV5) and COMMS_OUTAGE (30 s, 28 links) applied and expired; UAV_FAILURE (UAV5, T+1317.6 s) -> full-fleet recall DISTURBANCE_FAILURE (known limitation), all landed own pad, 0 safety stops, min sep 42.1 m; 7/14 had launched", "panel injector results + summary", scenario="disturbance")]
M["12_collision_count"] = [r(A, "0 (collision_events 0, crashes 0, separation_events 0)", "evaluator trajectory"), r(B, "0 (no safety violations; run24)", "total_safety_violations"), r(C, "0 (collision_risks 0; but safety_compliance=UNVERIFIED because speed_samples_evaluated=0)", "mission_metrics collision_risks / safety summary")]
M["13_min_inter_uav_separation_m"] = [r(A, "20.567 m (limit 20 m)", "result.min_separation_m"), r(B, "42.05 m (run24); 22.89 m (fix2_aa6f4aa)", "summary.min_pairwise_airborne_3d.distance_m"), r(C, "30.51 m (limit 20 m)", "min_inter_uav_separation_m")]
M["14_area_coverage_pct"] = [
 r(A, "95.495% (38,198/40,000 5 m cells; NE corner 0%)", "result.cells_covered/cells_total"),
 r(B, "2.37% (5,916/250,000 2 m cells)", "search_coverage.fraction_observed"),
 r(Bf, "8.10% (fix2_aa6f4aa, WIP)", "search_coverage.fraction_observed"),
 r(C, "2.65% (6,627/250,000 2 m cells; 13,224 accepted frames)", "frame_coverage.cells_observed/cells_total from logged accepted camera footprints")]
M["15_unique_pois_detected_verified_reported"] = [
 r(A, "SYNTHETIC: 10 detected / 0 verified (no confirmation stage) / 10 reported on time; 5 false reports", "result.poi_detected, poi_verified, poi_on_time, false_reports"),
 r(B, "0 / 0 / 0", "pois_reported=[]"),
 r(C, "8 object reports with verified evidence delivered to GCS (1 duplicate report); camera 'detections' counter 0; unique ground-truth POIs NOT EVALUATED (no POI list, no hidden ground truth used)", "detection_to_gcs.reports_created, duplicate_reports; camera.detections")]
M["16_uavs_safely_recovered"] = [
 r(A, "14/14 (not_recovered 0, unsafe_landings 0)", "result.not_recovered"),
 r(B, "14/14 landed on own pad (run24, fix2)", "recovery_by_vehicle, all_landed_own_pad"),
 r(C, "14/14 ended LANDED/DISARMED at own pads (final telemetry within ~0.2 m of pad). 13 via mission fan-in; UAV11 isolated after autopilot NATIVE_RTL/OPERATOR_TAKEOVER in SEARCH, disarmed at its pad 21:41:14 IST. Console: 'Recovery confirmed: every vehicle landed and disarmed.' Caveat: post-mission rtl_seq_run23.log (21:44 IST teardown) records a manual disarm step for SITL id 11; safety_compliance UNVERIFIED.", "final row per fleet_telemetry CSV + mission_console.log")]
M["17_battery_failsafe_count"] = [
 r(A, "0 (reserve_events 0, endurance_events 0)", "evaluator"),
 r(B, "0 (run24, fix2)", "battery_rth_events; battery_critical_rth_count"),
 r(dict(B, run="lightsim diag_ceiling_46a0775 (diagnostic only, not a candidate)", commit="46a0775", ev=f"{H}/grokbot_runs/pipeline/logs/lightsim/diag_ceiling_46a0775.out"), "9 battery RTH + critical events (UAV5-13); fast-launch ceiling diagnostic, rejected", "safety_events/battery_critical_rth_count"),
 r(C, "0 (battery_critical_rth_count 0, battery_critical_events 0; ArduPilot BATT_FS_*_ACT=0, companion monitor)", "mission_metrics")]
out = {"generated": "2026-12-02 IST", "notes": [
 "Class A = ASEE research simulator with synthetic perception; Class B = lightweight sim of production controller, OFFLINE SYNTHETIC; Class C = Webots+ArduPilot SITL, the only full-physics evidence.",
 "Strongest chain Webots evidence = RUN23 at e478ef5. Submission source 9fcb36f was NOT flown in Webots (RUN24 held); it was evaluated in lightsim only.",
 "No disturbance was injected in any Webots chain run; disturbance results exist only in lightsim panel tests (088146b).",
 "Non-chain reference (lawnmower, Webots): STAGEB-16B db50b89 100% of 13,200 m2 strip = 1.32% of 1 km2, 0 POIs; UAVSIM-AI-06 4c00f9d 23.82% coverage, 58 reports all LATE; LAWNMOWER-FINAL-01 fe0d75d 1.32%, 0 POIs (see ~/grokbot_runs/submission/lawnmower/STATUS.md)."],
 "metrics": M}
json.dump(out, open(os.path.join(H, "grokbot_runs/submission/FINAL_METRICS.json"), "w"), indent=1)
md = ["# PUSHPAK UAV-X BVLOS — FINAL METRICS (generated 2 Dec 2026, IST)", "", "Evidence classes: **A** ASEE strategy evaluation (synthetic) · **B** lightweight production-controller sim (OFFLINE SYNTHETIC) · **C** Webots + ArduPilot SITL (genuine). Values copied from logs; anything not measured is NOT EVALUATED.", ""]
md += ["- " + n for n in out["notes"]] + [""]
md += ["| Metric | Class | Scenario | Value | Run ID | Commit | Method |", "|---|---|---|---|---|---|---|"]
for k, rows in M.items():
    for x in rows:
        md.append(f"| {k} | {x['evidence_class']} | {x['scenario']} | {x['value']} | {x['run_id']} | {x['source_commit']} | {x['method']} |")
md += ["", "## Evidence paths (on techfest-main)", ""]
seen = set()
for rows in M.values():
    for x in rows:
        if x["evidence_path"] not in seen:
            seen.add(x["evidence_path"]); md.append(f"- [{x['evidence_class']}] {x['run_id']}: `{x['evidence_path']}`")
open(os.path.join(H, "grokbot_runs/submission/FINAL_METRICS.md"), "w").write("\n".join(md) + "\n")
print("ok", len(M))
