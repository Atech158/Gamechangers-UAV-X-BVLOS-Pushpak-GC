# First Autonomous Search Flight: Acceptance Checklist (1 UAV)

For `RUNBOOK_2G_LIVE_SEARCH_1UAV.md` revision 2. Tick only with the evidence named.
- **Any unticked item before arming means: do not arm.** That is items 1–5; the run goes to NEVER-ARMED cleanup.
- **Any failure after arming** goes to the runbook's §10/§11 handling.

| # | Item | Pass condition | Evidence (in `$RUN`) | Before arming? |
|---|---|---|---|---|
| 1 | **Valid camera stream** | G3 checker `verdict PASS`: ≥ 5 frames from `ardupilot_iris_gimbal_0` on exactly its manifest topic, 640×480, size = step × height, increasing stamps, no foreign stream, no protocol error. Bridge count = 1 | `G3_camera_check.json`, `G3_camera.txt` | yes |
| 2 | **Correct vehicle and manifest** | 2F §7 `IDENTITY OK` (gimbal_0, sysid 1, unique endpoints); camera topic names the vehicle (G3); worker checksums equal `SHA256SUMS_2G_L1` (G1) | `probes/20_manifest_identity.txt`, `G3_camera.txt`, `G1_worker_sha.txt` | yes |
| 3 | **Valid geofence and search plan** | G4 `verdict PASS`: 4 lanes at 20 m; every waypoint ≥ 10 m inside the bound geofence; sweep ≤ 600 sim-s; first-pass flight ≤ 0.75 × endurance | `G4_search_plan.json` | yes |
| 4 | **RTF ≥ 0.50 pre-arm** (rule unchanged) | `rtf_avg_15s` ≥ 0.50 with fresh status, and gate not FAIL, immediately before G6 | `probes/81_prearm_rtf.txt`, `probes/80_rtf_status.json` | yes |
| 5 | **Fresh MAVLink telemetry** | 2F §6b `route --command 511` PASS (EXTENDED_SYS_STATE flowing). §7 probe verdict TRUE: landed and disarmed from fresh HEARTBEAT, EXTENDED_SYS_STATE and GLOBAL_POSITION_INT; position within 2 m of its pad; `foreign {}` | `probes/T0_telemetry_1.json`, `probes/21_pretakeoff_summary.txt` | yes |
| 6 | **Safe autonomous takeoff and search** | Mission PID verified. `Speed limit configured` before arming. Climb to 20 m. `SEARCH_COMPLETE`, 8/8 waypoints, `lanes_not_imaged` `[]`, no `CAMERA_STALE`. No geofence, speed or altitude event in `safety_timeline`. Command ledger: sysid 1 only; no LAND, arm or mode commands from the mission path | `mission_console.txt`, summary JSON (`fleet_diagnostics.search`, `safety_timeline`) | — |
| 7 | **Target detection and GCS report** | Every report created reached the GCS with matching evidence (UAV = GCS bytes), no integrity failure, no duplicate target report. **LATE is expected:** the area is 115–235 m from the GCS, beyond radio range, so reports are carried back. 0 reports is valid if no site was in the 4 lanes | `G8_reporting.txt`, `run/reporting/` | — |
| 8 | **Return and confirmed landing** | `Recovery confirmed…`, `recovery_status CONFIRMED_LANDED_DISARMED`, exit 0. Landed within 1 m of its own pad. §13 NORMAL gate `CLEANUP_PERMITTED`. Bridge stopped (count 0). `SIM_LOCK` released. Evidence copied back | `mission_exit.txt`, `13_cleanup_gate.txt`, `probes/50_state.json`, `operator_log.txt` | — |

**Offline status of each item** (this commit; mocked or offline, never live):
- items 1 and 3: tools VERIFIED against the run-01 manifest;
- item 2: VERIFIED live in run 01 for this vehicle;
- item 5: VERIFIED live in runs Appendix A rev 9 and 01;
- items 6–8: VERIFIED by mock (`test_phase2g_1/2/3`), including real perception and real transport in `test_phase2g_3_camera_e2e.py`. UNVERIFIED live;
- item 4: **BLOCKED** as last measured (1 UAV ground 0.451–0.483).
