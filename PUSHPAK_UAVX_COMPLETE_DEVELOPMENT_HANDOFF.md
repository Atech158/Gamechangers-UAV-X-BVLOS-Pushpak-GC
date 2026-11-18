# PUSHPAK UAV-X BVLOS: Complete Development History and Technical Handoff

| | |
|---|---|
| Written | 2026-11-17, by Claude Code (Opus 5.5) in `/home/azureuser/uavx-project` |
| Repository state | Branch `run-env`, HEAD `5378402` (2026-08-31). **Almost all work since 2026-08-31 is uncommitted** (167 `git status` entries before this handoff added its 5 files) |
| Regression suite, re-run today | `PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q` → **1068 passed, 1 xfailed in 492 s** (VERIFIED 2026-11-17) |
| Supporting documents | `SEARCH_STRATEGY_COMPARISON.md`, `IMPLEMENTATION_INVENTORY.md`, `TEST_AND_EVIDENCE_REGISTER.md`, `CURRENT_BLOCKERS_AND_ROADMAP.md` (same directory) |

**Status labels used throughout**
- **VERIFIED**: I checked it myself, by reading code, running tests or inspecting evidence files, either today or in a session whose transcript is on this machine.
- **REPORTED**: stated in a report or memory file that I did not independently re-check today.
- **PLANNED**: designed or proposed, not implemented.
- **BLOCKED**: cannot proceed without a decision, an approval or missing information.
- **UNKNOWN**: not established.

"Mocked" means real project code driving fake vehicles or fake MAVLink. "Live" means ArduPilot SITL in the official UAVSim Gazebo container. **No physical aircraft has ever been flown by this project.**

---

## 0. Executive summary (read this first)

1. **No end-to-end autonomous rescue mission has ever run.** No run has yet combined search of the 500 × 500 m forest, marker detection, object association and verified reporting to a GCS, with any number of UAVs.
2. **What has flown live** (simulator only, single UAV, all on the mission stack):
   - waypoint missions, speed-governed flight and guarded return-to-spawn;
   - failsafe flights;
   - a camera mission that hovered near known open-ground plates. In the one scored run (S3), it detected 3 of the 5 markers that existed. The first sightings of the two markers seen steadily were 0.18 m and 0.22 m off. The refined errors were 2.38 m and 0.16 m, and 11.93 m for a third marker seen during a turn.

   About 17 single-UAV flights on the mission stack between 2026-11-03 and 2026-11-08: 2C 3, 2D 2, 2D-FIX 5, 2E S1 ×2, S3, S3b, and benchmark runs C1/G1/D1. S3b was stopped before landing. Fleet hover benchmarks of up to 8 UAVs also ran, but on a benchmark script, not the mission stack.
3. **Multi-UAV mission code exists but has never flown.** The 2-UAV short-hop mission has 2 vehicles, altitude layers at 20 m and 25 m, and a 40 m east hop. Its safety layers come from Phase 2F steps 1a–1c-E. It is mocked only. The live runbook is at revision 5 and still needs an independent review and user decisions (E-D1..E-D5) before the first live flight.
4. **Search strategy: nothing is implemented end to end.**
   - **Built and unit-tested:** a chunk-grid / boustrophedon design (Stage 2 Phase 1, 2026-10-21). The orchestrator constructs these objects but never calls them in the mission loop.
   - **Adopted on paper only:** CAAFS (Connectivity-Aware Adaptive Frontier Search), adopted 2026-10-23 and never implemented.
   - **What runs live:** the planner flies **supplied coordinates**, which are test waypoints, not search.
   - **No comparison exists:** no search strategy has comparative evidence.
5. **Perception:**
   - **ArUco:** detection, ground projection and steady-sighting filtering work on real simulator frames (Phase 2E).
   - **Rescue objects:** detection of the five rescue-object classes is **not integrated**; no YOLO code exists in this repository. AI-01 has a YOLO11n baseline (M000) in a separate repository, with independently evaluated val mAP50 0.921 (REPORTED, AI-01 report).
6. **Communications:** the radio is entirely **modelled**, because UAVSim has no radio and MAVLink works at any distance.
   - **Implemented in software:** range-gated routing, store-and-carry, resend and acknowledgement, evidence-hash receipts.
   - **Unproven:** the 10 s reporting requirement is **not proven**, because latency depends on an assumed bandwidth of 250 kB/s.
   - **Unresolved range conflict:** the official `test/params.yaml` says R_COMM = 50 m; the team brief says 100 m.
7. **Simulator throughput limits all testing.**
   - **Main VM** (CPU, software rendering): RTF about 0.15 for 1 UAV.
   - **Spot T4 worker with CPU affinity:** airborne RTF 0.84 for 1 UAV, 0.63 for 2, 0.42 for 4, 0.30 for 6 and 0.25 for 8.
   - **Bottleneck:** the single Gazebo physics thread. DART threading gives no gain at ≤ 10 UAVs.
   - **Time cost:** the last site always appears at 30 simulated minutes, so a full mission is about 1–3.3 hours of wall time, depending on the machine.
8. **Biggest risks:**
   - no search or allocation in the live loop;
   - no rescue-object detection in the stack;
   - a crashed mission process leaves vehicles hovering, with no automatic recovery (D-B1 / E-D1);
   - the R_COMM conflict;
   - the 29 October clarification document has never been seen on this machine;
   - nearly all code is uncommitted.

---

## 1. Project context and sources of requirements

### 1.1 What the user's brief states (engineering input, not verified against an official rules document)
- Search a fixed area of about 500 m × 500 m.
- Find ArUco markers.
- Around each marker, detect and analyse five rescue-object categories: survivor, wreckage, supply crate, tent, bonfire/signal fire.
- Report verified findings to the GCS.

### 1.2 Official or primary sources actually encountered

| Source | Location | What it says (relevant) | Status |
|---|---|---|---|
| UAVSim participant manual | `~/meity_grand_challenge/uavsim/docs/MANUAL.md` (workspace at `d42d39e`, synced from official `a09359a` in Phase 2E) | Forest is 500 × 500 m centred on the origin (x, y ∈ [−250, 250]), with 726 trees. The GCS is at x = −365 with a 24-pad apron, pads 6 m apart at x = −356. There are 10 sites, two each of survivor, aircraft wreckage, tent, supply crate and signal fire. Each site has one ArUco **4x4_50** marker (ids 0–9) on a 3 m plate beside the prop. Layout is random on every `uavsim up`. Sites spawn between 30 s and 30 min of sim time, and **the last one always at exactly 30 min**. Camera is 640×480 with about 115° (2.0 rad) HFOV; search at 15–25 m is advised. Fair play: only own camera, own telemetry and the manifest; no ground truth, world topics or SDF parsing; the final run is on the organisers' machine with an unseen layout | VERIFIED (file read today) |
| Manual statement "Home is the forest centre; RTL flies into the forest" | same, §1 | **Contradicted live**: home moves to the pad on arming (2D-FIX, 5 flights, 0.01–0.06 m from spawn). Native RTL is still banned in our code | VERIFIED live (2D-FIX) |
| Official evaluation parameters | `~/meity_grand_challenge/test/params.yaml` | `R_SAFE: 20` m, `R_COMM: 50` m, `T_MAX_BATTERY: 20` min. The file says evaluators will modify these values | VERIFIED (file read today) |
| 29 October 2026 clarification document | **Not on this machine** (searched in 2D-FIX) | Requirements reached us only through the team brief: 500 × 500 m, 20 min endurance, 100 m radio range, detection to GCS within 10 s, GPS and camera required, 10 m/s *recommended* speed | **REPORTED / BLOCKED (B9)** |
| `PUSHPAK Grand Challenge 2026_Stage 2_FAQs.pdf` (dated 23 Oct) | referenced in 2D-FIX report | General FAQ, earlier than the clarifications | REPORTED (2D-FIX) |
| Reference repos analysis | `~/UAV-X-BVLOS-references/` (2026-10-15): `meity_grand_challenge@7013527`, `uavsim@ed8037a`, reports 00–08 | Repo inventories and a requirements traceability matrix | REPORTED (not re-read in full) |

**Not established from any official source I have seen:**
- whether rescue-object *classification* is scored, or only marker localisation;
- the scoring formula;
- off-pad landing penalties;
- radio bandwidth;
- whether the 10 s deadline includes image evidence.

The code assumes the 10 s deadline includes image evidence (`reporting_contract.py`). That is a team decision, not a rule I have seen.

### 1.3 Engineering assumptions encoded in code (not official limits)
- **5 m/s speed limit:** the team's validated profile (`config/competition_constraints.yaml`, `verified_5mps`). 10 m/s is listed but `validated: false`.
- **100 m radio range:** from the brief, and conflicts with the official 50 m. `run_swarm_mission.py --evaluation-params` lets an official params file override it.
- **20 m inter-UAV separation:** official R_SAFE agrees.
- **Altitude layers 20/25 m and the 4.2 m / 3.9 m path-check budget:** team-chosen and unvalidated live.

---

## 2. Chronological development history

### 2.0 Availability of history
- **Claude Code transcripts on this machine start 2026-11-02.** The first substantive one is Phase 2C on 2026-11-03.
- **Everything before 2026-11-02 is reconstructed only from documents and git:**
  - root-level reports;
  - commit `749e99f`;
  - backups under `~`.

  These were written by an assistant or engineer I cannot identify. I treat their claims as **REPORTED**, and several were later refuted (see §10).
- **Missing history:** no transcript, report or commit explains the work between 2026-08-31 and 2026-10-10, or the switch from the 1000 m PX4 "Stage 1" design to the 500 m ArduPilot "Stage 2" design.

**Numbering collision warning.** Two separate phase series exist:
- the older series runs "Phase 0–4" (to 2026-10-10: PX4, 8 UAVs, 1000 m);
- the Stage 2 series runs "Phase 1, 2, 2A, 2B, 2C, 2D, 2D-FIX, 2E, 2F" (from 2026-10-21).

"Phase 1" and "Phase 2" mean different things in each series.

### 2.1 Stage-1-era lineage, "Phase 0–4" (≈ 2026-08-31 to 2026-10-10). REPORTED

**Problem.** A generic 8-UAV disaster-response swarm in a 1000 × 1000 m arena with known points of interest (POIs), relaying data to a western GCS.

**Implemented** (per `UAV_X_COMPLETE_CODEBASE_ANALYSIS.md`, `PHASE_4_*`, `DISTURBANCE_FRAMEWORK.md`):
- PX4 SITL via MAVSDK (`flight/mavsdk_interface.py`, `scripts/launch_multi_px4_sitl.sh`);
- POI priority allocation (`planner/mission_planner.py`);
- relay manager with Dijkstra routing and DTN buffering (`relay/relay_manager.py`, `dtn/`);
- 3-ping failure detection and role reallocation (`relay/role_reallocator.py`);
- data-mule rendezvous with CRC32 sliding window, plus RF-jamming detection and 8-channel hopping (`mule/`);
- an ns-3 client stub (`network/ns3_client.py`);
- `BatterySafetyMonitor` (8 states);
- a 6-level `CommandArbiter`;
- `MetricsVerifier`;
- disturbance injection (`disturbance/`);
- a dashboard;
- a workspace-intelligence MCP server and ChatGPT/Claude plugin packaging (`mcp_workspace_server/`, `plugin.json`, `openapi.*`);
- rendered videos and `.mcap` telemetry (`docs/`, root `*.mp4`), and `UAVX_Final_Submission.zip`.

**Git.**
- `749e99f` (2026-08-31) "feat: complete Phase 0 & Phase 1 rebuild (all 9 modules + swarm orchestrator)": 48 files, +2,770 lines, PX4/MAVSDK.
- `5378402` added `.gitignore`.

**Tests.** 33 passed (REPORTED, Phase 4 test report 2026-10-10).

**Abandoned or superseded.**
- **Retired:** the PX4/MAVSDK backend, the 1000 m arena, 8-UAV Stage-1 assumptions and the "Rule 6: 5 m/s" framing. The MAVSDK backend still exists as the default code path and carries the one known xfail.
- **Reason:** the official Stage 2 environment is ArduPilot in UAVSim on a 500 m forest (2D-FIX §3).
- **Status of the old modules:** the data mule, jamming and ns-3 modules still run inside the orchestrator's legacy tick but were **never exercised on the ArduPilot path** (UNKNOWN live value).

### 2.2 Reference repository study (2026-10-15). REPORTED
- **Repos cloned:** the official `meity_grand_challenge` and `uavsim` were cloned into `~/UAV-X-BVLOS-references/`.
- **Reports written:** nine analysis reports, including a requirements traceability matrix and architecture comparison.
- **Changes:** no project code was changed.

### 2.3 Stage 2 Phase 1: core search architecture (2026-10-21). REPORTED; code VERIFIED present
**Problem.** Systematic coverage of the 500 m forest with range-limited comms.

**Implemented** (`src/uavx/search/`, `perception/`, `mesh/`, `config/forest_rescue_phase1.yaml`):
- a GCS-authoritative grid of 100 chunks of 50 × 50 m, with leases and versioning;
- a private 2 m subcell scan map per UAV;
- a hierarchical chunk selector (distance, coverage, connectivity, priority, battery gate at 25%);
- a boustrophedon planner with 25% overlap at 22 m and candidate inspection at 16 m;
- directional score fusion with safety pre-filter and heading hysteresis;
- an ArUco detector (OpenCV `DICT_4X4_50`, ids 0–9) with ray-plane ground projection;
- `NullAIGuidanceModel`;
- a logical 100 m 3D mesh with Dijkstra routing and DTN;
- an elastic relay chain anchored at Relay-1 (−300, 0, 25);
- a 10 s isolation-recovery state machine.

**Tests.** 81 passed (25 new). Unit and deterministic only.

**Later finding** (VERIFIED by code reading today): `SwarmOrchestrator.__init__` constructs `GlobalChunkMap`, `HierarchicalChunkSelector`, `LogicalMeshNetwork`, `ElasticRelayChainManager` and `IsolationRecoveryStateMachine`. **No mission-loop code calls them.**
- **Phase 2B also says so:** "chunk search, mesh and AI subsystems … constructed but unused".
- **Camera model contradiction:** the scan map assumes HFOV 60°/VFOV 45°, but the official camera is about 115° (2.0 rad).

### 2.4 Stage 2 Phase 2: official Docker integration (2026-10-23). REPORTED
**Implemented:**
- `flight/ardupilot_interface.py` (pymavlink, GUIDED, ENU/NED conversion, bitmask fix `3576`);
- `flight/uavsim_adapter.py` (manifest discovery);
- `scripts/single_uav_flight.py`;
- the legacy `scripts/chunk_scan_integration.py` harness.

**Claimed live:**
- Milestone D, a single UAV flown: takeoff to 9.34 m, 16 m transit, return to pad, land and disarm;
- one camera frame (0 markers, 1 candidate).

**Claimed fix:** INS parameter edits (`INS_ENABLE_MASK 1` and others) were said to fix "Accels inconsistent". **Refuted in Phase 2D:**
- the workspace edit actually *causes* "3D Accel calibration needed";
- the official parm arms cleanly;
- `SIM_ACC2_BIAS` is 0.

**RTF.** 0.0279 for 4 UAVs against 0.2422 for 1 UAV headless.

**Decision.** Chunk search was "officially replaced" by CAAFS for "Phase 3". **CAAFS was never implemented**: no `caafs` or `frontier` symbol exists in `src/`, VERIFIED by grep today.

**Tests.** 85 passed.

### 2.5 Phase 2A (2026-11-02). VERIFIED only as a backup
`~/uavx-phase2a-backup-20261102T180646/` holds environment and `pyproject` baselines and a patch. There is no report. Phase 2B calls its 85-test baseline "Phase 2A".

### 2.6 Phase 2B: single-UAV ArduPilot integration (2026-11-02). REPORTED (report on disk)
**Implemented:**
- the `FlightBackend` protocol;
- `AsyncArduPilotBackend` (`flight/ardupilot_async_backend.py`), with one worker thread per vehicle and cooperative abort;
- manifest binding (`flight/uavsim_binding.py`);
- explicit return-to-spawn, never native RTL;
- fail-closed connect (`FLIGHT_BACKEND_CONNECT_FAILED`);
- `config/uavsim_single_uav_validation.yaml`;
- `scripts/validate_single_uav_ardupilot.py`.

**Results.**
- Tests: 112 passed, 1 xfailed. The xfail is a pre-existing MAVSDK `instance_id` bug.
- No live flight.

### 2.7 Phase 2C: live single-UAV validation (2026-11-03). VERIFIED (transcript and evidence)
**Live work.** One simulator session, 3 live flights. Stage A covered connect and telemetry, Stage B a hover (passed on attempt 3), Stage C a two-waypoint mission (`ALL_POIS_COMPLETED`, landed 0.01 m from spawn).

**Problems found:**
- arming refused, caused by the local parm edit and worked around at runtime;
- wall-clock timeouts at RTF ≈ 0.155, fixed with autopilot-time budgets;
- the autopilot flew at its 10 m/s `WP_SPD`; the "483 violations" were later shown to be 59 distinct samples, with a true peak of 10.004 m/s.

**New code.** `flight/guarded_rts.py`. It budgets in autopilot time, never commands RTL, never overrides an operator, lands off-pad only on confirmed open ground and never disarms in the air.

**Tests.** 138 passed, 1 xfailed.

**Residual gaps.** Autopilot GCS and battery failsafes are disabled in the official config.

### 2.8 Phase 2D: compliance, timing and reliability (2026-11-04). VERIFIED
**Live flights.** 2, including an operator `mode land` takeover that was respected.

**Fixes:**
- **Speed governor** (`safety/speed_compliance.py` and others): peak 4.959 m/s, 0 of 372 samples over 5 m/s.
- **Arming:** the official parm arms first time with all checks; the workspace edit was the cause.
- **Time:** `timebase.py` drives mission time from vehicle `time_boot_ms`, and health checks use a monotonic wall clock.
- **Failsafe:** `safety/failsafe_policy.py` adds a decision matrix.

**Bugs fixed:**
- a failed takeoff did not stop the mission;
- a battery jump below 10% skipped the return;
- SITL battery is constant at 100%, so `SimEnduranceModel` was added.

**Tests.** 237 passed, 1 xfailed (from the 2D-FIX baseline).

### 2.9 Phase 2D-FIX: failsafe completion and requirements reconciliation (2026-11-04/05). VERIFIED
**Live flights.** 5 (L1–L5).

**Results:**
- **L5:** the companion-loss overlay `config/uavsim_link_failsafe_overlay.parm` (`MAV_GCS_SYSID 250`, `FS_GCS_ENABLE 5`) landed the vehicle 5.25 sim-s after the companion stopped.
- **L3:** without the overlay, the vehicle hovers indefinitely.
- **Overlay status:** kept **OFF**; this is decision B1.
- **L2:** `FS_DR_ENABLE=2` cannot fire with `AHRS_EKF_TYPE=10`.
- **Home:** home is the pad.
- **New code:** `competition.py` adds frozen official limits, separate from team profiles, plus a validator.
- **Battery:** critical battery now returns, diverts or performs a forced descent. The forced descent is mock only.

**Tests.** 434 passed, 1 xfailed.

**Left partially complete:**
- **B1:** overlay adoption;
- **B2:** forced descent over forest never flown;
- **B4:** many failsafe branches mock only;
- **B5:** workspace parm still refuses to arm;
- **B6:** 4-vehicle official count;
- **B8:** UAVSim sync;
- **B9:** the 29 Oct document is missing;
- **B10:** RTL on RC failsafe.

### 2.10 Phase 2E: UAVSim sync, dynamic sites, camera-to-GCS pipeline (2026-11-06 → 2026-11-09). VERIFIED in part; **IN PROGRESS, never closed**
**Implemented:**
- **UAVSim sync:** synced to official `a09359a`; workspace now `d42d39e`, which adds dynamic site spawning. Backup `~/uavx-phase2e-backup-20261106T184702Z/`.
- **Watchdog:** wall-clock watchdog corrected.
- **Camera pipeline** (`perception/camera_pipeline.py`, `camera_source.py`, `scripts/uavsim_camera_bridge.py` running inside the container under rclpy, and a socket to the host):
  - ArUco detection, projection from pose history and steady-sighting filtering (off-nadir > 3° or fast turn is flagged);
  - `planner/target_registry.py` (`TargetRegistry`, `CoverageGrid`);
  - the `reporting/` package: evidence store with hash, hop-model `ReportLink`, `GcsReportReceiver` and `DetectionReportingService`;
  - `reporting_contract.py`, which defines report timing on a single declared clock.

**Live flights:**
- **S1:** F1 nominal and F2 battery, both landed;
- **S2:** clock check across vehicles;
- **S3** (scored: `evidence/live/S3/08_score.txt`, VERIFIED today): 171 sim-s, 1,349 frames. It detected 3 of the 5 markers that existed:
  - marker 4: first error 0.22 m, refined 0.16 m;
  - marker 3: first error 0.18 m, refined 2.38 m;
  - marker 6: first error 8.25 m, refined 11.93 m.

  Markers 2 and 8 were missed. Coverage was 8 of 64 cells of 25 m. There were 3 reports, all WITHIN_DEADLINE at ≤ 0.25 s under the hop model, with no duplicates;
- **S3b:** markers 6, 8, 4, 3, 2 seen, 5 reports "WITHIN_DEADLINE" under the hop model. **Stopped by the user during return; never landed and never scored** (`evidence/live/S3b/` has no `08_score.txt`, VERIFIED today).

S3 and S3b used a **test-only scenario**: open-ground sites, seed 1308, and a hover at a supplied position. This was **not a search**.

**Bugs fixed:**
- a false `NAV_STALLED` while hovering;
- an 8–12 m position error, attributed (hypothesis) to sightings during fast turns.

**Tests.** 588 passed, 1 xfailed at the pause. 601 passed, 1 xfailed at the 2F baseline.

**Phase 2E open items:**
- the S3b score;
- an S3c landing on the final code;
- the stale "3.0 s dwell" log text;
- the 2E report was never completed (`PHASE_2E_IMPLEMENTATION_REPORT.md` is a 13-line interim).

### 2.11 Phase 2E side tracks: simulator throughput (2026-11-08 → 2026-11-09). VERIFIED (reports and evidence)
- **GPU benchmark** (`GPU_BENCHMARK_REPORT.md`):
  - Azure Spot T4 worker `pushpak-spot`. Airborne RTF 0.174 on the main VM against 0.761 on the worker. The worker is physics-bound, with the GPU about 6% used.
  - Worker scripts are in `evidence/gpu_benchmark/scripts/`. **Never run `02_sync_source.sh`**: its `--delete-excluded` erases the worker's build and evidence.
- **CPU affinity:** airborne RTF 0.792 against 0.691 (`CPU_MULTICORE_OPTIMIZATION_REPORT.md`).
- **Fleet scaling** (`FLEET_SCALING_REPORT.md`, hover benchmark script, not the mission stack):

  | UAVs | Airborne RTF | Result |
  |---|---|---|
  | 1 | 0.837 / 0.866 | completed |
  | 2 | 0.633 | completed |
  | 4 | 0.422 | completed |
  | 6 | 0.304 | completed |
  | 8 | 0.247 | completed |
  | 10 | idle 0.082 | early stop; none took off |

  Ground contact costs about 3× more than flight.
- **DART threading feasibility:**
  - **Finding:** no gain at ≤ 10 UAVs. Parallelism needs at least 128 islands, and ODE broadphase dominates in flight.
  - **Decision pending:** drop DART, or approve a patched DART build.

### 2.12 Phase 2F: progressive multi-UAV 2 → 4 → 6 (2026-11-09 → 2026-11-16). VERIFIED (mocked only)
**Direction change** (user, 2026-11-09):
- progressive multi-UAV development, at most 6 UAVs;
- progress to the next size only at airborne RTF ≥ 0.20 and after the stage acceptance passes.

**Steps** (each has its own report in `phase_reports/phase_2F/`):

| Step | Date | Content | Suite after |
|---|---|---|---|
| 2F-0 | 11-09 | `connect()` binds only to the manifest sysid and component 1; drops foreign telemetry | 605 + 1 xfail |
| 2F-1a | 11-09 | Bind ≤ 6 manifest vehicles; all-or-nothing connect before takeoff; per-vehicle isolation; `--uavsim-vehicles` | 660 |
| 2F-1b | 11-10 | `flight/fleet_safety.py` (AltitudePlan, launch waves, LandingScheduler, preflight); `perception/camera_router.py` | 728 |
| 2F-1b2 | 11-10 | `config/uavsim_2uav_short_hop.yaml` + `ShortHop`; foreign-message diagnostics; **bug: launch-gate failures fell through to `COMPLETED`**, fixed | 740 |
| Runbook rev 1–2 | 11-10 | `RUNBOOK_2F_1C_LIVE_2UAV.md`; found that the hop ignores `--duration`, that `_failsafe_tick` does not run, and that SIGINT recovery is untested | — |
| 2F-1c0 | 11-11 | `--deadline-epoch`, hop safety loop, in-loop SIGINT/SIGTERM, recovery confirmation, exit 3 | 764 |
| Runbook rev 3–4 | 11-11/12 | Exclusive-bind probe (pymavlink `udpin` uses `SO_REUSEADDR`, so a second listener steals packets); cleanup gate; manual LAND BLOCKED | — |
| 2F-1c-A | 11-13 | `telemetry/fleet_telemetry_log.py` (0.5 s per-vehicle CSV), per-phase altitude stats, two-source position check, raw battery −1 and `EXTENDED_SYS_STATE` parsed | 799 |
| 2F-1c-B | 11-14 | Interruptible climb with a 0.5 s safety tick, supervisor first, cooperative abort and a 4 s cancel | 833 |
| 2F-1c-C | 11-14 | Battery-aware `LandingScheduler` (CRITICAL/UNKNOWN/LOW/NORMAL; one descent at a time; 15 s unreachable retire); exit 4 = `RECOVERY_OPERATOR_INTERVENTION` | 933 |
| 2F-1c-D | 11-15/16 | `_dispatch` gate (sysid, comp 1, HEARTBEAT ≤ 5 s, position ≤ 5 s except LAND, EMERGENCY latch) and `flight/command_delivery.py` ledger; concurrent climb interruption; one supervisor clock; emergency vs scheduled landing | 1018 |
| 2F-1c-E | 11-16 | `flight/recovery_supervisor.py`: FAULT/STALLED watch (120 s), evidence-only final-state assessment, explicit transition table, liveness record plus `scripts/check_mission_liveness.py` | 1068 |
| Runbook rev 5 | 11-16 | Documents B–E, open decisions §19, evidence classes §18 | — |

**What 2F does not include:**
- no live flight;
- no search;
- no planner use;
- no camera in the hop;
- the companion-loss overlay is OFF.

Every 2F step report says so.

### 2.13 AI-01 workstream (2026-11-13 →, separate repository `~/uavx-dataset-generator`). REPORTED
- **Model:** YOLO11n (Ultralytics 8.4.212, CPU), 5 classes: `0 survivor, 1 wreckage, 2 tent, 3 supply_crate, 4 signal_fire`.
- **Data:** Label Studio review; dataset v002 has 58 train images.
- **M000 baseline:** trained 2026-11-16. Independent evaluation on val seeds 1011–1013 (39 images): mAP50 0.921, mAP50-95 0.497, P 0.922, R 0.871. Misses are far-field objects of ≤ 9 px. CPU inference about 16 ms per 640 image (smoke run).
- **Integration with this repository:** none.

### 2.14 This conversation's final step (2026-11-17)
- **Checks re-run:** the full suite and the evidence checks above.
- **Handoff written:** this document set.
- **Nothing else changed:** no code, configuration, simulator, worker or git change.

---

## 3. Current system architecture (as implemented)

```mermaid
flowchart LR
  subgraph Container["UAVSim Docker container (official, meity_uav_challenge)"]
    GZ["Gazebo Harmonic\nforest world, 10 sites"]
    AP1["ArduCopter SITL #1\n(sysid 1)"]
    AP2["ArduCopter SITL #2\n(sysid 2)"]
    MP["MAVProxy per vehicle\nudp 14650/14660 ..."]
    ROS["ROS 2 Humble\n/<drone>/gimbal_cam/image_raw"]
    BR["uavsim_camera_bridge.py\n(rclpy, one per vehicle)"]
    GZ --- AP1 & AP2
    AP1 & AP2 --> MP
    GZ --> ROS --> BR
  end
  subgraph Host["Host mission process: scripts/run_swarm_mission.py"]
    ORCH["SwarmOrchestrator\n(swarm_orchestrator.py, 3347 lines)"]
    BIND["uavsim_binding / uavsim_adapter\n(manifest)"]
    BE["AsyncArduPilotBackend\n+ ArduPilotFlightInterface (pymavlink)"]
    SAFE["FailsafeSupervisor, BatterySafetyMonitor,\nGuardedReturnToSpawn, speed governor"]
    FLEET["fleet_safety: AltitudePlan, launch waves,\nLandingScheduler, ShortHop"]
    GATE["_dispatch gate + CommandLedger\n(command_delivery)"]
    REC["recovery_supervisor:\nRecoveryWatch, assess_final_state, liveness"]
    CAM["FrameReceiver -> FleetCameraRouter ->\nCameraPipeline (ArUco)"]
    REG["TargetRegistry + CoverageGrid"]
    REP["DetectionReportingService ->\nReportLink (hop model) -> GcsReportReceiver"]
    PLAN["MissionPlanner (supplied POIs)"]
    LEG["Legacy, constructed but unused on ArduPilot path:\nchunk search, logical mesh, relay chain,\nisolation SM, mule, ns-3, RelayManager packets"]
    LOG["fleet_telemetry_log, metrics_logger,\nflight_run_logger, metrics_verifier"]
  end
  MP <-->|MAVLink UDP| BE
  BR -->|TCP frames| CAM
  BIND --> ORCH
  ORCH --> PLAN & FLEET & SAFE & GATE & REC & LOG
  GATE --> BE
  CAM --> REG --> REP
  ORCH -.-> LEG
  LIVE["scripts/check_mission_liveness.py\n(read-only, operator-run)"] -.reads.-> REC
```

**Note on the diagram.** One process (`run_swarm_mission.py`) runs everything on the host. There is no separate GCS process: `GcsReportReceiver` is an in-process object. There is no ROS 2 node in our stack; ROS 2 is used only by the in-container camera bridge.

### Component table

| Component | Source files | Responsibility | Status |
|---|---|---|---|
| Mission entry and CLI | `scripts/run_swarm_mission.py` | Flags: backend, manifest, vehicles, deadline epoch, evaluation params. Exit codes 0/1/3/4 | VERIFIED (mocked); single-UAV live 2C–2E |
| Orchestrator | `src/uavx/swarm_orchestrator.py` | 10 Hz loop, init, takeoff, legacy POI loop, short hop, shutdown, recovery | VERIFIED; very large (3,347 lines), mixed legacy and new paths |
| GCS architecture | `reporting/gcs_receiver.py` (in-process) | Holds reports and evidence, checks hashes, issues receipts | Implemented; **no real separate GCS process or radio** (PLANNED in the "2G" proposal) |
| UAV control | `flight/ardupilot_interface.py`, `ardupilot_async_backend.py`, `backend.py` | pymavlink GUIDED control, sysid-bound connect, per-vehicle worker thread | Live-VERIFIED single UAV; multi-UAV mocked |
| ROS 2 | `scripts/uavsim_camera_bridge.py` only | Forwards camera topic to host | Live-VERIFIED 1 vehicle (2E); multi-bridge UNKNOWN |
| ArduPilot SITL integration | manifest binding, official parm (sha `82fca059…`) | — | Live-VERIFIED (1 UAV, about 17 mission-stack flights) |
| Gazebo/UAVSim | official container, `uavsim up/down` | World, sites, run logs | Used as is; never modified (fair play) |
| Mission planner | `planner/mission_planner.py` | Priority allocation of **supplied** POIs; uses wall `time.time()` for task stamps | Live single UAV with test waypoints; not a search |
| Search / coverage planner | `search/*` | Chunk grid, boustrophedon | Unit-tested; **not wired** |
| Vehicle state | backend `state`, `telemetry_map`, `true_geo`, raw battery, `landed_state_raw` | — | VERIFIED |
| Fleet management | `flight/fleet_safety.py`, `uavsim_binding.py` | ≤ 6 vehicles, layers, launch, landing order | Mocked only |
| Comms / networking | `reporting/link.py` (report path); legacy `relay/`, `mesh/`, `network/`, `mule/` | Modelled radio | Report path tested mocked and under the live hop model; legacy paths not on ArduPilot |
| Relay management | `relay/relay_manager.py`, `relay/role_reallocator.py`, `mesh/relay_chain.py`, `flight/relay_controller.py` | — | Legacy; **packet path still allows 550 m** (2E note) |
| Failure detection and recovery | `safety/failsafe_policy.py`, `battery_safety_monitor.py`, `flight/guarded_rts.py`, `recovery_supervisor.py`, `command_delivery.py` | — | Partly live (2C–2D-FIX single UAV); 2F layers mocked |
| Detection and evidence | `perception/camera_pipeline.py`, `aruco_detector.py`, `reporting/*`, `reporting_contract.py` | ArUco only | Live single UAV at hover (2E) |
| Completion and RTH | `guarded_rts.py`, `LandingScheduler`, `assess_final_state` | Explicit return to own pad, staggered landing, never native RTL | Single UAV live; fleet mocked |

Full file-level status: `IMPLEMENTATION_INVENTORY.md`.

---

## 4. Search strategy experiments (summary; details in `SEARCH_STRATEGY_COMPARISON.md`)

| # | Strategy | Status | Evidence |
|---|---|---|---|
| S-A | Known-POI priority allocation (Stage 1 MissionPlanner, Y-sorted corridor matching, dynamic POI injection) | Implemented. Used live with **supplied test waypoints** only | 2C/2D live 2-waypoint missions; not a search |
| S-B | Chunk grid + hierarchical chunk selector + boustrophedon lanes + GCS validation (Stage 2 Phase 1) | Implemented and unit-tested; **not wired into the mission loop** | 25 unit tests; legacy kinematic harness `chunk_scan_integration.py` (REPORTED) |
| S-C | Directional score fusion with AI interest (`NullAIGuidanceModel`) | Implemented and unit-tested; not wired | Unit tests |
| S-D | CAAFS (Connectivity-Aware Adaptive Frontier Search) | **Proposed only** (2026-10-23). No code | PHASE2 report §5 |
| S-E | Coverage grid + target registry "confirm and revisit" (2E) | Data structures implemented; **no allocation algorithm** ("adaptive search … later work", docstring) | Live: coverage recorded during S3/S3b hover |
| S-F | Partitioned CAAFS coverage for 4 UAVs (2F-2a) | PLANNED | 2F plan §6 |
| S-G | 2-UAV short hop (fixed 40 m legs at own layers) | Implemented, mocked; **not a search**, a separation test | 2F-1b2 |

**There is no comparative test of any search strategy.** No strategy can be called best. Coverage-relevant facts that any strategy must satisfy:
- **Moving search:** the last site spawns at exactly 1800 sim-s, so a one-pass sweep cannot find every site. Revisiting is required.
- **Camera:** the official camera is 115° HFOV, giving a 47 m footprint at 15 m and 62 m at 20 m (manual §6). The Phase 1 planner's 60° assumption would make its lanes far too narrow.
- **Endurance:** 20 min endurance against a 30 min site schedule means recharge/relaunch or staggered launches matter. This is UNKNOWN and not designed.

---

## 5. ArUco and rescue-object mission workflow

| Step | Implemented? | Where | Evidence | Depends on AI-01 |
|---|---|---|---|---|
| 1. Search the 500 × 500 m area | **No** (no search in the live loop) | — | — | No |
| 2. Detect candidate marker | Yes, ArUco `DICT_4X4_50` ids 0–9 on real frames | `camera_pipeline.py`, `aruco_detector.py` | Live S3/S3b at hover over open ground; **forest and moving-search detection untested** | No |
| 3. Approach / scan the location | **No** confirm-and-revisit behaviour; Phase 1 planner had a 16 m candidate inspection, which is not wired | `local_coverage_planner.py` (unused) | — | No |
| 4. Decode and validate | Decode yes; validation = id range + steady-sighting filter (off-nadir ≤ 3°, no fast turn) + position averaging | `camera_pipeline.py`, `target_registry.py` | Live S3: 3 of 5 existing markers detected; refined errors 0.16, 2.38 and 11.93 m | No |
| 5. Detect nearby rescue objects | **No.** No object detector, no YOLO and no ONNX code in this repository (grep VERIFIED) | — | — | **Yes** |
| 6. Associate objects with marker | **No.** Not designed. The manual says each plate lies "beside the site's prop"; no association radius or rule exists | — | — | Yes |
| 7. Record coordinates and observations | Marker coordinates yes (`TargetRegistry`); object coordinates no | `target_registry.py`, `reporting/evidence.py` | Live 2E | Partly |
| 8. Send evidence to GCS | Yes, under a **modelled** hop link; report plus image evidence with hash | `reporting/link.py`, `service.py` | Live 2E S3b: 5 reports "WITHIN_DEADLINE" under the 250 kB/s assumption | No |
| 9. Confirm GCS receipt | Yes, in-process receipt only after evidence arrives with a matching hash; resend up to 5 times on a 4 s ack timeout | `gcs_receiver.py`, `link.py` | Mocked plus live hop model | No |
| 10. Prevent duplicates / false reports | Partly: marker id dedup and steady-sighting filter; no object-level dedup; no false-positive rate measured | `target_registry.py` | Live sample of 2 runs | Yes for objects |

**Finding a marker does not verify any object around it.** The current code only reports markers.

---

## 6. Communications and resilience

| Capability | Implementation | Demonstrated where | Status |
|---|---|---|---|
| UAV-to-UAV | Modelled only: graph search over vehicle positions with a strict range limit (`ReportLink` reusing `RelayManager` graph) | Mocked; 1-UAV live hop model | Designed and modelled |
| UAV-to-GCS | Same model; MAVLink itself is localhost UDP with no range limit | Live 2E (single UAV) | Modelled |
| Topology | Range-gated multi-hop graph; GCS at (−365, 0) | Mocked | Modelled |
| Range restriction | `max_range_m` 100 default; `--evaluation-params` can apply official R_COMM 50 | Unit tests | **Conflict open** |
| Multi-hop relaying | Dijkstra in `relay_manager.py` / `mesh_network.py` | Unit tests (Stage 1 and Phase 1) | Not live |
| Dynamic relay selection | `role_reallocator.py`, `relay_chain.py` (Relay-1 anchor, safe handover) | Unit tests | Not wired on ArduPilot path |
| Store-and-forward | `ReportLink` store-and-carry with retry; legacy DTN buffers | Mocked | Modelled |
| DTN | `dtn/dtn_packet.py`, legacy mule `mule/` | Unit tests (Stage 1) | Legacy |
| Acknowledgements | Report receipts plus resend (4 s, 5 resends); MAVLink command ACK / heartbeat-confirmed modes (`CommandLedger`) | Mocked; MAVLink ACKs live single UAV | Partly |
| Heartbeat monitoring | HEARTBEAT ≤ 5 s gate per vehicle; failsafe link-stale rule on wall time | Live L3/L5 single UAV; multi mocked | Partly live |
| UAV failure detection | Per-vehicle isolation (connect, takeoff, in flight); `RecoveryWatch` for the process itself | Mocked | Mocked |
| Task reassignment | Stage 1 POI reclaim on RTH; Phase 1 lease expiry → `INTERRUPTED` | Unit tests | Not on ArduPilot path |
| Partition recovery | Phase 1 10 s isolation SM (not wired); report link holds and retries | Unit tests | Not live |
| Duplicate messages | Packet ids at receiver; marker-id dedup | Mocked | Partly |
| Persistence | Evidence images on disk with hash; per-vehicle CSV flushed per row; liveness JSON written atomically every 1 s; command ledger in `safety_timeline` | Mocked | Implemented |
| Companion (mission process) loss | Autopilot overlay proven live L5 but **OFF**; liveness checker detects but cannot act | L5 single UAV | **BLOCKED** (B1 / D-B1 / E-D1) |

---

## 7. Testing and performance history (summary; full register in `TEST_AND_EVIDENCE_REGISTER.md`)

**Suite growth (all automated, mostly mocked):**

| Milestone | Date | Passed | Notes |
|---|---|---|---|
| Stage 1 Phase 4 | 10-10 | 33 | REPORTED |
| Stage 2 Phase 1 | 10-21 | 81 | REPORTED |
| Stage 2 Phase 2 | 10-23 | 85 | REPORTED |
| 2B | 11-02 | 112 | + 1 xfail |
| 2C | 11-03 | 138 | |
| 2D | 11-04 | 237 | |
| 2D-FIX | 11-05 | 434 | |
| 2E pause | 11-07 | 588 | |
| 2F baseline | 11-09 | 601 | |
| 2F-1c-E | 11-16 | 1068 | |
| Re-run today | 11-17 | **1068 + 1 xfail** | VERIFIED |

**Live simulator flights:**
- 2C: 3;
- 2D: 2;
- 2D-FIX: 5;
- 2E: S1 F1/F2, S3, S3b and S2 clock sessions;
- benchmarks: C1, G1, D1, fleet F1–F10, DART P1/P8.

All live mission-stack flights were **single UAV**. Multi-UAV live runs were benchmark hovers only.

**A passing suite says nothing about mission success.** The 1068 tests prove control logic against fake vehicles. They do not prove flight behaviour, search coverage, detection rates or the 10 s requirement.

---

## 8. Repository inventory (summary; details in `IMPLEMENTATION_INVENTORY.md`)

- **Git:**
  - branch `run-env`, HEAD `5378402` (2026-08-31). Remote `origin/main` is at the same commit.
  - The working tree has 167 status entries: 14 modified tracked files, 25 deleted (mostly `.pyc`, four old `docs/*.md` and two old scripts) and 128 untracked entries. The untracked entries include all of `phase_reports/`, most of `src/uavx/` added since August, and all tests after Phase 1.
- **Main code:** `src/uavx/` has 20 subdirectories, plus `swarm_orchestrator.py`.
- **Scripts:** `scripts/`.
- **Configs:** `config/`, including `uavsim_2uav_short_hop.yaml`, `competition_constraints.yaml` and the disabled `uavsim_link_failsafe_overlay.parm` (sha `a2972bed…`).
- **Tests:** `src/uavx/tests/` (26 test files) and `tests/` (MCP server).
- **Reports and evidence:** `phase_reports/phase_2B…2F/`.
- **Legacy outputs:** root `*.mp4`, `docs/*.mcap`, `UAVX_Final_Submission.zip`, `logs/`, `outputs/`.
- **External:**
  - `~/meity_grand_challenge` (official container mount, UAVSim at `d42d39e`);
  - the `meity_uav_challenge` Docker image;
  - Azure Spot worker `pushpak-spot` (T4);
  - `~/uavx-env` (Python 3.14.4, pymavlink 2.4.49);
  - `~/uavx-dataset-generator` (AI-01).
- **ROS packages:** none in this repository.
- **Dockerfiles:** none for our stack; it is not containerised (2D-FIX requirement table: "Partly VERIFIED").

---

## 9. Blockers and risks (summary; details in `CURRENT_BLOCKERS_AND_ROADMAP.md`)

| ID | Blocker | Severity |
|---|---|---|
| K1 | No search or task allocation in the live mission loop | CRITICAL |
| K2 | No rescue-object detection or association in the stack (AI-01 model not integrated) | CRITICAL |
| K3 | No multi-UAV live flight on the mission stack; first live 2-UAV run awaits runbook review, E-D1..E-D5 and authorisation | CRITICAL |
| K4 | Mission process crash leaves vehicles hovering; overlay OFF; liveness checker cannot act (D-B1 / E-D1) | HIGH |
| K5 | R_COMM 50 m (official file) vs 100 m (brief); 29 Oct document missing | HIGH |
| K6 | Throughput: a full 30-min-sim mission takes about 1–3.3 h of wall time; Spot worker evicted at least 3 times | HIGH |
| K7 | Nearly all work uncommitted on `run-env`; single machine; backups ad hoc | HIGH |
| K8 | 10 s reporting not provable (no radio model, assumed bandwidth) | HIGH |
| K9 | D-B3: an under-way descent cannot be paused for an emergency | MEDIUM |
| K10 | Manual LAND path BLOCKED (thresholds, unverified streams, probe not wired to new log) | MEDIUM |
| K11 | Phase 2E unfinished (S3b unscored, S3c landing, report) | MEDIUM |
| K12 | Legacy `RelayManager` packet path allows 550 m; Phase 1 camera FOV assumption (60°) wrong | MEDIUM |
| K13 | Workspace parm edit still refuses arming (B5); off-pad landing penalties UNKNOWN (B2) | LOW–MEDIUM |

---

## 10. Decisions and abandoned approaches

| # | Decision | Date | Kind | Reason / evidence |
|---|---|---|---|---|
| D1 | PX4/MAVSDK → ArduPilot/pymavlink in UAVSim | by 10-23 | Confirmed | Official environment is ArduPilot |
| D2 | 1000 m arena / 8 UAVs → 500 m forest, team-chosen fleet | by 10-21 | Confirmed | Official manual |
| D3 | Chunk grid search (Phase 1) → CAAFS | 10-23 | **Declared, never implemented** | PHASE2 report; no code |
| D4 | INS parm edit "fixes arming" → **reverted belief**: use the official parm unmodified | 11-04 | Confirmed | 2D live evidence |
| D5 | Native RTL banned; explicit return to own pad | 10-21 → | Confirmed (kept even after "home is pad" finding) | 2D-FIX |
| D6 | 5 m/s team speed profile; 10 m/s not validated | 11-04 | Confirmed (temporary until 10 m/s flown) | 2D, 2D-FIX |
| D7 | Mission time on simulation clock, health on wall clock | 11-04 | Confirmed | 2D |
| D8 | Companion-loss overlay OFF | 11-05 → | Temporary, awaiting decision (B1, E-D1) | L5 vs L3 |
| D9 | No GPS-denied work beyond safety fallback | 11-05 | Confirmed (scope) | 2D-FIX |
| D10 | Sync UAVSim to upstream with dynamic spawning | 11-06 | Done | 2E |
| D11 | Radio modelled in-process; bandwidth an explicit assumption | 11-06 | Temporary | No official figure |
| D12 | Use Spot T4 worker for live runs; CPU affinity | 11-08/09 | Temporary (decision gate on higher-clock SKU open) | Benchmarks |
| D13 | DART threading not pursued (pending) | 11-09 | Open | Feasibility report |
| D14 | Progressive 2 → 4 → 6, max 6 | 11-09 | Confirmed | User |
| D15 | Short-hop mission (no search) as the first live 2-UAV test | 11-10 | Confirmed | 2F-1b2 |
| D16 | Vertical layering (20 m / 25 m) as the only separation barrier; one descent at a time | 11-10 | Temporary (live error budget unmeasured) | 2F-1b |
| D17 | Remediation A–F before any live 2-UAV run | 11-13 | Confirmed (F not started) | User |
| D18 | AI training in a separate repository; mission repository untouched | 11-13 | Confirmed | AI-01 |

**Contradictions between earlier plans and the current code:**
- "Phase 4 COMPLETE & VERIFIED" (10-10) described a PX4 system that is not the competition system.
- "CAAFS officially replaces chunk search" (10-23), but neither runs.
- The Phase 1 report says "ensuring no area is skipped", but its planner never ran in a mission.
- Phase 2 says "INS edit enables arming"; this is refuted.
- The manual says "Home is the forest centre"; this is refuted live.
- The 2E summary says "max reporting latency" meets 10 s; this is not evidence (2D-FIX §9).

---

## 11. Honest current state and next steps (summary; full roadmap in `CURRENT_BLOCKERS_AND_ROADMAP.md`)

**Current state:**
- **Live single-UAV flight:** a mature, safety-heavy single-UAV ArduPilot flight layer, VERIFIED live for waypoint flight, guarded return and several failsafes.
- **Camera pipeline:** a camera-to-GCS pipeline VERIFIED live at hover for ArUco only.
- **Multi-UAV:** an extensively mocked 2-UAV safety layer that has never flown.
- **Missing for a competition mission:**
  - search;
  - allocation;
  - object detection and association;
  - real comms;
  - multi-UAV evidence.

**Prioritised roadmap** (acceptance criteria are in the roadmap document):
1. Commit or archive the work, then answer E-D1..E-D5 and complete the independent review of runbook rev 5.
2. First live 2-UAV short hop (2F-1c).
3. Close out Phase 2E: score S3b and fly S3c.
4. Single-UAV moving search over the forest with ArUco.
5. Search-strategy benchmark harness and comparison.
6. AI-01 model integration.
7. Real inter-process GCS and acknowledgements with R_COMM from the evaluation file.
8. 2-UAV detection and reporting (2F-1d).
9. 4-UAV partitioned search.
10. Comms-failure recovery.
11. Full 30-min mission validation.
12. Submission packaging.

---

## 12. Coordination with AI-01

| Item | What the main system currently expects or assumes | Agreed? |
|---|---|---|
| Model format | Nothing integrated. AI-01 produces Ultralytics `.pt` (YOLO11n). The host Python 3.14 env (`~/uavx-env`) has **no torch/ultralytics**; AI-01 uses a separate `.venv-yolo`. An ONNX export would avoid the dependency | **Needs agreement** |
| Input | Frames arrive from the bridge as 640×480 raw images (ROS `sensor_msgs/Image`, RGB) via `FrameReceiver`; AI-01 trained at `imgsz=640` on 640×480 renders | Compatible in principle; colour order (RGB vs BGR) **must be confirmed** |
| Classes | AI-01 `data.yaml`: `0 survivor, 1 wreckage, 2 tent, 3 supply_crate, 4 signal_fire` | Needs freezing as a contract (the brief says "bonfire"; manual and dataset say signal fire) |
| Output | Proposed: per frame, a list of {class_id, label, conf, bbox xyxy px, frame seq, vehicle id}. Ground position must be computed by the stack from pose (as for ArUco), not by the model | **Needs agreement** |
| Confidence | AI-01's deployment analysis used conf ≥ 0.25 (P 0.884, R 0.809 on val) | Threshold to be agreed; per-class thresholds UNKNOWN |
| Inference interface | `perception/ai_guidance_interface.py` (`BaseAIGuidanceModel`) is a *directional-interest* interface from Phase 1, not a detector interface. A detector interface does not exist | **Needs design** |
| Speed | About 16 ms per frame on CPU (AI-01 smoke run). Frames arrive at a few per wall-second; budget per vehicle × N vehicles UNKNOWN | Needs measurement in the stack |
| Hardware | Main VM: 16 vCPU, no GPU. Worker: T4 (GPU about 6% used by the sim) | Choose where inference runs |
| Versioning | AI-01 records sha256 of weights (M000 best.pt `96f60795…5f338`). The stack should refuse unknown hashes | **Needs agreement** |
| Integration location | Proposed: a detector stage after `FleetCameraRouter`, parallel to ArUco in `CameraPipeline`, feeding `TargetRegistry` with object sightings | PLANNED |
| Failure handling | Model missing, slow or crashing must degrade to ArUco-only, never block flight or the safety tick (the Phase 1 `NullAIGuidanceModel` principle) | Needs agreement |
| Evaluation gaps | Val set is 39 images; mAP50-95 0.497; misses at ≤ 9 px in oblique views; forest/canopy and motion blur conditions vs the flight altitudes (15–25 m) untested; reserved test seeds 1014–1016 not rendered | AI-01 |

---

## 13. Evidence an engineer should inspect first

1. `phase_reports/phase_2F/PAUSE_CHECKPOINT.md` and `RUNBOOK_2F_1C_LIVE_2UAV.md` §17–§19 (rev 5).
2. `phase_reports/phase_2D_FIX/PHASE_2D_FIX_IMPLEMENTATION_REPORT.md` §1–§4: failsafe matrix and overturned assumptions.
3. `phase_reports/phase_2E/PAUSE_CHECKPOINT.md` and `evidence/live/S3b/mission_console.txt`: the only real-frame detection evidence.
4. `phase_reports/phase_2E/FLEET_SCALING_REPORT.md` and `GPU_BENCHMARK_REPORT.md`.
5. `src/uavx/swarm_orchestrator.py`: confirm that search objects are constructed but unused (constructed around lines 397–440; no later references).
6. `src/uavx/competition.py` and `~/meity_grand_challenge/test/params.yaml`: the R_COMM conflict.
7. `~/uavx-dataset-generator/reports/M000_INDEPENDENT_EVALUATION.md`.
8. `git status` and `git diff --stat`: the extent of uncommitted work.

## 14. Missing historical information
- **No session records before 2026-11-02:** no transcripts, prompts or authorship for the Stage 1 "Phase 0–4" work or for Stage 2 Phases 1 and 2. Their live claims (for example Milestone D) have no raw evidence files that I located.
- **Phase 2A:** no report; backup only.
- **The 29 October 2026 clarification document:** not available.
- **Phase 2E:** the final report was never written. S3b's score does not exist.
- **The Stage 1 → Stage 2 transition:** why and when it happened is not documented.
- **What `UAVX_Final_Submission.zip` and `~/uavx-submission` contain, and whether they were submitted:** UNKNOWN (not inspected).
- **AI-01 after 2026-11-16:** not reviewed.
