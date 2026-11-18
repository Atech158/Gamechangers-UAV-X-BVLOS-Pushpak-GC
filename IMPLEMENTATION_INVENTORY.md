# UAV-X Implementation Inventory

**Written:** 2026-11-17. Labels have the same meaning as in `PUSHPAK_UAVX_COMPLETE_DEVELOPMENT_HANDOFF.md`.

**Status classes:**
- **Implemented:** works and is used on the current ArduPilot mission path.
- **Partial:** some of it is used, or it is used on only one path.
- **Legacy-unused:** the code exists but the ArduPilot path does not exercise it.
- **Stub/mock:** a placeholder, or a model rather than the real thing.
- **Proposed:** designed but not written.
- **Broken:** known to fail.
- **Unknown.**

Line counts are from `wc -l` today.

## 1. Repository and git
- **Location:** `/home/azureuser/uavx-project`.
- **Branch:** `run-env`.
- **HEAD:** `5378402` "chore: add .gitignore and remove python cache files" (2026-08-31). The only other commit is `749e99f` (2026-08-31, Phase 0/1 PX4 rebuild). `origin/main` is at the same commit.
- **Uncommitted work:** 167 status entries before the 5 handoff documents were added (14 modified, 25 deleted, 128 untracked). **Everything from Stage 2 Phase 1 onward is uncommitted.** That covers all of `phase_reports/`, most of `src/uavx/`, and the tests after Phase 1.
- **Backups outside the repository:**
  - `~/uavx-phase2a…`, `~/uavx-phase2b…`, `~/uavx-phase2c…`, `~/uavx-phase2d…`, `~/uavx-phase2dfix…` (two of these) and `~/uavx-phase2e-backup-20261106T184702Z`;
  - the 2F per-step backups under `phase_reports/phase_2F/evidence/backup_*`.
- **Python:** `~/uavx-env`, Python 3.14.4, pymavlink 2.4.49. It has no torch/ultralytics.
- **Test command:** `PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q`. Result today: 1068 passed, 1 xfailed, in 492 s.

## 2. Directory map

| Path | Contents | Notes |
|---|---|---|
| `src/uavx/` | Mission stack package | Details in §3 |
| `src/uavx/tests/` | 26 test files and real-frame fixtures in `data/` | Mostly mocked |
| `tests/` | MCP workspace server tests | Not part of the mission |
| `scripts/` | Mission entry, liveness checker, camera bridge, legacy flight scripts, PX4 launchers | §4 |
| `config/` | Mission YAMLs, competition profile, failsafe overlay | §5 |
| `phase_reports/phase_2B…2F/` | Reports and evidence for each phase | The primary engineering record |
| `worlds/` | 3 legacy SDF worlds from Stage 1 | Not used with UAVSim |
| `mcp_workspace_server/`, `main.py`, `plugin.json`, `openapi.*`, `.mcp.json`, `.*-plugin/`, `validate_plugin.py`, `uavx_chatgpt_plugin*` | Workspace-intelligence MCP server and plugin packaging | Unrelated to flight |
| `docs/`, root `*.mp4`, `*.mcap`, `render_*.py`, `mission_viewer.html`, `UAVX_Final_Submission.zip` | Stage 1 visualisation and submission artefacts | Content not inspected (UNKNOWN) |
| `logs/`, `outputs/`, `scratch/`, `datasets/` | Generated outputs | `logs/mission_metrics.json` is modified by runs |
| Root `*.md` (PHASE1_*, PHASE2_*, PHASE_4_*, UAV_X_COMPLETE_CODEBASE_ANALYSIS, GUIDE, DISTURBANCE_FRAMEWORK) | Reports from before 2026-11-02 | REPORTED. Several claims have since been refuted (handoff §10) |

## 3. `src/uavx/` modules

| Module (lines) | Role | Status | Tests |
|---|---|---|---|
| `swarm_orchestrator.py` (3347) | Mission loop, init, takeoff, short hop, legacy POI loop, recovery, shutdown | Implemented; mixes legacy and new paths | Many |
| `config.py` (561), `competition.py` (213), `coordinates.py` (49), `timebase.py` (316) | Configuration; official limits and team profile; coordinate frames; sim/wall clocks | Implemented | Yes |
| `flight/ardupilot_interface.py` (921) | pymavlink control, sysid-bound connect, telemetry parsing (battery raw, `EXTENDED_SYS_STATE`) | Implemented. Live single UAV | 2B, 2F |
| `flight/ardupilot_async_backend.py` (499), `backend.py` (59) | Async backend with one worker thread per vehicle; `FlightBackend` protocol | Implemented | 2B |
| `flight/uavsim_adapter.py` (483), `uavsim_binding.py` (251) | Manifest discovery; binding of up to 6 vehicles | Implemented. Multi-vehicle path mocked only | 2B, 2F-1a |
| `flight/guarded_rts.py` (468) | Guarded explicit return to spawn | Implemented. Live single UAV | 2C |
| `flight/fleet_safety.py` (775) | AltitudePlan, launch waves, LandingScheduler, ShortHop, preflight | Implemented. **Mocked only** | 2F |
| `flight/command_delivery.py` (116) | Command ledger and delivery statuses | Implemented. Mocked only | 2F-1c-D |
| `flight/recovery_supervisor.py` (181) | Final-state assessment, RecoveryWatch, liveness record | Implemented. Mocked only | 2F-1c-E |
| `flight/accel_preflight.py` (80) | Accelerometer preflight check | Implemented | 2D |
| `flight/command_arbiter.py` (122) | Stage 1 six-level arbiter | Legacy-unused on the ArduPilot path (UNKNOWN use) | Stage 1 |
| `flight/mavsdk_interface.py` (531) | PX4/MAVSDK backend | Legacy; still the default backend. Has the known xfail (`instance_id`) | xfail |
| `flight/relay_controller.py` (291) | Relay positioning | Legacy | — |
| `safety/failsafe_policy.py` (376), `battery_safety_monitor.py` (315), `speed_compliance.py` (86), `failsafe_audit.py` (110) | Failsafe matrix, battery states, 5 m/s governor, audit | Implemented. Partly live (2D, 2D-FIX) | 2D/2D-FIX |
| `safety/safety_monitor.py` (325) | Stage 1 separation and geofence monitor | Partial | Stage 1 |
| `perception/camera_pipeline.py` (412), `camera_source.py` (127), `camera_router.py` (113) | Frames → ArUco observations → detections; per-vehicle routing | Implemented. Live single UAV (router mocked only) | 2E, 2F-1b |
| `perception/aruco_detector.py` (330) | OpenCV `DICT_4X4_50`, ids 0–9 | Implemented | Phase 1, 2E |
| `perception/ai_guidance_interface.py` (139) | Directional-interest AI interface plus `NullAIGuidanceModel` | Stub (null model only). **No detector interface** | Phase 1 |
| `planner/mission_planner.py` (296) | Allocation of supplied POIs | Implemented, but not a search | Stage 1 |
| `planner/target_registry.py` (226) | TargetRegistry, CoverageGrid | Partial (data only, no allocation) | 2E |
| `reporting/link.py` (250), `service.py` (135), `gcs_receiver.py` (146), `evidence.py` (42), `reporting_contract.py` (178) | Hop-model report link, in-process GCS receiver, evidence hashes, timing contract | Implemented. **Radio is a model** (assumed 250 kB/s) | 2E |
| `search/*` (≈1,560 total) | Phase 1 chunk search | **Legacy-unused** (constructed, never called) | Phase 1 unit |
| `mesh/*` (≈805) | Logical mesh, relay chain, isolation SM, protocol | Legacy-unused | Phase 1 unit |
| `relay/relay_manager.py` (720), `role_reallocator.py` (244) | Stage 1 relay graph and role reallocation | Partial: the graph search is reused by `ReportLink`. The packet path allows 550 m (2E note) | Stage 1 |
| `mule/*` (≈1,190), `network/ns3_client.py` (245), `los_calculator.py` (278), `bridge/physical_network_bridge.py` (167), `dtn/` | Data mule, jamming, ns-3 client, LOS, DTN | Legacy. Still ticked by the orchestrator; value on ArduPilot UNKNOWN. **ns-3 client is a stub/client only; no ns-3 runs** | Stage 1 |
| `disturbance/*` (≈1,155), `fault/fault_injector.py` (192) | Disturbance and fault injection | Legacy. Not exercised on ArduPilot (REPORTED, 2D-FIX) | Stage 1 |
| `telemetry/fleet_telemetry_log.py` (210), `fleet_evidence.py` (274) | Per-vehicle CSV; two-source position check; tlog analysis | Implemented. Mocked only | 2F-1c-A |
| `telemetry/metrics_logger.py` (510), `flight_run_logger.py` (374), `metrics_verifier.py` (252), `pdr.py` (25) | Mission summary, logs, verifier, PDR (N/A on 0 packets) | Implemented | Several |
| `telemetry/mobile_audio_server.py` (625), `voice_announcer.py` (251) | Stage 1 extras | Legacy | — |
| `dashboard/*` (≈2,440 including the HTML template) | Web dashboard and flight controller | Legacy. Disturbance panel not confirmed (UNKNOWN) | — |
| `logging/flight_recorder.py` (303) | Flight recorder | Legacy | — |
| `reconfig/reconfig_handler.py` (182) | Stage 1 reconfiguration | Legacy | — |

## 4. Scripts

| Script | Purpose | Status |
|---|---|---|
| `scripts/run_swarm_mission.py` (376) | Mission entry. Exit codes: 0 ok, 1 fail, 3 recovery unconfirmed, 4 operator intervention | Implemented |
| `scripts/check_mission_liveness.py` (45) | Read-only liveness checker. Exit codes: 0 alive/finished-confirmed, 3 finished-unconfirmed, 2 stale, 1 missing/corrupt | Implemented. Mocked only |
| `scripts/uavsim_camera_bridge.py` (92) | Runs in the container with rclpy; sends frames to the host over TCP | Live, 1 vehicle |
| `scripts/validate_single_uav_ardupilot.py` (164) | Staged single-vehicle validation | Used in 2C |
| `scripts/single_uav_flight.py`, `execute_phase2_flight_and_capture.py`, `controlled_airborne_camera_test.py`, `compliant_autonomous_image_collector.py`, `chunk_scan_integration.py` | Phase 2 and early flight and camera harnesses | Legacy (REPORTED) |
| `scripts/launch_multi_px4_sitl.sh`, `stop_multi_px4_sitl.sh`, `smoke_test_*.sh`, `run_matrix_eval.py`, `record_cinematic_mission.sh` and others | Stage 1 PX4 tooling | Legacy |
| `scripts/patch_meity_mount.py` | Container mount helper | UNKNOWN current use |
| Session and worker tools in `phase_reports/phase_2E/evidence/tools/` and `gpu_benchmark/scripts/` (`session_e2e.sh`, `bench_fleet.sh`, `score_s3.py`, `01-04_*.sh`) | Live session automation | Used in 2E. **Never run `02_sync_source.sh`** |

## 5. Configuration

| File | Purpose | Status |
|---|---|---|
| `config/uavsim_2uav_short_hop.yaml` | 2-UAV short hop | Mocked only |
| `config/uavsim_single_uav_validation.yaml` | Single-UAV waypoint validation | Live (2C+) |
| `config/competition_constraints.yaml` | Team profile: fleet 1, 100 m, 5 m/s validated, 10 m/s not validated | Implemented |
| `config/uavsim_link_failsafe_overlay.parm` (sha `a2972bed…`) | Companion-loss overlay (`MAV_GCS_SYSID 250`, `FS_GCS_ENABLE 5`) | **Disabled.** Proven live once (L5) |
| `config/default_mission.yaml`, `forest_rescue_phase1.yaml`, `sample_disturbances.yaml`, `clean_gazebo_gui.config` | Stage 1 and Phase 1 configs | Legacy |
| `phase_reports/phase_2E/evidence/live/*.yaml` | 2E live mission configs (camera-to-GCS, nominal, battery) | Live single UAV |
| Official parm `gazebo-iris-gimbal.parm` (sha `82fca059…`) | Launched through the scenario's `param_files` copy | Live |

## 6. External dependencies

| Dependency | Version / location | Status |
|---|---|---|
| Official container `meity_uav_challenge` | Image `theamanansari/meity-uav-challenge:latest`: Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic 8.15, ArduCopter V4.7.1, MAVProxy 1.8.75 | VERIFIED (2C) |
| UAVSim | Workspace `~/meity_grand_challenge/uavsim` at `d42d39e` (synced from official `a09359a` in 2E) | VERIFIED |
| Azure Spot T4 worker `pushpak-spot` | Set up by `gpu_benchmark/scripts/01-04`. Evicted at least 3 times | REPORTED (2E/2F). Current state UNKNOWN |
| AI-01 | `~/uavx-dataset-generator` (YOLO11n, `.venv-yolo`, Label Studio container) | Separate. Not integrated |
| Docker files for our own stack | None | Not containerised |
| ROS packages of our own | None | — |
