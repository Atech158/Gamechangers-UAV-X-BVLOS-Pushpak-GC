# PUSHPAK UAV-X — Phase 2B Implementation Report
## Single-UAV ArduPilot Integration

| | |
|---|---|
| Date | 2026-11-02 |
| Repository | `/home/azureuser/uavx-project` (uncommitted working tree; nothing committed or pushed) |
| Interpreter | `~/uavx-env` (Python 3.14.4); cross-checked with system `python3` 3.14.4 |
| Pre-change backup | `/home/azureuser/uavx-phase2b-backup-20261102T183506/` |
| Live flight performed | **No.** No SITL, Gazebo, UAVSim or Docker command was run |

Status tags: **VERIFIED** (checked in this phase by test, run or file inspection), **REPORTED** (stated by an existing source, such as the UAVSim manual or code comments, and not independently checked), **PLANNED**, **BLOCKED**, **UNKNOWN**.

---

## 1. Executive summary

- **VERIFIED.** `SwarmOrchestrator` can now drive a single UAVSim ArduPilot vehicle through a new **async backend**, chosen by configuration or CLI. The legacy MAVSDK/PX4 backend remains the default and its code is unchanged.
- **VERIFIED.** Blocking pymavlink work runs on one dedicated worker thread per vehicle, so the 10 Hz orchestrator loop is not blocked. Cancellation and timeouts actually stop the worker loop (cancel latency under 1 s in tests). Errors are logged and surfaced through `last_error`.
- **VERIFIED.** The vehicle's identity, sysid, MAVLink endpoint, spawn pad, camera topic, the GCS position and the x/y geofence all come from the **official UAVSim manifest**. No vehicle positions, ports or identities are hardcoded.
- **VERIFIED.** "Return home" under the ArduPilot backend is always an **explicit return-to-spawn** to the manifest pad followed by LAND. Native RTL is never used: the UAVSim manual §1 states that home is the forest centre (**REPORTED**). Shutdown also returns to the spawn pad rather than landing in place.
- **VERIFIED.** Tests: **112 passed, 1 xfailed** (85 existing plus 28 new). The xfail documents a **pre-existing bug** in the legacy MAVSDK SITL path that this phase did not introduce and did not fix (see §6).
- **VERIFIED.** A kinematic (no-flight) run of the single-UAV validation mission bound to a synthetic manifest completed 2/2 waypoints with 0 safety violations.
- **BLOCKED (by instruction).** No live validation has been done. Live behaviour against real ArduPilot SITL is **UNKNOWN** until the staged procedure in §9 runs with separate approval.
- Chunk search, the experimental mesh and the AI subsystems were **not activated**. They remain constructed but unused, exactly as before.

---

## 2. Implemented features

| # | Feature | Status |
|---|---|---|
| F1 | `FlightBackend` protocol: the exact async surface the orchestrator already uses (`connect`, `takeoff`, `goto_location`, `hold`, `return_to_launch`, `land`, `disconnect`, `state`) | VERIFIED |
| F2 | `AsyncArduPilotBackend`: an async wrapper around the existing `ArduPilotFlightInterface`, with a serialised worker thread, cooperative abort on cancel or timeout, a background telemetry loop, and error reporting | VERIFIED (unit-level) |
| F3 | Telemetry projected into the orchestrator's geodetic frame; the autopilot's real GPS position is kept in `true_geo` | VERIFIED |
| F4 | Altitude handling matches MAVSDK (values above 200 m are treated as AMSL), clamped to [5 m, `max_altitude_m`] | VERIFIED |
| F5 | Explicit return-to-spawn: a latched background task, a transit budget scaled to distance, never native RTL | VERIFIED (fake connection) |
| F6 | Mission setpoints accepted only in GUIDED mode; the backend never switches mode on its own (for example out of LAND) | VERIFIED |
| F7 | SYSID verification on connect; a mismatch refuses the link | VERIFIED |
| F8 | Fail-closed initialisation: if the ArduPilot connection fails, the mission ends before takeoff with reason `FLIGHT_BACKEND_CONNECT_FAILED` | VERIFIED |
| F9 | Manifest binding: vehicle selection by name, sysid or lowest index; rejects unsafe entries; rewrites fleet, GCS and geofence; checks POIs against the geofence | VERIFIED |
| F10 | Config section `flight_backend:` and CLI flags `--flight-backend`, `--uavsim-manifest`, `--uavsim-vehicle` | VERIFIED |
| F11 | Validation mission `config/uavsim_single_uav_validation.yaml` (two operator test waypoints in open ground, no ground truth) | VERIFIED (kinematic run) |
| F12 | Staged live-validation script `scripts/validate_single_uav_ardupilot.py` (discover, then telemetry, then hover; hover requires `--confirm-flight`) | VERIFIED offline; live stages PLANNED |

---

## 3. Files changed

### 3.1 Modified (4 files; pre-change copies are in the backup directory)

| File | Lines (+/−) | Classes / functions affected |
|---|---|---|
| `src/uavx/flight/ardupilot_interface.py` | +65 / −6 | **New:** `FlightOperationAborted`; `ArduPilotFlightInterface.request_abort()`, `.clear_abort()`, `._sleep()`, `.send_position_target_enu()`. **Changed:** `__init__` adds `_abort_event`. The loop sleeps in `set_mode`, `arm`, `takeoff`, `goto_location_enu`, `hover` and `land` now call `self._sleep()` (6 one-line swaps). No control logic changed. `disarm()` is untouched. |
| `src/uavx/config.py` | +31 / −0 | **New:** `FlightBackendConfig` dataclass. **Changed:** `MissionConfig` gains a `flight_backend` field (default factory, so the default is `mavsdk`); `load_mission_config()` parses the optional `flight_backend:` section. |
| `src/uavx/swarm_orchestrator.py` | +68 / −4 | `SwarmOrchestrator.__init__` gains new keyword arguments `flight_backend`, `uavsim_manifest`, `uavsim_vehicle`, plus the manifest binding. `self.drones` is now typed `Dict[str, FlightBackend]`. `initialize()` has a new ArduPilot branch, and **new** `_initialize_ardupilot_backend()` connects it. `run()` aborts before takeoff if `initialize()` returns False. `shutdown()` uses return-to-spawn for the ArduPilot backend. |
| `scripts/run_swarm_mission.py` | +10 / −0 | `main()`: three new CLI flags passed through to `SwarmOrchestrator` |

### 3.2 New (6 code/config files plus this report)

| File | Lines | Contents |
|---|---|---|
| `src/uavx/flight/backend.py` | 59 | `FlightBackend` (runtime-checkable Protocol), `normalize_flight_backend()`, backend name constants |
| `src/uavx/flight/ardupilot_async_backend.py` | 309 | `AsyncArduPilotBackend` |
| `src/uavx/flight/uavsim_binding.py` | 177 | `load_uavsim_manifest()`, `select_uavsim_vehicle()`, `validate_uavsim_vehicle()`, `apply_uavsim_manifest_to_config()`, `validate_pois_in_geofence()` |
| `src/uavx/tests/test_phase2b_ardupilot_backend.py` | 646 | 28 tests (§5) |
| `config/uavsim_single_uav_validation.yaml` | 102 | Single-UAV validation mission (`flight_backend: ardupilot`) |
| `scripts/validate_single_uav_ardupilot.py` | 140 | Staged live-validation tool |
| `phase_reports/phase_2B/PHASE_2B_IMPLEMENTATION_REPORT.md` | — | This report |

### 3.3 Explicitly not modified (VERIFIED by checksum)

`flight/mavsdk_interface.py`, `flight/uavsim_adapter.py`, `flight/__init__.py`, all `search/`, `mesh/`, `perception/`, `relay/`, `dtn/` and `mule/` modules, `pyproject.toml`, `config/default_mission.yaml`, all pre-existing tests, and the official UAVSim checkout (`git status` clean).

---

## 4. Architecture and integration decisions

**D1. The interface is the existing MAVSDK surface.** `FlightBackend` lists only what the orchestrator already calls, so `MAVSDKInterface` satisfies it without edits and call sites such as `goto_location(lat, lon, alt)` and `return_to_launch()` are unchanged.

**D2. Wrap the adapter, don't rewrite it.** The field-tested `ArduPilotFlightInterface` keeps its blocking algorithms. The only additions are a cooperative abort hook (required for real cancellation) and a single-shot setpoint sender (required for MAVSDK-like fire-and-forget guidance). Legacy scripts never set the abort flag, and `Event.wait(x)` sleeps for exactly x seconds, so their behaviour is unchanged. The existing 5.7 s ArduPilot test still passes with the same timing.

**D3. Concurrency model.**
- pymavlink connections are not thread-safe. Each vehicle therefore gets a `ThreadPoolExecutor(max_workers=1)` (thread name `mavlink-<uav>`) plus an `asyncio.Lock`.
- The telemetry loop polls MAVLink only when the link is idle. It refreshes `state` from the adapter snapshot every 0.2 s regardless, because long operations such as takeoff and return-to-spawn poll the link themselves.
- `asyncio.wait` is used instead of `wait_for`, so the executor future is never cancelled out from under a running thread.

**D4. Cancellation and timeouts.** On cancellation or deadline expiry, the backend sets the adapter's abort event. The worker then raises `FlightOperationAborted` at its next sleep (≤ 0.3 s) and gets a 3 s grace period, and the lock is released. Cancellation always propagates. Timeouts and exceptions return `False` and set `last_error`, which matches `MAVSDKInterface`'s log-and-continue style; the orchestrator gathers with `return_exceptions=True`.

**D5. Command semantics match MAVSDK so the 10 Hz loop timing holds:**

| Command | Behaviour |
|---|---|
| `goto_location` / `hold` | One GUIDED setpoint, returns immediately |
| `takeoff` | Awaited until target altitude (MAVSDK also waits) |
| `return_to_launch` | Starts return-to-spawn in the background and returns |
| `land` | Awaited until disarm |

**D6. Coordinate frames.**
- The orchestrator uses a fixed virtual geodetic frame (`uavx.coordinates`, the PX4 Zurich origin). The backend makes that frame's local ENU identical to UAVSim's world ENU.
- UAVSim states that `LOCAL_POSITION_NED` is relative to the world origin (manual §1; **REPORTED**). The adapter's existing scripts already rely on this.
- Telemetry latitude/longitude are therefore a pure linear projection of local ENU, and commanded latitude/longitude are inverted back exactly. The round trip is tested to 1e-6 m.
- The autopilot's real GPS (UAVSim origin −35.389138, 149.219188) is kept in `backend.true_geo`.

**D7. Return-to-spawn safety.**
- Under ArduPilot, `return_to_launch()` maps to the adapter's explicit `return_to_spawn()` with the manifest spawn ENU.
- Once requested, it is **latched**: later mission `goto`/`hold` calls are refused, so the mission cannot pull the vehicle back out.
- Transit altitude is `return_alt_m` (default 20 m; trees reach 6.5 m per the manual).
- The time budget scales with distance (half nominal speed + 30 s, minimum 90 s).
- `shutdown()` awaits return-to-spawn for airborne vehicles instead of landing in place over the forest.
- Tests assert that neither the RTL nor the SMART_RTL mode is requested and that `MAV_CMD_NAV_RETURN_TO_LAUNCH` is never sent.

**D8. GUIDED-only guidance.** Setpoints are sent only while the vehicle reports GUIDED. If an operator or a failsafe switches mode (for example to LAND), mission setpoints are refused and logged rather than overriding the operator.

**D9. Fail closed.** The heartbeat sysid must equal the manifest sysid. If the connection or the sysid check fails, the backend closes the link, nothing takes off, and `run()` goes straight to shutdown.

**D10. Manifest binding is a pure config transform.**
- `apply_uavsim_manifest_to_config()` deep-copies the config. The fleet becomes exactly the selected vehicle, and its UAV id is the manifest name.
- The GCS position comes from `gcs.pose_enu`. The geofence is the ROI extent plus GCS and spawn, with a 20 m margin.
- Only public manifest fields are read. The manifest has no site locations, and none are used.
- With no selector, the lowest-index vehicle is chosen and logged.

**D11. Scope boundaries.** Search, mesh and AI objects remain constructed but unused in `__init__`, as before Phase 2B. The POI-based `MissionPlanner` still drives the mission.

---

## 5. Tests executed and exact results

### 5.1 Full suite (VERIFIED)

```
~/uavx-env/bin/python -m pytest -p no:cacheprovider -q -rxX     (PYTHONDONTWRITEBYTECODE=1)
112 passed, 1 xfailed in 11.79s        (113 collected; Phase 2A baseline was 85)
python3 -m pytest -p no:cacheprovider -q                         (system interpreter)
112 passed, 1 xfailed in 11.82s
```

- Existing baseline: **85/85 passed**, unchanged from Phase 2A (VERIFIED).
- New file `src/uavx/tests/test_phase2b_ardupilot_backend.py`: **27 passed, 1 xfailed (strict)**.

### 5.2 New tests

| Area | Test | Result |
|---|---|---|
| Selection & init | `test_default_backend_is_legacy_mavsdk` | PASSED |
| | `test_backend_name_validation` | PASSED |
| | `test_both_backends_satisfy_flight_backend_protocol` | PASSED |
| | `test_config_section_selects_ardupilot` | PASSED |
| | `test_initialize_creates_only_ardupilot_backend` (MAVSDK construction forbidden) | PASSED |
| | `test_connect_failure_fails_closed_without_takeoff` | PASSED |
| | `test_legacy_mavsdk_sitl_path_still_selected` | **XFAIL (strict)**: pre-existing `UAVConfig.instance_id` AttributeError |
| | `test_realtime_mode_creates_no_flight_backends` | PASSED |
| Manifest discovery | `test_manifest_binding_uses_manifest_identity_endpoint_and_spawn` (from JSON file on disk) | PASSED |
| | `test_initial_telemetry_starts_at_manifest_spawn` | PASSED |
| | `test_vehicle_selection_rules` | PASSED |
| | `test_unsafe_manifest_entries_rejected` [no endpoint] / [invalid sysid] | PASSED ×2 |
| | `test_empty_or_missing_manifest_fails_fast` | PASSED |
| | `test_binding_without_gcs_or_roi_keeps_config_and_covers_spawn` | PASSED |
| Async commands & telemetry | `test_blocking_command_runs_off_the_event_loop` (≥15 loop ticks during a 0.6 s blocking call) | PASSED |
| | `test_cancellation_aborts_worker_and_releases_link` (cancel latency < 1 s) | PASSED |
| | `test_timeout_and_exceptions_are_reported` | PASSED |
| | `test_connect_refuses_sysid_mismatch` | PASSED |
| | `test_telemetry_is_projected_into_orchestrator_frame` | PASSED |
| | `test_orchestrator_connected_flag_is_not_overwritten_by_sync` | PASSED |
| | `test_goto_converts_frame_and_clamps_altitude` | PASSED |
| | `test_guidance_refused_outside_guided_mode` | PASSED |
| Return-to-spawn | `test_return_to_launch_is_explicit_return_to_spawn_and_latches` | PASSED |
| | `test_shutdown_returns_ardupilot_vehicle_to_spawn_not_land_in_place` | PASSED |
| | `test_real_adapter_return_to_spawn_never_uses_native_rtl` (real `ArduPilotFlightInterface` + fake pymavlink) | PASSED |
| | `test_real_adapter_abort_interrupts_blocking_loop` | PASSED |
| | `test_real_adapter_single_setpoint_mapping` (ENU→NED, yaw ignored) | PASSED |

**Test fidelity.** Every Phase 2B test is **mocked**: either a fake adapter or the real adapter on a fake pymavlink connection. There are **no genuine UAVSim/SITL integration tests**; see §9.

### 5.3 Other verification runs

| Check | Result |
|---|---|
| Kinematic single-UAV smoke run: orchestrator `sim_mode=realtime` (internal kinematics, no autopilot), validation config, synthetic manifest, run from the scratchpad | VERIFIED: `ALL_POIS_COMPLETED`, 2/2 waypoints, PDR 1.0, 0 safety and 0 geofence violations, 24.8 s |
| `validate_single_uav_ardupilot.py --stage discover` (synthetic manifest) | VERIFIED: correct binding printed, rc=0, no network I/O |
| `--stage hover` without `--confirm-flight` | VERIFIED: refuses, rc=1 |
| Missing manifest | VERIFIED: clean error, rc=2 |

### 5.4 Defects found and fixed during this phase

- **Backend `connect()`:** after a sysid mismatch, the follow-up `close()` reset `last_error`, which hid the reason. Found by a test and fixed.
- **Guidance gating** read the synced mode, which can lag. It now reads the adapter's live snapshot.

### 5.5 Incident (reported in full)

- **What happened.** During development, two of my new tests called `orchestrator.shutdown()`. Its `MetricsLogger` writes to the relative `logs/` directory, so it **overwrote the tracked, already-modified `logs/mission_metrics.json`**.
- **Restoration (VERIFIED).** I rebuilt the file as `HEAD` plus the backed-up `git diff` patch. Its SHA-256 `d5d547e3…9f645a` is identical to the pre-Phase-2B snapshot.
- **Evidence.** The test-written copy is kept in the session scratchpad.
- **Prevention.** The tests now route `config.logging.output_dir` into `tmp_path`. A re-run confirmed the file and the `logs/` listing are unchanged.
- **Final state (VERIFIED).** A repo-wide checksum diff shows only the files listed in §3 changed.

---

## 6. Known limitations and blockers

| ID | Item | Status |
|---|---|---|
| L1 | No live run against ArduPilot SITL. Still to confirm live: GUIDED acceptance of `SET_POSITION_TARGET_LOCAL_NED`, arming and takeoff under UAVSim pre-arm checks, and the RTS landing accuracy | **UNKNOWN / BLOCKED pending approval** |
| L2 | **Pre-existing bug:** the legacy MAVSDK SITL path reads `uav_cfg.instance_id`, but `UAVConfig` has no such field, so `initialize()` in `sitl` mode raises `AttributeError`. Not introduced or fixed here; documented by a strict xfail. The `realtime` path is unaffected. | VERIFIED |
| L3 | Adapter behaviour (pre-existing): if the return-to-spawn **transit times out**, `return_to_spawn()` still hovers and **lands where it is**, possibly over the forest. Mitigated by a distance-scaled budget (≥ 90 s); the adapter itself was deliberately not rewritten. | VERIFIED (code reading) |
| L4 | `connect()` uses pymavlink `wait_heartbeat()`, which cannot be aborted. A cancelled connect completes within its own timeout; the single-worker executor keeps later calls serialised behind it. | VERIFIED (code reading) |
| L5 | Speed: commanded setpoints rely on the ArduCopter default `WPNAV_SPEED` (5 m/s). The backend does not send `MAV_CMD_DO_CHANGE_SPEED`. UAVSim's parameter values were not checked. | UNKNOWN |
| L6 | Battery: as with MAVSDK, each telemetry sync overwrites the orchestrator's simulated burn with the autopilot's `SYS_STATUS`. Battery-triggered return therefore depends on SITL battery behaviour. | UNKNOWN |
| L7 | Single UAV only. With several manifest vehicles, exactly one is bound (selector or lowest index). | By design |
| L8 | The manifest MAVLink endpoint is one UDP port that only one process can listen on (manual §5.1, REPORTED). The validation script, `run_swarm_mission.py`, the dashboard and the `verify_*` scripts must not run concurrently against the same vehicle. | REPORTED |
| L9 | Orchestrator logs and CSV latitude/longitude are in the virtual frame, not UAVSim geodetic. The real GPS is only in `backend.true_geo` and is not logged. | VERIFIED |
| L10 | Host platform: Python 3.14 / ROS "lyrical" vs UAVSim's tested Ubuntu 22.04 / ROS 2 Humble (carried over from Phase 2A) | UNKNOWN |
| L11 | Yaw is not commanded (the orchestrator's default `yaw=0` would rotate the airframe needlessly). Camera heading is uncontrolled; the gimbal is not commanded in this phase. | By design |
| L12 | `run_swarm_mission.py` opens `logs/orchestrator_execution.log` at import and writes run logs under `logs/` in the repo (existing behaviour). | VERIFIED (Phase 2A) |

---

## 7. Evidence of backward compatibility

- **VERIFIED.** All 85 pre-existing tests pass, unchanged, on both interpreters, including the four ArduPilot adapter tests with identical timing.
- **VERIFIED.** Without a `flight_backend:` section, `load_mission_config()` yields `backend == "mavsdk"`, and `SwarmOrchestrator` keeps the 8-UAV YAML fleet (`test_default_backend_is_legacy_mavsdk`). `default_mission.yaml` is unmodified.
- **VERIFIED.** `mavsdk_interface.py` is byte-identical (checksum). In `sitl` mode with the default backend, the original `MAVSDKInterface` construction code still runs; the xfail test reaches the same pre-existing `AttributeError` that it raised before this phase.
- **VERIFIED.** Every new orchestrator branch is guarded by `self.flight_backend == "ardupilot"`. The new early return in `run()` triggers only when `initialize()` returns False, and the legacy path always returns True (code inspection).
- **VERIFIED.** `realtime` mode constructs no flight backends (`test_realtime_mode_creates_no_flight_backends`).
- **VERIFIED.** The new CLI flags default to `None`, so the config decides, and the config defaults to `mavsdk`.
- **VERIFIED.** The adapter's only behavioural addition is opt-in: abort is never requested by legacy callers.

---

## 8. Rollback procedure

The backup directory `B=/home/azureuser/uavx-phase2b-backup-20261102T183506` contains:
- pre-change copies of the 4 modified files;
- `phase2b_modified_files.patch` (unified diff);
- `new_files/` (copies of the 6 new files);
- `sha256_before.txt`, `git_status_before.txt` and `tracked_changes_before.patch`.

```bash
B=/home/azureuser/uavx-phase2b-backup-20261102T183506
cd /home/azureuser/uavx-project
# 1) Restore the four modified files
cp -p "$B/swarm_orchestrator.py"   src/uavx/swarm_orchestrator.py
cp -p "$B/config.py"               src/uavx/config.py
cp -p "$B/ardupilot_interface.py"  src/uavx/flight/ardupilot_interface.py
cp -p "$B/run_swarm_mission.py"    scripts/run_swarm_mission.py
#    (equivalent: patch -R -p1 < "$B/phase2b_modified_files.patch")
# 2) Move (do not delete) the Phase 2B files out of the repository
mkdir -p "$B/rolled_back"
while read f; do mkdir -p "$B/rolled_back/$(dirname "$f")"; mv "$f" "$B/rolled_back/$f"; done < "$B/phase2b_new_files.txt"
# 3) Verify against the pre-Phase-2B snapshot
for f in src/uavx/swarm_orchestrator.py src/uavx/config.py src/uavx/flight/ardupilot_interface.py scripts/run_swarm_mission.py; do
  grep " ./$f\$" "$B/sha256_before.txt" | sed 's# ./# #' | sha256sum -c -
done
git status --porcelain=v1 | diff "$B/git_status_before.txt" - && echo "status matches pre-2B"
```

The report directory `phase_reports/` can also be moved out if desired. No commits exist to revert, and no `git reset`, `git clean` or `git checkout` is needed.

---

## 9. Safe single-UAV live validation instructions (each stage needs separate approval)

**Nothing below has been executed.** Each stage is strictly more invasive than the previous one, so stop at the first failure.

### 9.1 Safety prerequisites

1. **Approval.** Obtain explicit operator approval separately for Stage 1 (link only), Stage 2 (flight) and Stage 3 (orchestrated flight).
2. **Runs are judge-recorded.** Per UAVSim manual §7 (REPORTED), every `uavsim up` records a run for the judges (`uavsim_runs/<team>_<UTC>/`, including `ground_truth.json`), and every run must be ended with `uavsim down`. Confirm with the team lead that a practice run is acceptable and which `--team` name to use.
3. **Ground-truth separation.** The autonomy stack must never read `uavsim_runs/*/ground_truth.json` or anything from the dataset-generator workspace (`/home/azureuser/uavx-dataset-generator/CLAUDE.md`). The validation waypoints are operator-chosen open-ground points, not site locations.
4. **Shared VPS resources** (4 vCPU / 16 GB, no GPU, per the dataset workspace notes; REPORTED). Do not start the stack while `clamscan` is running (`pgrep -a clamscan`) or while the dataset render container is running (`docker ps`). Do not touch security services.
5. **Start the official stack with the team's established procedure.** UAVSim manual reference: `./bin/uavsim up scenarios/forest_rescue.yaml --team <team>`; end with `./bin/uavsim down scenarios/forest_rescue.yaml`.
6. **Fresh manifest.** Confirm that `/tmp/uavsim/rescue/manifest.json` was written by the current `uavsim up` (check its mtime).
7. **One client per endpoint.** No other process may be listening on the selected vehicle's `endpoints.mavlink` port: no dashboard, no `verify_*` scripts, no second planner.
8. **Manual takeover available.** Keep the MAVProxy console ready (`tmux attach -t uavsim-rescue`, then pick the drone's window). For emergencies use `mode land` (lands in place; acceptable over the apron or open ground). **Never `rtl`**, which flies into the forest.
9. **Pre-flight state.** The vehicle is on its pad, disarmed, with a GPS fix and pre-arm checks passing.

### 9.2 Commands (from `/home/azureuser/uavx-project`)

**Stage 0: offline binding. No network, no approval needed.**
```bash
~/uavx-env/bin/python scripts/validate_single_uav_ardupilot.py --stage discover \
    --manifest /tmp/uavsim/rescue/manifest.json
```
Pass: the printed sysid, endpoint and spawn match `./bin/uavsim manifest scenarios/forest_rescue.yaml`. Choose `<VEHICLE>` (name or sysid) for the next stages.

**Stage 1: link and telemetry only. No arming, no mode change, no setpoints.**
```bash
~/uavx-env/bin/python scripts/validate_single_uav_ardupilot.py --stage telemetry \
    --vehicle <VEHICLE> --telemetry-s 15
```
Pass: `sysid verified`; ENU within about 1 m of the manifest spawn; `armed=False`; a mode is reported; the GPS fix is present.

**Stage 2: FLIGHT. Takeoff, hold, explicit return-to-spawn, landing on the pad.**
```bash
~/uavx-env/bin/python scripts/validate_single_uav_ardupilot.py --stage hover \
    --vehicle <VEHICLE> --alt 15 --hover-s 10 --return-alt 20 --confirm-flight
```
Pass:
- takeoff reaches at least 13.5 m;
- hold drift stays under about 2 m;
- the final `dist_to_spawn` is ≤ 2 m and the vehicle is disarmed;
- the MAVProxy console shows no `RTL` mode change.

The takeoff altitude is capped at 30 m. Ctrl-C triggers an explicit return-to-spawn.

**Stage 3: FLIGHT. Orchestrated single-UAV validation mission (two open-ground waypoints).**
```bash
~/uavx-env/bin/python scripts/run_swarm_mission.py \
    --config config/uavsim_single_uav_validation.yaml \
    --sim-mode sitl --flight-backend ardupilot --uavsim-vehicle <VEHICLE> \
    --duration 300 --wall-clock-timeout 420 --smoke-test
```
Pass:
- the log shows `UAVSim binding: vehicle=<VEHICLE>`;
- both `VAL_WP_*` are reached and completed;
- shutdown logs `explicit return-to-spawn`;
- the vehicle lands on its pad;
- 0 geofence violations.

Ctrl-C ends with `OPERATOR_CANCELLED`, then shutdown, then return-to-spawn. Logs are written under `logs/smoke_tests/` in the repo.

**After every session:** run `./bin/uavsim down scenarios/forest_rescue.yaml` and record the printed hand-in path and SHA-256.

---

## 10. Recommended next phase (Phase 2C, pending authorization)

1. **Execute live validation Stages 1–3** with approval and capture the evidence: console output, `logs/smoke_tests/<run>/`, and `uavsim review` output. Resolve L1, L5 and L6.
2. **Harden the return-to-spawn transit-timeout fallback (L3).** On transit timeout, hold in GUIDED, alert the operator and retry, instead of landing in place. Add a pad-landing accuracy check.
3. **Fix the pre-existing MAVSDK `instance_id` bug (L2)** under separate approval, so the legacy PX4 SITL path works again. Then convert the strict xfail into a passing test.
4. **Camera and gimbal interface module.** Point the camera down with `MAV_CMD_DO_MOUNT_CONTROL` and consolidate the duplicated ROS 2 frame capture. This prepares for, but does not start, chunk-search integration.

Multi-UAV integration, adaptive or chunk search, AI training and detector integration remain **out of scope until separately authorized**.
