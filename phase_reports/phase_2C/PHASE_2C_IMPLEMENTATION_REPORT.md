# PUSHPAK UAV-X — Phase 2C Implementation Report
## Live Single-UAV Validation and Flight Safety Hardening

| | |
|---|---|
| Date | 2026-11-03 (all times UTC) |
| Repository | `/home/azureuser/uavx-project` (uncommitted working tree; nothing committed, pushed or deleted) |
| Pre-change backup | `/home/azureuser/uavx-phase2c-backup-20261103T180732Z/` |
| Evidence directory | `/home/azureuser/uavx-project/phase_reports/phase_2C/evidence/` |
| Simulator sessions | **One** `uavsim up` (18:14:10) … `uavsim down` (18:54:24), practice team label `pushpak_practice_phase2c` |
| Live flights | 3 (Stage B attempt 2, Stage B attempt 3, Stage C). All landed on the spawn pad and disarmed |

Status tags: **VERIFIED** (checked in this phase by a live run, a test or file inspection), **REPORTED** (stated by an existing source and not independently checked), **PLANNED**, **BLOCKED**, **UNKNOWN**.

---

## 1. Executive summary

- **VERIFIED: practice-run authorization established before launch.**
  - The UAVSim package contains no network-transmission code.
  - The manual says run logs stay local and git-ignored, a hand-in is a deliberate act, and the judged final run happens on the organisers' machine.
  - 13 earlier local runs exist in the same workspace.
  - Nothing was handed in (§3).
- **VERIFIED: Stage A (discover and telemetry) passed** against the fresh manifest.
  - sysid 1 was verified; the vehicle was disarmed in STABILIZE, 0.01 m from the manifest spawn.
  - GPS reached `FIX_6/10` once the autopilot had finished booting.
- **VERIFIED: Stage B (controlled hover) passed on its third attempt.** Two root causes were found and fixed on the way:
  1. **Arming refused** (`3D Accel calibration needed`). Cause: a pre-existing local edit to the UAVSim parameter file. Fix: a minimal **runtime, non-persistent** parameter correction; no pre-arm check was disabled.
  2. **Wall-clock timeouts** expired while the simulation ran at **real-time factor (RTF) ≈ 0.155**. Fix: autopilot-time budgets.
  - Final attempt: takeoff to 13.55 m, a 10 s (autopilot time) hold with 0.00 m drift, guarded return-to-spawn, and **landed and disarmed 0.01 m from spawn**.
- **VERIFIED: Stage C (orchestrated two-waypoint mission) completed.**
  - `ALL_POIS_COMPLETED` (2/2). The passive monitor measured closest approach as VAL_WP_1 0.04 m and VAL_WP_2 0.09 m, at about 20 m altitude.
  - Return-to-spawn outcome `LANDED_AT_SPAWN`, 0.01 m from spawn. 0 geofence violations.
  - **483 speed-limit violations:** the autopilot flies at its 10 m/s `WP_SPD`, while the orchestrator limit is 5 m/s (§7, R3).
- **VERIFIED: native RTL was never commanded or entered** during the whole session. Evidence: the MAVProxy telemetry log (48,462 messages, both directions) and an independent passive monitor.
- **VERIFIED (mocked) and partly VERIFIED (live): Task 3 hardening.** A new guarded return-to-spawn procedure replaces the land-in-place-on-timeout routine for the ArduPilot backend.
  - Budgets use autopilot time.
  - It never overrides an operator mode change and never commands RTL.
  - It lands off-pad only on confirmed open ground, and otherwise holds for a bounded time, tries one escape leg, and then reports.
  - It never disarms in the air.
  - The nominal path is live-VERIFIED twice. The fallback branches are VERIFIED by 26 mocked tests only.
- **BLOCKED (residual safety gaps that cannot be closed from the companion side, §12):**
  - Permanent telemetry loss: the autopilot's GCS failsafe and battery failsafe actions are **disabled** in this SITL configuration.
  - A failed return over the forest combined with a degraded battery.
- **VERIFIED: tests.** 138 passed, 1 xfailed (expected, pre-existing) on both interpreters. That is 112 from Phase 2B plus 26 new. No project data was overwritten (§11).
- **Remaining blocker for repeatability (R1):** the arming fix is runtime-only and is wiped at the next `uavsim up`. A permanent fix needs a team decision about the UAVSim parameter file (§12).

---

## 2. Environment and simulator versions

| Item | Value | Status |
|---|---|---|
| Host | Ubuntu 26.04.1 LTS, **16 vCPU, 62 GiB RAM**, no GPU in use; load stayed below 2.4 throughout | VERIFIED |
| Host Python / pymavlink | `~/uavx-env` Python 3.14.4, pymavlink 2.4.49 (system `python3` 3.14.4 also used for tests) | VERIFIED |
| Host ROS | `/opt/ros/lyrical` present but **not used**; the simulator runs in Docker | VERIFIED |
| Container | `meity_uav_challenge`, image `theamanansari/meity-uav-challenge:latest` (`fffd75d1b83d`, 18 GB), `--network host`, mounts `/home/azureuser/meity_grand_challenge` → `/workspace` | VERIFIED |
| Container OS / ROS / Gazebo | Ubuntu 22.04.5, ROS 2 Humble, Gazebo Sim 8.15.0 (Harmonic) | VERIFIED |
| Autopilot | ArduCopter **V4.7.1**, ArduPilot commit `dbe792162d06`, SITL binary built 2026-10-06; started with `-w` (EEPROM wipe) and defaults `copter.parm`, `gazebo-iris.parm`, `gazebo-iris-gimbal.parm` | VERIFIED |
| MAVProxy / container pymavlink | 1.8.75 / 2.4.50 (Python 3.10.12) | VERIFIED |
| UAVSim | Workspace copy `meity_grand_challenge/uavsim` is **identical to the official clone** `uavx-dataset-generator/UAVSim` @ `ed8037a`, except for two pre-existing local deviations: (a) IMU lines added to `config/gazebo-iris-gimbal.parm`, (b) `gazebo.headless: true` plus the untracked `scenarios/forest_rescue_headless.yaml`. World, site-placement and logging code are unmodified (fair-play rule 3) | VERIFIED (recursive diff) |
| Manifest | schema v4, created `2026-11-03T18:14:27+0000` by this run; 1 vehicle `ardupilot_iris_gimbal_0`, sysid 1, `udp:127.0.0.1:14650`, extra_out `127.0.0.1:14750`, spawn ENU (-356.0, -15.0, 0.195) | VERIFIED |
| Real-time factor | **0.153–0.178** (Gazebo `ruby` process ≈ 1.2 cores, software rendering; host ≈ 93% idle) | VERIFIED |

The outdated 4-vCPU/16 GB notes in the dataset workspace and in the Phase 2B report do not describe this VM.

---

## 3. Official practice-run authorization status

**Status: ESTABLISHED. Practice run permitted; no official submission attempt consumed.** Authorization was established **before** `uavsim up`.

| Evidence | Status |
|---|---|
| User authorization: the Phase 2C brief authorizes proceeding, subject to the practice-run and safety conditions | REPORTED (user) |
| Manual §7: runs are recorded into `uavsim_runs/` **inside the participant's own repository (git-ignored)**; the `.tar.gz` is "what you hand in", a deliberate act | REPORTED |
| Manual §8.4: "The final run is on the organisers' machine with a layout nobody has seen before" | REPORTED |
| No attempt limit, practice restriction or submission count appears in the manual, README, the challenge workspace or the project docs | VERIFIED (search) |
| The `uavsim/` package contains no HTTP, socket upload or submission code; recording is local only | VERIFIED (code search) |
| 13 earlier local runs (`meitychallenge_*`, `testrun_*`, `inspection_*`) already exist in the workspace | VERIFIED |
| This run's archive was **not handed in**: `uavsim_runs/pushpak_practice_phase2c_20261103T181410Z.tar.gz`, sha256 `8efd93ca05f6b16607d3b916d734e306c44b55dade32160f30e9ad0645d74be6` | VERIFIED |

- The run log contains `ground_truth.json`. It was **never opened or read**, and `uavsim review` / `replay` were deliberately not run.
- The team lead should decide whether to keep the practice archive. I did not delete it.

---

## 4. Preflight results (Task 1)

| Check | Result | Status |
|---|---|---|
| Phase 2B report, validation script, orchestrator integration, adapter and backend reviewed | Done. Found an additional hazard: the legacy `return_to_spawn()` **forces GUIDED** (it overrides an operator LAND) as well as landing in place on timeout | VERIFIED |
| Running processes before launch | No Gazebo, ArduPilot, MAVProxy, `clamscan` or project clients; container stopped (exited 137 on 2026-10-25) | VERIFIED |
| MAVLink port conflicts | No host listener on UDP 14650–14659 or 14750–14759 before, between and after stages | VERIFIED |
| Stale state | `run_state.json` and manifest from an **unclosed 2026-10-25 run** (`meitychallenge_20261025T180231Z`). `up` overwrites both. The old run directory was left untouched, not packed and not modified | VERIFIED |
| Container startup | `postCreate.sh` reinstalled the UAVSim Python requirements and rebuilt the 4 Gazebo plugins (this is the container's own command) | VERIFIED |
| `uavsim verify` (static) / `uavsim plan` | 6/6 PASS / "ready" | VERIFIED |
| `uavsim up scenarios/forest_rescue_headless.yaml --team pushpak_practice_phase2c` | rc=0 in 17.9 s | VERIFIED |
| `uavsim verify --live` | 10/10 PASS (sim advancing, 1 vehicle, FDM port owned once, autopilot sysid 1 responding) | VERIFIED |
| Fresh manifest | mtime 18:14:27, `created` 18:14:27. Copied to `evidence/manifest.json` (the container's `/tmp` is not shared with the host) | VERIFIED |
| Autopilot failsafes (read-only) | `FS_GCS_ENABLE=0`, `BATT_FS_LOW_ACT=0`, `BATT_FS_CRT_ACT=0`, `FENCE_ENABLE=0`, `FS_EKF_ACTION=1` (LAND), `FS_THR_ENABLE=1`, `FS_DR_ENABLE=2` (RTL), `WP_SPD=10 m/s`, `WP_SPD_UP=2.5`, `WP_SPD_DN=1.5`, `LAND_SPD_MS=0.5`, `RTL_ALT_M=15`, `DISARM_DELAY=10`. **None were changed** | VERIFIED |

The scenario used is the team's established single-UAV headless procedure (Phase 2 Docker report; the GUI is unavailable on this headless VM). Ground truth was never read. The only inputs were the manifest, MAVLink telemetry and parameter reads.

---

## 5. MAVLink connectivity results (Stage A)

| Item | Result | Status |
|---|---|---|
| Discover (offline) | `ardupilot_iris_gimbal_0`, sysid 1, `udp:127.0.0.1:14650`, spawn (-356.00, -15.00, 0.195), camera `/ardupilot_iris_gimbal_0/gimbal_cam/image_raw`, GCS (-365, 0); rc=0 | VERIFIED |
| Heartbeat and SYSID | Heartbeat in 1.4 s; observed sysid 1 = manifest sysid | VERIFIED |
| Mode / arming | STABILIZE, `armed=False` | VERIFIED |
| Spawn position | ENU (-356.00, -14.99, 0.19), **0.01 m** from the manifest spawn | VERIFIED |
| GPS, first run (18:14:57, about 40 s after autopilot start) | `FIX_0/0`. **Did not meet the criterion.** Diagnosed with a read-only probe (`04_stageA_gps_probe.txt`): at 18:15:37 `GPS_RAW_INT fix=6 sats=10`, `AHRS_EKF_TYPE=10` (SITL ideal AHRS) | VERIFIED |
| GPS, one diagnostic re-run (18:16:22) | `FIX_6/10`; the adapter parses GPS correctly. The first reading was boot-time GPS acquisition, not an adapter defect | VERIFIED |
| Commands sent in Stage A | None (telemetry stage). The probes sent only `PARAM_REQUEST_READ` | VERIFIED |

---

## 6. Hover and return-to-spawn results (Stage B)

The validation altitude follows Phase 2B §9: takeoff 15 m (capped at 30 m), hold 10 s, return transit 20 m (trees reach 6.5 m per the manual).

| Attempt | What happened | Status |
|---|---|---|
| 1 (18:17:15) | GUIDED accepted, then **arm refused 20×**: `PreArm/Arm: 3D Accel calibration needed`. No flight. The vehicle stayed disarmed on the pad | VERIFIED |
| Diagnosis | ArduPilot `AP_InertialSensor::accel_calibrated_ok_all()` fails when an **unused** accel slot (index ≥ accel count) has offsets or non-unit scaling. The workspace's local parameter edit `INS_ENABLE_MASK 1` leaves one accel, but stock `copter.parm` sets `INS_ACC2OFFS_*=0.001` and `INS_ACC2SCAL_*=1.001`. Confirmed live: `INS_ACC_ID=0x002a0204` (ok), `INS_ACC2OFFS_X=0.001`, `INS_ACC2SCAL_X=1.001`. The earlier Phase 2 report's claim that these edits fixed arming is **REPORTED only** and was not reproduced | VERIFIED (source + live params) |
| Fix 1 (18:20:05) | Runtime `PARAM_SET` of the unused slot only: `INS_ACC2OFFS_X/Y/Z=0`, `INS_ACC2SCAL_X/Y/Z=1` (`param_fix_unused_accel2.py`). This matches the stated intent of the earlier edit ("leaving unused secondary sensors at zero"). No arming check disabled; `ARMING_SKIPCHK=0` throughout. Not persistent: the `-w` wipe removes it at the next start. The SYS_STATUS pre-arm health bit went **True** | VERIFIED |
| 2 (18:20:34) | Arm accepted on the first try. NAV_TAKEOFF accepted, but the adapter's **30 s wall-clock climb wait ended at 0.83 m** (RTF 0.154 means 30 s wall ≈ 4.6 s sim). The legacy return-to-spawn climbed to 20 m and arrived over the pad, but its **27 s wall landing wait expired at 18.89 m**, then it sent a **non-forced disarm in the air** (refused by ArduPilot, result 4) and the script disconnected. The vehicle continued in LAND and **touched down and disarmed at 18:26:46, 0.01 m from spawn**. Only GUIDED and LAND were used | VERIFIED |
| Fix 2 | Autopilot-time budgets: RTF-scaled takeoff wait; guarded return-to-spawn with autopilot-time legs and wall-clock caps (§8); hold duration measured in autopilot seconds. Tested offline (138 passed) before the re-run | VERIFIED |
| 3 (18:36:39) **PASS** | Arm on first request (pre-arm checks active, no force). Takeoff complete at **13.55 m** (criterion ≥ 13.5) after 66 s wall. Hold of 10 s autopilot time: **0.00 m horizontal drift**. Guarded return-to-spawn: climb leg to 20 m (arrived, vertical error 1.67 m), transit (already over the pad), LAND confirmed 0.5 s after request, autopilot disarm at 18:44:06. Outcome **`LANDED_AT_SPAWN`, 0.01 m from spawn**; rc=0 | VERIFIED |
| Timing, attempt 3 | Airborne **392 s wall = 60.0 s sim, RTF 0.153**. Max altitude 20.07 m | VERIFIED |
| Native RTL | Never requested or entered: passive monitor plus tlog audit (§11). Commands seen: 176 (set mode), 400 (arm), 22 (takeoff) | VERIFIED |

The failure protocol was followed: each diagnosed issue had one minimal fix and exactly one re-run, with a single simulator launch overall. No repeated launches were used to wait out an intermittent fault.

---

## 7. Orchestrated mission results (Stage C)

Command (run with cwd = evidence directory so that the relative `logs/` lands there, not over the repository's tracked `logs/mission_metrics.json`):

```
~/uavx-env/bin/python -u scripts/run_swarm_mission.py --config config/uavsim_single_uav_validation.yaml \
  --sim-mode sitl --flight-backend ardupilot --uavsim-manifest <evidence>/manifest.json \
  --uavsim-vehicle ardupilot_iris_gimbal_0 --duration 300 --wall-clock-timeout 420 --smoke-test \
  --log-dir <evidence>/stageC_run
```

| Check | Result | Status |
|---|---|---|
| Binding | `UAVSim binding: vehicle=ardupilot_iris_gimbal_0 sysid=1 endpoint=udp:127.0.0.1:14650 spawn_enu=(-356.0,-15.0,0.20) gcs=(-365.0,0.0) geofence x[-385,270] y[-270,270]` | VERIFIED |
| Takeoff | Arm on the first request; takeoff complete at 18.02 m (90% of 20) after 76 s wall | VERIFIED |
| VAL_WP_1 (-320, 0, 20) | Orchestrator: reached at T+55.5 s (dist_3d 0.09 m), 3 s dwell, survey complete. Monitor: closest approach **0.04 m** at sim_t 305.1 s, alt 19.9 m | VERIFIED |
| VAL_WP_2 (-290, 15, 20) | Orchestrator: reached at T+108.9 s (0.15 m), survey complete. Monitor: **0.09 m** at sim_t 312.1 s | VERIFIED |
| Termination | `ALL_POIS_COMPLETED`, 100% (2/2), PDR 1.0 (10/10), rc=0 | VERIFIED |
| Return-to-spawn | Shutdown → `return_to_launch` → guarded procedure: transit (budget 59 s autopilot time) arrived (horizontal 1.87 m), LAND confirmed, disarm 18:52:54, **`LANDED_AT_SPAWN` 0.01 m**; final monitor ENU (-356.00, -15.01, 0.19) | VERIFIED |
| Geofence / terrain | 0 geofence violations. Track x ∈ [-356.0, -290.1], y ∈ [-15.0, 15.0]: open ground only; the forest edge at x = -250 was never approached | VERIFIED |
| Safety state | **483 speed violations** (orchestrator limit 5.0 m/s, observed up to 9.52 m/s; monitor peak 10.00 m/s = `WP_SPD`). The backend sends no `MAV_CMD_DO_CHANGE_SPEED` (Phase 2B L5, now resolved as a real gap). The console line "Zero safety violations" contradicts the summary (483) and is misleading | VERIFIED |
| Native RTL | Never (§11) | VERIFIED |
| Wall vs sim | Mission loop 116 s wall; loop plus shutdown 387.3 s wall. Airborne **422 s wall = 75.2 s sim (RTF 0.178)**. WP_1 → WP_2: 47 s wall = 7.0 s sim. The orchestrator's "Mission / Sim Duration: 0.00 s" is a metrics defect in sitl mode | VERIFIED |
| Orchestrator clock | Mission time, dwell (3 s wall ≈ 0.5 s sim), RTH deadline and the simulated battery burn are wall-clock. Acceptable for this validation; incorrect for real missions at RTF ≈ 0.16 | VERIFIED (code + run) |
| Battery | Autopilot `SYS_STATUS` reported 100% throughout every flight, so battery-driven behaviour could not be exercised live (Phase 2B L6 remains) | VERIFIED |

---

## 8. Flight-safety changes (Task 3)

**Problem (VERIFIED, both in code and live in attempt 2).** The legacy `ArduPilotFlightInterface.return_to_spawn()`:
- forces GUIDED, overriding an operator's LAND;
- budgets in wall-clock time, which fails at RTF 0.155;
- **lands in place** after a transit timeout, possibly over the forest;
- may send a disarm while airborne when landing confirmation times out.

**Fix.** A new `GuardedReturnToSpawn` (`src/uavx/flight/guarded_rts.py`) is used by `AsyncArduPilotBackend` for every `return_to_launch()` / `return_to_spawn()` / shutdown recovery. The legacy routine is **unchanged** and remains only for legacy scripts.

| Requirement | Behaviour | Status |
|---|---|---|
| Sim-time aware | Leg budgets are measured in autopilot time (`time_boot_ms` from LOCAL_POSITION_NED / GLOBAL_POSITION_INT / ATTITUDE). Each leg also has a wall-clock cap (budget ÷ 0.05) | VERIFIED (tests, live) |
| Never silently land over unsafe terrain | On transit timeout or no progress (< 1 m in 30 autopilot s), it lands in place **only if confirmed fresh telemetry** places the vehicle in the manifest-derived open-ground zone (x from GCS to forest edge − 10 m, y within the ROI). If the manifest lacks a GCS or ROI, no off-pad landing is ever allowed | VERIFIED (tests) |
| Bounded, observable fallback | Over unsafe terrain: (1) hold at ≥ transit altitude for 30 autopilot s with an ERROR "OPERATOR ATTENTION" log; (2) one **escape leg** to the nearest open ground, then land there; (3) otherwise a final hold setpoint, a CRITICAL "OPERATOR ACTION REQUIRED" log and outcome `HOLDING_UNSAFE_TERRAIN`. Every phase is recorded in `events` and the backend's `rts_outcome` | VERIFIED (tests) |
| Degraded battery | The autopilot battery (SYS_STATUS) below 20% **skips the hold window** and goes straight to the escape leg | VERIFIED (tests) |
| Operator authority / emergency LAND | Never switches into GUIDED. If the vehicle is not in GUIDED at start, it does nothing. Any mode or arming change it did not make ends the procedure immediately (`OPERATOR_OVERRIDE`) with **no further commands**. MAVProxy `mode land` therefore always wins | VERIFIED (tests) |
| Missing telemetry | Freshness requires a real position message (new `position_received` flag) less than 5 s old. When telemetry is stale, it only **re-sends the current non-landing target** (ignored by ArduPilot outside GUIDED) for up to 30 s, never lands or changes mode, then returns `TELEMETRY_LOST`. With no telemetry at start it sends nothing | VERIFIED (tests) |
| Failed landing confirmation | Landing is confirmed only by the autopilot reporting disarmed. Budget: altitude ÷ 0.5 m/s + 30 s. On expiry: `LANDING_UNCONFIRMED`, stays in LAND, **no in-air disarm**. One normal (non-forced) disarm is sent only when on the ground for 15 s. LAND rejected twice → `LANDING_UNCONFIRMED`, vehicle left holding in GUIDED. Off-pad touchdown → `LANDED_OFF_PAD` (not reported as success) | VERIFIED (tests) |
| Safe climb | If below the transit altitude, it first climbs vertically in place | VERIFIED (tests, live Stage B) |
| No native RTL | Only GUIDED setpoints and LAND are ever commanded | VERIFIED (tests, live tlog) |
| Autopilot failsafes untouched | No failsafe parameter is read-modified or disabled by code. The only parameter write in this phase was the documented manual runtime fix (§6) | VERIFIED |
| Cancellation | Every wait goes through the adapter's abortable `_sleep()`; cancellation stops it within one tick | VERIFIED (tests) |
| MAVSDK/PX4 behaviour unchanged | `mavsdk_interface.py` and `UAVTelemetryState` are byte-identical. The MAVSDK shutdown branch is untouched | VERIFIED (checksum) |

Also changed:
- **Takeoff.** The adapter's wall-clock climb wait is scaled by the measured RTF: `max(30 s, 30 s ÷ RTF)`, assuming RTF 0.1 until measured. The outer deadline is that value + 70 s.
- **Validation script.** The hold is measured in autopilot seconds and reports maximum drift. It prints the RTF, autopilot time, safe zone and RTS outcome.

Not live-exercised: the timeout, escape, telemetry-loss, operator-override and landing-unconfirmed branches. They are mock-VERIFIED only. Live fault injection over open ground is PLANNED for Phase 2D.

---

## 9. Exact code changes and file paths

Backup copies of all pre-change files and the unified diff: `/home/azureuser/uavx-phase2c-backup-20261103T180732Z/` (`phase2c_modified_files.patch`, also copied to `evidence/24_phase2c_modified_files.patch`).

### 9.1 Modified (5 files)

| File | +/− | Change |
|---|---|---|
| `src/uavx/flight/ardupilot_interface.py` | +15 / −0 | **Additive only.** `autopilot_time_s` (from `time_boot_ms`), `position_received` flag, new `return_to_spawn_guarded()` entry point. Legacy `return_to_spawn()`, `land()`, `takeoff()` unchanged |
| `src/uavx/flight/ardupilot_async_backend.py` | +49 / −16 | Constructor takes `safe_landing_zone` and `rts_policy`. New `rtf_estimate`, `_update_rtf()`, `wall_seconds_for()`; `rts_outcome`. `takeoff()` uses an RTF-scaled climb wait. `_return_to_spawn_once()` calls the guarded procedure (hard cap 3600 s). Removed `_rts_budget_s()` and the unused `import math` |
| `src/uavx/swarm_orchestrator.py` | +2 / −0 | Passes `safe_zone_from_manifest(self.uavsim_manifest)` to the ArduPilot backend (ArduPilot branch only) |
| `scripts/validate_single_uav_ardupilot.py` | +23 / −6 | Safe zone from the manifest; hold in autopilot seconds with drift report; prints RTF, autopilot time and RTS outcome |
| `src/uavx/tests/test_phase2b_ardupilot_backend.py` | +12 / −4 | Intended behaviour change only. The fake orchestrator backend accepts `safe_landing_zone`; the fake adapter exposes `return_to_spawn_guarded`. `test_return_to_launch_is_explicit_return_to_spawn_and_latches` now asserts the guarded procedure is used and the legacy routine is not. `test_real_adapter_return_to_spawn_never_uses_native_rtl` pushes one HEARTBEAT, because the guarded path requires a confirmed armed state. Its RTL, LAND and first-setpoint assertions are unchanged |

### 9.2 New (2 code files, plus evidence and this report)

| File | Lines | Contents |
|---|---|---|
| `src/uavx/flight/guarded_rts.py` | 366 | `RtsOutcome`, `SafeLandingZone`, `safe_zone_from_manifest()`, `RtsPolicy`, `RtsResult`, `GuardedReturnToSpawn` |
| `src/uavx/tests/test_phase2c_guarded_rts.py` | 472 | 26 tests with a kinematic fake autopilot on a simulated clock |

### 9.3 Not modified (VERIFIED by repo-wide checksum)

- `flight/mavsdk_interface.py`, `flight/uavsim_adapter.py`, `flight/uavsim_binding.py`, `config.py`, all configs (including `uavsim_single_uav_validation.yaml` and `default_mission.yaml`), and all other modules and tests.
- `logs/mission_metrics.json` (sha256 `d5d547e3…9f645a`, unchanged).
- Outside the repo: the official UAVSim clone (`git status` clean, `ed8037a`) and the challenge workspace. Its `git status` is identical to before; the only additions are this run's git-ignored `uavsim_runs/pushpak_practice_phase2c_*` and the container-rebuilt `uavsim/build/`.
- `UAVConfig.instance_id` (Phase 2B L2) is documented, not fixed. It did not block Phase 2C.

---

## 10. Exact automated test counts

| Run | Result | Status |
|---|---|---|
| Baseline before any change (`~/uavx-env`) | **112 passed, 1 xfailed** in 13.51 s | VERIFIED |
| Final, `~/uavx-env/bin/python -m pytest -p no:cacheprovider -q -rxX` (`PYTHONDONTWRITEBYTECODE=1`) | **138 passed, 1 xfailed** in 10.52 s (139 collected) | VERIFIED |
| Final, system `python3 -m pytest …` | **138 passed, 1 xfailed** in 13.87 s | VERIFIED |
| New file only (`-v`) | **26 passed** in 0.96 s | VERIFIED |

**Expected failure (1):** `test_legacy_mavsdk_sitl_path_still_selected`, a strict xfail. The pre-existing bug is that the legacy MAVSDK SITL path reads `UAVConfig.instance_id`, which the dataclass lacks. It is unchanged from Phase 2B.

**New tests mapped to the required categories (all mocked):**

| Category | Tests |
|---|---|
| Timeout | `test_transit_timeout_on_open_ground_lands_in_place`, `test_nominal_return_under_slow_simulation_lands_at_spawn` (exceeds the legacy 90 s wall budget at RTF 0.155), `test_takeoff_timeout_scales_with_measured_real_time_factor`, `test_takeoff_timeout_is_never_shorter_than_legacy_value` |
| Failed navigation | `test_failed_navigation_over_forest_never_lands`, `test_failed_navigation_over_forest_escapes_to_open_ground_then_lands`, `test_low_battery_skips_the_hold_window`, `test_without_a_safe_zone_no_off_pad_landing_is_ever_commanded`, `test_backend_records_rts_outcome_and_reports_failure_honestly` |
| Operator interruption | `test_operator_land_during_transit_is_never_overridden`, `test_return_not_started_when_operator_mode_active`, `test_operator_mode_change_during_landing_is_respected`, `test_cancellation_stops_the_procedure_promptly` |
| Missing telemetry | `test_missing_telemetry_resends_target_and_gives_up_without_landing`, `test_telemetry_dropout_recovers_and_return_completes`, `test_no_telemetry_at_start_sends_nothing`, `test_real_adapter_guarded_rts_never_sends_rtl_and_policy_is_bounded` |
| Failed landing confirmation | `test_failed_landing_confirmation_never_disarms_in_the_air`, `test_land_mode_rejected_is_reported_and_vehicle_left_holding`, `test_on_ground_but_armed_gets_one_normal_disarm`, `test_landing_off_pad_is_not_reported_as_success` |
| Other | `test_low_vehicle_climbs_in_place_before_transit`, `test_disarmed_vehicle_is_not_airborne`, `test_safe_zone_from_manifest_is_open_ground_between_gcs_and_forest`, `test_safe_zone_from_live_manifest_file`, `test_real_adapter_parses_autopilot_time_from_time_boot_ms` |

**Defect found by a new test and fixed:** `UAVTelemetryState.last_position_update_s` defaults to construction time. A link that never delivered a position therefore looked fresh for 5 s. The adapter now records `position_received`. `UAVTelemetryState` (MAVSDK side) was left unchanged.

Successful flight is claimed **only** from the live runs in §5–§7, never from these tests.

---

## 11. Simulation logs and evidence locations

All files are in `/home/azureuser/uavx-project/phase_reports/phase_2C/evidence/`:

| File | Contents |
|---|---|
| `00_uavsim_up.txt`, `01_uavsim_verify_live.txt`, `20_uavsim_down.txt` | Simulator start, live verify (10/10), end (hand-in path and sha256) |
| `manifest.json`, `mav_boot.parm`, `13_boot_param_dump_subset.txt`, `12_failsafe_params.txt` | Fresh manifest; MAVProxy boot parameter dump; failsafe and speed parameters |
| `02_stageA_discover.txt`, `03_stageA_telemetry.txt`, `04_stageA_gps_probe.txt`, `05_stageA_telemetry_rerun.txt` | Stage A |
| `06_…`, `07_stageB_hover.txt`, `08_stageB_param_probe.txt`, `09_stageB_param_fix.txt` | Stage B attempt 1, diagnosis, runtime fix |
| `10_…`, `11_stageB_hover_rerun.txt` | Stage B attempt 2 (wall-clock timeouts; autonomous LAND completion) |
| `14_stageB_final_passive_monitor.txt`, `15_stageB_hover_final.txt` | Stage B attempt 3 (PASS) |
| `16_orchestrator_log_size_before.txt`, `17_stageC_passive_monitor.txt`, `18_stageC_orchestrated_mission.txt`, `stageC_run/` (telemetry, positions, safety envelopes, summary, verified metrics), `logs/mission_metrics.json` | Stage C |
| `mav.tlog`, `19_tlog_rtl_audit.txt` | Full MAVProxy telemetry log 18:14:20–18:54:09 (48,462 messages). Audit: COMMAND_LONG only 410 / 176 / 400 / 22; no SET_MODE; modes STABILIZE→GUIDED→LAND→GUIDED→LAND→GUIDED→LAND; **RTL command sent: False; RTL/SMART_RTL entered: False** |
| `21_…`, `22_…`, `23_pytest_phase2c_verbose.txt` | Test outputs |
| `24_phase2c_modified_files.patch` | Exact diff of the modified files |
| `passive_monitor.py`, `gps_probe.py`, `param_probe.py`, `param_fix_unused_accel2.py` | Evidence tools. The monitor binds the manifest's second output and transmits nothing |

Simulator-side run log: `/home/azureuser/meity_grand_challenge/uavsim/uavsim_runs/pushpak_practice_phase2c_20261103T181410Z{,.tar.gz}` (3,810 pose samples). Not opened.

**Data-integrity verification (VERIFIED, repo-wide sha256 before and after):**
- Modified: only the 5 files in §9.1, plus `logs/orchestrator_execution.log`. That file is the runner's existing append-only log (Phase 2B L12). It grew from 722,064 to 806,951 bytes, and the original 722,064-byte prefix is byte-identical (sha256 `86792d10…`).
- Added: 2 code files plus evidence. Removed: none. No `__pycache__` written.
- Git status differs from before only by the new untracked `src/uavx/flight/guarded_rts.py`; the other new files sit in already-untracked directories.

**Process incidents (both VERIFIED, neither affected the vehicle):**
1. A `pkill -f passive_monitor.py` matched and killed its own shell before any command was sent. It was re-issued without `pkill`; processes are now stopped by PID.
2. The Stage B monitor (1500 s) was still bound to the second output when the Stage C monitor started. Both bound (address reuse) and the newer socket received the traffic. The orchestrator's endpoint (14650) was never shared. Both monitors were stopped by PID afterwards.

The container was stopped again after the session, restoring its prior state.

---

## 12. Remaining blockers and risks

| ID | Item | Status |
|---|---|---|
| R1 | **Arming fix is not persistent.** Every `uavsim up` (with `-w`) restores `INS_ACC2OFFS/SCAL` from `copter.parm`, so arming is refused again until the runtime fix is re-applied. A permanent fix means editing `meity_grand_challenge/uavsim/config/gazebo-iris-gimbal.parm`: either revert to the official file or add `INS_ACC2OFFS_*=0` / `INS_ACC2SCAL_*=1`. That is outside this repo and needs a team decision | **BLOCKED (decision needed)** |
| R2 | **Official-configuration compatibility.** The organisers run the official parameter file. Whether the stock configuration arms in this Gazebo model (the earlier Phase 2 report claims "Accels inconsistent") is untested. Our stack must not depend on a local parameter deviation | UNKNOWN |
| R3 | **Speed limit not enforced.** The autopilot flies at 10 m/s against the orchestrator's 5 m/s (483 violations). Misleading "Zero safety violations" console line | VERIFIED (open) |
| R4 | **Permanent telemetry loss.** `FS_GCS_ENABLE=0` and battery failsafe actions are 0, so after `TELEMETRY_LOST` the vehicle holds its last GUIDED target (usually the spawn at 20 m) until the battery is exhausted. No companion-side action can be confirmed without telemetry; changing failsafes was out of bounds | **BLOCKED** |
| R5 | **Failed return over the forest with a degraded battery.** After the bounded hold and escape attempts, the result is `HOLDING_UNSAFE_TERRAIN` with a critical alert; there is no safe automatic option | **BLOCKED (by design: reported, not guessed)** |
| R6 | `FS_DR_ENABLE=2`: a dead-reckoning failsafe would trigger **RTL toward the forest centre**. `FS_EKF_ACTION=1` lands in place. Neither was changed | VERIFIED (risk) |
| R7 | The safe-landing zone is derived from the manual's layout description (open ground between apron and forest, across the ROI's y-extent). Terrain outside the flown band was not inspected (ground-truth/world reading is forbidden) | REPORTED |
| R8 | Guarded fallback branches are mock-tested only | VERIFIED (tests) / UNKNOWN (live) |
| R9 | Orchestrator timing (dwell, deadlines, battery model, "Sim Duration 0.00 s") is wall-clock while RTF ≈ 0.15–0.18 | VERIFIED (open) |
| R10 | Autopilot battery stays at 100% in SITL; battery-triggered return cannot be exercised live | VERIFIED (open) |
| R11 | When a return ends `LANDING_UNCONFIRMED` the client disconnects while ArduPilot continues LAND autonomously (seen in attempt 2, landed safely). The operator must watch MAVProxy | VERIFIED (risk) |
| R12 | Legacy `land()` (explicit `backend.land()` and legacy scripts) still sends a non-forced disarm on timeout. ArduPilot refused it in the air (observed 18:22:30). It is not used by the return or shutdown path | VERIFIED (risk) |
| R13 | Pre-existing `UAVConfig.instance_id` bug (legacy MAVSDK SITL) | VERIFIED (documented, not fixed) |
| R14 | Cosmetic: the validation script prints `takeoff FAILED: None` when the adapter returns False without an exception | VERIFIED (open) |
| R15 | Unclosed 2026-10-25 run directory remains unpacked in the challenge workspace (pre-existing; left untouched) | VERIFIED |

---

## 13. Rollback procedure

```bash
B=/home/azureuser/uavx-phase2c-backup-20261103T180732Z
cd /home/azureuser/uavx-project
# 1) Restore the five modified files (pre-Phase-2C copies)
cp -p "$B/ardupilot_interface.py"           src/uavx/flight/ardupilot_interface.py
cp -p "$B/ardupilot_async_backend.py"       src/uavx/flight/ardupilot_async_backend.py
cp -p "$B/swarm_orchestrator.py"            src/uavx/swarm_orchestrator.py
cp -p "$B/validate_single_uav_ardupilot.py" scripts/validate_single_uav_ardupilot.py
cp -p "$B/test_phase2b_ardupilot_backend.py" src/uavx/tests/test_phase2b_ardupilot_backend.py
#    (equivalent: patch -R -p1 < "$B/phase2c_modified_files.patch")
# 2) Move (do not delete) the two new code files out of the repository
mkdir -p "$B/rolled_back"
while read f; do mkdir -p "$B/rolled_back/$(dirname "$f")"; mv "$f" "$B/rolled_back/$f"; done < "$B/phase2c_new_files.txt"
# 3) Optional: restore the runner log to its pre-phase size (pure append, verified)
truncate -s 722064 logs/orchestrator_execution.log
# 4) Verify against the pre-Phase-2C snapshot
for f in src/uavx/flight/ardupilot_interface.py src/uavx/flight/ardupilot_async_backend.py src/uavx/swarm_orchestrator.py \
         scripts/validate_single_uav_ardupilot.py src/uavx/tests/test_phase2b_ardupilot_backend.py logs/orchestrator_execution.log; do
  grep " ./$f\$" "$B/sha256_before.txt" | sed 's# ./# #' | sha256sum -c -
done
git status --porcelain=v1 | diff "$B/git_status_before.txt" - && echo "status matches pre-2C"
```

- `phase_reports/phase_2C/` can be moved out if desired.
- The runtime parameter change needs no rollback; it was erased when the SITL instance stopped and is wiped by `-w` at the next start.
- The practice run archive in `meity_grand_challenge/uavsim/uavsim_runs/` is left for the team to keep or remove.
- No commits exist, and no `git reset`, `clean` or `checkout` is needed.

---

## 14. Recommended Phase 2D scope

1. **Resolve R1/R2 under team approval.** Decide the parameter file; test arming with the **official** `gazebo-iris-gimbal.parm`. If stock arming fails, find a fix that does not rely on deviations the organisers' machine will not have.
2. **Enforce the speed limit (R3).** Send `MAV_CMD_DO_CHANGE_SPEED` (or set the GUIDED speed) from the backend; re-fly Stage C to zero speed violations; correct the console summary.
3. **Live fault injection of the guarded fallbacks (R8)** over the open-ground band only:
   - operator `mode land` during transit;
   - client-side telemetry stop;
   - forced transit timeout via a short-budget `RtsPolicy`;
   - landing-confirmation timeout.
4. **Failsafe policy decision (R4–R6).** Decide with the team whether and how GCS-loss, battery and dead-reckoning failsafe actions should be configured for UAVSim (never RTL; home is the forest centre), then re-evaluate the BLOCKED items.
5. **Sim-time orchestrator clock (R9).** Drive dwell, deadlines and the battery model from autopilot time; fix the "Sim Duration" metric.
6. **Optional performance work.** RTF is limited by single-process software rendering (16 vCPUs mostly idle); evaluate GPU or rendering options so live tests take less wall time.
7. **Fix `UAVConfig.instance_id` (R13)** under separate approval and convert the strict xfail into a passing test.

Multi-UAV integration, adaptive frontier search and AI training remain **out of scope** until separately authorized. None were started in Phase 2C.
