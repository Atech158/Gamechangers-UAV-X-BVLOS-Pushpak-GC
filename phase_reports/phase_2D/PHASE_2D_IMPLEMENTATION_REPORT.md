# PUSHPAK UAV-X — Phase 2D Implementation Report
## Flight Compliance, Simulation Timing and Reliability

| | |
|---|---|
| Date | 2026-11-04 (all times UTC) |
| Repository | `/home/azureuser/uavx-project` (uncommitted working tree; nothing committed, pushed or deleted) |
| Pre-change backup | `/home/azureuser/uavx-phase2d-backup-20261104T085749Z/` |
| Evidence | `phase_reports/phase_2D/evidence/` |
| Simulator sessions | 2, both practice runs authorized by the user for this phase (team label `pushpak_practice_phase2d`) |
| Live flights | 2. No physical aircraft involved |

Status tags: **VERIFIED** (checked in this phase by a live run, test or file inspection), **REPORTED** (stated by an existing source, not independently checked), **PLANNED**, **BLOCKED**, **UNKNOWN**.

### Task status

| Task | Status | Basis |
|---|---|---|
| 1. Speed compliance | **VERIFIED** (live) | 2 live flights. Peak 4.959 m/s against the 5.0 m/s limit, 0 of 372 samples over the limit on the full mission, confirmed from the raw telemetry log |
| 2. Accelerometer arming | **VERIFIED** (live, one vehicle, 2 fresh starts) | The official parameter file arms on the first request with no correction. Full 4-vehicle official scenario **UNKNOWN** (B6) |
| 3. Simulation-time accounting | **VERIFIED** (deterministic tests; live on the normal path) | Dwell measured at 3.0 s of autopilot time at RTF about 0.15. Pause and hang detection are mock-tested only |
| 4. Failsafe hardening | **BLOCKED** (in part) | Matrix and smallest safe changes done. Operator takeover live-VERIFIED. All other branches mock-tested only. Three cases need a policy decision (B1–B3) |

---

## 1. Executive summary

- **Speed.** The same two-waypoint mission as Phase 2C went from 59 of 299 samples above 5 m/s (peak 10.004 m/s) to **0 of 372 (peak 4.959 m/s)**. The cause was that nothing ever lowered ArduCopter's 10 m/s default. The autopilot accepted every speed command (53 of 53).
- **Arming.** Phase 2C's "3D Accel calibration needed" came from a **local edit to the workspace parameter file**, not from the simulator. The official file arms on the first request with all checks active and no correction. The earlier report's explanation (uncalibrated random drift, `SIM_ACC2_BIAS`) is refuted: that value is 0.
- **Time.** Mission time, dwell, deadlines and endurance now run on the autopilot's clock, and health checks run on a monotonic wall clock. A 3 s dwell now lasts 3.0 s of simulation time; in Phase 2C it lasted about 0.5 s.
- **Reporting.** A mission with recorded violations can no longer be described as compliant. The hard-coded "Zero safety violations" text is gone, and the speed result now covers the whole flight, including takeoff and the return leg.
- **Failsafe.** A decision matrix and policy module exist. A live operator `mode land` was respected: the mission ended and no return was started.
- **Bugs found on the way (all fixed for the ArduPilot path, all mock-tested):**
  - a failed takeoff did not stop the mission;
  - a battery reading that jumped straight below 10% never triggered a return;
  - SITL battery reads a constant 100%, so the autopilot's report alone can never trigger a battery return.
- **What this does not prove.** No total-signal-loss resilience is claimed. Link loss, GPS loss, battery, navigation-failure and paused-simulation behaviour have **not** been exercised live, because no documented injection procedure exists.

**Declaration: see the end of this report.**

---

## 2. Hardware and software environment

| Item | Value | Status |
|---|---|---|
| Host | Ubuntu 26.04, 16 vCPU, 62 GiB RAM, no GPU in use | VERIFIED |
| Host Python | `~/uavx-env` and system `python3`, both 3.14.4 (system one has no `mavsdk`) | VERIFIED |
| Container | `meity_uav_challenge`, Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic | VERIFIED (Phase 2C, same image) |
| Autopilot | ArduCopter V4.7.1, source read from the image | VERIFIED |
| Official UAVSim | `ed8037a`, `git status` clean before and after | VERIFIED |
| Parameter file used | Byte-for-byte copy of the official `gazebo-iris-gimbal.parm` (sha256 `82fca059…`) | VERIFIED |
| Real-time factor | Airborne 0.170 and 0.151 (telemetry log); window range 0.083–0.166 | VERIFIED |

**Scenario used** (`evidence/forest_rescue_official_params.yaml`): the workspace headless scenario plus one `backend_config.param_files` entry, the documented mechanism in `CUSTOM_DRONES.md`. It differs from the official scenario in being headless and using `count: 1` (official is 4). Both it and the parameter copy lived only in the container's `/tmp`, removed afterwards. No official or workspace file was edited.

**Authorization.** The user approved this phase's practice runs and one operator takeover test in this session. Runs stay local and git-ignored, and nothing was handed in. `ground_truth.json` was never opened and `review`/`replay` were not run.

---

## 3. Pre-change baseline

**Tests:** 138 passed, 1 xfailed.

**Phase 2C findings re-checked against their evidence:**

| Historical statement | Verdict |
|---|---|
| Live connection, hover, return, two-waypoint mission | VERIFIED: logs and telemetry log agree |
| 483 speed-limit violations | VERIFIED as a count, but **misleading**: 483 was orchestrator loop ticks repeating stale values. The telemetry log has 59 distinct samples above 5 m/s in the Stage C window |
| Maximum about 9.52 m/s | VERIFIED as what the loop saw. **The true peak was 10.004 m/s** (raw telemetry) |
| 138 passed, 1 xfailed | VERIFIED: reproduced |
| Arming "required" a correction | Fact: it did with the workspace file. Interpretation **wrong**: the need came from a local edit (§5) |
| "Some autopilot failsafe actions were disabled" | Fact, but they were not disabled by this project: the official configuration has the same values (`FS_GCS_ENABLE=0`, `BATT_FS_*_ACT=0`), read in this phase |
| Mission timing not simulation-aware | VERIFIED: see the audit in §6 |

---

## 4. Speed compliance

### Root cause (VERIFIED in ArduPilot source and live)

1. `config.safety.max_flight_speed_mps` reached the adapter, which stored it and **never sent it anywhere**.
2. The backend flies position targets (`SET_POSITION_TARGET_LOCAL_NED`), which ArduCopter runs through the position controller, not the waypoint controller.
3. On entering that submode, `ModeGuided::pva_control_start()` sets the limit to `WP_SPD`, which reads 10.0 m/s here.
4. **Trap:** a `DO_CHANGE_SPEED` sent before the first target is silently discarded by that same reset, so a simple one-shot fix at takeoff would have looked correct and failed.

### Correction: two independent layers

| Layer | What | Verified how |
|---|---|---|
| Before every flight | Lower `WP_SPD` by `PARAM_SET`, confirmed by the autopilot's echo. **If it cannot be verified, takeoff is refused.** Never written while armed. Runtime only, re-applied every flight: session 2 booted at 10.0 again | Live: `10.0 → 4.8` in both sessions |
| In flight | `MAV_CMD_DO_CHANGE_SPEED` (groundspeed) sent **after** the position target, every 5 s and on re-entering GUIDED, with the ACK checked | Live: 53 of 53 accepted in session 1, 7 of 7 in session 2 |

Disabling a check was not involved. The change only lowers a navigation speed.

### Definitions (distinct and separately reported)

| Term | Value | Notes |
|---|---|---|
| Limit | 5.0 m/s | Horizontal ground speed (see question below) |
| Commanded | 4.8 m/s | Limit minus a 0.2 m/s margin |
| Noise tolerance | 0.10 m/s | 2σ of measured hover noise (σ 0.05 m/s, Phase 2C telemetry). Samples inside it are still counted and reported separately |
| Vertical | Tracked separately | Autopilot limits 2.5 up, 1.5 down. Peak climb 2.57 m/s, no limit applied |

**Measured margin.** The peak was 0.159 m/s above the command, leaving 0.041 m/s below the limit. No sample used the tolerance, but the margin is thin; the plateau median was 4.798 m/s.

**Question for the team:** the config calls Rule 6 a horizontal ceiling, and I implemented that. 3D speed is reported (max 4.96 m/s in both flights), but a simultaneous climb and full-speed transit could exceed 5 m/s in 3D without being flagged.

### Reporting correction

- **Speed evidence** now comes from every autopilot velocity message, not the 10 Hz loop, which repeated stale values and did not run during takeoff or the return leg. The return leg was simply unmonitored before.
- **New verdict field** `safety_compliance`: `COMPLIANT` only with no violations **and** speed evidence; `VIOLATIONS_RECORDED` otherwise; `UNVERIFIED` if a flight had no speed samples. `MetricsVerifier` cannot report compliance over recorded violations.
- **Removed** the unconditional "Zero safety violations" milestone and fixed "Mission / Sim Duration: 0.00 s". The hard-coded 5.0 m/s limit in the summary now reads the configuration.
- **Not changed:** other hard-coded text such as "100% PDR" in milestones. It is outside this phase and is not a safety claim, but it is not evidence either.

---

## 5. Accelerometer calibration findings

### Root cause (VERIFIED by source, parameter dumps and two live starts)

`AP_InertialSensor::accel_calibrated_ok_all()` rejects any **unused** accel slot holding offsets or non-unit scaling. Stock `copter.parm` calibrates slots 1 and 2, and SITL simulates 2 IMUs. The workspace's local edit `INS_ENABLE_MASK 1` reduced the count to 1, leaving slot 2 "unused but calibrated", which is exactly what the check refuses.

The earlier edit was therefore **the cause of the failure it was written to fix**, and Phase 2C's runtime correction only repaired the side effect.

### Comparison (`evidence/19_parameter_comparison.txt`)

| Parameter | Official file | Workspace file (local edit) |
|---|---|---|
| `INS_ENABLE_MASK` | 127 | 1 |
| `INS_USE2` / `INS_USE3` | 1 / 1 | 0 / 0 |
| `INS_ACCSCAL_X/Y/Z` | 1.001 | 1.0 |
| Accel count | 2 | 1 |
| Calibration rule | **passes** | **fails** on slot 2 |

### The earlier "Accels inconsistent" report

`PHASE2_DOCKER_INTEGRATION_REPORT.md` attributed this to secondary IMUs with random drift. Live, `SIM_ACC2_BIAS_X` is 0, so that explanation is refuted. A likely explanation is that `ins_accels_consistent()` reports this message by design until accels have agreed for 10 s of **autopilot** time, about 65 s of wall time at this RTF. That part is an **interpretation**: the old transcript was not re-run.

### Live result

| | Session 1 | Session 2 (fresh start) |
|---|---|---|
| Pre-arm health true, no correction | 24.2 s autopilot time | 26.8 s autopilot time |
| Arm commands needed | 1, accepted | 1, accepted |
| `ARMING_SKIPCHK` | 0 | 0 |
| Pre-arm or failsafe STATUSTEXT in telemetry log | None | None |
| Parameter writes | `WP_SPD` only | `WP_SPD` only |

### Approved procedure

```bash
docker cp <official>/config/gazebo-iris-gimbal.parm meity_uav_challenge:/tmp/uavx_phase2d/gazebo-iris-gimbal.official.parm
docker cp phase_reports/phase_2D/evidence/forest_rescue_official_params.yaml meity_uav_challenge:/tmp/uavx_phase2d/
# inside the container, from /workspace/uavsim:
./bin/uavsim up /tmp/uavx_phase2d/forest_rescue_official_params.yaml --team <team>
```

No correction is applied and none is needed. This matches what the organisers run, because the organisers' file is the official one. `/tmp` must be repopulated if it is cleared.

**Regression tests:** `flight/accel_preflight.py` is a read-only mirror of the rule, tested against stock parameters, the local edit, the Phase 2C correction and the live official file. It changes nothing and relaxes nothing.

**Limit of this evidence:** 2 starts on one vehicle is reproducible, not a reliability statistic. Open item B5 covers the workspace file, which still refuses to arm.

---

## 6. Simulation-time architecture

### Clock abstraction (`src/uavx/timebase.py`)

| Clock | Source | Drives |
|---|---|---|
| Simulation | The vehicle's own MAVLink `time_boot_ms`, which follows the lock-stepped simulation. Allowed under fair-play rule 1 | Mission elapsed, dwell, deadlines, flush, endurance, navigation and GPS windows, RTS legs, takeoff climb |
| Monotonic wall | `time.monotonic` | Hard watchdog, sim-stall detection, link and telemetry health, operator alerts |

No timer is multiplied by RTF. RTF is measured for reporting; its only other uses are the two wall-clock caps listed below. Backward jumps (autopilot reboot) never rewind the mission. Legacy MAVSDK and kinematic modes keep wall time unchanged.

### Audit

| Item | Before | Now |
|---|---|---|
| Mission elapsed, RTH deadline, duration ceiling | Wall | Sim |
| Waypoint dwell, comms flush | Wall | Sim |
| Battery consumption | Wall (and overwritten) | Sim endurance model |
| Battery RTH timeout | Wall | Sim (monitor is given sim time) |
| Fleet and safety CSV timestamps | Wall | Sim |
| Takeoff climb wait | Wall, scaled by RTF | Sim budget, wall hard cap, ends if position stops |
| Hard watchdog | Wall | Wall (kept) |
| Real hang detection | None | **New:** `SIM_CLOCK_STALLED` after 120 s wall |
| Link and heartbeat health | Wall epoch | Monotonic receive stamps |
| RTS legs | Autopilot time (Phase 2C) | Unchanged |

### Remaining wall-clock use (documented, not hidden)

- **Relay, DTN and planner modules** call `time.time()` internally, so they stay on wall time. Reporting-latency metrics are therefore wall-based. Passing them sim time would have corrupted their arithmetic.
- **Adapter takeoff retry** is every 10 s wall, so 3 `NAV_TAKEOFF` commands were sent per flight at low RTF. All were accepted and caused no harm, but it is a wall-time rule.
- **Short command waits:** arm retry cadence, `set_mode` timeouts and the 5 s RTS telemetry check are wall-based health checks. The arm wait and explicit `land()` still size their wall cap from the measured RTF.

### Live check (independent passive monitor)

| Interval | Autopilot time | Wall time |
|---|---|---|
| WP1 dwell | 3.0 s | 20 s |
| WP2 dwell | 3.0 s | 20 s |
| Comms flush | 4.2 s | 28 s |
| Mission loop | 29.7 s (orchestrator reported 29.5 s) | 199 s |

**Mission duration excludes the return.** It ends when the mission loop ends; the whole session 1 flight was 92.8 s of simulation time.

**Reporting bug found live and fixed:** session 1's summary shows `rtf_mean` 0.058, below its own minimum, because shutdown time was counted. Session 2, after the fix, shows 0.148. Session 1's saved 0.058 is left as recorded; 0.170 from the telemetry log is the correct airborne figure.

---

## 7. Failsafe decision matrix

**Link terms.** *Transient degradation:* messages late but returning; the mission continues or pauses and then resumes. *Total isolation:* no telemetry for 60 s or more; the companion can no longer command or observe the vehicle.

Link thresholds are wall time. They were set well above normal message spacing, which is about 1.6 s at RTF 0.155.

| Event | Detection (clock) | Response | Never | Evidence |
|---|---|---|---|---|
| **MAVLink degraded** | No position 5–15 s (wall) | Log, continue | Land, return | Mock |
| **MAVLink lost (transient)** | No position 15–60 s (wall) | Suspend mission targets; autopilot holds its last target; resume on recovery | Land, return, retry loop | Mock |
| **Total isolation** | No position ≥ 60 s (wall) | Critical alert, operator required. On recovery, one guarded return, mission ended. Mission ends at the 120 s stall limit | Claim resilience; see **B1** | Mock |
| **GCS communication loss** | Same link in this architecture. Autopilot `FS_GCS_ENABLE=0` | Same as above | Enable `FS_GCS` (options are RTL or land, see B1) | Mock; **B1** |
| **Low battery (≤ 20%)** | Effective battery (sim) | One guarded return, no new tasks. Warning at 25% | Native RTL | Mock |
| **Critical battery (≤ 10%)** | Effective battery (sim) | Guarded return if not already returning. Operator-hold window skipped | Indefinite hold; unsafe landing; see **B2** | Mock |
| **Battery telemetry invalid or stale** | Report age > 30 s wall; range and NaN checks | Alert; endurance model continues; effective value is the lower of model and valid report | Trust a higher or invalid value | Mock. Live: SITL constant at 100% |
| **GPS loss** | Fix < 3 or age > 30 s wall | One hold; no transit. After 30 s sim: operator alert. Needs 5 s sim stable to resume. Autopilot `FS_EKF_ACTION=LAND` remains | Transit on an unconfirmed position | Mock |
| **GPS loss + low battery** | Above + ≤ 20% | LAND only if last **confirmed** position is open ground; otherwise operator alert | Land over unknown terrain; see **B2** | Mock |
| **Navigation failure** | < 1 m progress in 60 s sim | One guarded return, whose own fallbacks apply | Retry loop | Mock |
| **Return timeout** | Leg budget, autopilot time, wall cap | Open ground: land. Otherwise bounded hold, one escape leg, then operator alert | Land over forest; native RTL | Mock (Phase 2C); nominal path live |
| **Operator takeover** | Mode not set by mission (GUIDED lost) | **Latched.** Mission ends, no return started, no further commands, even if the mode returns to GUIDED | Override or resume | **Live VERIFIED** |
| **Autopilot enters native RTL** | Mode RTL / SMART_RTL | Critical alert; companion commands nothing | Fight the autopilot; see **B3** | Mock |
| **Failed landing confirmation** | No disarm within budget | `LANDING_UNCONFIRMED`, stays in LAND, reported. Backend `land()` no longer disarms on timeout | In-air disarm | Mock |
| **Simulation paused or frozen** | Sim time stalled (wall) | Mission time frozen; alert; ends at 120 s wall | Keep counting; treat as progress | Mock |

**A companion cannot tell a paused simulation from a dead link**, because lock-step stops both. `uavsim verify --live` is the operator's tool for that.

**Retry limits.** Returns are latched to one request, the speed command is rate-limited, parameter writes get one retry, and the takeoff path ends on failure.

### Live takeover result (session 2)

- `mode land` was typed into the MAVProxy console at (-339.9, -8.3), 20 m, in transit at about 4.7 m/s.
- Mission ended with `OPERATOR_TAKEOVER` in the same logged second. No return was started.
- Vehicle stayed in LAND and disarmed by itself at **(-333.87, -5.78)**, on open ground, 283 s of wall time later.
- **Raw uplink audit:** after LAND, exactly **2 position setpoints** arrived, at +0.0 s and +0.1 s, then nothing. These were already on their way before the companion saw the new mode. ArduPilot ignores position targets outside GUIDED and the mode did not change. So "no commands after takeover" holds from the moment the companion observes the change, not from the instant of the change.

---

## 8. Files modified and created

**Modified (13)**, from `evidence/26_diffstat.txt`:

| File | +/− | Change |
|---|---|---|
| `src/uavx/flight/ardupilot_interface.py` | +182/−5 | Speed governor (opt-in), parameter read/write, ACK and PARAM handling, monotonic stamps, sim-budget takeoff, `land(disarm_on_timeout)`, `%e` log format bug |
| `src/uavx/flight/ardupilot_async_backend.py` | +76/−6 | Speed setup and refusal, endurance model, sim-time climb, `land_if_open_ground()` |
| `src/uavx/flight/guarded_rts.py` | +9/−3 | Uses effective battery |
| `src/uavx/swarm_orchestrator.py` | +186/−18 | Mission clock, failsafe tick, takeoff check, geofence during return, honest milestone, summary |
| `src/uavx/safety/safety_monitor.py` | +59/−2 | Tolerance, episodes, flight-wide report, `compliance_status()` |
| `src/uavx/telemetry/metrics_logger.py` | +27/−1 | New summary fields, limit from config |
| `src/uavx/telemetry/metrics_verifier.py` | +20/−1 | Compliance cannot override violations |
| `src/uavx/config.py` | +6/−0 | 3 optional settings, legacy defaults |
| `scripts/run_swarm_mission.py` | +16/−2 | Accurate final console summary |
| `scripts/validate_single_uav_ardupilot.py` | +8/−1 | Speed report |
| `config/uavsim_single_uav_validation.yaml` | +3/−0 | Margin, stall limit, tolerance |
| `src/uavx/tests/test_phase2b_ardupilot_backend.py` | +3/−3 | Test-double signatures only |
| `src/uavx/tests/test_phase2c_guarded_rts.py` | +13/−8 | **Intended behaviour change:** 2 tests pinned RTF-scaled climb wait; now assert sim-budget climb and RTF-scaled arm wait |

**New (5):** `src/uavx/timebase.py`, `src/uavx/safety/speed_compliance.py`, `src/uavx/safety/failsafe_policy.py`, `src/uavx/flight/accel_preflight.py`, `src/uavx/tests/test_phase2d_compliance.py`. Plus this report and `evidence/`.

**Also changed:** `logs/orchestrator_execution.log`, the runner's existing append-only log, grew from 806,951 to 838,931 bytes; the original prefix is byte-identical. Two `.pyc` cache files were written by an evidence probe (git-ignored).

---

## 9. Automated tests

```bash
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q -rxX   # 237 passed, 1 xfailed
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -p no:cacheprovider -q -rxX                 # 237 passed, 1 xfailed
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q src/uavx/tests/test_phase2d_compliance.py   # 99 passed
```

**Expected failure (1):** `test_legacy_mavsdk_sitl_path_still_selected`, the pre-existing `UAVConfig.instance_id` bug. Unchanged.

| Category | Coverage |
|---|---|
| Speed configuration | Lowered and echo-verified; already within limit; older parameter name; limit below rule; validation config |
| Rejected or unsupported | Wrong echo, no echo, no parameter, failed/denied/no ACK; takeoff refused; not sent outside GUIDED; no writes while armed |
| Overspeed | Limit vs tolerance vs violation; episodes; vector and vertical separation; Phase 2C peak detected; every message tracked |
| Final summaries | Overspeed never compliant; no evidence is `UNVERIFIED`; other violations block compliance; verifier; full mission with injected overspeed; zero-claim text removed |
| Legacy behaviour | No speed commands without opt-in; MAVSDK surface; default config; kinematic mission |
| Accelerometer | Stock, local edit, Phase 2C correction, active slot, parser, live official file |
| RTF | 1.0, 0.5, 0.2; equivalence; changing RTF; paused; silent source; reboot; wall identity; endurance; orchestrator at two host speeds |
| Hang detection | Paused mission ends; wall watchdog fires; takeoff wait ends on silence |
| Failsafe | Each matrix row with scripted faults, including full-mission orchestrator runs |

**All of the above are mocked.** A test that mocks a failure is not live failure-recovery validation.

**Defects in my own work, found during validation:**
1. A new test built a real `MAVSDKInterface`, failing only on the interpreter without `mavsdk`. Fixed: the test now checks the declared default.
2. The RTF mean bug in §6.
3. My first telemetry audit silently read a stale Oct 23 log from another vehicle directory. It showed no flight data, so I discarded it and re-copied the correct file after checking its timestamp. The script now exits on a log with no airborne samples.
4. My first integrity diff compared files in `find` order and falsely listed unchanged files. Redone by path (§13).

---

## 10. Live simulator results

**Authorized:** yes, by the user in this session, for practice flights and one operator takeover. Preflight clean: no conflicting processes, UDP 146xx/147xx free, 6/6 static and 10/10 live verify.

| | Session 1: full mission | Session 2: operator takeover |
|---|---|---|
| Started | 09:13:00 | 09:28:14 |
| Takeoff (90% of 20 m) | 18.35 m | 18.18 m |
| Result | `ALL_POIS_COMPLETED`, 2/2 | `OPERATOR_TAKEOVER` (intended) |
| Waypoint accuracy | 0.39 m on each (orchestrator) | Not reached (intended) |
| Return | `LANDED_AT_SPAWN`, 0.05 m | None started (intended) |
| Peak horizontal speed | 4.959 m/s | 4.948 m/s |
| Samples over 5.0 m/s | 0 of 372 | 0 of 210 |
| Geofence violations | 0 | 0 |
| Native RTL commanded or entered | No | No |
| Wall / mission-loop sim | 508.6 s / 29.5 s | 34.7 s / 5.0 s |
| Run archive sha256 | `de55fbbe…` | `ec1e4053…` |

**Reading session 2's `COMPLIANT`:** the companion's speed record ends at disconnect, while the vehicle was still landing under operator control. The telemetry log covers the full descent and also shows no sample over 5 m/s.

**Battery:** `battery_remaining` was 100 and voltage 12.6 V throughout both flights (`evidence/28_battery_gps_statustext.txt`). Battery-triggered behaviour **cannot** be exercised live in this configuration.

**Fault injection:** only the operator takeover was performed, the sole case with a documented procedure. No undocumented injection was attempted.

**Simulator state after:** sessions closed with `uavsim down`, container stopped (its prior state), temporary files removed. The two practice run archives remain in `meity_grand_challenge/uavsim/uavsim_runs/` for the team to keep or remove.

---

## 11. Before and after

Same mission configuration, same waypoints. Phase 2C figures are from its Stage C window in the telemetry log.

| Metric | Phase 2C | Phase 2D |
|---|---|---|
| Peak horizontal speed (raw telemetry) | **10.004 m/s** | **4.959 m/s** |
| Samples over 5.0 m/s (raw telemetry) | **59 of 299** | **0 of 372** |
| Speed violations in summary | 483 (loop ticks) | 0 (per message) |
| Return leg monitored for speed | No | Yes |
| Speed commands accepted | None sent | 53 of 53 |
| Arming correction needed | Yes (workspace file) | **None** (official file) |
| Final safety claim | "Zero safety violations" beside a count of 483 | `COMPLIANT`, backed by 372 samples |
| WP dwell | About 0.5 s sim | **3.0 s sim** |
| Sim duration in summary | 0.00 s | 29.50 s |
| Landing accuracy | 0.01 m | 0.05 m |
| Automated tests | 138 + 1 xfail | 237 + 1 xfail |

The 0.05 m landing error is within the 2 m pad tolerance. With one flight each, the difference is not a meaningful trend.

---

## 12. Remaining blockers, risks and limitations

### Blockers (decisions or capabilities I cannot supply)

| ID | Item | Status |
|---|---|---|
| **B1** | **Permanent link loss.** `FS_GCS_ENABLE=0`. The autopilot would hold its last target indefinitely, and the battery failsafe is off too. Available actions are RTL (into the forest), land (possibly over forest) or brake-or-land. All need a policy decision | **BLOCKED** |
| **B2** | **Low battery with no safe option:** a failed return over forest, or GPS loss away from open ground. The rule "do not land on unknown terrain" conflicts with "do not hold indefinitely". The stack gives a bounded response and an operator alert, then keeps holding. It does not choose. A human must set the priority | **BLOCKED** |
| **B3** | **`FS_DR_ENABLE=2`:** a dead-reckoning failsafe would command **RTL toward the forest centre**. Companion only alerts. Changing a failsafe parameter was out of scope. Whether it can fire in this setup is unknown | **BLOCKED** |
| **B4** | **Live fault recovery unverified.** Link loss, GPS loss, navigation failure, return fallback, landing timeout and pause are mock-tested only, because UAVSim documents no injection procedure | **BLOCKED** (needs a procedure) |

### Open items

| ID | Item | Status |
|---|---|---|
| B5 | Workspace `gazebo-iris-gimbal.parm` still has the local edits, so the workspace's own scenarios still refuse to arm (`TAKEOFF_FAILED`, fail closed). I did not change it. The team should decide whether to revert it | Open decision |
| B6 | Official scenario is 4 vehicles; only 1 was flown, and arming and speed were not tested with 4 or at their lower RTF | UNKNOWN |
| B7 | Whether Rule 6 means horizontal or 3D speed (§4) | Open question |

### Risks

| Item | Status |
|---|---|
| Thin speed margin: 0.041 m/s below the limit at the peak, from 2 flights on short legs. Longer legs or wind are untested | VERIFIED (observed) |
| Endurance model is a linear 20-minute estimate, not physics; SITL gives nothing to validate it against | VERIFIED (limitation) |
| `WP_SPD` affects only this autopilot's session and is re-applied per flight. A vehicle armed before the stack connects relies on the in-flight layer alone | VERIFIED (design) |
| In-flight speed rejection is logged and reported but does not itself stop the mission. Not observed live | VERIFIED (limitation) |
| Open-ground zone comes from the manual's layout description (Phase 2C R7) | REPORTED |
| After `LANDING_UNCONFIRMED` the client disconnects while LAND continues (Phase 2C R11). Now surfaced in summary | VERIFIED (risk) |
| Wall-clock items listed in §6 | VERIFIED (open) |
| Pre-existing `UAVConfig.instance_id` bug | VERIFIED (unchanged) |

**No resilience to total signal loss is claimed.**

---

## 13. Backward compatibility

- **`mavsdk_interface.py`, `default_mission.yaml`, `logs/mission_metrics.json`:** byte-identical to the pre-change snapshot (`evidence/24_integrity.txt`).
- **Legacy paths:** every new branch is gated on the ArduPilot SITL path or an opt-in. Tolerance defaults to 0, so legacy speed checks are exact as before. The adapter sends no speed commands unless enabled.
- **Stage 1 kinematic run** on `default_mission.yaml` from a scratch directory: 12.02 s on the wall clock, 0 violations, max 4.80 m/s, governor `NOT_APPLICABLE` (`evidence/23_legacy_realtime_smoke.txt`).
- **Limit of this evidence:** legacy MAVSDK **SITL** still cannot run because of the pre-existing `instance_id` bug, so it is verified only by that strict xfail and code inspection.
- **Previous single-UAV backend:** live mission in §10.
- **Repository integrity (by path):** 426 files before, 0 removed, 14 changed (13 listed in §8 plus the log), 5 new source files, the rest under `phase_reports/phase_2D/`. Datasets and all earlier evidence unchanged.
- **Official UAVSim** `git status` and commit unchanged. Workspace `git status` and checksums unchanged, apart from new git-ignored run logs.

---

## 14. Rollback

```bash
B=/home/azureuser/uavx-phase2d-backup-20261104T085749Z
cd /home/azureuser/uavx-project
# 1) Restore the 13 modified files
for f in config/uavsim_single_uav_validation.yaml scripts/run_swarm_mission.py scripts/validate_single_uav_ardupilot.py \
         src/uavx/config.py src/uavx/flight/ardupilot_async_backend.py src/uavx/flight/ardupilot_interface.py \
         src/uavx/flight/guarded_rts.py src/uavx/safety/safety_monitor.py src/uavx/swarm_orchestrator.py \
         src/uavx/telemetry/metrics_logger.py src/uavx/telemetry/metrics_verifier.py \
         src/uavx/tests/test_phase2b_ardupilot_backend.py src/uavx/tests/test_phase2c_guarded_rts.py; do
  cp -p "$B/$f" "$f"
done
#    (equivalent: patch -R -p1 < "$B/phase2d_modified_files.patch")
# 2) Move (do not delete) the 5 new source files out of the repository
mkdir -p "$B/rolled_back"
while read f; do mkdir -p "$B/rolled_back/$(dirname "$f")"; mv "$f" "$B/rolled_back/$f"; done < "$B/phase2d_new_files.txt"
# 3) Optional: restore the runner log to its pre-phase size (pure append, verified)
truncate -s 806951 logs/orchestrator_execution.log
# 4) Verify
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q   # expect 138 passed, 1 xfailed
git status --porcelain=v1 | diff "$B/git_status_before.txt" - | grep -v phase_reports
```

The `WP_SPD` change needs no rollback: `-w` erases it at the next start. No commits exist, so no `git reset`, `clean` or `checkout` is needed. `phase_reports/phase_2D/` can be moved out if desired. Practice archives are left for the team.

---

## 15. Recommended Phase 2E scope (not started)

1. **Decide B1–B3 with the team:** what to do on permanent link loss, what wins when low battery meets unsafe terrain, and how to handle `FS_DR_ENABLE=2`. This is the top priority because the code cannot resolve it.
2. **Agree a documented fault-injection procedure** with UAVSim or the organisers, then run the mock-only branches live over open ground (B4).
3. **Resolve B5:** revert or retire the workspace parameter edit so there is one configuration.
4. **Run the official 4-vehicle count** to test arming, speed and clocks at lower RTF, before any multi-UAV development (B6).
5. **Answer B7** and, if needed, widen the speed margin using data from a longer leg.
6. **Move relay, DTN and planner timing** onto the clock abstraction, and fix the takeoff retry timer.
7. **Fix `UAVConfig.instance_id`** under separate approval, so the legacy SITL path can be properly regression-tested.

Multi-UAV development, adaptive frontier search and AI integration were **not started** and remain out of scope until authorized.

---

## Evidence index (`phase_reports/phase_2D/evidence/`)

| Files | Contents |
|---|---|
| `00_preflight.txt`, `01_`, `02_`, `07_`, `10_`, `15_` | Preflight, `uavsim up`, live verify, `uavsim down` |
| `03_`, `11_` | Passive monitors (transmit nothing) |
| `04_`, `12_` | Read-only accel and arming probes |
| `06_`, `14_`, `session1_mission/`, `session2_mission/` | Mission consoles, run logs, summaries, verified reports |
| `08_`, `16_`, `17_`, `18_`, `25_`, `28_` | Telemetry audits, takeover audit, Phase 2C baseline and Stage C window, battery and GPS |
| `19_parameter_comparison.txt`, `gazebo-iris-gimbal.official.parm`, `session2_mav_boot.parm` | Parameter comparison |
| `20_`–`23_` | Test results and legacy smoke run |
| `24_integrity.txt`, `26_diffstat.txt`, `27_phase2d_modified_files.patch` | Integrity and exact diff |
| `session1_mav.tlog`, `session2_mav.tlog`, `session*_manifest.json` | Raw telemetry and manifests |
| `tlog_audit.py`, `takeover_audit.py`, `stagec_window.py`, `accel_arm_probe.py`, `passive_monitor.py`, `operator_takeover_trigger.py`, `forest_rescue_official_params.yaml` | Tools and scenario |

---

## Final declaration

**PHASE 2D PARTIALLY COMPLETE — BLOCKERS REMAIN**

Tasks 1, 2 and 3 meet their acceptance criteria within the limits stated above. Task 4 is implemented with the smallest safe changes, but B1–B4 remain open. Passing unit tests does not close them, and no total-signal-loss resilience is claimed.

Live validation: **performed and authorized** (2 sessions). Unresolved blocker IDs: **B1, B2, B3, B4**. Open items: **B5, B6, B7**.

Phase 2E was not started.
