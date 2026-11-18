# Step 2F-1c-A: telemetry and position evidence

**Date:** 2026-11-13. **Status:** DONE (code and mocked or synthetic tests only).

What was not done:
- no simulator, worker, SSH or Azure operation;
- no container action and no flight;
- no change to the world, physics, parameters or mission configuration;
- companion-loss overlay not touched;
- nothing committed or pushed.

**Labels:** VERIFIED, REPORTED, PLANNED, BLOCKED, UNKNOWN. Every "VERIFIED" below means verified by code reading, mocked tests or synthetic packets. **Nothing is live-validated.**

## 1. Change management

| Item | Value |
|---|---|
| Git before | Branch `run-env`, HEAD `5378402e…`, 161 status lines, status sha `3ceed0ab…`. Identical to the revision 4 snapshot |
| Baseline suite (re-run, not taken from reports) | **764 passed, 1 xfailed**, rc 0 (`evidence/step_2F_1c_A/pytest_full_BEFORE.txt`). It started before the first edit and had imported its modules first (edit at 17:27:16 UTC; run 17:25:42–17:28:36) |
| Production vs the revision 4 record | Unchanged before this step (`sha256sum -c`, all OK) |
| Backup | `evidence/backup_before_2F_1c_A/` (orchestrator, interface, backend, fleet_safety, metrics_logger, mission script, checkpoint, Git state; SHA256SUMS) |
| Patch / checksums | `evidence/step_2F_1c_A/changes_2F_1c_A.patch`, `SHA256SUMS_after_2F_1c_A` |

## 2. Findings from inspecting the code (VERIFIED by code)

| # | Finding | Effect |
|---|---|---|
| F1 | The mission state's `latitude_deg`/`longitude_deg` are **recomputed** from local x/y into the orchestrator's configured frame (`ardupilot_async_backend._sync_state`). The vehicle's own GLOBAL_POSITION_INT is held separately in `true_geo` | The log records `true_geo` as lat/lon and the mission's local ENU (`enu_x_m`, `enu_y_m`), labelled as such. The orchestrator-frame lat/lon is **not** logged as a vehicle position |
| F2 | `SYS_STATUS.battery_remaining = -1` was silently ignored. The last valid percentage stayed in place while the battery freshness stamp kept refreshing | The interface now also keeps the raw value (`battery_remaining_raw`, −1 visible). The control value is **unchanged** (existing behaviour; whether to change it belongs to step C) |
| F3 | `EXTENDED_SYS_STATE` was not parsed. `landed_state` was never available to the mission | Now parsed into `landed_state_raw` with its own freshness stamp. **Not** used by any control logic |
| F4 | Freshness of lat/lon had no stamp (`position` = LOCAL_POSITION_NED only) | New stamp kind `global_position`. Existing kinds unchanged, so the failsafe inputs are unchanged |
| F5 | The mission's MAVLink source is sysid **255, component 0** (pymavlink defaults; the companion heartbeat is off). MAVProxy defaults to 255/**230** | The tlog analysis identifies mission commands by component 0. Source sysid alone cannot separate the mission from MAVProxy |
| F6 | Tlog location: the official adapter (`uavsim/registry/backends/ardupilot/adapter.py`) starts `sim_vehicle.py --use-dir <run_dir>/<name>` with cwd `<run_dir>/<name>`, and MAVProxy writes `mav.tlog` in its cwd | Expected path `/tmp/uavsim/rescue/<vehicle>/mav.tlog`. Derived from code; **UNVERIFIED live**. `uavsim down` packs the run log (REPORTED, F2 `01_up.txt`), so the tlogs may move there |
| F7 | "Two independent sources" means two independent **paths**: the mission's own UDP link (LOCAL_POSITION_NED) and the probe's extra_out port (GLOBAL_POSITION_INT). Both come from the **same autopilot EKF** | An EKF fault would affect both sources. The check catches transport, identity, staleness and processing faults, not estimator faults. Stated as a limitation |

## 3. What was implemented

### 3.1 Mission-side periodic per-vehicle telemetry log (new `src/uavx/telemetry/fleet_telemetry_log.py`)

- **`sample_vehicle(name, expected_sysid, backend, …)`** builds one row from **that vehicle's backend object only**:
  - identity: expected sysid, bound sysid, `identity_ok`;
  - timing: UTC, wall epoch, monotonic;
  - position: lat/lon (`true_geo`), relative altitude, ENU x/y, ground speed;
  - state: armed, mode, raw landed state;
  - battery: raw autopilot value and the effective value;
  - GPS fix;
  - six freshness ages;
  - `validity`: `VALID`, or every reason it is not, among `IDENTITY_MISMATCH`, `NO_`/`STALE_POSITION`, `_HEARTBEAT` or `_GPS`, `NO_GPS_FIX`, `POSITION_NOT_FINITE`.
- **`FleetTelemetryLog`:**
  - one CSV per vehicle, plus `vehicle_phase_events.csv`;
  - line-buffered, so every row reaches the disk at once and survives a crash or eviction up to the last sample;
  - period = `short_hop.safety_tick_wall_s` (0.5 s, the existing monitoring cadence);
  - a vehicle without a backend gets **no row**, only a counter. Another vehicle's data is never substituted;
  - one final sample after recovery confirmation.
- **Orchestrator wiring** (`swarm_orchestrator.py`, additions only):
  - `_start_fleet_telemetry_log()` after a successful `initialize()`, so logging covers takeoff, climb, HOLD, LEG, DWELL, return, landing and confirmation;
  - `_stop_fleet_telemetry_log()` after `_confirm_fleet_recovery`, with links still open, and also in `run()`'s `finally`;
  - multi-UAV ArduPilot SITL only; the single-UAV path is unchanged (tested).
- **Per-vehicle phase labels** (`_vehicle_phase`; evidence only, never a control input):

  | Label | When |
  |---|---|
  | `PRE_TAKEOFF` | Before takeoff |
  | `CLIMB` | Takeoff phase and airborne |
  | `HOLD`, `LEG`, `DWELL` | The fleet phase |
  | `SUSPENDED` | A safety event during the hop; excluded from the nominal statistics |
  | `RECOVERY_QUEUED` | Waiting in the landing queue |
  | `RETURN` | Released by the scheduler, not yet in LAND mode |
  | `LANDING` | Released by the scheduler, flight mode LAND |
  | `LANDED_DISARMED` | Disarmed and below 0.5 m |
  | `RECOVERY_BLOCKED`, `EMERGENCY_LANDING` | Scheduler states |
  | `ISOLATED`, `ISOLATED_AIRBORNE` | Retired from the mission |
  | `AIRBORNE_AFTER_RECOVERY` | Still airborne after recovery |

  Phase boundaries come from the 0.5 s samples, so a transition is accurate to one period.
- The mission summary `fleet_diagnostics` gains `telemetry_log` (paths, row and invalid counts, missing-backend counts, errors) and `altitude_by_phase` (below).

### 3.2 Per-phase altitude statistics (new `src/uavx/telemetry/fleet_evidence.py`, `phase_altitude_stats`)

- **Output per vehicle and per phase** (CLIMB, HOLD, LEG, DWELL, RETURN, LANDING): mean, minimum and maximum altitude, mean absolute error, nearest-rank P95 absolute error, maximum deviation, valid samples, missing or stale samples, largest gap.
- **Which samples count:** VALID rows whose bound sysid equals the expected sysid. Other rows are rejected and counted.
- **Acceptance** (HOLD, LEG, DWELL, where the commanded altitude equals the layer): P95 ≤ 1.0 m (`altitude_hold_error_m`).
  - **UNKNOWN** if there are fewer than 2 valid samples, or any gap between valid samples exceeds 5 s (the existing freshness constant), meaning the phase was not continuously observed.
  - CLIMB, RETURN and LANDING are reported as information only.
- The vehicle verdict is FALSE if any acceptance phase fails, UNKNOWN if any is UNKNOWN, and TRUE only otherwise.

### 3.3 Two-source position check for manual LAND (`two_source_position_check`)

For the target **and** the other vehicle, from the mission log **and** the probe, every check must be TRUE:

| Check | Rule |
|---|---|
| Identity | Each source shows the expected sysid |
| Freshness | Mission age = row age + position age at the row; probe age at the same instant. Each ≤ 5 s |
| GPS | Fix ≥ 3 |
| Agreement | Distance between the two sources ≤ 2 m (`pad_tolerance_m`), plus speed × age difference |
| Landing area | The target is in the open-ground zone |
| Separation | All four source pairings are computed; the **worst** effective separation (distance − speed × age per vehicle) must be ≥ 4.2 m |
| Time | The observations are within 5 s of each other |

Any UNKNOWN or FALSE gives **BLOCKED**, with the reasons. Even when every check is TRUE, the decision stays **BLOCKED** until `freshness_threshold_approved=True`: the 5 s limit is **PROVISIONAL** until it is reviewed against real stream rates. The two-source requirement is not weakened.

### 3.4 Tlogs (`expected_tlog_paths`, `find_tlogs`, `tlog_command_summary`)

- **Expected path:** derived from the official adapter (F6). Discovery takes a "newer than T0" filter to avoid stale `mav.tlog` files.
- **Per-vehicle command summary:** every command-type message (COMMAND_LONG/INT, SET_POSITION_TARGET_*, SET_MODE, MISSION_ITEM*, PARAM_SET), grouped by source sysid/component, type and target.

  | Verdict | When |
  |---|---|
  | FALSE | Any command targets the other vehicle |
  | UNKNOWN | The file is unreadable, or holds no mission command (component 0) to its own sysid |
  | TRUE | Otherwise |

  Broadcast (target 0) commands are counted and listed for review.

## 4. Tests

`src/uavx/tests/test_phase2f_1c_a_evidence.py`: **35 passed** (`evidence/step_2F_1c_A/pytest_2f_1c_a_verbose.txt`).

| Area | Covered |
|---|---|
| Constants | Freshness, battery, GPS, P95, separation and agreement values are asserted **equal** to the flight-code constants, so they cannot drift |
| Interface | Raw battery −1 is kept while the control value is unchanged; EXTENDED_SYS_STATE and global-position stamps; another sysid's EXTENDED_SYS_STATE is ignored |
| Rows | VALID row content (raw values, both timestamps); 8 parametrised failure reasons (3 identity variants, missing or stale position, stale heartbeat, two GPS-fix cases) |
| Log | A missing backend gives no substituted row; rows are readable on disk while logging runs |
| Mission integration (fake fleet) | One file per vehicle, own sysid and own lane only. Every vehicle shows CLIMB → HOLD → LEG → DWELL → RETURN → LANDING → LANDED_DISARMED in order. The phase-events file. Summary per-phase stats with TRUE verdicts. Stale-position rows are marked and give UNKNOWN without polluting the other vehicle. The single-UAV path starts no log |
| Statistics | Exact mean, minimum, maximum, mean error, P95 and maximum values. UNKNOWN for 1 sample, gaps over 5 s, stale rows, foreign identity and an empty log. FALSE above 1 m |
| Two sources | All checks TRUE but threshold unapproved: BLOCKED. Approved: PERMITTED. 11 parametrised blocking cases (stale mission or probe, missing probe, 6 m disagreement, wrong probe or mission identity, mission fix 2, separation, unknown other vehicle, outside the zone, no zone). Drift is subtracted |
| Tlogs | TRUE, FALSE and UNKNOWN (MAVProxy-only, empty) from synthetic tlogs; expected path; newer-than discovery |

**Mutation checks** (`evidence/step_2F_1c_A/mutation_results.txt`): each safeguard was disabled in turn, caught by tests, then restored. 35/35 pass after restoring.

| Mutation | Tests failed |
|---|---|
| Identity check off | 3 |
| Substitute a missing backend | 1 |
| Ignore threshold approval | 1 |
| No gap check | 1 |
| Hide battery −1 | 1 |
| Log not started | 3 |
| Stale rows counted | 2 |

**Full regression:** **799 passed, 1 xfailed**, rc 0 (`evidence/step_2F_1c_A/pytest_full_AFTER.txt`). That is 764 earlier plus 35 new; **no existing test was changed**.

**Diff review:** `swarm_orchestrator.py` and `ardupilot_interface.py` changes are **additions only** (no line removed or modified). `fleet_safety.py`, `ardupilot_async_backend.py`, `metrics_logger.py` and `run_swarm_mission.py` are unchanged.

## 5. Status of the step 2F-1c-A requirements

| Requirement | Status |
|---|---|
| Periodic per-vehicle telemetry with every listed field, continuous from takeoff to landing, independent per UAV, never substituted | VERIFIED (code/mock) |
| Probe kept as the second source; two-source comparison | VERIFIED (code/mock). The runbook's probe `gate` is **not yet wired** to the mission CSV (PLANNED, step F docs) |
| Telemetry freshness | VERIFIED (code/mock). Threshold **PROVISIONAL**, real rates **UNKNOWN** |
| HOLD/LEG/DWELL (and CLIMB, RETURN, LANDING) boundaries per vehicle | VERIFIED (code/mock); 0.5 s resolution |
| Tlog discovery and evidence | Location derived from code; analysis VERIFIED on synthetic tlogs; **live content UNKNOWN** |
| **Manual LAND** | **Still BLOCKED.** The two-source path now exists in code, but the 5 s threshold is unapproved, the live streams are unverified (Appendix A), and the runbook gate is not wired |

## 6. Remaining limitations

- No live or SITL validation. Stream availability and rates (EXTENDED_SYS_STATE, SYS_STATUS, positions), the tlog location and the probe's behaviour against real streams are all **UNKNOWN** until the separately authorized disarmed SITL test.
- Both position sources share the vehicle's EKF (F7).
- Phase labels are sample-based (0.5 s).
- If the log cannot start (for example, a disk error), the mission continues, logs CRITICAL, and the evidence is UNKNOWN. That is evidence loss, not a flight-safety action.
- The worker's log directory must survive an eviction for the flushed rows to be recoverable (step E).

## 7. Rollback

```bash
cd /home/azureuser/uavx-project; B=phase_reports/phase_2F/evidence/backup_before_2F_1c_A
cp $B/swarm_orchestrator.py src/uavx/; cp $B/ardupilot_interface.py src/uavx/flight/
rm src/uavx/telemetry/fleet_telemetry_log.py src/uavx/telemetry/fleet_evidence.py src/uavx/tests/test_phase2f_1c_a_evidence.py
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q     # expect 764 passed, 1 xfailed
```

## 8. Next

Step **2F-1c-B, climb safety**, the highest-priority remaining blocker:
- bounded, telemetry-driven climb monitoring;
- deadline and SIGINT responsiveness during the climb;
- in-climb safety supervision;
- controlled transition into the existing recovery.

Then C (landing queue and battery), D (link loss and crash audit), E (recovery observability and eviction), and F (final regression, runbook revision 5, readiness report). **No live simulator test before separate authorization.**
