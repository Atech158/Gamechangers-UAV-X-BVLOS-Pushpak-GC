# Step 2F-1c-E: recovery supervisor

**Dates:** 2026-11-16. **Scope:** code only, fake vehicles and mocked MAVLink. No live simulator, UAV, ArduPilot, MAVProxy, Azure, worker, SSH or Docker operation took place. No official parameter, physics or world file was touched. The companion-loss overlay remains **disabled and unmodified**. Nothing was committed or pushed.

**Status labels:**
- **VERIFIED (mock):** shown by tests with fake backends. This is not flight evidence.
- **VERIFIED (source):** read in this repository's code.
- **REPORTED:** stated in an earlier report and not re-checked here.
- **PLANNED, BLOCKED, UNKNOWN:** as named. UNKNOWN is never PASS.

## Summary

| Acceptance criterion | Result |
|---|---|
| Every supported recovery transition has an explicit state and outcome | **Met (mock).** `ALLOWED_TRANSITIONS` table; every transition is applied or refused and recorded; every vehicle gets a final status (§3) |
| No command to a vehicle with an unverified identity or stale link | **Met (mock), fleet path.** Step D gate, re-tested here with mis-bound and swapped links. The single-vehicle legacy path is unchanged (step D, D-P2) |
| One vehicle's failure does not incorrectly stop or redirect another | **Met for redirection (mock).** On stopping: a safety event on one vehicle still stops fleet *progression* and recovers everyone. That is the existing conservative 1c0 design, kept: decision **E-D2** |
| No success reported while a vehicle is armed or airborne | **Met (mock) and strengthened.** Success now also needs *fresh, finite, consistent* evidence. A NaN altitude, a disarmed vehicle in the air, or stale telemetry no longer counts as landed (§3.2) |
| Duplicate recovery requests cannot cause conflicting landing commands | **Met (mock).** Second `shutdown()`, repeated signals, recovery restart (§3.5) |
| Supervisor failure detected or marked unresolved | **Met for the in-process recovery loop (mock):** exception → FAULT, no progress → STALLED. **Not met** for the death of the mission process itself. That is only *detectable from outside* through the new read-only liveness record, and it is not handled (§4) |
| Mission-crash behaviour honestly classified | **Not solved.** Vehicles hover with no supervision; see §4. Decision **E-D1** |
| New tests pass, suite healthy | **1068 passed, 1 xfailed** (baseline 1018 plus 50 new). No existing test changed. Fault injection 13 of 13 detected |

---

## 1. Verified baseline

| | Result | Evidence |
|---|---|---|
| Step D checksums (`SHA256SUMS_after_2F_1c_D`) | All OK | Checked before any change |
| Backups before steps C and D | All OK | `sha256sum -c` |
| Git | HEAD `5378402`; 164 entries in `git status --short` (the user's earlier modifications, unchanged) | `evidence/backup_before_2F_1c_E/git_status_short.txt` |
| Full suite before step E | **1018 passed, 1 xfailed**, rc 0 | `evidence/step_2F_1c_E/pytest_baseline_before_E.txt` |

The baseline run started before the first edit. Pytest imports the modules at collection, within the first seconds, so the result reflects the step D code. It also matches the step D final result exactly.

## 2. Files changed

| File | Change |
|---|---|
| `src/uavx/flight/recovery_supervisor.py` (**new**, 181 lines) | `assess_final_state()`, `FinalStatus`; `RecoveryWatch`, `WatchStatus`; `write_liveness()` (atomic), `classify_liveness()`, `Liveness`. No MAVLink, no commands |
| `scripts/check_mission_liveness.py` (**new**, 45 lines) | Read-only command-line reader of the liveness record. It sends nothing and signals nothing |
| `src/uavx/swarm_orchestrator.py` (+122/−2) | `_supervised_recovery()` (replaces the bare call in `shutdown`). `_final_assessments()` used by `_confirm_fleet_recovery`. Supervisor fault flagged for the operator. Liveness task (`_start_liveness`, `_liveness_loop`, `_stop_liveness` with a final record). Progress stamps in the recovery loop. Restart skips vehicles that are provably landed. New timeline keys `recovery_supervisor`, `final_vehicle_status`, `recovery_transitions`, `recovery_transition_violations`, `recovery_skipped_already_landed` |
| `src/uavx/flight/fleet_safety.py` (+36/−8) | `ALLOWED_TRANSITIONS`, `LandingScheduler._transition()`, `history`, `violations`. Every state change now goes through it |
| `src/uavx/tests/test_phase2f_1c_e_recovery_supervisor.py` (**new**, 382 lines) | 18 functions, 50 cases |

Unchanged although backed up: `run_swarm_mission.py` (no new exit code: a supervisor fault maps to the existing exit 3 or 4) and `command_delivery.py`. Not touched: official parm, world, physics, the overlay, the AI dataset and YOLO code, Azure and worker tooling.

---

## 3. What the recovery supervisor does

### 3.1 Responsibilities (from the audit)

| Responsibility | Before step E (VERIFIED source) | After step E |
|---|---|---|
| Recovery loop raises | `gather(..., return_exceptions=True)` in `shutdown()` **silently dropped** the exception. Confirmation then ran on whatever state remained | `FAULT` recorded with the exception. Operator flagged. Never a success: exit 3 if anything is still unconfirmed, otherwise exit 4 |
| Recovery loop stalls (an await that never returns) | `shutdown()` **waited forever**: no confirmation, no exit code | `STALLED` after `recovery_stall_wall_s` (120 s) without a progress stamp. The loop is cancelled, without commanding anything, so confirmation runs. An in-flight command becomes `DELIVERY_UNKNOWN` (step D) |
| Final confirmation | `armed or alt > 0.5` from the last state. A disarmed vehicle with **NaN altitude counted as landed**. Stale data counted | Fresh, finite, consistent evidence only (§3.2) |
| Transition legality | State was assigned directly in 5 places | One `_transition()` with a table. Illegal transitions are refused, recorded and flagged |
| Restart over the same vehicles | Would have re-held and re-returned vehicles already on the ground | Vehicles that are provably landed and disarmed are skipped with no command |
| Process death | Nothing visible from outside | Liveness record (§4.2), **detection only** |

### 3.2 Final status per vehicle (`assess_final_state`)

| Status | Condition | Counts as recovered |
|---|---|---|
| `CONFIRMED_LANDED_DISARMED` | Disarmed, finite altitude ≤ 0.5 m, heartbeat and position ≤ 5 s old | Yes |
| `ARMED_OR_AIRBORNE` | Armed, or altitude above 0.5 m, whatever the data age | No (exit 3) |
| `CONTRADICTORY` | Disarmed but above 0.5 m; non-finite altitude; unknown armed state | No (exit 3) |
| `STALE_UNCONFIRMED` | Last report says down, but the heartbeat or position is stale or missing | No (exit 3) |
| `MISSING` | No state | No (exit 3) |

Stand-ins without message ages are judged on state only, as in steps B–D (gap D-G1).

### 3.3 Explicit recovery transitions (`ALLOWED_TRANSITIONS`)

```
QUEUED     -> RECOVERING | BLOCKED | EMERGENCY
RECOVERING -> LANDED | BLOCKED | QUEUED (release withdrawn, nothing sent) | EMERGENCY
BLOCKED    -> BLOCKED | EMERGENCY
EMERGENCY  -> EMERGENCY
LANDED     -> (terminal)
anything else -> refused, recorded in recovery_transition_violations, operator required
```

Final recovery outcome, after confirmation:

```
all CONFIRMED and supervisor COMPLETED and no operator item -> CONFIRMED_LANDED_DISARMED  (exit 0)
all CONFIRMED but supervisor FAULT/STALLED or operator item -> LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED (exit 4)
any vehicle not CONFIRMED                                     -> BLOCKED / RECOVERY_UNCONFIRMED (exit 3)
```

### 3.4 Supervisor states (`RecoveryWatch`)

```
NOT_STARTED -> RUNNING -> COMPLETED
                      \-> FAULT    (loop raised, or was cancelled from outside)
                      \-> STALLED  (no progress stamp for recovery_stall_wall_s; loop cancelled)
The first abnormal verdict is final.
```

Progress is stamped at each queue iteration, each initial hold, and each tick while a released vehicle recovers (every 0.5 s). A long but healthy guarded return therefore never looks stalled; its own bound is `recovery_timeout_wall_s` (step C).

### 3.5 Duplicates, signals and restart

| Case | Behaviour | Test |
|---|---|---|
| `shutdown()` again while recovery runs | Returns `None` and starts nothing (existing 1c0 guard) | `test_second_shutdown_during_recovery_starts_no_second_recovery` |
| `shutdown()` after completion | Returns the same result; no command | Same test |
| 4 stop signals on 4 or 6 vehicles | One stop; later signals recorded as ignored; one return per vehicle; at most one descent at a time | `test_repeated_stop_signals_give_one_recovery_per_vehicle` |
| Recovery restarted over landed vehicles | No command at all | `test_restarted_recovery_never_recommands_landed_vehicles` (2, 4, 6) |
| Restart after a STALL | Only the still-airborne vehicles are recovered | `test_restart_after_a_stall_recovers_only_the_vehicles_still_airborne` |

**Automatic** restart after a fault is **not** implemented: a fault leads to operator intervention. Whether to restart automatically is decision **E-D3**.

---

## 4. Mission-process crash: honest classification

### 4.1 What happens

Combines the step D audit (VERIFIED (recorded) parameters) with this step's mocks:
- Abrupt death (SIGKILL, OOM, segfault, host or Spot-VM eviction) runs **no** Python code. No handler, `finally`, supervisor or liveness task can act afterwards.
- Each vehicle keeps its last command:
  - GUIDED hold or leg target: it **hovers**;
  - LAND: it continues and disarms.
- With the official parameters, `FS_GCS_ENABLE 0` and `BATT_FS_LOW_ACT`/`BATT_FS_CRT_ACT 0` mean no autopilot failsafe follows. How SITL behaves when its battery runs out is UNKNOWN.
- A Spot eviction of the worker also stops the simulator itself. That is a different failure, outside the mission's reach.

**Classification: NOT SOLVED.** Step E adds no protection after process death. This is still blocker D-B1.

### 4.2 What step E adds: detection only

The mission writes `<run_dir>/mission_liveness.json` atomically every second. The record holds:
- pid, epoch and a sequence number;
- the phase and stop request;
- each vehicle's armed state, altitude, mode, position age and recovery state;
- the supervisor status;
- the operator items.

After confirmation it writes a final record. `scripts/check_mission_liveness.py` reads it and answers ALIVE, FINISHED or **STALE**, listing the vehicles last seen armed or airborne. Exit codes are 0, 3, 2 and 1.
- **It has no command authority.** It opens no MAVLink connection and sends no signal.
- A STALE verdict tells a human to follow the manual procedure; it is not a recovery.
- It only helps if something or someone runs it. Nothing is wired to run it: decision **E-D4**.
- Test: `test_mission_process_crash_leaves_a_stale_record_listing_airborne_vehicles`. The mission task is cancelled mid-hop; the record goes STALE, both vehicles are listed, and they stay armed in the fakes.

### 4.3 Options that would actually protect after a crash (not implemented: approval required)

| Option | Authority | Main failure modes | Test strategy |
|---|---|---|---|
| **A. Autopilot-native** (the existing overlay: `MAV_GCS_SYSID 250`, `FS_GCS_ENABLE 5` = Land, companion heartbeat) | ArduPilot itself | Lands **in place**, possibly in forest. A slow but live mission that misses heartbeats for 5 s triggers a landing. Needs organiser acceptance of a parameter overlay | Disarmed SITL check of the loaded values, then a 1-vehicle SITL kill test, then the 2-vehicle version |
| **B. Independent watchdog process** that reads the liveness record or heartbeats and commands a LAND | A second MAVLink client per vehicle | Same host as the mission, so a host or VM loss kills both. A stalled-but-alive mission produces two commanders unless a lease or ownership protocol is built and proven. It is new untested failure logic with authority over the aircraft | Mocked lease tests; SITL kill and freeze tests per vehicle; fault injection on the lease |
| **C. Operator procedure only** (current state, plus the liveness alert) | Human via MAVProxy | Human reaction time; vehicles hover meanwhile | Runbook drill in disarmed SITL |

My recommendation is **A or C**, decided by the team and organisers. **B** adds a second commander with weaker independence than A.

---

## 5. Failure-mode table (brief items 1–10)

**Columns:**
- **Existing:** the code before this step (VERIFIED source).
- **Supervisor (E):** what this step safely adds (VERIFIED mock).
- **Needs independent / autopilot:** a capability outside the mission process.
- **Unverified without live:** what only live testing can show.

| # | Failure | Existing | Supervisor (E) | Needs independent / autopilot | Unverified without live |
|---|---|---|---|---|---|
| 1 | Mission-process crash or abrupt termination | Graceful SIGINT/SIGTERM: recovery (1c0). Abrupt: nothing | Liveness record goes STALE; read-only checker (detection only) | **Yes**: option A or B (§4.3) | Hover duration, battery end state, overlay behaviour in a fleet |
| 2 | Companion failure while the mission lives (worker thread hung, MAVLink endpoint gone, recovery loop broken) | Backend deadlines and abort (2B); stale link means nothing sent (D). The recovery loop's exception was **dropped** and a stall **hung** shutdown | FAULT and STALLED detected, loop cancelled, never a success, operator flagged | No | Real thread and socket hang modes |
| 3 | Telemetry loss and recovery | Gate refuses (D); queue skips; retirement after 15 s (C); guarded return stops on stale position (2C) | Stale final evidence is not "landed"; liveness shows position ages | Autopilot reaction to link loss is **off** (FS_GCS 0) | Real link-loss timing |
| 4 | GPS loss and recovery | Supervisor hold, no transit, open-ground land at low battery (2D); one clock (D) | No change: covered by B and D tests | `FS_EKF`/`FS_DR` cannot fire with `AHRS_EKF_TYPE 10` | Behaviour with a real EKF |
| 5 | Simultaneous failures on several vehicles | Concurrent interruption, one hold each (D) | Supervisor fault and stall tested with 2, 4 and 6; confirmation per vehicle | — | Live concurrency |
| 6 | One vehicle fails, another continues | Fleet progression stops and every vehicle is recovered (1c0, conservative) | Commands never redirected: a mis-bound or swapped link commands **no** vehicle; the others each get only their own recovery | — | — (**E-D2** if partial continuation is wanted) |
| 7 | Supervisor failure or restart | None (exception dropped, stall hangs) | FAULT/STALLED explicit; restart never re-commands landed vehicles; no automatic restart | Process death: §4 | — |
| 8 | Emergency vs scheduled landing | Policy from step D | Transitions checked; EMERGENCY → RECOVERING refused | — | D-B3 (pausing a descent under way) |
| 9 | Stale, missing or contradictory state | Gate (D); confirmation trusted the last state | `assess_final_state`; NaN, disarmed-in-air, stale and missing are never success | — | Real message corruption modes |
| 10 | Duplicate requests and repeated signals | 1c0 guards; D interruption deduplication | Re-tested at 4 and 6; restart idempotent | — | — |

---

## 6. Tests

| | Count |
|---|---|
| Baseline | 1018 passed, 1 xfailed |
| New `test_phase2f_1c_e_recovery_supervisor.py` | 18 functions, **50 cases**, all pass |
| Full suite after step E | **1068 passed, 1 xfailed**, rc 0 (`evidence/step_2F_1c_E/pytest_full_after_E.txt`) |
| Existing tests changed | **None** |

Scenarios covered, with 2, 4 and 6 vehicles where marked:
- the final-status matrix (14 rows);
- watch stall logic;
- illegal transitions (2/4/6);
- nominal transitions and confirmation (2/4/6);
- recovery-loop exception (2/4/6);
- a fault after every vehicle has landed (exit 4 path);
- recovery-loop stall: cancelled, no hang, in-flight hold `DELIVERY_UNKNOWN` (2/4/6);
- stale heartbeat, stale position, NaN altitude, disarmed-in-air at confirmation;
- identity fault on one vehicle never redirecting commands (2/4/6);
- swapped bindings;
- duplicate `shutdown()`;
- repeated signals (4/6);
- restart idempotence (2/4/6);
- restart after a stall;
- liveness classification, checker exit codes, the final record, and a crash leaving a STALE record.

## 7. Fault injection

`evidence/step_2F_1c_E/mutate_e.py` and `run_mutations_e.sh`. Each mutation disables one safeguard and runs the step E test file. The sources are then restored from `good/` and their sha256 verified.

| Mutation | Safeguard disabled | Step E tests failing (of 50) |
|---|---|---|
| E01 | Stale heartbeat/position accepted as landed | 6 |
| E02 | NaN altitude accepted | 2 |
| E03 | Disarmed-in-the-air accepted | 2 |
| E04 | Old confirmation rule (last state only) | 3 |
| E05 | Recovery-loop exception reported COMPLETED | 4 |
| E06 | Stall detection removed | 4 |
| E07 | Supervisor fault not flagged to the operator | 4 |
| E08 | Illegal transitions applied | 3 |
| E09 | Restart re-commands landed vehicles | 4 |
| E10 | No final liveness record | 1 |
| E11 | Stale liveness never detected | 3 |
| E12 | NaN altitude counted as down in liveness | 1 |
| E13 | Duplicate shutdown() allowed | 1 |

**13 of 13 detected.** All three mutated sources were restored from `good/` and their sha256 verified after each mutation and at the end (`ALL RESTORED (sha256 verified)`).

E06 took 337 s instead of about 98 s: without stall detection, the hung fake command blocks for its full 60 s in each of three runs. That is the hang the safeguard prevents.

**Thin coverage:** E10, E12, E13 are each caught by exactly one test. E13 is the existing 1c0 guard.

## 8. Decisions requiring your approval

| ID | Decision | Current behaviour (kept) |
|---|---|---|
| **E-D1** | How to protect vehicles after an abrupt mission-process death: option A (overlay, autopilot-native), B (independent watchdog with command authority) or C (operator procedure only) | C plus a liveness alert. Not solved |
| **E-D2** | Should one vehicle's safety event let the other vehicles **continue** their mission instead of stopping fleet progression? | Fleet stops progression; all vehicles recovered (conservative) |
| **E-D3** | Should the supervisor **automatically restart** recovery after a FAULT or STALL? Restart is safe for landed vehicles (tested), but it would re-enter a loop that has just failed | No automatic restart; operator |
| **E-D4** | Should anything run `check_mission_liveness.py` automatically (cron or operator console), and with what alert path? | Not wired; manual |
| E-D5 | `recovery_stall_wall_s` = 120 s. Is that the right value at the slowest real-time factor? | 120 s, PLANNED review with live timing |

## 9. Remaining limitations

- Everything here is mocked. Real thread hangs, link timing and autopilot behaviour are **UNKNOWN** until SITL.
- D-B1 (mission crash) and D-B3 (pausing a descent already under way) remain open.
- The liveness record is written in the mission's run directory on the same host. If the host dies, a reader on that host dies too. A remote reader would need the file replicated, which is not done.
- Stand-in backends without message ages are confirmed on state only (D-G1).
- The runbook still needs updating for steps B–E (D-P1): exit codes, the new timeline keys, the liveness checker. **PLANNED** before any live run.

## 10. Backup and rollback

Backup: `phase_reports/phase_2F/evidence/backup_before_2F_1c_E/` (`SHA256SUMS` verified). From the repository root:

```bash
B=phase_reports/phase_2F/evidence/backup_before_2F_1c_E
(cd $B && sha256sum -c SHA256SUMS)                    # must be all OK first
cp $B/swarm_orchestrator.py src/uavx/swarm_orchestrator.py
cp $B/fleet_safety.py       src/uavx/flight/fleet_safety.py
rm src/uavx/flight/recovery_supervisor.py scripts/check_mission_liveness.py \
   src/uavx/tests/test_phase2f_1c_e_recovery_supervisor.py
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q   # expect 1018 passed, 1 xfailed
```

The step A–D backups are untouched. The patch is `evidence/step_2F_1c_E/step_2F_1c_E.patch`; checksums are in `evidence/step_2F_1c_E/SHA256SUMS_after_2F_1c_E`.

## 11. Diff review

- Changed or added files are only those in §2.
- No file under the official UAVSim configuration, world or parm, the overlay (`config/uavsim_link_failsafe_overlay.parm`), AI or YOLO code, or Azure or worker scripts was modified. Verified by comparing `git status --short` before and after step E (`evidence/step_2F_1c_E/git_status_diff.txt`) and by the diffs against the backup.

## 12. Confirmation

No live simulator, UAV, ArduPilot SITL, MAVProxy, Gazebo, Azure, GPU-worker, SSH or Docker operation occurred in this step. **Step F, disarmed SITL and live flight have not been started** and need separate approval.
