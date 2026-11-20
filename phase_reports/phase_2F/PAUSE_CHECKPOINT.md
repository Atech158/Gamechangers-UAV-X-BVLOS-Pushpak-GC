# Phase 2F checkpoint: progressive multi-UAV (2 → 4 → 6). Read this first on resume.

**Status: Stage 1. Steps 2F-0, 2F-1a, 2F-1b, 2F-1b2 and 2F-1c0 are done (mocked only); 2F-1c runbook revision 4 written; remediation programme 2F-1c-A..F started (step A done, mocked only); NOT ready for live use. No live multi-UAV flight yet. Next: independent review of runbook revision 4; 2F-1c needs separate approval after that.** Nothing committed or pushed.

## Done, 2026-11-09 ~18:45 UTC (step 2F-0)

- Plan and audit: `PHASE_2F_AUDIT_AND_PLAN.md`.
- Regression: 601 passed, 1 xfailed before the change; 605 passed, 1 xfailed after.
- Change: `ardupilot_interface.py`. It binds to its own sysid and the autopilot component only, fails closed otherwise, and drops other sysids' telemetry.
- Tests: `test_phase2f_multi_uav.py`. Backups: `evidence/backup_before_2F/`.

## Next step: 2F-1a, mocked only

- Add `select_uavsim_vehicles` (at most 6, unique sysids and endpoints) and multi-vehicle `apply_uavsim_manifest_to_config`.
- Orchestrator: connect N backends all-or-nothing before takeoff, and remove the forced `num_uavs=None`.
- Add a CLI for vehicle selection (`--uavsim-vehicles` or a count).

After 2F-1a, continue with 2F-1b to 2F-1d as in the plan, section 6. Do not auto-start them.

## Keep

- The B1 companion overlay stays OFF until the per-vehicle live test passes and the user approves.
- The worker is Spot and its container is exited. Run `02_sync_source.sh`, then `04_start_gpu_container.sh`, before any live step.
- Fleet size is at most 6.

## Done, 2026-11-09 ~18:40 UTC (step 2F-1a, mocked only)

- Report: `STEP_2F_1A_REPORT.md`. Full suite: 660 passed, 1 xfailed.
- Implemented:
  - multi-vehicle binding (at most 6, unique identities);
  - fleet connection check before any takeoff, with optional `min_connected_vehicles`;
  - takeoff gate (`FLEET_NOT_VERIFIED`);
  - per-vehicle isolation at connect, at takeoff and in flight;
  - `FleetSimSource` clock;
  - `--uavsim-vehicles`.
- **Blocker before any live multi-UAV takeoff:** cruise altitude is 20 m for every manifest vehicle. 2F-1b must add per-vehicle altitude layers and staggered landing.
- Next: 2F-1b, only after user approval.

## Done, 2026-11-10 ~16:50 UTC (step 2F-1b, mocked only)

- Report: `STEP_2F_1B_REPORT.md`. Full suite: 728 passed, 1 xfailed.
- New: `flight/fleet_safety.py` (altitude layers, launch waves, landing scheduler, preflight) and `perception/camera_router.py`.
- Orchestrator wiring is multi-UAV only. Single-UAV behaviour is unchanged.
- Runbook for the live test: `RUNBOOK_2F_1C_LIVE_2UAV.md` (not executed).
- **Do NOT run `02_sync_source.sh`**: `--delete-excluded` deletes worker build, runs and evidence. Use the runbook's sync.
- **Before 2F-1c (proposed step 2F-1b2):**
  1. A 2-vehicle short-hop mission YAML.
  2. Per-vehicle `foreign_heartbeats` and `foreign_messages` in the mission summary.
- 2F-1c needs separate approval. Measure the live altitude-hold error there; the 5 m spacing assumes about 1 m or less.

## Done, 2026-11-10 ~17:20 UTC (step 2F-1b2, mocked only)

- Report: `STEP_2F_1B2_REPORT.md`. Full suite: 740 passed, 1 xfailed.
- New: `config/uavsim_2uav_short_hop.yaml` and the `ShortHop` profile (hold, one leg per vehicle at its own layer, dwell, staggered recovery).
- New: per-vehicle `mavlink_isolation` diagnostics in `summary.fleet_diagnostics`.
- **Bug fixed:** `run()` used to continue into the mission loop after `FLEET_NOT_VERIFIED`, `FLEET_PREFLIGHT_FAILED` or `LAUNCH_SEPARATION_NOT_CONFIRMED`. It now stops, and `shutdown()` recovers.
- Still unverified:
  - live route-conflict checks in search guidance;
  - two live camera streams;
  - camera → detection → GCS with 2 vehicles;
  - the 5 m / 3.9 m error budget. Measure the altitude-hold error in 2F-1c.
- 2F-1c: follow `RUNBOOK_2F_1C_LIVE_2UAV.md` (revision 2; mission command now in §9). Only after the user approves.

## Done, 2026-11-10 (runbook revision 2, documentation only)

- `RUNBOOK_2F_1C_LIVE_2UAV.md` corrected against the 2F-1b2 code. Changes: `RUNBOOK_2F_1C_REVISION_NOTES.md`. Revision 1 backup: `evidence/backup_before_2F_1c_runbook_rev/`.
- No source code changed. No simulator, SSH or Azure operations, and nothing committed.
- Found in the code and now stated in the runbook:
  - `--duration` and `--wall-clock-timeout` do not bound the short hop.
  - `_failsafe_tick` does not run during the short hop.
  - Recovery on SIGINT runs `shutdown()` in a new event loop, which is untested.
- Marked BLOCKED in the runbook (each needs a source change or a test, with approval):
  - a wall-clock stop for the short hop at T0+12 min;
  - SIGINT or SIGTERM recovery;
  - restarting the mission while airborne;
  - manual repositioning when the LAND conditions fail.
- Decision for the user before 2F-1c: fly with these BLOCKED items as documented limits, or first approve a small mocked step that adds a short-hop wall-budget stop and a SIGINT recovery test.

## Done, 2026-11-11 (step 2F-1c0 safety hardening, mocked only)

- Report: `STEP_2F_1C0_SAFETY_REPORT.md`. Full suite: **764 passed, 1 xfailed**. 24 new tests in `test_phase2f_1c0_safety.py`.
- New in the code (multi-UAV only):
  - `--deadline-epoch` wall deadline: default 720 s from process start, stops progression, never stops recovery;
  - hop safety loop reusing the geofence, battery and FailsafeSupervisor monitors;
  - SIGINT and SIGTERM handled inside the event loop, with one recovery only and repeats ignored;
  - `_confirm_fleet_recovery`: `RECOVERY_UNCONFIRMED`, status BLOCKED, CLI exit code 3.
- One 2F-1b2 test assertion changed: the isolated climber still armed is now `RECOVERY_UNCONFIRMED`.
- Rollback: report §6. Backups are in `evidence/backup_before_2F_1c0/`.
- **Next, needs approval:**
  1. Runbook revision 3 (docs only): mission command `--deadline-epoch T0+720`, SIGINT as the whole-run stop, read `safety_timeline`, exit code 3.
  2. Then 2F-1c (live).
- Still open:
  - deadline and SIGINT act only after a climb command returns (≤ 240 s);
  - the landing queue is not reordered for low battery;
  - the search-loop stop check has no end-to-end test;
  - nothing is live-validated.

## Done, 2026-11-11 (runbook revision 3, documentation only)

- `RUNBOOK_2F_1C_LIVE_2UAV.md` revision 3 is aligned with `STEP_2F_1C0_SAFETY_REPORT.md`. Changes: `RUNBOOK_2F_1C_REVISION_NOTES.md`. Backup: `evidence/backup_before_2F_1c_runbook_rev3/`.
- Main changes:
  - `--deadline-epoch T0+720`;
  - one SIGINT (to the Python PID) as the whole-run stop;
  - exit code 3 means no cleanup, follow §11 E;
  - the climb is unmonitored, and stops can be delayed up to 240 s;
  - fixed landing-queue order;
  - link-loss intervention;
  - operator responsibilities;
  - a BLOCKED table (§16).
- No code changed. No simulator, Azure, SSH or commits.
- **Next: 2F-1c live, which needs separate user authorization.** Preconditions: the suite gives 764 passed, 1 xfailed; non-destructive sync; container start.

## Done, 2026-11-12 (runbook revision 4, documentation only)

- `RUNBOOK_2F_1C_LIVE_2UAV.md` revision 4 resolves the seven review findings:
  - A: fail-closed landed state;
  - B: gated cleanup with NORMAL and NEVER-ARMED paths;
  - C: exclusive UDP port ownership and handover;
  - D: battery −1 or stale is UNKNOWN;
  - E: freshness, skew and drift in L1 and L2;
  - F: seven recovery states and a T0+12:00/12:30/16:30 decision table;
  - G: command delivery stays UNVERIFIED, with Appendix A as a future disarmed SITL test.
- Change record: `RUNBOOK_2F_1C_REVISION_NOTES.md`. Validation: `evidence/runbook_rev4_validation/VALIDATION_REPORT.md`. Backup: `evidence/backup_before_2F_1c_runbook_rev4/`.
- **New findings, VERIFIED by code or local experiment:**
  - D1: the short-hop and recovery paths log no periodic vehicle position, so L1 has no mission-side source and **manual LAND is BLOCKED** in every case.
  - D2: pymavlink `udpin` sets `SO_REUSEADDR`, so a second listener silently steals datagrams. The new probe binds exclusively.
  - D3: HOLD, LEG and DWELL are not logged, so the per-phase altitude P95 is UNKNOWN and the combined window is used.
- No production source, configuration, world or parameter changed (checksum-verified). No simulator, worker, SSH or Azure operation, and no commit.
- **Next steps, each needing the user:**
  1. Independent review of revision 4.
  2. A decision on L1 options (a), (b) or (c), or acceptance that 2F-1c has no manual LAND.
  3. Approval of the 5 s freshness value for manual decisions.
  4. Authorization of the Appendix A disarmed SITL validation.
  5. Only then, authorization of 2F-1c.

## Done, 2026-11-13 (remediation step 2F-1c-A: telemetry and position evidence; mocked only)

- Report: `STEP_2F_1C_A_REPORT.md`. Full suite: **799 passed, 1 xfailed**: 764 re-verified as the baseline, plus 35 new. No existing test changed.
- New:
  - `telemetry/fleet_telemetry_log.py`: per-vehicle CSV every 0.5 s from takeoff to confirmation, identity-checked, never substituted, flushed per row;
  - `telemetry/fleet_evidence.py`: per-phase altitude statistics, two-source position check, tlog analysis.
- Additions only in `swarm_orchestrator.py` and `ardupilot_interface.py` (raw battery −1, EXTENDED_SYS_STATE and a global-position freshness stamp; no control logic reads them).
- **Manual LAND is still BLOCKED:** the 5 s threshold is provisional, the live streams are unverified, and the runbook gate is not yet wired to the mission CSV.
- Rollback: report §7. Backup: `evidence/backup_before_2F_1c_A/`.
- **Next:** step 2F-1c-B (climb safety), then C, D, E and F. No live SITL without separate authorization.

## PAUSED by the user, 2026-11-13 (step 2F-1c-B in progress, NOT complete; mocked only)

**State on disk (verified when paused):**
- `swarm_orchestrator.py` is the intended step B version (checksum matches the pre-mutation copy).
- No mutation, test or background process is running.
- Checksums: `evidence/step_2F_1c_B/SHA256SUMS_paused`. Backup of the pre-B files: `evidence/backup_before_2F_1c_B/`.

**Done in step B:**
- The climb is a monitored task, checked every tick (0.5 s; 0.05 s in tests):
  - fleet stop: deadline, SIGINT or SIGTERM;
  - `_climb_check`: identity, stale link, GPS, operator takeover, battery −1, disarm in the air, overshoot above layer + 1.5 m, geofence, battery thresholds;
  - the existing FailsafeSupervisor, evaluated first, so a forced landing is never replaced by a hold;
  - timeout.
- Interruption (`_interrupt_climb`):
  - cooperative worker abort (`request_abort`), with cancellation only after the grace period;
  - then hold if a command can be delivered, LAND if armed on the ground, otherwise **no command**;
  - fleet stop, then the existing staggered recovery;
  - idempotent.
- The release wait is supervised too.
- `_land_and_isolate` and the recovery's opening hold no longer send commands to a vehicle whose link is not fresh.
- A new telemetry label, `CLIMB_INTERRUPTED`.
- `CLIMB_TIMEOUT` and `TAKEOFF_FAILED` keep their existing per-vehicle land-and-isolate behaviour.
- New tests: `test_phase2f_1c_b_climb.py`, **34/34 passed**, with 2, 4 and 6 fake vehicles.
- One existing 2F-1c0 test's **fake** now climbs part-way before its SIGINT. All of its assertions are unchanged.
- The existing 2F suites passed: 198/198 before the new file was added.

**Fault injection, 7 of 16 done** (`evidence/step_2F_1c_B/mutation_results.txt`), all detected:

| Mutation | Tests failed |
|---|---|
| F01 stop check removed | 22 |
| F02 climb safety tick removed | 14 |
| F03 release-wait tick removed | 1 |
| F04 deliverability ignored | 7 |
| F05 stale link not detected | 6 |
| F06 GPS check removed | 3 |
| F07 battery check removed | 6 |

**Remaining on resume:**
1. Run mutations F08–F16 (`evidence/step_2F_1c_B/mutate.py`). Restore from a saved copy and checksum after each one.
2. Run the existing 2F suites plus the full suite. Compare with **799 passed, 1 xfailed**; the expected total is 799 + 34 = 833.
3. Write `STEP_2F_1C_B_REPORT.md`: architecture, state diagram, tests, fault injection, gaps, rollback, files.
4. Diff review.
5. Update this checkpoint.

Then stop. Step C needs the user's go-ahead.

## Step 2F-1c-B COMPLETE, 2026-11-14 (resumed after the pause; mocked only; awaiting the user's go-ahead for step C)

- Report: `phase_reports/phase_2F/STEP_2F_1C_B_REPORT.md`.
- Tests:
  - new file `test_phase2f_1c_b_climb.py`: 34 passed;
  - full suite: **833 passed, 1 xfailed**, rc 0 (baseline 799 plus 34; the same command as the baseline).
- Fault injection: 16 of 16 mutations detected (`evidence/step_2F_1c_B/mutation_results.txt`). After each run the orchestrator was restored, and its sha was verified as `10e7514f…673d`.
- Files changed in step B:
  - `src/uavx/swarm_orchestrator.py`;
  - `src/uavx/tests/test_phase2f_1c0_safety.py` (test fake only; no assertion changed);
  - new: `src/uavx/tests/test_phase2f_1c_b_climb.py`.
- Patch: `evidence/step_2F_1c_B/step_2F_1c_B.patch`. Checksums: `SHA256SUMS_after_2F_1c_B`. Rollback: report §10.
- Open items, from report §8:
  - to step D: the FORCED_LAND label when the link went stale; sequential interruption (up to 4 s per vehicle if the abort is not cooperative); one clock instance for the whole mission;
  - live only: the hold with degraded GPS, and real-autopilot behaviour (both UNKNOWN);
  - thin coverage: 7 mutations are each caught by only one test.
- **PLANNED, not done:** the runbook (revision 4) still describes a blind climb of up to 240 s (lines 24, 843, 868, 892, 956 and 1166). It must be revised before any live run.
- Nothing was committed or pushed. No simulator, worker, Docker, SSH or Azure activity took place. Overlay OFF. Physics and parameters unchanged.
- Next: step 2F-1c-C (landing queue and battery). It has **not started** and needs the user's go-ahead.

## Step 2F-1c-C COMPLETE, 2026-11-14 (battery-aware landing scheduler; mocked only; awaiting the user's go-ahead for step D)

- Report: `phase_reports/phase_2F/STEP_2F_1C_C_REPORT.md`.
- Tests:
  - new file `test_phase2f_1c_c_landing.py`: 100 passed;
  - full suite: **933 passed, 1 xfailed**, rc 0 (833 plus 100).
- Fault injection: 17 of 17 detected (`evidence/step_2F_1c_C/mutation_results.txt`). Both source files were restored and their sha verified.
- Files changed:
  - `src/uavx/flight/fleet_safety.py`, `src/uavx/swarm_orchestrator.py`;
  - `scripts/run_swarm_mission.py` (new exit 4: `RECOVERY_OPERATOR_INTERVENTION`);
  - `src/uavx/tests/test_phase2f_1c0_safety.py`: two tests adjusted, no assertion removed (report §6);
  - new: `src/uavx/tests/test_phase2f_1c_c_landing.py`.
- Backup: `evidence/backup_before_2F_1c_C/`. Rollback: report §11.
- Decision for the user (report §9, item 1): an emergency or failsafe landing does NOT block the queue (existing design kept), so it can overlap with one scheduled descent.
- PLANNED, not done: runbook revision 4 must be updated for the step B climb and the step C exit 4 before any live run.
- Nothing was committed or pushed. No simulator, worker, Docker, SSH or Azure activity took place. Overlay OFF. Physics and parameters unchanged.
- Next: step 2F-1c-D (link loss and crash audit). It has **not started** and needs the user's go-ahead.

## Step 2F-1c-D STOPPED BY USER, 2026-11-15 (mocked only; not complete)

- Code done: `command_delivery.py` (new), changes in `swarm_orchestrator.py`, `fleet_safety.py`, `failsafe_policy.py`, `ardupilot_interface.py`. The good copies are in `evidence/step_2F_1c_D/good/` (with SHA256SUMS). The working tree matches them, verified after the stop.
- New tests: `test_phase2f_1c_d_resilience.py`, 85 cases, all passing. The 2F suites passed (311).
  - The last full-suite run predates two small fixes: it showed 1017 passed, 1 failed, and that failure was fixed afterwards.
  - **A full-suite re-run is still needed.** Expected result: 1018 passed, 1 xfailed.
- Fault injection: D01–D16 were all detected (`mutation_results.txt`). D17–D21 were **not run**: the user stopped the campaign.
- Draft report: `STEP_2F_1C_D_REPORT.md`. The placeholders `MUTATION_TABLE` and `FULL_SUITE_RESULT` are still unfilled.
- Not yet done: the patch file and `SHA256SUMS_after_2F_1c_D`.
- Backup before step D: `evidence/backup_before_2F_1c_D/`, verified.
- Remaining on resume:
  1. Run mutations D17–D21, using `run_mutations_d.sh` restricted to those five.
  2. Run the full suite.
  3. Fill in the report, then write the patch and checksums.
- Nothing was committed. No simulator, worker, Docker, SSH or Azure activity. Phase E not started.

## Step 2F-1c-D COMPLETE, 2026-11-16 (resumed after the user's stop; mocked only; awaiting the user's go-ahead for step E)

- Report: `phase_reports/phase_2F/STEP_2F_1C_D_REPORT.md` (every placeholder filled).
- Tests:
  - new file `test_phase2f_1c_d_resilience.py`: 85 passed;
  - full suite: **1018 passed, 1 xfailed**, rc 0 (933 plus 85).
  - No existing test or assertion was changed.
- Fault injection: **21 of 21 detected**. 10 safeguards are each caught by only one test (report §8.3). All sources were restored and their sha verified.
- Evidence: `evidence/step_2F_1c_D/`: `good/`, `mutate_d.py`, `run_mutations_d.sh`, `mutation_results.txt`, `pytest_full_after_D.txt`, `step_2F_1c_D.patch`, `SHA256SUMS_after_2F_1c_D`. Backup: `evidence/backup_before_2F_1c_D/`. Rollback: report §10.
- Blockers:
  - D-B1: a crashed mission leaves the vehicles hovering; the overlay needs a decision.
  - D-B2: everything is mocked; real behaviour is UNKNOWN until SITL.
  - D-B3: a descent already under way cannot be paused; it is flagged for the operator.
- PLANNED before any live run: runbook update for steps B, C and D (D-P1).
- Nothing was committed or pushed. No simulator, worker, Docker, SSH or Azure activity. Overlay OFF. Parameters and physics unchanged.
- Next: step 2F-1c-E. It has **not started** and needs the user's go-ahead.

## Step 2F-1c-E COMPLETE, 2026-11-16 (recovery supervisor; mocked only; STOP: step F needs separate approval)

- Report: `phase_reports/phase_2F/STEP_2F_1C_E_REPORT.md`.
- Tests:
  - baseline verified at 1018 passed, 1 xfailed;
  - new file `test_phase2f_1c_e_recovery_supervisor.py`: 50 cases, all passing;
  - full suite: **1068 passed, 1 xfailed**, rc 0. No existing test changed.
- Fault injection: **13 of 13 detected**; sources restored and sha verified.
- Files:
  - new: `src/uavx/flight/recovery_supervisor.py`, `scripts/check_mission_liveness.py` (read-only), the test file;
  - modified: `src/uavx/swarm_orchestrator.py`, `src/uavx/flight/fleet_safety.py`.
- Evidence and backup: `evidence/step_2F_1c_E/` and `evidence/backup_before_2F_1c_E/`. Rollback: report §10.
- Mission-process crash: **NOT SOLVED**. A liveness record plus a read-only checker can detect it; nothing protects the vehicles after the process dies.
- Decisions for the user (report §8):
  - E-D1: crash protection (overlay, independent watchdog, or operator only);
  - E-D2: partial continuation when one vehicle has a safety event;
  - E-D3: automatic restart of recovery after a fault;
  - E-D4: automatic running of the liveness checker;
  - E-D5: the 120 s stall threshold.
- PLANNED before any live run: runbook update for steps B–E.
- Nothing was committed or pushed. No live simulator, UAV, Azure, worker, SSH or Docker activity. Overlay disabled and unmodified. Official parm sha `82fca059…`.
- Next: step F. It has **not started** and needs separate approval.

## Runbook revision 5 COMPLETE, 2026-11-16 (documentation only; STOP: waiting for approval)

- Approved by the user as "Option 3": runbook update for steps B, C, D and E, documentation only.
- Changed:
  - `RUNBOOK_2F_1C_LIVE_2UAV.md` (revision 5; new §17 per-step behaviour, §18 evidence classes and step E verification, **§19 OPEN DECISIONS E-D1 to E-D5**);
  - `RUNBOOK_2F_1C_REVISION_NOTES.md` (revision 5 entry);
  - this checkpoint.
- Backup: `evidence/backup_before_2F_1c_runbook_rev5/` (`SHA256SUMS`; each copy checked with `cmp`).
- Validation: `evidence/runbook_rev5_validation/01_verification.txt`.
  - Step E sums 10/10 OK; backups C, D, E all OK; backup B 10/10 content files OK (its self-listing line always fails).
  - Step D sums: 2 expected mismatches (files changed in E; chain intact).
  - Parm `82fca059…` unchanged; overlay `a2972bed…` unchanged and DISABLED.
  - Embedded tools identical to revision 4; 22 shell blocks pass `bash -n`; every console pattern exists in the source.
- Found while writing (revision notes R5-1 to R5-5):
  - revision 4's manual-LAND reason has been out of date since step A; the outcome is still BLOCKED;
  - §15.2 per-phase statistics were not revised (PLANNED).
- No Python, config, test, mission script, parameter, world or overlay change. No SITL, worker, Docker, SSH or Azure. No commit or push. Step F **not started**.
- Next: the user reviews revision 5 and answers §19. Then an independent review. Live testing needs separate authorization.

## Runbook revision 6 COMPLETE, 2026-11-18 (documentation only; NOT a GO; STOP)

- The independent readiness review (`reports/PHASE_2F_INDEPENDENT_FLIGHT_READINESS_REVIEW.md`) recommended NO-GO and found R1–R4.
- The user decided E-D1 to E-D5 (§19):
  - operator-only recovery provided R3 is addressed; overlay off; no watchdog;
  - fleet stop on any safety event;
  - no automatic restart;
  - a liveness pane;
  - stall threshold kept at 120 s.
- D-B3 is documented as an accepted limitation. Manual LAND is prohibited for this test.
- Revision 6 changes:
  - R1: §4.0 pre-start check; the container script is staged and sha-checked;
  - R2: the launcher writes the PID, and `mission_sigint` checks it against four sources;
  - R3: §11 J, the simulator-only blocked-run procedure;
  - R4: the Appendix A capture-verify-send block;
  - E-D4: a liveness pane.
- Validation: `reports/PHASE_2F_RUNBOOK_REV6_VALIDATION.md`. Backup: `evidence/backup_before_2F_1c_runbook_rev6/`.
- No code, configuration, parameter or overlay change. No simulator, Docker, worker, SSH or Azure activity. Appendix A not run. Nothing committed.
- **Next, each needing approval:**
  1. Re-review of revision 6.
  2. Appendix A disarmed validation, under its own authorization.
  3. Then authorization of 2F-1c.

## Runbook revision 7 COMPLETE, 2026-11-19 (RV6-1/2/3 closed, J5-U added; NOT a GO; STOP)

- Fixes are in the runbook-embedded helpers and gates only:
  - RV6-1: run-bound, latest-snapshot copy-back receipts;
  - RV6-2: `MANUAL_CMD` records verified by `cleanup_gate.sh`;
  - RV6-3: `leftover_mission_check` in §4.0 and before `uavsim up`;
  - J5-U: a simulator-only teardown with the mission left untouched.
- Tests: `tests/test_phase2f_runbook_safety_gates.py`, 35 cases, local stubs and dummy processes. The full suite is in `reports/PHASE_2F_FINAL_SAFETY_FIXES.md`.
- No flight code, configuration, parameter or overlay changed. No simulator, Docker, worker or Azure action. Appendix A not run.
- Next milestone, each step needing authorization: Appendix A (disarmed), then the first-UAV simulator validation.

## Appendix A live attempt, 2026-11-19 16:01–16:07 UTC: BLOCKED at §7 (simulator LEFT RUNNING under §11 J hold)

- Run `2F1c_20261119T160152Z`.
- Passed: §1, §2 and §4.0 (`PRESTART_OK`, RV6-3 live OK); §4; §5 (`uavsim up` rc 0, sysids 1 and 2); §6.
- **§7 failed** on a tool defect: the official manifest gives `endpoints.extra_out` as a LIST. Both the §7 assertion and `vehicle_probe.py load_manifest` expect a string and crash before binding ports, so there is no probe verdict.
- A4 was not run: the authorization forbids LAND commands.
- The NEVER-ARMED gate refused (BLOCKED non-empty). Two J2 snapshots were copied back with verified receipts (RV6-1 live OK).
- No vehicle command was sent, nothing was armed, no mission ran.
- Report: `reports/PHASE_2F_APPENDIX_A_LIVE_VALIDATION.md`.
- **On resume:**
  - J5 teardown needs the user's verbatim simulator-only authorization for this `RUN_ID`. The worker is Spot and accrues cost.
  - Then revision 8: a list-tolerant `extra_out` in the §7 script and the probe, with tests. Decide the A4 command. Re-run Appendix A.

## Run 2F1c_20261119T160152Z CLOSED and runbook revision 8, 2026-11-19 (Appendix A still BLOCKED)

- J5 simulator-only teardown done 16:18 UTC with the user's verbatim authorization: gate PERMITTED, `uavsim down` rc 0, 0 simulator processes, container idle, worker NOT deallocated. The run outcome is FAIL/BLOCKED.
- **Live evidence (passive rev-8 probe, 15 s):** both vehicles disarmed (fresh HEARTBEAT), STABILIZE, relative altitude 0.0 m, within 0.4 m of their pads, fix 6, battery 100%. **No EXTENDED_SYS_STATE on extra_out**, so on-ground is UNKNOWN and the gates can never PERMIT. This needs a design decision.
- Rev 8: `extra_out` list parsing (one shared parser); non-mutating A4 (`long REQUEST_MESSAGE 148` plus `route`); allow-list in the send block and the gate.
- Report: `reports/PHASE_2F_APPENDIX_A_BLOCKER_RESOLUTION.md`.

## Runbook revision 9, 2026-11-19: EXTENDED_SYS_STATE resolved offline (Appendix A ready for a separately authorized rerun)

- Root cause VERIFIED: ArduCopter 4.7.1 does not stream msg 245 by default (source, plus 0 in the run tlogs).
- Fix: Appendix A step 0, an allow-listed `long SET_MESSAGE_INTERVAL 245 1000000` per vehicle, verified by `route --command 511`. The probe and gates are unchanged and passive.
- Tests: 23 new, plus the updated gate and probe tests. The full suite result is in `reports/PHASE_2F_EXTENDED_SYS_STATE_RESOLUTION.md`.
- The worker is still running, with the container idle.
- Next: the user authorizes the Appendix A rerun (order: §1–§6, step 0, §7, steps 1–7, §13).

## Appendix A revision 9 LIVE: PASS, 2026-11-20 (run 2F1c_20261120T163226Z)

- Passed: step 0 (`SET_MESSAGE_INTERVAL 245` per vehicle, ACK 511 accepted by the target only, ON_GROUND stream); §7 probe TRUE; A1–A6 (`REQUEST_MESSAGE 148` routing ACKed by the target only; tlog command isolation).
- The §13 NEVER-ARMED gate PERMITTED; `uavsim down` rc 0. Only 4 allow-listed telemetry requests were sent; no arming, mode change or motion (0.000 m).
- Report: `reports/PHASE_2F_APPENDIX_A_REV9_LIVE_RESULTS.md`.
- Next, revision 10 (documentation): add step 0 to the 2F-1c mission procedure; fix D1 (`CMD` parameter line) and D2 (recorder-stop file name); note RTF about 0.33 and freshness margin. Then the worker §3 sync. Then the first controlled flight, only with separate authorization.
- The worker is still running; container idle.

## Revision 10 and worker sync, 2026-11-20 (flight NOT started)

- Runbook rev 10: §6b telemetry init in the flight procedure (`TELEMETRY_INIT` class, `FLIGHT_AUTHORIZATION.txt`); D1 `send_verified` with explicit args in the helpers; D2 `recorder.csv_path`; D4 tlog copy-back; §6c RTF monitor (`scripts/rtf_monitor.py`) and the flight RTF rule.
- Worker `pushpak-spot` synced with runbook §3 (0 deletions; all 167 src/scripts/config files identical).
- Report: `reports/FIRST_UAV_FLIGHT_READINESS_RTF.md`.
- **Decision needed:** 2-UAV ground RTF is about 0.33 < 0.50, so the pre-takeoff RTF rule blocks a 2-UAV flight.

## Revision 11: single-UAV first-flight path (2F-1s), 2026-11-20 (flight NOT started; needs the user's authorization)

- An explicit fleet selection of one uses the hardened fleet path (2-line orchestrator change).
- New: `config/uavsim_1uav_short_hop.yaml`; NV-aware tools; template `FLIGHT_AUTHORIZATION_TEMPLATE_2F1s.md` (`RUN_ID` `2F1s_FIRST_FLIGHT_01`).
- The worker is synced (169 files identical).
- Report: `reports/FIRST_SINGLE_UAV_FLIGHT_READINESS.md`.
- Next: the user's verbatim authorization, then the run with NV=1: §1 → §13.
