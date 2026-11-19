# Phase 2F: Final Safety Fixes (Runbook Revision 7)

| | |
|---|---|
| Date | 2026-11-19 |
| Scope | Close RV6-1, RV6-2 and RV6-3 from `reports/PHASE_2F_REV6_INDEPENDENT_REVIEW.md`; document and enforce J5-U |
| Labels | VERIFIED (local), REPORTED, PLANNED, BLOCKED, UNKNOWN. **All evidence here is local: stubs and dummy processes. Nothing is live-validated** |

## Files changed

| File | Change |
|---|---|
| `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | Revision 7. Embedded `helpers.sh` (+`is_mission_controller`, `leftover_mission_check`, `copyback_receipt`, `copyback_verified_latest`); embedded `cleanup_gate.sh` (+ manual-command record check); §4.0; §5; §11 J2, J5, **J5-U (new)**, J6; §16; Appendix A step 4 and step 5; header |
| `tests/test_phase2f_runbook_safety_gates.py` (new) | 35 regression tests. They extract the code **from the runbook**, so the tests fail if the runbook drifts |
| `phase_reports/phase_2F/RUNBOOK_2F_1C_REVISION_NOTES.md`, `PAUSE_CHECKPOINT.md` | Revision 7 entries |
| `phase_reports/phase_2F/evidence/backup_before_2F_1c_runbook_rev7/` | Revision 6 copies and `SHA256SUMS` |
| This report | — |

**No production flight code, mission logic, configuration, parameter or overlay was modified.**

Embedded file checksums:
- `helpers.sh` `8a9ba4a8…638cf1`;
- `cleanup_gate.sh` `648987b0…13ee`;
- `vehicle_probe.py` `893764dd…aae92`, unchanged.

## Resolutions

**RV6-1: evidence freshness. FIXED (VERIFIED local).**
- **Frozen snapshots.** Each J2 snapshot is a frozen copy `70_snapshot_<E>/` holding the `RUN_ID` and its own `SHA256SUMS`.
- **Receipt on the main VM.** `copyback_receipt` issues a receipt (`RUN_ID`, `SNAPSHOT`, `MANIFEST_SHA256`, `FILES`, `RESULT=VERIFIED`, `VERIFIED_AT`). It does so only when the copied snapshot passes `sha256sum -c` and its `RUN_ID` matches. The receipt is then returned to the worker.
- **Check on the worker.** `copyback_verified_latest` refuses on any of:
  - a newer snapshot, including one still in progress;
  - a missing receipt or snapshot;
  - another run id;
  - another snapshot id;
  - a manifest hash mismatch;
  - missing, repeated or extra fields;
  - a result other than `VERIFIED`.
- **Gates.** J5 and J5-U use it. The free-text `copy-back verified` line no longer counts. A refusal stops nothing.

**RV6-2: Appendix A command records. FIXED (VERIFIED local).**
- **Recording.** Every attempt writes a `MANUAL_CMD` ATTEMPT record *before* any check, then exactly one outcome: SENT, NO_SEND (with the reason) or SEND_FAILED. The same line goes to `manual_commands.log` and `operator_log.txt`.
- **Authorized versus unauthorized.** Only with `APPENDIX_A_AUTHORIZATION.txt` (naming the `RUN_ID`, "Appendix A" and "disarmed") is the class `APPENDIX_A_DISARMED`. Otherwise it is `UNAUTHORIZED` and nothing is sent.
- **Disarmed-only restrictions kept.** These are unchanged: exact window, single pane, fresh capture, expected master and sysid, both vehicles disarmed by a fresh HEARTBEAT, send to the verified pane id. A started mission also blocks sending.
- **`cleanup_gate.sh`, both paths.** It refuses on:
  - any manual or `send-keys` mention that is not a record;
  - malformed records;
  - another run id or class;
  - an unpaired or mismatched ATTEMPT/outcome;
  - a missing authorization;
  - a started mission;
  - **any** record on the NORMAL (flight) path.

  A never-armed run with valid, authorized disarmed records is PERMITTED. The final independent probe is still required.

**RV6-3: leftover mission process. FIXED (VERIFIED local).**
- **Identity.** `leftover_mission_check` scans all of `/proc`. Identity comes from the argv: a Python interpreter as `argv[0]` **and** an argument ending in `run_swarm_mission.py`.
- **Refusals.** Alive, stopped or hung controllers refuse. A zombie Python process, an unreadable cmdline or `hidepid` mean the state is UNKNOWN, which also refuses.
- **Old pid files.** An earlier run's `mission.pid` is reported only, so a reused PID is not mistaken for a mission.
- **Where it runs.** In §4.0, and again immediately before `uavsim up` in §5. `up` now runs inside the `if`, so a recovered old mission cannot reach a new simulator.
- **Never signals.** The check never signals, kills or restarts anything. The reason is recorded in `04_` or `05_mission_process_check.txt` and the operator log.
- **Defect fixed during testing.** The first version matched any process whose text mentioned the script, including the checker's own `bash -c`. It now uses the argv, and a regression test covers this.

## J5-U status: DOCUMENTED AND GATE-ENFORCED (simulator only); UNVERIFIED live

| Restriction | How it is enforced |
|---|---|
| Simulator only | §11 J5-U header. Not applicable to physical UAVs, where D-B1 remains **BLOCKED** |
| Per-run written authorization | The gate requires `RUN_ID`, `simulator-only` and `mission unresponsive` in `SHUTDOWN_AUTHORIZATION.txt` |
| Unresponsive shown | A verified SIGINT at least 120 s old, plus either no recovery start or liveness STALE now |
| Telemetry and logs preserved | A J2 snapshot at least 120 s after the SIGINT, with its copy-back receipt verified (RV6-1) |
| No process killing, no SIGKILL | The mission is left untouched. Only the simulator stops (`uavsim down`, then the bracketed `pkill -TERM` inside the container once) |
| No manual vehicle commands | None in the procedure |
| Never a success | `13_authorized_teardown_done.txt` states `MISSION_LEFT_RUNNING` and that the run is FAIL |
| The leftover mission cannot reach new vehicles | RV6-3 refuses every new start while it exists |

## Tests

| Test | Result |
|---|---|
| `tests/test_phase2f_runbook_safety_gates.py` | **35 passed**. RV6-1: 8. RV6-2: 13 (including 5 parametrized inconsistency cases). RV6-3: 8 (clean, script-mentioning text, live, hung/stopped, stale pid file, reused PID, ambiguous zombie, §4.0 refusal plus §5 gating). J5-U: 5. R2 regression: 1 |
| Full offline suite (`PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q`) | **1103 passed, 1 xfailed**, rc 0, 520 s (2026-11-19). That is the previous 1068 plus the 35 new tests; the xfail is the known legacy MAVSDK case. Runbook §0 now expects 1103 |
| `bash -n`: 28 runbook bash blocks, plus the embedded `helpers.sh` and `cleanup_gate.sh` | All pass |
| Runbook/helper consistency | The tests run the code extracted from the runbook. No runbook log line contains `manual` or `send-keys`, so normal operation does not trip the new gate check |
| Secret scan of the commit | See the commit; result reported in the final message |

## Unresolved safety blockers

- D-B1: no protection after an abrupt mission death on **physical** UAVs. BLOCKED.
- D-B3 (accepted limitation): an emergency during a descent already under way is not paused.
- Everything in runbook §16 and §18 that is UNVERIFIED live:
  - EXTENDED_SYS_STATE on extra_out;
  - MAVProxy pane text and tmux `=name`;
  - real ArduPilot reactions.
- `uavx-swarm` versus `UAV-X-BVLOS-TECHFEST` repository divergence and the AI-01 backup gap (outside flight safety).

## Readiness

| Question | Answer |
|---|---|
| Appendix A (disarmed, no mission) | **READY FOR SEPARATE AUTHORIZATION.** Prerequisites as in `PHASE_2F_APPENDIX_A_READINESS.md`; the RV6-2 fix is now in place |
| First UAV simulator test | **Remains BLOCKED** until Appendix A is authorized, run and passed, and the first-UAV run has its own authorization. The worker's source must first be synced (runbook §3) |
| Two-UAV flight | **NOT GO** |
