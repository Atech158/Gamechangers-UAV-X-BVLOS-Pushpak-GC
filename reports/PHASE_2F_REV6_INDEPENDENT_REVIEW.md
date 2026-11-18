# Phase 2F: Revision 6 Re-review

| | |
|---|---|
| Date | 2026-11-18 |
| Reviewed files | `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` (revision 6, sha `6d98ba7b…5650`), `RUNBOOK_2F_1C_REVISION_NOTES.md`, `PAUSE_CHECKPOINT.md`, `reports/PHASE_2F_RUNBOOK_REV6_VALIDATION.md`, and the code the runbook relies on (`swarm_orchestrator.py`, `recovery_supervisor.py`, `run_swarm_mission.py`, `flight_run_logger.py`, `check_mission_liveness.py`, the embedded `cleanup_gate.sh` and `vehicle_probe.py`) |
| Method | Read-only. The text was compared with code; each R1–R4 mechanism re-read against its stated guarantee; read-only checks on the main VM and the worker. No simulator, Docker run, vehicle or flight |
| **Independence caveat** | This re-review was done by the same assistant that wrote revision 6, so it is **not organisationally independent**. A human reviewer should confirm its conclusions before Appendix A is authorized |
| Labels | VERIFIED (code or local), REPORTED, PLANNED, BLOCKED, UNKNOWN. **Mocked, stub and local tests are not simulator evidence** |

## Verdict

- **Revision 6 addresses R1–R4 as designed**, and the decisions E-D1 to E-D5 are recorded consistently.
- This re-review found **three new findings** (RV6-1 to RV6-3) and one carried open problem: a mission that is **alive but unresponsive**.
  - None of them affects the *disarmed* Appendix A validation's safety.
  - RV6-1 and RV6-3 should be fixed in a documentation-only revision 7 before any armed run.
- **The disarmed validation (Appendix A) can be proposed for separate approval**, under the conditions in `PHASE_2F_APPENDIX_A_READINESS.md`.
- **The two-UAV flight is NOT GO.**

## 1. R1–R4: verification

| Item | What revision 6 guarantees | Evidence | Status |
|---|---|---|---|
| **R1** Non-destructive pre-start | The container script (which begins with `docker rm -f`) runs only inside `if prestart_check && sha256sum -c …`. The check refuses on any of:<br>• Docker not answering;<br>• the container running with simulator processes, or an unreadable state;<br>• unexpected states;<br>• host-wide `gz sim`/`arducopter`/`mavproxy`;<br>• bound extra_out ports or no `ss`;<br>• an unresolved earlier run.<br><br>The script copy is sha-pinned (`138510c2…a585`) | Block text re-read. 16/16 stub cases (validation report). **Worker today:** its own copy has the same sha `138510c2…`; the container has been `Exited (143)` for 9 days; 0 simulator processes; ports free | **VERIFIED (local, stubs)**, UNVERIFIED on the worker. Gap: **RV6-3** |
| **R2** Exact PID, single SIGINT | The launcher writes `$$` and then `exec`s `taskset` and Python, so the pid file is the mission by construction. `mission_pid_verified` checks four sources: the pid file, `/proc` cmdline, exactly one `pgrep` match, and the liveness `pid`. `mission_sigint` sends one SIGINT, writes `SIGINT_SENT`, and refuses a second call or an unverified PID, recording the reason in `BLOCKED`. The revision 5 "SIGINT each listed PID" is removed | Code facts re-checked: `--log-dir` = run dir (`flight_run_logger.py` 99–104); liveness `pid` (`_liveness_record`); the `--record-video` child shares `--log-dir` (`run_swarm_mission.py` 223–231). 12/12 fake-process cases, including SIGINT delivery under job control (`exit=130`) | **VERIFIED (local, fake process)**. Live SIGINT handling of the real mission: UNVERIFIED |
| **R3** Simulator-only blocked runs | J1 hold → J2 evidence and copy-back → J3 escalation → J4 Spot eviction → J5 explicit per-run authorization and a gated teardown → J6 restrictions. The §13 gates are unchanged; a teardown is never a pass | Text re-read. 10/10 gate cases. **New fact:** the worker's Spot `evictionPolicy` is **Deallocate** (IMDS, read today), so the worker disk survives an eviction. J4 called this UNKNOWN; revision 7 can update it | **VERIFIED (local, stubs)**. Gaps: **RV6-1**, and the alive-unresponsive case (§3) |
| **R4** Verified tmux target and fresh disarmed telemetry | One block: exact window name (`=name`), exactly one pane; fresh capture (≤ 5 s) showing the expected master and sysid; both sysids show a HEARTBEAT ≤ 5 s old with `armed` 0 in the recorder CSV; send to the verified **pane id** | Block text re-read. CSV column indices match the embedded probe (`armed` index 13, `custom_mode` 14). 11/11 stub cases | **VERIFIED (local, stubs)**. The tmux `=name` support, the pane text and the scrollback depth are UNKNOWN until Appendix A. Gap: **RV6-2** |

## 2. Decisions and carried limitations: consistency

| Item | Recorded where | Consistent? |
|---|---|---|
| E-D1 operator-only recovery (conditional on R3), overlay disabled, no watchdog | Header, operator responsibilities, §11 D, §16, §19, revision notes, checkpoint | Yes |
| E-D2 fleet stop and whole-fleet recovery | §19 (the §9 table is unchanged) | Yes |
| E-D3 no automatic restart | §19 (the §10 row is unchanged) | Yes |
| E-D4 dedicated liveness pane | Operator responsibility 11, §9, §12, §16, §19 | Yes |
| E-D5 keep 120 s and measure | §12, §15, §16, §19, Appendix B. The stamp is per loop tick (code lines 1009 and 1273, VERIFIED). The maximum gap is not logged (UNKNOWN) | Yes |
| D-B3 accepted limitation | §11 I, §16, §19 | Yes |
| Manual LAND prohibited | Operator responsibility 7, §11, §16, §19 | Yes |
| D-B1 not solved | §11 D, §16, §17.4, §19 | Yes |
| Companion-loss overlay | `a2972bed…`, unchanged, not referenced by any step, **DISABLED** | Yes. It is stored in Git as a file only; storing it does not enable it |

No contradictions were found. The `§0` checkbox for the decisions is ticked; the review and authorization boxes remain open.

## 3. New findings

| # | Finding | Evidence | Severity | Recommended fix (revision 7, documentation only) |
|---|---|---|---|---|
| **RV6-1** | The J5 teardown gate accepts **any** earlier `copy-back verified` line. A copy-back verified before the *latest* J2 snapshot would still satisfy it, so the newest evidence could be missing from the main VM at teardown | `teardown_gate`: `grep -q "copy-back verified" $RUN/operator_log.txt`. J2 writes the snapshot epoch to `70_blocked_evidence_done` | MEDIUM (evidence integrity; simulator only) | Require `copy-back verified <E>`, where `<E>` = the content of `70_blocked_evidence_done` |
| **RV6-2** | Appendix A's send block logs `SENT '…' to pane …` in `operator_log.txt`. The NEVER-ARMED cleanup gate's manual-action check matches only `manual` or `send-keys`, so Appendix A's mode commands do **not** trigger it. Appendix A step 5 then gets a PERMIT, as its design expects, but the gate's "no manual action" meaning is silently bypassed | Gate line `grep -Eqi 'manual|send-keys'` (embedded `cleanup_gate.sh`). The send block's log text | LOW (vehicles stay disarmed and the final independent probe still runs) | Have the send block log the words `MANUAL send-keys (Appendix A, disarmed)`. Make Appendix A step 5 state explicitly that the NEVER-ARMED gate is expected to **refuse** after step 4 sends, and run its PERMIT test **before** step 4 |
| **RV6-3** | §4.0 does not check for a still-running **mission process** from an earlier run. Simulator processes and run markers are checked, but not `run_swarm_mission.py`. A hung mission that recovers after a new simulator starts would hold the same sysids and endpoints and could command the **new** vehicles | `prestart_check` body. Endpoints are deterministic: MAVLink 14650 + 10·N, sysid 1 + N (official `allocator.py`, `forest_rescue.yaml`) | MEDIUM (for armed runs) | Add to §4.0: refuse if `pgrep -f "scripts/run_swarm_mission.py"` finds anything. Prerequisite for §3 below |

## 4. Unresolved problem: mission alive but unresponsive while vehicles may be airborne

**Current state (VERIFIED, runbook §16):**
- J5 requires *no* mission process.
- Only the single verified SIGINT may be sent, and SIGKILL is never allowed.

So if the mission process stays alive but does not respond (no S2 or S3 after the SIGINT, or a STALE liveness record, i.e. its event loop is blocked) while simulated vehicles hover, **there is no defined end state**. On a Spot worker that state can last until an eviction.

**Constraints:**
- no change to the flight controller or mission logic;
- no overlay;
- no new recovery subsystem;
- no SIGKILL;
- simulator only.

**Proposed narrowest resolution: "J5-U", a documentation-only variant of the authorized simulator teardown.** It is PLANNED and needs the user's decision and a reviewed revision 7.

1. **Entry condition.** All of these must hold:
   - the mission process exists (verified by `mission_pid_verified`, or at least one `pgrep` match);
   - **either** `SIGINT_SENT` exists and no S2 appeared within 60 s, **or** the liveness checker has reported STALE continuously for ≥ 120 s (the E-D5 stall value, reused, nothing new);
   - and the J2 evidence, including the recorder CSV, has been snapshotted and its copy-back verified *for that snapshot* (RV6-1 fixed).
2. **Authorization.** The user's verbatim text must name the `RUN_ID`, the words `simulator-only`, **and** `mission unresponsive`. A normal J5 authorization does not cover J5-U.
3. **Action.** The same teardown as J5 (`uavsim down` inside the container, then the bracketed `pkill -TERM` fallback once), **leaving the mission process untouched**:
   - no signal beyond the one SIGINT already sent;
   - never SIGKILL.

   In a simulator, stopping UAVSim ends the simulated vehicles. That removes the only thing the hung mission could endanger, without touching the mission.
4. **After.**
   - Write `13_authorized_teardown_done.txt`, recording "mission pid N left running".
   - The run stays FAIL.
   - **RV6-3 makes §4.0 refuse any new simulator start while that mission process exists**, so a mission that later un-freezes cannot reach new vehicles.
   - What to do with the leftover process (wait for it to exit, or a user decision on SIGTERM) stays a user decision. Nothing is sent automatically.
5. **Never on real hardware.** On hardware, stopping the "simulator" has no meaning. The hardware answer remains D-B1 / E-D1 (an autopilot-native failsafe or an approved watchdog).

**Why this is the narrowest:**
- it adds no code, no autopilot parameter, no overlay and no second commander;
- it reuses existing thresholds (60 s from the §10 rows, 120 s from E-D5) and the existing J5 teardown commands;
- its only new requirement (RV6-3) is a read-only process check.

| Alternative | Why not |
|---|---|
| SIGKILL the mission | Forbidden |
| Repeat SIGINT or SIGTERM | The mission ignores repeats by design, and it is hung |
| Enable the overlay | Excluded by E-D1 |
| Watchdog | Excluded by E-D1 |

## 5. Evidence classes (unchanged by this re-review)

| Class | Steps B–E and revision 6 helpers |
|---|---|
| Mocked pytest | 1068 passed, 1 xfailed (VERIFIED today, 17:44 UTC; code unchanged since: the baseline commit `244f11a` tree equals the tested tree apart from `.gitignore` and the user's `README.md`) |
| Local, stub or fake-process | Revision 6 helpers: 12 + 37 cases |
| Disarmed SITL | **None** (Appendix A not run) |
| Armed SITL | **None** after 2F-1c0 |
| Flight | **None** |

## 6. Conclusion

| Question | Answer |
|---|---|
| Does revision 6 address R1–R4? | **Yes**, at the VERIFIED (local, stub) level, with gaps RV6-1 to RV6-3 |
| Are E-D1 to E-D5 and the carried limitations consistent? | **Yes** |
| Is the alive-unresponsive case resolved? | **No.** J5-U is proposed above and needs a user decision and revision 7 |
| Can the disarmed validation (Appendix A) be proposed for separate approval? | **Yes.** Nothing in RV6-1 to RV6-3 or J5-U makes a disarmed, no-mission validation unsafe. Its conditions are in `PHASE_2F_APPENDIX_A_READINESS.md` |
| Is the two-UAV flight GO? | **NO** |
