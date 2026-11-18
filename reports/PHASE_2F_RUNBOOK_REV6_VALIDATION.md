# Phase 2F: Runbook Revision 6 Validation

| | |
|---|---|
| Date | 2026-11-18 |
| Document | `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md`, revision 5 → **revision 6** |
| Authorization | The user approved the recommended Phase 2F decisions and authorized **documentation-only** preparation of revision 6 |
| Basis | `reports/PHASE_2F_INDEPENDENT_FLIGHT_READINESS_REVIEW.md`: NO-GO; findings R1–R4; decisions E-D1 to E-D5 |
| Labels | VERIFIED, REPORTED, PLANNED, BLOCKED, UNKNOWN. **UNKNOWN is never PASS.** Local and stub tests do not prove live behaviour |

## Result

Revision 6 addresses R1–R4 and records the user's decisions. It is internally consistent with the current code and reports (§3).

**It does not make the first two-UAV simulator flight a GO.** Revision 6 has not been re-reviewed. The Appendix A disarmed validation has not been run, and it stays a separate, explicitly authorized step. 2F-1c itself still needs separate authorization.

**No code changed.** No production Python, configuration, parameter, world or overlay file was modified. No simulator, Docker command, worker, SSH or Azure operation took place, and nothing was committed or pushed.

## 1. Changes

| Item | What changed | Where |
|---|---|---|
| **R1: unsafe container start** | **New §4.0 mandatory read-only pre-start check.** It passes only when all of these hold:<br>• Docker answers;<br>• the container is absent, created, exited or dead, or running with 0 simulator processes inside it;<br>• there are 0 `gz sim`, `arducopter` or `mavproxy` processes host-wide;<br>• ports 14750 and 14751 are free;<br>• every earlier run that reached T0 has a cleanup, authorized-teardown or user-resolution marker.<br><br>The container script (which begins with `docker rm -f`) runs only inside `if prestart_check && sha256sum -c`. It is now the **staged, sha-checked repository copy** (`138510c2…a585`), not the unchecked worker copy. A refusal removes nothing and starts nothing | Operator responsibility 1; §2; §4.0; §16 |
| **R2: indiscriminate SIGINT** | The launcher writes **its own PID** and then `exec`s `taskset` and Python, so `mission.pid` is the mission process by construction. It also refuses to start if `mission.pid` already exists. The new embedded `helpers.sh` adds `mission_pid_verified`, which checks four sources:<br>• the pid file;<br>• `/proc/<pid>/cmdline` naming this run's script, `--log-dir` and `--deadline-epoch`;<br>• `pgrep` finding exactly that one PID;<br>• the liveness record's `pid`.<br><br>It also adds `mission_sigint`: one SIGINT, only to a verified PID, recorded in `SIGINT_SENT`; a second call refuses; on failure it sends nothing and writes the reason to `BLOCKED`. The revision 5 instruction "send one SIGINT to each listed PID" is **removed**. | Operator responsibility 4; §1; §9; §10; §11 B; §16 |
| **R3: no end state for blocked runs** | **New §11 J, a SIMULATOR-ONLY blocked-run procedure:**<br>• J1 hold: nothing stopped, no SIGKILL, no vehicle commands, `BLOCKED` never edited;<br>• J2 read-only evidence snapshot with a sha manifest, and a verified copy-back every 15 min;<br>• J3 fixed escalation content, ending with an explicit yes/no/wait question;<br>• J4 Spot-eviction risk: no pre-emptive Azure action; after an eviction, escalate;<br>• J5 explicit, per-run, verbatim user authorization, with a gated teardown. The gate requires the authorization naming the `RUN_ID` and "simulator-only", an evidence snapshot, a verified copy-back, **no mission process**, the recorder stopped, and no previous cleanup;<br>• J6 restrictions: a teardown is never a cleanup pass; the run stays FAIL; markers are never forged.<br><br>§10, §11 D/E/H, §13 and §16 point to J | §10, §11, §13, §15, §16 |
| **R4: unverified command injection** | Appendix A step 4 is now one capture-verify-send block. It sends only when:<br>• the window name matches exactly, once (tmux `=name`), with exactly one pane;<br>• the capture is taken in the same block and is ≤ 5 s old;<br>• the capture shows the expected master and sysid;<br>• the recorder CSV shows **both** vehicles disarmed by a HEARTBEAT ≤ 5 s old.<br><br>The keys go to the **verified pane id** (`%N`). Any NO SEND stops step 4; no ad hoc retry | Appendix A |
| **E-D1** | Operator-only recovery for this simulator test, conditional on R3. Overlay stays disabled; no watchdog | Header, §11 D, §16, §19 |
| **E-D2, E-D3** | Recorded as decided; behaviour unchanged (fleet stop; no automatic restart) | §19 |
| **E-D4** | **Dedicated liveness pane**: the read-only checker every 5 s, detection only, with STALE and FINISHED prompts | Operator responsibility 11; §9; §12; §16; §19 |
| **E-D5** | Keep 120 s. Measurement evidence to collect: supervisor status and steps, recovery epochs, RTS timestamps, pane verdicts. The largest stamp gap is not logged by the code (UNKNOWN) | §12; §15; §16; §19; Appendix B |
| **D-B3** | Documented as an accepted limitation, with what happens and the operator action | §11 I; §16; §19 |
| **Manual LAND** | Prohibited for this test, by decision | Operator responsibility 7; §11; §16; §19 |
| Appendix A | Stays separate and explicitly authorized. It also needs §4.0. The step 5 REFUSE test now uses a separate `gate_test` directory, so the real `BLOCKED` file is never written for a test | Appendix A |
| §0 | The revision 5 review is done. **A re-review of revision 6 is required.** §19 answered | §0 |
| Revision notes, checkpoint | New revision 6 entry (changes, findings R6-1 to R6-6, open items); checkpoint entry | `RUNBOOK_2F_1C_REVISION_NOTES.md`, `PAUSE_CHECKPOINT.md` |

**Files changed:**

| File | sha256 before (revision 5) | sha256 after (revision 6) |
|---|---|---|
| `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | `d4cb4b91…8bea` | `6d98ba7b…5650` (1,482 → 1,890 lines) |
| `phase_reports/phase_2F/RUNBOOK_2F_1C_REVISION_NOTES.md` | `f12684b5…2d10` | `79d5a40b…d104` |
| `phase_reports/phase_2F/PAUSE_CHECKPOINT.md` | `47ce0577…d86d` | `9c7081fe…fecf` |

**Files added:**
- `phase_reports/phase_2F/evidence/backup_before_2F_1c_runbook_rev6/`: revision 5 copies, `git_status_short.txt` and `SHA256SUMS`;
- `phase_reports/phase_2F/evidence/runbook_rev6_validation/`: verification output, test scripts, fake mission and results;
- this report.

## 2. Checks performed

| # | Check | Result | Status |
|---|---|---|---|
| 1 | `bash -n` of every bash block in the runbook | **26 of 26 pass** (22 in revision 5, plus four new blocks: J2, J5, the liveness pane and Appendix A step 4. The §4.0 check and the §11 B helper call replace existing blocks) | VERIFIED (syntax) |
| 2 | Embedded tools unchanged | `vehicle_probe.py` `893764dd…aae92`, `cleanup_gate.sh` `5c772201…c604b`, identical to revisions 4 and 5 | VERIFIED |
| 3 | New embedded `helpers.sh` | sha `6d901359…41fe963e`; `bash -n` passes | VERIFIED |
| 4 | **R2 local test with a fake mission** (`test_r2.sh`; `set -m` emulates the interactive tmux shell; the real launcher block is used with only `source env.sh` and the CPU list changed) | **12 of 12 pass.** Specifically:<br>• the pid file is the Python process;<br>• it is verified;<br>• the liveness pid matches;<br>• `mission_sigint` delivered SIGINT (`KeyboardInterrupt`, `exit=130` propagated through `exec`);<br>• a second call is refused;<br>• refused, with the reason in `BLOCKED` and nothing sent, for: a foreign pid, two matching processes, a liveness-pid mismatch, a dead pid;<br>• the launcher refuses when `mission.pid` exists | VERIFIED (local, fake process) |
| 5 | **R1, R3 and R4 stub tests** (`test_r1_r3_r4.sh`; `docker`, `pgrep` and `ss` replaced by shell stubs; no daemon contacted) | **37 of 37 pass.**<br>• R1 (16): every refusal condition refuses, the three resolution markers pass, and the refusal path never reaches the script.<br>• R3 (10): each J5 gate condition refuses on its own; all present permits.<br>• R4 (11): a verified send goes to the pane id; armed or stale heartbeat, missing or duplicate window, two panes, the wrong pane text, `sysid 12` versus `1`, and a missing CSV all give NO SEND | VERIFIED (local, stubs) |
| 6 | Code unchanged | `SHA256SUMS_after_2F_1c_E` 10/10 OK. A whole-repository sha comparison against the snapshot taken after this morning's suite run (17:44 UTC): the only differences are the three documents above (modified) and the new backup files. The validation folder and `reports/` were outside that comparison | VERIFIED |
| 7 | Offline suite | Not re-run: no code, configuration or test changed (check 6). Last result today: **1068 passed, 1 xfailed** (17:35–17:44 UTC, readiness review) | VERIFIED (by the unchanged hashes) |
| 8 | Official parm and overlay | Parm `82fca059…`; overlay `a2972bed…`, unchanged and **disabled** (not referenced by any step) | VERIFIED |
| 9 | Backup of revision 5 | `SHA256SUMS` 4/4 OK; each copy checked with `cmp` at backup time | VERIFIED |
| 10 | Cross-references | Every new anchor exists exactly once: §4.0, §11 J and J1–J6, the liveness pane, §19 DECISIONS. §11 J is referenced 38 times, §4.0 12 times, `mission_sigint` 13 times. No stale "open decision", "each listed PID", `kill -INT $(cat …)` instruction or unchecked `$W/bench/scripts/04_start` invocation remains. Code fences balanced (52) | VERIFIED |
| 11 | Code facts that revision 6 relies on | • `--log-dir` is the run directory (`flight_run_logger.py` 99–104), so the liveness file is `$RUN/run/mission_liveness.json`.<br>• The liveness record holds `pid` (`swarm_orchestrator.py` `_liveness_record`).<br>• `--record-video` (default off) starts a child with the same `--log-dir` (`run_swarm_mission.py` 223–231).<br>• `RecoveryWatch.as_dict()` has no maximum-gap field.<br>• Progress is stamped per loop tick (`swarm_orchestrator.py` 1009, 1273).<br>• Recorder CSV columns (embedded probe): `armed` at index 13, `custom_mode` at 14 | VERIFIED (code) |
| 12 | Git | HEAD `5378402`; tracked-file entries 39, unchanged. Nothing staged or committed | VERIFIED |

Evidence: `phase_reports/phase_2F/evidence/runbook_rev6_validation/` (`01_verification.txt`, `r2_results.txt`, `r1_r3_r4_results.txt`, the two test scripts, `fake_prj/`, `SHA256SUMS`).

## 3. Internal consistency with code and reports

- **Console strings and gate behaviour:** unchanged. Revision 6 adds no new log-string dependency. `cleanup_gate.sh` is byte-identical.
- **SIGINT disposition:** Python still runs in the foreground of the background subshell, as in revision 5. The local test confirmed that SIGINT is delivered and handled under job control. The mission installs its own handler later (`swarm_orchestrator.py` 2393). Live behaviour remains UNVERIFIED.
- **Exit codes:** `exec` preserves Python's exit status in `mission_exit.txt` (test: `exit=130`). Exit 0/3/4 semantics are unchanged.
- **The §13 gates still refuse exit 3 and 4.** §11 J5 does not bypass them: it is a separate, user-authorized simulator teardown that never writes `13_cleanup_done.txt`, and the run stays a FAIL.
- **D-B1 is not solved.** E-D1 accepts operator-only recovery for this simulator test only.
- **Step reports:** the descriptions in §17 and §18 are unchanged and still match `STEP_2F_1C_{B,C,D,E}_REPORT.md`. The decisions in §19 match the user's approval.

## 4. Unresolved blockers (revision 6 does not clear these)

| # | Blocker | Status |
|---|---|---|
| 1 | **Re-review of revision 6** | PLANNED |
| 2 | **Appendix A disarmed SITL validation** not run (separate authorization). EXTENDED_SYS_STATE availability, stream rates, `battery_remaining`, tlog location, MAVProxy pane text, tmux `=name` support and probe and gate behaviour are all still UNVERIFIED or UNKNOWN | BLOCKED until authorized and passed |
| 3 | All 2F-1c0 and B–E safeguards mock-only; the new runbook helpers local or stub-only | UNVERIFIED live |
| 4 | Separate authorization of 2F-1c | Not given |
| 5 | Worker `pushpak-spot` deallocated (REPORTED). Not checked since the VM move: its software, SSH reachability (the HostName is a literal IP) and its eviction policy | UNKNOWN |
| 6 | **Mission alive but unresponsive with vehicles airborne:** no teardown path. J5 requires no mission process and never signals beyond the single verified SIGINT | BLOCKED: user decision |
| 7 | D-B1 (no protection after an abrupt death) and D-B3 (accepted limitation) | BLOCKED, documented |
| 8 | Backup gate (`reports/AI_INTEGRATION_BACKUP_GATE.md`) still failed: the runbook, code and evidence have no verified off-VM copy except `phase_reports/` and `reports/` on Box as of this morning. Revision 6 and today's reports were written after that copy | Programme risk, not a flight-safety blocker |

## 5. Rollback

To restore revision 5 exactly, run from the repository root:

```bash
B=phase_reports/phase_2F/evidence/backup_before_2F_1c_runbook_rev6
(cd $B && sha256sum -c SHA256SUMS)                       # must be all OK first
cp -p $B/RUNBOOK_2F_1C_LIVE_2UAV.md      phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md
cp -p $B/RUNBOOK_2F_1C_REVISION_NOTES.md phase_reports/phase_2F/RUNBOOK_2F_1C_REVISION_NOTES.md
cp -p $B/PAUSE_CHECKPOINT.md             phase_reports/phase_2F/PAUSE_CHECKPOINT.md
sha256sum phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md   # expect d4cb4b919993b6bd…8bea (revision 5)
```

No code rollback is needed, because no code changed. The validation folder and this report can be kept as a record.
