# 2F-1c runbook: revision notes

## Revision 11 (2026-11-20): single-UAV variant 2F-1s (first autonomous flight)

| Change | Detail |
|---|---|
| Flight code (minimal) | `swarm_orchestrator.py`: an **explicit** fleet selection now uses the hardened fleet path for any size, including one vehicle (`if multi_sel is not None`, previously `len > 1`). `_fleet_diagnostics` keys on `altitude_plan`. No selection: the legacy single-UAV path is unchanged (existing test still passes) |
| Mission | `config/uavsim_1uav_short_hop.yaml` = the approved 2-UAV config with only `uavsim_vehicles: "1"` and the name changed: 20 m layer, hold 10 s, one 40 m east waypoint, dwell 20 s, return to pad, land, confirm |
| Fleet size | `NV` (1 or 2) is chosen before §1 and written into `env.sh` (default 2). §2 stages `official_1uav.yaml` (`198d1dee…`). §5 uses `official_${NV}uav.yaml`. §9 uses `uavsim_${NV}uav_short_hop.yaml`. §12 analyze layers per `NV`. §6b loops over `NV` vehicles and **refuses if `NV` is not 1 or 2** (an unset `NV` used to mean zero iterations, which is fail-open; fixed). §7 requires exactly `NV` manifest vehicles with the identity prefix |
| Probe | Fleet of 1 or 2 with strict prefix identity (gimbal_0/sysid 1, then gimbal_1/sysid 2); port uniqueness per vehicle; `state` TRUE only if every vehicle is TRUE; `gate` (manual LAND) needs 2 vehicles; `route --fleet 1\|2` (target must be in the fleet) |
| Cleanup gate | The vehicle count comes from the run manifest (1 or 2) and must equal the probe's report |
| `send_verified` | The disarmed check covers the manifest's vehicles; the target sysid must be in the manifest |
| §1 | A pre-set `RUN_ID` is kept, so the user can authorize an exact ID in advance |
| Template | `FLIGHT_AUTHORIZATION_TEMPLATE_2F1s.md` (proposed `RUN_ID` `2F1s_FIRST_FLIGHT_01`) |
| Defects found by the new tests and fixed | §7 endpoint-uniqueness hard-coded `== 2`; §6b fail-open on unset `NV`; a bash quoting bug in `send_verified` (an apostrophe inside `${…:-…}`) |
| Tests | `src/uavx/tests/test_phase2f_1s_single_uav.py` (13, real orchestrator); `tests/test_phase2f_1s_tools.py` (25); fixtures of the existing runbook tests now use the real manifest |

**Not changed:** limits, geofence, timeouts, layers, deadline, gates' strictness, §6c RTF rule, J5/J5-U, the overlay.

**Known non-blocking limitation:** §12 `analyze` clock agreement needs 2 vehicles (§15.2 scaling criterion only).

---

## Revision 10 (2026-11-20): flight-procedure telemetry init, send-path and recorder fixes, RTF rule

Sources:
- the live Appendix A run `2F1c_20261120T163226Z` (deviations D1–D4 in `reports/PHASE_2F_APPENDIX_A_REV9_LIVE_RESULTS.md`);
- the user's flight RTF rule (2026-11-20).

Report: `reports/FIRST_UAV_FLIGHT_READINESS_RTF.md`.

| Change | Detail |
|---|---|
| **§6b (new)** Telemetry init in the flight procedure | The step validated live in Appendix A, as one block: a recorder (`30_record_T0.csv`, path saved in `recorder.csv_path`), then `send_verified` of `long SET_MESSAGE_INTERVAL 245 1000000` to each vehicle, then `route --command 511` per vehicle. Any failure records BLOCKED and §7 is not reached. Appendix A step 0 now means §6b |
| Class `TELEMETRY_INIT` | Only `SET_MESSAGE_INTERVAL 245 1000000`. Authorized by `APPENDIX_A_AUTHORIZATION.txt` or `FLIGHT_AUTHORIZATION.txt` naming the `RUN_ID`; refused after a mission start. **Both** §13 gate paths accept it. `APPENDIX_A_DISARMED` records are still refused on the NORMAL path |
| D1 | `mrec` and `send_verified` moved into the §1 `helpers.sh` with **explicit arguments** (`send_verified V EXP_MASTER EXP_SYSID 'CMD' [REC_CSV]`). Leftover shell variables cannot change the target or command. The Appendix A step 4 block is now one call |
| D2 | Every recorder start writes `recorder.csv_path`. The §12 stop block checks the end marker in that file (fallback `30_record.csv`) |
| D4 | The J2 (f) copy-back also copies `*.tlog` separately, before the receipt |
| **§6c (new)** RTF | `scripts/rtf_monitor.py` reads Gazebo `/stats` (`gz.msgs.WorldStatistics`; gz-sim 8 VERIFIED) and computes **global** RTF as Δsim_time / host Δt, plus CPU, GPU, RAM and UAV count. Gate: 5-s rolling RTF < 0.50 for 15 s gives FAIL (latched), `PERFORMANCE_GATE FAIL` and a fail file. Flight rule: pre-takeoff 15-s average < 0.50 means do not arm; in flight, report, send nothing, await the user. Read-only |
| Unchanged | Probe (`c3ffdb4c…`); §7 logic; freshness, sysid and port rules; J5 and J5-U |
| Tests | New `tests/test_phase2f_rev10.py` (27). Updated `test_phase2f_runbook_safety_gates.py` (45) and `test_phase2f_extended_sys_state.py` (23) for the new layout |

**Embedded checksums (rev 10):**
- `helpers.sh` `d87f1369…be1f8c`;
- `cleanup_gate.sh` `83948404…a9bd46`;
- `vehicle_probe.py` `c3ffdb4c…f89d`, unchanged.

**Readiness note:** with 2 UAVs on the ground, RTF is about 0.33 (VERIFIED twice), so the pre-takeoff RTF rule will stop a 2-UAV flight. Needs a user decision.

---

## Revision 9 (2026-11-19): EXTENDED_SYS_STATE (245) telemetry request, Appendix A step 0

**Root cause (VERIFIED; report `reports/PHASE_2F_EXTENDED_SYS_STATE_RESOLUTION.md`):** ArduCopter V4.7.1 in the official image can send message 245, but it is in none of Copter's stream groups. MAVProxy's master-link tlogs of run `2F1c_20261119T160152Z` hold 0 of them in about 860 s per vehicle. MAVProxy forwarding (`no_fwd_types` = {`BAD_DATA`}) and the probe endpoints are not at fault.

| Change | Detail |
|---|---|
| Appendix A step 0 (new; after §6, before §7) | Per vehicle, `long SET_MESSAGE_INTERVAL 245 1000000` (1 Hz, runtime, no parameter write), sent through the step 4 block (recorded, allow-listed, verified pane, both disarmed). A dedicated `30_record_A0.csv` recorder; `route --command 511` must PASS |
| `vehicle_probe.py route --command 512\|511` | 511 adds `target_extended_sys_state_seen`: at least 2 messages 245 from the target, on its own port, with a defined landed state |
| Allow-list | Send block `A4_ALLOWED` array and `cleanup_gate.sh` accept exactly `long REQUEST_MESSAGE 148` and `long SET_MESSAGE_INTERVAL 245 1000000`. `REC_CSV` selects the recorder CSV |
| Unchanged | Probe `state` verdict logic, freshness (5 s), sysid and port rules; both §13 gates; §7 logic |
| Tests | New `tests/test_phase2f_extended_sys_state.py` (23, loopback telemetry through the real probe and the real gate); `tests/test_phase2f_runbook_safety_gates.py` (45); `tests/test_phase2f_probe_manifest_and_routing.py` (44) |

**Embedded checksums (rev 9):**
- `vehicle_probe.py` `c3ffdb4c…f89d`;
- `cleanup_gate.sh` `7f14c16a…ffdf`;
- `helpers.sh` `8a9ba4a8…638cf1`, unchanged.

**Open:**
- The live effect is UNVERIFIED until the next authorized Appendix A.
- The 2F-1c mission procedure does not yet include step 0. PLANNED; without it, §7 stops.

---

## Revision 8 (2026-11-19): Appendix A live blockers (manifest format, non-mutating routing)

Source: live Appendix A run `2F1c_20261119T160152Z` (`reports/PHASE_2F_APPENDIX_A_LIVE_VALIDATION.md`). That run was torn down under J5 with the user's verbatim authorization. Resolution report: `reports/PHASE_2F_APPENDIX_A_BLOCKER_RESOLUTION.md`.

| Change | Detail |
|---|---|
| `vehicle_probe.py` `parse_extra_out` | Accepts a string or a list with **exactly one** `127.0.0.1:<1024..65535>` entry. Refuses empty or multiple entries (never picks one), non-strings, other hosts, malformed addresses, bad ports. `load_manifest` also refuses an `endpoints.sysid` that differs from the vehicle sysid. Errors are JSON verdicts (`BLOCKED_BAD_EXTRA_OUT`, `BLOCKED_ENDPOINT_SYSID_MISMATCH`), exit 2 |
| §7 identity check | Imports `parse_extra_out` from the staged probe (one parser), and asserts that the endpoint sysid equals the vehicle sysid. The §13 gates use the same parser through the probe |
| Recorder | Also records `COMMAND_ACK` in two **trailing** columns `ack_command`, `ack_result`; columns 0–18 are unchanged |
| `vehicle_probe.py route` | Offline routing verdict. PASS needs all of: the target's `COMMAND_ACK` 512 accepted; none from the other sysid; both disarmed before and during the window; `custom_mode` unchanged |
| Appendix A step 4 | The command is `long REQUEST_MESSAGE 148` (non-mutating; MAVProxy 1.8.75 source verified in the official image). `mode LAND` and the restore step are removed. The send block allow-list refuses any other command (the attempt is still recorded). `cleanup_gate.sh` refuses any record of another command |
| Tests | New `tests/test_phase2f_probe_manifest_and_routing.py` (44, including a loopback end-to-end recorder→route test); `tests/test_phase2f_runbook_safety_gates.py` updated (41) |

**Embedded file checksums (rev 8):**
- `vehicle_probe.py` `452fd5f1…bdcd3`;
- `cleanup_gate.sh` `309e7125…d1f8`;
- `helpers.sh` `8a9ba4a8…638cf1`, unchanged.

**New live finding (not fixed; design decision):** in 15 s of listening, the extra_out streams carried no `EXTENDED_SYS_STATE` while the vehicles were disarmed on the ground. Every other required message was fresh. The probe's `landed_and_disarmed` verdict is therefore UNKNOWN, and **the §7 pass condition and both §13 gates can never PERMIT** as designed. Options are in the resolution report. **Appendix A remains BLOCKED on this.**

---

## Revision 7 (2026-11-19): RV6-1, RV6-2, RV6-3 closed; J5-U (simulator only)

**Scope:**
- Changed: `RUNBOOK_2F_1C_LIVE_2UAV.md` (embedded `helpers.sh` and `cleanup_gate.sh`, §4.0, §5, §11 J2/J5/J5-U/J6, §16, Appendix A, header), this file and `PAUSE_CHECKPOINT.md`.
- Added: `tests/test_phase2f_runbook_safety_gates.py` (35 regression tests that extract the code from the runbook); `reports/PHASE_2F_FINAL_SAFETY_FIXES.md`.
- Backup: `evidence/backup_before_2F_1c_runbook_rev7/`.
- **No flight code, mission logic, configuration, parameter or overlay changed.** No simulator, Docker, worker, Azure or flight activity. Appendix A not run.

| Finding | Fix |
|---|---|
| RV6-1 | J2 freezes each snapshot into `70_snapshot_<E>/` with `RUN_ID` and `SHA256SUMS`. On the main VM, `copyback_receipt` writes a receipt (run, snapshot, manifest sha, `RESULT=VERIFIED`) only if the copied snapshot passes `sha256sum -c`. On the worker, `copyback_verified_latest` accepts only a receipt for the **latest** snapshot of **this** run. J5 and J5-U use it; the free-text `copy-back verified` line is no longer evidence |
| RV6-2 | The Appendix A send block records every attempt as `MANUAL_CMD` (ATTEMPT first, then exactly one outcome: SENT, NO_SEND or SEND_FAILED), identical in `manual_commands.log` and `operator_log.txt`. Without `APPENDIX_A_AUTHORIZATION.txt` the class is `UNAUTHORIZED` and nothing is sent. `cleanup_gate.sh` (both paths) refuses on: unrecorded manual mentions, malformed records, other run ids, other classes, an unpaired attempt or outcome, a missing authorization, a started mission, or any record on the NORMAL path |
| RV6-3 | `leftover_mission_check`: a whole-`/proc` scan; identity from the argv (a python interpreter plus an argument ending in `run_swarm_mission.py`). Stopped or hung processes count; zombie python, unreadable cmdline or `hidepid` are UNKNOWN and refuse; old `mission.pid` files are informational (PID reuse). Called in §4.0 and again immediately before `uavsim up` in §5, which now runs inside an `if`. Never signals anything |
| J5-U | New §11 J5-U gate and teardown. Simulator only; per-run authorization naming `simulator-only` and `mission unresponsive`; verified SIGINT at least 120 s old; no recovery start **or** liveness STALE; a J2 snapshot at least 120 s after the SIGINT with a verified receipt; recorder stopped. The mission is left untouched; the run stays FAIL; physical UAVs stay BLOCKED (D-B1) |

**Defect found while testing (fixed):** a substring match on the joined cmdline flagged any shell whose text mentioned the script, including the check's own `bash -c`. Identity now uses the argv; a regression test covers it.

**Embedded file checksums:**
- `helpers.sh` `8a9ba4a8…638cf1` (revision 6: `6d901359…`);
- `cleanup_gate.sh` `648987b0…13ee` (revisions 4–6: `5c772201…`);
- `vehicle_probe.py` `893764dd…aae92`, unchanged.

**Still open:** everything in runbook §16 and §18 that is UNVERIFIED live. Appendix A needs separate authorization. D-B1 stays unsolved for hardware.

---

## Revision 6 (2026-11-18): readiness-review findings R1–R4 and decisions E-D1 to E-D5 (documentation only)

**Authorization:** the user approved the recommended Phase 2F decisions of the independent readiness review (`reports/PHASE_2F_INDEPENDENT_FLIGHT_READINESS_REVIEW.md`) and authorized documentation-only preparation of revision 6.

**Scope:**
- Changed: `RUNBOOK_2F_1C_LIVE_2UAV.md`, this file and `PAUSE_CHECKPOINT.md`.
- Added:
  - `evidence/backup_before_2F_1c_runbook_rev6/` (revision 5 runbook, notes and checkpoint, `git_status_short.txt`, `SHA256SUMS`; each copy checked with `cmp`);
  - `reports/PHASE_2F_RUNBOOK_REV6_VALIDATION.md`.
- No Python source, configuration, test, mission script, vehicle parameter, world or overlay file was modified.
- No UAVSim, Docker, Gazebo, ArduPilot, SSH, worker or Azure operation. Appendix A **not** executed. No commit or push.

**Readiness:** revision 6 is **not** a GO. It still needs:
- a re-review of revision 6;
- the separately authorized Appendix A disarmed validation, passed;
- separate authorization of 2F-1c.

### Decisions recorded (user, 2026-11-18)

| ID | Decision |
|---|---|
| E-D1 | Operator-only recovery for this simulator test, provided R3 is addressed. The overlay is not enabled; no watchdog is built |
| E-D2 | Stop fleet progression and recover the whole fleet after one UAV's safety event (unchanged behaviour) |
| E-D3 | No automatic restart of recovery (unchanged behaviour) |
| E-D4 | A dedicated operator liveness-monitoring pane |
| E-D5 | Keep 120 s; collect measurement evidence during future tests |
| D-B3 | Document the overlapping emergency and scheduled landing limitation |
| Manual LAND | Prohibited for this test |

### Changes, by runbook section

| Section | Change | Finding |
|---|---|---|
| Header | Revision 6 status (not GO), summary, backup list, overlay note with E-D1 decided | All |
| Operator responsibilities | 1: the §4.0 rule and the §11 J5 teardown path. 4: SIGINT only through `mission_sigint`. 7: manual LAND prohibited by decision. 9 and 10: §11 J. 11: liveness pane. 12 (new): Spot eviction | R1–R3, E-D4 |
| §0 | Revision 5 review done; R1–R4 addressed; **re-review of revision 6 required**; §19 answered | — |
| §1 | `env.sh` sources a new embedded `helpers.sh` (`mission_pid_verified`, `mission_sigint`); its sha is recorded and compared on the worker; layout lists the new files | R2 |
| §2 | `04_start_gpu_container.sh` (repository copy, sha `138510c2…a585`) staged as a sha-checked asset; the worker's own copy only recorded | R1 |
| §4 | **New §4.0 read-only pre-start check.** The container script runs only inside `if prestart_check && sha256sum -c …` | R1 |
| §9 | The launcher writes its own PID and `exec`s Python (the PID is the mission by construction); refuses if `mission.pid` already exists; a verification line replaces `pgrep | tee mission.pid`; the "SIGINT to each listed PID" rule is **removed**; the liveness pane is pointed to | R2, E-D4 |
| §10 | The T0+12:30 SIGINT row uses `mission_sigint`; every BLOCKED classification continues with §11 J | R2, R3 |
| §11 | Manual LAND heading and result now cover revision 6. B uses `mission_sigint`. D, E and H point to J; H names J5 as the only exit 4 teardown. I: D-B3 documented as an accepted limitation. **New J: simulator-only blocked-run procedure** (J1 hold, J2 evidence, J3 escalation, J4 Spot eviction, J5 explicit authorization and gated teardown, J6 restrictions) | R3, D-B3 |
| §12 | **New "Dedicated liveness pane"** (checker every 5 s, detection only); E-D5 measurement evidence and its limit | E-D4, E-D5 |
| §13 | An unresolvable refusal goes to §11 J; gates unchanged | R3 |
| §15 | "Recorded separately" adds §11 J use and the E-D5 evidence | R3, E-D5 |
| §16 | Rows updated for the decisions. New rows: alive-but-unresponsive mission (no teardown path), §4.0 refusal, unverifiable PID, Appendix A injection | All |
| §19 | Now **DECISIONS**: each decision with the user's answer and its runbook effect | — |
| Appendix A | Stays separate and explicitly authorized. **Step 4 rewritten** as a capture-verify-send block (exact window, one pane, pane id, fresh capture with the expected master and sysid, both vehicles disarmed by a fresh HEARTBEAT, then send to that pane id). Step 5 REFUSE test moved to a separate `gate_test` directory | R4 |
| Appendix B | The 120 s row records E-D5 | E-D5 |

**Embedded tools:**
- Unchanged: `vehicle_probe.py` `893764dd…aae92` and `cleanup_gate.sh` `5c772201…c604b`.
- New: `helpers.sh` `6d901359…41fe963e`.

### Findings made while writing revision 6 (VERIFIED by code or local test)

| # | Finding | Handling |
|---|---|---|
| R6-1 | `run_swarm_mission.py` lines 223–231 start a child `tools/gazebo_camera_director.py` with `--log-dir <run dir>` when `--record-video` is set (default off; not used here). A bare `pgrep -f -- "--log-dir …"` would then match two processes | `mission_pid_verified` requires the cmdline to name `scripts/run_swarm_mission.py` and `pgrep` to find exactly one PID |
| R6-2 | The liveness record contains the mission's `pid` (`swarm_orchestrator.py` `_liveness_record`) | Used as the fourth independent PID source |
| R6-3 | `RecoveryWatch.as_dict()` does not record the largest gap between progress stamps | E-D5 evidence is limited to status, steps and durations. The maximum gap is UNKNOWN |
| R6-4 | `check_mission_liveness.py` prints a plain-text `ALERT:` line after its JSON on STALE, so `45_liveness.jsonl` is not strict JSON Lines | Documented in §12 |
| R6-5 | `oplog` before T0 prints an arithmetic error from `el()` (T0 not yet written) | §4.0 writes to `operator_log.txt` with `echo`. The existing `oplog` is unchanged |
| R6-6 | A heredoc inside an indented list item would not terminate when pasted | The Appendix A block is placed at the left margin |

### Still BLOCKED, UNKNOWN or open after revision 6

- **BLOCKED:**
  - mission crash protection (D-B1, unsolved by decision E-D1);
  - a mission alive but unresponsive with vehicles airborne (no teardown path);
  - D-B3 (accepted limitation);
  - manual LAND (prohibited);
  - exit 3 and exit 4 (§11 J only).
- **UNVERIFIED or UNKNOWN live:**
  - everything in §16 and §18;
  - the new helpers, the §4.0 check, the J5 gate and the Appendix A send block are VERIFIED (local, stubs and a fake process) only;
  - the tmux `=name` target syntax and the MAVProxy pane text;
  - the worker's eviction policy;
  - EXTENDED_SYS_STATE availability.
- **PLANNED:**
  - the re-review of revision 6;
  - Appendix A (separate authorization);
  - R5-2 and R5-3.

---

## Revision 5 (2026-11-16): steps 2F-1c-B, C, D and E (documentation only)

**Authorization:** the user's explicit approval of "Option 3: update the Phase 2F runbook to cover Steps B, C, D and E", for documentation changes only.

**Scope:**
- Changed: `RUNBOOK_2F_1C_LIVE_2UAV.md`, this file and `PAUSE_CHECKPOINT.md`.
- Added: `evidence/runbook_rev5_validation/` and `evidence/backup_before_2F_1c_runbook_rev5/`.
- No Python source, configuration, test, mission script, vehicle parameter, world or overlay file was modified.
- No SITL, simulator worker, Docker, SSH or Azure operation. No commit or push. Step F not started.

**Readiness:** revision 5 is **not** ready for live use. It needs an independent review, answers to the open decisions (runbook §19), and separate authorization.

**Backup:** `evidence/backup_before_2F_1c_runbook_rev5/` holds:
- the revision 4 runbook, sha `1069de52…f9`;
- these notes before revision 5, sha `9ee2c2be…48`;
- the checkpoint, sha `a998ca7b…62`;
- `git_status_short.txt`;
- `SHA256SUMS`.

Each copy was compared byte for byte with `cmp` at backup time.

**Validation:** `evidence/runbook_rev5_validation/01_verification.txt` (all read-only):
- step E, B, C and D checksums and backups (results in runbook §18.2);
- official parm and overlay sha;
- the embedded tools before and after the edits;
- a liveness checker `--help` under `python -I`;
- a `bash -n` syntax check of all 22 shell blocks in the runbook;
- confirmation that every new console pattern exists in the source.

**Embedded tool checksums: unchanged from revision 4.**
- `vehicle_probe.py` `893764dd…aae92`
- `cleanup_gate.sh` `5c772201…c604b`

### Changes, by runbook section

| Section | Change | Source |
|---|---|---|
| Header | Revision 5 status; §17–19 pointers; time budget no longer says "delayed up to 240 s during a climb"; suite count 1068; **overlay DISABLED** statement with sha | Steps B, E; verification |
| Operator responsibilities | New items 10 (exit 3 and 4 are non-success) and 11 (the liveness checker is read-only, run by hand). Manual LAND wording now covers revision 5 | C, E |
| §0 | Review of revision 5; §19 decisions answered; expected **1068 passed, 1 xfailed**; four more files in the main-VM sha list; `sha256sum -c` of `SHA256SUMS_after_2F_1c_E` | E |
| §3, §14 | The same four files added to the worker sha comparisons, in the same order as §0, so the `diff` stays valid | D, E |
| §9 | Console filter: eight more patterns. Behaviour table: climb monitored and interrupted (B, D); release wait monitored; recovery order by battery tier (C); emergency pause (D); supervisor (E); strict final confirmation and exit 4. New safety-event row for the climb. Command-gate paragraph. Timeline keys by step. Liveness record path `$RUN/run/mission_liveness.json` | B, C, D, E |
| §10 | S1–S6 evidence updated (`CLIMB INTERRUPTED`, `NOT SENT`, supervisor STALL, exit 4). State-check command adds the new patterns and the liveness checker. Decision table: `DEADLINE_PENDING_CLIMB` retired; the climb no longer defers the SIGINT row; new rows for supervisor STALL or FAULT, `NOT SENT`/`DELIVERY UNKNOWN`, and exit 4. The T0+16:30 backstop is kept | B, D, E |
| §11 | B: SIGINT acts within a tick during a climb. D: what an abrupt death leaves and what the liveness checker can and cannot do. E: the four unconfirmed forms. G: the battery order is no longer fixed. **New H** (exit 4) and **I** (emergency versus scheduled, D-B3). Manual LAND rationale corrected (see below) | B–E, A |
| §12 | New "Liveness check" subsection: command, exit-code table, limits; does not use the UDP ports | E |
| §13 | Note that the unchanged NORMAL gate refuses exit 4 by design | C |
| §15 | Exit 4, transition violations and supervisor not COMPLETED count as a fail. Newly mocked-only paths listed | C, E |
| §16 | Climb rows corrected. New rows: GPS hold, supervisor, D-B3, D-B1/E-D1, E-D4, exit 4 cleanup, D-P2, D-G3. Manual LAND row corrected | A–E |
| **§17 (new)** | Per step: behaviour, safety gates, recovery logic, limitations, test evidence | Step reports |
| **§18 (new)** | Evidence classification (mocked / source / recorded parameters / disarmed SITL none / armed SITL none / flight none); step E checksum and backup verification | Verification |
| **§19 (new)** | **OPEN DECISIONS** E-D1 to E-D5, plus carried items (D-B3, manual LAND options, exit 4 cleanup, thresholds) | E report §8 |
| Appendix B | Thresholds added: 0.5 s tick, 3 + 1 s abort grace, 20 % / 10 % / 30 s battery, 15 s retirement, 900 s emergency wait, 120 s stall, 1 s / 10 s liveness. Each was checked in the source | Code |

### Procedure changes that the independent review must examine

1. **Climb rows in the §10 decision table.** If there is no S1 and no S2 at T0+12:30 **while a climb is in progress**, the operator now sends one SIGINT. Revision 4 waited until T0+16:30. Basis: step B makes the climb interruptible (VERIFIED mock only).
2. **Exit 4** is classified as `blocked`, with no cleanup path. This is fail-closed: the gate script was not changed.
3. **Supervisor STALL or FAULT:** expect S6 within 120 s; otherwise BLOCKED.

### Discrepancies found while writing revision 5

| # | Finding | Handling |
|---|---|---|
| R5-1 | Revision 4's L1 reason ("short-hop and recovery paths emit no periodic vehicle position") has been **out of date since step 2F-1c-A**. Step A added `fleet_telemetry_log.py`, a 0.5 s per-vehicle CSV with ENU position, and `two_source_position_check` | Runbook §11 and §16 corrected. Manual LAND **stays BLOCKED** for step A's stated reasons: provisional 5 s threshold, streams unverified, gate not wired, shared EKF |
| R5-2 | The embedded `vehicle_probe.py gate` still prints `L1_mission_side: UNAVAILABLE…` (revision 4 wording) | The tool is **not changed**, to keep its verified checksum. The text is out of date; the verdict `land_permitted: false` is still correct. A wording change needs a tool revision and re-validation |
| R5-3 | §15.2 still treats per-phase HOLD/LEG/DWELL statistics as UNKNOWN, but step A logs phase events and per-phase statistics (mock) | **Not revised.** It is outside this B–E update and changes acceptance criteria. Noted in §16. PLANNED |
| R5-4 | Step D `SHA256SUMS_after_2F_1c_D` shows 2 FAILED lines (`swarm_orchestrator.py`, `fleet_safety.py`) | Expected: step E changed both later. Their step D shas equal the pre-step-E backups (chain intact) |
| R5-5 | `backup_before_2F_1c_B/SHA256SUMS` lists itself, so one self-check line always fails | All 10 content files OK. No action |

### Still BLOCKED, UNKNOWN or open after revision 5

- **BLOCKED:**
  - manual LAND;
  - mission crash with vehicles airborne (D-B1, E-D1);
  - pausing a descent already under way (D-B3);
  - exit 3;
  - exit 4 cleanup;
  - stop without recovery start;
  - no recovery by T0+16:30;
  - cleanup without a manifest.
- **Open decisions:** E-D1 to E-D5 (runbook §19).
- **UNKNOWN or UNVERIFIED live:**
  - every step B–E behaviour;
  - both tools;
  - the liveness record in a real run;
  - stream rates;
  - tlogs;
  - real ArduPilot reactions to a hold or LAND mid-climb;
  - battery reporting;
  - GPS degradation.
- **PLANNED:**
  - independent review of revision 5;
  - Appendix A (disarmed SITL) under its own authorization;
  - R5-2 and R5-3.

---

## Revision 4 (2026-11-12): safety hardening of the runbook (documentation only)

**Scope:**
- Runbook, revision notes and checkpoint only.
- Production source code, configuration, world, physics and parameters are unchanged (verified by checksum).
- No simulator, worker, SSH or Azure operation, no container action, no flight, no commit or push.
- The two runbook tools are embedded in the runbook and live outside the source tree.

**Readiness:** revision 4 is **not** marked ready for live use. It needs an independent review first, and then separate authorization.

**Backups:** `evidence/backup_before_2F_1c_runbook_rev4/`. Its SHA256SUMS cover the revision 3 runbook, the revision notes, the checkpoint, `GIT_STATE.txt` (branch `run-env`, HEAD `5378402e…`, 161 status lines, status sha `3ceed0ab…`) and `PRODUCTION_SHA256_BEFORE.txt`. The revision 1 and 2 backup directories are untouched and still verify.

**Validation:** `evidence/runbook_rev4_validation/VALIDATION_REPORT.md`, with the exact commands and outputs.

**Embedded tool checksums** (the runbook's §2 compares against these):
- `vehicle_probe.py`: `893764dd4d4e22c30eaa14adc632f304f1e7026133afe769a2b38af27c3aae92`
- `cleanup_gate.sh`: `5c772201b3836896306debfd9551dce5b1a21d69e3ed60b8b8fefd6c2cdc604b`

### Discrepancies found between earlier documents and the code (all VERIFIED by reading code or local experiment)

| # | Earlier claim | Actual | Consequence in revision 4 |
|---|---|---|---|
| D1 | Revision 2 and 3 L1: "the mission log's latest position for that vehicle agrees within 2 m" | The short-hop and recovery paths emit **no periodic vehicle position**. `write_periodic_telemetry_snapshot` is called only in the search-mission loop (`swarm_orchestrator.py`), and guarded-return lines are event-only (`guarded_rts.py` `_event`) | L1's mission-side source does not exist, so **manual LAND is BLOCKED** in every case. The gate always reports `land_permitted: false`. Lifting this is a user decision among options (a), (b) and (c) in §11 |
| D2 | Revisions 2 and 3: the clock probe "holds" ports 14750 and 14751, so another probe would be refused | pymavlink 2.4.49 `udpin` sets `SO_REUSEADDR`. On Linux a second such listener **binds silently** and receives 20 of 20 datagrams while the first receives 0 (local experiment, `outputs/01_udp_reuse_experiment.txt`) | The new probe binds **without** `SO_REUSEADDR`. A competitor is refused in either order (VERIFIED local) |
| D3 | Revision 3 §12: altitude-hold error "from the mission's per-vehicle telemetry in `$RUN/run/`" | The hop path records no such series. HOLD, LEG and DWELL transitions are not logged | A recorder (`vehicle_probe.py record`) supplies the series. The P95 uses the combined window between the logged markers; the per-phase split is UNKNOWN |
| D4 | Revision 3 probe: `st.get("landed_state", 1) == 1` | Missing EXTENDED_SYS_STATE counted as ON_GROUND | Replaced: Finding A |
| D5 | Revision 3 §13: `grep -q "exit=0" … \|\| echo "STOP …"`, then the cleanup commands ran anyway | Not fail-closed | Replaced: Finding B |

### The seven findings

| # | Finding | What changed | Why / risk addressed | Validation | Result |
|---|---|---|---|---|---|
| A | Landed-state false positive | New `vehicle_probe.py state`. `landed_and_disarmed` is TRUE only when HEARTBEAT shows explicitly disarmed, EXTENDED_SYS_STATE shows ON_GROUND (UNDEFINED counts as UNKNOWN) and relative altitude is below 0.5 m, **all fresh** (≤ 5 s). A missing or stale value of any of them gives UNKNOWN; any explicit contradiction gives FALSE. Raw fields and receive times (UTC and age) are kept per message type. Exit 0 only if both vehicles are TRUE. §7 now requires TRUE before the mission, because otherwise cleanup could never be permitted | Missing telemetry read as "landed" could permit `uavsim down` with a vehicle in the air | `synthetic_probe_tests.py`: missing EXTENDED_SYS_STATE, HEARTBEAT or altitude; UNDEFINED; armed; stale (6.2 s); foreign sysid; raw kept. All as required | VERIFIED (local); UNVERIFIED live |
| B | Cleanup must fail closed | New `cleanup_gate.sh` (read-only) with two documented paths, **NORMAL COMPLETION** and **NEVER-ARMED**. The conditions are listed in the §13 table. §13 cleanup commands exist only inside `if bash $A/cleanup_gate.sh <path>; then … else <refuse>; fi`. NEVER-ARMED needs **positive** evidence: no `Speed limit configured` and no `takeoff refused` line (every `takeoff()` logs one of them before arming; VERIFIED code), plus a recognised pre-takeoff stop line, or a mission that never started. A non-empty `$RUN/BLOCKED` always refuses | The revision 3 guard printed STOP and carried on, so `uavsim down` could run with recovery uncertain | `cleanup_gate_tests.sh`: 26/26 (15 normal-path cases, 9 never-armed, 2 misuse; 3 permitted, 23 refused). `s13_test.sh`: the **exact §13 blocks** with stub `docker`. A refusal never invokes docker or writes `13_cleanup_done.txt`; a permitted case runs the cleanup (5/5) | VERIFIED (local); UNVERIFIED live |
| C | Probe ownership and UDP conflicts | One owner at a time: the §7 probe, then the recorder from mission start, then `state` or `gate`. Exclusive binds. A **recorder stop procedure** confirms exit by `kill -0`, by the end marker (`… reason SIGTERM`) and by `ss` showing both ports free. Any failure means `blocked`, never SIGKILL. The gate refuses while the recorder PID is alive. `cross_vehicle_clocks.py` (pymavlink, `SO_REUSEADDR`, writes only at exit) is retired for 2F-1c; its RTF method is reproduced in `analyze` from the recorder CSV | Silent datagram theft (D2) and "assumed exited after its duration" | Port tests: an owned port gives `BLOCKED_PORT_IN_USE` exit 2; while the probe owns a port a pymavlink bind is refused; recorder SIGTERM gives exit 0 with the end marker and flushed rows. The UDP experiment | VERIFIED (local); UNVERIFIED live |
| D | Battery telemetry | `SYS_STATUS.battery_remaining`: 0–100 and at most 30 s old (`battery_stale_wall_s`) is VALID; −1, out of range, missing or stale is UNKNOWN. §11 G: UNKNOWN is never read as critical or as fine; a VALID reading of 10% or less in the queue means `blocked` and escalate. §7 records the battery status | A −1 reading treated as a genuine 0% or "critical" | Synthetic: −1, 7, 120 and missing behave as required | VERIFIED (local); UNVERIFIED live |
| E | Position and telemetry freshness | L1 and L2 are defined with ages. Positions at most 5 s old (`LINK_FRESH_WALL_S` = `RtsPolicy.telemetry_stale_s`) with GPS fix ≥ 3 (`gps_min_fix`). Both vehicles are observed in one process, so their ages are taken at the same instant and the skew is reported. Effective separation = distance − (speed × age per vehicle) must be ≥ 4.2 m (`required_horizontal_separation_m`), which also covers the descent column. The mission-side half of L1 is unavailable (D1), so manual LAND is BLOCKED. Appendix B lists every value's provenance; the use of 5 s for **manual** decisions is flagged **needs approval** | Stale or time-skewed positions in a separation decision | Gate synthetic tests: 12 m PASS/PASS but `land_permitted` false; 3.5 m FAIL; fix 1 FAIL; over the forest FAIL; untrusted flag FAIL; other vehicle unknown FAIL; 8 m with 4 m/s and a ~3 s old target position gives drift 13 m, FAIL | VERIFIED (local); thresholds from code (VERIFIED); adequacy **needs approval**; manual LAND **BLOCKED** |
| F | Deadline and recovery transition | §10 rewritten around seven states S1–S7, each with its own log evidence, VERIFIED to exist in the source (26 fragments checked). A `STOP REQUESTED` line is explicitly **not** evidence of recovery: S3 needs `Executing graceful swarm shutdown…` **plus** the first per-vehicle recovery command. A decision table covers T0+12:00, 12:30 and 16:30, plus "after S3" and "crash". BLOCKED cases: stop without S3; no S3 by 16:30; recovery silent beyond 900 s; crash. One SIGINT at most; never SIGKILL | A stop line read as recovery; unclear operator action at the checkpoints | Fragment check `outputs/06_log_fragments.txt`; table review against the 2F-1c0 report §2 | VERIFIED (code) for the log lines; procedure PLANNED |
| G | Manual LAND command delivery | Kept **UNVERIFIED**. L1–L4 are preserved (L1 now BLOCKED, D1). **Appendix A** defines the separate disarmed SITL validation: port ownership, stream availability (EXTENDED_SYS_STATE, SYS_STATUS), pads, `send-keys` mode change on the right sysid only, the gate, tlogs. It needs its own authorization | Claiming an unexercised command path | Review only (nothing executed) | UNVERIFIED; Appendix A PLANNED |

### Acceptance criteria (§15)

- §15.1, nominal 2-UAV pass: exit code 0, `SHORT_HOP_COMPLETE`, confirmed recovery, and the NORMAL cleanup gate permitted.
- §15.2, evidence for expansion, separate from a pass:
  - per-vehicle P95 \|alt − layer\| ≤ 1.0 m over the combined HOLD+LEG+DWELL window (`altitude_hold_error_m`; if exceeded, the 5 m spacing is not approved for expansion);
  - airborne RTF ≥ 0.20;
  - RTF agreement < 1%;
  - command isolation including inspected tlogs.
- **UNKNOWN fails.** A 2F-1c pass does not by itself permit 4 UAVs.
- Validation: the synthetic `analyze` tests check RTF of about 0.6, agreement, a P95 of 0.4 m being WITHIN, half the samples 1.6 m off being EXCEEDS, and a missing marker giving UNKNOWN.

### Other changes

- §1: new `blocked()` helper, `T0_tz`.
- §0: requires the independent review and Appendix A.
- §2: stages only the scenario, the parm, the keeper and the two tools.
- §9: recorder start.
- §16: new rows (EXTENDED_SYS_STATE availability UNKNOWN, tlog UNKNOWN, per-phase P95 UNKNOWN, cleanup without a manifest BLOCKED, thresholds needing approval).
- Appendix B: threshold provenance.

### Revision 3 versus revision 4

| Topic | Revision 3 | Revision 4 |
|---|---|---|
| Landed check | `landed_state` defaulted to ON_GROUND; no freshness | Tri-state, fresh-only, raw values and timestamps kept |
| Cleanup | Guard printed STOP; commands still ran | Two gated paths; commands only inside `if gate` |
| Port use | Clock probe plus extra_out probe; assumed exclusive (false) | Exclusive binds, one owner, verified handover |
| Battery | Raw `battery_remaining`; −1 not handled | VALID or UNKNOWN; −1 is UNKNOWN; never treated as critical |
| L1/L2 | Two-source L1 (unsatisfiable, unnoticed); no ages | Ages, skew and drift defined; L1 mission side unavailable, so LAND BLOCKED |
| Deadline | "STOP REQUESTED or shutdown line" treated as enough | Seven states; S3 needs an actual recovery command; timed decision table |
| Manual LAND | Allowed with L1–L4 | BLOCKED (D1); delivery UNVERIFIED; Appendix A |
| Acceptance | One list; altitude source unspecified | Nominal pass vs expansion evidence; P95, RTF ≥ 0.20, < 1%, tlog; UNKNOWN fails |
| Clock evidence | `cross_vehicle_clocks.py` (300 s window, report only at exit) | Recorder CSV plus `analyze` |

### Still BLOCKED, UNKNOWN or needing approval after revision 4

- **BLOCKED:**
  - manual LAND (D1);
  - mid-climb cancellation;
  - stop without recovery start;
  - no recovery by T0+16:30;
  - silent recovery beyond 900 s;
  - mission crash with vehicles possibly airborne;
  - exit code 3;
  - link-lost vehicle at recovery;
  - a queued vehicle with low battery;
  - cleanup without a manifest;
  - SIGKILL, crash or eviction.
- **UNKNOWN:**
  - EXTENDED_SYS_STATE and SYS_STATUS availability on extra_out;
  - real stream rates;
  - tlog location and content;
  - per-phase altitude statistics.
- **Needs approval:**
  - the 5 s freshness value for manual decisions;
  - options (a), (b) or (c) for L1;
  - Appendix A authorization.
- **UNVERIFIED live:** every 2F-1c0 behaviour and both tools.

---

## Revision 3 (2026-11-11): documentation only

> **Historical record. Superseded by revision 4 wherever they differ.** In particular, manual LAND is now BLOCKED (D1), cleanup is gated (finding B), and `extra_out_probe.py` and `cross_vehicle_clocks.py` are retired for 2F-1c.

**Source of truth:** `STEP_2F_1C0_SAFETY_REPORT.md`.

What was not done:
- no source code changed;
- no simulator run, no flights, no Azure, SSH or container operations;
- nothing committed or pushed.

**Rollback:** copy the three files back from `evidence/backup_before_2F_1c_runbook_rev3/` (SHA256SUMS: runbook `2422463a…`, notes `fc2f774a…`, checkpoint `aadfecd7…`).

| # | Request | Change in `RUNBOOK_2F_1C_LIVE_2UAV.md` |
|---|---|---|
| 1 | `--deadline-epoch` = T0 + 720 | §5 records T0 before `uavsim up` and writes `T0_deadline.txt`. The §9 mission command passes `--deadline-epoch $(( $(cat $RUN/T0) + 720 ))`. §3 checks that the worker CLI has the option. §10 is rewritten around the automatic deadline: the expected log line, operator checks (a)–(d) at T0+12:00–12:30, one SIGINT if nothing has happened, and BLOCKED if the mission is still unresponsive at T0+16:30 |
| 2 | Ctrl-C as the supported whole-run stop | §11 B: one `kill -INT <python pid>`, equivalent to Ctrl-C. §9 starts the mission in a subshell that records the exit code, records the **Python** PID separately, and checks it (one PID, python, `--deadline-epoch` in its arguments, CPU 0–1). Repeats are ignored, and there is no escalation to SIGKILL. Labelled VERIFIED (code/mock) and UNVERIFIED live. Revision 2's "SIGINT BLOCKED" is replaced |
| 3 | Exit code 3 = `RECOVERY_UNCONFIRMED` | §11 E (new): no stopping of Gazebo, Docker or the worker, and no §13. Each still-airborne vehicle is handled by its recovery reason, with L1–L4. §12 makes `exit=0`, `Recovery confirmed` and the probe check all mandatory before cleanup. §13 refuses to clean up without `exit=0`. Operator responsibility 5 |
| 4 | Up to 240 s delay during a climb | Stated in the header, in the §9 phase table (launch row), in §10, in §11 B and in §16 |
| 5 | The supervisor does not monitor the climb | §9 phase table (launch row) and §16. The only protection during the climb is the climb timeout plus per-vehicle land-and-isolate |
| 6 | Low-battery queue limit; link-loss intervention | §11 G (new): fixed queue order and no reordering. Critical battery with a position gets no automatic action while waiting. Manual LAND only at 10% or less with L1–L4; otherwise BLOCKED. The probe now also reports `battery_pct`. §11 F (new): a link-lost vehicle at recovery probably ends `TELEMETRY_LOST`, giving exit code 3. Manual LAND is BLOCKED without a two-source position. If MAVProxy has also lost the vehicle: BLOCKED. L1 now says explicitly that the probe alone is not enough |
| 7 | Preserved | 2 UAVs; sysids 1 and 2; layers 20 m and 25 m; the short-hop mission unchanged; the official world, physics and parm; seed 1308; the non-destructive sync; the asset sha checks; CPU affinity verification |
| 8 | Cameras and overlay | Cameras off; the companion-loss overlay OFF (header, §11 principles, §16) |
| 9 | No unverified live claims | Labels table: every 2F-1c0 behaviour is "VERIFIED (code/mock), UNVERIFIED live". §15 states that a successful run validates only the nominal path, once. Exit code 3, `RECOVERY_UNCONFIRMED` or any manual landing count as a fail |
| 10 | Operator responsibilities and BLOCKED conditions | New "Operator responsibilities" section (9 duties, including `operator_log.txt` via `oplog`). §16 rewritten as the full BLOCKED and UNVERIFIED table |

**Other corrections made while aligning with 2F-1c0:**
- §0 now expects **764 passed, 1 xfailed** (was 740).
- `scripts/run_swarm_mission.py` was added to the sha lists in §0, §3 and §14: it changed in 2F-1c0.
- §9 no longer says "`_failsafe_tick` does not run during the hop". The hop safety loop now monitors HOLD, LEG and DWELL. The text lists which event stops only that vehicle and which stops the fleet.
- The summary JSON is located through the console line `Summary JSON Log:`. Revision 2 assumed `run/summary.json`, a path that was never verified.
- A `--help` check showed the option name appears on 2 lines, so the §3 check expects "1 or more".
- The revision 3 probe (it now reads `SYS_STATUS`) was extracted from the runbook and compiles. It is still UNVERIFIED live.

---

## Revision 2 (2026-11-10): changes

> **Historical record. Superseded by revision 4 wherever they differ.** In particular, manual LAND is now BLOCKED (D1), cleanup is gated (finding B), and `extra_out_probe.py` and `cross_vehicle_clocks.py` are retired for 2F-1c.

**Date:** 2026-11-10. **Scope:** documentation only.

What was not done:
- no source code changed;
- no simulator run, no SSH or Azure operations, no container restart;
- nothing committed or pushed.

**Files:**

| File | Change |
|---|---|
| `RUNBOOK_2F_1C_LIVE_2UAV.md` | Revised |
| `PAUSE_CHECKPOINT.md` | Updated |
| `evidence/backup_before_2F_1c_runbook_rev/` | Revision 1 backups, with SHA256SUMS: runbook `ce24659e…`, checkpoint `d84f125c…` |

**Rollback:** copy both `.md` files back from the backup directory, and delete this file.

### Requested corrections

| # | Request | What changed in the runbook |
|---|---|---|
| 1 | Regression precondition | Changed from 728 to **740 passed, 1 xfailed**. §0 now requires a fresh full-suite run at the current HEAD and working tree, recording `git rev-parse HEAD`, the working-tree status hash, the pytest output and the main-VM file shas in `$LOCAL_EV`. Any other count means STOP |
| 2 | `$RUN` | §1 defines `RUN_ID` (UTC stamp) on the main VM and creates `$LOCAL_EV` and the worker directories `$RUN/{run,probes,consoles}`. All variables (`RUN`, `A`, `PRJ`, `PY`, `C`, `SC`, `PARM`, `el()`) go into `env.sh`, which is copied to the worker; every worker block starts by sourcing it. `CURRENT_RUN_ID` lets the copy-back step find the same directory. Every later command writes to `$RUN/…` or `$LOCAL_EV/…`. Revision 1 used `$RUN` without defining it, plus `/tmp/sync_dryrun.txt` and a bare `manifest.json` |
| 3 | Camera bridges | Revision 1's §6 (camera bridge start-up) is removed. The bridge logs in the evidence list and the preflight camera-topic check are marked not applicable (`camera_pipeline_enabled: false`). Cameras are reserved for 2F-1d. The clock probe's frame stamps are noted as not applicable |
| 4 | CPU affinity | §6 now states that the keeper runs on the **worker host**: it needs `docker inspect` and the container cgroup. The keeper pins the thread with TID equal to the `gz sim` PID to CPU 2 and all other container threads to 3–7. The keeper is started with `nohup` and its PID recorded, and §6 requires exactly one `gz sim` process. **Verification** reads the simulator's own threads: `taskset -cp <gz pid>` must show `2`, the main thread's `psr` must be 2, the other gz threads and arducopter must show `3-7`, and the keeper log must name the same TID. Revision 1's `taskset -c 0,1 docker exec … uavsim up` is removed, because it pinned only the Docker client. The mission's own CPU 0–1 pin is now verified by PID |
| 5 | 15-minute budget | §10 defines T0 as the moment before `uavsim up`. **12 min:** check whether recovery has started; never stop the simulator while airborne; recovery may run past 15 min, recorded as `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY`; §12 requires a landed-and-disarmed check of both vehicles before any cleanup. The estimated timeline is labelled PLANNED. Stopping progression at 12 min is **BLOCKED** if recovery has not yet started (see the code findings below) |
| 6 | Emergency recovery | The blind "put each vehicle in `LAND` after 2 min" step is removed. §11 allows a manual `mode LAND` only when four conditions hold, L1–L4. **L1:** position confirmed in the open-ground zone by two sources. **L2:** the other vehicle is at least 4.2 m away and not in this vehicle's column. **L3:** the mission is not already landing this vehicle. **L4:** the command goes through that vehicle's own console, after the master port and sysid are checked. When both must land, they go one at a time, lowest layer first, as the existing `LandingScheduler` order does. If the conditions cannot be met, the step is **BLOCKED**: the vehicle stays in its hold or in guarded recovery, and nothing new is invented. The interaction with the existing code is documented: `_guidance_allowed`, `OPERATOR_OVERRIDE` (tested in `test_phase2c_guarded_rts.py`), and the zone lock in `LandingScheduler` |
| 7 | Explicit paths | §2 names absolute main-VM sources: scenario `phase_2E/evidence/live/scenarios/official_2uav.yaml`, parm `phase_2D/evidence/gazebo-iris-gimbal.official.parm`, keeper, clock tool. It checks existence and non-zero size, verifies SHA-256 against full hashes, and confirms that only the fleet count differs from `official_1uav.yaml`. It stages everything to `~/gpu_worker/bench/2f1c/assets/` without `--delete`, and re-checks the shas on the worker. §5 checks the files exist before `docker cp` and verifies both shas inside the container before `uavsim up`. It warns not to use `~/meity_grand_challenge/uavsim/config/gazebo-iris-gimbal.parm`, the edited workspace copy (sha `2ce0d349…`) |
| 8 | Preserved | 2 UAVs; sysids 1 and 2; layers 20 m and 25 m; official world, physics and parm; seed 1308; companion-loss overlay OFF; non-destructive sync (dry run, plus a count of `*deleting` lines that must be 0); the short-hop mission unchanged; the 15-minute target, subject to safe recovery |
| 9 | Reconciled with code | See below |

### Code findings that changed the runbook (VERIFIED by reading the code; no code changed)

1. **`--duration` and `--wall-clock-timeout` do not bound the short hop.** `run()` returns from the short-hop branch before either is applied (`swarm_orchestrator.py`, `run()`). The real wall bounds come from the profile's own timeouts. Together they can exceed 40 min: climb 240 s, hold 300 s, leg 240 s, dwell 300 s, and 2 × 900 s of recovery.
2. **The mission failsafe loop does not run during the short hop.** `_failsafe_tick` is called only from the search-mission loop. Revision 1 listed "per-vehicle failsafe" as an abort trigger during the hop; that is now corrected. During recovery, `_monitor_during_return` only records geofence events.
3. **SIGINT recovery is unverified.** On `KeyboardInterrupt`, `asyncio.run` cancels the mission and closes its loop, which includes the per-vehicle telemetry tasks. `run_swarm_mission.py` then runs `shutdown()` in a new loop. No test covers this, so revision 1's "SIGINT runs the staggered recovery" is withdrawn and marked BLOCKED.
4. **Blocked pad during recovery.** Revision 1 said "emergency landing on open ground". In the code, `land_if_open_ground` lands only when the position is confirmed open ground; otherwise it commands nothing and logs `OPERATOR ACTION REQUIRED`. Wording corrected.
5. **Probe port conflict.** Revision 1 ran `clock_timeline.py` and `cross_vehicle_clocks.py` on the same UDP ports (14750 and 14751), and both bind them. Now only `cross_vehicle_clocks.py` runs, for a fixed 300 s window, because it writes its report only at the end. Identity, emergency and landed checks run only when those ports are free.
6. **Mission command location.** It moved from §8 to §9. The mission now starts under `nohup` with a PID file, so the 12-minute and landed checks can tell whether it is still running.

### New runbook-only helper (UNVERIFIED)

`extra_out_probe.py` is written into the runbook (§2) as a heredoc and stays outside the source tree. It is passive and read-only, and sends nothing. For one extra_out port it reports:
- the source sysid and component of every heartbeat;
- armed state, mode, landed state and relative altitude;
- the position in world ENU, from the manifest origin with WGS84 metres-per-degree;
- whether that position is in the open-ground zone, using the same formula as `guarded_rts.safe_zone_from_manifest`.

It compiles (`py_compile`), but has never been run against a live vehicle. §7 checks it against both pads before takeoff; if that fails, manual LAND is BLOCKED for the run.

### Still BLOCKED, as limits of 2F-1c (fixing any of these needs a source change or test, and approval)

- a short-hop wall-clock stop at T0+12 min;
- SIGINT or SIGTERM recovery during the short hop;
- restarting the mission while vehicles are airborne;
- manual repositioning when L1–L4 fail.

The tlog location inside the container is UNVERIFIED, as is the live use of tmux `send-keys` to a vehicle's console.
