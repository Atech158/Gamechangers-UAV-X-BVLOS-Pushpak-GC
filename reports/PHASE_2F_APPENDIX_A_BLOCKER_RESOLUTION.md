# Phase 2F: Appendix A Blocker Resolution (Runbook Revision 8)

| | |
|---|---|
| Date | 2026-11-19 |
| Scope | (1) Close blocked run `2F1c_20261119T160152Z` with the documented simulator-only J5 teardown. (2) Fix the manifest parsing. (3) Replace the Appendix A `mode LAND` routing test with a non-mutating one |
| Labels | VERIFIED (live / local), REPORTED, PLANNED, BLOCKED, UNKNOWN |

## 1. Run teardown: COMPLETE (run outcome FAIL/BLOCKED)

| Check | Result |
|---|---|
| Identity | `RUN_ID` = run directory `2F1c_20261119T160152Z`, the only run directory. Container `meity_uav_challenge` `b9c5fee51ec8`, started 16:02:35Z, the same instance as the run. 6 simulator processes. No mission controller (`MISSION_PROCESS_CHECK_OK`). No recorder |
| Evidence before teardown | Frozen snapshots `1795104336` (24 files) and `1795104415` (29) intact on the worker (`sha256sum -c`); latest receipt verified |
| **Fresh independent telemetry** (passive revision 8 probe, 15 s, listen only) | Both vehicles: HEARTBEAT 0.85 s old, **disarmed TRUE**, STABILIZE, relative altitude 0.0 m, ENU (−356.4, −14.94) and (−356.4, −8.96) (within 0.4 m of their pads), GPS fix 6, battery VALID 100 %. No foreign sysids. **`EXTENDED_SYS_STATE` not received**, so on-ground is UNKNOWN and the verdict is UNKNOWN (`71_rev8_state.json`). Disarmed state was established from HEARTBEAT `base_mode`, not from the absence of a console message |
| Authorization | Recorded **verbatim** from the user's message in `SHUTDOWN_AUTHORIZATION.txt`. It names the `RUN_ID` and "simulator-only", which is what J5 requires. No phrase was composed for the user |
| J5 gate | A new J2 snapshot (`1795105081`), copy-back and receipt, then `TEARDOWN_PERMITTED 16:18:13Z` (authorization, receipt for the latest snapshot, no mission process, recorder stopped, no prior cleanup) |
| Teardown | `uavsim down` **rc 0**; remaining simulator processes **0**; affinity keeper ended; telemetry ports free; `13_authorized_teardown_done.txt` states the run outcome remains **FAIL/BLOCKED**. Container left idle. **Worker not deallocated** (not authorized) |
| Observation | The official `uavsim down` printed `mavproxy.py: stopped (3, needed SIGKILL)`. That escalation is internal to the official tool, after both vehicles were confirmed disarmed. The operator sent no signal. The runbook's no-SIGKILL rule covers operator actions; this tool behaviour should be noted in the next review |
| Evidence after teardown | Snapshot `1795105118`, copied back with its receipt verified. Evidence directory: `phase_reports/phase_2F/evidence/live/2F1c_20261119T160152Z/` (1.2 MB; tlogs excluded) |

## 2. Root cause and fixes

| Item | Root cause | Fix (revision 8) | Status |
|---|---|---|---|
| Manifest `extra_out` | The official manifest gives a **list** (`["127.0.0.1:14750"]`). The probe (`rsplit`) and the §7 script (a set of lists) assumed a string. The format was taken from an earlier REPORTED manifest and never seen live before | `parse_extra_out` in the probe accepts a string or a list with exactly one `127.0.0.1:<1024–65535>`. It refuses: an empty list; multiple entries (none is chosen); a non-string; another host; a malformed address; a bad port. `load_manifest` also refuses an `endpoints.sysid` ≠ vehicle sysid. Errors are JSON verdicts with exit 2. §7 **imports the same parser**; the §13 gates use it through the probe | **PASS**: offline tests, and live-parsed by the passive probe against the actual run manifest |
| A4 routing used `mode LAND` | It proved routing by changing the vehicle's mode, which the user forbids | `long REQUEST_MESSAGE 148`: one `COMMAND_LONG` 512 for `AUTOPILOT_VERSION` to the pane's own target system. It does not arm, move, land or change mode (MAVProxy 1.8.75 `cmd_long` source read in the official image). The recorder logs `COMMAND_ACK` (two trailing columns; existing column positions unchanged). `vehicle_probe.py route` verdict: the target's ACK 512 accepted; no ACK from the other sysid; both disarmed and `custom_mode` unchanged before and during the window. The send block allow-list refuses any other command (the attempt is still recorded), and `cleanup_gate.sh` refuses any record of another command | **PASS (offline)**. Live behaviour UNVERIFIED: whether MAVProxy relays `COMMAND_ACK` to extra_out is unknown. If not, `route` FAILs (fail-closed) |

Not weakened:
- identity checks (names, sysids, unique ports, plus the new endpoint-sysid check);
- the disarmed checks (send block and `route`);
- authorization and record checks (revision 7).

## 3. Files changed

| File | Change |
|---|---|
| `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | Revision 8. Embedded `vehicle_probe.py` (`452fd5f1…`); embedded `cleanup_gate.sh` (`309e7125…`); §7 identity script; Appendix A step 4 block and text; header; §2 sha comment |
| `tests/test_phase2f_probe_manifest_and_routing.py` (new) | 44 tests |
| `tests/test_phase2f_runbook_safety_gates.py` | Updated for the allow-list; 41 tests |
| `phase_reports/phase_2F/RUNBOOK_2F_1C_REVISION_NOTES.md`, `PAUSE_CHECKPOINT.md` | Revision 8 entries |
| `phase_reports/phase_2F/evidence/backup_before_2F_1c_runbook_rev8/` | Revision 7 copies and `SHA256SUMS` |
| `phase_reports/phase_2F/evidence/live/2F1c_20261119T160152Z/` | Teardown and fresh-telemetry evidence |
| This report | — |

No flight code, mission logic, configuration, parameter or overlay changed.

## 4. Tests

| Test | Result |
|---|---|
| `tests/test_phase2f_probe_manifest_and_routing.py`: live-manifest structure; parser accepts (2) and rejects (16); identity mapping; 6 bad-manifest CLI verdicts; §7 accepts the live manifest and refuses 4 mutations; single-parser check; probe with no traffic gives UNKNOWN (gates refuse); **loopback end-to-end** (synthetic MAVLink into the real recorder, then `route` PASS); `route` PASS, 7 FAIL cases and a foreign-port case; column positions | **44 passed** |
| `tests/test_phase2f_runbook_safety_gates.py` (revision 7 gates plus the allow-list: 4 refused commands, a rewritten record) | **41 passed** |
| Full offline suite | **1153 passed, 1 xfailed**, rc 0, 531 s (1068 + 41 + 44); runbook §0 updated |
| `bash -n`: 28 runbook bash blocks; embedded gate and helpers; probe parses | All pass |

## 5. Remaining blockers

1. **`EXTENDED_SYS_STATE` is absent on extra_out** (live, 15 s, both vehicles). As designed, §7 and **both §13 cleanup gates can never PERMIT**, so every future run would end in J5. A design decision is needed:
   - **(a)** Have the stream enabled. A stream-rate request (`MAV_CMD_SET_MESSAGE_INTERVAL` for msg 245, or the `SRn_EXTRA3` parameters) changes telemetry configuration, not flight state, but it is still a command or parameter change and needs authorization. Changing parameters conflicts with the "official parm" rule.
   - **(b)** Redefine the landed evidence as disarmed (HEARTBEAT) plus relative altitude < 0.5 m plus near-zero speed, with no `EXTENDED_SYS_STATE`. This is a weaker on-ground signal and needs your explicit acceptance and a revision.
   - **(c)** Check whether MAVProxy filters it, or whether it only appears after a stream request on the master link.
2. Live `COMMAND_ACK` relay to extra_out: UNVERIFIED until the next authorized A4.
3. The official `uavsim down` internally SIGKILLs MAVProxy (observed). Decide whether the runbook should document this as acceptable for simulator teardown.
4. The worker is **still running** (container idle). Deallocating it needs your decision.
5. Carried over: D-B1 (hardware), D-B3, the worker source sync before any mission run.

## 6. Readiness

| Question | Answer |
|---|---|
| Appendix A rerun | **BLOCKED** by item 1. Its result would be predictable: §7 UNKNOWN, and the cleanup gates refuse. A rerun becomes useful after you choose option (a), (b) or (c) and a revision implements it. Until then it could only re-verify A1, A2 (other streams), A3 and A4 routing |
| First UAV flight | **NOT GO**, and needs separate authorization |
