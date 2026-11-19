# Phase 2F: EXTENDED_SYS_STATE (MAVLink 245) Resolution (Runbook Revision 9)

| | |
|---|---|
| Date | 2026-11-19 |
| Method | No simulator started. Evidence: MAVProxy master-link tlogs and parameter dumps copied read-only out of the idle container (run `2F1c_20261119T160152Z`, saved on the worker under `postmortem/`); ArduPilot and MAVProxy source read inside the official image; the passive probe result `71_rev8_state.json` |
| Labels | VERIFIED, REPORTED, PLANNED, BLOCKED, UNKNOWN. Local tests are not live evidence |

## 1. Root cause: VERIFIED

| Question | Finding | Evidence | Status |
|---|---|---|---|
| Does ArduPilot generate 245 in this configuration? | **Not by default.** ArduCopter **V4.7.1** can send it: `{MAVLINK_MSG_ID_EXTENDED_SYS_STATE, MSG_EXTENDED_SYS_STATE}` (`GCS_Common.cpp:1169`), sender at `:6746` and `send_extended_sys_state()` (`:6068`), and Copter's `landed_state()` (`GCS_MAVLink_Copter.cpp:1275`, ON_GROUND when `land_complete`). **But `MSG_EXTENDED_SYS_STATE` appears nowhere under `ArduCopter/`**, so it is in no Copter stream group | Source in the official image | VERIFIED |
| Is its stream enabled? | No. MAVProxy re-requests **all** streams every 15 s (`REQUEST_DATA_STREAM` stream 0, 4 Hz); `MAV1_*` stream parameters are 0. Neither enables a message outside the stream groups | Tlogs; `mav.parm` | VERIFIED |
| Does MAVProxy receive it but not forward it? | **No.** MAVProxy's **own** master-link tlogs contain **0** messages 245 in about 860 s per vehicle, against about 1,096 of each streamed message. MAVProxy forwards every master message to its outputs except `BAD_DATA` (`mavproxy_link.py` `no_fwd_types`) | Tlogs `v{0,1}_mav.tlog`; MAVProxy 1.8.75 source | VERIFIED |
| Does the probe subscribe to the right endpoint? | **Yes.** HEARTBEAT, GLOBAL_POSITION_INT, GPS_RAW_INT and SYS_STATUS were fresh from the correct sysid on 14750 and 14751; no foreign traffic | `71_rev8_state.json` | VERIFIED |
| Is a targeted request needed? | **Yes.** `MAV_CMD_SET_MESSAGE_INTERVAL` (511) and `MAV_CMD_REQUEST_MESSAGE` (512) are handled (`GCS_Common.cpp:5865–5872`). The interval path is runtime only (`set_ap_message_interval`, no parameter save; it denies a non-zero param3 or an unmapped id). `REQUEST_DATA_STREAM` (`GCS_Param.cpp:129`) re-initialises only the intervals of messages **inside** each stream group (`initialise_message_intervals_for_stream`), so the interval for 245 persists until the autopilot restarts | Source | VERIFIED (source); live persistence UNVERIFIED |

## 2. Fix (runbook revision 9)

**Appendix A step 0**, new; it runs after §6 and **before §7**:
- **Request:** for each vehicle, `long SET_MESSAGE_INTERVAL 245 1000000` (1 Hz). It goes through the existing Appendix A send block:
  - written authorization, and a `MANUAL_CMD` record before any check;
  - the exact tmux pane verified;
  - both vehicles confirmed disarmed by a fresh HEARTBEAT in a dedicated recorder CSV (`30_record_A0.csv`).

  MAVProxy 1.8.75 `cmd_long` turns it into `COMMAND_LONG` 511 with param1 245, param2 1,000,000 µs and param3 0, sent to that pane's own target system.
- **Verification:** `vehicle_probe.py route --command 511` must PASS. It requires:
  - the target's `COMMAND_ACK` 511 with result 0, and none from the other vehicle;
  - at least 2 messages 245 **from the target sysid on its own port** with a defined landed state;
  - both vehicles disarmed with `custom_mode` unchanged before and during the window.
- **Allow-list:** the send block and `cleanup_gate.sh` accept exactly `long REQUEST_MESSAGE 148` and `long SET_MESSAGE_INTERVAL 245 1000000`. Everything else, including other intervals or message ids, is refused, and refused attempts are still recorded.
- **Probe `state`, §7 and both §13 gates are unchanged and stay passive.** They still require fresh (≤ 5 s) message 245 with ON_GROUND, a disarmed HEARTBEAT and relative altitude < 0.5 m, all from the correct sysid on its own port. **The landed-state check is not weakened.**

**Requirements met:**
- telemetry request only: no arming, motion or mode change;
- no mission parameter or parameter file changed;
- the official image is untouched;
- nothing was transmitted to a live vehicle in this task.

## 3. Files changed

| File | Change |
|---|---|
| `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | Revision 9. Embedded probe (`route --command`, `c3ffdb4c…`); `cleanup_gate.sh` allow-list (`7f14c16a…`); Appendix A step 0 and its order; send-block allow-list array and `REC_CSV`; header; §16 row |
| `tests/test_phase2f_extended_sys_state.py` (new) | 23 tests |
| `tests/test_phase2f_runbook_safety_gates.py` | Allow-list array, 8 refused commands; 45 tests |
| `phase_reports/phase_2F/RUNBOOK_2F_1C_REVISION_NOTES.md`, `PAUSE_CHECKPOINT.md` | Revision 9 entries |
| `phase_reports/phase_2F/evidence/backup_before_2F_1c_runbook_rev9/` | Revision 8 copies and `SHA256SUMS` |
| This report | — |

No flight code, mission logic, configuration, parameter or overlay changed.

## 4. Tests

| Required case | Test (`tests/test_phase2f_extended_sys_state.py` unless noted) | Result |
|---|---|---|
| 1. Received normally | Loopback telemetry through the real probe: both vehicles landed and disarmed, verdict TRUE | PASS |
| 2. Missing | No 245 gives on-ground UNKNOWN and verdict UNKNOWN, even though disarmed is TRUE | PASS |
| 3. Delayed or stale | One message, then more than 5 s old: UNKNOWN | PASS |
| 4. Wrong sysid | 245 from sysid 2 on vehicle 1's port is counted as foreign, not used | PASS |
| 5. Wrong endpoint | 245 from sysid 1 on vehicle 2's port is foreign, not used | PASS |
| 6. Unsupported request | `route --command 511` with ACK DENIED (3) or FAILED (4) fails; the send block and gate refuse `SET_MESSAGE_INTERVAL 999 …` and `… 245 0` (gate tests) | PASS |
| 7. Rejected or unanswered | No ACK, or an ACK from the wrong vehicle: FAIL. Accepted but no stream, a single message, the other vehicle's stream, the wrong port, or UNDEFINED landed state: FAIL | PASS |
| 8. Two UAVs independent | IN_AIR on one vehicle gives FALSE for that vehicle only; UNDEFINED on one gives UNKNOWN for it while the other is TRUE; armed on one gives FALSE for it only | PASS |
| 9. Cleanup gate | The **real** `cleanup_gate.sh never-armed` with the real probe: **REFUSED** without 245 on one vehicle; **PERMITTED** with complete fresh telemetry | PASS |
| 10. No ARM, LAND, TAKEOFF or mode commands | Allow-list is exactly the two telemetry requests, identical in send block and gate; the probe source contains no transmit call; step 0 sits before §7; the gate tests refuse `mode LAND`, `arm throttle`, `mode GUIDED`, `long COMPONENT_ARM_DISARM 1`, `long NAV_TAKEOFF …` | PASS |

| Suite | Result |
|---|---|
| `tests/test_phase2f_extended_sys_state.py` | **23 passed** |
| `tests/test_phase2f_runbook_safety_gates.py` | **45 passed** |
| `tests/test_phase2f_probe_manifest_and_routing.py` | **44 passed** |
| Full offline suite | **1180 passed, 1 xfailed**, rc 0, 601 s (1068 + 45 + 44 + 23); runbook §0 updated |
| `bash -n` on all runbook bash blocks | **29 of 29** pass. The probe parses; the gate and helpers pass syntax checks |
| Secret scan | See the commit; reported in the final message |

## 5. Remaining live uncertainties

1. Whether the live ArduCopter ACKs 511 with result 0 and then streams 245 at 1 Hz through MAVProxy to extra_out. The source says yes; it is checked by step 0 in the next authorized run.
2. Whether something else on the master link resets the interval during a long run. The source says `REQUEST_DATA_STREAM` does not. The gates re-check freshness anyway (fail-closed).
3. The 2F-1c mission procedure does not yet include step 0. PLANNED; until then §7 of a mission run stops.
4. Carried over: the official `uavsim down` SIGKILLs MAVProxy internally; the worker is still running, container idle; D-B1 and D-B3.

## 6. Readiness

| Question | Answer |
|---|---|
| Appendix A rerun | **READY FOR SEPARATE AUTHORIZATION.** Order: §1–§6, **step 0**, §7, steps 1–7 (A4 = `long REQUEST_MESSAGE 148` plus `route`), §13 NEVER-ARMED |
| First UAV flight | **NOT GO.** It needs a passed Appendix A, step 0 added to the mission procedure, the worker source sync, and its own authorization |
