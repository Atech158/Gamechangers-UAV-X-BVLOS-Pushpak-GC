# Phase 2F: EXTENDED_SYS_STATE (245) Resolution (Runbook Revision 9). PARTIAL, work in progress

Date: 2026-11-19. No simulator was started for this work. Evidence: tlogs copied read-only out of the idle container; ArduPilot and MAVProxy source read inside the official image.

## Root cause: VERIFIED

| Question | Finding | Evidence |
|---|---|---|
| Does ArduPilot generate 245 here? | **Not by default.** ArduCopter **V4.7.1** maps and can send it (`GCS_Common.cpp:1169`, `:6746`; `landed_state()` in `GCS_MAVLink_Copter.cpp:1275`), but `MSG_EXTENDED_SYS_STATE` is in **no** ArduCopter stream group | Source in the official image |
| Is the stream enabled? | No. MAVProxy requests all streams (`REQUEST_DATA_STREAM` stream 0, 4 Hz, every 15 s); `MAV1_*` parameters are 0 | Run tlogs; `mav.parm` |
| Does MAVProxy receive it but not forward it? | **No.** **0** messages 245 in MAVProxy's own master-link tlogs over about 860 s per vehicle, against about 1,096 of each other stream. MAVProxy forwards everything except `BAD_DATA` (`no_fwd_types`) | Tlogs `postmortem/v{0,1}_mav.tlog`; `mavproxy_link.py` |
| Wrong probe endpoint? | **No.** HEARTBEAT, GLOBAL_POSITION_INT, SYS_STATUS and GPS_RAW_INT arrived fresh with the correct sysid on 14750 and 14751 | `71_rev8_state.json` |
| Request needed? | **Yes.** `MAV_CMD_SET_MESSAGE_INTERVAL` (511) and `REQUEST_MESSAGE` (512) are handled. `SET_MESSAGE_INTERVAL` is runtime only (no parameter write). `REQUEST_DATA_STREAM` resets only intervals of messages inside stream groups, so the interval for 245 persists | `GCS_Common.cpp` 3186–3240; `GCS_Param.cpp:129` |

## Fix (runbook revision 9; no flight code changed)

- **Appendix A step 0** (before §7): one recorded, allow-listed `long SET_MESSAGE_INTERVAL 245 1000000` (1 Hz) per vehicle, sent through the existing verified-pane send block with both vehicles confirmed disarmed. It is verified by `vehicle_probe.py route --command 511`, which requires:
  - the target's ACK 511 result 0, and none from the other vehicle;
  - at least 2 `EXTENDED_SYS_STATE` from the target on its own port;
  - both vehicles disarmed, with mode unchanged.
- **The probe and both cleanup gates stay passive**, with unchanged freshness, sysid and port checks. They now receive the stream.
- **Allow-list:** the send block and `cleanup_gate.sh` accept only `long REQUEST_MESSAGE 148` and `long SET_MESSAGE_INTERVAL 245 1000000`.

## Tests

- Existing Phase 2F gate and probe tests, updated for revision 9: **89 passed**, including allow-list refusals of ARM, TAKEOFF, LAND, mode and other-interval commands.
- **NOT done (usage limit):**
  - the dedicated test file for the 10 listed EXTENDED_SYS_STATE cases (loopback probe state received, missing, stale, wrong sysid or port, multi-UAV, gate refusal, `route --command 511` accept and reject);
  - the full offline suite (last 1153 passed at revision 8);
  - re-checking shell-block syntax after the revision 9 edits.

## Remaining

- The tests above.
- The live effect is UNVERIFIED until the next authorized Appendix A.
- The 2F-1c mission procedure does not yet include step 0.
- **Appendix A: BLOCKED** until the tests above pass.
