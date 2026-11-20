# Phase 2F: Appendix A Revision 9, Live Disarmed Validation

| | |
|---|---|
| Run ID | **`2F1c_20261120T163226Z`** |
| Date | 2026-11-20, 16:32–16:41 UTC (T0 16:33:36Z; cleanup done at T0+415 s) |
| Authorization | "ONE live Appendix A revision-9 disarmed-only validation run". Recorded verbatim in `APPENDIX_A_AUTHORIZATION.txt`. Only the allow-listed telemetry requests were permitted |
| Runbook | Revision 9 at commit `4a304ce`. Blocks executed from the runbook text (deviations in §6) |
| Worker | `pushpak-spot`, `Standard_NC8as_T4_v3`, Spot, eviction policy Deallocate (IMDS). Booted 3 min before the run; **not deallocated** afterwards |
| Evidence | `phase_reports/phase_2F/evidence/live/2F1c_20261120T163226Z/` (5.4 MB; worker run directory, tlogs, recorder CSVs, frozen snapshots and receipts, session outputs with IPs masked) |
| **Result** | **Appendix A PASS.** Every step passed; normal gated cleanup PERMITTED and complete |

**Throughout the run:**
- **Only 4 commands were sent**, all allow-listed telemetry requests, each recorded before sending.
- Nothing was armed, no mode changed, nothing moved, and no mission controller ran.

## 1. Steps and results

| Step | Check | Result |
|---|---|---|
| Preflight | HEAD `4a304ce` = `techfest/main`, tree clean, runbook revision 9. Worker identity (IMDS). Container exited; 0 simulator and 0 mission processes; ports free; no tmux. Previous run resolved (`13_authorized_teardown_done`) | **PASS** |
| §0 | Step E checksums 10/10. Flight sources hashed (`00_main_sha.txt`). Suite 1180 passed at this commit (not re-run: no mission code is used) | **PASS** |
| §1, §2 | `helpers.sh` `8a9ba4a8…`; probe `c3ffdb4c…`; gate `7f14c16a…`; scenario `9ff6c3bf…`; official parm `82fca059…`; keeper `43bbb45a…`; container script `138510c2…`. Identical on the main VM and the worker | **PASS** |
| §4.0, §4 | `PRESTART_OK 16:32:50Z`, including `MISSION_PROCESS_CHECK_OK`; container started; `Setup complete`; 0 simulator processes | **PASS** |
| §5 | In-container scenario and parm shas correct; second `MISSION_PROCESS_CHECK_OK`; `uavsim up` **rc 0 in 30 s**. `ardupilot_iris_gimbal_0` sysid 1, `udp:127.0.0.1:14650`, (−356, −15); `ardupilot_iris_gimbal_1` sysid 2, `udp:127.0.0.1:14660`, (−356, −9) | **PASS** |
| §6 | Gazebo main thread on CPU 2; 28 other threads and both `arducopter` processes on CPUs 3–7 | **PASS** |
| **Step 0, vehicle 1** | The recorder (`30_record_A0.csv`) parsed the live manifest; **0 messages 245 before the request**. Send gate: both vehicles' HEARTBEAT 0.5 s old, `armed 0`, `custom_mode 0`. Sent `long SET_MESSAGE_INTERVAL 245 1000000` to pane `%4` (record id 1). `route --command 511` **PASS**: ACK 511 result 0 from sysid 1 on port 14750; no ACK from sysid 2; 5 messages 245 from sysid 1 on its own port, `landed_state` 1 (ON_GROUND); both disarmed, mode unchanged | **PASS** |
| **Step 0, vehicle 2** | Same, to pane `%5` (id 2). ACK 511 result 0 from sysid 2 on port 14751; no ACK from sysid 1; messages 245 from sysid 2, ON_GROUND. Vehicle 1's stream continued, so the interval persisted | **PASS** |
| Recorder stop | Stopped cleanly with its end marker; ports free; `BLOCKED` empty | **PASS** |
| **§7** | `IDENTITY OK` (shared parser; endpoint sysid = vehicle sysid). **Independent probe exit 0, verdict TRUE**: both `landed_and_disarmed` TRUE. HEARTBEAT disarmed (1.7 s old), `EXTENDED_SYS_STATE` ON_GROUND (1.1 s), relative altitude < 0.5 m. Positions valid and within 2 m of the pads; battery VALID 100 %; foreign `{}` | **PASS** |
| A1 ports | Ports free; recorder owns them; a second probe gets **`BLOCKED_PORT_IN_USE`, exit 2**; the recorder stops with its end marker; ports free again | **PASS** |
| A2 streams (60 s) | Per vehicle, 0 foreign rows. HEARTBEAT 20 (all `armed 0`, mode 0); **`EXTENDED_SYS_STATE` 20, all ON_GROUND**; GLOBAL_POSITION_INT, GPS_RAW_INT (fix 6), SYS_STATUS (battery 100), SYSTEM_TIME 80 each. Median wall gaps: 1 Hz streams 3.00 s (max 3.04 s); 4 Hz streams 0.74 s (max 0.81 s) | **PASS** |
| A3 positions | From §7: both within 2 m of their pads; foreign `{}` | **PASS** |
| **A4 routing, vehicle 1** | `long REQUEST_MESSAGE 148` to pane `%4` (id 3). `route` (512) **PASS**: ACK 512 result 0 only from sysid 1 on its port; none from sysid 2; both disarmed, mode unchanged | **PASS** |
| **A4 routing, vehicle 2** | Same to pane `%5` (id 4): ACK only from sysid 2; none from sysid 1 | **PASS** |
| No motion, no state change | All recorded positions (253 and 254): horizontal span **0.000 m**, relative altitude 0.000 m, max speed 0.00 m/s. All heartbeats (64 and 63): `armed 0`, `custom_mode 0` | **PASS** |
| A5 gate | REFUSE: the separate `gate_test` directory with `BLOCKED` gives `CLEANUP_REFUSED`, exit 1; the real `BLOCKED` is untouched. PERMIT: the real §13 NEVER-ARMED gate (below) | **PASS** |
| **A6 tlogs** | Both tlogs grow (+16.3 KB in 10 s). MAVProxy master-link tlogs show: vehicle 1 → **only** `COMMAND_LONG` 511 (245, 1,000,000) and 512 (148), both **target_system 1**, ACKs from sysid 1 result 0; vehicle 2 the same with **target_system 2**. **No ARM, TAKEOFF, LAND or mode command.** `EXTENDED_SYS_STATE` now present (82 and 73) | **PASS** (command isolation from tlogs) |
| Evidence | Frozen snapshots `1795192757` (46 files, before cleanup) and `1795192846` (54 files, after cleanup). Both copied back; `sha256sum -c` OK on the main VM; receipts accepted by `copyback_verified_latest` on the worker | **VERIFIED** |
| **Cleanup (§13 NEVER-ARMED)** | Gate: `BLOCKED` empty; no mission process; recorder stopped; **4 command records verified** (authorized, allow-listed, each paired ATTEMPT→SENT); mission never started; **independent probe TRUE** (both disarmed, ON_GROUND with 245 2.9 s old, below 0.5 m). **`CLEANUP_PERMITTED` 16:40:20Z**. `uavsim down` rc 0, 0 simulator processes, keeper stopped, ports free, `13_cleanup_done.txt`. Container idle | **COMPLETE** |

## 2. Command record (`manual_commands.log`, mirrored in `operator_log.txt`)

| id | Vehicle | Command | Outcome | Verified by |
|---|---|---|---|---|
| 1 | sysid 1 (pane `%4`) | `long SET_MESSAGE_INTERVAL 245 1000000` | SENT | `route --command 511` PASS; tlog |
| 2 | sysid 2 (pane `%5`) | `long SET_MESSAGE_INTERVAL 245 1000000` | SENT | `route --command 511` PASS; tlog |
| 3 | sysid 1 (pane `%4`) | `long REQUEST_MESSAGE 148` | SENT | `route` (512) PASS; tlog |
| 4 | sysid 2 (pane `%5`) | `long REQUEST_MESSAGE 148` | SENT | `route` (512) PASS; tlog |

## 3. Findings

1. **Revision 9 fix confirmed live.** Message 245 was absent before step 0 and present at 1 Hz (simulated time) on the correct port after it. It persisted through MAVProxy's periodic `REQUEST_DATA_STREAM` for the whole run (about 6 min).
2. **Simulator real-time factor about 0.33.** 1 Hz telemetry arrives every 3.0 s of wall-clock time; 4 Hz every 0.74 s. The probe's 5 s freshness limit therefore has about 2 s of margin for HEARTBEAT and 245. Below an RTF of about 0.2 these would become intermittently stale, which is fail-closed (UNKNOWN), not unsafe. Recommendation: request 245 at 2 Hz for mission runs, or watch the RTF.
3. **The official `uavsim down` SIGKILLs MAVProxy internally** ("needed SIGKILL"), as in the earlier run. The operator sent no signal. It is not yet documented in the runbook.

## 4. Deviations from the runbook text (runbook defects to fix in revision 10)

| # | Deviation | Reason |
|---|---|---|
| D1 | The step 0 and A4 sends edited **only the parameter line** of the step 4 block (`V`, `EXP_MASTER`, `EXP_SYSID`, `CMD`), with `REC_CSV` set for step 0 | The block assigns `CMD` on its own parameter line, so "set `CMD` first" (step 0 text) would be overwritten. Diffs are kept in `main_vm_session/s0_v0.sh`, `s0_v1.sh` and `a4_v1.sh` |
| D2 | The §12 "Stopping the recorder" block was run with its end-marker check pointed at `30_record_A0.csv` for the step-0 recorder | The block hard-codes `30_record.csv`; run verbatim it would have recorded a false BLOCKED. Diff kept in `stop_A0.sh` |
| D3 | After A1, `30_record.csv` was renamed `30_record_A1.csv` before A4 started a new `30_record.csv`; A2 used its own `30_record_A2.csv` | To keep each step's recording instead of overwriting it |
| D4 | The tlogs were copied back separately (§14) and the copy-back block re-run | The documented copy-back excludes `*.tlog*`, so the first receipt was refused, correctly, because the frozen snapshot contained the A6 tlogs. No check was bypassed |

## 5. Remaining blockers before the first controlled UAV flight

1. **The 2F-1c mission procedure lacks step 0** (the 245 request before §7). PLANNED for revision 10, together with D1, D2 and finding 2.
2. **The worker's mission source is stale** (step D/E files absent). The runbook §3 non-destructive sync is required.
3. All mission-path safety behaviour (steps B–E) is mock-tested only. A flight run is its first live exercise.
4. D-B1 (no protection after an abrupt mission death on hardware) and D-B3 (accepted limitation) are unchanged.
5. **The worker is still running** (container idle). Deallocating it is the user's decision.

## 6. Readiness

| Question | Answer |
|---|---|
| Appendix A | **PASS** (live, disarmed): identity, independent disarmed and landed telemetry, `EXTENDED_SYS_STATE`, port ownership, stream rates, command routing and isolation, gate REFUSE and PERMIT, evidence chain, normal cleanup |
| First controlled UAV flight | **Not yet GO.** It can be proposed for separate authorization after revision 10 (items 1 above, D1, D2) and the worker source sync. Any flight needs its own explicit authorization |
