# E-D1: autopilot LAND when the mission dies or freezes

24 Nov 2026. Decision: user, 2026-11-24 (LAND). Base `8874ed1`. **Offline only; nothing armed, no simulator.**

## Mechanism (verified in the ArduCopter 4.7.1 source)
The watchdog is the autopilot itself. `failsafe_gcs_check()` runs at 3 Hz on the autopilot's (simulated) clock and watches HEARTBEATs from `MAV_GCS_SYSID` only. After `FS_GCS_TIMEOUT` without one, `FS_GCS_ENABLE` 5 selects LAND in GUIDED; armed on the ground it disarms; disarmed it only announces. Losing the mission does not disconnect anything by itself:
- if the failsafe is off (official default), nothing happens;
- **if no heartbeat from the watched sysid was ever seen, nothing happens**;
- if another station uses that sysid, or `MAV_GCS_SYSID_HI` widens the range, the loss is hidden;
- after LAND, returning heartbeats clear the failsafe but do not leave LAND. The mission guides only in GUIDED.
ArduPilot's own arming check refuses while the failsafe is active (`GCS failsafe on`), in addition to ours.

## Changes
| Part | Change |
|---|---|
| Heartbeat lease | The heartbeat is sent only while safety supervision renews a 4 s lease. Process death stops it at once; a frozen event loop, or a dead safety loop (10 s), stops it even if the link thread is alive |
| Arm, takeoff | Refused while the lease has lapsed |
| Thawed mission | A lapse ends progression (`SUPERVISION_LAPSED`); recovery follows. Never continues as normal |
| In flight | The autopilot's "GCS Failsafe" text is a safety event |
| Parameter gate | `FS_GCS_ENABLE` exactly 5, `MAV_GCS_SYSID` 250, no sysid range, timeout 2 to 10 s, FS_OPTIONS known; any unread value refuses |
| Disarmed drill | Per vehicle, before arming: stop the heartbeat, require the announcement, resume, require "cleared". Refuses if armed |
| `scripts/verify_link_failsafe.py` | Independent check: listens only; a child holds the heartbeat and is ended, stopped, stalled, or stalled while a second sysid-250 source keeps sending (control). Runs the drill, requires the failsafe to clear after each, times detection on wall and simulated clocks, observes 10 min for false alarms. Silence, a stopped clock or a partial run never passes; an orphaned child ends itself |
| Configs | Both first-flight files: sysid 250, gate and drill on |
| Separation decision | Any two armed UAVs count as airborne (covers 0.1 m, which altitude noise cannot show); grounded disarmed ones do not. The mission and campaign commands refuse 2+ vehicles without enforcement |

Approximate longest time from freeze to LAND: 4 s lease + 1 s heartbeat period + 5 simulated s timeout, or up to 10 s more if only the safety loop dies.

## Limits
- Evidence is a stand-in autopilot written from the source. **It is not ArduPilot.**
- Any heartbeat from sysid 250 by another program hides a death after the drill. Nothing else may use 250.
- LAND is in place, possibly on trees.
- A dead simulator, SITL or host takes the autopilot with it.
- The overlay must be loaded by the scenario; the mission never writes these parameters.
- The independent check needs the failsafe visible on the passive port; if it is not, it fails, not passes.

## Live verification still required
Disarmed (needs simulator authorization, no arming): (1) Webots scenario loads `config/uavsim_link_failsafe_overlay.parm`, parameters read back; (2) exit, freeze and stall; (3) the mission's drill; (4) no other sysid-250 sender; (5) no false alarm over 10 min. `verify_link_failsafe.py` runs 2 to 5. Its heartbeat comes from a stand-in process using the mission's link class, not from the mission itself, whose run would go on to arm. A second sysid-250 sender is detected by its effect (the loss goes unreported); the passive port need not carry its packets.
Armed (separate authorization): whether LAND really happens and completes. It can be tested only in the air.
Detection and action selection are provable disarmed; **the landing itself is not**.

## Update 25 Nov: secondary failsafes gated (offline only)
With `require_link_failsafe`, the mission and the disarmed verifier now also require, and refuse on any missing or unknown value: AHRS_EKF_TYPE 3, EK3_ENABLE 1, FS_DR_ENABLE 1 (LAND), FS_THR_ENABLE 1 (RTL, provisional decision), FS_THR_VALUE 910 to 999, RC_FS_TIMEOUT 0.5 to 10, RCMAP_THROTTLE 3, RC_OPTIONS without bits 1 and 4, RC_PROTOCOLS including the simulated receiver, SIM_RC_FAIL 0, FS_OPTIONS with bit 8 and nothing outside 8 and 16.

**Resolved by configuration 25 Nov (user decision): FS_OPTIONS 24**, see `PHASE_1_2_E_D1_STATUS.md`. Before that: failsafes act on the edge and the last mode change wins. A radio failsafe during LAND selects RTL when FS_THR_ENABLE is 1 and FS_OPTIONS bit 8 is clear (`events.cpp`, Copter-4.7.1). 16 is the default and the recorded Gazebo value; Webots has never been read. SIM_RC_FAIL 0 does not exclude it: a UDP packet with throttle below FS_THR_VALUE on SITL's RC port (5501+10i) persists and triggers it. If both are lost together the radio acts first (1 s, RTL) and the GCS failsafe (5 s) then selects LAND. The overlay now sets FS_OPTIONS 24, which keeps the radio failsafe RTL in GUIDED and keeps LAND during LAND.
Not gated: FS_EKF_ACTION, battery and fence settings (readback tool), and RC mode-switch or stick input, which is not a failsafe.
The first-flight files can no longer fly with AHRS_EKF_TYPE 10 (recorded Gazebo boot).
