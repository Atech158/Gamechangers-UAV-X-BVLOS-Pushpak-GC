# Phase 1.2: E-D1 status and flight gates

25 Nov 2026. Safety baseline: commit `f2bf6a9fd9046127cfb68387b819a5c847a34213` on GitHub `dev/2h-relay` (parent `00f40c9`). Suite at that commit, run alone: 1819 passed, 0 failed, 0 skipped, 1 xfailed; 14 of 14 mutations caught. **Offline only: no simulator, no arming, no ArduPilot evidence.**

## 1. Canonical overlay
`config/uavsim_link_failsafe_overlay.parm`, sha256 `cc25b00fb05322f5a04c18927087b929b7a273a4a3cfa748689675665014662e` (supersedes `a2972bed...`), loaded LAST:
MAV_GCS_SYSID 250, FS_GCS_ENABLE 5, FS_DR_ENABLE 1, FS_OPTIONS 24.

FS_OPTIONS 24 = 16 (default, GCS_CONTINUE_IF_PILOT_CONTROL) + 8 (CONTINUE_IF_LANDING), Copter-4.7.1 `Copter.h`. Bit 8 is read only in the radio, battery and GCS handlers of `events.cpp`, always behind `is_landing()`: an active LAND continues. Radio failsafe in GUIDED is still RTL; GCS loss in GUIDED is still LAND. Not covered by the bit: dead reckoning (takes no action in LAND), EKF (keeps LAND without position), RC mode switch or sticks (not failsafes).

## 2. Local frame under EKF3 (found in this phase)
With AHRS_EKF_TYPE 10 the local origin is SITL `--home` (world origin). With EKF3 it is the first GPS fix, about the vehicle's own pad (`AP_NavEKF3_Measurements.cpp`, `AP_AHRS_SIM.cpp`). The mission treated local NED as world ENU, so (-316, -15) would have meant 316 m west of the pad. The existing pad gate would have refused to arm.
Fix, opt-in (`flight_backend.local_frame: manifest_origin`, on in both first-flight files, required with the failsafe gate): the offset comes from GPS_GLOBAL_ORIGIN and the manifest's world origin; nothing is published or sent before it is known; an origin that moves while armed is a fault. Source-derived: **LOCAL_POSITION_NED has never been recorded on Webots with EKF3.**

## 3. Pre-arm gates (first-flight files; unknown or missing refuses)
| Gate | Rule |
|---|---|
| Failsafe parameters | FS_GCS_ENABLE 5, MAV_GCS_SYSID 250, MAV_GCS_SYSID_HI not above it, FS_GCS_TIMEOUT 2 to 10, FS_OPTIONS exactly 24, FS_DR_ENABLE 1, AHRS_EKF_TYPE 3, EK3_ENABLE 1, FS_THR_ENABLE 1, FS_THR_VALUE 910 to 999, RC_FS_TIMEOUT 0.5 to 10, RCMAP_THROTTLE 3, RC_OPTIONS without bits 1 and 4, RC_PROTOCOLS with the simulated receiver, SIM_RC_FAIL 0 |
| Heartbeat | leased; drill per vehicle; any message received from sysid 250 refuses |
| World frame | manifest states origin and pad (ENU and geographic within 1 m); position agrees with raw GPS within 5 m and fused position within 2 m |
| Pins (`--flight-pins`) | mission commit and clean src/scripts/config; file hashes incl. overlay, config, manifest; running `arducopter` and `webots-bin` binaries; last `--defaults` entry of every arducopter is the overlay |
| Ground truth | guard on opening judge, schedule and world files |
| Unchanged | RTF 0.50, identity, pad 5 m, GPS, battery 60 %, link freshness, 20 m separation |
In flight: a radio, battery, EKF, dead-reckoning or crash announcement, or a frame fault, ends progression; failsafe texts are logged with wall and autopilot time.

## 4. Configurations
`first_flight_1uav.yaml` `aed957d4d0bb070f568d36630abec6058703cba3bcc1f38de3e72973f5b5d513` (26 Nov rev 4: `return_mode: rtl`, `require_camera: true`, camera pipeline on, `min_rtf: 0.50` / `low_rtf_hold_wall_s: 15.0`; `e7ea263d...`, `1d5540f7...` and `f54e1fe8...` are void); `first_flight_2uav.yaml` `faff56fd4e89d9ce835d3536fb5d86878d318916aae8b34a42b69e44e1547da6`. Earlier hashes are void. Flight sequence and limits unchanged. Pads (INT-02 manifest): sysid 1 (-356, -15), sysid 6 (-356, 15); leg ends x = -316, 66 m short of the forest.

## 5. Not established
Anything live: overlay effect, drill, frame, LAND or the override protection. Webots acceptance. RC input other than failsafes (mode switch, sticks, a UDP packet to 5501+10i) is not gated. The pins need a commit containing this code and an accepted Webots build.

## 6. Coordination and runtime checks
- Webots recomputed the overlay sha256 from the fetched `f2bf6a9` and it matches. At its `ed183ac` it carries the same overlay but pins mission `00f40c9`; that pin must become `f2bf6a9`.
- Procedure, readback, frame check and handoff: branch `backup/ed1-disarmed-procedure`, commit `552f27d13610aeff2879fdf7006e0efde23fa712`.
- `/proc` reads: shown on the main VM for a same-uid non-descendant process (exe and root). Pushpak-Spot, and file contents inside a container, are explicit runtime checks; unreadable refuses to arm. No ptrace_scope, capability or launcher change.
- Historical only: `phase_2D_FIX` L5 showed real ArduPilot LAND on heartbeat loss (Gazebo, AHRS 10, older code).

## 7. Update 26 Nov: RTL parameters and context
- The pre-arm gate (and the disarmed verifier) also checks the RTL parameters, because both the mission's RTL and the radio failsafe's RTL use them: see `PHASE_1_2_FIRST_FLIGHT_READINESS.md` 2a. Expected values are ArduCopter defaults; never read back on Webots.
- FS_OPTIONS 24 re-checked against the source: bit 8 read only in the radio, battery and GCS handlers behind `is_landing()`; RTL's LAND phase is landing. Unchanged.
- The project context files named in the P1.2 brief (`phases/mission/P1.2.md`, `roadmaps/MISSION_OVERVIEW.md`, `context/*`, `policies/*`) do not exist on this VM or in the PUSHPAK-UAVX Box folder (searched 26 Nov). This work rests on Git, the ArduPilot source and the user's briefs.
- Real disarmed acceptance: superseded by section 8.

## 8. Update 26 Nov (orchestrator P1.2 card): E-D1 runtime status
- The phase card and context now exist read-only in the orchestrator package outside the repo (`reference_original_kit/phases/mission/P1.2.md`, `phase_context/P1.2_CONTEXT.md`, `WEBOTS_RC1_INTEGRATION_HANDOFF.md`); section 7's "not found" applied to this VM and Box before that package arrived.
- Overlay: RC1 (`webots-release-rc1` = `58f5c5cf96d47bff6fece58d1291815464ce4b03`) `webots/params/uavsim_link_failsafe_overlay.parm` is byte-identical (`cc25b00f...`). RC1 `in_container.sh` loads it last by default; `smoke_test.sh` fails unless it is in the run's effective overlay list. Companion acceptance sysid 245 (RC1 config) is distinct from the safety heartbeat 250.
- SITL binary: the release-accepted `202c2a8d9e2ee2f5be33a7fc72cdb9d3d8b44bcceeea3c38c836e319065b2ae7` is present on techfest-Main, built from Copter-4.7.1 `dbe79216` plus a change identical to RC1's patch. RC1's launcher defaults to the unpatched `bc446d00...` build; W-DISARM-01 and W-E-D1-01 must set `PUSHPAK_AP_BIN` to the patched path (readiness section 6). Not checked on Pushpak-Spot (stopped).
- RC1 `safety_param_probe.py` already reads the RTL and rally parameters; no RC1 parm file sets them, so 4.7.1 defaults (RTL_ALT_FINAL_M 0, RALLY_TOTAL 0) are expected. Source reading, not readback.
- W-DISARM-01: **NOT_RUN**. W-E-D1-01 (E-D1-LIVE-01): **NOT_RUN**. Reason: no run-specific runtime authorization or exclusive slot in this session; Pushpak-Spot stopped and startable only by the orchestrator. No simulator, container or SITL was started.

## 9. Status 26 Nov (evening): OFFLINE COMPLETE — RUNTIME PENDING
- Offline: complete at the commit adding this section (full suite log `evidence/P1.2_offline_suite_final.txt`). Since section 8: RTF acceptance gate (exit 8; readiness 2c) and the flight command fix (`--sim-mode sitl`; readiness section 6). E-D1 overlay, FS_OPTIONS 24, EKF3 frame, flight pins and RTL gates unchanged.
- Runtime host: **Pushpak-Spot** (owner standing authorization for P1.2 runtime; simulator install by another worker). Procedure, inputs and hashes: `/home/azureuser/p1.2_spot_bundle/RUNBOOK.md` and its `SHA256SUMS` on techfest-Main (outside the repo). Not copied to Spot by this session.
- Pending runtime tests, in order, all NOT_RUN:
  1. **W-DISARM-01**: RC1 `webots/scripts/smoke_test.sh 1` (unmodified, disarmed), `PUSHPAK_AP_BIN` = 202c2a8d, digest checked immediately before (`p12_gate`).
  2. **W-E-D1-01** (E-D1-LIVE-01), fresh disarmed `up.sh 1`: frame check, failsafe readback before/after (RTL_ALT_M 15, RTL_ALT_FINAL_M 0, RTL_CLIMB_MIN_M 0, RTL_LOIT_TIME 5000, RTL_ALT_TYPE 0, RALLY_TOTAL 0, FS_GCS_ENABLE 5, MAV_GCS_SYSID 250, FS_OPTIONS 24, FS_DR_ENABLE 1, AHRS_EKF_TYPE 3, FS_THR_ENABLE 1; SYSID_THISMAV 1 by probe), this commit's mission preflight, `verify_link_failsafe.py`.
  3. **P1.2-FLIGHT-01**: one-UAV staged flight (20 m, 10 s, 40 m east, 20 s, RTL, disarm), exit 0 and camera + RTF + return verified.
- The mission commit pinned in the runbook must be the commit adding this section (the bundle is regenerated for it).
