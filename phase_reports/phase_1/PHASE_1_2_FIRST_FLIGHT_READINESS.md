# Phase 1.2: first one-UAV flight readiness

25 Nov 2026, updated 26 Nov (step 8 = RTL). **P1.2 PARTIAL: offline engineering done; real disarmed acceptance and the simulated flight BLOCKED. Nothing here has run on ArduPilot or a simulator.** Replaces sections 1, 2 and 8 of `PHASE_1_1_FIRST_FLIGHT_READINESS.md`; its procedure, abort and acceptance sections still apply.

## 1. Baseline
| Item | Value |
|---|---|
| Mission commit | the commit adding this revision (parent `7c2ce19`, local); safety baseline before RTL `f2bf6a9` (pushed) |
| Config | `config/first_flight_1uav.yaml` `1d5540f75a31a59f521eb0118bf1210d96d7c9d02f621f2b25a586af24a8bd6b` (adds `return_mode: rtl`; `f54e1fe8...` is void) |
| Overlay | `config/uavsim_link_failsafe_overlay.parm` `cc25b00fb05322f5a04c18927087b929b7a273a4a3cfa748689675665014662e` |
| Offline suite | see `evidence/P1.2_RESULT.json` |
The perception commit `7c2ce19` sits below this revision; all of its behaviour is off in the first-flight files.

## 2. Flight and geometry (sysid 1, pad (-356, -15) in the 23 Nov Webots manifest)
Take off to 20 m above home; hold 10 sim s; 40 m east to (-316, -15) (world ENU converted through the reported EKF origin); hold 20 sim s; **command ArduCopter RTL**; RTL lands; success only if disarmed, on the ground and within 2 m of the pad. Camera, search, relay and AI off.
Checked offline on those pads: all points inside the geofence with 20 m to its west edge, at least 66 m from the forest edge (x = -250), under 100 m from the GCS, below the 40 m ceiling. LAND in place anywhere on this route is over the open apron.

## 2a. RTL (added 26 Nov; ArduCopter 4.7.1 `mode_rtl.cpp`, `AP_Arming_Copter.cpp`)
Arming sets home to the current position (the pad). RTL climbs to at least RTL_ALT_M (+RTL_CLIMB_MIN_M), never descends while returning, loiters RTL_LOIT_TIME, and lands only if RTL_ALT_FINAL_M is 0; a rally point replaces home. Its LAND phase is "landing", so FS_OPTIONS 24 keeps it landing under a radio failsafe.
Mission side (`ArduPilotFlightInterface.rtl_to_home`): RTL only if armed, airborne and GUIDED and a fresh HOME_POSITION is within 2 m of the pad; sent once, confirmed by heartbeat mode; then only watched. Any other mode while armed = OPERATOR_OVERRIDE; simulated-time budget 300 s; landed off the pad or disarmed in the air = failure. If refused before sending, the existing guarded return flies and the run ends `SHORT_HOP_RETURN_NOT_VERIFIED` (exit 6), never complete. Gate: RTL_ALT_M 0.3-40, RTL_ALT_FINAL_M 0, climb within the ceiling, RTL_LOIT_TIME 0-10000 ms, RTL_ALT_TYPE 0, RALLY_TOTAL 0. One vehicle only; the two-UAV file keeps the staggered guided return.

## 3. Gates
See `PHASE_1_2_E_D1_STATUS.md` section 3. Evidence is offline:
| Requirement | Evidence |
|---|---|
| Identity, spawn consistency | sysid binding; ENU and geographic pad within 1 m; live position within 5 m |
| Fresh telemetry, GPS, battery | refused when stale, missing or below 60 % |
| World frame (EKF3) | refused unless EKF origin known and position agrees with raw GPS |
| Failsafe parameters, drill, impostor of 250 | refused on any unknown |
| RTF | at least 0.50, 0.499 refused |
| Commit, file, binary, overlay hashes | `--flight-pins`; unreadable refuses |
| Ground truth | planning never reads manifest targets; open-guard on judge, schedule and world files |
| Exceptions | supervised recovery, exit 5; process death left to the autopilot |
| Evidence, timestamps | liveness, telemetry log, safety timeline with wall and autopilot clocks |

## 4. Missing before any authorization
1. A TRUSTED ArduPilot SITL binary: Webots' own W-FINAL-02 marks both patched candidates (`d4bf9df7...`, `202c2a8d...`) UNTRUSTED and unreconciled; none exists on this VM. Then Webots acceptance PASS with the overlay, mission pin updated to the flight commit, webots-bin pin (76f8f2f7 / 3f75a857 reconciled as benign by Webots).
2. E-D1-LIVE-01 on that binary: frame check, full readback (now incl. RTL_*), kill, freeze, stall, conflict, 10 min, all disarmed, exit 0. Webots' disarmed path is `webots/scripts/smoke_test.sh` (never arms; `run_acceptance.py run` arms).
3. A running, identity-verified worker and a stated runtime and shutdown deadline: Pushpak-Spot is unreachable and no Azure CLI or credentials exist here.
4. `/proc` reads on Pushpak-Spot and in the container.
5. The pins file, written from the authorization.
6. Accepted residual risks: LAND unproven with this code on Webots; RC mode-switch or stick input is not gated; host or simulator death takes the autopilot with it; EKF failure lands without position control.

## 5. Authorization template (first flight; do not reuse other texts)
> I authorize ONE single-UAV autonomous simulator flight, run `<RUN_ID>`, on `<worker, verified identity>`, Webots commit `<accepted sha>`, webots-bin `<sha256>`, arducopter `<sha256>`, vehicle ardupilot_iris_gimbal_0 (sysid 1) only, mission commit `<P1.2 commit>`, config/first_flight_1uav.yaml sha256 1d5540f75a31a59f521eb0118bf1210d96d7c9d02f621f2b25a586af24a8bd6b, overlay sha256 cc25b00fb05322f5a04c18927087b929b7a273a4a3cfa748689675665014662e, after E-D1-LIVE-01 passed with evidence `<sha256>`. Process death is handled by the autopilot link failsafe (LAND). I accept the residual risks in section 4.6. One attempt, no retry.
