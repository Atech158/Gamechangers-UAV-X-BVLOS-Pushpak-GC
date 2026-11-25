# Phase 1.2: first one-UAV flight readiness

25 Nov 2026. **NOT READY. Nothing here has run on ArduPilot or a simulator.** Replaces sections 1, 2 and 8 of `PHASE_1_1_FIRST_FLIGHT_READINESS.md`; its procedure, abort and acceptance sections still apply.

## 1. Baseline
| Item | Value |
|---|---|
| Mission commit | `f2bf6a9fd9046127cfb68387b819a5c847a34213` (pushed) |
| Config | `config/first_flight_1uav.yaml` `f54e1fe8891d2f84ba41d09b232928c7c3206252c988b8f9d4c07436213f48db` |
| Overlay | `config/uavsim_link_failsafe_overlay.parm` `cc25b00fb05322f5a04c18927087b929b7a273a4a3cfa748689675665014662e` |
| Offline suite at that commit | 1819 passed, 0 failed, 0 skipped, 1 xfailed |
The later perception commit is not part of this baseline and must not be used for the first flight.

## 2. Flight and geometry (sysid 1, pad (-356, -15) in the 23 Nov Webots manifest)
Take off to 20 m; hold 10 sim s; 40 m east to (-316, -15); hold 20 sim s; return; land on the pad; confirm disarmed. Camera, search, relay and AI off.
Checked offline on those pads: all points inside the geofence with 20 m to its west edge, at least 66 m from the forest edge (x = -250), under 100 m from the GCS, below the 40 m ceiling. LAND in place anywhere on this route is over the open apron.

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
1. Webots acceptance PASS for a launcher that loads the overlay, with mission pin `f2bf6a9` and binary pin settled (76f8f2f7 pinned, 3f75a857 cached).
2. E-D1-LIVE-01: frame check, full readback, kill, freeze, stall, conflict, 10 min, all disarmed, exit 0.
3. `/proc` reads on Pushpak-Spot and in the container.
4. The pins file, written from the authorization.
5. Accepted residual risks: LAND unproven with this code on Webots; RC mode-switch or stick input is not gated; host or simulator death takes the autopilot with it; EKF failure lands without position control.

## 5. Authorization template (first flight; do not reuse other texts)
> I authorize ONE single-UAV autonomous simulator flight, run `<RUN_ID>`, on `<worker, verified identity>`, Webots commit `<accepted sha>`, webots-bin `<sha256>`, arducopter `<sha256>`, vehicle ardupilot_iris_gimbal_0 (sysid 1) only, mission commit f2bf6a9fd9046127cfb68387b819a5c847a34213, config/first_flight_1uav.yaml sha256 f54e1fe8891d2f84ba41d09b232928c7c3206252c988b8f9d4c07436213f48db, overlay sha256 cc25b00fb05322f5a04c18927087b929b7a273a4a3cfa748689675665014662e, after E-D1-LIVE-01 passed with evidence `<sha256>`. Process death is handled by the autopilot link failsafe (LAND). I accept the residual risks in section 4.5. One attempt, no retry.
