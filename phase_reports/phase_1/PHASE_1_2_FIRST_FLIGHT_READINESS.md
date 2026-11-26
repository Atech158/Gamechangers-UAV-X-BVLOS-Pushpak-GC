# Phase 1.2: first one-UAV flight readiness

Revision 4, 26 Nov 2026. **P1.2 = OFFLINE COMPLETE — RUNTIME PENDING (OFFLINE_PASS_RUNTIME_PENDING).** Code and offline tests pass (full suite at the commit adding this revision, `~/uavx-env/bin/python`: 1929 passed, 1 xfailed, 0 failed, `evidence/P1.2_offline_suite_final.txt`); nothing in this file has run on ArduPilot or a simulator. W-DISARM-01, W-E-D1-01 and the simulated flight are NOT_RUN; they run on Pushpak-Spot per `~/p1.2_spot_bundle/RUNBOOK.md` on techfest-Main (outside the repo; section 6). Rev 4 adds the RTF acceptance gate (2c) and fixes the flight command (`--sim-mode sitl`, section 6). Replaces sections 1, 2 and 8 of `PHASE_1_1_FIRST_FLIGHT_READINESS.md`; its procedure, abort and acceptance sections still apply.

Phase card: `reference_original_kit/phases/mission/P1.2.md` (orchestrator package, read-only, outside the repo). Acceptance: "Disarmed SITL passes; one-UAV live logs show no separation/failsafe/RTF violations, correct camera and safe disarm."

## 1. Baseline
| Item | Value |
|---|---|
| Branch | `dev/2h-relay` (local); remote `techfest/dev/2h-relay` = `f2bf6a9fd9046127cfb68387b819a5c847a34213` |
| Mission commit | the commit adding this revision; below it `4c933ce` (camera gate), `4878dd7`, `8f7c2c3` (RTL), `7c2ce19` (perception, off in first-flight files), all unpublished |
| Config | `config/first_flight_1uav.yaml` sha256 `aed957d4d0bb070f568d36630abec6058703cba3bcc1f38de3e72973f5b5d513` (rev 4: camera required + RTF gate; `e7ea263d...`, `1d5540f7...` and `f54e1fe8...` are void) |
| Overlay | `config/uavsim_link_failsafe_overlay.parm` `cc25b00fb05322f5a04c18927087b929b7a273a4a3cfa748689675665014662e` (unchanged; byte-identical copy in Webots RC1 `webots/params/`) |
| Two-UAV config | `config/first_flight_2uav.yaml` `faff56fd4e89d9ce835d3536fb5d86878d318916aae8b34a42b69e44e1547da6` (unchanged; not authorized before one-UAV success) |

## 2. Flight profile (sysid 1, ardupilot_iris_gimbal_0)
Take off to 20 m above home; hold 10 sim s; 40 m east (world ENU converted through the reported EKF3 origin, GPS global frame); hold 20 sim s; **ArduCopter RTL** (only if armed, airborne, GUIDED and fresh HOME_POSITION within 2 m of the pad; sent once, heartbeat-confirmed, then watched); success only if disarmed, on the ground and within 2 m of the pad, **and** the vehicle's own camera stream was verified (section 2b). Search, relay and the AI detector stay off. Offline geometry check: inside the geofence, 66 m from the forest edge, under 100 m from the GCS, below the 40 m ceiling.

RTL source facts (ArduCopter 4.7.1 `dbe79216`): defaults `RTL_ALT_FINAL_M 0` (`config.h:415`), `RTL_CLIMB_MIN_M 0` (`config.h:427`), `RTL_LOIT_TIME 5000` (`config.h:439`), `RALLY_TOTAL 0` (`AP_Rally.cpp:34`). No parm file in the RC1 launch chain (iris.parm, pushpak_overlay, safety_overlay, E-D1 overlay) sets any RTL_* or RALLY_* key, so the defaults apply and pass the mission gate. This is a source reading; it must be confirmed by readback (`safety_param_probe.py` in RC1 already reads `RTL_ALT_M, RTL_ALT_FINAL_M, RTL_CLIMB_MIN_M, RTL_LOIT_TIME, RTL_ALT_TYPE, RALLY_TOTAL`).

## 2b. Camera gate (new in revision 3)
Gap found: the first-flight config had `camera_pipeline_enabled: false`, and a single vehicle's frames bypassed the identity router, so "correct camera" could not be evidenced. Change (Mission-owned files only):
- `short_hop.require_camera: true` (`fleet_safety.ShortHop`; boolean only; requires `perception.camera_pipeline_enabled: true`, else the mission refuses to start).
- With it, the one vehicle's frames go through `FleetCameraRouter` (accepted only from its own manifest topic, e.g. `/ardupilot_iris_gimbal_0/gimbal_cam/image_raw`, the topic RC1's `manifest.py` declares and its controller sends); camera health is watched from HOLD.
- After confirmed landing and disarm, `_judge_camera` records `short_hop_result.camera` (frames accepted, topic, rejections, problems). No frame accepted, any identity fault (topic mismatch / claimed by another id) or any camera gap turns `SHORT_HOP_COMPLETE` into `SHORT_HOP_CAMERA_NOT_VERIFIED` (exit 7).
- Test contract changes (deliberate, from the new requirement, not to force a pass): `test_phase1_2_first_flight.py::test_first_flight_sequence_is_the_authorized_one` asserted the camera OFF and now asserts camera on + required + detector off; `test_camera_and_reporting_failures_never_end_the_flight_or_lose_the_summary` now expects `SHORT_HOP_CAMERA_NOT_VERIFIED` (still landed, summary still written) because it disables reporting; the 1.1 harness gets a socket-free fake camera on each vehicle's own topic. New tests: verified camera, silent / swapped-topic / no-timestamp stream (not accepted, same flight commands), config validation, exit 7. Targeted run 1102 passed + 1 failed (that contract test) before the update, module rerun 71 passed after; mutations 8/8.
- Evidence only: the camera never changes a flight command (test asserts identical command sequences with and without a camera fault). The detector (`object_detection_enabled`) stays off. Camera pointing (mount command) is pre-existing behaviour whose failure is logged only.

## 2c. RTF gate (new in revision 4)
Gap found against the card ("live logs show no ... RTF violations"): RTF was gated only before arming (`min_prearm_rtf 0.50` over 15 s). In flight the mission recorded `rtf_min/mean/max` but judged nothing, and RC1's `rtf_monitor.py` only reports. Change (Mission-owned files only):
- `short_hop.min_rtf: 0.50`, `short_hop.low_rtf_hold_wall_s: 15.0` in `first_flight_1uav.yaml` (RC1 `acceptance/config.json` `rtf_gate`: threshold 0.50, hold 15 s). `ShortHop` validates 0 <= min_rtf <= 1 (0 = off, the default) and a positive finite hold.
- `MissionClock` (timebase.py) gains an optional `low_rtf_floor`; when set, each completed RTF window (3 wall s) below it extends the current low run, a window at or above it ends the run; a window without simulated progress counts as low. Records `low_rtf_windows` and `low_rtf_longest_wall_s`. Off by default: no other mission changes.
- The floor is set at HOLD; the hop safety loop updates the clock every tick through RTL recovery. After confirmed landing and disarm, `_judge_rtf` records `short_hop_result.rtf`; a run of `>= 15 s` below 0.50, or no measured window, turns `SHORT_HOP_COMPLETE` into `SHORT_HOP_RTF_NOT_VERIFIED` (**exit 8**). Evidence only: identical flight commands (tested). Takeoff (before HOLD) is covered by the pre-arm gate and the RC1 monitor, not by this verdict.
- Tests (`test_phase1_1_first_flight.py`): clock records only the longest continuous low run; verified flight; sustained slow flight is not accepted but flies the same and lands; validation; exit 8. Harness: the real clock with a 0.05 s window (a test flight lasts about 1 s). Config-delta contract test now names the two new keys (deliberate). Mutations 6/6 caught.

## 3. Gates (all fail closed; see `PHASE_1_2_E_D1_STATUS.md` section 3)
Identity and spawn consistency; fresh telemetry, GPS, battery >= 60 %; EKF3 world frame vs raw GPS; failsafe parameters + disarmed drill + impostor of sysid 250; RTL parameters; RTF >= 0.50 over 15 s; flight pins (commit, files, running binaries, SITL's last overlay); camera topic attributable to the vehicle; no ground-truth reads; supervised recovery with exit codes 3/4/5/6/7/8.

## 4. Simulator provenance (checked read-only on techfest-Main, 26 Nov 18:00 UTC)
| Item | Finding | Grade |
|---|---|---|
| Webots RC1 tag `webots-release-rc1` | `58f5c5cf96d47bff6fece58d1291815464ce4b03` in this repo; worktree `/home/azureuser/uavx-webots-wfinal02` clean at it | VERIFIED |
| Accepted SITL `202c2a8d9e2ee2f5be33a7fc72cdb9d3d8b44bcceeea3c38c836e319065b2ae7` | present **on this VM**: `/home/azureuser/pushpak_webots_work/ardupilot_build_patched/arducopter` (5,647,448 B, 2026-11-26 11:07 UTC, ELF x86-64, BuildID `aa73006c...`) and its build output `ardupilot_patched/build/sitl/bin/arducopter` (same hash). Source tree at `dbe792162d06cab66c3475fd5556bf7a120f119e` (Copter-4.7.1) with one modified file, `libraries/SITL/SIM_Webots_Python.cpp`; its +/- lines are identical to RC1's `webots/patches/ardupilot_sim_webots_python_last_wall_time.patch` | VERIFIED on this VM; NOT verified on Pushpak-Spot (stopped) |
| Unpatched build | `ardupilot_build/arducopter` = `bc446d009e11b79df2b1c86138a47f1c34932189eed56aaa3b32795188445032` | VERIFIED |
| **Launcher default** | RC1 `webots/scripts/common.sh` defaults `AP_BIN` to the **unpatched** `ardupilot_build/arducopter` (`bc446d00...`). The release-accepted `202c2a8d...` is used only with `PUSHPAK_AP_BIN=$WORK/ardupilot_build_patched/arducopter`. A smoke run without the override does not test the accepted binary | VERIFIED (Webots-owned; not changed) |
| RC1 `webots/acceptance/config.json` | sha256 `2904f3c8e5b44d51717fc5d7e275fa25d18c29fbf02f5d0672a18f34b3bb6746`; `mission_commit: "00f40c9"` (stale), `companion_sysid: 245` | VERIFIED |
| RC1 mission code | `webots_mission_preflight.py` inserts the RC1 worktree's own `src/` on `sys.path`, so W-DISARM-01 exercises the mission code bundled in RC1, not this commit. The flight must run from the P1.2 commit | VERIFIED (source) |
| Smoke script | `webots/scripts/smoke_test.sh` sends no arm/mode/guidance command (up, passive MAVLink + camera evidence, preflight, clock sync, read-only probe, down); requires the E-D1 overlay in the effective list; fails on containers left | VERIFIED (source reading, not run) |
| Image `pushpak/webots-integration:R2025a` | id `sha256:1377bc3f1c543e1cbbf0b2d09fd00f455f9d2f9baa1e9e13df58ff207e70792a`; `usr/local/webots/bin/webots-bin` inside it `1445efb2820d151dee40b79ef4128dca7e4a75e02630b49354e557c7e35e66eb` (hashed from `docker save`, no container run). RC1 `webots_bin_sha256 76f8f2f7...` pins the native binary of `run_acceptance.py`, not used by smoke/up | VERIFIED |
| Resources here | 16 CPU, 62 GiB RAM, 69 GiB free: meets RC1 minimums (8 CPU, 16 GiB, 10 GiB) | VERIFIED |

## 5. Runtime status
| Stage | Status |
|---|---|
| W-DISARM-01 (disarmed smoke) | NOT_RUN. Host: Pushpak-Spot (owner standing authorization for P1.2 runtime; simulator install by another worker) |
| W-E-D1-01 (disarmed heartbeat loss + readbacks + 4c933ce-line mission preflight) | NOT_RUN: after W-DISARM-01 |
| Simulated first flight | NOT_RUN: after both |

## 6. Exact commands
Authoritative, copy-pasteable procedure: **`/home/azureuser/p1.2_spot_bundle/RUNBOOK.md`** on techfest-Main (transfer bundle with SHA256SUMS: mission+RC1 git bundle, SITL 202c2a8d, image tarball, ArduPilot source, wheels, `env.sh` gate `p12_gate`, `make_pins.sh`, `preflight_with_mission.py`). It supersedes revision 3 of this section, whose flight command lacked `--sim-mode sitl` (without it the ardupilot backend does not fly and the ground-truth audit hook is not installed). Summary:
1. Inventory (read-only), transfer, `sha256sum -c`, `p12_gate` (arducopter 202c2a8d, clean RC1 58f5c5cf, clean mission commit, overlay cc25b00f in both, config hash, image id, nothing running).
2. W-DISARM-01: `cd $W && p12_gate && webots/scripts/smoke_test.sh 1` with `PUSHPAK_AP_BIN` = the 202c2a8d copy (set by `env.sh`); never `run_acceptance.py`. PASS = exit 0, `smoke_summary.json` all zero, `ed1_overlay_effective: true`, never armed, `/proc` shows only 202c2a8d.
3. W-E-D1-01 on a fresh `up.sh 1`: `frame_check.py`, `effective_failsafe_readback.py` before/after, `safety_param_probe.py --extra-params SYSID_THISMAV,...`, mission preflight of this commit via `preflight_with_mission.py`, `scripts/verify_link_failsafe.py`, then `down.sh`.
4. Flight, after 2 and 3 PASS, on a fresh `up.sh 1`, pins from `make_pins.sh`:
   `$PYTHON scripts/run_swarm_mission.py --config config/first_flight_1uav.yaml --sim-mode sitl --flight-backend ardupilot --uavsim-manifest $MAN --flight-pins <pins> --log-dir <dir>`
   Exit 0 = candidate PASS (also `recovery_status CONFIRMED_LANDED_DISARMED`, return `RTL / LANDED_AT_SPAWN`, `short_hop_result.camera.*.verified` and `short_hop_result.rtf.verified` true, no separation/geofence/failsafe event); 2 refused before arming; 4 operator intervention; 6 return not verified; 7 camera not verified; 8 RTF not verified; 3/5 vehicle may be airborne: do not stop the simulator. Emergency stop: one SIGINT to the mission (supervised recovery); never SIGKILL; E-D1 LAND is the backstop.

## 7. Missing before any authorization
1. Owner decision on publication (section 9) and Webots pin update from `00f40c9` to the published P1.2 commit, as a new versioned integration artifact (RC1 stays frozen).
2. W-DISARM-01 and W-E-D1-01 PASS with evidence, on the accepted binary (with the `PUSHPAK_AP_BIN` override).
3. A run-specific authorization naming the worker, its shutdown deadline and the hashes below.
4. `/proc` reads of the running SITL from the mission process on that worker (flight pins); the pins file written from the authorization.
5. Accepted residual risks: LAND unproven with this code on Webots; RC input not gated; host or simulator death takes the autopilot with it; EKF failure lands without position control.

## 8. Authorization template (first flight; do not reuse other texts)
> I authorize ONE single-UAV autonomous simulator flight, run `<RUN_ID>`, on `<worker, verified identity>`, shutdown by `<UTC>`, Webots commit 58f5c5cf96d47bff6fece58d1291815464ce4b03 (RC1, unmodified), webots-bin 1445efb2820d151dee40b79ef4128dca7e4a75e02630b49354e557c7e35e66eb (image 1377bc3f), arducopter sha256 202c2a8d9e2ee2f5be33a7fc72cdb9d3d8b44bcceeea3c38c836e319065b2ae7 (via PUSHPAK_AP_BIN), vehicle ardupilot_iris_gimbal_0 (sysid 1) only, mission commit `<published P1.2 sha>`, config/first_flight_1uav.yaml sha256 aed957d4d0bb070f568d36630abec6058703cba3bcc1f38de3e72973f5b5d513, overlay sha256 cc25b00fb05322f5a04c18927087b929b7a273a4a3cfa748689675665014662e, after W-DISARM-01 and W-E-D1-01 passed with evidence `<sha256s>`. I accept the residual risks in section 7.5. One attempt, no retry.

## 9. Publication (owner decision; nothing pushed)
Proposed branch `integration/p1-2-first-flight-rtl` (new, so `dev/2h-relay` is not repointed at the perception commit without review):
```
git -C /home/azureuser/uavx-project fetch techfest
git -C /home/azureuser/uavx-project merge-base --is-ancestor techfest/dev/2h-relay <P1.2 sha>   # must succeed
git -C /home/azureuser/uavx-project ls-remote techfest refs/heads/integration/p1-2-first-flight-rtl  # must be empty
git -C /home/azureuser/uavx-project push techfest <P1.2 sha>:refs/heads/integration/p1-2-first-flight-rtl
git -C /home/azureuser/uavx-project ls-remote techfest refs/heads/integration/p1-2-first-flight-rtl  # must print <P1.2 sha>
```
No force, no main. The untracked self-symlink `uavx-project`, `PHASE1_CODEBASE_AUDIT.md`, the `.ppm` and the modified `CURRENT_RUN_ID` are not in any commit.
