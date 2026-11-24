# Phase 1.1: Mission Integration Report

| | |
|---|---|
| Date | 2026-11-24 |
| Branch / base | `dev/2h-relay`, base `34f0560653800b221386219a569d80b8dd0a1bcd` (2H-6 fix verified present) |
| Commit | the commit that adds this file (local; not pushed) |
| Result | **PARTIAL.** Offline work complete. Protection after abrupt process death is **BLOCKED** (decision E-D1 and live validation) |
| Evidence class | **Mock and loopback only.** No simulator, no arming, no flight, no Azure action |

## 1. Execution path traced (both UAV counts use the hardened controller)

`run_swarm_mission.py` → `load_mission_config` → `SwarmOrchestrator.__init__` (manifest, binding, altitude plan, short hop) → `run` (signals) → `initialize` (one backend and sysid check per vehicle) → telemetry log and liveness → `_takeoff_fleet_multi` (preflight, new gates, supervised climb) → `_run_short_hop` (safety loop, command gate `_dispatch`) → `shutdown` (supervised, staggered recovery) → `_confirm_fleet_recovery` → summary.

An explicit selection (`uavsim_vehicles`) selects this path even for one vehicle. **Without it, the legacy single-UAV path runs**, which has no command gate, deadline or confirmation; do not use it for first flights. No judge-only data is read: a test makes any read of manifest `targets` fail the mission.

## 2. Bugs found and corrected

| # | Bug | Fix |
|---|---|---|
| 1 | **Any mission exception was dropped by the CLI, which printed a summary and exited 0**, leaving vehicles hovering | `run()` records the fault and runs the one existing recovery; exit 5. A fault inside recovery never starts a second one |
| 2 | An exception in climb supervision left climbs running unwatched | Those climbs are interrupted before the fault propagates |
| 3 | `--interactive` with stdin closed cancelled a flying mission | Only the mission decides when the run ends |
| 4 | A dropped SSH session (SIGHUP) killed the process in flight | Handled like SIGINT; still ignored under `nohup` |
| 5 | **The 20 m separation rule was never evaluated on the fleet path** | Measured every tick; enforcement opt-in, on in the first-flight files |
| 6 | **The existing two-UAV file flies neighbours 6 m apart** (about 7.8 m in 3D) | New two-UAV file uses sysids 1 and 6 (30 m). The old file is unchanged: **do not fly it** |
| 7 | Preflight accepted default telemetry: no check of link age, GPS, battery validity, or that the vehicle is at its pad | `strict_prearm` |
| 8 | The 0.50 RTF gate existed only as a Gazebo operator step | In-process, simulator-neutral gate, additional to the external one |
| 9 | The parser guessed missing names, sysids and spawn positions | Such entries are never bound |
| 10 | A parked vehicle could share the selected sysid or port | Rejected |
| 11 | A vehicle just off the ground could miss the recovery queue until its next heartbeat | Altitude also counts |
| 12 | A camera-pointing exception could end the flight; a reporting-summary exception lost the flight summary | Both contained |
| 13 | An unreadable config ended in a `NameError` | Exit 2, nothing started |

Also added: `require_link_failsafe`, which refuses to arm unless the autopilot reports it will land on loss of this process's heartbeat. It is off (E-D1). No new command path was created and no threshold was lowered.

## 3. Files

Code: `scripts/run_swarm_mission.py`, `src/uavx/swarm_orchestrator.py`, `src/uavx/flight/{fleet_safety,uavsim_adapter,uavsim_binding}.py`. New: `config/first_flight_{1,2}uav.yaml`, `src/uavx/tests/test_phase1_1_first_flight.py`, this folder. Status notes: `reports/DEFERRED_TESTS.md`, `STEP_2H_6_CONNECTIVITY_MONITOR_REPORT.md`. **No existing test was changed.**

## 4. Test results

| Run | Passed | Failed | Skipped | xfailed |
|---|---|---|---|---|
| Baseline `34f0560`, clean copy | 1463 | 0 | 0 | 1 |
| Final, run alone | **1532** | **0** | **0** | 1 |

- 69 new tests. The xfail is the known legacy MAVSDK `instance_id` bug.
- An earlier final run overlapped the baseline and gave 1519 passed, 13 skipped (tests that skip when UDP 14750/14751 are busy). The solo run has no skips.
- Fault injection: 15 mutations of the new code, 15 caught. The `nohup` refinement was added after that and has its own test.

| Requested area | Covered by |
|---|---|
| 1–3 missions, identity, routing | complete one- and two-UAV missions on the real files; manifest identity cases |
| 4 gate rejection | every new gate, both files; nothing commanded |
| 5–6 navigation, telemetry | leg timeout, refused goto, telemetry gap |
| 7 process failure | exceptions in four places; a real child process dying by `os._exit`: heartbeat stops, checker exits 2 |
| 8 return and landing | recovery confirmed, unconfirmed, fault in recovery |
| 9 camera, reporting | item 12 |
| 10 separation, geofence | pads, legs, in flight |
| 11 cleanup, evidence | telemetry log, liveness, summary |

**Not established offline:** that ArduPilot lands when the heartbeat stops; any link, RTF or flight behaviour; Webots telemetry timing; landing accuracy.

## 5. Readiness

| | Status |
|---|---|
| One UAV | **Software ready for an authorized first test**, once the Webots gates pass and the decisions are made. Not flight-proven |
| Two UAVs | **Offline ready, not cleared.** Needs a passed one-UAV flight, a scenario with at least six vehicles, and the separation decision |
| Simulator | Depends on the Webots workstream. Webots marks `ready` after start-up (INT-02's saved manifest shows `false`), so the mission must read the final manifest |

## 6. Remaining blockers and limits

1. **Process death (kill, host loss, eviction): BLOCKED.** Vehicles hover; only detection exists. A frozen event loop is also undetected in-process.
2. Webots acceptance is not complete; WACC-01 stays blocked and unused.
3. Process-level faults are tested with fakes; the recovery they trigger is unproven live.
4. Search and relay files still use neighbouring pads and do not enforce 20 m. `relay_replacement` stays `none`.
5. D-B3 (pausing a descent already under way) and the limits listed in the 2F reports remain.
6. Separation uses telemetry; a vehicle with a stale position is held by the failsafe policy, not measured.

## 7. Outdated statements elsewhere

`PHASE1_CODEBASE_AUDIT.md` (untracked, not edited) calls the 2H-6 reassignment scenario broken; `34f0560` fixed it. 2H reports marked UNTESTED: their offline tests pass; they are still unflown.

## 8. Phase 1.1 acceptance criteria

| Criterion | Status |
|---|---|
| Real controller flies both baselines offline | Met (mock) |
| Every mandatory gate fails closed | Met (mock) |
| No exception leaves the mission code without recovery or a non-zero exit | Met (mock) |
| No limit lowered, no existing test altered | Met |
| Full suite with no failures or skips | Met |
| Independent protection after process death | **BLOCKED** |
