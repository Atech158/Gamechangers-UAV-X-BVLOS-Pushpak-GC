# UAV-X Test and Evidence Register

**Written:** 2026-11-17. Labels have the same meaning as in `PUSHPAK_UAVX_COMPLETE_DEVELOPMENT_HANDOFF.md`.

**Result codes:**
- PASS
- FAIL
- PARTIAL
- NOT RUN

**Environments:**
- **MOCK:** real project code with fake vehicles or fake MAVLink.
- **UNIT:** pure logic.
- **LIVE-1:** ArduPilot SITL in the official UAVSim container on the main VM (16 vCPU, no GPU, RTF about 0.15), one UAV on the mission stack.
- **LIVE-W:** the same setup on the Spot T4 worker.
- **BENCH:** a hover benchmark script, not the mission stack.

Evidence paths are relative to `phase_reports/` unless they start with `src/`, `~` or `/`.

**A module passing its tests is not a mission succeeding.**
- No row below shows a complete autonomous rescue mission: no search, plus detection of markers and objects, plus a verified GCS report, plus a multi-UAV recovery.
- No such test has ever been run.

## 1. Automated suites (cumulative)

| Test ID | Component | Env | Procedure | Expected | Actual | Result | Evidence | Limitations |
|---|---|---|---|---|---|---|---|---|
| T-S1-P4 | Stage 1 PX4 swarm (DTN, mule, battery, arbiter, MCP) | UNIT | pytest | All pass | 33 passed | PASS (REPORTED) | `PHASE_4_TEST_AND_VALIDATION_REPORT.md` | PX4, 1000 m arena, not the competition stack |
| T-P1 | Stage 2 Phase 1 search, mesh, ArUco | UNIT | pytest, 25 new tests | All pass | 81 passed | PASS (REPORTED) | `PHASE1_SEARCH_ARCHITECTURE_REPORT.md` §5 | Search never wired into the mission |
| T-P2 | ArduPilot interface | UNIT | pytest | All pass | 85 passed | PASS (REPORTED) | `PHASE2_DOCKER_INTEGRATION_REPORT.md` §6 | — |
| T-2B | Async backend, manifest binding, return to spawn | MOCK | pytest | All pass | 112 passed, 1 xfailed | PASS | `phase_2B/PHASE_2B_IMPLEMENTATION_REPORT.md` | xfail is the legacy MAVSDK `instance_id` bug |
| T-2C | Guarded return to spawn (26 tests) | MOCK | pytest | All pass | 138 passed, 1 xfailed | PASS | `phase_2C/…`, `src/uavx/tests/test_phase2c_guarded_rts.py` | Fallback branches are mocked only |
| T-2D | Speed, timebase, failsafe matrix | MOCK | pytest | All pass | 237 passed, 1 xfailed (2D-FIX baseline) | PASS | `phase_2D/evidence/20_pytest_uavx_env.txt`, `phase_2D_FIX/evidence/00_baseline_pytest_uavx_env.txt` | — |
| T-2DF | Failsafe completion, competition limits (197 new) | MOCK | pytest | All pass | 434 passed, 1 xfailed | PASS | `phase_2D_FIX/evidence/final_regression/` | — |
| T-2E | Camera pipeline, reporting, registry, watchdog | MOCK + real-frame fixtures | pytest | All pass | 588 passed, 1 xfailed at pause; 601 at the 2F baseline | PASS | `phase_2E/evidence/pause/pytest_full_at_pause.txt`, `phase_2F/evidence/baseline/pytest_full_before_2F.txt` | Fixtures: 3 real frames (`src/uavx/tests/data/`) |
| T-2F-0 | Sysid-bound connect | MOCK | 4 tests | Pass | 605 passed, 1 xfailed | PASS | `phase_2F/evidence/pytest_full_after_2F_step0.txt` | Live effect UNKNOWN |
| T-2F-1a | Binding ≤ 6 vehicles, isolation | MOCK | 59 tests | Pass | 660 passed, 1 xfailed | PASS | `phase_2F/evidence/step_2F_1a/` | — |
| T-2F-1b | Layers, launch, landing, camera router | MOCK | 68 tests | Pass | 728 passed, 1 xfailed | PASS | `phase_2F/evidence/step_2F_1b/` | Altitude-hold error unmeasured |
| T-2F-1b2 | Short hop, diagnostics | MOCK | 12 tests | Pass | 740 passed, 1 xfailed | PASS | `phase_2F/evidence/step_2F_1b2/` | Found and fixed the bug where launch-gate failures fell through to `COMPLETED` |
| T-2F-1c0 | Deadline, SIGINT/SIGTERM, recovery confirmation | MOCK | 24 tests | Pass | 764 passed, 1 xfailed | PASS | `phase_2F/evidence/step_2F_1c0/` | — |
| T-2F-A | Telemetry log, two-source check | MOCK / synthetic packets | Tests | Pass | 799 passed, 1 xfailed | PASS | `phase_2F/evidence/step_2F_1c_A/` | — |
| T-2F-B | Interruptible climb | MOCK + 16 mutations | Tests + mutation run | Mutations detected | 833 passed, 1 xfailed; 16/16 mutations | PASS | `phase_2F/evidence/step_2F_1c_B/mutation_results.txt` | 7 mutations caught by only one test |
| T-2F-C | Battery-aware landing | MOCK + 17 mutations | As above | — | 933 passed, 1 xfailed; 17/17 | PASS | `phase_2F/evidence/step_2F_1c_C/` | — |
| T-2F-D | Dispatch gate, ledger, emergency vs scheduled | MOCK + 21 mutations | As above | — | 1018 passed, 1 xfailed; 21/21 | PASS | `phase_2F/evidence/step_2F_1c_D/` | D-B1 and D-B3 remain open |
| T-2F-E | Recovery supervisor, liveness | MOCK + 13 mutations | As above | — | 1068 passed, 1 xfailed; 13/13 | PASS | `phase_2F/evidence/step_2F_1c_E/` | Mission crash still unsolved |
| T-NOW | Full regression | MOCK | Test command (inventory §1) | 1068 + 1 xfail | **1068 passed, 1 xfailed in 492 s** | PASS (VERIFIED 2026-11-17) | This session's output | — |
| T-RB5 | Runbook rev 5 consistency | Static | 17 checks: shell syntax, console patterns, checksums | All OK | All OK | PASS | `phase_2F/evidence/runbook_rev5_validation/01_verification.txt` | Documentation only |

## 2. Live simulator tests

| Test ID | Component | Env | Procedure | Expected | Actual | Result | Evidence | Limitations |
|---|---|---|---|---|---|---|---|---|
| L-P2-D | Single-UAV flight (Phase 2 Milestone D) | Container, 1 UAV | `scripts/single_uav_flight.py` | Take off, transit, return, land | Reported 9.34 m takeoff, transits within 1.4–1.6 m, landed and disarmed | PASS (REPORTED) | `PHASE2_DOCKER_INTEGRATION_REPORT.md` §4 | The arming explanation in that report is wrong (see L-2D-1). No raw log located |
| L-2C-A | Connect and telemetry | LIVE-1 | Stage A | sysid verified, GPS fix | sysid 1, FIX_6/10 | PASS | `phase_2C/evidence/02–05_*` | — |
| L-2C-B | Arm, hover, return | LIVE-1 | Stage B, 3 attempts | Hover, land at spawn | Attempts 1–2 failed (arming refused; wall timeouts). Attempt 3: 13.55 m, 0.00 m drift, landed 0.01 m from spawn | PASS on attempt 3 | `phase_2C/evidence/07, 11, 15_*` | Arming needed a runtime parameter fix |
| L-2C-C | Two-waypoint mission | LIVE-1 | Stage C | Waypoints reached, landed at spawn | `ALL_POIS_COMPLETED`; 0.04/0.09 m; landed 0.01 m. 59 samples over 5 m/s (peak 10.004) | PARTIAL (speed failed) | `phase_2C/evidence/18_stageC_orchestrated_mission.txt`, `19_tlog_rtl_audit.txt` | — |
| L-2C-RTL | No native RTL | LIVE-1 | tlog audit (48,462 msgs) | Never RTL | Never | PASS | `phase_2C/evidence/19_tlog_rtl_audit.txt` | — |
| L-2D-1 | Speed and arming, session 1 | LIVE-1 | Same mission, official parm | ≤ 5 m/s; arms first time | Peak 4.959, 0/372 over; armed first time | PASS | `phase_2D/evidence/06, 08_*` | — |
| L-2D-2 | Operator takeover | LIVE-1 | `mode land` mid-mission | Mission ends, no further commands | Respected | PASS | `phase_2D/evidence/13–17_*` | — |
| L-2DF-L1 | Battery warning / return | LIVE-1 | Raised threshold | Guarded return | Returned, 0.06 m from pad | PASS | `phase_2D_FIX/evidence/live/sessionA` | Threshold artificially raised |
| L-2DF-L2 | GPS off for 35 sim-s | LIVE-1 | Injection | Observe `FS_DR` | No failsafe: `FS_DR` cannot fire with `AHRS_EKF_TYPE=10` | PASS as a finding | same | Not GPS-denied flight |
| L-2DF-L3 | Companion stopped, no overlay | LIVE-1 | Stop process | Observe | Vehicle hovers indefinitely | PASS as a finding (hazard confirmed) | same | — |
| L-2DF-L4 | Not enough energy, open ground | LIVE-1 | Injection | Land in place | `LANDED_SAFE_ZONE`, 71.9 m from spawn | PASS | `…/sessionB` | — |
| L-2DF-L5 | Companion stopped, overlay ON | LIVE-1 | Stop process | Autopilot lands | Landed 5.25 sim-s later | PASS | `…/sessionB` | Lands in place, possibly over forest. Overlay kept OFF afterwards |
| L-2E-S1 | Nominal (F1) and battery (F2) on synced UAVSim | LIVE-1 | `session_e2e.sh` | Land at spawn / safe zone | F1 0.06 m; F2 `LANDED_SAFE_ZONE` | PASS | `phase_2E/evidence/live/S1/` | — |
| L-2E-S2 | Clocks across vehicles | LIVE-1, multi-vehicle | Clock probes | Agree | World clock and `time_boot_ms` agree (≈ 0.02 s); GPS time 31 s off on a late spawn | PASS | `phase_2E/evidence/live/S2`, `S2_4uav` | Not a flight-mission test |
| L-2E-S3 | Camera → ArUco → GCS (seed 1308, open-ground test scenario) | LIVE-1 | Hover mission, 171 sim-s | Detect existing markers within 10 s | 3 of 5 existing detected (2 missed); refined errors 0.16, 2.38, 11.93 m; 3 reports WITHIN_DEADLINE (≤ 0.25 s, hop model); coverage 12.5%; rc 0 | PARTIAL | `phase_2E/evidence/live/S3/08_score.txt` | Hover near supplied points, not search; latency rests on an assumed 250 kB/s; open ground, not forest |
| L-2E-S3b | Same, after fixes | LIVE-1 | Hover + return | Detections, landing | Markers 6, 8, 4, 3, 2 seen; 5 reports WITHIN_DEADLINE (console). **Stopped by the user during return; not landed; not scored** | NOT COMPLETE | `phase_2E/evidence/live/S3b/mission_console.txt` | No `08_score.txt` |
| L-2E-S3c | Landing on the final 2E code | — | — | — | — | NOT RUN | — | Carried to 2F-1c |
| B-GPU | Throughput, main VM vs T4 | LIVE-1 / LIVE-W | Same single-UAV mission (C1, G1, D1) | Measure RTF | Airborne 0.174 vs 0.761; all landed at spawn, COMPLIANT | PASS | `phase_2E/GPU_BENCHMARK_REPORT.md`, `evidence/gpu_benchmark/` | — |
| B-AFF | CPU affinity | LIVE-W | O1 vs B0 | Gain | 0.792 vs 0.691 | PASS | `phase_2E/CPU_MULTICORE_OPTIMIZATION_REPORT.md` | — |
| B-FLEET | Fleet hover 1–10 | BENCH on worker | `bench_fleet.sh` | RTF ≥ 0.20 | 1: 0.837/0.866; 2: 0.633; 4: 0.422; 6: 0.304; 8: 0.247; 10: early stop (idle 0.082) | PASS to 8 | `phase_2E/FLEET_SCALING_REPORT.md`, `evidence/fleet_scaling/runs/F*` | Hover only; not the mission stack |
| B-DART | Physics threading feasibility | BENCH + profiler | P1, P8 | Find a speed-up | None for ≤ 10 UAVs; P8 early stop; P8a lost to eviction | PASS as a finding | `phase_2E/DART_MULTITHREADING_FEASIBILITY_REPORT.md` | — |
| L-2F-1c | First live 2-UAV short hop | LIVE-W | Runbook rev 5 | — | — | **NOT RUN** (awaiting review, decisions and authorisation) | `phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | — |

## 3. Test categories never run
- Multi-UAV mission-stack flight of any kind.
- Search flight over the forest, by any strategy.
- Camera tests:
  - detection while flying, rather than hovering;
  - detection under canopy-adjacent conditions;
  - two simultaneous camera streams.
- Rescue-object detection inside the stack.
- Real radio or real inter-process GCS. The 10 s requirement on a real link.
- Live communication-failure tests. Only the companion-process stop (L3, L5) was done, with one UAV.
- Live UAV failure injection or task reassignment.
- A 10 m/s flight.
- A full 30-minute (simulated) mission.
- The official 4-vehicle scenario on the mission stack (B6).
- Native RTL (banned by design).

## 4. Key evidence for an independent reviewer
1. `phase_2E/evidence/live/S3/08_score.txt`: the only scored detection run.
2. `phase_2D_FIX/evidence/live/sessionA`, `sessionB`: the failsafe flights.
3. `phase_2D/evidence/08_session1_tlog_audit.txt`: the speed evidence from the raw tlog.
4. `phase_2E/evidence/fleet_scaling/runs/F*/ctrl/summary.json`.
5. `phase_2F/evidence/step_2F_1c_*/`: mutation results and patches.
6. `phase_2F/evidence/runbook_rev5_validation/`.
