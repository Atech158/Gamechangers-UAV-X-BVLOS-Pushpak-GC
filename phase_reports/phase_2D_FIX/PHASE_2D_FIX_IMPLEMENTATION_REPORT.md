# PUSHPAK UAV-X — Phase 2D-FIX Implementation Report
## Failsafe Completion and Official Requirements Reconciliation

| | |
|---|---|
| Dates | 2026-11-04 and 2026-11-05 (UTC), with a pause between them at the user's request |
| Repository | `/home/azureuser/uavx-project`. Uncommitted working tree: nothing committed, pushed or deleted |
| Backups | `/home/azureuser/uavx-phase2dfix-backup-20261104T180324Z/` (before any change), `/home/azureuser/uavx-phase2dfix-rev2-backup-20261105T171518Z/` (before the revised brief) |
| Evidence | `phase_reports/phase_2D_FIX/evidence/` |
| Live flights | 5, one vehicle, simulator only, each session approved by the user. No physical aircraft |
| Previous report for this phase | None existed. This is the first version, so nothing was overwritten |

**Status tags.** **VERIFIED**: checked in this phase by a live run, test or file inspection. **REPORTED**: stated by a source not independently checked. **PLANNED**. **BLOCKED**. **UNKNOWN**. Each live claim names its flight; "mock" means a scripted test with no simulator.

---

## 1. Executive summary

**Declaration: PHASE 2D-FIX PARTIALLY COMPLETE — BLOCKERS REMAIN** (full statement at the end).

**What is now true:**

- **Permanent link loss has a working autopilot-side answer, proven live but off by default.** With the optional overlay, the autopilot detected a stopped companion and landed itself 5.25 simulated seconds later, with no command from anyone (flight L5). Without the overlay, the vehicle hovers indefinitely (flight L3). Adopting it is a team decision, because the vehicle lands wherever it is, possibly in the forest.
- **`FS_DR_ENABLE=2` cannot fire in this setup.** The installed autopilot uses a simulated AHRS that never reports dead reckoning. GPS off for 35 simulated seconds caused no failsafe (L2). This closes the earlier blocker B3 for this configuration only.
- **Critical battery can no longer hold indefinitely.** The vehicle returns if it has the energy, otherwise diverts to open ground, otherwise descends in place. The last step is mock-tested only.
- **PDR with zero packets now reads N/A everywhere.** That includes the live summary from L5, which previously would have printed `1.000 (0/0 packets)`.
- **Tests: 434 passed, 1 expected failure, on both interpreters** (237 + 1 at the start). All 197 new tests are mocked.

**Findings that overturn earlier assumptions:**

1. **Enabling `FS_GCS` alone would not have worked.** It watches sysid 255, which is MAVProxy, and the companion sent no heartbeat at all. A dead companion would never have tripped it.
2. **Home is the spawn pad, not the forest centre.** Read after arming in all 5 flights, 0.01–0.06 m from spawn. This contradicts the UAVSim manual (§1). Native RTL has still never been flown, and the ban stands.
3. **5 m/s is not a competition limit.** The clarifications recommend 10 m/s. The 5 m/s governor stays as the team's verified default.
4. **The official UAVSim has moved on.** Upstream added staggered site spawning on 30 October. Our checkouts are 5 commits behind and have never run it. Every live result here is on the older release.
5. **The existing "reporting latency" metric proves nothing about the 10 s requirement** (§9). It showed 0.1 s on flights with no real detection.

**Most urgent item for the next phase:** the last site appears at 30 simulated minutes. At the measured real-time factor of about 0.15, that is roughly 3.3 hours of wall time, while the runner's default watchdog is 20 minutes of wall time. A full mission on default settings would end after about 3 simulated minutes.

---

## 2. Official requirements traceability

**Source status.** **The 29 October clarification document was not found on this machine** (searched by name and content across the project, the challenge workspace, references, Documents and Downloads). These requirements are **REPORTED** from the team's brief and flagged as not locally verified. The only official PDF found, `PUSHPAK Grand Challenge 2026_Stage 2_FAQs.pdf` (file date 23 October), is an earlier general FAQ. Requirements marked † also have independent support in UAVSim or that FAQ.

| Requirement | Kind | Current state | Status |
|---|---|---|---|
| Mission area 500 × 500 m † | Hard | `competition.py`. Live manifest reports `size_m: [500, 500]`, now checked at runtime. Legacy 1000 m constants kept for the Stage 1 path only | VERIFIED (ArduPilot path) |
| Endurance 20 min, adaptable to shorter † | Hard | Validated ceiling; shorter values accepted. Sim-time model drove live flights at 40 s and 600 s | VERIFIED |
| Speed 10 m/s recommended | Guidance | Listed as `recommended_10mps`, `validated: false`. A mission cannot select it until flown | VERIFIED (config); 10 m/s flight not attempted |
| Radio range 100 m | Hard | Validated ceiling. Enforcement in the network simulation not re-audited here | VERIFIED (config) |
| GPS and camera required | Hard | Profile rejected if either is missing. Camera not used by the flown path | VERIFIED (config) |
| Fleet size team-defined † | Team | Validated, set to 1. Upstream apron holds 24 | VERIFIED (config); multi-UAV deferred |
| POIs spawn over time † | Hard | Upstream implements it; **our checkouts do not**; mission code needs real detection (§8) | **BLOCKED** (needs sync authorization) |
| Detection to GCS within 10 s | Hard | Timing contract and rules defined. No producer exists | PLANNED; **no compliance claimed** |
| Imagery within the window | Hard | Contract requires verified evidence for a report to count | PLANNED |
| Communication may change | Hard | Link degradation policy exists; network layer not re-audited here | REPORTED (earlier phases) |
| Dynamic UAV failure injection † | Hard | `fault/fault_injector.py`, `DisturbanceType.UAV_FAILURE` exist. Not exercised on the ArduPilot path | REPORTED |
| Control panel for disturbances † | Encouraged | `dashboard/` exists; its flight endpoints were seen, a disturbance panel was not confirmed | UNKNOWN |
| Simulation may run slower or faster † | Hard | Mission logic on simulation time; live RTF 0.149–0.176 | VERIFIED |
| Docker simulation, reproducible logs | Hard | Runs in the official image; logs local. Our own stack is not yet packaged in Docker | Partly VERIFIED |
| GPS-denied and GPS noise not evaluated | Scope | GPS logic kept as a safety fallback, no further investment. L2 was used to test `FS_DR`, not GPS-denied flight | VERIFIED |

**Constraints configuration (Task 3).** `src/uavx/competition.py` holds official limits as frozen constants and guidance separately. `config/competition_constraints.yaml` holds only team choices. `config.py`'s endurance, radio and latency constants now derive from these limits with the same values. Validation lists every problem found, and it reports without commanding anything: an invalid profile cannot stop a flight, it appears in `competition_config_findings`. Flight values are unchanged (test-pinned).

**Still hard-coded (not refactored, out of scope):** `metrics_logger.py:98,371` (10.0 s latency limit), `RelayManager` default 100 m, and comments calling 5 m/s "Rule 6" in the MAVSDK and relay controller files.

---

## 3. Existing implementation compatibility

| Assumption in the code or earlier reports | Now | Status |
|---|---|---|
| "Rule 6: 5 m/s maximum" | Team limit, not official. Earlier "violations" mean over the team limit. Open item B7 (horizontal or 3D) no longer affects compliance with a rule | VERIFIED against the brief |
| "Rule 7: 1000 × 1000 m arena" | Stage 1 only. Stage 2 summary now takes the area from the manifest (250,000 m²) | VERIFIED |
| "Home is the forest centre" (manual, 2C R6, 2D B3) | Manifest passes the origin as SITL's start location, which explains the manual. Arming then moves home to the vehicle (`AP_Arming_Copter.cpp:731-733`). Live: 0.01–0.06 m from spawn across 5 flights. Session A's raw log also shows home moving 0.06 m to the vehicle's new position between flights | VERIFIED |
| Sites all present at start | True of our checkouts, false upstream | VERIFIED |
| POIs known in advance | `planner` and `disturbance_manager` hand it coordinates. Valid for test waypoints, not for the real search (§8) | VERIFIED |
| Reporting latency metric meets 10 s | Not evidence (§9) | VERIFIED |
| SITL battery cannot fall | Still true: constant 100%, 12.6 V across all flights. UAVSim's own comment says "fixed battery life duration i.e. 20 minutes", which supports the endurance model | VERIFIED / REPORTED |

---

## 4. Safety fixes and unresolved blockers

### 4.1 Failsafe priority matrix

Evaluated top to bottom; the first match decides. The order and each row are test-pinned (`test_failsafe_priority_matrix`).

| Pri | Condition | Response | Never | Evidence |
|---|---|---|---|---|
| 0 | Not armed and airborne | Nothing | Any command | Mock |
| 1 | **Heartbeat or position stale, or position not finite** (scenarios 1, 2, 6, 7) | Suspend mission targets. Companion cannot act, so autopilot state governs | Land, return, or claim recovery | **Live L3**; heartbeat-only and non-finite: mock |
| 2 | Autopilot in RTL or SMART_RTL | Critical alert, end mission as `AUTOPILOT_NATIVE_RTL`, command nothing | Fight the autopilot | Mock |
| 3 | Guarded return in progress | The return owns the vehicle; its own energy checks apply | Mission targets | **Live L1**, L3 |
| 4 | **Operator or another mode** (scenario 8) | Latched: end mission, no further commands | Override, resume | **Live 2D**; in-flight command: mock |
| 5 | Critical battery and no confirmed position | **Forced descent**, at most 3 attempts, 30 s apart | Transit, indefinite hold | Mock |
| 6 | GPS lost | One hold, no transit. ≤ 20%: land if open ground. Resume after 5 s stable | Transit on an unconfirmed position | **Live L2**; battery combination: mock |
| 7 | Battery telemetry stale | Alert, model continues; after 120 s more wall time, one guarded return | Trust a stale or invalid value | Mock |
| 8 | No navigation progress for 60 s sim | One guarded return | Retry loop | Mock |
| — | Otherwise | Continue. Temporary link degradation (5–15 s) logs only | | **Live L5** (`LINK_DEGRADED`) |

**Battery path, in `BatterySafetyMonitor` and the guarded return:**

| Scenario | Response | Evidence |
|---|---|---|
| 3. Warning (≤ 25%) | Alert only | **Live L1** (at a raised threshold) |
| 4. Low or critical, energy to return | Guarded return to the pad | **Live L1** at 94%, 0.06 m from pad; critical level: mock |
| 5. Not enough energy, on open ground | Land in place: `LANDED_SAFE_ZONE` | **Live L4**, 71.9 m from spawn |
| 5. Not enough energy, over forest, open ground reachable | Divert, then land | Mock |
| 5. Not enough energy, nothing reachable | **Forced descent**: `LANDED_EMERGENCY`, reported as not a success | Mock only |
| Failed return, holding over forest | Hold stays supervised; forced descent at 10% | Mock only |
| 6. Link lost with low battery | **Companion cannot act.** Autopilot failsafe only (overlay). On recovery the return restarts, at most 3 attempts | Mock; overlay half **live L5** |

**Priority reasoning.** Your instruction that a critical-battery vehicle must not hold indefinitely settled the earlier conflict (blocker B2): a controlled descent beats a fall. **Scoring penalties for landing off-pad are UNKNOWN.**

**Energy estimate.** Time to fly to the goal at commanded speed, climb, and descend at 0.5 m/s, plus a 2% reserve, against the 20-minute linear model. It is an estimate, not physics.

### 4.2 Defects found and fixed

Before and after, same mocked probe on both trees: `evidence/01_defect_probe_before_after.txt`.

| Defect | Before | After |
|---|---|---|
| Critical battery could hold forever after a failed return | `HOLDING_UNSAFE_TERRAIN`, no LAND | Forced descent at 10% |
| Low battery during GPS loss started a transit, contradicting the 2D matrix | Return started at sim 4.0 s and 6.0 s | No return; land if open ground, forced at critical |
| Mission end during GPS loss also started a transit | Yes | Lands instead; a return already flying continues |
| `TELEMETRY_LOST` latched: vehicle abandoned when the link returned | 1 attempt, final | Restarts once link is fresh, at most 3 |
| Heartbeat stale but position flowing: mode unknown, mission kept commanding | `CONTINUE` | `SUSPEND_GUIDANCE` |
| Relay-role targets ignored a suspension | Sent | Blocked |
| Autopilot RTL reported as an operator takeover | Yes | `AUTOPILOT_NATIVE_RTL` |
| PDR with zero packets | 1.0 in summary, 0.0 and 100% loss in relay | N/A everywhere |
| Battery monitor flipped states every tick below critical (**found live, L4**: 1,276 log lines) | Inflated counters | Stable, counted once. A completed return is now recorded |
| Emptied battery could read `COMPLIANT` (found in L4) | `COMPLIANT` | `VIOLATIONS_RECORDED`, in summary and verifier |

### 4.3 Permanent link loss (the overlay)

`config/uavsim_link_failsafe_overlay.parm`, plus opt-in `flight_backend.companion_heartbeat_sysid: 250`. Uses UAVSim's documented `param_files` mechanism (`CUSTOM_DRONES.md`, Level 2). **Not active unless a scenario lists it.**

```
MAV_GCS_SYSID 250    # FS_GCS watches only this sysid. Default 255 is MAVProxy, which would hide a dead companion
FS_GCS_ENABLE 5      # Land. Never RTL
FS_DR_ENABLE  1      # Land, if dead reckoning can ever fire
```

Trade-offs, all needing team acceptance:
- Landing in place may be over the forest. Not tested there.
- Any companion crash ends that vehicle's flight, by design.
- After an operator takes over in GUIDED, a stopped companion would still trigger LAND. Pilot-controlled modes continue (`FS_OPTIONS=16`, source-verified).
- Upstream's docs say a custom setup is "your responsibility on the final run" and its files must travel with the entry. Whether organisers accept this overlay is **UNKNOWN**.

### 4.4 Dead-reckoning and RTL investigation

Excerpts: `evidence/03_ardupilot_source_excerpts.txt`, `evidence/live/sessionB_preflight_source_check.txt`. ArduCopter V4.7.1.

| Question | Answer | Status |
|---|---|---|
| What is `FS_DR_ENABLE=2`? | Compiled-in default RTL (`Parameters.cpp:895`). No parameter file sets it | VERIFIED |
| What activates it? | Only `AHRS.has_status(DEAD_RECKONING)`, in modes needing position (`events.cpp:328-385`). In EKF3 that means wind-relative navigation with no position source | VERIFIED |
| Can it fire here? | **No, while `AHRS_EKF_TYPE=10`.** `AP_AHRS_SIM::get_filter_status` never sets the flag and position comes from the simulator. The default comes from `SIM_JSON.cpp:413` when no time sync is used | VERIFIED: source; both boot dumps; EKF flags constant `0x37f`; **L2** live |
| Can `FS_EKF_ACTION` fire here? | Not by the same reasoning (variances are always 0). L2 showed none | VERIFIED |
| Would RTL go to unsafe home? | Live home is the pad, so source indicates no. **Not flown** | VERIFIED (home); UNKNOWN (actual RTL path) |
| Allowed alternative? | `FS_DR_ENABLE=1` (Land), in the overlay. **Cannot be exercised here**: only its loaded value is checked | VERIFIED (value only) |
| Can return-to-spawn run during GPS loss? | Here, physically yes, because position stays true. Policy still refuses a new transit. With a real EKF, autopilot failsafes would take over and the procedure stops on the mode change | VERIFIED (L2 for hold); EKF case by source |
| What is outside companion control? | Everything after link loss; `FS_THR_ENABLE=1` (RC failsafe, **RTL**) | VERIFIED; RC path not observed firing, reachability UNKNOWN |

**Selected correction.** A read-only audit (`safety/failsafe_audit.py`) reads these parameters before every flight and home after arming, and reports them in the summary. If the organisers' machine used a real EKF with an unsafe home, it logs a critical finding rather than discovering that in flight. It writes no parameter.

**Residual condition.** `AHRS_EKF_TYPE=10` was observed on this machine. Whether the organisers' machine matches is **UNKNOWN** (likely, because the same plugin sets it).

### 4.5 Parameter comparison

Full output: `evidence/02_parameter_comparison.txt`.

| | Official file | Workspace file |
|---|---|---|
| sha256 | `82fca059…` (**upstream latest is identical**) | `2ce0d349…` |
| Lines added | | `INS_USE2/3 0` (twice), `INS_ENABLE_MASK 1`, `INS_ACCOFFS_* 0.001`, `INS_ACCSCAL_* 1.0` |
| Effective differences at boot | | 6 parameters: `INS_ENABLE_MASK`, `INS_USE2`, `INS_USE3`, `INS_ACCSCAL_X/Y/Z` |
| Failsafe and arming values | Same | Same. All 21 audited values match |
| Arming | Arms | Refuses (Phase 2D root cause) |

- **Who changed it:** uncommitted; file date 2026-10-23. Commands appending these lines are in the `azureuser` shell history (lines 540–581), and `PHASE2_DOCKER_INTEGRATION_REPORT.md` describes the edit. Which person or tool ran them is **UNKNOWN**.
- **Survives a clean restart?** **Yes, using the procedure, not persistently.** Sessions A and B both started fresh (`-w`) and armed without correction. The files are temporary and must be recopied each time, and the workspace's own scenarios still refuse to arm (B5). Both official and workspace files are unchanged by this phase.
- **Overlay needed?** Not for arming or dead reckoning. Only for autopilot-side link-loss protection.

### 4.6 Safety metric audit

| Check | Result |
|---|---|
| Summary speed vs raw log | Session A peak 4.976 m/s raw, flight summaries 4.96–4.98. 0 samples over 5.0. Session B 4.953 raw, 4.95 summary | 
| Native RTL | Never commanded or entered in either session (`05_tlog_audit.txt`, `06_tlog_audit.txt`) |
| Parameter writes | `WP_SPD` and, in L2 only, the injected `SIM_GPS1_ENABLE` |
| Zero-charge inconsistency | **Fixed** (§4.2) |
| L5 `COMPLIANT` reading | The companion's speed record ends at the stop. The raw log covers the rest and also shows none over the limit. Its termination reason, `SIM_CLOCK_STALLED`, is correct for a process stopped 341 s, and `rts_outcome: OPERATOR_OVERRIDE` means "another authority holds LAND" |

### 4.7 Unresolved blockers

| ID | Item | Status | Needed |
|---|---|---|---|
| **B1** | Permanent link loss. Solved technically, off by default. Official configuration still hovers indefinitely | **BLOCKED** (decision) | Team accepts land-in-place; organisers accept the overlay |
| **B8** | Checkouts 5 commits behind upstream; staggered sites never run | **BLOCKED** (authorization) | Approval to sync. **Warning:** `sync_uavsim.sh` uses `rsync --delete` and would erase the workspace's local edits and headless scenario. Record them first |
| **B9** | Original clarification document not available | **BLOCKED** | A copy in the project |
| B2 | Forced descent over forest never flown live | Mock only | Decide whether it can be tested safely; penalty UNKNOWN |
| B4 | Not live: heartbeat-only loss, non-finite position, stale battery, return timeout and escape, return retry, forced descent | Mock only | Later injection, if a safe method exists |
| B5 | Workspace parameter file still refuses to arm | Open decision | Revert or retire it |
| B6 | Official 4-vehicle count not flown | UNKNOWN | Phase 2E |
| B10 | `FS_THR_ENABLE=1` commands RTL on RC failsafe | UNKNOWN reachability | Team decision; home at pad reduces the hazard |

**No unresolved critical safety failure occurred in testing.** No claim of total-signal-loss resilience is made for the official configuration.

---

## 5. Files modified

**Modified (12).** Exact diffs: `evidence/06_phase2dfix_src.patch`, `06b_scripts.patch`, `06c_config.patch`.

| File | +/− | Change |
|---|---|---|
| `src/uavx/flight/guarded_rts.py` | +104/−8 | Energy checks, divert, forced descent, supervised final hold, finite-position check |
| `src/uavx/flight/ardupilot_async_backend.py` | +83/−5 | Audit, `forced_land()`, bounded return retry, energy-aware default policy |
| `src/uavx/safety/failsafe_policy.py` | +82/−13 | Heartbeat, invalid position, critical without position, stale-battery return |
| `src/uavx/swarm_orchestrator.py` | +73/−9 | GPS gate on the battery path, shutdown landing, relay suspension, naming, constraint findings, PDR text |
| `src/uavx/flight/ardupilot_interface.py` | +41/−1 | Opt-in heartbeat and source sysid, HOME_POSITION, read-only parameter reads |
| `src/uavx/config.py` | +15/−4 | Constants from central limits, opt-in setting |
| `src/uavx/telemetry/metrics_verifier.py` | +15/−3 | PDR from counts; zero charge blocks compliance |
| `src/uavx/telemetry/metrics_logger.py` | +13/−5 | PDR status, area text, zero-charge verdict |
| `src/uavx/safety/battery_safety_monitor.py` | +12/−0 | Critical state stable |
| `src/uavx/relay/relay_manager.py` | +7/−6 | PDR and loss `None` with no packets |
| `scripts/run_swarm_mission.py`, `scripts/run_matrix_eval.py` | +2/−1 each | PDR text |

**New (8):** `src/uavx/competition.py`, `src/uavx/reporting_contract.py`, `src/uavx/safety/failsafe_audit.py`, `src/uavx/telemetry/pdr.py`, `src/uavx/tests/test_phase2d_fix_failsafe.py`, `src/uavx/tests/test_phase2d_fix_competition.py`, `config/competition_constraints.yaml`, `config/uavsim_link_failsafe_overlay.parm`.

**Also changed:** `logs/orchestrator_execution.log`, the runner's append-only log, grew from 838,931 to 1,308,127 bytes; the original prefix is byte-identical.

**PDR.** With no packets: `packet_delivery_ratio` is `null`, `packet_delivery_status` is `UNDEFINED_NO_PACKETS`, and the text reads `N/A (no packets generated)`. Valid ratios are unchanged. The hard-coded "100% PDR" milestones now state measured values. Older saved summaries are not rewritten; the verifier corrects them when it re-reads the counts.

**Files inspected.** The Phase 2C and 2D reports and evidence; all of `flight/`, `safety/`, `telemetry/` listed above; `planner/mission_planner.py`, `disturbance/disturbance_manager.py`, `relay/relay_manager.py`; UAVSim `docs/`, `registry/backends/ardupilot/`, `uavsim/` at `ed8037a` and `a09359a`; ArduCopter `events.cpp`, `ekf_check.cpp`, `system.cpp`, `Parameters.cpp`, `defines.h`, `AP_Arming_Copter.cpp`, `mode_rtl.cpp`; libraries `AP_AHRS`, `AP_BattMonitor`, `AP_Rally`, `GCS_MAVLink`, `SITL/SIM_JSON.cpp`, `AP_NavEKF3`.

---

## 6. Tests executed

**All below are mocked or pure logic.** Outputs in `evidence/final_regression/`, final tree.

| Run | Result |
|---|---|
| Baseline, `~/uavx-env` | 237 passed, 1 xfailed |
| Final full, `~/uavx-env` | **434 passed, 1 xfailed** |
| Final full, system `python3` | **434 passed, 1 xfailed** |
| New tests only | 197 passed |
| Return-to-spawn regression | 26 passed |
| Speed governor regression | 26 passed |
| Simulation time regression | 26 passed |
| Manifest and backend selection | 36 passed, 1 xfailed |
| Failsafe policy and arbitration | 85 passed |
| Endurance, radio, configuration | 48 passed |
| PDR: zero, partial, none delivered, full | 14 passed |
| Timing contract and readiness | 29 passed |

Filtered categories overlap and are not additive. **Expected failure:** `test_legacy_mavsdk_sitl_path_still_selected`, the pre-existing `UAVConfig.instance_id` bug, unchanged.

**Required fault tests** are all covered: heartbeat timeout, connection loss, stale battery, critical battery without energy, GPS loss, failsafe mode changes, return timeout, operator takeover during an in-flight command, and recovery after a transient. Low-priority waypoints are shown unable to override emergencies at the backend latch, the arbiter and the relay path.

**Reproduce:** `PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q -rxX`

---

## 7. Live validation evidence

**Authorization.** The user approved sessions A and B. B carried eight conditions; how each was met is below. Runs are local practice archives and nothing was handed in. `ground_truth.json` and run-log contents were never opened; `review` and `replay` were not run.

**Injection methods.** `SIM_GPS1_ENABLE` typed into the MAVProxy console (ArduPilot's SITL parameter), and SIGSTOP/SIGCONT to the mission's own PID only. No network rules or other processes were touched. An independent passive monitor recorded everything and transmits nothing.

### Real-time factor

| | RTF |
|---|---|
| Session B, idle, **measured before flying** | **0.154** |
| Flight means, L1, L2, L4 | 0.149, 0.165, 0.149 |
| L3, L5 means (distorted by the deliberate process stops) | 0.176, 0.021 |
| Session A airborne, from raw log | 0.172 |

### Results

| Flight | Fault | Observed | Outcome | Peak speed |
|---|---|---|---|---|
| **L1** (A) | Battery trigger at 94%, 600 s endurance | Warning, return, LAND | `LANDED_AT_SPAWN` 0.06 m. Mission flush finished 0.5 s after the trigger, so summary reads `ALL_POIS_COMPLETED` | 4.96 |
| **L2** (A) | GPS off 35 s sim | `GPS_LOST`, hold at (-337.49, -7.27), `GPS_HOLD_EXPIRED`, restored, `GPS_RECOVERED`, resumed. EKF3 "stopped aiding", but **mode stayed GUIDED, no DR or failsafe text** | Both waypoints; `LANDED_AT_SPAWN` 0.06 m | 4.97 |
| **L3** (A) | Stop 25 s, then 75 s | `LINK_LOST`/`RECOVERED`, resumed. During 75 s, hovered at (-320.5, -0.2) in GUIDED, **no autopilot action**. `TOTAL_ISOLATION`, then one return | `RETURN_TO_SPAWN_COMPLETE`, 0.06 m | 4.98 |
| **L4** (A) | 40 s endurance | At 20%: "cannot reach the pad (needs 139.5%)", on open ground | `LANDED_SAFE_ZONE`, 71.9 m from spawn, on (-290.51, 14.76). Model hit 0% in descent, which is the short setting. Exposed the monitor and compliance defects | 4.97 |
| **L5** (B) | Overlay; stop 10 s, then left stopped | See below | **Verified autopilot failsafe** | 4.95 |

### L5: autopilot failsafe (conditions 1–8)

| # | Condition | How met |
|---|---|---|
| 1 | Verify behaviour before launch | Source check, `evidence/live/sessionB_preflight_source_check.txt`. It caught that `MAV_GCS_SYSID_HI` could turn the value into a range including MAVProxy; live value 0 means exact match. Audit now rejects the range case |
| 2 | Genuinely trigger link loss | RC override and manual control also refresh the watchdog, but only from sysid 250. None in the log. Driver gate: audit `LAND_ON_COMPANION_LOSS`, sysid 250 heartbeat seen 2.1 s earlier. MAVProxy's 255 kept running |
| 3 | Temporary overlay only | Copied to the container's `/tmp`, removed after. Official sha `82fca059…` unchanged |
| 4 | Open ground, takeover documented | Driver acted only inside the zone (x -365 to -260, within 100 m of the centreline). Takeover in `evidence/08_exact_commands.md`. Not needed |
| 5 | Once, stop on critical failure | One flight, no parameter changes. A failed simulator start before it involved no flight (§7, incidents) |
| 6 | Record everything | `live/sessionB/`: raw log, boot dump, monitor, driver, mission logs |
| 7 | Distinguish the mechanism | Table below, from the raw log, independent of the companion and driver |
| 8 | Stop if inconclusive | Conclusive |

**Attribution** (`live/sessionB/05_failsafe_attribution.txt`):

| Evidence | Value |
|---|---|
| Loaded values | `MAV_GCS_SYSID 250`, `_HI 0`, `FS_GCS_ENABLE 5`, `FS_GCS_TIMEOUT 5`, `FS_DR_ENABLE 1`, `ARMING_SKIPCHK 0` |
| Negative control | 10.1 s wall stop (about 1.5 s sim): stayed GUIDED |
| Companion heartbeat before the stop | 168 messages from sysid 250 |
| MAVProxy heartbeats after the companion stopped | **35, and they did not prevent the failsafe** |
| Last companion heartbeat to LAND | **5.25 s sim**, 35.5 s wall (timeout 5 s) |
| Autopilot text | `GCS Failsafe` at the LAND transition, `GCS Failsafe Cleared` after the companion resumed post-landing |
| **Commands after the last companion heartbeat, up to disarm** | **None** |
| Only mode command in the flight | sysid 250, GUIDED, 202 s before LAND |
| RC override or manual control | None |
| Modes | STABILIZE → GUIDED → armed → LAND (sim 51.1) → disarmed (sim 97.85) |
| Landing | (-320.00, 0.00), open ground. 0.06 m horizontal movement in descent. 46.8 s sim |
| Native RTL | Never |

**Limits of L5:** one flight, one vehicle, open ground, a stopped process rather than a network fault. It does not show landing among trees, or the 4-vehicle case.

### Process incidents

All were mine, and none affected a vehicle in flight.

1. **Unclean shutdown of session A (11-04).** My `uavsim down` omitted its required argument and failed, and my script continued to `docker stop`, killing the running simulator with the vehicle already landed and disarmed. Reported at the time, and on 11-05 the run was closed correctly (`04_down_second_attempt.txt`, 4,582 pose samples, archive sha `5bc50f22…`).
2. **Failed start of session B.** I launched 2 s after `docker start`, racing the container's plugin rebuild; Gazebo could not load its plugins. No flight. Closed cleanly and relaunched. It left one extra local archive, `…172643Z`. Wait for "Setup complete" before launching.
3. **Invalid first pre-launch check.** The scratchpad had been cleared by the restart, so the check read nothing. I discarded and reran it.
4. **Two weak checks of my own.** A probe that could not separate before from after (it exposed a real second defect when fixed), and a test that proved nothing (removed).
5. **Stale-file trap.** `mav.parm` from a previous session sits at the same path; I caught it and checked timestamps.

**Other access to disclose:** a `git fetch --dry-run` on the official checkout (changes nothing locally) and a separate clone in the scratchpad; targeted searches of `~/.bash_history` for this parameter file; reading the FAQ PDF from `~/.codex/attachments`.

**State after.** Container stopped. Official checkout clean at `ed8037a`. Three practice archives (`pushpak_practice_phase2dfix_*`) left for the team to keep or remove.

---

## 8. Dynamic POI architecture findings

**The discrepancy (VERIFIED by reading the code).** Our official checkout and workspace are at `ed8037a` (11 October), where all sites are placed at startup. Upstream `a09359a` (5 November) includes `f0d0fb8` and later:

| Upstream behaviour | Detail |
|---|---|
| Timing | 1–3 sites at start; the rest at random sim times between 30 s and 30 min; the last at exactly 30 min. Fixed in code so teams cannot tune it |
| Mechanism | New `uavsim/roi_spawner.py` polls the world clock and spawns a prop and a plate |
| Reproducible | Times derive from `roi_seed`, so judges can recompute them |
| Hidden | `appear_s` is in ground truth and `roi_schedule.json` in the run log. **Not in the public manifest.** Both are off-limits to the stack |
| Unchanged | Official parameter file, identical sha |

Manual: "An area that was empty when you flew over it may not be empty later."

**Consequences for our design:**

- **Coverage is not a one-pass problem**: the search will have to revisit areas. The strategy itself is deferred.
- **Mission length exceeds endurance**: 30 min of site appearance vs 20 min of flight, so more than one sortie or vehicle is needed. Recharge rules are **UNKNOWN**.
- **Wall time**: about 3.3 hours at RTF 0.15 for one vehicle, and likely slower with more. The default `--wall-clock-timeout` is 1200 s.
- **Team clock rule**: the spawner uses `/world/.../clock`, but manual §8 forbids us those topics, so our stack cannot time against it directly.

**Current mission code.** `MissionPlanner` holds `points_of_interest` with coordinates (`mission_planner.py:37-44`). `spawn_time_s` releases them at a set time (`swarm_orchestrator.py:1482-1500`), and `disturbance_manager.py:525-536` injects them with coordinates. **All of this assumes known positions.** It is valid for test waypoints, and it cannot be the competition path, where a position must come only from a detection. A survey is "complete" after a dwell at known coordinates, with no image involved.

**Integration changes required (PLANNED, none made):**

| # | Change | Where |
|---|---|---|
| 1 | Sync official and workspace to upstream, preserving local edits | Needs authorization (B8) |
| 2 | Re-verify arming, spawn and the bridge on the new release, with no site data read | Live session |
| 3 | Producer of `CameraObservation` from image topic and header stamp | New |
| 4 | Producer of `TargetDetection`; `perception/aruco_detector.py` exists and is constructed at `swarm_orchestrator.py:331`, flight wiring not audited | Perception |
| 5 | Planner accepts detections as the only source of new tasks; known-coordinate POIs become test-only | `mission_planner.py`, `inject_dynamic_poi` |
| 6 | Evidence storage and transfer through the 100 m relay chain, sized for image payloads | Relay, new |
| 7 | GCS process producing receipts and acknowledgements on the reference clock | New |
| 8 | Wall-clock watchdog set from mission length and measured RTF | `run_swarm_mission.py` |
| 9 | Relay layer moved off `time.time()` | `relay_manager.py` (2D open item) |

---

## 9. Detection-to-GCS timing contract

Defined in `src/uavx/reporting_contract.py`, tests in `test_phase2d_fix_competition.py`. **A contract only: no detector, evidence store or GCS link exists, and no 10-second compliance is claimed.**

**Why the existing metric cannot be used.** `RelayManager` reports `max_reporting_latency_recorded_s` from `delivered - poi_detection_epoch`. On the ArduPilot path, my Phase 2D change sets that epoch to packet creation on the wall clock, because the relay layer uses wall time. **So the 0.1 s and 0 breaches in every flight summary measure internal routing only.** They contain no detection, image or GCS. A note for readers of the summaries: do not cite that field as compliance.

### Events

| Event | Key fields | Meaning |
|---|---|---|
| `CameraObservation` | `observation_id`, `uav_id`, `camera_topic`, `observed_at`, `image_sha256` | A frame existed at this time |
| `TargetDetection` | `detection_id`, `observation_id`, `marker_id`, **`detected_at`**, `estimated_enu`, `confidence` | **Starts the clock.** Position is the vehicle's own estimate |
| `EvidenceReference` | `evidence_id`, `detection_id`, `sha256`, `uri`, `size_bytes` | The image to deliver |
| `ReportPacketCreated` | `packet_id`, `detection_id`, `evidence_id`, `created_at`, `source_uav` | Report enters the network |
| `PacketHop` | `packet_id`, `from_node`, `to_node`, `forwarded_at`, `range_m` | Each relay step, with distance for the 100 m check |
| `GcsReceipt` | `packet_id`, `detection_id`, **`received_at`**, `evidence_received`, `evidence_sha256` | **Stops the clock**, if evidence verified |
| `GcsAcknowledgement` | `packet_id`, `acked_at`, `received_by_uav_at` | A late ACK does not make a report late, but is logged |

Each time is a `SimStamp(seconds, clock, node_id)`. The schemas have no field for a site's true position or appearance time (test-pinned).

### Rules (`evaluate_report`)

| Situation | Result |
|---|---|
| Receipt with verified evidence, ≤ 10.0 s (inclusive) | `WITHIN_DEADLINE`, with latency |
| Same, > 10.0 s | `LATE` |
| Detection only, or local processing fast | `PENDING`: **never compliant** |
| No qualifying receipt and deadline passed | `LATE` |
| Report arrived without its image, or hash mismatch | `EVIDENCE_MISSING` |
| Mixed clocks, receipt before detection, non-finite, wrong evidence | `INVALID_TIMELINE`: rejected, not subtracted |

### Time reference

**`GPS_RAW_INT.time_usec`**, measured in session A (`evidence/04_time_reference_probe.txt`):

| Source | Span | Over wall | Rate |
|---|---|---|---|
| `time_boot_ms` | 451.8 s | 2,648.5 s | 0.1706 |
| `GPS_RAW_INT.time_usec` | 446.8 s | 2,615.4 s | 0.1708 |
| `SYSTEM_TIME.time_unix_usec` | 446.8 s | 2,615.4 s | 0.1708 |

GPS time therefore follows simulated time, and it is the reference your brief calls for.

**Open before this can be relied on:**
- Whether GPS time agrees between vehicles. `time_boot_ms` will not, because SITL instances start staggered. **UNKNOWN**: measure with 2+ vehicles.
- How to map image header stamps to GPS time, and the resulting offset. **UNKNOWN.**
- How the GCS obtains time, as it has no autopilot of its own. Planned: from the latest telemetry of the link it receives on. Staleness at low RTF needs measuring.
- Whether judges start the clock at detection, as your brief states, or measure from another log event; the log format needs checking. **UNKNOWN.**

---

## 10. Backward compatibility

| Area | Result | Status |
|---|---|---|
| Single-UAV mission | Waypoints and return flown on the final logic (L1, L2), including with heartbeat opt-in (L5) | VERIFIED |
| Speed governor | 0 samples over 5.0 m/s, in all 5 flights raw. Margin thin as before: 0.024 m/s at the 4.976 peak | VERIFIED |
| Flight values | Validation config unchanged. Tests pin 5.0 m/s limit, 0.2 m/s margin, 20 min | VERIFIED |
| Default connection | Without opt-in, no heartbeat and pymavlink's default identity (test-pinned). Official flights L1–L4 show no sysid 250 | VERIFIED |
| New pre-flight audit | Read-only, 12 reads, about 8 s wall observed. Cannot block a flight | VERIFIED |
| `mission_metrics.json`, datasets, outputs | Unchanged by hash and stat | VERIFIED |
| Official UAVSim | `ed8037a`, clean, `82fca059…`. Workspace `git status` and `2ce0d349…` unchanged | VERIFIED |
| Legacy MAVSDK SITL | Strict xfail and inspection only, as before | Limited |
| Summary JSON | `packet_delivery_ratio` may now be `null`, and `run_matrix_eval.py` handles that. **External readers of these files must too** | VERIFIED (in repo) |

**Changes made after the session A flights:** the battery monitor fix, the zero-charge compliance verdict, `competition.py`, the area figure and the audit's `_HI` handling. L5 flew this final code and reported the corrected area (250,000 m²) and the N/A PDR live. It did not reach critical battery, so the monitor fix and zero-charge verdict are mock-tested only.

**Saved L1–L4 summaries are left as recorded** and predate those fixes: they show 1,000,000 m², and L4 shows `COMPLIANT` beside `no_uav_zero_charge_violation: false`. That L4 pair is the inconsistency that led to the fix.

---

## 11. Rollback

```bash
B=/home/azureuser/uavx-phase2dfix-backup-20261104T180324Z
cd /home/azureuser/uavx-project
# 1) Move (do not delete) the 8 new files out of the repository
mkdir -p "$B/rolled_back"
while read f; do mkdir -p "$B/rolled_back/$(dirname "$f")"; mv "$f" "$B/rolled_back/$f"; done < "$B/phase2dfix_new_files.txt"
# 2) Restore the 12 modified files from the snapshot
tar -xf "$B/source_snapshot.tar" src/uavx/config.py src/uavx/flight/ardupilot_async_backend.py \
  src/uavx/flight/ardupilot_interface.py src/uavx/flight/guarded_rts.py src/uavx/relay/relay_manager.py \
  src/uavx/safety/battery_safety_monitor.py src/uavx/safety/failsafe_policy.py src/uavx/swarm_orchestrator.py \
  src/uavx/telemetry/metrics_logger.py src/uavx/telemetry/metrics_verifier.py \
  scripts/run_swarm_mission.py scripts/run_matrix_eval.py
# 3) Optional: restore the runner log to its pre-phase size (pure append, verified)
truncate -s 838931 logs/orchestrator_execution.log
# 4) Verify
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q   # expect 237 passed, 1 xfailed
```

To undo only the 5 November revision, use `/home/azureuser/uavx-phase2dfix-rev2-backup-20261105T171518Z/source_snapshot.tar`. No Git commands are needed. The overlay needs no rollback, because nothing official changed. Practice archives and `phase_reports/phase_2D_FIX/` can be moved out if wanted.

---

## 12. Requirements deferred to later phases

| Item | Status |
|---|---|
| Multi-UAV flight and sysid scheme for per-vehicle companions (overlay assumes one) | PLANNED |
| Search strategy, including revisiting areas | PLANNED, not selected |
| Camera pipeline, detector wiring, evidence transfer, GCS receipts | PLANNED |
| Any 10 s compliance measurement | PLANNED; needs the above |
| Faster speed profile, including the recommended 10 m/s | PLANNED; validate first (gains, waypoint accuracy, return budgets, the 100 m range geometry) |
| AI models | Not started |
| Docker packaging of our stack with reproducible logs | PLANNED |
| Disturbance panel confirmation, UAV failure injection on the ArduPilot path | PLANNED |
| Moving remaining hard-coded limits to `competition.py` | PLANNED |

---

## 13. Recommended Phase 2E scope (not started)

**Decisions needed first:**

1. **Authorize the UAVSim sync (B8)**, recording local edits first, because `sync_uavsim.sh` deletes them.
2. **Decide on the overlay (B1)**: accept land-in-place on link loss for the final run? Ask the organisers whether it is allowed.
3. **Add the 29 October document to the project (B9)** so these requirements can be checked against the original.
4. **Ask the organisers:** recharge or swap rules across the 30-minute window; the penalty for off-pad landing; how the 10 s clock is judged; whether their machine uses `AHRS_EKF_TYPE=10`; why the manual's home statement differs from observed behaviour.

**Then, in order:**

5. Re-verify the single-UAV baseline on the synced release.
6. Fix the wall-clock watchdog so a full-length mission can run.
7. Measure clocks across 2 or more vehicles to settle the time reference. This is a measurement, not multi-UAV autonomy.
8. Build the camera-to-GCS reporting path against the contract in §9, single vehicle first, and replace the misleading latency metric.
9. Only then choose the search strategy and move to multi-UAV.

Multi-UAV integration, search development and AI work were **not started** and remain out of scope until authorized.

---

## Evidence index (`phase_reports/phase_2D_FIX/evidence/`)

| Path | Contents |
|---|---|
| `00_baseline_pytest_uavx_env.txt`, `final_regression/` | Test results |
| `01_defect_probe_before_after.txt` | Defects on the old and final trees |
| `02_parameter_comparison.txt`, `03_ardupilot_source_excerpts.txt` | Parameters and provenance; autopilot source |
| `04_time_reference_probe.txt` | Clock rates |
| `05_changed_files.txt`, `06*.patch`, `07_integrity_changed_since_baseline.txt` | Exact changes and integrity |
| `08_exact_commands.md`, `pause_resume_notes_20261104.md` | Session B commands and values; pause notes |
| `live/sessionA/` | L1–L4, raw log, boot dump, monitor, audit, shutdown records |
| `live/sessionB/`, `live/sessionB_preflight_source_check.txt` | L5, pre-flight RTF, boot values, attribution, audit; the failed start |
| `live/configs/`, `live/forest_rescue_*.yaml` | Mission and scenario files used |
| `tools/` | Driver, runner, monitor, probes, attribution |

---

## Final declaration

**PHASE 2D-FIX PARTIALLY COMPLETE — BLOCKERS REMAIN**

The safety corrections, parameter and metric fixes, constraints configuration, dynamic-POI audit and timing contract are done, and the overlay's autopilot failsafe is live-verified. Not all critical safety criteria can be declared met, because:

- permanent link loss is only solved with an overlay the team has not yet accepted for the final run (**B1**);
- the official release with dynamic sites has not been integrated or run (**B8**);
- the source clarification document is not available locally (**B9**);
- forced descent and several other branches remain mock-tested only (**B2, B4**).

No critical safety failure occurred in testing. Phase 2E was not started.
