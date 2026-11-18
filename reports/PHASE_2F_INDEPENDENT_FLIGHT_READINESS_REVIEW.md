# Phase 2F: Independent Flight Readiness Review, First Two-UAV Simulator Flight (2F-1c)

| | |
|---|---|
| Date | 2026-11-18 |
| Reviewed | `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` revision 5; `RUNBOOK_2F_1C_REVISION_NOTES.md`; `PAUSE_CHECKPOINT.md`; `STEP_2F_1C0_SAFETY_REPORT.md`, `STEP_2F_1C_{A,B,C,D,E}_REPORT.md`; the current flight code; the embedded runbook tools |
| Environment | `techfest-Main`, Python 3.14.4 (`~/uavx-env`), repository `run-env` @ `5378402` (uncommitted working tree) |
| Method | Read-only. Documents and code were read; checksums computed; runbook shell blocks syntax-checked in a scratch copy; offline (mocked) suite re-run. No simulator, worker, SSH, Docker, Azure or flight action. Nothing modified except this new file |
| Labels | VERIFIED (by this review), REPORTED (from earlier documents, not re-checked), PLANNED, BLOCKED, UNKNOWN. **UNKNOWN is never PASS. Mocked tests do not prove live safety** |

## Recommendation: **NO-GO** for the first two-UAV simulator flight

The runbook's own §0 preconditions are not met:
- the §19 decisions are unanswered;
- the disarmed SITL validation (Appendix A) has never been run;
- there is no separate live authorization.

Every flight safeguard added in steps B–E (and 2F-1c0) has been exercised only against fake vehicles. This review also found four procedure defects (§5, R1–R4) that should be corrected in a runbook revision before any armed run.

**The engineering work itself is in good order**:
- checksums are consistent with the step records;
- the offline suite reproduces;
- the AI work has not touched the flight baseline;
- the runbook is fail-closed throughout.

The NO-GO is about missing *live* evidence and unanswered decisions, not a known code defect.

**Shortest path to GO** (each step needs its own approval):
1. The user answers E-D1 to E-D5 and the carried items (§4).
2. Runbook revision 6 fixes R1–R4. Documentation only.
3. Appendix A, the disarmed SITL validation, is run under its own authorization and passes.
4. A short re-review of revision 6 against the Appendix A results.
5. Separate authorization of 2F-1c.

## 1. Blockers (each must be cleared before GO)

| # | Blocker | Evidence | Status |
|---|---|---|---|
| B1 | **Disarmed SITL validation (Appendix A) not performed.** It is an explicit §0 precondition. Without it, the following stay UNVERIFIED: the probe, the cleanup gate, EXTENDED_SYS_STATE on extra_out, the real stream rates, battery reporting (`-1` or valid), the tlog location, and the tmux command path | No `phase_reports/phase_2F/evidence/live/` directory exists. No Appendix A report exists. Runbook §18.1: "Disarmed SITL: **None**". Checkpoint: "No live multi-UAV flight yet" | VERIFIED (absence) |
| B2 | **Open decisions E-D1 to E-D5 unanswered** (§4 of this review). §0 requires them answered | Runbook §19: "None of these is decided" | VERIFIED |
| B3 | **No separate user authorization for 2F-1c live** | §0 checkbox. No authorization recorded in the checkpoint | VERIFIED |
| B4 | **All step 2F-1c0 and B–E safeguards are mock-only**: climb interruption, battery queue, command gate, emergency pause, recovery supervisor, strict confirmation, exit 3/4, liveness | Runbook §16, §18.1; step reports. 269 new mocked cases; 0 SITL; 0 flight | VERIFIED (by document and test inventory) |
| B5 | **EXTENDED_SYS_STATE availability on extra_out is UNKNOWN.** Both cleanup gates require it. If it is absent after takeoff, **no cleanup can ever be permitted** | Runbook §7 condition 1, §16; `cleanup_gate.sh` final probe step | UNKNOWN. Cleared only by B1 |
| B6 | **Review findings R1–R4** (§5) need a runbook revision | This review | VERIFIED |
| B7 | **Worker readiness UNKNOWN.** `pushpak-spot` was deallocated, as recorded in the migration-audit brief (REPORTED). Its source, `uavx-env`, pymavlink and `04_start_gpu_container.sh` have not been seen since the move to `techfest-Main`. SSH reachability from the new VM was not tested: this review is read-only and must not start Azure resources | `~/.ssh/config` has a `Host pushpak-spot` entry whose HostName is a **literal IPv4 address**. A Spot VM that is deallocated and restarted can receive a different public IP unless the IP is static (UNKNOWN). Host-key checking should catch a wrong host | UNKNOWN |

**Not a flight-safety blocker, but recommended first:** the backup gate failed (`reports/AI_INTEGRATION_BACKUP_GATE.md`). The flight code exists only on this VM and, stale, on the worker. A live run does not change code. The risk is to the programme, not to the vehicles.

## 2. What was verified in this review

### 2.1 Offline tests (re-run today)

| Item | Result |
|---|---|
| Command | `PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q` (repository root) |
| Result | **1068 passed, 1 xfailed**, rc 0, 491.6 s. Run 2026-11-18 17:35:51–17:44:17 UTC. The xfail is the known legacy MAVSDK `instance_id` case |
| Expected (runbook §0) | 1068 passed, 1 xfailed |
| Repository unchanged by the run | Yes. The sha256 of all 1,655 files outside `.git/` and `reports/` is identical before and after the run; tracked-file entries still 39 |

This is **mocked evidence only**: fake vehicles and mocked MAVLink. It shows the logic. It says nothing about timing, link behaviour or autopilot reactions.

### 2.2 Checksums

| Check | Result | Status |
|---|---|---|
| `sha256sum -c evidence/step_2F_1c_E/SHA256SUMS_after_2F_1c_E` | 10/10 OK, rc 0 | VERIFIED |
| The 11 runbook §0 files | Each matches its last recording step: `swarm_orchestrator.py` `29609949…`, `fleet_safety.py` `3fd3315b…`, `recovery_supervisor.py` `2f2288df…`, `check_mission_liveness.py` `116ba77a…` (step E); `ardupilot_interface.py` `5006e9f3…`, `command_delivery.py` `86bc6cdf…`, `failsafe_policy.py` `c15f9177…` (step D); `run_swarm_mission.py` `20c3d985…` (step C); `uavsim_2uav_short_hop.yaml` `5b918818…` (2F-1b2); `camera_router.py` `7393c207…` (2F-1b); `uavsim_binding.py` `ce031297…` (2F-1a) | VERIFIED |
| Official scenario `official_2uav.yaml` | `9ff6c3bf…f55e`, matches runbook §2 | VERIFIED |
| Official parm | `82fca059…26282f`, matches | VERIFIED |
| `affinity_keeper.sh` | `43bbb45a…c08b1e`, matches §2 | VERIFIED |
| Companion-loss overlay | `a2972bed…34214`, mtime 2026-11-04, unchanged. **DISABLED**; not referenced by any runbook step | VERIFIED |
| Embedded `vehicle_probe.py` (extracted from the runbook) | `893764dd…aae92`, matches revisions 4 and 5. Compiles under `python -I` | VERIFIED |
| Embedded `cleanup_gate.sh` | `5c772201…c604b`, matches revisions 4 and 5 | VERIFIED |
| Runbook shell blocks | 22 of 22 pass `bash -n` (scratch copy) | VERIFIED (syntax only) |
| Console strings the runbook and gate rely on | All 18 checked strings exist in non-test source, including the never-armed gate's `Speed limit configured`, `takeoff refused` and its five pre-takeoff stop lines, `Recovery confirmed: every vehicle landed and disarmed.` and `Summary JSON Log:` | VERIFIED (code) |
| Git | HEAD `5378402`; 39 tracked-file entries (14 M, 25 D), unchanged from the earlier audits | VERIFIED |

### 2.3 Effect of the AI integration work on the flight baseline: **none**

- AI-Integration-1 stopped at its backup gate and modified no code (`reports/AI_INTEGRATION_IMPLEMENTATION_REPORT.md`).
- **Independently verified today:** all 1,655 files outside `.git/` and `reports/` are byte-identical to the 10:10 UTC manifest (`reports/backup_manifest_20261118/uavx_project_all_files.sha256`), with no additions and no removals.
- That manifest was in turn identical to the migration audit's post-test snapshot.
- `src/uavx/perception/objects/` does not exist.
- No file in `src/`, `scripts/` or `config/` references `ultralytics`, `torch`, `onnxruntime` or `ObjectDetector`.
- Cameras are OFF in 2F-1c in any case.
- The planned AI design matters for the flight loop later: inference must run off the event loop that hosts the 0.5 s safety tick. That is design-critical for 2F-1d, not for 2F-1c.

### 2.4 Disarmed SITL validation: **not performed** (see B1)

## 3. Safeguard review

Each safeguard below is labelled with its evidence class:
- **code** means read in the source by this review;
- **mock** means covered by mocked tests (REPORTED by the step reports; suite re-run today);
- **live** means exercised against a simulator.

**Live is "none" for every row.**

| Area | Safeguard | Evidence | Assessment |
|---|---|---|---|
| Preflight | `fleet_preflight` checks: sysids, unique identities, pads ≥ 2.7 m apart, layers 20 and 25 m below the ceiling, pads inside the geofence, battery ≥ 60 %, not armed, recovery to its own pad. Any failure: no takeoff | code (`fleet_safety.py` 670–690), mock | Fail-closed. **Observation O1:** the battery test uses `battery_percentage` with no age check. A stale reading could pass preflight. A value of `-1`, None or NaN fails (it is below 60 or non-finite), which is safe. Low risk in SITL |
| Preflight (runbook) | §0 suite and sha checks; §2 asset sha; §5 in-container sha before T0; §6 affinity; §7 identity assertions and the independent probe (landed and disarmed, no foreign sysid, positions within 2 m of the pads) | code (tools), local | Strong and fail-closed. §7 depends on EXTENDED_SYS_STATE (B5) |
| Identity | Backends bind to their own sysid and component 1, drop foreign telemetry, accept HEARTBEAT and COMMAND_ACK from component 1 only. Probe binds the extra_out ports exclusively (no `SO_REUSEADDR`) | code, mock, local | Good. Command isolation in §15.2 needs tlogs, whose location is UNKNOWN; without them isolation is UNKNOWN, which fails, as the runbook states |
| Separation | Layers 20 and 25 m. Release only when both are at layer ±1.5 m. One released descent at a time. Priority changes need fresh positions and a conflict-free path (4.2 m horizontal, 3.9 m vertical) | code, mock | Sound design. The 5 m layer spacing rests on an **assumed** altitude-hold error of ≤ 1.0 m, which 2F-1c is meant to measure (§15.2). The 4.2 m components are ASSUMED |
| Altitude | Overshoot above layer + 1.5 m during the climb is a fault. Ceiling = min(geofence 40 m, backend maximum) | code, mock | Adequate for 20 and 25 m |
| Battery | LOW 20 %, CRITICAL 10 %, stale after 30 s, `-1` is UNKNOWN (never healthy). Queue reordered by tier only with fresh positions and a clear path. No pre-emption of a descent under way | code, mock | Fail-closed. How SITL reports `battery_remaining` is UNKNOWN (Appendix A step 2). If SITL reports −1, preflight refuses takeoff: a nominal-run risk, not a safety risk |
| Command delivery | `_dispatch` gate: bound sysid and component 1, HEARTBEAT ≤ 5 s, position ≤ 5 s (except LAND), owner latch. Delivery status is never better than the evidence (REQUESTED, SENT, ACKNOWLEDGED, FAILED, DELIVERY_UNKNOWN). The ledger is in `safety_timeline.commands` | code, mock | Good. Live ACK timing UNKNOWN. Two inherent race windows are reported as DELIVERY_UNKNOWN (step D) |
| Timeouts | Climb 240 s; release 240 s; leg/dwell bounds; 900 s per-vehicle recovery; 120 s confirmation; 120 s recovery stall; deadline T0+720 checked every 0.5 s, including the climb | code, mock | **Observation O2:** the deadline is anchored at T0, *before* `uavsim up` (whose timeout is 420 s). A slow bring-up leaves less flight time and may trigger a deadline stop mid-hop. That is safe (recovery has priority) but would make the nominal run a non-pass |
| Recovery stall (E-D5) | `RecoveryWatch.progress()` is stamped every 0.5 s tick inside the queue loop and inside `_recover_vehicle_monitored` (`swarm_orchestrator.py` 1009, 1273), not on physical progress | code | **A slow real-time factor does not by itself cause a false STALL.** The 120 s detects a hung or blocked loop. Limitation: the watch runs on the same asyncio loop, so a *blocked* event loop is not self-detected; only the external liveness checker (STALE after 10 s) sees it |
| Interruption | One SIGINT stops progression and runs recovery in the same loop; repeats and SIGTERM are ignored as already owned; the climb is interruptible within one tick plus up to 4 s grace | code, mock | Good. Real ArduPilot reaction to a mid-climb hold is UNKNOWN |
| Recovery | Staggered recovery; strict per-vehicle confirmation (disarmed, finite altitude ≤ 0.5 m, heartbeat and position ≤ 5 s); exit 0, 3 or 4 | code, mock | Fail-closed. Exit 3 and 4 have no cleanup path (by design) |
| Abrupt death | Nothing protects the vehicles after SIGKILL, OOM, segfault or Spot eviction. With the official parm (`FS_GCS_ENABLE 0`, `BATT_FS_*_ACT 0`) no autopilot failsafe acts; vehicles hover at their last GUIDED target | REPORTED (2D-FIX boot dump `270b75f5…`) | **Open (E-D1).** In a simulator this is a stranded-state problem, not a physical hazard. See R3 |
| Cleanup | Two fail-closed gates. Commands run only inside `if gate; then`. The gate requires an empty BLOCKED file, no mission process, the recorder stopped, a manifest, path evidence, and a fresh independent probe showing both vehicles landed and disarmed | code (extracted gate, read in full), local | Sound and conservative. Dependent on B5 |

## 4. Open decisions (verbatim from runbook §19), with options, consequences and a recommendation

The text in the "Decision (verbatim)" column is quoted exactly from §19. The recommendations are this reviewer's; **none is decided here**. Any answer that changes code or parameters needs its own approved step and tests first, and then a runbook revision (runbook §19 preamble).

### E-D1

> **E-D1** (= D-B1) | Protection after an abrupt mission-process death: **A** autopilot-native overlay (`FS_GCS_ENABLE 5` = Land, companion heartbeat; lands in place); **B** an independent watchdog process with command authority (same host, needs a lease protocol, second commander); **C** operator procedure only | **C**, plus the liveness alert. Not solved. **Overlay DISABLED** | §11 D: BLOCKED, escalate. Vehicles may hover with no supervision

| Option | Consequence |
|---|---|
| A: overlay | Autopilot lands in place if companion heartbeats stop. Protects against every abrupt death, including Spot eviction (the autopilot keeps running only while the simulator lives). **Changes vehicle parameters away from the official parm**, so competition compliance must be confirmed. Lands *in place*, possibly outside open ground or under the other vehicle. Needs its own validation; standing rule: overlay stays DISABLED until approved |
| B: watchdog | A second commander. Needs a lease protocol to prevent two processes commanding one vehicle. On the same host, so useless against host loss. Largest new code and risk |
| C: operator only (current) | No new code. A dead mission leaves vehicles hovering until an operator decision; manual LAND is BLOCKED, so the only end state today is "escalate" |

**Recommendation:** keep **C** for the first *simulator* flight, together with R3 (a pre-approved simulator-only termination rule) and E-D4 (a visible liveness pane). Evaluate **A** as its own approved, per-vehicle SITL step before any real hardware. Do not pursue B.

### E-D2

> **E-D2** | Should one vehicle's safety event let the others **continue** their mission instead of stopping fleet progression? | Fleet progression stops; all vehicles are recovered (conservative) | §9 safety-event table

| Option | Consequence |
|---|---|
| Stop the fleet (current) | Simplest. Any one fault ends the hop for both, so mission time is lost. Link-lost, GPS and operator takeover already isolate only that vehicle (§9) |
| Continue the others | More mission throughput. Needs new logic, tests and separation reasoning around a degraded vehicle |

**Recommendation:** keep the current conservative behaviour for 2F-1c. Revisit only for competition search missions, after live data.

### E-D3

> **E-D3** | Should the supervisor **automatically restart** recovery after a FAULT or STALL? | No automatic restart; operator | §10 supervisor row: record, expect exit 3 or 4, escalate

| Option | Consequence |
|---|---|
| No restart (current) | A fault leaves vehicles holding their last command and needs a human (exit 3 or 4) |
| Automatic restart | Could recover more often, but re-enters a loop that has just failed. Restart is tested to skip landed vehicles (mock). Needs a restart limit and new tests |

**Recommendation:** keep **no automatic restart** for 2F-1c. A FAULT or STALL in the first live run is itself the most valuable finding.

### E-D4

> **E-D4** | Should anything run `check_mission_liveness.py` **automatically** (cron, operator console), and with what alert path? | Not wired; manual (§12) | Operator runs it by hand

| Option | Consequence |
|---|---|
| Manual (current) | Depends on the operator remembering. A STALE state may go unseen |
| Operator-console pane (for example a `watch -n 5` loop in a dedicated tmux pane) | Read-only. No mission code change. A runbook revision only. Same host as the mission, so it does not survive host loss |
| Cron or remote alerting | Needs the liveness file to be replicated off-host to survive eviction. More work |

**Recommendation:** an **operator-console pane** in runbook revision 6 (documentation only). Defer remote alerting.

### E-D5

> **E-D5** | Is `recovery_stall_wall_s` = 120 s right at the slowest real-time factor? | 120 s; review with live timing | Appendix B

| Option | Consequence |
|---|---|
| Keep 120 s | Progress is stamped every loop tick (§3), not on physical progress, so a slow RTF should not cause a false STALL. It detects a hung loop within 2 minutes |
| Change it | No live data yet to justify a different value |

**Recommendation:** keep **120 s** for 2F-1c. Record `recovery_supervisor.steps` and the time between progress stamps in the first live run, and revisit then.

### Carried items (not E decisions; also unresolved)

| Item | Recommendation |
|---|---|
| D-B3: a descent under way cannot be paused for a new emergency | Accept as a documented 2F-1c limit (detected and flagged) |
| Manual LAND BLOCKED: options (a) periodic positions in the hop and recovery paths (step A added a CSV but it is not wired to the gate); (b) a tlog reader; (c) accept the probe as a single source after Appendix A | Accept "no manual LAND" for the first *simulator* flight. Decide (a) or (c) before real hardware |
| Exit 4 cleanup has no gate path | Covered by R3 |
| Appendix B freshness thresholds for manual decisions | Approve after Appendix A measures the real stream rates |

## 5. Unsafe or unverifiable manual steps found by this review

| # | Step | Problem | Severity | Recommended fix (runbook revision 6; documentation only) |
|---|---|---|---|---|
| **R1** | §4: `bash $W/bench/scripts/04_start_gpu_container.sh`. The repository copy (`phase_reports/phase_2E/evidence/gpu_benchmark/scripts/`) begins with an unconditional `docker rm -f meity_uav_challenge` | Run while an earlier run's simulator is still up (for example a BLOCKED or exit-3 run kept running for escalation), it would **destroy a simulator with vehicles possibly airborne**. That contradicts operator responsibility 1. The "zero simulator processes" check comes *after* the script. The worker copy of the script is not sha-checked (UNKNOWN whether it equals the repository copy) | HIGH (procedure) | Before §4: require that no earlier `$RUN` has a non-empty `BLOCKED` file or a missing `13_cleanup_done.txt`, and that `docker ps` shows no running `meity_uav_challenge` with simulator processes. Otherwise STOP. Add the script to the §2 sha list |
| **R2** | §9: "If `mission.pid` does not hold exactly one PID: … Send one SIGINT to each listed PID" | Signals processes that have not been identified. `pgrep -f` matches any process whose arguments contain the string | MEDIUM | Signal only PIDs whose `ps -o comm=,args=` shows the mission's Python with this `$RUN`; otherwise record `blocked` and escalate |
| **R3** | BLOCKED, exit 3, exit 4, a mission crash with vehicles airborne, cleanup without a manifest | The only prescribed action is "keep everything running and escalate". On a **Spot** worker, keeping it running indefinitely risks eviction, which is itself an abrupt death and loses the evidence. There is no defined end state | MEDIUM (simulator: no physical hazard; evidence and cost risk) | The user pre-decides a **simulator-only** termination rule: who may authorize, what evidence to capture first (`vehicle_probe.py state`, panes, tlogs, a copy back), and then a gated `uavsim down`. It must be explicitly marked as never applicable to real hardware |
| **R4** | Appendix A step 4: `tmux send-keys … 'mode LAND'` to MAVProxy | The only manual command path. Unverified window names and master ports. A mistyped target sends a mode change to the wrong vehicle. Vehicles are disarmed there, so the risk is low | LOW (in Appendix A); BLOCKED for flight | Keep it confined to disarmed vehicles, as written. Add a pane capture *immediately* before each send, as the step-4 precondition, not only once |
| O3 | Embedded `vehicle_probe.py gate` prints out-of-date `L1_mission_side: UNAVAILABLE` text (R5-2) | Misleading wording; the verdict (`land_permitted: false`) is correct | LOW | Already PLANNED (R5-2) |
| O4 | §15.2 per-phase altitude statistics still UNKNOWN although step A logs phases (R5-3) | Acceptance criteria are weaker than the code allows | LOW | Already PLANNED (R5-3) |

**No step in the runbook sends SIGKILL, and none bypasses a cleanup gate.** The only manual intervention allowed in flight is one SIGINT to the mission. That is conservative and correct.

## 6. GO / NO-GO summary

| Gate | State |
|---|---|
| Runbook revision 5 independently reviewed | **Done (this report)**, with findings R1–R4 open |
| §19 decisions answered | **No** (B2) |
| Offline suite at the expected count | **Yes**: 1068 passed, 1 xfailed (mocked only) |
| Flight-baseline checksums consistent | **Yes** (§2.2) |
| AI work affects the flight baseline | **No** (§2.3) |
| Disarmed SITL validation (Appendix A) | **Not performed** (B1) |
| Worker ready and reachable | **UNKNOWN** (B7) |
| Separate live authorization | **No** (B3) |
| **Recommendation** | **NO-GO** |

## 7. What this review did not do

- It did not run or contact the simulator, the worker, Docker, Azure or any vehicle.
- It did not modify any code, parameter, runbook or evidence file.
- It made no commit or push.
- It did not test SSH to the worker.
- It did not verify the worker's copies of the scripts or source.
- Mocked test results are not treated as evidence of live safety anywhere in this report.

Scratch evidence for this review (temporary, session scratchpad): `/tmp/claude-1000/-home-azureuser-uavx-project/50b8f9d5-3454-468d-9147-04d4d644877f/scratchpad/fr/` (pytest output, junit XML, before and after repository hashes, extracted tools).
