# Phase 2F-1c-B — Interruptible Climb and In-Flight Safety Monitoring

**Date:** 2026-11-13 to 2026-11-14 (paused once at the user's request and resumed)
**Scope:** code and mocked tests only. Fake vehicles and mocked MAVLink only.
**Not done in this step:**
- no Gazebo, ArduPilot, MAVProxy or SITL execution;
- no worker, Docker, SSH or Azure operation;
- no physics, world or parameter change; overlay OFF;
- no AI dataset workspace change;
- no commit or push.

> Nothing in this report is a physical or simulated flight validation. Every result below comes from fake vehicles
> in the pytest process. Real-autopilot behaviour stays **UNKNOWN** until a supervised live run.

## 1. Outcome

| Item | Status |
|---|---|
| Climb is interruptible (deadline, SIGINT/SIGTERM, fleet stop) within one safety tick (0.5 s) | VERIFIED (mocked) |
| Continuous safety checks during CLIMB and the wait for horizontal release | VERIFIED (mocked) |
| Commands only when deliverable (identity plus fresh position and heartbeat ≤ 5 s) | VERIFIED (mocked) |
| Isolation with 2, 4 and 6 fakes: the faulty vehicle is handled, the others hold, staggered recovery follows | VERIFIED (mocked) |
| Fault injection: 16 mutations | VERIFIED (mocked): 16 of 16 detected |
| Regression: full suite | VERIFIED (mocked): 833 passed, 1 xfailed, rc 0 (= 799 + 34 new) |
| Real ArduPilot reaction to HOLD or LAND mid-climb | UNKNOWN (needs a live run) |
| Cooperative abort latency on a real link | UNKNOWN (mocked worker: ≤ 0.2 s) |

## 2. Problem that was fixed

Before this step, `_takeoff_fleet_multi` ran each launch wave with
`asyncio.gather(asyncio.wait_for(takeoff(alt), climb_timeout_wall_s=240))`. During that wait, which could last up to 240 s:

- the wall-clock deadline (T0+720) was not checked;
- SIGINT/SIGTERM set the stop flag, but nothing acted on it until every climb finished;
- the failsafe supervisor, the battery monitor, the geofence and the GPS, identity and link checks did not run;
- a climb timeout sent LAND without checking that the link was alive;
- the recovery's opening hold was sent to every GUIDED vehicle, including vehicles whose link was stale.

## 3. Architecture changes (`src/uavx/swarm_orchestrator.py` only)

1. **`_climb_wave_monitored(wave, alts, timeout_s)`**
   - Each takeoff becomes its own task.
   - The loop runs until every vehicle in the wave reaches a terminal `climb_status`. Each pass does the following, in order:
     1. records finished tasks (`CLIMBED` / `TAKEOFF_FAILED`);
     2. on a fleet stop, interrupts every climbing vehicle;
     3. runs `_takeoff_safety_tick`;
     4. applies the timeout (stop the task, then `CLIMB_TIMEOUT`);
     5. waits `asyncio.wait(pending, timeout=tick, FIRST_COMPLETED)`.
2. **`_takeoff_safety_tick(tasks)`** runs once per tick for each launched, non-isolated vehicle that has not already been handled.
   - It calls `_deadline_check()` first.
   - The existing `FailsafeSupervisor` is evaluated **first**. Its FORCED_LAND / LAND_IF_OPEN_GROUND decisions take priority, so a climb check's "hold" can never replace a landing that is needed (for example, critical battery without GPS).
   - It then runs `_climb_check`, and finally any other supervisor action that is not CONTINUE.
   - A problem triggers `_hop_safety_event(…, needs_recovery=True)`, which stops the fleet, and then `_interrupt_climb`.
   - It also runs in the **wait for horizontal release**, so vehicles already at their layer stay supervised.
3. **`_climb_check(u_id, layer_m)`** only evaluates; it commands nothing. It returns the first problem it finds, in this order:

   | Order | Check | Result | Command allowed? |
   |---|---|---|---|
   | 1 | `_commandable` | `IDENTITY_FAULT` / `TELEMETRY_STALE` | no |
   | 2 | GPS age > 5 s or fix < 3 | `GPS_DEGRADED` | yes |
   | 3 | airborne, armed, mode ≠ GUIDED | `OPERATOR_TAKEOVER` | no (isolate) |
   | 4 | `battery_remaining_raw == -1` | `BATTERY_UNKNOWN` | yes |
   | 5 | airborne and disarmed | `UNEXPECTED_DISARM` | no |
   | 6 | alt > layer + `layer_tolerance_m` (1.5) | `ALTITUDE_OVERSHOOT` | yes |
   | 7 | `safety.check_geofence` | `GEOFENCE` | yes |
   | 8 | battery monitor RTH or CRITICAL | `BATTERY_<state>` | yes |

   Missing telemetry (an age of `None`) is a problem, never a pass.
4. **`_commandable(u_id)`** returns true only when:
   - the bound sysid matches the expected identity; and
   - on backends that expose `rx_age_s`, the position **and** heartbeat ages are ≤ `LINK_FRESH_WALL_S` (5 s).
5. **`_stop_climb_task`** uses the existing cooperative `iface.request_abort()`. The worker stops at its next 0.2 s sleep. If the task has not returned after `ABORT_GRACE_S + 1` (4 s), it is cancelled. The result is `NOT_RUNNING`, `ABORTED_COOPERATIVELY` or `CANCELLED`.
6. **`_interrupt_climb`** is idempotent and acts on one vehicle only. It stops the climb task, re-checks whether the vehicle is commandable, then takes the first matching action:
   1. apply the supervisor's landing decision;
   2. on operator takeover, isolate the vehicle and send nothing;
   3. if the vehicle is not commandable, send **nothing**;
   4. if airborne, **hold**;
   5. if armed on the ground, **land**;
   6. otherwise, `NOT_LAUNCHED`.

   Each interruption is recorded in `safety_timeline["climb_interruptions"]`.
7. **Two link-loss gaps closed in existing code:**
   - `_land_and_isolate` (climb timeout or failure) no longer sends LAND without a fresh link. It logs CRITICAL and records `<reason>_NO_COMMAND`.
   - `_recover_fleet_staggered` no longer sends its opening hold to a vehicle that is not commandable.
8. **Observability:**
   - `_mission_phase = "TAKEOFF"` is set whenever the multi-UAV takeoff runs.
   - The telemetry log labels interrupted vehicles `CLIMB_INTERRUPTED`, so their samples are kept out of nominal CLIMB statistics.
   - `fleet_diagnostics["climb_status"]` is added.

Unchanged:
- `ardupilot_async_backend.py`, `ardupilot_interface.py`, `fleet_safety.py` and the two telemetry modules;
- thresholds and the failsafe policy;
- guarded RTS and the LandingScheduler;
- mission configuration, physics and parameters.

## 4. Per-vehicle climb state transitions

```
                    takeoff task created
   (none) ───────────────────────────────▶ CLIMBING
                                              │
     ┌───────────────┬───────────────┬────────┼─────────────────────────────┐
     │ task True     │ task error /  │ timeout│ fleet stop OR safety problem │
     ▼               ▼ not True      ▼ (240 s)▼ (_interrupt_climb)           │
  CLIMBED       TAKEOFF_FAILED   CLIMB_TIMEOUT                                │
     │               │               │        ├─ supervisor FORCED_LAND/LAND_IF_OPEN_GROUND
     │               └───────┬───────┘        │      → INTERRUPTED_FAILSAFE_LANDING
     │                       ▼                ├─ OPERATOR_TAKEOVER → INTERRUPTED_OPERATOR (isolated, nothing sent)
     │          _land_and_isolate:            ├─ not commandable  → INTERRUPTED_NO_COMMAND (nothing sent)
     │           link fresh → LAND, isolate   ├─ airborne         → INTERRUPTED_HELD (hold)
     │           not fresh  → <why>_NO_COMMAND├─ armed on ground  → INTERRUPTED_GROUND_LANDED (land)
     │                                        └─ otherwise        → INTERRUPTED_NOT_LAUNCHED
     │ waiting for horizontal release:
     │   safety problem / stop ──────────────▶ _interrupt_climb (same outcomes as above)
     ▼
  released (mission continues)

  Any INTERRUPTED_* also stops the fleet (needs_recovery) → staggered LandingScheduler recovery
  → _confirm_fleet_recovery (unconfirmed → RECOVERY_UNCONFIRMED, BLOCKED, exit 3).
  INTERRUPTED_* is terminal: a second interrupt returns the recorded outcome and sends nothing.
```

## 5. Tests

New file `src/uavx/tests/test_phase2f_1c_b_climb.py` (34 tests, `ClimbFake`):
- the fake climbs in 20 steps of 0.1 s;
- faults are injected per sysid and step;
- message ages can be controlled;
- `request_abort` is cooperative;
- RTS mirrors `TELEMETRY_LOST` when data is stale;
- concurrency is tracked.

| Test | n |
|---|---|
| deadline during simultaneous climbs → every vehicle holds, then staggered recovery | 2, 4, 6 |
| stop signal during simultaneous climbs → interrupted within one tick | 2, 4, 6 |
| real SIGINT during the climb in the hop mission | 2 |
| repeated signals → one hold and one recovery per vehicle | 2 |
| one vehicle loses its link → it is sent nothing, the others hold, it ends RECOVERY_UNCONFIRMED | 2, 4, 6 |
| GPS degradation on one vehicle → hold, fleet stops | 2, 4, 6 |
| critical battery with a position | 2, 4, 6 |
| critical battery without GPS → existing forced landing, not a hold | 2 |
| battery −1 (UNKNOWN) interrupts | 2 |
| per-check (parametrised ×6): geofence, overshoot, operator takeover, unexpected disarm, identity, stale heartbeat → command only when deliverable | 2 |
| missing telemetry is never a pass | 2 |
| recovery of one vehicle while the other stays airborne and untouched | 2 |
| interrupt is idempotent (no duplicate commands) | 2 |
| non-cooperative worker cancelled after the grace period | 2 |
| vehicle waiting for release is still supervised | 2 |
| climb timeout without a link sends no LAND | 2 |
| `_land_and_isolate` refuses LAND without a fresh link | 2 |
| interrupted vehicles labelled `CLIMB_INTERRUPTED` in the telemetry log | 2 |
| nominal climb unchanged | 2 |

**One existing test was adjusted, with no assertion changed.** The test is `test_phase2f_1c0_safety.py::test_sigint_in_flight_stops_progression_and_recovers_in_the_same_event_loop`.
- Its `slow_climb` fake sent SIGINT while the vehicles were still on the ground (unarmed, altitude 0).
- That test passed only because the old code waited for the climb to finish before stopping.
- Now the fake is armed and at 40 % of the layer when the signal arrives, which matches the test's own comment ("Ctrl-C while both vehicles are still climbing").
- All its assertions are unchanged, including the recovery order and the outcome in the same event loop.
- The pre-change copy is in `evidence/backup_before_2F_1c_B/`.

## 6. Results

| Run | Result | Status |
|---|---|---|
| Existing 2F suites before the new file | 198 passed | VERIFIED |
| New file `test_phase2f_1c_b_climb.py` | 34 passed in 63 s | VERIFIED (mocked) |
| Full suite after step B (`~/uavx-env/bin/python -m pytest -p no:cacheprovider -q`, same command as the baseline) | **833 passed, 1 xfailed**, rc 0, 243.6 s (`evidence/step_2F_1c_B/pytest_full_after_B.txt`) | VERIFIED (mocked) |
| Baseline before step B | 799 passed, 1 xfailed | VERIFIED (2F-1c-A) |

## 7. Fault injection

`evidence/step_2F_1c_B/mutate.py` applies one source mutation at a time to the orchestrator. The new test file is then run against the mutated code. After each mutation, the orchestrator is restored from `orch_good_B.py` and its sha256 is checked (`10e7514f…673d`).

| Mutation | What it disables | Result |
|---|---|---|
| `F01_no_stop_check_in_climb` | fleet-stop check in the climb loop | DETECTED: 22 failed, 12 passed in 99.75s (0:01:39) |
| `F02_no_safety_tick_in_climb` | safety tick in the climb loop | DETECTED: 14 failed, 20 passed in 88.06s (0:01:28) |
| `F03_no_safety_tick_in_release_wait` | safety tick while waiting for horizontal release | DETECTED: 1 failed, 33 passed in 303.45s (0:05:03) |
| `F04_commandable_ignored_in_interrupt` | commandability re-check in `_interrupt_climb` | DETECTED: 7 failed, 27 passed in 63.19s (0:01:03) |
| `F05_stale_link_not_detected` | stale link / identity detection in `_climb_check` | DETECTED: 6 failed, 28 passed in 68.11s (0:01:08) |
| `F06_no_gps_check` | GPS check | DETECTED: 3 failed, 31 passed in 63.07s (0:01:03) |
| `F07_no_battery_check` | battery RTH/CRITICAL check | DETECTED: 6 failed, 28 passed in 309.36s (0:05:09) |
| `F08_no_hold_on_interrupt` | hold of an interrupted airborne vehicle | DETECTED: 5 failed, 29 passed in 67.16s (0:01:07) |
| `F09_not_idempotent` | idempotence of `_interrupt_climb` | DETECTED: 1 failed, 33 passed in 63.13s (0:01:03) |
| `F10_hold_overrides_forced_land` | supervisor landing priority over the climb hold | DETECTED: 1 failed, 33 passed in 63.16s (0:01:03) |
| `F11_land_and_isolate_always_lands` | link check in `_land_and_isolate` | DETECTED: 1 failed, 33 passed in 63.18s (0:01:03) |
| `F12_no_cooperative_abort` | cooperative abort (`request_abort`) | DETECTED: 7 failed, 27 passed in 53.06s |
| `F13_recovery_hold_without_link` | link check before the recovery's opening hold | DETECTED: 3 failed, 31 passed in 63.18s (0:01:03) |
| `F14_disarm_in_air_ignored` | unexpected disarm in the air | DETECTED: 1 failed, 33 passed in 64.67s (0:01:04) |
| `F15_overshoot_ignored` | altitude overshoot | DETECTED: 1 failed, 33 passed in 64.62s (0:01:04) |
| `F16_operator_takeover_ignored` | operator takeover | DETECTED: 1 failed, 33 passed in 63.11s (0:01:03) |

## 8. Review findings and remaining gaps

1. **FORCED_LAND applied after the link went stale (labelling).** `_interrupt_climb` applies a supervisor landing decision before its "not commandable" branch.
   - If the link goes stale between detection and action, LAND is still sent.
   - The outcome is then recorded as `INTERRUPTED_FAILSAFE_LANDING`, not `NO_COMMAND`.
   - The command is the same landing the autopilot's own failsafe would perform, so no conflicting command is sent. The label still overstates what is confirmed.
   - **To step D** (link-loss audit). Not changed here, because the mutation evidence covers this exact code.
2. **Sequential interruption.** Climbs are stopped one vehicle after another.
   - With cooperative abort each takes ≤ 0.2 s (mocked).
   - With a non-cooperative worker each can take up to 4 s, so with 6 vehicles the last could wait about 24 s.
   - A concurrent stop is a candidate for step D or E. **UNKNOWN** on real links.
3. **Commandability is evidence-based only on the ArduPilot backend.** Backends without `rx_age_s` are checked for identity only. Multi-UAV runs only with the ArduPilot backend (`altitude_plan` gate), so this is noted, not open.
4. **Hold with degraded GPS.** `GPS_DEGRADED` sends a hold (the existing hop policy). On a real vehicle, ArduPilot's EKF failsafe decides what happens next. **UNKNOWN**; to be checked live.
5. **Real-autopilot behaviour** is **UNKNOWN**: GUIDED hold or LAND sent mid-climb, the abort latency, and the order of SITL message arrival. None of it has been observed in SITL or flight.
6. **Supervisor sim time during TAKEOFF.** During TAKEOFF the supervisor is fed `sim_s` from `_takeoff_clock`, its own `MissionClock` instance. The hop later feeds `sim_s` from `mission_clock`, a different instance. Link, heartbeat and battery ages are wall-clock message ages from the backend, so they are not affected. `sim_s` drives only the supervisor's GPS-hold and GPS-recovery timers (`_gps_lost_since`, `_gps_good_since`) and the navigation-progress window. If both instances start from zero, a timestamp stored during takeoff could be compared with a smaller hop time, which would delay a GPS-recovery or GPS-hold decision. It does not matter in practice: any GPS problem during the climb interrupts it and stops the fleet, so the hop never starts. Whether the two clocks share an origin is **UNVERIFIED**. **To step D/E:** reuse one clock instance for the whole mission.
7. **Thin mutation coverage.** F03, F09, F10, F11, F14, F15 and F16 are each detected by exactly one test. They are detected, but a single test is a thin guard. Adding a second, independent test for each (for example with n = 4 or 6) is a cheap improvement for a later step.

## 9. Files modified

| File | Change |
|---|---|
| `src/uavx/swarm_orchestrator.py` | modified (216 lines added, 11 removed, per `diff`) |
| `src/uavx/tests/test_phase2f_1c0_safety.py` | 6 lines added to one test fake (no assertion change) |
| `src/uavx/tests/test_phase2f_1c_b_climb.py` | new (438 lines, 34 tests) |
| `phase_reports/phase_2F/STEP_2F_1C_B_REPORT.md`, `PAUSE_CHECKPOINT.md` | docs |
| `phase_reports/phase_2F/evidence/step_2F_1c_B/*` | evidence |

Evidence in `phase_reports/phase_2F/evidence/step_2F_1c_B/`:
- `step_2F_1c_B.patch`;
- `orch_good_B.py`;
- `mutate.py` and `run_mutations_F08_F16.sh`;
- `mutation_results.txt`;
- `pytest_phaseB_34_passed.txt`;
- `pytest_full_after_B.txt`;
- `SHA256SUMS_after_2F_1c_B`;
- `SHA256SUMS_paused`.

## 10. Rollback

Pre-step-B copies are in `phase_reports/phase_2F/evidence/backup_before_2F_1c_B/`, with their SHA256SUMS. To roll back:

```
cp phase_reports/phase_2F/evidence/backup_before_2F_1c_B/swarm_orchestrator.py src/uavx/swarm_orchestrator.py
cp phase_reports/phase_2F/evidence/backup_before_2F_1c_B/test_phase2f_1c0_safety.py src/uavx/tests/test_phase2f_1c0_safety.py
rm src/uavx/tests/test_phase2f_1c_b_climb.py
```

The step 2F-1c-A rollback evidence (`backup_before_2F_1c_A`, `step_2F_1c_A/`) has not been touched.

## 11. Can step C proceed?

**Yes, from a code-safety point of view, subject to the user's go-ahead.**
- Step B's acceptance items are met on fake vehicles: interruptible climb, continuous monitoring, isolation with 2, 4 and 6 fakes, fault injection (16 of 16 detected), and no regression (833 passed, 1 xfailed).
- No item in section 8 blocks step C. Items 1, 2 and 6 belong to step D or E.
- Items 4 and 5 can be closed only by a supervised live run, which is not authorised.

Before any live 2F-1c run, the runbook (revision 4) must be updated: it still describes the climb as a blind wait of up to 240 s. That update is **PLANNED**, not done.

Step C (landing queue and battery) has **not** been started. It needs the user's go-ahead. Live flight testing remains **unauthorised**.
