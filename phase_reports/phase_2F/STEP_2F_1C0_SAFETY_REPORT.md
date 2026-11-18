# Step 2F-1c0: safety hardening before the first live two-UAV flight

**Date:** 2026-11-11. **Status:** DONE. **Mocked tests only.**

What was not done:
- no simulator was run and nothing flew;
- no SSH, Spot VM or Azure operation;
- no physics, world or parameter change;
- the companion-loss overlay was not activated;
- nothing was committed or pushed.

What the tests show and what they don't:
- Every result below comes from the real `SwarmOrchestrator` driving **fake** backends.
- They show the control logic, and nothing about a real or simulated aircraft.
- No failsafe has been validated live.

## 1. Files changed

| File | Change |
|---|---|
| `src/uavx/swarm_orchestrator.py` | Wall deadline, stop requests, in-loop SIGINT and SIGTERM handling, hop safety loop, recovery confirmation, single-shutdown guard, stop check in the multi-UAV search loop |
| `scripts/run_swarm_mission.py` | `--deadline-epoch`. Exit code 3 when recovery is unconfirmed. The KeyboardInterrupt fallback never starts a second recovery |
| `src/uavx/flight/fleet_safety.py` | `ShortHop` gains three settings: `deadline_wall_s` (720), `safety_tick_wall_s` (0.5), `recovery_confirm_wall_s` (120). The hop YAML is unchanged, so these defaults apply |
| `src/uavx/tests/test_phase2f_1c0_safety.py` | **New:** 24 tests |
| `src/uavx/tests/test_phase2f_1b2_short_hop.py` | One existing test updated (see §4) |

Not changed:
- the YAML configuration, the world, physics and parameter files, and the official environment;
- `ardupilot_async_backend.py`, `guarded_rts.py`, `failsafe_policy.py` and `battery_safety_monitor.py`.

Single-UAV behaviour is unchanged. Every new path is gated on `altitude_plan is not None` (multi-UAV), and a test checks that the single-UAV orchestrator has no deadline and no stop logic.

## 2. Safety architecture changes

### 2.1 Wall-clock deadline (`WALL_CLOCK_DEADLINE`)

**Where it comes from:**
- `--deadline-epoch <unix time>`. The runbook will pass `T0 + 720`, where T0 is recorded just before `uavsim up`, so simulator start-up counts against the budget.
- Without the flag: process start + `short_hop.deadline_wall_s` (720 s). Its source is recorded as `PROCESS_START+720s`.

**Where it is checked:** `_progress_stopped()` runs it at every progression point:
- before takeoff;
- before each launch wave;
- in the horizontal-release wait;
- before and during HOLD, the leg and DWELL;
- in every hop safety tick.

**What happens when it is reached:**
- No new phase starts and no new guidance is sent.
- A vehicle that is still flying its leg is held at its current position (its own hold only).
- `shutdown()` then runs the **existing** staggered `LandingScheduler` recovery.

**During recovery** the deadline is only recorded. It never shortens, cancels or skips recovery (tested).

**Takeoff limit:** a deadline during a climb takes effect when that vehicle's takeoff command returns, which takes at most `climb_timeout_wall_s` (240 s). The blocking takeoff command is not cancelled mid-climb.

**Separate records:** these go in `safety_timeline`, inside `summary.fleet_diagnostics`:
- `deadline_activated {epoch_s, phase}`
- `stop {reason, phase, epoch_s}`
- `recovery_started_epoch_s`
- `recovery_completed_epoch_s`
- `recovery_status`

### 2.2 In-flight safety monitoring during the short hop

A background task (`_hop_safety_loop`, every 0.5 s wall) runs from the start of the hop until recovery has been confirmed. It reuses the existing monitors on each non-isolated vehicle:

| Monitor (existing) | Event | What happens to the affected vehicle | Effect on the fleet |
|---|---|---|---|
| `SafetyMonitor.check_geofence` | `GEOFENCE` | Guidance stops | Progression stops, then staggered recovery |
| `BatterySafetyMonitor` (20% return threshold; critical at 10%) | `BATTERY_RTH_REQUESTED`, `BATTERY_CRITICAL_BATTERY` (only when a GPS position is confirmed, which is the existing rule) | Guidance stops | Progression stops, then staggered recovery |
| `FailsafeSupervisor`: link lost or isolated, heartbeat lost, GPS | `FAILSAFE_LINK_LOST` and others | Existing action: SUSPEND, or HOLD | **The other vehicle continues** (tested) |
| `FailsafeSupervisor` asks for a guarded return (isolation recovered, navigation stalled, battery stale) | `FAILSAFE_RETURN_REQUESTED` | Guidance stops | Progression stops. The return goes **through the staggered `LandingScheduler`**, not as an independent return beside a flying vehicle |
| `FailsafeSupervisor`, critical battery without position | `FAILSAFE_FORCED_LAND` | Existing `forced_land()` on that vehicle only. It is declared an **emergency** in the scheduler (its zone is protected) and never re-commanded | Progression stops |
| `FailsafeSupervisor`, operator or mode takeover | `OPERATOR_TAKEOVER` | Isolated (existing). The mission sends it nothing more | The other vehicle continues |

Rules:
- Every action addresses only the affected vehicle. Tests check that no landing command meant for one vehicle reaches the other.
- During RECOVERY, the vehicle currently returning is owned by its guarded return (existing telemetry-loss and operator-override handling). Queued vehicles are still evaluated.
- During recovery, geofence samples come only from the existing `_monitor_during_return`, so they are not counted twice.
- No new failsafe behaviour was invented. The one integration decision: a supervisor's guarded-return request is executed through the existing staggered scheduler, which keeps descents sequential and landing zones protected.

### 2.3 SIGINT and SIGTERM recovery

**The problem before:**
- SIGINT made `asyncio.run` cancel the mission and close its event loop, which also cancelled the per-vehicle telemetry tasks.
- `main()` then ran `shutdown()` in a **new** loop.

**Now:**
- `run()` installs handlers inside the running loop with `loop.add_signal_handler`, for multi-UAV only.
- **First signal:** ends progression (`OPERATOR_SIGINT` or `OPERATOR_SIGTERM`) and lets the normal path run the staggered recovery. That recovery runs in the **same** loop, with the telemetry tasks alive. Links are closed only after recovery (tested: same loop id, and disconnect after the last return).
- **Repeated signals,** or any signal during RECOVERY: recorded as `IGNORED_RECOVERY_ALREADY_OWNED`. Nothing is terminated and no second recovery starts.
- `shutdown()` runs once:
  - a second call returns the first result and sends no command;
  - after an interrupted shutdown, it refuses to start another and reports UNKNOWN or BLOCKED.
- `main()`'s KeyboardInterrupt fallback no longer starts a second recovery from a fresh loop once one has begun.
- The handlers are removed when `run()` ends.
- The multi-UAV **search** loop now also checks for a stop request on every tick. Without that, the new handler would have absorbed Ctrl-C there. This path has **no end-to-end mocked test**, because no existing test drives the full search loop. It has been checked by reading the code only.

### 2.4 Shutdown never reports success while a vehicle is airborne

`_confirm_fleet_recovery`:
- After the staggered recovery, every vehicle, isolated ones included, must be disarmed and below 0.5 m. Shutdown waits up to `recovery_confirm_wall_s` (120 s) for this.
- If that fails:
  - `recovery_status` is `BLOCKED`;
  - the termination reason becomes `RECOVERY_UNCONFIRMED`, and the earlier reason is kept in `termination_before_recovery`;
  - a CRITICAL log line reads "do NOT stop the simulator";
  - the CLI exits with code 3.
- The mission never touches the simulator, so the running environment is preserved.

## 3. Mocked test results

**New tests:** `test_phase2f_1c0_safety.py`, **24 passed** (`evidence/step_2F_1c0/pytest_2f_1c0_verbose.txt`).

| Required coverage | Tests |
|---|---|
| Deadline in every mission stage | Before takeoff (`INIT`), during takeoff (the climb), HOLD, LEG (in flight), DWELL. In every case: no further progression, staggered recovery in the order vehicle 0 then 1, and confirmation. **During recovery:** recovery is not abandoned and the stop reason stays empty. Deadline source: from process start, or from the CLI epoch |
| Recovery start and completion | Each case checks both epochs, `started ≤ completed`, the status, and that both vehicles are disarmed on the ground |
| Battery threshold | Low battery during the leg: that vehicle is suspended, there are no commands to the other, then staggered recovery. Critical battery with a position: the staggered queue, no forced landing. Critical battery without GPS: `forced_land` on that vehicle only, which is then isolated and never re-commanded |
| Link loss | One vehicle's link lost in HOLD: it is suspended and gets no leg. The other flies its leg and arrives (`SHORT_HOP_PARTIAL`); both are recovered |
| Geofence | Breach during the leg: guidance stops, then recovery |
| SIGINT during flight | TAKEOFF (signal sent mid-climb), HOLD, LEG: stop, then recovery in the same loop, links closed after recovery, handlers removed. Also SIGTERM |
| Repeated SIGINT | Three signals give one stop and exactly one `return_to_spawn` per vehicle. SIGINT during landing is ignored and recovery completes |
| One vehicle failing, the other operational | Link-loss and operator-takeover tests |
| Both vehicles needing recovery | Both on low battery: recovered strictly one after the other (vehicle 0, then 1) |
| Recovery timeout | Vehicle 0's return hangs: its zone is BLOCKED with `RECOVERY_TIMEOUT`, vehicle 1 is landed, and the result is `RECOVERY_UNCONFIRMED` |
| Operator intervention | Vehicle 0 is isolated and not commanded, vehicle 1 completes its leg, and because vehicle 0 is still airborne the result is `RECOVERY_UNCONFIRMED` (BLOCKED) |
| Shutdown idempotence | A second `shutdown()` returns the same result with no new commands; an interrupted shutdown is never restarted |

**Mutation checks:** each safeguard was disabled in turn, then the file was restored and its checksum verified (`evidence/step_2F_1c0/mutation_results.txt`).

| Mutation | Result |
|---|---|
| Stop and deadline disabled | 11 tests fail |
| Hop safety loop disabled | 10 fail |
| Recovery confirmation disabled | 2 fail |
| Single-shutdown guard removed | 2 fail |
| Signal handlers removed | The SIGINT test run is killed by `KeyboardInterrupt` |

**Test timing in these mocks:** with instant fakes, a signal is handled at the next event-loop turn. That is why the TAKEOFF signal test sends the signal while a slowed climb is still in progress.

## 4. Full regression

**Result: 764 passed, 1 xfailed, rc 0, in 172.6 s** (`evidence/step_2F_1c0/pytest_full_after_2F_1c0.txt`). That is the 740 earlier tests plus the 24 new ones. The xfail is the known legacy MAVSDK `instance_id` bug. The run used the final code, including the search-loop stop check.

**One existing assertion changed:** `test_launch_separation_not_confirmed_recovers_without_guidance` (2F-1b2).
- In that test the isolated, failed climber stays armed at 3 m.
- The new rule correctly reports `RECOVERY_UNCONFIRMED`, with `termination_before_recovery == LAUNCH_SEPARATION_NOT_CONFIRMED`.
- The test now asserts exactly that.
- It sets `recovery_confirm_wall_s` to 0.2 so it doesn't wait 120 s.
- None of its other assertions were removed.

## 5. Remaining blockers (none of these is verified live)

| Item | Status |
|---|---|
| All 2F-1c0 behaviour on a live or simulated aircraft | **UNVERIFIED.** Mocked only |
| Deadline or SIGINT during a climb | Takes effect only when the climb command returns (≤ 240 s). Mid-climb cancellation is BLOCKED: there is no safe, verified way to cancel a blocking takeoff command |
| Supervisor during the takeoff climb | Not ticked: the climb is one blocking command. Covered only by the climb timeout and per-vehicle isolation |
| Low battery on a vehicle *waiting* in the recovery queue | Recorded, but the queue is not reordered: `LandingScheduler` order is fixed, lowest layer first. Critical battery without GPS still gets the existing forced landing. Priority reordering is **BLOCKED** (it would be new behaviour) |
| A vehicle whose link is lost, at recovery time | Its guarded return will likely end `TELEMETRY_LOST`. The zone is then locked and the result is `RECOVERY_UNCONFIRMED`, so operator action is needed. The mock does not show this |
| Multi-UAV search loop stop check | Code review only; no end-to-end mocked test |
| SIGKILL, a process crash, or a lost VM | No companion recovery is possible (unchanged). The companion-loss failsafe stays OFF by instruction |
| Signal handler cannot be installed (not the main thread) | Logged as BLOCKED. The CLI runs in the main thread |
| Camera streams, camera → detection → GCS, the 5 m spacing budget | Unchanged from 2F-1b2; outside this step |

## 6. Rollback

Backups are in `evidence/backup_before_2F_1c0/`, with SHA256SUMS. The `test_phase2f_1b2_short_hop.py` backup was rebuilt by reversing the one edit; its sha `3c490ced…` matches the 2F-1b2 record exactly.

```bash
cd /home/azureuser/uavx-project; B=phase_reports/phase_2F/evidence/backup_before_2F_1c0
cp $B/swarm_orchestrator.py src/uavx/; cp $B/run_swarm_mission.py scripts/; cp $B/fleet_safety.py src/uavx/flight/
cp $B/test_phase2f_1b2_short_hop.py src/uavx/tests/; rm src/uavx/tests/test_phase2f_1c0_safety.py
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q    # expect 740 passed, 1 xfailed
```

The patch is in `evidence/step_2F_1c0/changes_2F_1c0.patch`, and the checksums after this step in `SHA256SUMS_after_2F_1c0`. Rolling back restores the earlier limitations, which the revision 2 runbook marks BLOCKED.

## 7. Updated 2F-1c readiness assessment

**Code: ready for a supervised first live attempt, subject to approval.** The four items that revision 2 of the runbook marked BLOCKED for code reasons now have mocked-tested implementations:

| Item | Implementation |
|---|---|
| 12-minute stop | `--deadline-epoch` |
| SIGINT recovery | Handled inside the running loop |
| In-flight monitoring during the hop | Hop safety loop |
| "Never report success while airborne" | `_confirm_fleet_recovery`, plus CLI exit code 3 |

None of this is live-validated. 2F-1c must treat it as under test.

**Before 2F-1c, the runbook needs revision 3** (documentation only; not done in this step):
1. §9: add `--deadline-epoch $(( $(cat $RUN/T0) + 720 ))` to the mission command.
2. §10: at T0+12:00 the mission stops itself. The operator now checks `safety_timeline.deadline_activated` and the recovery log lines instead of handling `12MIN_RECOVERY_NOT_STARTED` by hand.
3. §11 C: SIGINT (`kill -INT <mission pid>`) becomes the supported whole-run stop. It is UNVERIFIED live, and repeated signals do nothing more.
4. §12 and §15: read `fleet_diagnostics.safety_timeline`. Treat exit code 3 or `recovery_status: BLOCKED` as do-not-clean-up.
5. §16: the BLOCKED list gets the new state from §5 of this report.

**Still required for 2F-1c:**
- user approval;
- a fresh full-suite run (764 passed, 1 xfailed expected);
- non-destructive sync;
- container start on the worker.
