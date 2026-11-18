# Step 2F-1c-D: link-loss resilience and failure recovery

**Date:** 2026-11-15. **Scope:** fake vehicles and mocked MAVLink only. No Gazebo, ArduPilot, SITL or MAVProxy was run. No Azure, worker SSH, Docker, parameter, physics or overlay change. Nothing was committed or pushed.

**Status labels:**
- **VERIFIED (mock):** shown by tests with fake backends. This says nothing about a real or simulated aircraft.
- **VERIFIED (source):** read in this repository's code.
- **VERIFIED (recorded):** read from evidence recorded in an earlier live session.
- **REPORTED:** stated in an earlier report and not re-checked here.
- **PLANNED, BLOCKED, UNKNOWN:** as named. UNKNOWN is never PASS.

## Summary

| Area | Result | Status |
|---|---|---|
| Dead-link command prevention | One gate (`_dispatch`) on every command of the 2-UAV mission path. It checks identity (sysid **and component**), link freshness and ownership immediately before the call, and records one of five delivery statuses | VERIFIED (mock) |
| Interface identity | HEARTBEAT and COMMAND_ACK from a non-autopilot component of the same sysid no longer refresh link health, mode, armed state or ACKs | VERIFIED (mock) |
| Parallel climb interruption | Concurrent: 6 vehicles take about one grace period, not 6. Deduplicated and idempotent. One defect found and fixed (below) | VERIFIED (mock) |
| GPS supervisor clock | Defect confirmed: two clock instances made supervisor time run backwards at the climb-to-hop hand-over. Fixed with one shared clock plus a rewind guard in the supervisor | VERIFIED (mock) |
| ArduPilot failsafe audit | With the official parameters, no autopilot failsafe acts on loss of the mission process or a low battery | VERIFIED (recorded); behaviour after the trigger is UNKNOWN until SITL |
| Mission-process crash | Existing autopilot failsafes are **not sufficient**. No watchdog was implemented | **BLOCKED** (decision) |
| Emergency vs scheduled landing | Emergency has priority. A scheduled descent is released only with positively verified separation against the whole emergency descent. A timeout never releases; it leads to an operator-intervention state | VERIFIED (mock); pausing a descent already under way is **BLOCKED** (D-B3) |
| Tests | 85 new cases (40 functions) for 2, 4 and 6 vehicles. Full suite **1018 passed, 1 xfailed** | VERIFIED (mock) |
| Fault injection | 21 mutations, one per new safeguard: **21 of 21 detected** (§8.3) | VERIFIED (mock) |

**Defects found in earlier steps and fixed here:**
1. **Step B: every climb interrupted in the same tick crashed the climb loop.** If every climbing vehicle faulted in one tick, `asyncio.wait(set())` raised `ValueError`. Before this step that was reachable only when all vehicles faulted together. It is now reachable on every fleet-wide stop, because interruptions run concurrently. Fixed and tested for 2, 4 and 6 vehicles.
2. **Step B: the supervisor clock.** See §5.
3. **Step C: a stuck vehicle's emergency landing in place had two gaps.**
   - It used link evidence from the start of the tick. An earlier stuck vehicle's command can take seconds in between.
   - It did not check for another vehicle below it.

   Both are fixed (§2, §7).

---

## 1. Architecture changes

| File | Change |
|---|---|
| `src/uavx/flight/command_delivery.py` (new, 116 lines) | Delivery statuses (`Delivery`), owners (`Owner`), `classify()`, `CommandLedger` (records plus the emergency-ownership latch). Pure logic |
| `src/uavx/swarm_orchestrator.py` (+220/−44) | `_dispatch()` gate. `_commandable(need_position=…)` with a component check. `_supervisor_sim_s()`, one clock for the whole flight. `_interrupt_climbs()` (concurrent, deduplicated). `INTERRUPTING` claim and `INTERRUPTED_DELIVERY_UNKNOWN`. Empty-wait fix. Emergency pause, timeout to operator, in-place descent separation. Requeue of an undispatched release. `safety_timeline["commands"]` |
| `src/uavx/flight/fleet_safety.py` (+72/−5) | `recovery_path()`, `emergency_conflict()`, `in_place_descent_conflict()`, `requeue()`, `paused`. `next_release()` refuses a vehicle whose path conflicts with an emergency descent |
| `src/uavx/safety/failsafe_policy.py` (+28/−0) | `_guard_clock()`: on a backwards step of `sim_s`, stored timer stamps shift by the same amount. Elapsed time is kept: nothing is reset or extended. `clock_discontinuities` counter |
| `src/uavx/flight/ardupilot_interface.py` (+6/−0) | `AUTOPILOT_ONLY_TYPES`: HEARTBEAT and COMMAND_ACK are accepted from component 1 only |
| `src/uavx/tests/test_phase2f_1c_d_resilience.py` (new, 746 lines) | 40 test functions, 85 cases |

No existing test or assertion was changed in this step (§8.2).

**Scope of the gate.** The gate is enforced on the fleet path, that is, when an `AltitudePlan` exists (2 or more UAVs). On the single-vehicle legacy path (Phases 2B–2E) behaviour is unchanged, but delivery is still recorded. The legacy fakes report no heartbeat, and enforcing the gate there would change Phase 2D/2E behaviour outside this step's brief. **PLANNED** (D-P2).

---

## 2. Dead-link command audit

### 2.1 What "commandable" now means (fleet path)

Checked inside `_dispatch`, immediately before the backend call, with no `await` in between:

1. **System identity:** the backend's bound `_target_system` equals the manifest sysid.
2. **Component identity:** the bound `_target_component` is 1, the autopilot. If a stand-in backend has no such attribute, only the sysid is checked (gap D-G1). The production interface always sets it at connect (`ardupilot_interface.py:382-384`, VERIFIED (source)).
3. **Fresh connection health:**
   - HEARTBEAT age ≤ 5 s, always.
   - Position age ≤ 5 s for every command except mode changes (`land`, `forced_land`). A mode change is confirmed in the HEARTBEAT and needs no position. This keeps a critical-battery forced descent possible when only the position stream is stale.
4. **Command ownership:** once an EMERGENCY landing may have reached a vehicle (status not FAILED), only EMERGENCY may command it again.

### 2.2 Delivery status (never better than the evidence)

| Status | When |
|---|---|
| `COMMAND_REQUESTED` | A background procedure was started (`return_to_launch`). Its outcome is tracked by `rts_outcome` |
| `COMMAND_SENT` | Written on a link that was fresh before and after the call, for a message the protocol never acknowledges (`SET_POSITION_TARGET_LOCAL_NED`: `hold`, `goto_location`) |
| `COMMAND_ACKNOWLEDGED` | The vehicle reported the result itself: mode seen in its HEARTBEAT (`land_if_open_ground`, `forced_land`), disarm seen (`land`), altitude reached (`takeoff`), landed and disarmed (`return_to_spawn`) |
| `COMMAND_FAILED` | The gate refused, so nothing was sent; or the vehicle reported failure on a link that was still fresh |
| `DELIVERY_UNKNOWN` | The link was not fresh after the call, the call raised, or it was cancelled |

A `hold` can never be ACKNOWLEDGED: MAVLink has no acknowledgement for it.

### 2.3 Every command path in `swarm_orchestrator.py`

| Path (call) | Before step D | Now |
|---|---|---|
| Climb start, `_climb_wave_monitored` (`takeoff`) | No gate | Gated (CLIMB). ACKNOWLEDGED only when the altitude is reached |
| Climb interruption, `_interrupt_climb` (`hold`, `land`) | Re-checked once after the climb task stopped (step B) | Gated again at the call. A refused hold gives `INTERRUPTED_NO_COMMAND` instead of `INTERRUPTED_HELD` |
| Climb interruption with a supervisor landing (`land_if_open_ground`, `forced_land`, via `_apply_hop_failsafe`) | No gate | Gated (EMERGENCY; forced_land needs heartbeat only) |
| `_land_and_isolate` (`land`) | Checked (step B) | Checked, and dispatched through the gate |
| Recovery queue hold, `_recover_fleet_staggered` (`hold`) | Checked (step B) | Checked; dispatched through the gate (SCHEDULER) |
| Stuck pad, `_recover_fleet_staggered` (`land_if_open_ground`) | Link evidence from the start of the tick (step C) | Link re-checked at dispatch, **plus** in-place descent separation (§7) |
| Released vehicle, `_recover_vehicle` (`return_to_spawn`) | No gate | Gated (SCHEDULER). Waiting on a return that is already running is not a new command and is not gated. A refused dispatch puts the vehicle back in the queue (`RELEASE_WITHDRAWN`); it does not block it |
| GPS-less end of mission, `_recover_vehicle` (`land_if_open_ground`, `forced_land`) | No gate | Gated (EMERGENCY), plus in-place descent separation |
| Mission-loop failsafe, `_failsafe_tick_vehicle` (`hold`, `return_to_launch`, landings) | No gate | Gated on the fleet path; recorded only on the single-vehicle path |
| Hop legs, `_run_short_hop` (`goto_location`, `hold`) | No gate | Gated (MISSION). An undispatched leg returns `NOT_SENT` and is not waited for |
| Hop failsafe, `_apply_hop_failsafe` (`hold`, landings) | No gate | Gated (FAILSAFE or EMERGENCY) |
| Legacy DTN guidance and single-vehicle shutdown (`execute_guidance_tick`, deadline RTL in the legacy loop, legacy `takeoff_fleet`, non-fleet shutdown `land`) | No gate | **Unchanged.** Not on the 2-UAV short-hop path. **PLANNED** (D-P2) |

### 2.4 Other layers

- **Backend (`ardupilot_async_backend.py`).** One worker thread and one `io_lock` per vehicle. `_guidance_allowed` refuses guidance outside GUIDED or while a return is latched. The guarded return stops on stale position (`guarded_rts.py:97`, 5 s → `TELEMETRY_LOST`). VERIFIED (source). Unchanged.
- **Interface (`ardupilot_interface.py`).**
  - Messages from other sysids were already dropped.
  - **New:** a HEARTBEAT or COMMAND_ACK from another component of the same sysid (for example a gimbal or camera) is dropped and counted in `isolation_diagnostics()`. Before, such a heartbeat refreshed link health, flight mode and armed state, and a stray ARM ACK set `armed=True`.
  - `set_mode` is confirmed only by the mode seen in a HEARTBEAT, which is now autopilot-only.
  - VERIFIED (mock).
- **MAVProxy.** The mission reaches each vehicle through its MAVProxy endpoint (REPORTED: runbook). Freshness is measured end to end on messages that arrive from the vehicle. A dead MAVProxy therefore shows as a stale link, and nothing is sent. MAVProxy health itself is not observed separately. An operator command through MAVProxy shows up as a mode change (`OPERATOR_TAKEOVER`).

### 2.5 The race that cannot be closed

The gate closes the race between detecting a failure and starting the command. Two windows remain, inherent to any radio link:
- a command queued behind a blocking call on the worker thread;
- a link that dies during or after the write.

Neither is reported as success. They come out as `DELIVERY_UNKNOWN` when the link is stale after the call or the call raised or was cancelled. A cancelled or raised EMERGENCY command latches ownership, because the vehicle may be landing.

---

## 3. Failure-state diagrams

**Command dispatch (per vehicle, per command):**

```
            ┌──────────── gate ────────────┐
request ──► │ sysid │ comp=1 │ HB≤5s │ pos≤5s* │ owner │ ──refused──► COMMAND_FAILED ("not dispatched: …")
            └──────────────┬───────────────┘
                           │ pass (no await in between)
                           ▼
                    backend call ──raised/cancelled──► DELIVERY_UNKNOWN (re-raised; EMERGENCY latches)
                           │ returned r
                           ▼
           link fresh after? ──no──► DELIVERY_UNKNOWN   (except r=True and confirmed by vehicle → ACKNOWLEDGED)
                           │ yes
       r=True: ACKNOWLEDGED (vehicle-reported) │ SENT (no-ACK protocol) │ REQUESTED (procedure start)
       r=False: COMMAND_FAILED
* not required for mode changes (land, forced_land)
```

**Climb interruption (per vehicle; all affected vehicles run concurrently):**

```
CLIMBING ──fault/stop──► INTERRUPTING ──stop climb task (cooperative abort → cancel after grace)──►
     gate pass:  hold ─► INTERRUPTED_HELD          gate refused: INTERRUPTED_NO_COMMAND
     supervisor landing ─► INTERRUPTED_FAILSAFE_LANDING      mode not ours ─► INTERRUPTED_OPERATOR
     raised / cancelled mid-way ─► INTERRUPTED_DELIVERY_UNKNOWN
any second request while INTERRUPTING or terminal ─► returns the existing state; nothing sent (recorded as duplicate)
```

**Scheduled vehicle versus an emergency landing:**

```
QUEUED ──path verified clear of every airborne emergency descent column (fresh positions)──► RECOVERING ─► LANDED
   │ conflict OR any position stale
   ▼
PAUSED (holding, no new command) ──emergency on the ground──► QUEUED (released next)
   │ still unresolved after emergency_wait_wall_s (default: recovery_timeout_wall_s)
   ▼
BLOCKED "EMERGENCY_CONFLICT_UNRESOLVED", no command, operator required
   ─► exit 3 (still airborne) or exit 4 (landed, operator needed). Never a release.
RECOVERING + emergency starts across its path ─► recorded + operator required; NO command (D-B3)
```

---

## 4. ArduPilot failsafe findings

**Sources:**
- Official parm `phase_reports/phase_2D/evidence/gazebo-iris-gimbal.official.parm` (sha `82fca059…`, re-verified today). It sets **no failsafe parameter**; only `BATT_MONITOR 4` and the simulated battery.
- The effective values therefore come from ArduCopter defaults and the SITL defaults. They were recorded in the boot dump of 2D-FIX live session A with the official parm and no overlay: `phase_reports/phase_2D_FIX/evidence/live/sessionA/mav_boot.parm`, sha `270b75f5…`, ArduCopter V4.7.1.
- The test `test_official_parameters_give_no_autopilot_fallback_for_link_or_battery` runs the existing read-only audit on that dump.

| Event | Effective parameters | What happens | Status |
|---|---|---|---|
| MAVLink loss (mission ↔ vehicle) | `FS_GCS_ENABLE 0` | Autopilot: nothing. The vehicle keeps its last GUIDED target and hovers. Companion: holds suspended guidance, then the link-lost and isolated policy. No command while the link is stale (step D gate) | Parameters VERIFIED (recorded); hover REPORTED (2D-FIX L-sessions); duration until a fall UNKNOWN |
| GCS loss | `FS_GCS_ENABLE 0`, `MAV_GCS_SYSID 255` (MAVProxy) | Nothing. Even with the failsafe enabled it would watch MAVProxy, not the mission | VERIFIED (recorded); REPORTED (2D-FIX finding 1) |
| Companion-process failure | Same | **Nothing on the autopilot.** The only autopilot-side mechanism is the overlay (`MAV_GCS_SYSID 250`, `FS_GCS_ENABLE 5` = Land, companion heartbeat). It is **not activated** (restriction) | VERIFIED (recorded); BLOCKED (B1, decision) |
| GPS loss | `FS_EKF_ACTION 1` (Land), `FS_DR_ENABLE 2` (RTL), `AHRS_EKF_TYPE 10` | Neither can fire with the simulated AHRS. Position stays true in this simulator. Companion: hold, no transit, GPS hold-expiry alert, open-ground land at low battery | VERIFIED (source, 2D-FIX L2 live); real-EKF behaviour UNKNOWN |
| Battery critical | `BATT_FS_LOW_ACT 0`, `BATT_FS_CRT_ACT 0`, `BATT_LOW_VOLT 10.5`, `BATT_CRT_VOLT 0` | **No autopilot action.** Only the companion acts: battery-aware queue (step C), forced descent when there is no position. If the companion is gone, nothing acts | VERIFIED (recorded); SITL behaviour at depletion UNKNOWN |
| EKF failure | `FS_EKF_ACTION 1`, `FS_EKF_THRESH 0.8` | Land, but unreachable with `AHRS_EKF_TYPE 10` (variances are always 0) | REPORTED (2D-FIX §4.4) |
| Mission-process termination | As for companion failure; `FS_THR_ENABLE 1` (RC loss → RTL) | Graceful SIGINT/SIGTERM: staggered recovery (step 1c0). Abrupt death: §6 | VERIFIED (source, mock); RC-failsafe reachability UNKNOWN (B10) |

**Classification of recovery actions:**

| Action | In source | Mocked | Depends on ArduPilot configuration | Unknown until SITL |
|---|---|---|---|---|
| Gate, delivery status, ownership | ✓ | ✓ | | Real link timing and ACK latency |
| Hold (GUIDED setpoint) | ✓ | ✓ | GUIDED keeps the last target | Drift and altitude hold |
| `land_if_open_ground` and `forced_land` (LAND mode) | ✓ | ✓ | LAND behaviour, auto-disarm (`DISARM_DELAY 10`) | Descent profile next to another vehicle |
| Guarded return to spawn | ✓ | ✓ | GUIDED | Complete live 2-UAV return |
| Autopilot reaction to companion loss | | | `FS_GCS_*` (off) | Overlay never flown in a fleet |
| Autopilot reaction to low battery | | | `BATT_FS_*` (off) | SITL battery depletion |
| RC failsafe RTL | | | `FS_THR_ENABLE 1` | Reachability (B10) |

No parameter was changed. The overlay was not activated.

---

## 5. GPS supervisor clock findings

**Before step D (VERIFIED (source)):**
- `_takeoff_safety_tick` built `_takeoff_clock`, its own `MissionClock` started at the first climb tick.
- `_run_short_hop` (and the legacy `_run_mission`) then built a new `mission_clock` that also starts at 0.
- The failsafe supervisors got takeoff-clock time during TAKEOFF and hop-clock time afterwards.
- At the hand-over, supervisor `sim_s` jumped back by the length of the takeoff phase in sim seconds.

**Effect on `FailsafeSupervisor`.** Timers are compared as `sim_s - stamp`.
- **GPS lost during the climb:** the 30 s hold-expiry alert fired *takeoff-duration* seconds late.
- **GPS recovering at the hand-over:** the 5 s stable window was extended by the same amount, so guidance stayed suspended longer.
- **Navigation-progress window:** extended.
- Nothing was reset or shortened, so no premature resume could result.
- Link, heartbeat and battery timers use wall time and were not affected. The geofence and battery monitor use the hop clock and are unchanged.

**Fix:**
1. One `_supervisor_clock` for the whole flight, used by the climb tick, the hop safety tick and the legacy failsafe tick. It is never rebuilt.
2. Defence in depth: `FailsafeSupervisor._guard_clock` shifts the stored stamps on a backwards step, so accumulated elapsed time is kept. Forward steps are untouched, because coarse sampling is legitimate. Non-finite times are ignored.

**Tests (VERIFIED (mock)):**
- GPS loss during the climb with a rewind: expiry is on time.
- The same scenario with the guard disabled: expiry is late, which shows the defect.
- GPS recovery across a rewind.
- Loss immediately after takeoff.
- Loss during HOLD.
- Three repeated degradations.
- NaN and inf times.
- A full hop run with one clock instance, monotonic values and 0 discontinuities.
- Mutations D12 and D13.

Real-autopilot clock behaviour (for example an autopilot reboot mid-flight) is UNKNOWN.

---

## 6. Mission-process crash analysis

| How the process ends | What runs | Vehicles afterwards | Status |
|---|---|---|---|
| SIGINT or SIGTERM | Installed handlers: stop progression, then staggered recovery and confirmation (1c0) | Recovered, or reported BLOCKED | VERIFIED (mock) |
| Python exception in the mission | `finally`, then `shutdown()`, then staggered recovery | Recovered, or reported BLOCKED | VERIFIED (source, mock) |
| Abrupt: SIGKILL, OOM-kill, segfault, host or VM loss | **Nothing** | Each keeps its last GUIDED target and **hovers indefinitely**. A vehicle already in LAND continues and disarms. With `FS_GCS_ENABLE 0` and `BATT_FS_*_ACT 0` no autopilot failsafe follows. What SITL does when the battery runs out is UNKNOWN | Parameters VERIFIED (recorded); hover REPORTED (2D-FIX); end state UNKNOWN |

Mock test `test_mission_process_crash_mid_hop_sends_nothing_afterwards_and_leaves_vehicles_airborne` cancels the mission task mid-hop. It shows that no command follows, the vehicles stay armed, and nothing claims a recovery. It cannot show what an autopilot does.

**Are the existing ArduPilot failsafes sufficient?** **No**, for this configuration. This is blocker B1 from 2D-FIX, confirmed again here.

**Independent companion watchdog: investigated, not implemented.**

| Requirement | Assessment |
|---|---|
| Independent of the mission process | Possible as a separate process. But it runs on the same host, so a host or VM loss takes out both |
| Preserves vehicle identity | Needs its own bound link per sysid and component, and its own source sysid |
| No conflicting command ownership | **The hard part.** A mission that is slow but alive (GIL stall, blocked worker) looks dead. The watchdog would then command while the mission does too. Avoiding that needs a lease or ownership hand-over protocol that both sides honour, which is itself untested failure logic |
| Explicit timeout behaviour | Its action would have to be "land in place". That is the same trade-off as the overlay (possibly into forest) but less independent |
| Fault-injection coverage | Could be mocked. Its real value depends on SITL |

**Conclusion.** The autopilot-side mechanism (FS_GCS watching a companion heartbeat) is strictly more independent than any host-side watchdog. It survives every host failure, and it already exists as the overlay. Its activation is forbidden in this step and is a team or organiser decision. **No unverified automatic landing mechanism was added.** Blocker **D-B1**.

---

## 7. Emergency landing coordination

**Policy as implemented:**

| Rule | Implementation | Status |
|---|---|---|
| Emergency landing has priority | Emergency landings stay outside the queue and are never re-commanded (EMERGENCY ownership latch). The *scheduled* vehicle is the one that waits | VERIFIED (mock) |
| Scheduled descents pause when paths or corridors conflict | `next_release` refuses a vehicle whose whole recovery path conflicts with any airborne emergency's remaining descent (a column from its position to the ground). Decision `NOT_RELEASED: PAUSED_FOR_EMERGENCY`; the vehicle keeps holding | VERIFIED (mock) |
| Simultaneous descent only with positively verified separation | Allowed only if each path segment clears the column under the 4.2 m / 3.9 m limits (`paths_conflict`) **and** both positions are fresh. A stale position is a conflict | VERIFIED (mock) |
| The whole descent trajectory is evaluated | Scheduled path: vertical move to its layer, transit, descent over its pad. Emergency: the full column from its altitude to 0 m. A landing in place for a blocked pad or GPS loss is also checked against every airborne vehicle (`in_place_descent_conflict`) | VERIFIED (mock) |
| A timeout never authorises a conflicting descent | After `emergency_wait_wall_s` (default `recovery_timeout_wall_s`) the vehicle is BLOCKED (`EMERGENCY_CONFLICT_UNRESOLVED`) with **no command**. A recovery timeout (BLOCKED, still airborne in a column) never releases the vehicle whose pad it occupies, nor lands that vehicle on top of it | VERIFIED (mock), mutation D16 |
| Unresolved recovery gives an operator-intervention state | `require_operator`, then exit 4 (landed, intervention needed) or exit 3 (`RECOVERY_UNCONFIRMED`) | VERIFIED (mock) |
| Separate command ownership | `Owner.EMERGENCY` and `Owner.SCHEDULER` in the ledger. An emergency latch refuses scheduler, failsafe, climb and mission commands | VERIFIED (mock) |

This answers the open question from step C report §9 item 1. An emergency landing now blocks a scheduled descent **only when the two conflict or their separation cannot be verified**. It does not blanket-block the queue, which would starve the queue if an emergency landing never completed.

**Blocker D-B3.** When an emergency begins *during* a scheduled descent that is already under way, the conflict is detected each tick, recorded (`EMERGENCY_CONFLICT_DURING_DESCENT`) and flagged for the operator. The descent is **not paused**: the backend latches guidance off during a guarded return (`_guidance_allowed`), so a pause would be a second, conflicting command. A safe pause primitive needs a backend change and SITL validation.

---

## 8. Test and fault-injection results

### 8.1 Tests

| | Count |
|---|---|
| Baseline before step D | 933 passed, 1 xfailed |
| New: `test_phase2f_1c_d_resilience.py` | 40 functions, **85 cases**, all pass. Fleets of 2, 4 and 6 where relevant |
| Full suite after step D | **1018 passed, 1 xfailed**, rc 0 (933 + 85). Same command as the baseline. `evidence/step_2F_1c_D/pytest_full_after_D.txt` |

Coverage requested by the brief:
- dead link between detection and command (generic, and the stuck-pad path);
- link recovery;
- wrong system ID; wrong component ID (gate and interface);
- duplicate recovery requests (interruption and repeated fleet-wide requests);
- simultaneous failures on every vehicle (battery, GPS);
- mission crash (cancelled task; parameter audit);
- GPS clock consistency (§5);
- concurrent climb interruption against the sequential baseline (§8.4);
- emergency landing during a scheduled descent, before and after release;
- recovery timeout;
- unknown command delivery (link lost during the call, raise, cancel).

**Step B thin coverage widened.** Each of these now has further tests:
- F09: idempotent requests for every vehicle, 3 rounds, n = 2, 4, 6.
- F10: forced landing not replaced by a hold, n = 4, 6.
- F11: `_land_and_isolate` with three kinds of staleness, plus fresh.
- F14, F15, F16: on a middle vehicle of 4 and 6.
- F03: release-wait overshoot.

### 8.2 Changed existing tests

**None.** No existing test file was edited and no assertion was removed. One existing step C assertion, the reason label `PAD_BLOCKED_NOT_COMMANDABLE`, failed in an intermediate version. That version checked separation before the link. The order was changed in the source (the link first, as the more fundamental reason), not in the test.

### 8.3 Fault injection

`evidence/step_2F_1c_D/mutate_d.py` and `run_mutations_d.sh`. Each mutation disables one safeguard and runs the step D test file. The sources are then restored from `good/` and their sha256 verified.

| Mutation | Safeguard disabled | Step D tests failing (of 85) |
|---|---|---|
| D01 | Gate removed: commandable check skipped | 7 |
| D02 | Component identity not checked | 2 |
| D03 | Mode commands also require a fresh position | 1 |
| D04 | Hold/goto reported ACKNOWLEDGED | 5 |
| D05 | Link after the call not checked | 1 |
| D06 | No EMERGENCY ownership latch | 4 |
| D07 | Cancelled command reported FAILED | 1 |
| D08 | Interruptions run sequentially | 5 |
| D09 | No INTERRUPTING duplicate guard | 1 |
| D10 | No terminal state after an exception | 1 |
| D11 | Empty-wait guard removed (step B defect) | 6 |
| D12 | Hop builds a second supervisor clock | 1 |
| D13 | Supervisor rewind guard removed | 2 |
| D14 | Emergency conflict ignored at release | 13 |
| D15 | Stale emergency position accepted | 3 |
| D16 | Timeout releases into the emergency | 3 |
| D17 | Landing in place not checked for separation | 1 |
| D18 | Interface accepts other components' HEARTBEAT/ACK | 3 |
| D19 | Conflict during descent not flagged | 1 |
| D20 | Undispatched release blocked instead of requeued | 1 |
| D21 | Stuck-pad link not re-checked at dispatch | 1 |

**21 of 21 detected.** After the campaign, all five source files were restored and their sha256 verified (`ALL RESTORED` in `mutation_results.txt`).

The campaign was interrupted once on the user's instruction, after D16; on that stop the files were restored manually and verified. D17–D21 ran on resume, with the runner's `ONLY=` subset option.

**Thin coverage, stated plainly:** D03, D05, D07, D09, D10, D12, D17, D19, D20, D21 are each caught by exactly one test. Every safeguard is caught, but these 10 have a single line of defence in the suite.

### 8.4 Sequential versus concurrent interruption (fakes)

The fakes ignore the abort request, so each climb task is cancelled only after the grace period. Test: `test_sequential_baseline_takes_n_grace_periods`, `test_concurrent_interruption_takes_one_grace_period_not_n`.

| | Time to interrupt N vehicles |
|---|---|
| Sequential (step B) | About N × (ABORT_GRACE_S + 1 s): 6 × 4 s = 24 s in production values |
| Concurrent (step D) | About 1 × (ABORT_GRACE_S + 1 s), about 4 s |

Invariants checked concurrently:
- one interruption record per vehicle;
- exactly one interruption hold each, over its own pad, below its own layer;
- one `return_to_spawn` each;
- at most one recovery at a time;
- recovery confirmed.

Concurrency is safe here because each vehicle has its own backend, worker thread, `io_lock` and identity. No command crosses vehicles. Real link and thread timing is UNKNOWN until SITL.

---

## 9. Remaining blockers and gaps

| ID | Item | Status |
|---|---|---|
| **D-B1** | Abrupt mission-process death leaves vehicles hovering. No autopilot fallback with the official parameters. The overlay exists but activation is a decision | **BLOCKED** (decision; was B1) |
| **D-B2** | Every recovery behaviour here is mocked: real link timing, ACK latency, LAND next to another vehicle, battery depletion | **UNKNOWN** until SITL |
| **D-B3** | A scheduled descent already under way cannot be paused for a new emergency. Detected and flagged; nothing is sent | **BLOCKED** (backend pause primitive and SITL) |
| D-G1 | Stand-in backends without `_target_component` are checked by sysid only. Production always has it | Gap, test-only |
| D-P1 | Runbook revision 4 still describes a blind climb (step B), lacks exit 4 (step C), and lacks the new command ledger, `INTERRUPTED_DELIVERY_UNKNOWN` and `EMERGENCY_CONFLICT_*` states (step D) | **PLANNED** before any live run |
| D-P2 | Gate not enforced on the single-vehicle legacy path or legacy DTN guidance (recorded only) | PLANNED |
| D-G2 | `safety_timeline["commands"]` grows with every command. Small for a 15-minute 2-UAV run; not bounded | Gap |
| D-G3 | Positions used for separation are the companion's view (≤ 5 s old). Movement within that age is covered only by the 4.2 m / 3.9 m budgets | UNKNOWN live |
| — | Step B items 4 and 5 (hold with degraded GPS; real-autopilot behaviour) | Still UNKNOWN |

---

## 10. Rollback

Backup before step D: `phase_reports/phase_2F/evidence/backup_before_2F_1c_D/` (with `SHA256SUMS`, verified). From the repository root:

```bash
B=phase_reports/phase_2F/evidence/backup_before_2F_1c_D
(cd $B && sha256sum -c SHA256SUMS)                       # must be all OK first
cp $B/swarm_orchestrator.py        src/uavx/swarm_orchestrator.py
cp $B/fleet_safety.py              src/uavx/flight/fleet_safety.py
cp $B/ardupilot_interface.py       src/uavx/flight/ardupilot_interface.py
cp $B/failsafe_policy.py           src/uavx/safety/failsafe_policy.py
rm src/uavx/flight/command_delivery.py src/uavx/tests/test_phase2f_1c_d_resilience.py
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q   # expect 933 passed, 1 xfailed
```

`ardupilot_async_backend.py`, `timebase.py` and `run_swarm_mission.py` were backed up but not changed. The step A, B and C backups are untouched. The patch is `evidence/step_2F_1c_D/step_2F_1c_D.patch`, and the checksums of the changed files are in `evidence/step_2F_1c_D/SHA256SUMS_after_2F_1c_D`.

---

## 11. Can Phase E proceed?

**Yes, as a mocked step.** Phase E is recovery observability and Spot eviction. It can build on the command ledger and the new states. Nothing in this step blocks it.

**Not yet for a live run.** Before any SITL or live test:
1. the runbook must be updated (D-P1);
2. D-B1 needs a decision: either accept that a crashed mission leaves vehicles hovering, with the operator procedure, or approve the overlay;
3. D-B3 must be accepted as operator-handled or fixed in the backend.

Phase E has **not** been started.
