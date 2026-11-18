# Phase 2F-1c-C — Battery-Aware Landing Scheduler

**Date:** 2026-11-14
**Scope:** code and mocked tests only. Fake vehicles and mocked MAVLink only.
**Not done in this step:**
- no Gazebo, ArduPilot, MAVProxy or SITL execution;
- no worker, Docker, SSH or Azure operation;
- no physics, world or parameter change; overlay OFF;
- no commit or push.

> Nothing here is a physical or simulated flight validation. Every result comes from pure scheduler logic or from
> the orchestrator driving fake backends inside pytest. Real-autopilot behaviour stays **UNKNOWN**.

## 1. Outcome

| Item | Status |
|---|---|
| Each vehicle's own battery assessed with age and validity; missing, stale, invalid or −1 is UNKNOWN, never healthy | VERIFIED (mocked) |
| Dynamic priority: CRITICAL, then UNKNOWN, then LOW, then NORMAL; within a tier, the existing order (lowest layer, then sysid) | VERIFIED (mocked) |
| A priority change only when the safety checks pass; otherwise refused, recorded and flagged for the operator | VERIFIED (mocked) |
| Never two simultaneous descents, even if `max_concurrent_descents` > 1 | VERIFIED (mocked) |
| No command to a vehicle whose link or identity is not confirmed (release, stuck handling) | VERIFIED (mocked) |
| A recovery that needed a human is never reported as a success (exit 4) | VERIFIED (mocked) |
| Tests with 2, 4 and 6 fakes | VERIFIED (mocked): 100 new tests |
| Full regression | VERIFIED (mocked): 933 passed, 1 xfailed, rc 0 (833 + 100 new) |
| Fault injection (17 mutations) | VERIFIED (mocked): 17 of 17 detected |
| How real ArduPilot reports battery, and how it reacts in a real recovery queue | UNKNOWN |

## 2. Problems that were fixed

Before this step, `_recover_fleet_staggered`:
- released vehicles strictly lowest layer first, so a critical vehicle on a higher layer waited behind every lower one;
- awaited each vehicle's guarded return with `asyncio.wait_for` for up to 900 s **without looking at any waiting vehicle's battery**;
- sent the return, and the emergency landing for a stuck vehicle, without checking the link.

## 3. Scheduler architecture

**`src/uavx/flight/fleet_safety.py`** (pure logic, no I/O):

| Element | Role |
|---|---|
| `BatteryLevel`, `BatteryAssessment` and `assess_battery(pct, raw, age_s, low, critical, stale)` | One vehicle's own reading becomes NORMAL, LOW, CRITICAL or UNKNOWN. The value, its **age**, validity and the reason are always kept together |
| `BATTERY_PRIORITY_TIER` | CRITICAL 0, UNKNOWN 1, LOW 2, NORMAL 3 |
| `LandingScheduler.next_release(positions, batteries, links, fresh)` | Releases at most one vehicle, only when no descent is active. Candidates are sorted by tier, then by the default order |
| `priority_change_safe(name, positions, fresh)` | The checks for releasing ahead of the default order (§5) |
| `review_waiting(batteries, positions)` | During an active descent, any queued vehicle with an urgent battery is recorded and flagged for the operator. No command is sent |
| `active_descents`, `require_operator`, `decisions`, `operator_interventions` | Records. Identical repeated evaluations are recorded once |
| Legacy call `next_release(positions)` | Unchanged behaviour (no battery input), except the hard limit of one descent |

**`src/uavx/swarm_orchestrator.py`:**

| Element | Role |
|---|---|
| `_battery_assessments(vehicles)` | Each vehicle's own `battery_percentage`, `iface.battery_remaining_raw` and `rx_age_s("battery")`. Thresholds come from the vehicle's `FailsafePolicy` (20 / 10 / 30 s; unchanged). Every level or reason change is written to `safety_timeline["battery_events"]` with its age. The latest reading is kept in `battery_evidence` |
| `_positions_fresh` | Position message age ≤ 5 s (`LINK_FRESH_WALL_S`) |
| `_commandable` (from step B) | Used as the link evidence: identity, plus position and heartbeat ≤ 5 s |
| `_recover_vehicle_monitored` | Replaces `asyncio.wait_for`. The released vehicle's return runs as a task. Each 0.5 s tick it reviews the waiting vehicles' batteries and records any degradation of the descending vehicle. The timeout is unchanged (900 s) |
| `_retire_unreachable` | A queued vehicle that cannot be commanded is never released. Once nothing else can proceed and it has been unreachable for the link-lost window (15 s, the policy value), its last position is protected (BLOCKED, `NOT_COMMANDABLE`) and the operator is flagged. **No command is sent** |
| Stuck vehicle (pad permanently blocked) | `land_if_open_ground` only if the vehicle is commandable; otherwise `PAD_BLOCKED_NOT_COMMANDABLE` and the operator is flagged |
| `_confirm_fleet_recovery` | All landed and disarmed, but with operator interventions recorded, gives `LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED` and termination `RECOVERY_OPERATOR_INTERVENTION` |

**`scripts/run_swarm_mission.py`:**
- `RECOVERY_OPERATOR_INTERVENTION` gives **exit 4**: everything is down, but the run is not a success.
- Exit 3 (`RECOVERY_UNCONFIRMED`) is unchanged and takes precedence.

**Unchanged:**
- `battery_safety_monitor.py`, `failsafe_policy.py` (checksum-verified identical), the async backend, the interface and guarded RTS;
- all thresholds, the mission configuration, physics and parameters.

## 4. Battery-priority rules

| Reading | Level | Priority |
|---|---|---|
| fresh (≤ 30 s), 10 % < pct ≤ 20 % | LOW | 2 |
| fresh, pct ≤ 10 % | CRITICAL | 0 |
| fresh, pct > 20 % | NORMAL | 3 |
| `SYS_STATUS.battery_remaining == -1` (the old % is still on the state) | UNKNOWN (`AUTOPILOT_UNKNOWN(-1)`) | 1 |
| no battery message ever (the default 100 % on the state) | UNKNOWN (`NO_BATTERY_MESSAGE`) | 1 |
| age > 30 s, or a non-finite or negative age | UNKNOWN (`STALE`) | 1 |
| pct not a number (including bool or str), NaN, < 0 or > 100 | UNKNOWN (`INVALID_VALUE`) | 1 |

- Within a tier, the default order applies: lowest layer, then sysid.
- Known-critical goes before UNKNOWN: a vehicle that is certainly about to run out outranks one whose state is unknown.
- UNKNOWN goes before LOW and NORMAL.
- **Urgent** means CRITICAL or UNKNOWN. An urgent vehicle that cannot be released, or that waits behind an active descent, always flags the operator.

## 5. Safety invariants (each one enforced in code and tested)

1. **At most one released descent.** `next_release` returns nothing while any vehicle is RECOVERING, whatever `max_concurrent_descents` says.
   - Emergency or failsafe landings stay outside the queue and are protected by their zone. That is the existing design, kept by `test_emergency_is_separate_from_the_queue`.
   - See §9, item 1.
2. **No command without a confirmed link and identity.** A vehicle that is not commandable is never released, and gets no emergency landing when stuck.
3. **A priority change** (releasing a vehicle ahead of a releasable vehicle earlier in the default order) **only when all of these hold:**
   - its own position and every other non-landed vehicle's position are present and **fresh** (≤ 5 s);
   - its whole recovery path conflicts with **no other airborne vehicle**, using `paths_conflict` with the existing horizontal (4.2 m) and vertical (3.9 m) budgets. The path is three parts:
     - the vertical move to its layer at its current position;
     - the transit at its layer to its pad;
     - the descent column over its pad;
   - its descent column and pad are clear of every protected zone (`column_clear`), which covers landing-zone availability.
4. **A refused change preserves the safe state.**
   - No command is sent to the refused vehicle; it keeps holding at its layer.
   - The default order continues, because that is the existing safe plan.
   - The refusal and its reason are recorded, and the operator is flagged.
5. **No pre-emption.** A vehicle that becomes critical while another descends waits: no second descent and no conflicting command. It is recorded, the operator is flagged, and it is released next (as a priority change, with the checks above).
6. **Never a false success.** Any operator intervention gives `LANDED_DISARMED_OPERATOR_INTERVENTION_REQUIRED` and exit 4. A vehicle still airborne gives `RECOVERY_UNCONFIRMED` and exit 3, as before.
7. **Isolation.** Every command goes to the released vehicle's own backend. Tests check that each vehicle gets exactly one return and that its bound sysid matches.

## 6. Tests

New file `src/uavx/tests/test_phase2f_1c_c_landing.py`: 27 test functions, **100 test cases** with parametrisation. They use pure `LandingScheduler` checks, plus `LandFake`, which extends the step B `ClimbFake` with a slow return, hooks during the return, and a concurrency peak counter.

| Requirement | Tests (n = 2, 4, 6 unless noted) |
|---|---|
| Normal, low, critical, missing, invalid, stale, −1 readings | `test_battery_assessment_fails_closed_and_keeps_age_and_validity` (13 cases); `test_orchestrator_bad_battery_readings_are_unknown_and_recorded` (missing / stale / invalid / −1 × n) |
| One critical vehicle waiting in the queue | `test_critical_vehicle_waiting_in_queue_gets_priority_when_safe`; `test_orchestrator_critical_vehicle_lands_first_identity_and_isolation_intact` |
| Both or all low | `test_all_low_battery_keeps_the_default_order`; `test_orchestrator_all_low_keeps_default_order` |
| UNKNOWN never healthy | `test_unknown_battery_is_never_treated_as_healthy` (4 kinds × n); `test_known_critical_goes_before_unknown_and_unknown_before_low` |
| Degradation during a descent | `test_urgent_battery_waiting_behind_an_active_descent_requires_an_operator`; `test_orchestrator_battery_degradation_while_another_descends`; `..._of_the_descending_vehicle_is_recorded_only` |
| One vehicle loses its link | `test_link_lost_vehicle_is_never_released_even_if_critical`; `test_orchestrator_permanent_link_loss_sends_nothing_and_is_not_a_success`; `test_orchestrator_stuck_vehicle_without_a_link_gets_no_emergency_command` |
| Identity | `test_identity_mismatch_is_never_released`; the identity assertions in the orchestrator tests |
| Landing zone occupied | `test_landing_zone_occupied_blocks_the_critical_vehicle_and_requires_an_operator` |
| Conflicting descent corridors | `test_crossing_recovery_path_refuses_the_priority_change`; `test_vehicle_inside_the_descent_column_blocks_the_critical_vehicle` |
| Position freshness | `test_stale_position_of_any_other_vehicle_refuses_the_priority_change`; `test_stale_own_position_refuses_the_priority_change` |
| Priority change during recovery | `test_orchestrator_battery_priority_changes_during_recovery` |
| Repeated priority changes | `test_orchestrator_repeated_priority_changes_never_double_command` (battery flapping every 0.1 s during a descent); `test_repeated_identical_evaluations_are_recorded_once` |
| Simultaneous safety events | `test_orchestrator_simultaneous_safety_events` (n = 4, 6: two critical and one link-lost vehicle) |
| Two descents never allowed | `test_never_two_descents_even_if_configured` (`max_concurrent_descents=3`); `LandFake.peak == 1` in every orchestrator test |
| Invariants under random input | `test_randomised_invariants` (5 seeds × n, 200 steps each) |
| Nominal unchanged | `test_orchestrator_nominal_recovery_unchanged` |

**Existing tests adjusted.** Two tests in `test_phase2f_1c0_safety.py` changed; no assertion was removed and both changes are documented in the code. The pre-step-C copy is in `evidence/backup_before_2F_1c_C/`.

1. `test_critical_battery_with_position_goes_through_the_staggered_queue`
   - It asserted the pre-step-C order `[V0, V1]` through the helper's `both=True`, which directly contradicts this step's requirement.
   - It now calls the helper with `both=False`. Every other helper check is kept: recovery started and completed, `CONFIRMED_LANDED_DISARMED`, nothing airborne, and every fake landed and disarmed.
   - It asserts `recovery_order == [V1, V0]`, the same strength as before.
   - It adds an assertion that a `PRIORITY_CHANGE` decision was recorded.
2. `test_link_loss_suspends_one_vehicle_while_the_other_completes_its_leg`
   - The old pass depended on `SafeFake.return_to_spawn` reporting success even though the vehicle's position was 20 s stale. The real guarded return would end `TELEMETRY_LOST`.
   - Step C correctly sends no command, so recovery is unconfirmed.
   - The scenario is now a **transient** loss: the link returns when recovery starts, which is the policy's "suspend, resume on recovery" case. All assertions are unchanged.
   - Permanent loss is covered by the new link-loss tests above.

## 7. Results

| Run | Result | Status |
|---|---|---|
| Baseline before step C (from step B) | 833 passed, 1 xfailed | VERIFIED |
| First full run after the change | 830 passed, 3 failed: the two tests in §6 and `test_emergency_is_separate_from_the_queue`. The last one was fixed by **reverting my rule**, not by changing the test (see §9, item 1) | VERIFIED |
| New file | 100 passed, about 21 s | VERIFIED (mocked) |
| Full suite after step C, before the last stuck-vehicle test was added | 932 passed, 1 xfailed, rc 0 (`pytest_full_after_C.txt`) | VERIFIED (mocked) |
| **Final full suite** (`~/uavx-env/bin/python -m pytest -p no:cacheprovider -q`, same command as the baseline) | **933 passed, 1 xfailed**, rc 0, 322 s (`pytest_full_after_C_final.txt`) | VERIFIED (mocked) |

## 8. Fault injection

`evidence/step_2F_1c_C/mutate_c.py` applies one mutation at a time to the source. The new test file is then run against it. After each mutation, both source files are restored from `evidence/step_2F_1c_C/good/` and their sha256 is checked (`run_mutations_c.sh`).

| Mutation | Safeguard disabled | Result |
|---|---|---|
| `C01_no_battery_priority` | battery priority ordering | DETECTED: 52 failed, 48 passed in 21.40s |
| `C02_unknown_ranked_as_healthy` | UNKNOWN ranked above LOW and NORMAL | DETECTED: 25 failed, 75 passed in 21.16s |
| `C03_stale_battery_accepted` | stale battery check | DETECTED: 8 failed, 92 passed in 20.90s |
| `C04_invalid_percentage_accepted` | invalid percentage check | DETECTED: 9 failed, 91 passed in 20.93s |
| `C05_minus_one_ignored` | autopilot −1 check | DETECTED: 8 failed, 92 passed in 20.91s |
| `C06_two_descents_allowed` | one-descent limit | DETECTED: 21 failed, 79 passed in 21.03s |
| `C07_link_ignored_at_release` | link and identity check at release | DETECTED: 19 failed, 81 passed in 16.31s |
| `C08_priority_change_unchecked` | priority-change safety check (whole) | DETECTED: 12 failed, 88 passed in 20.95s |
| `C09_freshness_ignored` | position freshness in a priority change | DETECTED: 7 failed, 93 passed in 20.90s |
| `C10_corridor_ignored` | recovery-path crossing check | DETECTED: 3 failed, 97 passed in 20.89s |
| `C11_waiting_not_flagged` | operator flag for an urgent vehicle waiting behind a descent | DETECTED: 6 failed, 94 passed in 20.89s |
| `C12_intervention_reported_as_success` | no false success when an operator intervened | DETECTED: 3 failed, 97 passed in 20.85s |
| `C13_recovery_wait_unmonitored` | battery monitoring during a descent | DETECTED: 4 failed, 96 passed in 20.88s |
| `C14_stuck_commanded_without_link` | no emergency command to a stuck vehicle without a link | DETECTED: 1 failed, 99 passed in 20.86s |
| `C15_urgent_unreleasable_not_flagged` | operator flag for an urgent vehicle that cannot be released | DETECTED: 9 failed, 91 passed in 20.92s |
| `C16_no_dedupe` | recording repeated decisions once | DETECTED: 1 failed, 99 passed in 20.88s |
| `C17_refused_change_not_flagged` | operator flag for a refused priority change | DETECTED: 5 failed, 95 passed in 20.87s |

## 9. Known limitations and decisions for the user

1. **"Never two simultaneous descents": how it is interpreted.**
   - The scheduler never releases a second descent. A failsafe or emergency landing (the autopilot's own, or a forced landing) is outside the queue and does **not** block it, as in the existing design.
   - I first made an airborne emergency landing block the queue. That broke `test_emergency_is_separate_from_the_queue`, and it was also hazardous: an emergency landing that never confirms (for example, a dead link) would starve every other vehicle's recovery. I reverted it.
   - So an emergency landing and one scheduled descent **can overlap in time**, separated only by the existing zone protection (4.2 m horizontal). **Decision for the user:** whether to block the queue during an emergency landing for a bounded time.
2. **Releases in the default order keep the pre-step-C geometry checks:** layer order, descent column and protected zones. Full position freshness and the transit-corridor check are required **only for a priority change**. Making the default path equally strict would change existing recovery behaviour, and a single stale vehicle could stall the whole queue. **Candidate for step D** (link-loss audit).
3. **No pre-emption.** A vehicle that turns critical while another descends waits for that descent to finish, up to 900 s. Its own autopilot battery failsafe is the only protection meanwhile, and that is **UNKNOWN** and unaudited here. It is recorded and flagged for the operator, but nothing automatic acts.
4. **An unreachable vehicle is retired after 15 s** (link-lost window) once nothing else can proceed. If its link comes back later, it is not re-queued; it stays BLOCKED, flagged for the operator and tracked by the confirmation step. This fails closed.
5. **A refused priority change flags the operator even for LOW** (not urgent) vehicles, as the brief requires. That is stricter than strictly necessary; it can be relaxed if the user wishes.
6. **Effective battery value.** `state.battery_percentage` is the backend's *effective* value: the autopilot report capped by the simulation endurance model (`effective_battery_pct`). The raw −1 is checked separately. Whether real ArduPilot SITL reports `battery_remaining` reliably, and how often, is **UNKNOWN**.
7. **Mocked only.** Message timing, the real guarded-RTS duration and real link behaviour are not modelled. The fakes' return takes 0.05 to 1.4 s, while a real one takes minutes.
8. **Exit 4 is new.** The runbook (revision 4) does not know it yet, and still describes the old blind 240 s climb (from step B). Both must be revised before any live run (**PLANNED**).
9. **Thin mutation coverage.** C14 (no emergency command to a stuck vehicle without a link) and C16 (recording repeated decisions once) are each detected by exactly one test.

## 10. Files modified

| File | Change |
|---|---|
| `src/uavx/flight/fleet_safety.py` | 177 lines added, 9 removed |
| `src/uavx/swarm_orchestrator.py` | 122 lines added, 14 removed |
| `scripts/run_swarm_mission.py` | 5 lines added (exit 4) |
| `src/uavx/tests/test_phase2f_1c0_safety.py` | two tests adjusted (§6) |
| `src/uavx/tests/test_phase2f_1c_c_landing.py` | new (492 lines, 100 cases) |
| `phase_reports/phase_2F/STEP_2F_1C_C_REPORT.md`, `PAUSE_CHECKPOINT.md` | docs |

Evidence is in `phase_reports/phase_2F/evidence/step_2F_1c_C/`:
- `step_2F_1c_C.patch`;
- `good/`;
- `mutate_c.py` and `run_mutations_c.sh`;
- `mutation_results.txt`;
- `pytest_full_after_C.txt` and `pytest_full_after_C_final.txt`;
- `SHA256SUMS_after_2F_1c_C`.

## 11. Rollback

Pre-step-C copies, with SHA256SUMS, are in `phase_reports/phase_2F/evidence/backup_before_2F_1c_C/`. To roll back:

```
B=phase_reports/phase_2F/evidence/backup_before_2F_1c_C
cp $B/fleet_safety.py src/uavx/flight/fleet_safety.py
cp $B/swarm_orchestrator.py src/uavx/swarm_orchestrator.py
cp $B/run_swarm_mission.py scripts/run_swarm_mission.py
cp $B/test_phase2f_1c0_safety.py src/uavx/tests/test_phase2f_1c0_safety.py
rm src/uavx/tests/test_phase2f_1c_c_landing.py
```

That restores the step B state (833 passed, 1 xfailed). The step A and B backups and evidence have not been touched.

## 12. Can step D proceed?

**Yes, from a code-safety point of view, subject to the user's go-ahead.**
- Step C's acceptance items are met on fake vehicles: battery handling, safe prioritisation, the unsafe-situation rules, tests with 2, 4 and 6 fakes, fault injection (17 of 17), and no regression (933 passed, 1 xfailed).
- Nothing in §9 blocks step D. Items 2 and 4 fit step D's link-loss audit. Item 1 is a decision for the user.
- Items 3, 6 and 7 can be closed only by a supervised live run, which is not authorised.

Before any live run, runbook revision 4 must be updated for the interruptible climb (step B) and exit 4 (step C). That update is **PLANNED**, not done.

Step D (link loss and crash audit) has **not** been started. It needs the user's go-ahead. Live flight testing remains **unauthorised**.
