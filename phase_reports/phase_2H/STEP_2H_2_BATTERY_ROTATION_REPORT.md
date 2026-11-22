# Step 2H-2 (K15): Battery-Aware Rotation, Design and Feasibility

| | |
|---|---|
| Date | 2026-11-22 |
| Branch | `dev/2h-relay` (development-only mode) |
| Status | **IMPLEMENTED / UNTESTED.** Nothing executed: no tests, no simulator. Only `py_compile` was run. Every number below is **derived by hand** from the stated settings (INFERRED), not measured |
| Labels | VERIFIED (read from a primary source), INFERRED, UNKNOWN |

## 1. Rules that bound the design (primary sources)

| Fact | Source | Label |
|---|---|---|
| Sites appear between 30 s and 30 min of simulated time; **the last one always appears at exactly 30 min** | UAVSim `docs/MANUAL.md` §1 "Timing" | VERIFIED |
| `T_MAX_BATTERY: 20` min, `R_COMM: 50` m, `R_SAFE: 20` m, and "we will modify the following parameters … during the evaluation" | `meity_grand_challenge/test/params.yaml` (`d42d39e`) | VERIFIED |
| These are applied to the mission config (endurance into `safety.battery.uav_max_flight_time_s`) | `src/uavx/competition.py:apply_evaluation_params` | VERIFIED (code) |
| Apron: 24 pads, 6 m apart; fleet size set in the scenario | MANUAL §1, §4 | VERIFIED |
| `RTL` flies into the forest; return means flying to your own pad | MANUAL §1 | VERIFIED |
| **Mission end time** | Not stated anywhere available | **UNKNOWN** |
| **Recharging, battery swap or "refuelling" of landed UAVs** | Not stated | **UNKNOWN** |
| **Whether vehicles may launch mid-mission** | Not forbidden. UAVSim accepts GUIDED take-off at any time | INFERRED allowed |
| **Evaluation fleet size** | Not stated (team config `fleet_size: 1`) | **UNKNOWN** |
| **R_COMM 50 m versus the brief's 100 m** | params.yaml says 50, the brief says 100; the 29 Oct clarification document is missing (blocker K5) | **UNRESOLVED.** Kept explicit: the mission uses `comms.max_range_m`, or the evaluation file when given. Nothing is silently changed |

**Design consequences:**
- **Horizon:** `last_site_s` (1800) + `late_target_window_s` (default 120), an explicit setting.
- **Replenishment:** `replenish: none` by default, i.e. one sortie per vehicle. `recharge` is opt-in and **requires** a stated `recharge_full_s`; there is no instant recharge. A real LiPo charge (about an hour) does not help inside a 32-minute horizon anyway.
- **Endurance:** always the mission's value (from T_MAX_BATTERY). A rotation block may tighten it, never extend it, and may not loosen the sweep's reserve.

## 2. What was built (`src/uavx/flight/rotation_plan.py`; pure logic)

| Part | What it does |
|---|---|
| `usable_remaining_s` | Conservative energy: `E(1−reserve) − landing reserve − flown`. With fresh telemetry (≤ 5 s old), the **smaller** of that and `battery% × E × 0.9 − reserve − landing`. Stale or missing telemetry falls back to the time model |
| `plan_rotation` | Schedule of who holds which slot when. Relays are planned first, inner chain first. Each relief arrives `handover_overlap_s` (30 s) before the incumbent leaves. **A vehicle only gets a sortie it can complete:** climb + out + ≥ 60 s on station + back ≤ usable. Gaps are reported, and any required slot with a gap makes the verdict **INFEASIBLE**. Coincident planned withdrawals are flagged |
| `sorties_needed_per_slot`, `max_continuous_slots` | Closed-form capacity bounds |
| `slots_from_search_plan` | Builds slots from the Step 2H-1b CHECK-phase plan (relay stations, searcher strips). Relay geometry and strips are unchanged; only *who* holds a slot changes over time |
| `RotationSupervisor` | Runtime state machine; **returns actions, commands nothing.** See the invariants below |
| `rotation_config_for_mission`, `rotation_report` | Mission wiring (consistency checks) and a JSON-safe record |

**Supervisor invariants** (each has a deferred test):
1. A vehicle holds at most one slot; a slot has at most one incumbent and one incoming relief.
2. **An incumbent leaves for rotation only after its relief reports ON_STATION** (relay continuity).
3. A vehicle whose usable energy no longer covers its return plus a margin is withdrawn at once (FORCED). Coverage never overrides safety.
4. Only completable sorties are launched; a relief without enough energy is never chosen.
5. Planned withdrawals in progress ≤ `max_concurrent_withdrawals` (default 1, matching the LandingScheduler's single descent). Forced withdrawals are never blocked, but they count.
6. A relief that fails to launch, loses its link or lacks energy is replaced by the next candidate. With none left, the incumbent holds to its return threshold (HOLD_EXTENDED, reported once), then a GAP is declared.
7. Search progress (`report_progress`, `handover_state`) is kept per slot, not per vehicle, so a relieving searcher continues the sector instead of restarting it.

**Mission integration: REPORT ONLY.**
- With a `flight_backend.rotation` block, CHECK computes the schedule for the actual fleet and slots and records it in `search.rotation`, with status `PLANNED_ONLY`. A bad block is refused at construction.
- **No mid-mission launch or relief is actuated:** the hardened fleet path launches all vehicles at the start.
- **Actuation** means relaunching grounded vehicles mid-mission through the launch gate, altitude layers, the LandingScheduler and recovery. It is deferred to step 2H-3 (DT-119), since doing it untested and blind is the riskiest kind of change.

## 3. Feasibility (INFERRED, hand-derived; defaults, 5 m/s, 100 m range)

| Quantity | Value |
|---|---|
| Usable airtime per fresh vehicle | 1200 × 0.75 − 60 = **840 s** |
| Relay at about (−277, 0), 80 m from the pads (16 s each way) | on station **778 s** per sortie |
| Searcher entering at (−235, −100), about 148 m (30 s each way) | **750 s** per sortie |
| Horizon | 1800 + 120 = **1920 s** |
| Sorties to hold one slot to the horizon | relay 1 + ⌈(1874 − 778)/748⌉ = **3**; searcher 1 + ⌈(1860 − 750)/720⌉ = **3** |

**So every continuously held slot needs 3 one-sortie vehicles.**

| Fleet | Continuously held slots | Example |
|---|---|---|
| 2 | **0** | One slot to ≈ 1572 s, then a gap. Late sites cannot be guaranteed |
| 3 | 1 | One relay **or** one searcher |
| 4 | 1 (+ 1 single sortie) | — |
| 6 | 2 | 1 relay + 1 searcher (100 m range) |
| 24 (all pads) | 8 | — |

**At the official R_COMM 50 m (INFERRED):**
- Safe range 45 m; the first link reaches about 38 m because of altitude.
- A single relay line along y = 0 places relays at x ≈ −327, −282, −237, −192, −147. So about 5 relays reach across the 2G area (x ≤ −130 m, 235 m from the GCS).
- **That line only connects a corridor about ±45 m wide.** The 2G area is 200 m tall, and the whole forest 500 × 500 m. Full-area connectivity needs a 2-D relay mesh, far more than 5 (whole forest: at least about 14 along one line, many more for full width).
- **Even the minimal 5-relay line:** 5 relays + 3 searchers = 8 slots × 3 = **24 vehicles: the entire apron, with zero margin.**
- **Continuous 10 s reporting over the forest at 50 m is infeasible with any fleet the apron allows.**
- The remaining strategy is store-and-carry with late reports, which is already implemented.

**Late sites:**
- One searcher at 20 m covers about 187 m²/s (37.4 m lanes × 5 m/s). The forest is 250,000 m², about 1,340 s per pass.
- Sweeping the whole forest within the 120 s late window would take about 11 simultaneous searchers.
- **The last site cannot be guaranteed to be found within 2 minutes of appearing** with fleets this size (INFERRED).
- If the real mission end is later than 1920 s (UNKNOWN), the window grows and the conclusion softens; `late_target_window_s` is the knob.
- The revisit planner (2G-2) already prioritises the oldest lanes.

**Not feasible, and reported rather than hidden:** continuous relay plus search coverage for 32 minutes with fewer than 6 vehicles at 100 m, or with any apron-sized fleet across the whole forest at 50 m.

## 4. Static review findings (this step)

Defects found and fixed **before** writing tests:
1. A possible no-progress loop with `recharge`.
2. Forced withdrawals were not counted by the withdrawal gate.
3. Recharged vehicles were never reusable (the picker accepted only READY).
4. Relief lead time used any vehicle's pad instead of the relief's own.
5. Hold-extended de-duplication scanned the action log; it is now a per-slot flag.
6. `gap_since or now` mishandled t = 0.
7. A gap opened by a forced withdrawal was not reported; a failed incumbent was reported twice.

Also corrected: one of my own test expectations (the relay takes both vehicles in turn).

## 5. Remaining risks

| Risk | Detail |
|---|---|
| **Actuation not implemented** | The schedule is advisory until 2H-3 |
| Rule unknowns | End time, recharge, fleet size, R_COMM. Each is a parameter, not a hidden assumption |
| Energy model | Time-based plus derated telemetry. SITL battery behaviour versus T_MAX_BATTERY is unmeasured, and the 0.9 derate is a judgement |
| Hover endurance | The hover-versus-cruise consumption difference is not modelled (both use the time model) |
| Relief take-off past an active relay | Relief take-off must use the existing launch gate and altitude layers (2H-3) |


## 6. Update 2026-11-22: organizer clarifications (user-reported)

The unknowns in §1 are settled as follows. Everything above is kept unchanged as history.

| Item | Status |
|---|---|
| Radio range | **100 m** (K5 resolved). The §3 analysis at 50 m is **historical**; the 100 m rows apply |
| Recharging | **Permitted**, never instant. `recharge_full_s` must be the real charge time; it is still UNKNOWN as a number |
| Mission end | **No fixed end**; POI spawning ends at 30 min (all 10 have appeared by 1800 s) |
| Mid-mission relief launches (2H-3) | **Optional**; deprioritised |

**Consequence:** a single sortie cannot see POIs that spawn after about 900 s, so later launches *are* needed. Step 2H-4 provides them as sequential, complete mission waves (`STEP_2H_4_MISSION_CAMPAIGN_REPORT.md`), not as live relief handovers.
