# Step 2H-4: Multi-Wave Mission Campaign (late-POI coverage)

| | |
|---|---|
| Date | 2026-11-22 |
| Branch | `dev/2h-relay` (development-only mode) |
| Status | **IMPLEMENTED / UNTESTED.** Nothing executed (no tests, no simulator); only `py_compile` and YAML parsing. Numbers below are hand-derived (INFERRED) |
| Requirements basis | Organizer clarifications, user-reported 2026-11-22: 100 m radio; recharge permitted (never instant); **POI spawning ends at 30 min and the mission does not end then**; relief launches optional |

## 1. Reconciliation audit (first task of the 2026-11-22 brief)

| Check | Finding | Label |
|---|---|---|
| Branch / backup | `dev/2h-relay` = `techfest/dev/2h-relay` = `4fc3f6a` before this step; `main` `21ae30f`; only the deliberate local `CURRENT_RUN_ID` edit and the `.ppm` dump uncommitted | VERIFIED |
| Code ending the mission at 30 min | **None.** The legacy loop's ceiling is `MISSION_MAX_DURATION_S` = 2700 s (45 min) with RTH at 2520 s (`config.py:17-18`). The 2G/2H flight configs bound a *test* flight (sweep 600 sim-s, wall deadline 1800 s) | VERIFIED (code) |
| **The real gap** | The hardened search mission is **one sortie**: every vehicle launches at t = 0 and has about 840 s of usable airtime (1200 × 0.75 − 60). **Nothing is airborne after about 900 s, so POIs that spawn between about 900 s and 1800 s are never searched for.** | VERIFIED (code) + INFERRED (timing) |
| Active 50 m assumptions | None in active configs: mission configs and `competition_constraints.yaml` already use 100 m. Updated text: `competition.py` docstring, `competition_constraints.yaml` comment, `rotation_plan.py` docstring, roadmap K5 and K15 (dated notes, history kept), 2H-1 and 2H-2 reports (dated updates). An evaluation file still configures its run; the new `competition.clarification_findings()` reports a value that differs from 100 m, which is how a stale shipped 50 m file would surface | VERIFIED |
| Are later launches genuinely needed? | **Yes.** Late POIs exist by rule, and one sortie ends at about 900 s. **Live relief handovers (2H-3) are not needed:** the mission has no fixed end, so a short gap between complete waves only delays finding a POI, it does not lose it. 2H-3 stays deprioritised | INFERRED |

## 2. Design (`src/uavx/mission_campaign.py`, `scripts/run_mission_campaign.py`)

**Waves:**
- A campaign flies **sequential waves**. Each wave is one complete, unchanged `SwarmOrchestrator` run on the hardened fleet path: take-off gate, altitude layers, relay plan (2H-1b), sweep with revisits (2G-2), and confirmed recovery.
- Waves never overlap, so no new concurrent-fleet logic was added.

**Carried between waves:**
1. **Delivered markers:** registry state `GCS_CONFIRMED` or `LATE`, meaning the GCS holds the report and verified evidence. They are passed as `known_reported_marker_ids`; the camera pipeline then neither detects nor reports them again, though sightings are still logged.
   - **No duplicate target reports across waves.**
   - A marker that was only detected, or whose report is still being carried, is **not** carried over, so a later wave can report it.
2. **Per-vehicle energy:**
   - flown time since the last full charge, estimated conservatively from the wave's simulated span (or a full charge when unknown);
   - when the vehicle is ready again: landing + `turnaround_s` + `recharge_full_s` of **simulated** time. **No instant recharge.**
3. **World simulated time (a lower bound):** the largest autopilot `time_boot` at the wave's end, or the reporting world clock. Boot offsets only make it smaller, so the campaign never concludes that spawning is over too early.

**Rules:**

| Rule | Behaviour |
|---|---|
| Completion | Every marker 0–9 delivered **and** simulated time ≥ 1800 s |
| Hard stops, no further launch | Recovery other than `CONFIRMED_LANDED_DISARMED` (including missing); a wave that raised; an operator stop |
| Budgets | `max_waves`, and `max_campaign_sim_s` (3600; a **team** bound, since no official end exists) |
| Fleet exhaustion | Reported when no vehicle can fly a minimum sortie (300 s) and none will recharge in time |
| Retirement | A vehicle isolated or failed in a wave never flies again in that campaign |

**Recharge waits:** simulated time comes from a **passive** probe (listens for `SYSTEM_TIME`, sends nothing). Without a probe, a needed wait is reported as fleet exhaustion, not guessed.

**Configuration:**
- `config/campaign_default.yaml` (recharge 0 until the real charge time is known);
- `config/uavsim_2uav_campaign.yaml`, a copy of the 2H-1b relay mission with revisits on, a 720 sim-s sweep (the relay energy check stays at 787 ≤ 840) and a 3600 s per-wave wall deadline. Every change is listed in its header.

## 3. Feasibility under the confirmed rules (INFERRED)

Each wave lasts about 840 s airborne plus take-off, landing and setup, so waves start roughly every 900–1000 simulated seconds.

| Recharge time | Vehicles needed to keep waves going through ~2700 s |
|---|---|
| None, or longer than ~2 waves (e.g. a 3600 s LiPo charge) | About **3 × wave size** distinct vehicles (3 waves to pass 1800 s with margin); with wave size 2, that is **6** |
| ≤ about 900 s | Wave-1 vehicles are ready again for wave 3: **2 × wave size** |

- **Gaps:** between waves, the area is unsearched for the landing + take-off + connect time (an estimated 1–3 sim-minutes). A POI appearing in that gap is found by the next wave, which is acceptable because the mission has no fixed end.
- **The real charge time is the deciding unknown number.**
- **Recommended wave composition:** 1 relay + 1 searcher (100 m range), or searchers only if the relay's coverage benefit is not worth a vehicle. That is a run-time choice in the wave config.

## 4. Static review findings (fixed before writing tests)

1. Per-vehicle airtime was read from a field the stack never records. It now uses a conservative wave-span estimate.
2. The probe endpoint used a non-existent `endpoints` attribute. It now uses `UAVSimVehicle.mavlink_endpoint`.
3. Adding a 100 m warning inside `apply_evaluation_params` would break an existing tested contract (`test_phase2e_targets_and_integration.py:172`). It became a separate `clarification_findings()`.
4. A dated note inserted between roadmap table rows broke the markdown table. It moved to a §0 updates section.

## 5. Risks and integration dependencies

- **None of it has run.** T0 tests DT-130 to DT-136, then a mocked two-wave run, then live.
- **The per-wave startup path is unexercised:** a new orchestrator reconnecting to SITL vehicles that already flew and landed in the same UAVSim session. Stale MAVLink state and EKF origin after landing are UNKNOWN until T1.
- **Search state is not carried:** each wave re-sweeps its strips from the start, and lane staleness from earlier waves is not used. That is acceptable (any area can get new POIs) but not optimal. PLANNED improvement.
- **Battery behaviour in the simulator:** SITL's battery model versus T_MAX_BATTERY, and what "recharge" means in UAVSim and in Webots, is UNKNOWN. It is handled purely by the campaign's accounting.
- **Webots compatibility:** the campaign uses only the existing contracts (manifest v4, MAVLink, camera framing), so it is simulator-independent by construction. No adapter assumptions were added.
