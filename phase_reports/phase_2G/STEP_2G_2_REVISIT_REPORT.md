# Step 2G-2: Dynamic-Target Revisits, Live-Search Runbook and Pre-Flight Tools (MOCKED or OFFLINE ONLY)

| | |
|---|---|
| Date | 2026-11-21 |
| Base | `main` `9a6248c` (step 2G-1) |
| Scope | Code, tests and documentation. **Nothing was flown, armed or launched; the 0.50 pre-arm RTF gate is unchanged; no organizer asset or Azure resource was touched** |
| Labels | VERIFIED (code, test, offline run), PLANNED, UNVERIFIED (never live), BLOCKED |

## 1. Dynamic-target revisit policy (VERIFIED: code and mock)

**Module:** `src/uavx/flight/search_sweep.py`, extended in place.

**`CoverageTracker`:**
- Keeps one record per lane of the vehicle's own strip: a stable `lane_id` (strip index, lane index), the **simulated** time of the last complete pass, and a visit count.
- A lane counts only when its far end is reached.

**`plan_revisit`** (deterministic; no clocks, no randomness, ties break on lane id):

| Rule | Detail |
|---|---|
| **No pointless repeats** | A lane is a candidate only when its last visit is at least `min_revisit_interval_sim_s` old (default 120). Nothing due gives `NONE_DUE` |
| **Budget** | min(remaining `max_search_sim_s`, endurance × (1 − `endurance_reserve_fraction`) − flight time used − `landing_reserve_sim_s`). Endurance defaults to `safety.battery.uav_max_flight_time_s` |
| **Return-to-pad reserve** | Each candidate is added oldest first only if the **whole round including the flight back to the pad** still fits; otherwise it is skipped. An empty result says why: `INSUFFICIENT_ENDURANCE` or `INSUFFICIENT_TIME` |
| **Routing** | Nearest-first; each lane is entered at its nearer end |
| **Geofence and altitude** | Only the vehicle's own, already geofence-validated lane waypoints are used, at its own layer. Separation is preserved by construction (a test asserts every revisit point is a planned waypoint) |
| **Multi-UAV** | One tracker per vehicle per strip. The `lane_id` stays stable, so a later allocator can move lanes between vehicles. The current assignment is the 2G-1 strip split |
| **Hidden data** | Hidden target coordinates are never an input |

**Orchestrator** (`_run_search_sweep`):
- After the first full pass and with `revisit: 1`, rounds are planned and flown through the same command gate. The deadline, stop requests, safety events, isolation, leg timeouts and budget all apply.
- When nothing is due yet, the vehicle holds and waits (bounded, `_wait_sim`) only if the wait plus the way home fits the budget.
- The budget running out during revisits ends them normally, as `SEARCH_COMPLETE` with `revisit_end=BUDGET_EXHAUSTED`, then recovery.
- Every planning decision is logged in `fleet_diagnostics.search.revisit_plans`, and per-lane visits in `search.coverage`.
- Revisits stay **off** in `config/uavsim_1uav_search_sweep.yaml` (`revisit: 0`) for the first live search.

**No duplicate reports** (VERIFIED, existing behaviour, now tested for revisits):
- the camera pipeline never re-detects a marker id it has already confirmed;
- the GCS receiver counts any duplicates;
- a marker seen again five simulated minutes later is not re-reported, while a newly appeared marker is.

## 2. Pre-flight tools (VERIFIED offline)

| Tool | Purpose | Evidence |
|---|---|---|
| `scripts/check_camera_frames.py` | Read-only camera stream check before the mission. Frames must be attributed to the vehicle on exactly its manifest topic, 640×480 with size = step × height, with strictly increasing simulated stamps, no foreign stream and no protocol error | Pass and fail-closed cases; one end-to-end test over the real wire format and `FrameReceiver` |
| `scripts/search_plan_check.py` | Builds the plan exactly as the mission does (loader, manifest binding, selection, altitude plan, `SearchSweep.plan`) and checks geofence margins, budget, ceiling and first-pass endurance | **PASS on the real run-01 manifest:** 4 lanes at 20 m, minimum geofence margin 150 m, first pass 348 against 900 sim-s usable, camera topic attributed |

## 3. Runbook (documentation; not executed)

`phase_reports/phase_2G/RUNBOOK_2G_LIVE_SEARCH_1UAV.md`, revision 1. It is a delta on the Phase 2F runbook revision 11 with `NV=1`. Every 2F gate is reused unchanged. It adds:
- the shared-worker `SIM_LOCK`;
- G3: camera bridge start and frame validation;
- G4: manifest compatibility and plan check;
- G6: the search mission command, a T0+1500 s deadline, and the shifted §10 decision times;
- G8: detection and GCS reporting checks;
- G9: bridge and lock cleanup;
- G10: acceptance criteria;
- the authorization template;
- the checksums `evidence/SHA256SUMS_2G_L1`.

All 8 bash blocks parse (`bash -n`).

## 4. Tests

| Suite | Result |
|---|---|
| `src/uavx/tests/test_phase2g_2_revisit.py` (new, 30) | **30 passed** |
| `src/uavx/tests/test_phase2g_1_search_sweep.py` | 29 passed |
| Mutation checks on `plan_revisit`: (a) budget check removed; (b) minimum-interval filter removed; (c) endurance reserve removed | **All three detected:** 4, 2 and 1 failing tests respectively |
| Full offline suite (main VM) | **1304 passed, 1 xfailed**, rc 0, 728 s (1274 + 30 new). `evidence/pytest_full_after_2G_2.txt`. Runbook checksums: `evidence/SHA256SUMS_2G_L1` (10 files) |

The 30 new tests cover:
- **Planner:** lanes and stable ids; recently searched lanes not repeated; revisits after first coverage (oldest first, nearest-routed, only planned points); a budget that keeps the oldest and skips what does not fit; insufficient endurance; insufficient mission time; determinism and tie-breaking; 5 bad-setting refusals.
- **Orchestrator:**
  - a first pass followed by revisits, only inside the own strip and layer, then a safe return;
  - no revisit without endurance, still with a safe return;
  - waiting while nothing is due, then revisiting;
  - a deadline during a revisit (nothing sent after the stop);
  - a safety interruption during a revisit;
  - 2 UAVs revisiting only their own strip and layer;
  - revisits off keeping the single-pass behaviour.
- **Reporting:** no duplicate report on revisit, while a new marker is reported.
- **Tools:** camera check (pass, 5 fail-closed cases, end-to-end wire format) and plan check (pass on the real manifest, geofence failure, legacy-path and endurance failures).

## 5. Unresolved

1. **Live flight is BLOCKED** by the unchanged 0.50 pre-arm gate (1 UAV ground 0.451–0.483).
2. The revisit timing values (120 s interval, 0.25 reserve, 60 s landing reserve) are planning defaults, not calibrated against the official 30-minute spawn schedule or measured battery drain (PLANNED: a kinematic harness, roadmap #4).
3. Lane-level coverage ignores footprint overlap between neighbouring lanes and the time a site needs to be in view. A finer cell grid is PLANNED if the harness shows a gain.
4. Multi-UAV lane reallocation when a vehicle drops out is supported by the data model (`lane_id`), but no allocator moves lanes yet (PLANNED).
5. Live UNVERIFIED: bridge-to-receiver on the fleet path, detection at 5 m/s, waypoint arrival tolerance, leg-timeout sizing at live RTF.
