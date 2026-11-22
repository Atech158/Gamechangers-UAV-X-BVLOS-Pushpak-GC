# Step 2H-5: Persistent Search Coverage Across Mission Waves

| | |
|---|---|
| Date | 2026-11-22 |
| Branch | `dev/2h-relay` |
| Status | **IMPLEMENTED / UNTESTED.** Nothing executed; only `py_compile`. All test expectations derived by hand |

## 1. Architecture

```
wave k:  CampaignState.coverage (CoverageHistory)
           |  WaveRequest.coverage_history (dict)
           v
         SwarmOrchestrator(coverage_history=...)
           CHECK:   CoverageHistory.from_dict(..., expect_extent = this mission's search area)
                    -> invalid: SEARCH_PLAN_REJECTED before any movement
                    SearchSweep.plan(..., lane_last_seen)    (via relay_plan.plan_search_with_relays)
                    -> each strip's SAME lanes, ordered: never-observed / unresolved first, then oldest
           SEARCH:  a lane that passes the EXISTING imaging rule (far end reached + camera frame within 3 s +
                    no camera gap), with the camera pipeline running, is appended to search.observed_lanes
                    with absolute sim times (latest autopilot time_boot at SEARCH start + elapsed)
           |  fleet_diagnostics.search.observed_lanes
           v
         wave_result_from_summary -> WaveResult.observed_lanes, .unresolved
         apply_wave: validate every lane (own vehicle, finite ordered times inside the wave's window),
                     credit with the lane START time (conservative), flag unresolved detections,
                     clock regression -> STOPPED_INCONSISTENT without merging
           |  campaign_record.json (schema 2): coverage + unresolved + waves + vehicles
           v
wave k+1 (or resume_campaign after a restart, explicit --resume only)
```

| Component | File | Role |
|---|---|---|
| `CoverageHistory` | `src/uavx/coverage_history.py` (new) | Fleet-independent grid (25 m) of the last **confirmed** observation per cell, plus observation counts and unresolved-detection flags. Validated persistence |
| Lane ordering | `src/uavx/flight/search_sweep.py` `lanes(…, lane_last_seen)` | Same lanes, staleness order; **no history = exactly the old boustrophedon code path** |
| Wiring | `src/uavx/flight/relay_plan.py`, `src/uavx/swarm_orchestrator.py` | Ordering in CHECK; observation records in SEARCH (`observed_lanes`, `coverage_clock`, `coverage_credit`, `lane_order`, `coverage_history_in`) |
| Campaign | `src/uavx/mission_campaign.py` | Merge, unresolved tracking, clock check, record schema 2, `resume_campaign` |
| Runner | `scripts/run_mission_campaign.py` | Search extent = profile extent, else manifest ROI; explicit `--resume`; refuses to overwrite an existing record |

## 2. Rules implemented (against the brief's 12 requirements)

1. **Observed, not planned:** only lanes that passed the imaging rule *with the camera pipeline running*. Assigned, planned, partial, interrupted, blind and no-camera lanes are never credited.
   - Review finding: `_camera_ok_between` is vacuously True without a camera, so `credit()` now requires `self.reporting`.
2. **Timestamps:** absolute simulated time, a lower bound from the autopilot clock. **Credit uses the lane's start time**, so an observation looks older than it is and is revisited sooner.
3. **Persistence:** the campaign record is written after every wave (atomic replace). Restart recovery is **explicit** (`--resume`).
   - Refused when the record is corrupt or of another schema, ended STOPPED_UNSAFE or STOPPED_INCONSISTENT, the last wave did not recover safely or raised, the fleet or search extent differs, delivered markers are unknown, wave times run backwards, or the coverage history fails validation (grid bounds, finite times, no future times).
4. **Priority:** never-observed and unresolved-flagged lanes first, then the oldest; ties keep the original lane order. Deterministic.
5. **Revisits:** nothing is ever excluded. Every lane stays in every wave's plan, only reordered.
   - **No starvation:** a lane cut by the budget is the stalest next wave; round-robin is shown by a deferred test.
6. **Partial or interrupted coverage:** lanes not reaching their far end, flown during a camera gap, or credited by a wave with inconsistent time are not credited.
7. **Constraints preserved:** the lane *set*, geofence check, layers, relay plan and energy checks are unchanged. Only the order within a vehicle's own strip changes. Strips stay disjoint, so there are no contradictory assignments.
8. **Markers:** delivered (GCS-held) markers stay suppressed across waves. Detected-but-undelivered markers are kept in `CampaignState.unresolved`: never forgotten, never suppressed, their neighbourhood re-observed first, removed only when delivered.
9. **Fleet changes:** the grid does not depend on strips or vehicles. A changed fleet re-partitions strips and still reads the same history.
10. **After 30 minutes:** completion still needs every marker delivered **and** simulated time ≥ 1800 s; waves continue past it.
11. **No privileged data:** only the mission's own credited lanes, its own detections and autopilot time.

## 3. Static review findings (fixed)

1. **Vacuous imaging rule without a camera** would have credited unobserved lanes. Fixed by requiring the camera pipeline.
2. **Fleet clock:** `FleetSimSource` returns a counter starting at 0, not absolute time. Absolute times now come from the autopilot `time_boot` maximum at SEARCH start.
3. **Tracker seeding rejected:** seeding the in-wave `CoverageTracker` from history would make `search.coverage` report lanes as visited this wave. The first pass's ordering already prioritises stale lanes.
4. A vacuous test assertion (`… or True`) removed.

## 4. Known limits and risks

| Area | Limit or risk |
|---|---|
| Granularity | Whole lanes. A partially flown lane earns nothing (conservative). Per-cell interpolation along a lane is PLANNED, if efficiency needs it |
| Cell crediting | Only cells whose centre lies inside the imaged strip; edge cells may stay "never observed" and keep a lane at top priority (conservative, wastes some time). Covered by the 30 m-grid test |
| Transit | Staleness order can zig-zag across a strip (more transit than boustrophedon). Correctness was chosen over distance |
| Relay-connected lanes | Lanes are not yet weighted by connectivity (PLANNED) |
| **Live path never run** | Camera-on crediting under real frame timing, and reconnecting to previously landed UAVs, are unverified integration dependencies (DT-147) |
