# Phase 2F-1b: Per-UAV Altitude Management, Camera Routing and Safe Landing Sequencing

**Date:** 2026-11-10, about 16:34–16:50 UTC.
**Branch:** `run-env`, HEAD `5378402`. Nothing committed or pushed.
**Scope:** mocked and static tests only. **No live flights, no simulator runs, no worker use.**
- Companion-loss overlay not enabled.
- No world, physics or aircraft-parameter change.
- 2F-1c not started.

**Tags:**
- VERIFIED: shown here by a mocked test or by reading the code.
- REPORTED: from earlier phases.
- PLANNED, BLOCKED, UNKNOWN: as before.

**No result in this report is a live-simulator result.**

## 1. Executive summary

| Task | Result | Status |
|---|---|---|
| 1. Per-vehicle altitude layers | `AltitudePlan`: unique layers ranked by verified sysid, any subset or name, configurable, validated against an explicit error budget; airborne vehicles locked; recomputed on removal before takeoff. Wired into cruise, relay, mule, return and takeoff altitudes | VERIFIED (mocked) |
| 2. Safe takeoff sequencing | `plan_launch` + `_takeoff_fleet_multi`: deterministic waves, vertical climb over the own pad to the own layer, per-vehicle climb timeout, per-vehicle land and isolate on failure, horizontal release only when every vehicle is at its layer or landed and disarmed | VERIFIED (mocked) |
| 3. Camera bridge per UAV | `FleetCameraRouter`: frames accepted only when the declared vehicle and its manifest topic match; observation ids; per-vehicle health; rejects swapped, unknown, stale, out-of-order, replayed and isolated frames | VERIFIED (mocked) |
| 4. Staggered landing | `LandingScheduler` + `_recover_fleet_staggered`: lowest layer first, one descent at a time, zone released only when landed **and** disarmed, failures lock the zone without deadlock, separate emergency path | VERIFIED (mocked) |
| 5. Flight-safety checks | `fleet_preflight` in the takeoff gate; fails closed (`FLEET_PREFLIGHT_FAILED`) with no takeoff command | VERIFIED (mocked) |
| 6. Mocked tests | 68 new; full suite **728 passed, 1 xfailed** (was 660) | VERIFIED |
| 7. Live 2-UAV runbook | `RUNBOOK_2F_1C_LIVE_2UAV.md` | PLANNED (not executed) |

## 2. Files modified

Backups taken before this step are in `evidence/backup_before_2F_1b/`, with `SHA256SUMS`.

| File | Change | Size |
|---|---|---|
| `src/uavx/flight/fleet_safety.py` | **New.** Config and error budget, `AltitudePlan`, `plan_launch`, `horizontal_release`, `paths_conflict`, `LandingScheduler`, `fleet_preflight` | 451 lines |
| `src/uavx/perception/camera_router.py` | **New.** `FleetCameraRouter` | 113 lines |
| `src/uavx/swarm_orchestrator.py` | Altitude plan built at binding (multi only). `_get_cruise_altitude`/`_get_data_mule_climb_altitude` use it. Per-vehicle `return_alt_m`. Layer recompute after a failed connect. `_run_fleet_preflight`, `_land_and_isolate`, `_takeoff_fleet_multi`, `_recover_fleet_staggered`, `_fleet_positions`. Multi recovery uses the scheduler. Camera router in reporting (multi only) | 183 lines changed |
| `src/uavx/config.py` | `FlightBackendConfig.fleet_safety` (dict) and its YAML parsing | 3 lines |
| `src/uavx/tests/test_phase2f_multi_uav.py` | The 2F-1a fake backend now behaves realistically: a successful takeoff reaches the commanded altitude, armed, over its own pad; `land` disarms. No assertion was removed or weakened; all 59 earlier tests still pass | 7 lines |
| `src/uavx/tests/test_phase2f_1b_fleet_safety.py` | **New.** 68 tests | 451 lines |
| `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | **New** runbook | n/a |

Unchanged: `ardupilot_async_backend.py` (verified identical to its backup), `ardupilot_interface.py`, every world, scenario, `.parm` and overlay file.

## 3. Altitude assignment architecture

**Identity.** Vehicles are ranked by **sysid**, which the manifest declares and the 2F-1a connection re-verifies, never by name pattern. This works with any names and any subset.

**Layers.** `base_layer_alt_m` (20 m, the existing return altitude; trees reach about 6.5 m) plus k × `layer_spacing_m` (5 m):
- 2 UAVs: 20 and 25 m;
- 4 UAVs: 20–35 m;
- 6 UAVs: 20–45 m.

The ceiling is `min(max_layer_alt_m 60, geofence max_alt_m, flight_backend.max_altitude_m)`.

**Overrides.** `fleet_safety.altitude_overrides` is keyed by name or sysid. Automatic layers fill around the overrides.

**Rejected before takeoff, and before any connection:**
- an unknown vehicle in an override;
- name and sysid overrides that disagree;
- duplicate or too-close altitudes;
- an altitude outside [15 m, ceiling], or non-finite;
- spacing below the error budget;
- not enough room under the ceiling;
- a query for an unassigned vehicle (for example the legacy `UAV_1`).

**Error budget.** These figures are ASSUMED and must be measured live:

| Quantity | Formula | Values | Result |
|---|---|---|---|
| Vertical requirement | 2 × altitude-hold error + airframe height + downwash and overshoot margin | 2 × 1.0 + 0.4 + 1.5 | **3.9 m** |
| Horizontal requirement | 2 × footprint radius + 2 × position error + margin | 2 × 0.35 + 2 × 1.0 + 1.5 | **4.2 m** |
| Hard pad floor | horizontal requirement without the margin | 2 × 0.35 + 2 × 1.0 | **2.7 m** |

The 5 m spacing passes the vertical budget with 1.1 m to spare. **This holds only if the real SITL altitude-hold error is about 1 m or less.** UNKNOWN until measured in 2F-1c. The footprint radius comes from the manifest (`capabilities.platform.footprint_radius_m` 0.35); everything else is an assumption.

**Locking.** A vehicle's altitude is locked when its takeoff command is sent and can never change afterwards. `remove_before_takeoff` recomputes only unlocked vehicles, into slots clear of the locked ones, and refuses to remove an airborne vehicle.

**Consumers.** Takeoff altitude, cruise and waypoint altitude, relay waypoint altitude, guarded-return transit altitude (`return_alt_m` per backend), and the data-mule climb. With several vehicles the mule climb stays on the vehicle's own layer, because +15 m would have entered a vehicle three layers up.

**Single UAV.** No plan exists; the behaviour is unchanged (20 m, mule +15 m). VERIFIED.

**Deselected (parked) vehicles.** They sit on their pads, and their pads take part in the pad-distance check. Every layer is far above them.

**Limitation.** Layering is one barrier only. There is no detect-and-avoid; in particular, a vehicle that leaves its layer (failsafe climb or descent) is not deconflicted against others in flight.

## 4. Takeoff sequencing policy

1. Gates in order. Any failure means **no takeoff command at all**.
   1. Fleet connection verified (2F-1a, `FLEET_NOT_VERIFIED`).
   2. `fleet_preflight` (`FLEET_PREFLIGHT_FAILED`).
2. **Waves**, deterministic, ordered by sysid. A vehicle joins the earliest wave in which its pad is at least 4.2 m from every pad already there. Pads 6 m apart give one wave; pads 3 m apart give alternating waves; pads under 2.7 m (including parked vehicles) block the launch.
3. In each wave, each vehicle gets **only its own** takeoff command, to its own locked layer. Each climb is bounded by `climb_timeout_wall_s` (240 s). The next wave starts only after the previous wave's climbs return.
4. A failure (arm or takeoff failed, or climb timeout) affects that vehicle only: it is told to `land` (vertically over its own pad) and isolated. No fallback command goes to any other vehicle (tested).
5. **Horizontal release.** The mission loop starts only when every launched vehicle is within ±1.5 m of its layer, or failed and **on the ground and disarmed**.
   - A vehicle that has not reached its layer by the deadline is landed and isolated, and the check is repeated.
   - If the fleet is still not clear, the result is `LAUNCH_SEPARATION_NOT_CONFIRMED`: no horizontal movement, and the vehicles hold at their layers.
6. If every vehicle failed, the result is `TAKEOFF_FAILED`, as before.

**Climb columns.** Each vertical column sits over its own pad, and pads are separated by at least the budget within a wave, so concurrent climbs do not overlap. Transits only start after release, so no transit crosses a climbing column. `paths_conflict` encodes the geometric rule (altitude bands within the vertical budget **and** ground tracks within the horizontal budget) and is tested on crossing, parallel and column cases. It is used as a policy check and is not wired into live guidance (see section 9).

## 5. Landing sequencing policy

**Order.** Lowest layer first, so the descending vehicle passes through no other vehicle's layer; then by sysid. Deterministic.

**Release conditions:**
1. fewer than `max_concurrent_descents` (1) recoveries are active;
2. the pad is clear of every protected zone;
3. no other airborne vehicle is within 4.2 m horizontally of the pad and below the descender's layer plus the vertical budget.

**Execution.** A guarded return-to-spawn at the vehicle's **own** layer to its **own** pad, then descent. Queued vehicles hold at their layers (a `hold` is sent only to vehicles in GUIDED mode without a running return). Each recovery is bounded by `recovery_timeout_wall_s` (900 s).

**Zone release.** Only `mark_landed(…, disarmed=True)` frees a zone; landing alone does not.

**Failures:**
- a timeout, a lost link during descent, or a pad that cannot be reached each lock the zone at the vehicle's last position, and the queue continues;
- a queued vehicle whose pad lies inside a permanent zone is reported as `stuck` and gets an **emergency** landing on open ground (`land_if_open_ground`), for that vehicle only;
- a scheduler with failures still finishes, with no deadlock (tested for timeout, lost telemetry and unreachable pad).

**Emergency.** `declare_emergency` takes effect at once, outside the queue, and protects the vehicle's current position. Other vehicles continue if their columns are clear.

**Native RTL** is not used. Vehicles isolated earlier (operator takeover, native RTL, link loss) are not in the queue: we do not command them.

## 6. Independent camera routing

**What already existed (VERIFIED).** The `FrameReceiver` takes several TCP bridge connections on one port and queues frames per **declared** `uav_id`. The declaration came from whichever bridge sent the frame, which is the contamination risk.

**What the router adds** (multi-UAV only; single-UAV routing unchanged):
- **Identity:** a frame is accepted only if the declared vehicle is a fleet member and the declared topic is exactly that vehicle's manifest topic (`/<name>/gimbal_cam/image_raw`).
  - A swapped bridge is rejected (`TOPIC_MISMATCH`), and the real owner is flagged (`CLAIMED_BY_OTHER_ID`, status `IDENTITY_FAULT`).
  - Frames for unknown or deselected vehicles are dropped.
  - **Nothing is ever re-attributed.**
- **Order and freshness:**
  - `DUPLICATE_OR_REPLAYED` (sequence number not increasing);
  - `OUT_OF_ORDER` (stamp not increasing);
  - `STALE` (more than 2 s behind the newest stamp in the fleet; all cameras share the world clock);
  - `NO_TIMESTAMP`.
- **Observation id** `<uav_id>:<seq>`, set on the frame.
- **Health per vehicle:** `WAITING`, `OK`, `NO_STREAM`, `STREAM_LOST` (30 s wall without frames), `IDENTITY_FAULT`, `ISOLATED`. Frames from isolated vehicles are dropped.
- **Setup checks:** a missing or shared topic is rejected at setup. The summary is written to `detection_to_gcs.camera.fleet_routing`.
- **Preflight:** with the camera pipeline on, each vehicle must have an attributable, unique camera topic. The synthetic test manifest has none, so preflight correctly fails (tested).

**Not done:** real per-vehicle bridges have not been started (2F-1c). Whether the existing detection pipeline handles two vehicles' frames interleaved is VERIFIED only at the router level, not end to end.

## 7. Mocked test results (`test_phase2f_1b_fleet_safety.py`, 68 tests)

| Area | Tests (parametrised over 2/4/6 where relevant) |
|---|---|
| Altitude, 2/4/6 UAVs | layers unique, spaced, within ceiling; spacing ≥ budget |
| Nonstandard names, arbitrary subset | `zeta`/`Alpha-7`/`drone#3` with sysids 6/2/4 ranked by sysid |
| Overrides | by name and sysid; automatic layers fill around them |
| Duplicate, conflicting, missing, incorrect IDs | 9 invalid configurations rejected; unknown setting rejected; unassigned vehicle raises |
| Removal and locking | recompute before takeoff; locked never moves; airborne cannot be removed |
| Orchestrator altitudes, 2/4/6 | cruise, mule and backend `return_alt_m` equal the plan; legacy name refused |
| Invalid override | rejected before any backend exists |
| Partial fleet | failed connect, then remaining layers recomputed and backends updated |
| Single UAV | 20 m, mule 35 m, no plan, no router |
| Launch waves | 6 m pads: 1 wave; 3 m: alternating waves; 2 m: blocked; parked neighbour: blocked |
| Own takeoff only, 2/4/6 | each fake receives exactly one takeoff, at its own layer; all locked |
| Preflight fail-closed | low battery, already armed, wrong recovery pad, wrong bound sysid, pad outside geofence, unverified fleet, camera unattributable: zero takeoff commands |
| Climb timeout | only the slow vehicle lands and is isolated; no land command to others |
| Layer not reached | horizontal release blocked, then that vehicle is landed and isolated |
| Release rule | climbing vehicle blocks; failed vehicle still airborne blocks; landed and disarmed releases |
| Crossing paths | 6 geometry cases |
| Camera, 2/4/6 | independent frames and ids; swapped identity; unknown vehicle; stale, delayed, replayed, untimestamped; stream loss; isolation; missing or shared topics |
| Landing, 2/4/6 | one at a time, lowest first; zone needs disarm; pad conflict waits; timeout, telemetry loss, unreachable: no deadlock; stuck leads to emergency; emergency separate |
| Orchestrator recovery, 2/4/6 × {normal, one stalled} | peak concurrency 1; order 0…N−1; stalled vehicle `BLOCKED`, the others `LANDED` |

**Check that the tests can fail:** each safeguard was disabled in turn and then restored, with the restore re-run clean.

| Safeguard disabled | Tests failing |
|---|---|
| Concurrent-descent limit | 4 |
| Camera topic check | 1 |
| Altitude lock | 1 |
| Disarm before zone release | 1 |
| Horizontal release | 1 |

## 8. Full regression (VERIFIED)

**728 passed, 1 xfailed** (`evidence/step_2F_1b/pytest_full_after_2F_1b.txt`). The xfail is the pre-existing legacy MAVSDK `instance_id` bug.

| Step | Result |
|---|---|
| Before Phase 2F | 601 passed |
| After step 0 | 605 passed |
| After 2F-1a | 660 passed |
| After 2F-1b | 728 passed |

No existing test was deleted or weakened.

## 9. Remaining blockers and gaps

1. **The error budget is assumed** (altitude-hold error 1 m, position error 1 m). The 5 m spacing is valid only if live altitude-hold error is about 1 m or less. Measure it in 2F-1c before trusting 4- and 6-UAV layers. UNKNOWN.
2. **`paths_conflict` is not used in live guidance.** Mission waypoints at different layers are deconflicted vertically only. A failsafe climb or descent by one vehicle is not checked against the others. PLANNED (2F-1d or 2F-2).
3. **The 2F-1c mission profile does not exist yet.** The runbook's "short coordinated hop" needs a small 2-vehicle mission YAML (POIs per vehicle at their own layers). The existing default mission is a full search. BLOCKER for 2F-1c (about 10 min of work, mocked test first).
4. **Isolation counters are not in the mission summary.** `foreign_heartbeats` and `foreign_messages` exist per interface but are not written to `summary.json`, so the runbook's isolation check would need the tlogs. Small addition, PLANNED before 2F-1c.
5. **Recovery hold.** Queued vehicles hold where the mission ended, not at a pre-assigned holding point over their pads. Their columns are checked before each release, but a holder parked over another pad delays that pad's release until the queue reaches the holder. Acceptable for 2 UAVs; review for 4–6.
6. **Camera end to end.** The router is verified alone. The detection, registry and GCS path with two interleaved real streams is untested.
7. **Worker sync.** `02_sync_source.sh` is **destructive** on the worker (`--delete-excluded` removes `uavsim/build`, `uavsim_runs` and evidence). The runbook gives a non-destructive replacement. Do not run the old script.
8. **Spot worker** is often evicted; its container is exited.

## 10. Rollback

```bash
cd ~/uavx-project; B=phase_reports/phase_2F/evidence/backup_before_2F_1b
sha256sum -c $B/SHA256SUMS
for f in src/uavx/swarm_orchestrator.py src/uavx/config.py src/uavx/tests/test_phase2f_multi_uav.py; do cp -p $B/$f $f; done
rm src/uavx/flight/fleet_safety.py src/uavx/perception/camera_router.py src/uavx/tests/test_phase2f_1b_fleet_safety.py
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q   # expect 660 passed, 1 xfailed (2F-1a state)
```

Full rollback to before Phase 2F: `STEP_2F_1A_REPORT.md` §7, after the step above. The diff for this step is `evidence/step_2F_1b/changes_2F_1b.patch`; checksums after the step are in `evidence/step_2F_1b/SHA256SUMS_after_2F_1b`.

## 11. Live 2F-1c readiness

**Not ready yet: two small blockers** (section 9, items 3 and 4), both mocked-testable in under one short step.

| Ready | Not yet |
|---|---|
| Fleet connection check, takeoff gate and preflight | 2-vehicle hop mission YAML (blocker) |
| Per-vehicle layers 20 and 25 m | Isolation counters in the summary (blocker for the evidence plan) |
| Wave launch with timeouts | Live altitude-hold measurement (to be done in 1c itself) |
| Staggered recovery | Non-destructive sync (runbook defines it; not yet run) |
| Camera router | |
| Runbook | |

**Recommendation.** One short step (2F-1b2, about 15–20 min) to add the hop mission YAML and the isolation counters, with tests. Then run 2F-1c with approval.

## 12. Evidence locations

| What | Where |
|---|---|
| Full regression | `phase_reports/phase_2F/evidence/step_2F_1b/pytest_full_after_2F_1b.txt` |
| 2F-1b tests, verbose | `phase_reports/phase_2F/evidence/step_2F_1b/pytest_2f_1b_verbose.txt` |
| Diff | `phase_reports/phase_2F/evidence/step_2F_1b/changes_2F_1b.patch` |
| Checksums after | `phase_reports/phase_2F/evidence/step_2F_1b/SHA256SUMS_after_2F_1b` |
| Backups before | `phase_reports/phase_2F/evidence/backup_before_2F_1b/` (+ `SHA256SUMS`) |
| Runbook | `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` |
| Checkpoint | `phase_reports/phase_2F/PAUSE_CHECKPOINT.md` |

**Stopped after 2F-1b. 2F-1c (live) not started; it needs separate approval.**
