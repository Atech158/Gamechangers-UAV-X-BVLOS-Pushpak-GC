# Phase 2F-1b2: Two-UAV Short-Hop Mission, Foreign-Message Diagnostics, Live-Blocker Review

**Date:** 2026-11-10, 17:07–17:20 UTC (about 13 min of the 20-min limit).
**Branch:** `run-env`, HEAD `5378402`. Nothing committed or pushed.
**Scope:** mocked and static tests only.
- No simulator was run and the Spot VM was not touched.
- The companion-loss overlay is not enabled.
- No physics, world or parameter change.
- 2F-1c not started.

**Tags:**
- VERIFIED: shown here by a mocked test or by reading the code.
- REPORTED: from earlier phases.
- PLANNED, BLOCKED, UNKNOWN: as before.

## 1. Results

| Item | Result | Status |
|---|---|---|
| Two-UAV short-hop mission | `config/uavsim_2uav_short_hop.yaml` + `ShortHop` profile + `_run_short_hop`: launch waves, hold, one leg per vehicle at its own layer, dwell, staggered recovery. No search, no planner | VERIFIED (mocked) |
| Each vehicle receives only its own commands | One takeoff (own layer), one goto (own pad + 40 m east, own layer), one return per vehicle; a leg timeout holds only that vehicle | VERIFIED (mocked) |
| Foreign-message diagnostics | Per vehicle: foreign (sysid, compid, type, reason) counts, own traffic by component, bound target. In `summary.fleet_diagnostics`. Acceptance and routing unchanged (tested) | VERIFIED (mocked) |
| **Bug fixed (found while wiring):** launch-gate failures were overwritten | Before this fix, `run()` stopped only on `TAKEOFF_FAILED`. `FLEET_NOT_VERIFIED`, `FLEET_PREFLIGHT_FAILED` and `LAUNCH_SEPARATION_NOT_CONFIRMED` were replaced by `COMPLETED`, and **the mission loop then ran and could guide vehicles**. Now all four stop before guidance, and `shutdown()` recovers any airborne vehicle | VERIFIED (mocked; mutation shows 2 tests fail without the fix) |
| Minor fix | Multi-UAV `shutdown()` created per-vehicle recovery coroutines it never awaited (a `RuntimeWarning`, no flight effect). Now it builds only the staggered recovery | VERIFIED (warning gone) |
| Tests | 12 new; **full suite 740 passed, 1 xfailed** (was 728) | VERIFIED |

Two corrections to earlier reports:
- **2F-1a and 2F-1b** stated that the takeoff gate and preflight fail closed. True for takeoff commands, but before this step the mission loop still started after those failures. That is corrected now.
- **2F-1b** reported its no-takeoff tests passing. Those tests called `takeoff_fleet()` directly and so could not see this `run()`-level gap.

## 2. Changed files

Backups taken before this step are in `evidence/backup_before_2F_1b2/`, with `SHA256SUMS`.

| File | Change | Lines changed vs backup |
|---|---|---|
| `config/uavsim_2uav_short_hop.yaml` | **New.** 2 vehicles, layers 20/25 m, hop 40 m east, hold 10 s, dwell 20 s, camera off, geofence ceiling 40 m. Derived from the 2E live mission file | new |
| `src/uavx/flight/fleet_safety.py` | `ShortHop` class appended (validation, targets, static leg-conflict and geofence check) | appended |
| `src/uavx/swarm_orchestrator.py` | `PRE_MISSION_ABORTS` and the `run()` abort fix; short-hop branch in `run()`; `_wait_sim`, `_run_short_hop`, `_fleet_diagnostics`; summary hook; orphaned-coroutine fix | 106 |
| `src/uavx/flight/ardupilot_interface.py` | Record-only diagnostics: `foreign_detail`, `own_by_component`, `_note_foreign` (bounded at 200 keys plus an overflow key), `isolation_diagnostics()` | 34 |
| `src/uavx/config.py` | `FlightBackendConfig.short_hop` and its parsing | 3 |
| `src/uavx/telemetry/metrics_logger.py` | `SwarmMetricsSummary.fleet_diagnostics` (None for single-UAV and legacy modes) | 3 |
| `src/uavx/tests/test_phase2f_1b2_short_hop.py` | **New**, 12 tests | new |
| `phase_reports/phase_2F/RUNBOOK_2F_1C_LIVE_2UAV.md` | Mission command and diagnostics check added | n/a |

Unchanged (verified identical to backup): `ardupilot_async_backend.py`, `scripts/run_swarm_mission.py`. The default mission and every official file are untouched.

**`fleet_safety.py` backup.** This file was not copied before the edit. The change was append-only, so the pre-step version was rebuilt by cutting at the appended marker. Its SHA-256 (`27e43eb7…`) **exactly matches** the 2F-1b checksum record.

## 3. Short-hop profile (`_run_short_hop`)

1. `run()` → `initialize()` (fleet connection check) → `takeoff_fleet()` (preflight, launch waves, climb timeouts, horizontal release). Any launch-gate failure stops here (fix above).
2. **Static plan check** before any movement. Each leg (own pad → own pad + offset, at the own layer) is checked against every other leg with `paths_conflict`, and each leg end against the geofence. On failure the result is `SHORT_HOP_PLAN_REJECTED`, with no goto at all.
3. **Hold** `hold_sim_s` simulated seconds on the mission clock (`FleetSimSource` with several vehicles), bounded by `wait_timeout_wall_s`. On timeout: `SHORT_HOP_HOLD_TIMEOUT`.
4. **Leg.** One `goto_location` per vehicle, to its own target, issued concurrently. Each vehicle waits for arrival (≤ 2 m), bounded by `leg_timeout_wall_s`. A vehicle that times out is told to `hold`, that vehicle only.
5. **Dwell** `dwell_sim_s`. Result: `SHORT_HOP_COMPLETE` (all legs arrived) or `SHORT_HOP_PARTIAL`.
6. `shutdown()` runs the staggered recovery (2F-1b): lowest layer first, one at a time, own pad, landed and disarmed.

For the 2F-1c configuration:
- tracks are parallel, 6 m apart, at layers 5 m apart: no conflict under the 3.9 m / 4.2 m budget;
- leg ends at x = −316 m are inside the geofence (x ≥ −400).

**Single UAV.** The `short_hop` setting is ignored, no `fleet_diagnostics` (tested). The default search mission is unchanged.

## 4. Foreign-message diagnostics

Per vehicle, under `summary.fleet_diagnostics.vehicles.<id>.mavlink_isolation`:

| Field | Meaning |
|---|---|
| `bound_sysid`, `target_system`, `target_component` | The identity the link is bound to (commands go only there) |
| `connect_error` | `TIMEOUT` or `SYSID_MISMATCH` if the connection failed |
| `foreign_heartbeats_at_connect` | Heartbeats ignored while binding |
| `foreign_messages_dropped` | Messages from other sysids discarded by `poll_telemetry` |
| `foreign_detail[]` | `{sysid, compid, type, reason, count}`. Reasons: `CONNECT_OTHER_SYSID`, `CONNECT_NON_AUTOPILOT_COMPONENT`, `TELEMETRY_OTHER_SYSID`, and `OVERFLOW` (after 200 distinct keys) |
| `own_messages_by_component` | Accepted messages from the vehicle's own sysid, by component (for example 1 = autopilot, 154 = gimbal). Legitimate traffic, kept separate from foreign |

Also included:
- `connection` (2F-1a report);
- `outcome` (`ACTIVE` or the isolation reason);
- fleet-level `altitude_layers_m`, `locked_layers_m`, `preflight_failures`, `launch_waves`, `recovery`, `short_hop`.

**No change to acceptance.** The diagnostics only observe. The test feeds a mix of own (comp 1 and 154), other-vehicle and GCS traffic; the vehicle's state comes only from its own sysid (as in 2F-1a), and the counts are exact. Removing the sysid filter makes that test fail.

## 5. Mocked test results (`test_phase2f_1b2_short_hop.py`, 12 tests)

| Test | What it shows |
|---|---|
| YAML binding | 2 vehicles, layers 20/25, hop parameters, camera off |
| Full short hop | `SHORT_HOP_COMPLETE`. Per vehicle: exactly one takeoff at its own layer, one goto to its own pad + 40 m at its own layer, one return, no `land`. Recovery order 0 then 1. Diagnostics complete and JSON-serialisable |
| One leg timeout | `SHORT_HOP_PARTIAL`. Only the frozen vehicle gets `hold`; both are still recovered |
| Leg outside geofence | `SHORT_HOP_PLAN_REJECTED`, zero gotos, airborne vehicles recovered |
| Invalid settings ×3 | Leg over 60 m, unknown key, negative hold |
| Single UAV | Profile ignored, no fleet diagnostics |
| Preflight failure through `run()` | `FLEET_PREFLIGHT_FAILED` preserved; zero takeoffs and zero gotos |
| Launch separation not confirmed through `run()` | Zero gotos. The healthy airborne vehicle is recovered; the isolated one (not disarmed) is not commanded |
| Diagnostics | Exact counts by reason; own components separate; state from own sysid only |
| Diagnostics bounded | 200 keys plus overflow |

**Check that the tests can fail:** each guard was disabled in turn and then restored.

| Guard disabled | Tests failing |
|---|---|
| Abort fix | 2 |
| Hold only the failed vehicle (holding all instead) | 1 |
| Sysid filter | 1 |

**Full regression: 740 passed, 1 xfailed** (`evidence/step_2F_1b2/pytest_full_after_2F_1b2.txt`). The xfail is the pre-existing legacy MAVSDK bug. No existing test was changed in this step.

## 6. Review of the remaining live-test blockers (none marked verified)

| Item | Status | Detail |
|---|---|---|
| Route conflict checks in live guidance | **PLANNED; partly in place** | `paths_conflict` now guards the short-hop legs **statically** before movement (VERIFIED, mocked). It is **not** applied to the search-mission guidance loop, nor re-checked during flight. A failsafe climb or descent by one vehicle is not checked against the others. Acceptable for 2F-1c (fixed parallel legs on separate layers). Required before 4–6-UAV search (2F-2) |
| Two independent camera streams | **UNKNOWN (live)**; router VERIFIED (mocked) | `FleetCameraRouter` rejects swapped, unknown, stale and replayed frames (2F-1b). Two real bridges into one receiver have never run. The short-hop YAML **disables** the camera, so 2F-1c will not test this. PLANNED as a separate live step (2F-1d) |
| Camera → detection → GCS with 2 vehicles | **UNKNOWN** | Single-vehicle real-frame ArUco detection and hop-model reporting were shown in 2E (REPORTED: S3, S3b provisional). Interleaved two-vehicle frames through `DetectionReportingService`, the shared target registry and the GCS have no test, mocked or live. YOLO detection on live frames: UNKNOWN. Latency is a hop model (assumed 250 kB/s); no real radio |
| 5 m vertical separation | **UNVERIFIED; assumption** | Budget 3.9 m = 2 × 1.0 m altitude-hold error (ASSUMED) + 0.4 m airframe (ASSUMED) + 1.5 m margin (ASSUMED). Valid only if live hold error is about 1 m or less. 2F-1c should log both vehicles' altitude against layer during hold, leg and dwell. If the 95th-percentile deviation exceeds about 1 m, raise `layer_spacing_m` before 4 or 6 UAVs. Horizontal budget 4.2 m (position error 1 m, ASSUMED) is likewise unmeasured |

**Other open points from earlier steps:**
- Spot worker container exited; source unsynced (not touched in this step, by instruction).
- Never run the destructive `02_sync_source.sh`; use the runbook's sync.
- Companion overlay off.
- R_COMM 50/100 m conflict open.

## 7. Readiness for 2F-1c

The two 2F-1b blockers (hop mission, isolation counters) are **resolved, mocked**. The `run()` abort gap is fixed. Live readiness otherwise as in the 2F-1b report.

**Ready to request approval for 2F-1c (flight-only: 2 UAVs, short hop, camera off).** It still needs:
- user approval;
- the non-destructive sync (runbook §1);
- a container restart.

Nothing here is a live result.

## 8. Rollback

```bash
cd ~/uavx-project; B=phase_reports/phase_2F/evidence/backup_before_2F_1b2
sha256sum -c $B/SHA256SUMS
for f in src/uavx/swarm_orchestrator.py src/uavx/config.py src/uavx/flight/ardupilot_interface.py \
         src/uavx/telemetry/metrics_logger.py src/uavx/flight/fleet_safety.py; do cp -p $B/$f $f; done
rm config/uavsim_2uav_short_hop.yaml src/uavx/tests/test_phase2f_1b2_short_hop.py
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q   # expect 728 passed, 1 xfailed (2F-1b)
```

**Warning:** rolling back also removes the `run()` abort fix (section 1).

Earlier steps: `STEP_2F_1B_REPORT.md` §10, then `STEP_2F_1A_REPORT.md` §7.

The runbook edit (mission command, diagnostics check) can stay or be reverted by hand.

## 9. Evidence

| What | Where |
|---|---|
| Full regression | `phase_reports/phase_2F/evidence/step_2F_1b2/pytest_full_after_2F_1b2.txt` |
| 2F-1b2 tests, verbose | `phase_reports/phase_2F/evidence/step_2F_1b2/pytest_2f_1b2_verbose.txt` |
| Diff | `phase_reports/phase_2F/evidence/step_2F_1b2/changes_2F_1b2.patch` |
| Checksums after | `phase_reports/phase_2F/evidence/step_2F_1b2/SHA256SUMS_after_2F_1b2` |
| Backups before | `phase_reports/phase_2F/evidence/backup_before_2F_1b2/` |
| Mission file | `config/uavsim_2uav_short_hop.yaml` |

**Stopped after 2F-1b2. 2F-1c not started.**
