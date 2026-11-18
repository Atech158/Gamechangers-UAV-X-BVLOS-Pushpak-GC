# PUSHPAK UAV-X Phase 2F: Progressive Multi-UAV Development (2 → 4 → 6). Audit and Plan

**Date:** 2026-11-09, 17:58–18:45 UTC.
**Branch:** `run-env`, HEAD `5378402`. Nothing committed or pushed.
**Fleet limit for this phase:** 6 UAVs. 8 and 10 UAVs are not implemented or benchmarked.
**Tags:**
- VERIFIED: checked here, by code reading, a test or a run.
- REPORTED: from earlier reports, not re-checked.
- PLANNED: not done yet.
- BLOCKED: cannot be done as things stand.
- UNKNOWN: not established.

This phase step covered the repository audit, a regression baseline, the implementation plan and the first Stage 1 change (per-vehicle MAVLink isolation). No live multi-UAV flight has been run yet. **Every live multi-UAV capability below is PLANNED.**

## 1. Regression baseline (VERIFIED)

`pytest` on the full suite before any 2F change: **601 passed, 1 xfailed** (`evidence/baseline/pytest_full_before_2F.txt`). The xfail is the known legacy MAVSDK `instance_id` bug. This also closes the Phase 2E open item "full regression not run since fixes".

## 2. Repository audit: what exists for multiple UAVs

| Area | State | Evidence | Tag |
|---|---|---|---|
| Manifest parsing | Multi-vehicle. Reads each vehicle's name, sysid, MAVLink endpoint, `extra_out`, spawn ENU, camera topic and gimbal topics | `flight/uavsim_adapter.py`; F2 manifest: sysid 1/2, endpoints 14650/14660, extra_out 14750/14751, spawns (−356, −15) and (−356, −9) | VERIFIED |
| Manifest → mission binding | **Single vehicle.** `apply_uavsim_manifest_to_config` sets `fleet = [vehicle]` | `flight/uavsim_binding.py:101-130` | VERIFIED |
| Orchestrator, ArduPilot backend | **Single vehicle.** `_initialize_ardupilot_backend` uses `fleet[0]`. `--num-uavs` is forced to `None` under the ArduPilot backend | `swarm_orchestrator.py:145, 412-440` | VERIFIED |
| Orchestrator internals (planner, relay manager, mesh, role reallocator, failsafe supervisors, telemetry map) | Keyed by `uav_id`. Built for N UAVs in Phase 1, but exercised live with ArduPilot only for N=1 | `swarm_orchestrator.py`, `planner/`, `relay/`, `mesh/` | VERIFIED (code); live N>1 UNKNOWN |
| Camera pipeline | Per-`uav_id` pose history and sighting state; `FrameReceiver` on one port; bridge is one process per topic, tagged `--uav-id` | `perception/camera_pipeline.py`, `scripts/uavsim_camera_bridge.py` | VERIFIED (code). Whether N bridges can share one receiver port is UNKNOWN |
| Detection reporting | `_reporting_positions` returns every UAV not in `failed_nodes`; relay over the report link with a range limit | `swarm_orchestrator.py:1720` | VERIFIED (code) |
| MAVLink command targeting | Every command uses `_target_system`. **Before 2F, `connect()` replaced it with the sysid of the first heartbeat received, from any source.** `poll_telemetry` accepted messages from any sysid | `flight/ardupilot_interface.py` | VERIFIED, **fixed in 2F (section 4)** |
| Companion-loss failsafe overlay (B1) | Single-vehicle design. `MAV_GCS_SYSID 250`, `FS_GCS_ENABLE 5` (Land). It would be applied to **every** vehicle through scenario `param_files`. It is off | `config/uavsim_link_failsafe_overlay.parm` | VERIFIED; multi-UAV review in section 5 |
| Clock tools | `cross_vehicle_clocks.py`, `clock_timeline.py`. A live 2-UAV run in Phase 2E showed the world clock and `time_boot_ms` agree across vehicles | `phase_2E/evidence/tools/` | REPORTED (2E) |
| Session scripts | `session_e2e.sh` is 1-vehicle. `session_4uav.sh` exists but has never produced data | `phase_2E/evidence/tools/` | VERIFIED |
| Fleet hover benchmark | 2/4/6 UAVs completed: airborne RTF 0.633 / 0.422 / 0.304 | `phase_2E/FLEET_SCALING_REPORT.md` | VERIFIED (benchmark only, not the mission stack) |
| Phase 2E open items | S3b not scored; landing on the final code not re-flown (S3c); stale "3.0s dwell" log text; 2E report incomplete | `phase_2E/PAUSE_CHECKPOINT.md` | REPORTED |

### Spawn geometry

Neighbouring pads are **6 m apart** (F2 manifest), so simultaneous takeoffs and returns need separation rules. Stage 1 plan:
- climb vertically;
- give each vehicle its own transit altitude, 5 m apart;
- descend one vehicle at a time onto adjacent pads.

## 3. Brief Stage 1 items against the code

| Item | Now | Work |
|---|---|---|
| Independent initialisation | single vehicle | 2F-1a: bind N ≤ 6 manifest vehicles, connect each, fail closed per vehicle |
| Unique sysids | from manifest; now enforced at connect | done (section 4); add a uniqueness check at binding (2F-1a) |
| Independent ArduPilot connections | one connection | one `ArduPilotFlightInterface` per vehicle on its own endpoint (2F-1a) |
| Independent telemetry | `telemetry_map[uav_id]` | foreign sysids are now dropped (section 4) |
| Independent camera feeds | one bridge | one bridge per vehicle; check receiver sharing (2F-1b) |
| Independent flight commands | targeted by sysid | done for targeting; live cross-command test (2F-1c) |
| Launch and recovery positions | spawn from manifest | per-vehicle spawn as home; separation layers (2F-1b) |
| Clock sync | tools exist | 2-UAV clock report from the live run (2F-1c) |
| Shared mission state, basic allocation | planner exists (Phase 1) | wire to N ArduPilot vehicles (2F-1b) |
| V2V communication, GCS reporting | relay and report link exist | 2-UAV relay test, real frames (2F-1c / 1d) |
| Individual failsafe | `FailsafeSupervisor` per uav_id | per-vehicle failure keeps the others flying; overlay review (section 5) |

## 4. Change made: per-vehicle MAVLink isolation (VERIFIED by mocked tests)

File: `src/uavx/flight/ardupilot_interface.py`. The original is backed up under `evidence/backup_before_2F/` with SHA256SUMS.

- `connect()` now binds only to a heartbeat whose sysid is the vehicle's manifest sysid and whose component is 1 (autopilot).
  - Heartbeats from other sources are recorded in `foreign_heartbeats` and ignored: another vehicle, MAVProxy or GCS (255/190), or a non-autopilot component.
  - If none matches before the timeout, it fails closed with `connect_error` set to `SYSID_MISMATCH` or `TIMEOUT`. The target is never moved to a foreign sysid.
  - After binding, it also sets pymavlink's `target_system`/`target_component`, so its mode and armed tracking follow the right vehicle.
- `poll_telemetry()` drops messages whose sender sysid is another integer (counted in `foreign_messages`). One vehicle's state can no longer be updated by another vehicle's messages.
- New tests in `src/uavx/tests/test_phase2f_multi_uav.py` (4 tests, mocked):
  - binds to its own sysid among foreign heartbeats;
  - fails closed when only other vehicles answer;
  - times out with no heartbeat;
  - drops other vehicles' telemetry.
- Regression: affected files 276 passed, 1 xfailed. **Full suite after the change: 605 passed, 1 xfailed** (`evidence/pytest_full_after_2F_step0.txt`).

**Live effect: not yet verified.** In a 2-UAV run, each vehicle's endpoint carries only its own MAVProxy traffic (PLAUSIBLE), so this is defence in depth. It needs a live 2-UAV connect test (2F-1c).

## 5. Multi-UAV failsafe review: companion-loss overlay (B1)

What happens if the overlay is applied unchanged to all vehicles through `param_files`:

- Every vehicle watches heartbeats from **sysid 250 only** (`MAV_GCS_SYSID`).
  - Each vehicle's MAVProxy forwards only its own link, and our per-vehicle connection would send sysid-250 heartbeats on that link. A dead companion connection for vehicle *k* would then land only vehicle *k*. PLAUSIBLE; needs a live check.
  - **Risk:** if heartbeats from any process reached several vehicles' links (a shared router, or MAVProxy `--out` fan-out), one live companion would keep a vehicle alive whose own control link is dead. Mitigation (PLANNED): keep per-vehicle connections only; never route sysid 250 through a shared hub; check per vehicle in a live test that stopping that vehicle's heartbeats lands it and only it.
- One orchestrator process sends all heartbeats. If the whole process dies, **all** vehicles land in place, possibly in the forest. That is intended for companion loss, but it is a fleet-wide trade-off that needs team acceptance, as it did in 2D-FIX.
- **Decision: the overlay stays OFF in Stage 1.** It is enabled only after the per-vehicle live test above passes and the user approves. Individual failsafe in Stage 1 uses the existing per-vehicle `FailsafeSupervisor`, guarded return-to-spawn and the battery monitor.

## 6. Implementation plan: work steps of 30–45 minutes, each with its own report

| Step | Content | Fleet | Acceptance |
|---|---|---|---|
| **2F-1a** | Multi-vehicle binding: `select_uavsim_vehicles(manifest, selectors or count ≤ 6)`; check sysid and endpoint uniqueness; orchestrator connects N backends, all-or-nothing before takeoff; a per-vehicle failure later is isolated. Remove the forced `num_uavs=None`. Mocked tests | 2 (mocked) | Tests pass; full regression passes |
| **2F-1b** | Per-vehicle camera bridge (N bridges, receiver port strategy); per-vehicle transit altitude layers and staggered landing; 2-vehicle session script derived from `session_e2e.sh` | 2 (mocked) | Tests pass |
| **2F-1c** | **Live, worker:** sync source, 2-UAV init, independent takeoff, cross-command isolation, clock report, coordinated navigation, land at spawn | 2 live | Both complete, separate logs, no cross-vehicle commands |
| **2F-1d** | Live 2-UAV camera → detection → shared registry → relay → GCS receipt; communication interruption; one-vehicle failure injection and recovery | 2 live | **Stage 1 acceptance** |
| 2F-2a…d | Partitioned CAAFS coverage, task reassignment, multi-hop relay selection, evidence forwarding | 4 | Stage 2 acceptance |
| 2F-3 | Only if a capability needs 6: relay-chain resilience, degradation, failure injection | 6 | Stage 3 acceptance |

Rules carried over from earlier phases:
- Each live run uses the 15-minute wall budget and detached `nohup setsid`.
- Progress to the next fleet size only if airborne RTF ≥ 0.20 and the stage acceptance is met.
- Mocked and live results are reported separately.
- No privileged ground truth at runtime.
- Official physics, sensors, world and scoring are unchanged.

Phase 2E carry-overs are folded in:
- S3b scoring is done in 2F-1d against the same scorer.
- The S3c landing check is covered by the 2F-1c landings.
- The "3.0s dwell" log text is fixed in 2F-1b.

## 7. Blockers and risks

- **The worker is a Spot VM** and has been evicted 3 times. Live steps must be resumable. Its source must be re-synced with `02_sync_source.sh` before 2F-1c (main-VM edits do not propagate). Its container is currently exited.
- The YOLO model's live performance is **UNKNOWN** for these classes. Only ArUco detection on real frames has been verified (2E). Model metrics will not be claimed from mocked tests.
- The report-link latency is a hop model (assumed 250 kB/s). UAVSim has no radio model, so the 10 s requirement cannot be verified against a real link.
- The R_COMM conflict (official 50 m against the brief's 100 m) is still open.

## 8. Rollback

```bash
cd ~/uavx-project; B=phase_reports/phase_2F/evidence/backup_before_2F
sha256sum -c $B/SHA256SUMS  # backups intact
cp -p $B/src/uavx/flight/ardupilot_interface.py src/uavx/flight/ardupilot_interface.py
rm src/uavx/tests/test_phase2f_multi_uav.py
```

The other backed-up files (`uavsim_binding.py`, `swarm_orchestrator.py`, `run_swarm_mission.py`, `config.py`) are unchanged so far.
