# Phase 2F checkpoint: progressive multi-UAV (2 → 4 → 6). Read this first on resume.

**Status: Stage 1. Steps 2F-0, 2F-1a, 2F-1b, 2F-1b2 and 2F-1c0 are done (mocked only); 2F-1c runbook revision 3 done (matches 2F-1c0). No live multi-UAV flight yet. Next: 2F-1c (live, flight only), needs approval.** Nothing committed or pushed.

## Done, 2026-11-09 ~18:45 UTC (step 2F-0)

- Plan and audit: `PHASE_2F_AUDIT_AND_PLAN.md`.
- Regression: 601 passed, 1 xfailed before the change; 605 passed, 1 xfailed after.
- Change: `ardupilot_interface.py`. It binds to its own sysid and the autopilot component only, fails closed otherwise, and drops other sysids' telemetry.
- Tests: `test_phase2f_multi_uav.py`. Backups: `evidence/backup_before_2F/`.

## Next step: 2F-1a, mocked only

- Add `select_uavsim_vehicles` (at most 6, unique sysids and endpoints) and multi-vehicle `apply_uavsim_manifest_to_config`.
- Orchestrator: connect N backends all-or-nothing before takeoff, and remove the forced `num_uavs=None`.
- Add a CLI for vehicle selection (`--uavsim-vehicles` or a count).

After 2F-1a, continue with 2F-1b to 2F-1d as in the plan, section 6. Do not auto-start them.

## Keep

- The B1 companion overlay stays OFF until the per-vehicle live test passes and the user approves.
- The worker is Spot and its container is exited. Run `02_sync_source.sh`, then `04_start_gpu_container.sh`, before any live step.
- Fleet size is at most 6.

## Done, 2026-11-09 ~18:40 UTC (step 2F-1a, mocked only)

- Report: `STEP_2F_1A_REPORT.md`. Full suite: 660 passed, 1 xfailed.
- Implemented:
  - multi-vehicle binding (at most 6, unique identities);
  - fleet connection check before any takeoff, with optional `min_connected_vehicles`;
  - takeoff gate (`FLEET_NOT_VERIFIED`);
  - per-vehicle isolation at connect, at takeoff and in flight;
  - `FleetSimSource` clock;
  - `--uavsim-vehicles`.
- **Blocker before any live multi-UAV takeoff:** cruise altitude is 20 m for every manifest vehicle. 2F-1b must add per-vehicle altitude layers and staggered landing.
- Next: 2F-1b, only after user approval.

## Done, 2026-11-10 ~16:50 UTC (step 2F-1b, mocked only)

- Report: `STEP_2F_1B_REPORT.md`. Full suite: 728 passed, 1 xfailed.
- New: `flight/fleet_safety.py` (altitude layers, launch waves, landing scheduler, preflight) and `perception/camera_router.py`.
- Orchestrator wiring is multi-UAV only. Single-UAV behaviour is unchanged.
- Runbook for the live test: `RUNBOOK_2F_1C_LIVE_2UAV.md` (not executed).
- **Do NOT run `02_sync_source.sh`**: `--delete-excluded` deletes worker build, runs and evidence. Use the runbook's sync.
- **Before 2F-1c (proposed step 2F-1b2):**
  1. A 2-vehicle short-hop mission YAML.
  2. Per-vehicle `foreign_heartbeats` and `foreign_messages` in the mission summary.
- 2F-1c needs separate approval. Measure the live altitude-hold error there; the 5 m spacing assumes about 1 m or less.

## Done, 2026-11-10 ~17:20 UTC (step 2F-1b2, mocked only)

- Report: `STEP_2F_1B2_REPORT.md`. Full suite: 740 passed, 1 xfailed.
- New: `config/uavsim_2uav_short_hop.yaml` and the `ShortHop` profile (hold, one leg per vehicle at its own layer, dwell, staggered recovery).
- New: per-vehicle `mavlink_isolation` diagnostics in `summary.fleet_diagnostics`.
- **Bug fixed:** `run()` used to continue into the mission loop after `FLEET_NOT_VERIFIED`, `FLEET_PREFLIGHT_FAILED` or `LAUNCH_SEPARATION_NOT_CONFIRMED`. It now stops, and `shutdown()` recovers.
- Still unverified:
  - live route-conflict checks in search guidance;
  - two live camera streams;
  - camera → detection → GCS with 2 vehicles;
  - the 5 m / 3.9 m error budget. Measure the altitude-hold error in 2F-1c.
- 2F-1c: follow `RUNBOOK_2F_1C_LIVE_2UAV.md` (revision 2; mission command now in §9). Only after the user approves.

## Done, 2026-11-10 (runbook revision 2, documentation only)

- `RUNBOOK_2F_1C_LIVE_2UAV.md` corrected against the 2F-1b2 code. Changes: `RUNBOOK_2F_1C_REVISION_NOTES.md`. Revision 1 backup: `evidence/backup_before_2F_1c_runbook_rev/`.
- No source code changed. No simulator, SSH or Azure operations, and nothing committed.
- Found in the code and now stated in the runbook:
  - `--duration` and `--wall-clock-timeout` do not bound the short hop.
  - `_failsafe_tick` does not run during the short hop.
  - Recovery on SIGINT runs `shutdown()` in a new event loop, which is untested.
- Marked BLOCKED in the runbook (each needs a source change or a test, with approval):
  - a wall-clock stop for the short hop at T0+12 min;
  - SIGINT or SIGTERM recovery;
  - restarting the mission while airborne;
  - manual repositioning when the LAND conditions fail.
- Decision for the user before 2F-1c: fly with these BLOCKED items as documented limits, or first approve a small mocked step that adds a short-hop wall-budget stop and a SIGINT recovery test.

## Done, 2026-11-11 (step 2F-1c0 safety hardening, mocked only)

- Report: `STEP_2F_1C0_SAFETY_REPORT.md`. Full suite: **764 passed, 1 xfailed**. 24 new tests in `test_phase2f_1c0_safety.py`.
- New in the code (multi-UAV only):
  - `--deadline-epoch` wall deadline: default 720 s from process start, stops progression, never stops recovery;
  - hop safety loop reusing the geofence, battery and FailsafeSupervisor monitors;
  - SIGINT and SIGTERM handled inside the event loop, with one recovery only and repeats ignored;
  - `_confirm_fleet_recovery`: `RECOVERY_UNCONFIRMED`, status BLOCKED, CLI exit code 3.
- One 2F-1b2 test assertion changed: the isolated climber still armed is now `RECOVERY_UNCONFIRMED`.
- Rollback: report §6. Backups are in `evidence/backup_before_2F_1c0/`.
- **Next, needs approval:**
  1. Runbook revision 3 (docs only): mission command `--deadline-epoch T0+720`, SIGINT as the whole-run stop, read `safety_timeline`, exit code 3.
  2. Then 2F-1c (live).
- Still open:
  - deadline and SIGINT act only after a climb command returns (≤ 240 s);
  - the landing queue is not reordered for low battery;
  - the search-loop stop check has no end-to-end test;
  - nothing is live-validated.

## Done, 2026-11-11 (runbook revision 3, documentation only)

- `RUNBOOK_2F_1C_LIVE_2UAV.md` revision 3 is aligned with `STEP_2F_1C0_SAFETY_REPORT.md`. Changes: `RUNBOOK_2F_1C_REVISION_NOTES.md`. Backup: `evidence/backup_before_2F_1c_runbook_rev3/`.
- Main changes:
  - `--deadline-epoch T0+720`;
  - one SIGINT (to the Python PID) as the whole-run stop;
  - exit code 3 means no cleanup, follow §11 E;
  - the climb is unmonitored, and stops can be delayed up to 240 s;
  - fixed landing-queue order;
  - link-loss intervention;
  - operator responsibilities;
  - a BLOCKED table (§16).
- No code changed. No simulator, Azure, SSH or commits.
- **Next: 2F-1c live, which needs separate user authorization.** Preconditions: the suite gives 764 passed, 1 xfailed; non-destructive sync; container start.
