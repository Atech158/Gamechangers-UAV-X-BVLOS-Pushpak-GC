# Phase 2E pause checkpoint (third pause, 2026-11-08 about 09:30 UTC)

**Status: IN PROGRESS. Read this first on resume.** Nothing committed, pushed or deleted. Branch `run-env`, HEAD `5378402`.

## Update 2026-11-08: GPU benchmark done; development not yet resumed

- Report: `GPU_BENCHMARK_REPORT.md`; evidence: `evidence/gpu_benchmark/`. Single UAV, same image, commit, scenario, seed and mission on both VMs. Idle RTF 0.154 (main VM) against 0.495 (T4 worker), **3.2×**. Airborne 0.174 against 0.761, **4.4×** (stack mean 0.150 against 0.785). The worker is now limited by single-thread DART physics; the GPU is ~6% used. All three runs (C1, G1, D1) landed at spawn, COMPLIANT.
- Worker `pushpak-spot`: driver, Docker, toolkit, image and env are set up (scripts `evidence/gpu_benchmark/scripts/01-04`). Source in `~/gpu_worker/`, synced from the main VM at 2026-11-08 08:55; **re-run `02_sync_source.sh` before using it**, since main-VM edits don't propagate. The worker can be deallocated: everything is copied back and hash-checked. If it is used again, restart its container with the updated `04_start_gpu_container.sh` (adds `--init`).
- Main VM container `meity_uav_challenge` was restarted for run C1 and is running, idle; no simulator inside.
- **Next unfinished development task: task 1 below, scoring S3b.** Then regression, then S3c. S3c and any later flights can run on the worker, about 4× faster: sync first and use `04_start_gpu_container.sh`. Session scripts there need `UAVX_ROOT`/`PY` paths changed from `/home/azureuser/uavx-project`. Not yet done: 2-UAV/4-UAV RTF on the GPU, and a software-rendering run on the worker to isolate the GPU's share. No 10-UAV mission before those.

## State: S3b was stopped at the user's request, in flight

Stopped at 18:20 UTC during the return transit, by SIGINT to the mission, then `uavsim down` (rc=0). No simulator, bridge, mission or session process remains. The container is still running, idle.

**S3b's return and landing were therefore not flown, so landing is NOT verified for the final code.** Its reporting summary and evidence were saved. Files `05_resources.txt` and `06_roi_spawner_console.txt` were not captured.

```bash
cd ~/uavx-project; EV=$PWD/phase_reports/phase_2E/evidence; S=$EV/live/S3b
```
If the container is stopped on resume: `docker start meity_uav_challenge`, then wait for `=== [postCreate] Setup complete ===` before any launch, and recopy files if `/tmp/uavx_phase2e` is gone.

## Exact next tasks, in order

1. Score S3b: `~/uavx-env/bin/python $EV/tools/score_s3.py $S $EV/live/S3_expected_plates_for_scoring_only.json | tee $S/08_score.txt`. Check: markers 0,1,5,7,9 undetected, position errors. The console shows no `NAV_STALLED`. To confirm landing on the final code, re-run `evidence/tools/session_e2e.sh S3c` (about 15 minutes) and let it finish.
2. **Run the full regression. It has NOT been run since the fixes below; only targeted tests were.** `PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q -rxX`
3. Fix the stale "3.0s dwell" log text in `swarm_orchestrator.py` (about lines 1179-1204); camera missions use the configured dwell.
4. Complete `PHASE_2E_IMPLEMENTATION_REPORT.md` and declare status.
5. Optional and deferred if short of time: clean 4-vehicle RTF (`tools/session_4uav.sh`; has no data yet). Then stop. Do not start Phase 2F unprompted.

## Results so far

| Item | Result | Status |
|---|---|---|
| Tests at first pause | 588 passed, 1 xfailed (`evidence/pause/pytest_full_at_pause.txt`). Baseline was 434 + 1 | VERIFIED |
| UAVSim sync | Official `a09359a`, workspace `d42d39e`, still upstream's latest on 11-07. Backup `~/uavx-phase2e-backup-20261106T184702Z` | VERIFIED |
| Dynamic sites, logic | 2,000 throwaway seeds; 1-3 at start, last at 1800 s; not in manifest | VERIFIED |
| S1 F1 nominal, F2 battery | `LANDED_AT_SPAWN` 0.06 m; `LANDED_SAFE_ZONE`, `VIOLATIONS_RECORDED`, 4 monitor lines (was 1,276) | VERIFIED live |
| S3, first real-frame test | 3 reports; markers 3, 4 within 0.2 m, detected 0.3-0.4 s after spawning. Exposed the bugs below | VERIFIED live |
| S3b so far, from console only | Markers 6, 8 on approach; 4, 3, 2 at 83.1, 113.2, 125.5 s (spawned 82.2, 113.0, 125.2). All flagged correctly. 5 reports, all `WITHIN_DEADLINE` (hop model). No `NAV_STALLED` through the 65 s hover. **Not scored; stopped before landing** | Provisional |
| S2 clocks | World clock (image stamps) and `time_boot_ms` agree across vehicles; GPS time 31 s off on late spawn | VERIFIED live |
| RTF | 1 UAV 0.148-0.22, 2 UAVs 0.046-0.075, 3 UAVs 0.022. One gz thread near 96%, host about 85% idle, software rendering | VERIFIED; 4+ UAVs no data |

## Fixed this session (targeted tests pass; full regression pending)

- `failsafe_policy.py`: hovering within 3 m of target no longer fires `NAV_STALLED` (live false positive).
- `camera_pipeline.py`, `target_registry.py`, `service.py`: unsteady sightings (off nadir > 3 degrees or turning fast) are flagged, kept out of position averaging, and replaced by the first steady sighting. Cause of the 8-12 m marker 6 error is likely a fast turn; one sample only, so not proven.
- `session_e2e.sh`: takes a session name, stops the bridge before `down`, waits 200 s before the mission. `camera_to_gcs_mission.yaml`: lat/lon corrected (my error), 65 s dwell.
- New: `src/uavx/tests/data/` real-frame fixtures, `evidence/tools/score_s3.py`.
- Changes up to the first pause: `evidence/pause/files_changed_since_phase_backup.txt`, `phase2e_changes_since_backup.patch`.

## Limits to keep stating

- Latencies (0.2-0.25 s) come from a **hop model with an assumed 250 kB/s**. UAVSim has no radio. No claim of 10 s compliance on a real link.
- S3 and S3b use a test-only scenario: open-ground sites and fixed seed 1308. The stack never receives them; scoring is after the run. Detection in the forest, under moving search flight, is untested.
- `uavsim-sample-images` is script-drawn with fake markers; never use it to validate vision.
- Legacy `RelayManager` packet path still allows 550 m; only the report path enforces range.

## Open decisions

R_COMM conflict (official `test/params.yaml` 50 m, brief 100 m). 29 October document still not on this machine. Radio bandwidth has no official figure. B1 link-loss overlay stays off; B5 workspace parm.

## Traps

Do not `pkill -f` inside `bash -lc` (matches itself); use the `[x]` pattern. `uavsim down` needs the scenario path. Never run `sync_uavsim.sh` (`--delete` erases runs and build). Pipe monitors without `cut`, which buffers.

## Proposed next phases, 30-45 minutes each

- **2F** Finish 2E close-out, clean 4-vehicle RTF, forest and moving-flight detection test.
- **2G** Reporting: real inter-process GCS, R_COMM wiring and acknowledgement path.
- **2H** Planner use of `TargetRegistry` and `CoverageGrid`: confirm-and-revisit behaviour.
- **2I** Multi-UAV relay and coordination (needs GPU or accepts very low RTF).
- **2J** Search strategy and benchmarking.

## Fourth pause, 2026-11-08 ~18:50 UTC: CPU multicore and fleet scaling (user stopped for VM shutdown)

- Done: `CPU_MULTICORE_OPTIMIZATION_REPORT.md` (gate PASSED: airborne 0.792 with affinity vs 0.691 baseline).
- Fleet hover runs, affinity on, evidence in `evidence/fleet_scaling/runs/`. Airborne RTF: 1 UAV 0.837, 2 UAVs 0.633, 4 UAVs 0.422, 6 UAVs 0.304; all COMPLETED. 8 UAVs: stopped by the user mid-hover (partial 0.235; all 8 airborne and landed). 10 UAVs: NOT RUN.
- Worker: all sim processes stopped (`uavsim down` rc=0). The `meity_uav_challenge` container is still up but idle.
- **Resume:** (1) Write `FLEET_SCALING_REPORT.md` from `runs/F*/ctrl/summary.json`. (2) Optionally rerun F8 and then F10 with `bench_fleet.sh`, detached with `nohup` (an ssh-attached loop died after F6). (3) Then give the 13-item final answer and stop at the hardware decision gate.
- Trap: never use a `pkill -f` pattern that can match the ssh `bash -c` command line.

### Fourth pause, closed 2026-11-09 ~09:55 UTC: fleet scaling finished

- `FLEET_SCALING_REPORT.md` written. F1r 0.866, F8b COMPLETED at 0.247 airborne, F10 early stop (idle 0.082 < 0.10, none took off).
- Maxima: initialised 10; airborne and completed 8; at ≥0.50× 2 UAVs; at ≥0.20× 8 UAVs.
- **Decision gate (user):** keep the Spot T4 VM for 1–2 UAV development, or approve testing a higher-clock GPU SKU (for example NVadsA10 v5). Optionally waive the 0.10 ground-phase rule to measure 10 UAVs airborne.
- Worker: container `meity_uav_challenge` idle, no sim processes. It can be deallocated (evidence is copied); Azure actions need user approval.
- Phase 2E development items are unchanged (see above). Not started.

## Fifth pause, 2026-11-09 ~17:40 UTC: DART 6.20 multithreading feasibility (stopped at gate)

- Wrote `DART_MULTITHREADING_FEASIBILITY_REPORT.md`; evidence is in `evidence/dart_multithreading/`.
- Installed versions: DART 6.13.2 (no threading API), gz-physics 7.8.0, gz-sim 8.15.0, ODE collision detector, Dantzig LCP.
- In DART 6.20.3, `setNumSimulationThreads` only runs work in parallel above hard-coded sizes: at least 128 islands or skeletons, at least 512 contacts and 64 colliding pairs, and only with DART's own collision detector. So it is serial for 1–10 UAVs.
- Shared static ground does not merge islands.
- Profile of the physics thread:
  - in flight (1 UAV): ODE collision broadphase about 46%, LCP about 1%;
  - on the ground (8 UAVs): LCP about 35%.
- P8 (8 UAVs with the profiler) hit the early stop at idle 0.097 before takeoff. P1 completed.
- P8a was lost to a Spot eviction; the worker has rebooted 3 times so far.
- **Decision (user):**
  - drop the DART route;
  - or approve phase "2E-DART": isolated build of DART 6.20.3 and gz-physics 7.9.0, with patched thresholds, deactivation off, and a tlog check of correctness against 6.13.2.
- Worker: container exited because of the reboot. Upstream clones are in `~/dartmt` (removable).
