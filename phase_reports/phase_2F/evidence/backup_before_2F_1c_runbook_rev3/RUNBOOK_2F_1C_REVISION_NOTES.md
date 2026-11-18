# 2F-1c runbook, revision 2: changes

**Date:** 2026-11-10. **Scope:** documentation only.

What was not done:
- no source code changed;
- no simulator run, no SSH or Azure operations, no container restart;
- nothing committed or pushed.

**Files:**

| File | Change |
|---|---|
| `RUNBOOK_2F_1C_LIVE_2UAV.md` | Revised |
| `PAUSE_CHECKPOINT.md` | Updated |
| `evidence/backup_before_2F_1c_runbook_rev/` | Revision 1 backups, with SHA256SUMS: runbook `ce24659e…`, checkpoint `d84f125c…` |

**Rollback:** copy both `.md` files back from the backup directory, and delete this file.

## Requested corrections

| # | Request | What changed in the runbook |
|---|---|---|
| 1 | Regression precondition | Changed from 728 to **740 passed, 1 xfailed**. §0 now requires a fresh full-suite run at the current HEAD and working tree, recording `git rev-parse HEAD`, the working-tree status hash, the pytest output and the main-VM file shas in `$LOCAL_EV`. Any other count means STOP |
| 2 | `$RUN` | §1 defines `RUN_ID` (UTC stamp) on the main VM and creates `$LOCAL_EV` and the worker directories `$RUN/{run,probes,consoles}`. All variables (`RUN`, `A`, `PRJ`, `PY`, `C`, `SC`, `PARM`, `el()`) go into `env.sh`, which is copied to the worker; every worker block starts by sourcing it. `CURRENT_RUN_ID` lets the copy-back step find the same directory. Every later command writes to `$RUN/…` or `$LOCAL_EV/…`. Revision 1 used `$RUN` without defining it, plus `/tmp/sync_dryrun.txt` and a bare `manifest.json` |
| 3 | Camera bridges | Revision 1's §6 (camera bridge start-up) is removed. The bridge logs in the evidence list and the preflight camera-topic check are marked not applicable (`camera_pipeline_enabled: false`). Cameras are reserved for 2F-1d. The clock probe's frame stamps are noted as not applicable |
| 4 | CPU affinity | §6 now states that the keeper runs on the **worker host**: it needs `docker inspect` and the container cgroup. The keeper pins the thread with TID equal to the `gz sim` PID to CPU 2 and all other container threads to 3–7. The keeper is started with `nohup` and its PID recorded, and §6 requires exactly one `gz sim` process. **Verification** reads the simulator's own threads: `taskset -cp <gz pid>` must show `2`, the main thread's `psr` must be 2, the other gz threads and arducopter must show `3-7`, and the keeper log must name the same TID. Revision 1's `taskset -c 0,1 docker exec … uavsim up` is removed, because it pinned only the Docker client. The mission's own CPU 0–1 pin is now verified by PID |
| 5 | 15-minute budget | §10 defines T0 as the moment before `uavsim up`. **12 min:** check whether recovery has started; never stop the simulator while airborne; recovery may run past 15 min, recorded as `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY`; §12 requires a landed-and-disarmed check of both vehicles before any cleanup. The estimated timeline is labelled PLANNED. Stopping progression at 12 min is **BLOCKED** if recovery has not yet started (see the code findings below) |
| 6 | Emergency recovery | The blind "put each vehicle in `LAND` after 2 min" step is removed. §11 allows a manual `mode LAND` only when four conditions hold, L1–L4. **L1:** position confirmed in the open-ground zone by two sources. **L2:** the other vehicle is at least 4.2 m away and not in this vehicle's column. **L3:** the mission is not already landing this vehicle. **L4:** the command goes through that vehicle's own console, after the master port and sysid are checked. When both must land, they go one at a time, lowest layer first, as the existing `LandingScheduler` order does. If the conditions cannot be met, the step is **BLOCKED**: the vehicle stays in its hold or in guarded recovery, and nothing new is invented. The interaction with the existing code is documented: `_guidance_allowed`, `OPERATOR_OVERRIDE` (tested in `test_phase2c_guarded_rts.py`), and the zone lock in `LandingScheduler` |
| 7 | Explicit paths | §2 names absolute main-VM sources: scenario `phase_2E/evidence/live/scenarios/official_2uav.yaml`, parm `phase_2D/evidence/gazebo-iris-gimbal.official.parm`, keeper, clock tool. It checks existence and non-zero size, verifies SHA-256 against full hashes, and confirms that only the fleet count differs from `official_1uav.yaml`. It stages everything to `~/gpu_worker/bench/2f1c/assets/` without `--delete`, and re-checks the shas on the worker. §5 checks the files exist before `docker cp` and verifies both shas inside the container before `uavsim up`. It warns not to use `~/meity_grand_challenge/uavsim/config/gazebo-iris-gimbal.parm`, the edited workspace copy (sha `2ce0d349…`) |
| 8 | Preserved | 2 UAVs; sysids 1 and 2; layers 20 m and 25 m; official world, physics and parm; seed 1308; companion-loss overlay OFF; non-destructive sync (dry run, plus a count of `*deleting` lines that must be 0); the short-hop mission unchanged; the 15-minute target, subject to safe recovery |
| 9 | Reconciled with code | See below |

## Code findings that changed the runbook (VERIFIED by reading the code; no code changed)

1. **`--duration` and `--wall-clock-timeout` do not bound the short hop.** `run()` returns from the short-hop branch before either is applied (`swarm_orchestrator.py`, `run()`). The real wall bounds come from the profile's own timeouts. Together they can exceed 40 min: climb 240 s, hold 300 s, leg 240 s, dwell 300 s, and 2 × 900 s of recovery.
2. **The mission failsafe loop does not run during the short hop.** `_failsafe_tick` is called only from the search-mission loop. Revision 1 listed "per-vehicle failsafe" as an abort trigger during the hop; that is now corrected. During recovery, `_monitor_during_return` only records geofence events.
3. **SIGINT recovery is unverified.** On `KeyboardInterrupt`, `asyncio.run` cancels the mission and closes its loop, which includes the per-vehicle telemetry tasks. `run_swarm_mission.py` then runs `shutdown()` in a new loop. No test covers this, so revision 1's "SIGINT runs the staggered recovery" is withdrawn and marked BLOCKED.
4. **Blocked pad during recovery.** Revision 1 said "emergency landing on open ground". In the code, `land_if_open_ground` lands only when the position is confirmed open ground; otherwise it commands nothing and logs `OPERATOR ACTION REQUIRED`. Wording corrected.
5. **Probe port conflict.** Revision 1 ran `clock_timeline.py` and `cross_vehicle_clocks.py` on the same UDP ports (14750 and 14751), and both bind them. Now only `cross_vehicle_clocks.py` runs, for a fixed 300 s window, because it writes its report only at the end. Identity, emergency and landed checks run only when those ports are free.
6. **Mission command location.** It moved from §8 to §9. The mission now starts under `nohup` with a PID file, so the 12-minute and landed checks can tell whether it is still running.

## New runbook-only helper (UNVERIFIED)

`extra_out_probe.py` is written into the runbook (§2) as a heredoc and stays outside the source tree. It is passive and read-only, and sends nothing. For one extra_out port it reports:
- the source sysid and component of every heartbeat;
- armed state, mode, landed state and relative altitude;
- the position in world ENU, from the manifest origin with WGS84 metres-per-degree;
- whether that position is in the open-ground zone, using the same formula as `guarded_rts.safe_zone_from_manifest`.

It compiles (`py_compile`), but has never been run against a live vehicle. §7 checks it against both pads before takeoff; if that fails, manual LAND is BLOCKED for the run.

## Still BLOCKED, as limits of 2F-1c (fixing any of these needs a source change or test, and approval)

- a short-hop wall-clock stop at T0+12 min;
- SIGINT or SIGTERM recovery during the short hop;
- restarting the mission while vehicles are airborne;
- manual repositioning when L1–L4 fail.

The tlog location inside the container is UNVERIFIED, as is the live use of tmux `send-keys` to a vehicle's console.
