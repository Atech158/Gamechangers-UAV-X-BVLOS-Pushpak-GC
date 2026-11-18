# Runbook: Phase 2F-1c, first live two-UAV test (PREPARED; NOT EXECUTED)

**Status:** PLANNED. Requires separate user approval. Written 2026-11-10 in step 2F-1b. Nothing here has been run.
**Worker:** `pushpak-spot` (Spot NC8as_T4_v3, T4 GPU). **Fleet:** exactly 2 UAVs (`ardupilot_iris_gimbal_0`, sysid 1 and `_1`, sysid 2).
**Budget:** 15-minute wall limit per live run, including startup and cleanup; check at 12 min.
**Expected RTF:** about 0.63× airborne and 0.33× idle. These are historical fleet-hover benchmarks (F2, 2026-11-08), not a mission guarantee.
**Unchanged:** official image, world, physics, parm (sha `82fca059…`), seed 1308. Companion-loss overlay OFF.

## 0. Preconditions (stop if any fails)

- [ ] The user has approved 2F-1c.
- [ ] On the main VM, the full suite passes: 728 passed, 1 xfailed at the end of 2F-1b. If it has changed, rerun it and record the result.
- [ ] The worker is running. It is a Spot VM and is often evicted: `ssh pushpak-spot uptime`. No Azure action may be taken without approval.

## 1. Source synchronisation (NON-destructive)

**Do not use `02_sync_source.sh` as is.**
- Its `--delete-excluded` deletes every excluded path on the worker: `uavsim/build`, `uavsim_runs`, logs, evidence.
- `meity_grand_challenge` (official) has not changed and must not be re-synced.

Sync only the mission stack, without any delete flag, and dry-run first:

```bash
cd ~/uavx-project
SYNC="rsync -a --itemize-changes --exclude __pycache__/ --exclude '*.pyc'"
for d in src scripts config; do eval $SYNC --dry-run $d/ pushpak-spot:~/gpu_worker/uavx-project/$d/; done | tee /tmp/sync_dryrun.txt
#   review: only additions or updates, no '*deleting'
for d in src scripts config; do eval $SYNC $d/ pushpak-spot:~/gpu_worker/uavx-project/$d/; done
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py'
#   must equal the main VM's sha256sum of the same files
```

## 2. Container start and health

```bash
ssh pushpak-spot 'bash ~/gpu_worker/bench/scripts/04_start_gpu_container.sh'   # rm -f + run --init --gpus all; waits for postCreate
ssh pushpak-spot 'docker ps --format "{{.Names}} {{.Status}}"; nvidia-smi --query-gpu=name,memory.used --format=csv'
ssh pushpak-spot 'docker exec meity_uav_challenge pgrep -fc "[g]z sim|[a]rducopter"'   # must print 0 before up
```

Proceed only after `=== [postCreate] Setup complete ===` and with zero simulator processes.

## 3. Bring-up with 2 vehicles

Use the official 2-vehicle scenario (`phase_2E/evidence/live/scenarios/official_2uav.yaml`; only `fleet.count: 2` differs from the official one-vehicle file):

```bash
SC=/tmp/uavx_phase2e/official_2uav.yaml; C=meity_uav_challenge
docker cp official_2uav.yaml $C:$SC; docker cp gazebo-iris-gimbal.official.parm $C:/tmp/uavx_phase2e/
docker exec $C sha256sum /tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm        # 82fca059…
taskset -c 0,1 docker exec $C bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; \
  ./bin/uavsim up '$SC' --team pushpak_2f1c --seed 1308'
docker cp $C:/tmp/uavsim/rescue/manifest.json $RUN/manifest.json
```

## 4. CPU affinity

```bash
bash ~/gpu_worker/bench/fleet_scripts/affinity_keeper.sh $RUN/11_affinity.log 2 3-7 5 &   # gz main thread on cpu2
```

Host-side mission and probes run under `taskset -c 0,1`. Rollback: kill the keeper, then `uavsim down`.

## 5. Vehicle-identity validation (stop on any mismatch)

```bash
python3 - <<'EOF'
import json; m=json.load(open("manifest.json"))
v=[(x["name"],x["sysid"],x["endpoints"]["mavlink"],x["endpoints"]["extra_out"]) for x in m["vehicles"]]
print(v); assert [s for _,s,_,_ in v]==[1,2] and len({e for _,_,e,_ in v})==2
EOF
```

Expected (live F2 manifest):
- `ardupilot_iris_gimbal_0`: sysid 1, mavlink `udp:127.0.0.1:14650`, extra_out `127.0.0.1:14750`
- `_1`: sysid 2, mavlink `14660`, extra_out `14751`

Pads 6 m apart: (−356, −15) and (−356, −9).

Passive check on extra_out:
- 14750 must carry only sysid 1 autopilot heartbeats (comp 1);
- 14751 only sysid 2.

Record any foreign sysid. Tool: `phase_2E/evidence/tools/cross_vehicle_clocks.py`.

## 6. Camera bridges (one per vehicle, same receiver port)

```bash
for i in 0 1; do V=ardupilot_iris_gimbal_$i; docker exec -d $C bash -lc "source /opt/ros/humble/setup.bash; \
  python3 /tmp/uavx_phase2e/uavsim_camera_bridge.py --topic /$V/gimbal_cam/image_raw --uav-id $V --port 15800 \
  > /tmp/uavx_phase2e/bridge_$i.log 2>&1"; done
```

- `--uav-id` and `--topic` must name the **same** vehicle. The mission's `FleetCameraRouter` rejects a mismatch (`TOPIC_MISMATCH`, `IDENTITY_FAULT`); it never re-attributes frames.
- Expected camera rate at 2 UAVs: about 5.8 Hz wall (F2).

## 7. Preflight (automatic in the mission; fails closed)

`takeoff_fleet` runs the fleet connection check (2F-1a), then `fleet_preflight`. Any failure means **no takeoff command is sent**. It checks:

- both vehicles connected and bound to their own sysids;
- identities unique;
- camera topics attributable (when the camera pipeline is on);
- pads at least 2.7 m apart (hard floor), including from parked vehicles;
- layers valid (20 m and 25 m) and below the geofence and backend ceiling;
- pads inside the geofence;
- battery at or above 60%;
- not already armed;
- recovery destination equal to the vehicle's own pad.

Read the result from the mission log: `Fleet preflight passed. Launch waves [[…0, …1]], layers {…0: 20.0, …1: 25.0}`.

## 8. Takeoff and landing plan

| Phase | Behaviour (2F-1b policy) | Abort trigger |
|---|---|---|
| Launch | One wave (pads 6 m > 4.2 m budget). Each vehicle climbs vertically over its own pad: vehicle 0 to 20 m, vehicle 1 to 25 m. Each climb bounded by `climb_timeout_wall_s` 240 s | A climb fails or times out: that vehicle alone lands on its pad and is isolated |
| Release | Horizontal movement only after both are at their layer ±1.5 m, or a failed one is landed and disarmed | Not released within the timeout: `LAUNCH_SEPARATION_NOT_CONFIRMED`; vehicles hold at their layers, then recovery |
| Mission | **Short hop only** (`config/uavsim_2uav_short_hop.yaml`, added in 2F-1b2): hold 10 s simulated, then each vehicle flies ONE leg 40 m east of its own pad at its own layer (statically checked against the other leg and the geofence), then dwells 20 s simulated. No camera, no search | Leg plan rejected (`SHORT_HOP_PLAN_REJECTED`), leg or wait timeout (that vehicle holds), geofence, per-vehicle failsafe |
| Recovery | `LandingScheduler`: vehicle 0 (lowest layer) first. Guarded return at its own layer to its own pad, descent, **landed and disarmed**, zone released, then vehicle 1. One descent at a time, 900 s wall timeout each | Timeout or lost link: zone locked, queue continues; blocked pad: emergency landing on open ground |

Total expected about 10–12 min wall at about 0.6× RTF. The 12-minute check is a hard point to start recovery.

Mission command (host, cpu0–1; `--uavsim-vehicles 2` is already set in the YAML):

```bash
cd ~/gpu_worker/uavx-project && PYTHONDONTWRITEBYTECODE=1 taskset -c 0,1 ~/uavx-env/bin/python -u scripts/run_swarm_mission.py \
  --config config/uavsim_2uav_short_hop.yaml --sim-mode sitl --flight-backend ardupilot \
  --uavsim-manifest $RUN/manifest.json --duration 600 --smoke-test --log-dir $RUN/run > $RUN/mission_console.txt 2>&1
```

Expected end reason: `SHORT_HOP_COMPLETE`. The summary's `fleet_diagnostics` holds the connection report, layers, launch waves, per-leg outcomes, recovery states and the per-vehicle `mavlink_isolation` counters.

## 9. Monitoring during the run

- **Independent telemetry:** the mission log lines per vehicle (`[ardupilot_iris_gimbal_N]`), plus `clock_timeline.py` on 14750 **and** 14751 (two processes).
- **Clock synchronisation:** `cross_vehicle_clocks.py` reports the per-vehicle offset between `time_boot_ms` and the world clock (image stamps), plus RTF per vehicle. Pass: both vehicles' simulated time advances at the same rate (difference < 1%), and the mission clock (`FleetSimSource`) advances once per step.
- **Command isolation (pass criteria):**
  - `summary.json` → `fleet_diagnostics.vehicles.<id>.mavlink_isolation`: `foreign_messages_dropped` is 0 (or explained), `foreign_detail` lists every rejected (sysid, compid, type, reason), and `own_messages_by_component` shows only this vehicle's components;
  - vehicle 1's tlog shows only commands addressed to sysid 2 (`target_system`), and vice versa;
  - no `SYSID_MISMATCH`;
  - extract with `mavlogdump.py --types COMMAND_LONG,SET_POSITION_TARGET_LOCAL_NED`.
- **Resources:** `mpstat -P ALL 5`, `pidstat -t` on gz, `nvidia-smi -l 2`, `free -m` (same probes as `bench_fleet.sh`).

## 10. Emergency stop (in this order; never `docker stop` while vehicles fly)

1. **One vehicle misbehaving:** let the mission's per-vehicle failsafe handle it. Manual option, that vehicle only:
   `docker exec $C bash -lc "echo 'mode LAND' | …"` through **that vehicle's own** MAVProxy (tmux window), never a broadcast.
2. **Whole run:**
   - send SIGINT to the mission process. It stops guidance and runs the staggered recovery.
   - If recovery is not progressing within 2 min wall, put each vehicle in `LAND` mode through its own MAVProxy console.
3. When both vehicles are disarmed: `uavsim down $SC` (rc must be 0).
4. Only if processes remain:
   - kill by pattern **inside the benchmark container**: `pkill -f "[g]z sim|[a]rducopter|[m]avproxy"`;
   - never use an unbracketed `pkill -f` inside `bash -lc`.

## 11. Evidence to collect (`phase_reports/phase_2F/evidence/live/2F1c_<run>/`)

- `manifest.json`, `01_up.txt`, `07_down.txt`, `00_parm_sha.txt`
- mission console and log dir: `summary.json`, `fleet_connection_report`, preflight result, launch waves, layers, `landing_scheduler.summary()`, `camera.fleet_routing`
- per-vehicle tlogs, then `mavlogdump` extracts of commands and target systems
- clock timelines for 14750 and 14751, plus the cross-vehicle clock report
- mpstat, pidstat, GPU and memory files; camera-rate files for both vehicles; `11_affinity.log`
- `21_consoles_tail.txt` (tmux panes), bridge logs

Copy back with `rsync -a --exclude '*.tlog*'` for bulk, and copy tlogs separately. **Never** with `--delete`.

## 12. Shutdown and cleanup

1. Stop the bridges (bracket pattern).
2. Kill `affinity_keeper` and the probes.
3. `uavsim down $SC`.
4. Verify zero simulator processes.
5. Leave the container idle.
6. Copy the evidence back.
7. Compare the worker files' sha256sums with those recorded in step 1.

The worker may be deallocated afterwards, with the user's approval.

## 13. Pass criteria for 2F-1c

Both vehicles must:
- connect with their own sysids;
- pass preflight;
- climb to separate layers;
- fly the hop, independently commanded;
- return one at a time;
- land at their own pads and disarm.

In addition:
- zero foreign commands and zero identity faults;
- clock report produced;
- no run exceeds 15 min wall.

Anything else is reported as failed, with its evidence.
