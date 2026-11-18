# Runbook: Phase 2F-1c, first live two-UAV test (PREPARED; NOT EXECUTED)

**Status:** PLANNED. Needs separate user approval. Nothing in this runbook has been run.
**Revision:** 2 (2026-11-10). Corrected against the 2F-1b2 code; the list of changes is in `RUNBOOK_2F_1C_REVISION_NOTES.md`. Revision 1 is kept in `evidence/backup_before_2F_1c_runbook_rev/`.

**Fixed for this test:**
- **Fleet:** exactly 2 UAVs:
  - `ardupilot_iris_gimbal_0`: sysid 1, layer 20 m;
  - `ardupilot_iris_gimbal_1`: sysid 2, layer 25 m.
- **Mission:** the existing short hop (`config/uavsim_2uav_short_hop.yaml`). Cameras are off; camera integration belongs to 2F-1d.
- **Official environment:** official image, world and physics; official parm (sha `82fca059…`); seed 1308. The companion-loss overlay stays OFF: no overlay file is copied and no parameter is changed.
- **Worker:** `pushpak-spot`, a Spot NC8as_T4_v3 with 8 vCPUs.

**Time budget:** a 15-minute target, measured from T0 (the moment before `uavsim up`) to the end of cleanup.
- At T0+12:00, no further mission progress should start (§10).
- Safe recovery always takes priority over the budget.
- The simulator is never stopped while a UAV is airborne.

**Labels:**
- VERIFIED: checked against code or tests.
- REPORTED: from earlier live runs.
- UNVERIFIED: written for this runbook and not yet exercised.
- BLOCKED: no safe action can be verified from the existing implementation, so none is prescribed.

## 0. Preconditions (stop if any fails)

- [ ] The user has approved 2F-1c.
- [ ] Run the full suite now, at the current HEAD and working tree, on the main VM. Do not rely on an earlier result.
  - Expected: **740 passed, 1 xfailed**, the result recorded after 2F-1b2. The xfail is the known legacy MAVSDK `instance_id` bug.
  - Any other count means **STOP**.
  - Record the commands and the output in `$LOCAL_EV` (defined in §1).

  ```bash
  # [MAIN VM], after §1 has defined LOCAL_EV
  cd /home/azureuser/uavx-project
  git rev-parse HEAD > $LOCAL_EV/00_head.txt; git status --short | sha256sum >> $LOCAL_EV/00_head.txt
  PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q > $LOCAL_EV/00_pytest_full.txt 2>&1; echo "rc=$?" >> $LOCAL_EV/00_pytest_full.txt
  tail -2 $LOCAL_EV/00_pytest_full.txt          # must read: 740 passed, 1 xfailed ... rc=0
  sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py src/uavx/perception/camera_router.py \
    src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py config/uavsim_2uav_short_hop.yaml > $LOCAL_EV/00_main_sha.txt
  ```
- [ ] The worker is running: `ssh pushpak-spot uptime`. It is a Spot VM and is often evicted. Take no Azure action without approval.

## 1. Run identity and evidence directories (one `$RUN` for the whole test)

Every command below uses these variables and nothing else.
- Main-VM blocks are marked **[MAIN VM]**.
- Worker blocks are marked **[WORKER]**. Run them in one tmux session on the worker (`ssh pushpak-spot`, then `tmux new -s 2f1c`).
- Start every worker block with `source ~/gpu_worker/bench/2f1c/env.sh`. Then a reconnect after an ssh drop still uses the same `$RUN`.

```bash
# [MAIN VM]
P=/home/azureuser/uavx-project
RUN_ID=2F1c_$(date -u +%Y%m%dT%H%M%SZ)
LOCAL_EV=$P/phase_reports/phase_2F/evidence/live/$RUN_ID
mkdir -p $LOCAL_EV
echo "$RUN_ID" > $P/phase_reports/phase_2F/evidence/live/CURRENT_RUN_ID
cat > $LOCAL_EV/env.sh <<EOF
export RUN_ID=$RUN_ID
export W=\$HOME/gpu_worker
export A=\$W/bench/2f1c/assets
export RUN=\$W/bench/2f1c/runs/$RUN_ID
export PRJ=\$W/uavx-project
export PY=\$HOME/uavx-env/bin/python
export C=meity_uav_challenge
export SC=/tmp/uavx_phase2e/official_2uav.yaml
export PARM=/tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm
el() { echo \$(( \$(date +%s) - \$(cat \$RUN/T0) )); }
EOF
ssh pushpak-spot "mkdir -p ~/gpu_worker/bench/2f1c/assets ~/gpu_worker/bench/2f1c/runs/$RUN_ID/{run,probes,consoles}"
rsync -a $LOCAL_EV/env.sh pushpak-spot:gpu_worker/bench/2f1c/env.sh       # no delete flag
ssh pushpak-spot 'source ~/gpu_worker/bench/2f1c/env.sh && ls -d $RUN/run $RUN/probes $RUN/consoles'   # all three must exist
```

Layout:
- Worker: `$RUN/` holds the run outputs: `T0`, `manifest.json`, `mission_console.txt`, `mission.pid`.
  - `$RUN/run/`: the mission's `--log-dir`.
  - `$RUN/probes/`: affinity, identity, clock and resource probes.
  - `$RUN/consoles/`: tmux pane captures.
- Main VM: `$LOCAL_EV` holds the preflight records and, after §14, a copy of `$RUN`.

## 2. Stage the official assets and tools (explicit sources, existence and sha checks)

Do **not** use `~/meity_grand_challenge/uavsim/config/gazebo-iris-gimbal.parm`. Its sha is `2ce0d349…`: it is the edited workspace copy, not the official parm.

```bash
# [MAIN VM]
SRC_SCENARIO=$P/phase_reports/phase_2E/evidence/live/scenarios/official_2uav.yaml     # official 1-UAV file, only fleet count 1 -> 2
SRC_PARM=$P/phase_reports/phase_2D/evidence/gazebo-iris-gimbal.official.parm
SRC_KEEPER=$P/phase_reports/phase_2E/evidence/fleet_scaling/scripts/affinity_keeper.sh
SRC_CLOCKS=$P/phase_reports/phase_2E/evidence/tools/cross_vehicle_clocks.py
cat > $LOCAL_EV/02_assets.sha256 <<'EOF'
9ff6c3bfdcfe08da231fdf451f86da6cc522380ad680d7c4f60b8818b3bff55e  official_2uav.yaml
82fca0591f45c5b559aa1b109878b07a5ea332877d15139db90af1047e26282f  gazebo-iris-gimbal.official.parm
43bbb45ad193e9e5132639908536e4ac4ea61ca168187af0f140e83e81c08b1e  affinity_keeper.sh
07262e7b5a50e85801e2cf043e7790246b9ff9a04352b89f4c81b06ae22be395  cross_vehicle_clocks.py
EOF
mkdir -p $LOCAL_EV/assets
for f in $SRC_SCENARIO $SRC_PARM $SRC_KEEPER $SRC_CLOCKS; do
  [ -s "$f" ] && cp -p "$f" $LOCAL_EV/assets/ || echo "STOP: missing or empty $f"
done
(cd $LOCAL_EV/assets && sha256sum -c ../02_assets.sha256)            # all four must print OK; otherwise STOP
diff <(sed 's/^  count: 2$/  count: 1/' $SRC_SCENARIO) $P/phase_reports/phase_2E/evidence/live/scenarios/official_1uav.yaml && echo "only fleet count differs"
```

Write the passive probe used in §7, §11 and §12. It is read-only and sends nothing. It is **UNVERIFIED**: written for this runbook, compiled, never run against a live vehicle.

```bash
# [MAIN VM]
cat > $LOCAL_EV/assets/extra_out_probe.py <<'EOF'
#!/usr/bin/env python3
"""Passive, read-only: listens on ONE MAVProxy extra_out port for <seconds> and sends nothing.
usage: extra_out_probe.py <udpin:127.0.0.1:PORT> <expected sysid> <seconds> <manifest.json>"""
import json, math, sys, time
from collections import Counter
from pymavlink import mavutil

ep, want, secs, manifest = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
m = json.load(open(manifest))
o = m["world"]["origin"]; lat0, lon0 = o["latitude_deg"], o["longitude_deg"]   # world ENU origin
xmin, _xmax, ymin, ymax = m["roi"]["mission_extent_enu"]; gcs_x = m["gcs"]["pose_enu"][0]
zone = (gcs_x, xmin - 10.0, ymin, ymax)        # same formula as guarded_rts.safe_zone_from_manifest
p = math.radians(lat0)
m_lat = 111132.92 - 559.82 * math.cos(2 * p) + 1.175 * math.cos(4 * p)
m_lon = 111412.84 * math.cos(p) - 93.5 * math.cos(3 * p)
c = mavutil.mavlink_connection(ep, source_system=253)
hb, st = Counter(), {"expected_sysid": want, "endpoint": ep}
end = time.monotonic() + secs
while time.monotonic() < end:
    msg = c.recv_match(blocking=True, timeout=1.0)
    if msg is None or msg.get_type() == "BAD_DATA":
        continue
    s, k, t = msg.get_srcSystem(), msg.get_srcComponent(), msg.get_type()
    if t == "HEARTBEAT":
        hb[f"{s}/{k}"] += 1
    if s != want or k != 1:
        continue
    if t == "HEARTBEAT":
        st["armed"] = bool(msg.base_mode & 128); st["mode"] = mavutil.mode_string_v10(msg)
    elif t == "EXTENDED_SYS_STATE":
        st["landed_state"] = msg.landed_state      # 1 = ON_GROUND
    elif t == "GLOBAL_POSITION_INT":
        st["rel_alt_m"] = round(msg.relative_alt / 1000.0, 2)
        st["enu_x"] = round((msg.lon / 1e7 - lon0) * m_lon, 1)
        st["enu_y"] = round((msg.lat / 1e7 - lat0) * m_lat, 1)
x, y = st.get("enu_x"), st.get("enu_y")
st["in_open_ground_zone"] = None if x is None else (zone[0] <= x <= zone[1] and zone[2] <= y <= zone[3])
st["heartbeats_by_sysid_comp"] = dict(sorted(hb.items()))
st["foreign_autopilot_heartbeats"] = {key: n for key, n in hb.items() if key.endswith("/1") and key != f"{want}/1"}
st["landed_and_disarmed"] = (st.get("armed") is False and st.get("rel_alt_m") is not None and st["rel_alt_m"] < 0.5
                             and st.get("landed_state", 1) == 1)
print(json.dumps(st))
EOF
~/uavx-env/bin/python -m py_compile $LOCAL_EV/assets/extra_out_probe.py && echo probe compiles
rsync -a $LOCAL_EV/assets/ pushpak-spot:gpu_worker/bench/2f1c/assets/             # no delete flag
ssh pushpak-spot 'source ~/gpu_worker/bench/2f1c/env.sh && cd $A && ls -l && sha256sum official_2uav.yaml gazebo-iris-gimbal.official.parm affinity_keeper.sh cross_vehicle_clocks.py' \
  | tee $LOCAL_EV/02_worker_assets.txt                                              # sha must equal 02_assets.sha256
```

How the probe works:
- It converts the vehicle's latitude and longitude to the world ENU frame using the manifest origin.
- The open-ground zone uses the same formula as `guarded_rts.safe_zone_from_manifest` (`src/uavx/flight/guarded_rts.py:71`): x from −365 to −260, y from −250 to 250 for the official manifest.
- §7 checks the conversion against both pads before takeoff. If that check fails, the probe's position and zone answers are **not trusted**.

## 3. Source synchronisation (NON-destructive)

**Do not use `02_sync_source.sh`.**
- Its `--delete-excluded` deletes every excluded path on the worker: `uavsim/build`, `uavsim_runs`, logs and evidence.
- `meity_grand_challenge` (official) has not changed and is not re-synced.

```bash
# [MAIN VM]
cd $P
SYNC="rsync -a --itemize-changes --exclude __pycache__/ --exclude '*.pyc'"
for d in src scripts config; do eval $SYNC --dry-run $d/ pushpak-spot:gpu_worker/uavx-project/$d/; done | tee $LOCAL_EV/03_sync_dryrun.txt
grep -c '^\*deleting' $LOCAL_EV/03_sync_dryrun.txt      # must print 0 (no delete flag is used, so nothing can be deleted)
for d in src scripts config; do eval $SYNC $d/ pushpak-spot:gpu_worker/uavx-project/$d/; done | tee $LOCAL_EV/03_sync.txt
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py \
  config/uavsim_2uav_short_hop.yaml' > $LOCAL_EV/03_worker_sha.txt
diff $LOCAL_EV/00_main_sha.txt $LOCAL_EV/03_worker_sha.txt && echo "worker source == main VM source"   # otherwise STOP
```

## 4. Container start and health

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
bash $W/bench/scripts/04_start_gpu_container.sh 2>&1 | tee $RUN/04_container_start.txt   # rm -f + run --init --network host --gpus all; waits for postCreate
docker ps --format "{{.Names}} {{.Status}}" | tee -a $RUN/04_container_start.txt
nvidia-smi --query-gpu=name,memory.used --format=csv | tee -a $RUN/04_container_start.txt
docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"'                       # must print 0
```

Proceed only when both hold:
- `=== [postCreate] Setup complete ===` has appeared;
- there are zero simulator processes.

## 5. Bring-up with 2 vehicles (T0 starts here)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
for f in $A/official_2uav.yaml $A/gazebo-iris-gimbal.official.parm; do [ -s "$f" ] || echo "STOP: missing $f"; done
docker exec $C mkdir -p /tmp/uavx_phase2e
docker cp $A/official_2uav.yaml $C:$SC
docker cp $A/gazebo-iris-gimbal.official.parm $C:$PARM
docker exec $C sha256sum $SC $PARM | tee $RUN/00_parm_sha.txt
#   must show 9ff6c3bf… for the scenario and 82fca059… for the parm; otherwise STOP (nothing has started yet)
docker exec $C grep -n "count:\|official.parm" $SC | tee -a $RUN/00_parm_sha.txt   # fleet count: 2; parm path = $PARM
date +%s > $RUN/T0
timeout 420 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; \
  ./bin/uavsim up $SC --team pushpak_2f1c --seed 1308 2>&1" > $RUN/01_up.txt; echo "up rc=$? at $(el)s" | tee -a $RUN/01_up.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json $RUN/manifest.json && ls -l $RUN/manifest.json
```

- The previous `taskset -c 0,1 docker exec …` has been removed. It pinned only the Docker client: processes started by `docker exec` are children of the container runtime and do not inherit the client's affinity.
- Simulator affinity is set only by §6.
- If `up` fails (rc ≠ 0), no vehicle is armed. Go to §13 (cleanup) and record the failure.

## 6. CPU affinity (Gazebo main thread on CPU 2)

`affinity_keeper.sh` runs on the **worker host**, not inside the container. It needs `docker inspect` and the container's cgroup. It works like this:
- It finds the Gazebo server with `pgrep -f '^gz sim'`.
- It pins the thread whose TID equals that PID (the main thread, which runs SimulationRunner and DART physics) to CPU 2. That this thread does the physics is REPORTED from the D1 profile.
- It pins every other thread in the container to CPUs 3–7, and re-applies both every 5 s.
- CPUs 0–1 are left to the OS and to the host-side mission and probes.
- It changes scheduler affinity only. Live runs F1–F10 used it (REPORTED).

```bash
# [WORKER], after "up rc=0"
source ~/gpu_worker/bench/2f1c/env.sh
GZN=$(pgrep -fc '^gz sim'); GZ=$(pgrep -f '^gz sim' | head -1); echo "gz_count=$GZN gz_pid=$GZ" | tee $RUN/probes/11_gz_pid.txt
#   STOP unless gz_count=1: the keeper takes the first match, so with two matches it could pin the wrong process.
nohup bash $A/affinity_keeper.sh $RUN/probes/11_affinity.log 2 3-7 5 > /dev/null 2>&1 & echo $! > $RUN/probes/keeper.pid
sleep 12
```

Verification. It reads the simulator's own threads, never the Docker client:

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; GZ=$(pgrep -f '^gz sim' | head -1)
{ echo "== gz main thread (TID == PID $GZ)"; taskset -cp $GZ                 # expect: current affinity list: 2
  ps -L -o tid=,psr=,comm= -p $GZ | awk -v g=$GZ '$1==g {print "main thread tid="$1" running on cpu "$2}'   # expect cpu 2
  echo "== other gz threads (expect 3-7 only)"
  for t in $(ps -L -o tid= -p $GZ); do [ "$t" = "$GZ" ] || taskset -cp $t; done | awk -F': ' '{print $2}' | sort | uniq -c
  echo "== arducopter (expect 3-7)"; for p in $(pgrep -x arducopter); do taskset -cp $p; done
  echo "== keeper log"; tail -3 $RUN/probes/11_affinity.log; } | tee $RUN/probes/11_affinity_verify.txt
```

Pass conditions:
- The main thread's affinity list is exactly `2`, and `psr` is 2.
- Every other Gazebo thread and every arducopter process shows `3-7`.
- The keeper log shows `gz main tid=<the same PID>`.

If any of these fails: **STOP**. Kill the keeper (`kill $(cat $RUN/probes/keeper.pid)`). No vehicle is armed yet, so §13 cleanup is safe. Record the result.

Rollback: kill the keeper. Affinity disappears with the processes at `uavsim down`, and nothing persists.

## 7. Vehicle identity and position-probe validation (stop on any mismatch; nothing is armed yet)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
$PY - $RUN/manifest.json <<'EOF' | tee $RUN/probes/20_manifest_identity.txt
import json, sys; m = json.load(open(sys.argv[1]))
v = [(x["name"], x["sysid"], x["endpoints"]["mavlink"], x["endpoints"]["extra_out"]) for x in m["vehicles"]]
print(v)
assert [x[0] for x in v] == ["ardupilot_iris_gimbal_0", "ardupilot_iris_gimbal_1"], "names"
assert [x[1] for x in v] == [1, 2], "sysids"
assert len({x[2] for x in v}) == 2 and len({x[3] for x in v}) == 2, "endpoints not unique"
print("IDENTITY OK")
EOF
taskset -c 0,1 $PY $A/extra_out_probe.py udpin:127.0.0.1:14750 1 15 $RUN/manifest.json | tee $RUN/probes/21_extra_out_v0.json
taskset -c 0,1 $PY $A/extra_out_probe.py udpin:127.0.0.1:14751 2 15 $RUN/manifest.json | tee $RUN/probes/21_extra_out_v1.json
```

Expected values, from the live F2 manifest (REPORTED):

| Vehicle | sysid | mavlink | extra_out | Pad (ENU) |
|---|---|---|---|---|
| `ardupilot_iris_gimbal_0` | 1 | `udp:127.0.0.1:14650` | `127.0.0.1:14750` | (−356, −15) |
| `ardupilot_iris_gimbal_1` | 2 | `udp:127.0.0.1:14660` | `127.0.0.1:14751` | (−356, −9) |

The pads are 6 m apart. Pass conditions:
- **Identity:** on each port, `foreign_autopilot_heartbeats` is `{}`. That port carries autopilot heartbeats (comp 1) only from its own sysid.
- Each port shows `armed: false`.
- **Probe position check:** each vehicle's `enu_x` and `enu_y` are within 2 m of its pad, and `in_open_ground_zone: true`.
  - If not, write `PROBE_POSITION_UNTRUSTED` into `$RUN/probes/21_note.txt`.
  - The flight may still go ahead, but §11's LAND condition L1 cannot be met with the probe, so a manual LAND is BLOCKED for this run.

## 8. Preflight (automatic in the mission; fails closed)

`takeoff_fleet` runs the fleet connection check (2F-1a) and then `fleet_preflight` (2F-1b). If either fails:
- no takeoff command is sent;
- `run()` stops before any guidance (`PRE_MISSION_ABORTS`, 2F-1b2; VERIFIED by tests).

Preflight checks:
- both vehicles are connected and bound to their own sysids;
- the identities are unique;
- the pads are at least 2.7 m apart (hard floor), including from parked vehicles;
- the layers are 20 m and 25 m, below the geofence (40 m) and the backend ceiling;
- the pads are inside the geofence;
- battery is at least 60%;
- neither vehicle is already armed;
- each recovery destination is that vehicle's own pad.

The camera-topic check does not apply here: `camera_pipeline_enabled: false`.

The expected log line is `Fleet preflight passed. Launch waves [[…0, …1]], layers {…0: 20.0, …1: 25.0}`.

## 9. Mission

Start the mission on the host, pinned to CPUs 0–1. Verify the pin by PID.

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $PRJ
nohup env PYTHONDONTWRITEBYTECODE=1 taskset -c 0,1 $PY -u scripts/run_swarm_mission.py \
  --config config/uavsim_2uav_short_hop.yaml --sim-mode sitl --flight-backend ardupilot \
  --uavsim-manifest $RUN/manifest.json --duration 600 --smoke-test --log-dir $RUN/run \
  > $RUN/mission_console.txt 2>&1 & echo $! > $RUN/mission.pid
echo "mission start at T0+$(el)s" | tee $RUN/09_mission_start.txt
sleep 2; taskset -cp $(cat $RUN/mission.pid) | tee -a $RUN/09_mission_start.txt        # expect 0,1
```

What the code does (VERIFIED from `swarm_orchestrator.run()` and `_run_short_hop`):

| Phase | Behaviour | Wall bound in code | Stop or abort |
|---|---|---|---|
| Connect, preflight | Concurrent sysid-strict connect, then fleet preflight | Connect timeouts | Gate failure: no takeoff, no guidance |
| Launch | One wave (pads 6 m apart > 4.2 m budget). Each vehicle climbs vertically over its own pad, to 20 m or 25 m | `climb_timeout_wall_s` 240 s per vehicle | A failed or timed-out climb lands and isolates that vehicle only |
| Release | Horizontal movement only when both are at their layer ±1.5 m (or a failed one has landed and disarmed) | Climb timeout | `LAUNCH_SEPARATION_NOT_CONFIRMED`: no hop; recovery |
| Check | Legs checked statically against each other and against the geofence | — | `SHORT_HOP_PLAN_REJECTED`: zero movement commands; recovery |
| Hold | 10 s simulated | `wait_timeout_wall_s` 300 s | `SHORT_HOP_HOLD_TIMEOUT`: recovery |
| Leg | One goto per vehicle, 40 m east of its own pad at its own layer (end points (−316, −15) and (−316, −9), both inside the open-ground zone). Arrival within 2 m | `leg_timeout_wall_s` 240 s | `LEG_TIMEOUT` holds that vehicle only |
| Dwell | 20 s simulated | 300 s | `SHORT_HOP_DWELL_TIMEOUT`: recovery |
| Recovery (`shutdown()`) | Both hold at their own layer, then `LandingScheduler` releases them in turn, lowest layer (vehicle 0) first. Each does a guarded return to its own pad at its own layer, then descends. The next vehicle is released only after **landed and disarmed**. One descent at a time | `recovery_timeout_wall_s` 900 s per vehicle | Timeout or failure locks that vehicle's zone and the queue continues. Blocked pad: `land_if_open_ground`, which lands only if the position is confirmed open ground and otherwise commands nothing and logs `OPERATOR ACTION REQUIRED` |

Corrections to revision 1, all VERIFIED from code:
- **`--duration` and `--wall-clock-timeout` do NOT apply to the short hop.** Both are applied in `run()` only after the short-hop branch has returned.
- **The mission failsafe loop (`_failsafe_tick`: battery, link, geofence actions) does NOT run during the short hop.** Its only caller is the search-mission loop.
  - During recovery, `_monitor_during_return` only records geofence violations.
  - ArduPilot's own failsafes under the official parm still apply. They are not ours, and are not changed.
- **No per-vehicle mission failsafe acts during the hop.** The protections in effect are the static leg check, the per-phase timeouts, per-vehicle hold on leg timeout, and staggered recovery.

Expected end reason: `SHORT_HOP_COMPLETE`, or `SHORT_HOP_PARTIAL` if a leg timed out. `summary.json` → `fleet_diagnostics` contains the connection report, the layers, the launch waves, the leg outcomes, the recovery states (`recovery`) and the per-vehicle `mavlink_isolation` counters.

## 10. Time budget: the 15-minute target and the 12-minute point

The timeline below is an unmeasured estimate (PLANNED), based on about 0.6× RTF airborne (F2 hover, REPORTED):

| Interval | Estimate (wall) |
|---|---|
| `up` (F2: 19 s) | ~0.5 min |
| §6–§7 checks | 1–2 min |
| Connect and preflight | ~0.5 min |
| Climbs | 1–2 min |
| Hold, leg and dwell | 1.5–2.5 min |
| Two staggered recoveries | 3–5 min |
| Cleanup | 1–2 min |
| **Total** | **≈ 8.5–14.5 min** |

There is a hard limit in the other direction: the code's own wall bounds add up to more than 40 minutes (climb 240 s + hold 300 s + leg 240 s + dwell 300 s + 2 × 900 s recovery). The 15-minute target is a benchmark, not a guarantee.

Rules:
1. **T0+12:00. Stop new mission progression, then recover.**
   - Check: `grep -n "Executing graceful swarm shutdown\|Staggered recovery finished\|Termination Reason" $RUN/mission_console.txt`, and write the result to `$RUN/12min_check.txt`.
   - If recovery has started, or the mission has ended: do nothing. Let recovery finish.
   - If recovery has **not** started: **BLOCKED.** The existing code has no verified way to make the short hop skip forward to recovery on a wall-clock signal (see §11 C).
     - Record `12MIN_RECOVERY_NOT_STARTED`.
     - Do not interrupt the mission. Its own per-phase timeouts lead it into the same staggered recovery.
     - Intervene only for safety (§11), never for the budget.
   - Implementing a short-hop wall-clock budget hook would be a source change. It is outside this step and needs approval.
2. **Never terminate the simulator while a UAV is airborne.** That rules out `uavsim down`, `docker stop`, `docker restart`, `pkill` of gz, arducopter or mavproxy, and stopping the container or VM.
3. **Recovery may run past 15 min.** Record the overrun as `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY`. This is a benchmark miss, not a safety failure.
4. **Cleanup (§13) starts only after §12 confirms that both vehicles are landed and disarmed.**

## 11. Emergency recovery

Principles:
- Never broadcast a command.
- Never stop the simulator while a vehicle is airborne.
- Do not invent new failsafe behaviour. The companion-loss failsafe stays OFF.
- Every action is per vehicle, through that vehicle's own MAVProxy console:
  - tmux `uavsim-rescue:ardupilot_iris_gimbal_0`, master `tcp:127.0.0.1:5760`, sysid 1;
  - tmux `uavsim-rescue:ardupilot_iris_gimbal_1`, master `tcp:127.0.0.1:5770`, sysid 2.

  The console windows and masters are REPORTED from F2 `21_consoles_tail.txt`. Sending commands through them has not been exercised in this project (UNVERIFIED).

**LAND conditions.** A manual `mode LAND` is allowed only when ALL of these hold for that vehicle:

| # | Condition | How to check it |
|---|---|---|
| L1 | The current position is confirmed inside the open-ground zone (x −365…−260, y −250…250) | The probe (`extra_out_probe.py`, 5 s) shows `in_open_ground_zone: true`, §7 did not mark the probe untrusted, AND the mission log's latest position for that vehicle agrees within 2 m. If either source is missing or they disagree, the condition is not met |
| L2 | The landing area is clear of the other vehicle: horizontal distance ≥ 4.2 m (the horizontal budget), and the other vehicle is not descending through this vehicle's column | Probe both vehicles |
| L3 | The mission is not already landing this vehicle successfully | The console shows no `return-to-spawn finished` for it and no LAND mode already in progress |
| L4 | The command goes to that vehicle's own console | Before sending, `tmux capture-pane` of that window shows the expected master port and sysid |

First stop the clock probe (§12) if it is running. It holds UDP ports 14750 and 14751. Then:

```bash
# [WORKER] read-only state of both vehicles (5 s each)
source ~/gpu_worker/bench/2f1c/env.sh
for i in 0 1; do taskset -c 0,1 $PY $A/extra_out_probe.py udpin:127.0.0.1:1475$i $((i+1)) 5 $RUN/manifest.json; done | tee -a $RUN/probes/40_emergency_state.jsonl
docker exec $C tmux capture-pane -p -S -15 -t uavsim-rescue:ardupilot_iris_gimbal_0 | tee $RUN/consoles/40_pane_v0.txt   # L4 check
# only if L1-L4 all hold, for THIS vehicle only:
docker exec $C tmux send-keys -t uavsim-rescue:ardupilot_iris_gimbal_0 'mode LAND' Enter
```

Effect on the mission (VERIFIED from code):
- After a mode change away from GUIDED, the mission ignores its own gotos and holds for that vehicle (`_guidance_allowed`).
- A guarded return in progress stops with `OPERATOR_OVERRIDE`.
- `LandingScheduler` then locks that vehicle's zone (`RECOVERY_OPERATOR_OVERRIDE`) and continues with the other vehicle.

**Cases:**

- **A. One vehicle misbehaving, mission alive.**
  - Let the existing per-vehicle handling act: climb-failure isolation, leg-timeout hold, staggered recovery.
  - If the vehicle endangers the other or leaves the expected area: manual LAND for that vehicle only, subject to L1–L4.
- **B. Both vehicles need to land, with or without the mission.**
  - Manual LAND one at a time, **lowest layer first** (vehicle 0): this follows the existing `LandingScheduler` order.
  - Wait until §12 shows vehicle 0 landed and disarmed. Then do vehicle 1, subject to L1–L4 for each.
- **C. Stopping the whole mission early (SIGINT or SIGTERM): BLOCKED.** Do not use it while a vehicle is airborne.
  - During the short hop, SIGINT makes `asyncio.run` cancel the mission task and close its event loop. That also cancels the per-vehicle telemetry tasks.
  - `run_swarm_mission.py` then calls `shutdown()` in a **new** event loop. That recovery path, after the loop restart, has no test and has never been run live. The telemetry tasks would not be running.
  - Revision 1's instruction to "send SIGINT and it runs the staggered recovery" was not verified, and is withdrawn.
- **D. The mission process dies while vehicles are airborne.**
  - No companion is commanding the vehicles, and no companion-loss failsafe acts: it is deliberately OFF. The vehicles keep their last GUIDED position target. That is ArduPilot behaviour, REPORTED and not tested here.
  - If L1–L4 hold, land as in B.
  - Restarting the mission to recover them is **BLOCKED**: it is untested with armed, airborne vehicles.
- **If L1–L4 cannot be met for an airborne vehicle: BLOCKED.**
  - Do not send LAND.
  - The vehicle stays in its current hold, or in the mission's guarded recovery, which itself lands only at the pad or on confirmed open ground.
  - Manual repositioning (another mode, or manual flight to the pad) has no verified procedure in this project.
  - Keep the simulator running, record everything and escalate to the user.

The whole hop route lies inside the open-ground zone, so in normal conditions L1 is expected to hold.

## 12. Monitoring and the landed-and-disarmed check

Start the probes right after the mission starts. All of them are passive and pinned to CPUs 0–1.

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; GZ=$(pgrep -f '^gz sim' | head -1); cd $RUN/probes
nohup taskset -c 0,1 $PY -u $A/cross_vehicle_clocks.py $RUN/probes/30_cross_vehicle_clocks.json 300 15800 \
  ardupilot_iris_gimbal_0=udpin:127.0.0.1:14750 ardupilot_iris_gimbal_1=udpin:127.0.0.1:14751 > 30_clocks_console.txt 2>&1 & echo $! > clocks.pid
nohup mpstat -P ALL 5 > 31_mpstat.txt 2>&1 & echo $! >> probes.pids
nohup pidstat -t -u -p $GZ 5 > 32_pidstat_gz_threads.txt 2>&1 & echo $! >> probes.pids
nohup nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used --format=csv -l 2 > 33_gpu.csv 2>&1 & echo $! >> probes.pids
nohup bash -c 'while true; do echo "$(date +%s) $(free -m | awk "/Mem:/{print \$3, \$7}")"; sleep 5; done' > 34_mem.txt 2>&1 & echo $! >> probes.pids
```

The clock probe:
- It runs for a **fixed 300 s window**, covering takeoff and the hop. It writes its report only at the end of that window, so killing it early loses the report. Only do that in an emergency.
- While it runs, it holds ports 14750 and 14751. The extra_out probe cannot run until it has finished.
- Camera image stamps are not applicable: no frame source exists, and port 15800 receives nothing.
- **Pass condition:** both vehicles' `rtf` differ by less than 1%.

Command isolation is read after the run:
- In `$RUN/run/summary.json`, check `fleet_diagnostics.vehicles.<id>.mavlink_isolation` for each vehicle:
  - `foreign_messages_dropped` is 0, or each drop is explained;
  - `foreign_detail` lists every rejected (sysid, compid, type, reason);
  - `own_messages_by_component` shows only this vehicle's components;
  - `connect_error` is null.
- There is no `SYSID_MISMATCH` anywhere in `mission_console.txt`.
- In the tlogs, commands are addressed only to their own `target_system`: `mavlogdump.py --types COMMAND_LONG,SET_POSITION_TARGET_GLOBAL_INT,SET_POSITION_TARGET_LOCAL_NED`.
  - The tlog location inside the container is UNVERIFIED. Find it with `docker exec $C find / -xdev -name '*.tlog' -newer $SC 2>/dev/null`.
  - Old `mav.tlog` files may be stale (a known trap). Use only files newer than `$SC`.

**Altitude-hold error**, needed for the 5 m spacing decision:
- From the mission's per-vehicle telemetry in `$RUN/run/`, record |altitude − layer| while each vehicle holds its layer during HOLD, LEG and DWELL.
- If the run dir has no such series, report it as UNKNOWN. Do not estimate it.

**Landed and disarmed: required before §13.** Run this after the console shows `Staggered recovery finished`, or after a manual landing:

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
kill -0 $(cat $RUN/probes/clocks.pid) 2>/dev/null && echo "WAIT: clock probe still holds 14750/14751"
for i in 0 1; do taskset -c 0,1 $PY $A/extra_out_probe.py udpin:127.0.0.1:1475$i $((i+1)) 10 $RUN/manifest.json; done | tee $RUN/probes/50_landed_check.jsonl
for i in 0 1; do echo "== v$i"; docker exec $C tmux capture-pane -p -S -20 -t uavsim-rescue:ardupilot_iris_gimbal_$i; done > $RUN/consoles/50_panes_after_landing.txt
grep -n "Staggered recovery finished\|return-to-spawn finished" $RUN/mission_console.txt | tee -a $RUN/probes/50_landed_check.jsonl
```

Cleanup is allowed only when **both** lines show `"landed_and_disarmed": true`, and also `"armed": false` and `rel_alt_m` < 0.5.
- If `EXTENDED_SYS_STATE` was not received, the probe's landed state rests on armed status and relative altitude alone; note this in the evidence.
- The recovery summary should agree: `fleet_diagnostics.recovery` with both landed. If the mission is still running, wait for it to exit (`kill -0 $(cat $RUN/mission.pid)` fails) before reading `summary.json`.
- If either vehicle is not confirmed: do not clean up. Keep the simulator running, repeat the check, and use §11 if needed.

## 13. Shutdown and cleanup (only after §12 passes, or if nothing was ever armed)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
kill -0 $(cat $RUN/mission.pid) 2>/dev/null && echo "WAIT: mission still running (shutdown/summary in progress)"
kill $(cat $RUN/probes/keeper.pid) $(cat $RUN/probes/probes.pids) 2>/dev/null
docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -60 -t uavsim-rescue:$w; done' > $RUN/consoles/21_consoles_tail.txt 2>&1
timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/07_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/07_down.txt
docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' | tee -a $RUN/07_down.txt     # expect 0
echo "cleanup done at T0+$(el)s" | tee $RUN/13_cleanup_done.txt
```

- If processes remain after `down`, and §12 has confirmed both vehicles landed and disarmed: `docker exec $C bash -c 'pkill -TERM -f "[g]z sim|[a]rducopter|[m]avproxy"'`, inside the benchmark container only.
- Never use an unbracketed `pkill -f` inside `bash -lc`: it matches its own shell.
- Leave the container idle. Deallocating the worker needs the user's approval.

## 14. Evidence copy-back (no `--delete`)

```bash
# [MAIN VM]
RUN_ID=$(cat $P/phase_reports/phase_2F/evidence/live/CURRENT_RUN_ID); LOCAL_EV=$P/phase_reports/phase_2F/evidence/live/$RUN_ID
rsync -a --exclude '*.tlog*' pushpak-spot:gpu_worker/bench/2f1c/runs/$RUN_ID/ $LOCAL_EV/worker/
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py \
  config/uavsim_2uav_short_hop.yaml' | diff $LOCAL_EV/00_main_sha.txt - && echo "worker source unchanged"
```

Copy the tlogs separately, after locating them (§12). The evidence set is:

| Item | Files |
|---|---|
| Records | `00_*`, `01_up.txt`, `07_down.txt`, `manifest.json`, `T0`, `12min_check.txt`, `13_cleanup_done.txt` |
| Mission | `mission_console.txt`, `run/summary.json` and the run dir |
| Probes | `11_affinity*`, `20_*`/`21_*` identity, `30_cross_vehicle_clocks.json`, `31`–`34` resources, `50_landed_check.jsonl` |
| Consoles | console captures |
| tlogs | tlogs, plus the `mavlogdump` extracts |

## 15. Pass criteria for 2F-1c

Both vehicles must:
- connect with their own sysids (1 and 2);
- pass preflight;
- climb to separate layers (20 m and 25 m);
- fly the hop, independently commanded;
- return one at a time;
- land at their own pads, and pass the landed-and-disarmed check in §12.

In addition:
- §6 affinity verification passed;
- zero foreign commands and zero identity faults;
- the clock report was produced, with RTF matched within 1%;
- the altitude-hold error was recorded, or reported as UNKNOWN.

The time budget is recorded separately:

| Result | Meaning |
|---|---|
| `WITHIN_15_MIN` | Within the target |
| `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY` | Over 15 minutes, but not a safety failure |
| `12MIN_RECOVERY_NOT_STARTED` | Reported as a BLOCKED finding |

Anything else is reported as failed, with its evidence.

## 16. Open items before or during 2F-1c (not silently verified)

| Item | Status |
|---|---|
| Wall-clock stop for the short hop at T0+12:00 | **BLOCKED.** No code path; it would need a source change and approval |
| SIGINT or SIGTERM recovery during the short hop | **BLOCKED.** Cross-event-loop shutdown path untested |
| Restarting the mission while vehicles are airborne | **BLOCKED.** Untested |
| Manual repositioning when the LAND conditions fail | **BLOCKED.** No verified procedure |
| Mission failsafe loop during the short hop | Not running (VERIFIED from code). Only static checks, timeouts and staggered recovery apply |
| `extra_out_probe.py`, the ENU conversion and the tmux `send-keys` route | UNVERIFIED. §7 validates the probe against the pads before takeoff |
| tlog location | UNVERIFIED |
| Two camera streams, and camera → detection → GCS | Not part of 2F-1c; planned for 2F-1d |
| 5 m spacing budget (assumes altitude-hold error of about 1 m or less) | To be measured here |
