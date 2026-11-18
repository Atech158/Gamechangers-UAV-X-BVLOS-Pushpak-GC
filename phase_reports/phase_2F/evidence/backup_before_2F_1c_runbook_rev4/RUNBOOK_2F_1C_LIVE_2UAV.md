# Runbook: Phase 2F-1c, first live two-UAV test (PREPARED; NOT EXECUTED)

**Status:** PLANNED. Live testing needs separate user authorization. Nothing in this runbook has been run.

**Revision:** 3 (2026-11-11). It follows `STEP_2F_1C0_SAFETY_REPORT.md`, which is the source of truth for the safety behaviour described here.
- The change list is in `RUNBOOK_2F_1C_REVISION_NOTES.md`.
- Revision 2 is kept in `evidence/backup_before_2F_1c_runbook_rev3/`; revision 1 in `evidence/backup_before_2F_1c_runbook_rev/`.

**Fixed for this test:**
- **Fleet:** exactly 2 UAVs:
  - `ardupilot_iris_gimbal_0`: sysid 1, layer 20 m;
  - `ardupilot_iris_gimbal_1`: sysid 2, layer 25 m.
- **Mission:** the existing short hop, `config/uavsim_2uav_short_hop.yaml`, unchanged:
  - takeoff to the layers;
  - hold 10 s simulated;
  - one 40 m east leg per vehicle at its own layer;
  - dwell 20 s simulated;
  - staggered recovery.
- **Cameras: off** (`camera_pipeline_enabled: false`). Camera integration is reserved for 2F-1d.
- **Official environment:** official image, world and physics; official parm (sha `82fca059…`); seed 1308.
- **Companion-loss overlay: OFF.** No overlay file is copied and no parameter is changed.
- **Worker:** `pushpak-spot`, a Spot NC8as_T4_v3 with 8 vCPUs.

**Time budget:** a 15-minute target, measured from T0 (the moment before `uavsim up`) to the end of cleanup.
- At T0+12:00 the mission stops its own progression (`--deadline-epoch`; §10). The stop can be delayed by up to 240 s if a climb is in progress.
- Safe recovery always takes priority over the budget.
- Gazebo, Docker and the worker are never stopped while either vehicle may be airborne.

**Labels:**

| Label | Meaning |
|---|---|
| VERIFIED (code/mock) | Checked by reading the code or by mocked tests (2F-1c0: 764 passed, 1 xfailed). **Not live-validated.** |
| REPORTED | From earlier live runs |
| UNVERIFIED | Not exercised live. **Every 2F-1c0 safety behaviour is UNVERIFIED live** |
| BLOCKED | No safe action can be verified from the existing implementation, so none is prescribed |

## Operator responsibilities (read before starting)

One named operator is responsible for the run from §5 to §13.

1. **Never** stop Gazebo, the container, Docker or the worker while either vehicle may be armed or airborne. That rules out:
   - `uavsim down`, `docker stop`, `docker restart`, `docker rm`;
   - `pkill` of gz, arducopter or mavproxy;
   - deallocating or stopping the VM;
   - `kill -9` of the mission.

   The only exception is §13, after the §12 landed-and-disarmed check has passed.
2. Keep one shell watching `mission_console.txt` (§9) and note the key log lines with their times.
3. **Whole-run stop:** send SIGINT **once** (§11 B). Do not escalate to SIGKILL. Repeated SIGINT or SIGTERM does nothing more.
4. At **T0+12:00**, confirm that the automatic deadline stop appeared, or that recovery or the run had already ended (§10).
5. **Exit code 3** (`RECOVERY_UNCONFIRMED`): no cleanup. Keep everything running and follow §11 E.
6. Watch for these cases, which need operator action (§11):
   - a vehicle on lost link at recovery time;
   - a queued vehicle on low battery;
   - an operator-taken-over vehicle that is still airborne;
   - a mission process that died.
7. Manual commands go only to one vehicle, through its own MAVProxy console, and only when L1–L4 hold (§11). Never broadcast.
8. If a situation matches a BLOCKED row in §16:
   - do not improvise a new procedure;
   - keep the simulator running;
   - record the state;
   - escalate to the user.
9. Record every manual action, with its UTC time, in `$RUN/operator_log.txt`.

## 0. Preconditions (stop if any fails)

- [ ] The user has separately authorized 2F-1c live testing.
- [ ] Run the full suite now, at the current HEAD and working tree, on the main VM.
  - Expected: **764 passed, 1 xfailed**, the result recorded after 2F-1c0. The xfail is the known legacy MAVSDK `instance_id` bug.
  - Any other count means **STOP**.

  ```bash
  # [MAIN VM], after §1 has defined LOCAL_EV
  cd /home/azureuser/uavx-project
  git rev-parse HEAD > $LOCAL_EV/00_head.txt; git status --short | sha256sum >> $LOCAL_EV/00_head.txt
  PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q > $LOCAL_EV/00_pytest_full.txt 2>&1; echo "rc=$?" >> $LOCAL_EV/00_pytest_full.txt
  tail -2 $LOCAL_EV/00_pytest_full.txt          # must read: 764 passed, 1 xfailed ... rc=0
  sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py src/uavx/perception/camera_router.py \
    src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py scripts/run_swarm_mission.py \
    config/uavsim_2uav_short_hop.yaml > $LOCAL_EV/00_main_sha.txt
  ```
- [ ] The worker is running: `ssh pushpak-spot uptime`. It is a Spot VM and is often evicted. Take no Azure action without approval.

## 1. Run identity and evidence directories (one `$RUN` for the whole test)

Every command below uses these variables and nothing else.
- Main-VM blocks are marked **[MAIN VM]**.
- Worker blocks are marked **[WORKER]**. Run them in one tmux session on the worker (`ssh pushpak-spot`, then `tmux new -s 2f1c`).
- Start every worker block with `source ~/gpu_worker/bench/2f1c/env.sh`.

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
oplog() { echo "\$(date -u +%FT%TZ) T0+\$(el)s \$*" | tee -a \$RUN/operator_log.txt; }
EOF
ssh pushpak-spot "mkdir -p ~/gpu_worker/bench/2f1c/assets ~/gpu_worker/bench/2f1c/runs/$RUN_ID/{run,probes,consoles}"
rsync -a $LOCAL_EV/env.sh pushpak-spot:gpu_worker/bench/2f1c/env.sh       # no delete flag
ssh pushpak-spot 'source ~/gpu_worker/bench/2f1c/env.sh && ls -d $RUN/run $RUN/probes $RUN/consoles'   # all three must exist
```

Layout:
- Worker: `$RUN/` holds the run outputs:
  - `T0`, `manifest.json`, `mission_console.txt`;
  - `mission.pid`: the Python process;
  - `mission_exit.txt`;
  - `operator_log.txt`;
  - subdirectories `run/` (the mission's `--log-dir`), `probes/` and `consoles/`.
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

Write the passive probe used in §7, §11 and §12. It is read-only and sends nothing. It is **UNVERIFIED**: compiled, never run against a live vehicle.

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
    elif t == "SYS_STATUS":
        st["battery_pct"] = msg.battery_remaining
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
- The open-ground zone uses the same formula as `guarded_rts.safe_zone_from_manifest`: x from −365 to −260, y from −250 to 250 for the official manifest.
- `battery_pct` is the autopilot's `SYS_STATUS.battery_remaining`. It is read for operator awareness only.
- §7 checks the probe against both pads before takeoff. If that check fails, its position and zone answers are **not trusted**.

## 3. Source synchronisation (NON-destructive)

**Do not use `02_sync_source.sh`.**
- Its `--delete-excluded` deletes every excluded path on the worker: `uavsim/build`, `uavsim_runs`, logs and evidence.
- `meity_grand_challenge` (official) is not re-synced.

```bash
# [MAIN VM]
cd $P
SYNC="rsync -a --itemize-changes --exclude __pycache__/ --exclude '*.pyc'"
for d in src scripts config; do eval $SYNC --dry-run $d/ pushpak-spot:gpu_worker/uavx-project/$d/; done | tee $LOCAL_EV/03_sync_dryrun.txt
grep -c '^\*deleting' $LOCAL_EV/03_sync_dryrun.txt      # must print 0 (no delete flag is used)
for d in src scripts config; do eval $SYNC $d/ pushpak-spot:gpu_worker/uavx-project/$d/; done | tee $LOCAL_EV/03_sync.txt
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py \
  scripts/run_swarm_mission.py config/uavsim_2uav_short_hop.yaml' > $LOCAL_EV/03_worker_sha.txt
diff $LOCAL_EV/00_main_sha.txt $LOCAL_EV/03_worker_sha.txt && echo "worker source == main VM source"   # otherwise STOP
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && ~/uavx-env/bin/python scripts/run_swarm_mission.py --help | grep -c -- --deadline-epoch'   # must print 1 or more (2 on the main VM)
```

The last line confirms that the worker's mission CLI has the 2F-1c0 `--deadline-epoch` option. If it prints 0: **STOP**.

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
date +%s > $RUN/T0; echo "deadline_epoch=$(( $(cat $RUN/T0) + 720 ))" | tee $RUN/T0_deadline.txt
timeout 420 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; \
  ./bin/uavsim up $SC --team pushpak_2f1c --seed 1308 2>&1" > $RUN/01_up.txt; echo "up rc=$? at $(el)s" | tee -a $RUN/01_up.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json $RUN/manifest.json && ls -l $RUN/manifest.json
```

- Simulator CPU affinity is set only by §6. A `taskset` on `docker exec` would pin only the Docker client.
- If `up` fails (rc ≠ 0), no vehicle is armed. Go to §13 and record the failure.

## 6. CPU affinity (Gazebo main thread on CPU 2)

`affinity_keeper.sh` runs on the **worker host**, not inside the container. It does the following:
- It finds the Gazebo server with `pgrep -f '^gz sim'`.
- It pins the thread whose TID equals that PID (the main thread, SimulationRunner plus DART physics, REPORTED from the D1 profile) to CPU 2.
- It pins every other thread in the container to CPUs 3–7, and re-applies both every 5 s.
- CPUs 0–1 are left to the OS and to the host-side mission and probes.

```bash
# [WORKER], after "up rc=0"
source ~/gpu_worker/bench/2f1c/env.sh
GZN=$(pgrep -fc '^gz sim'); GZ=$(pgrep -f '^gz sim' | head -1); echo "gz_count=$GZN gz_pid=$GZ" | tee $RUN/probes/11_gz_pid.txt
#   STOP unless gz_count=1
nohup bash $A/affinity_keeper.sh $RUN/probes/11_affinity.log 2 3-7 5 > /dev/null 2>&1 & echo $! > $RUN/probes/keeper.pid
sleep 12
GZ=$(pgrep -f '^gz sim' | head -1)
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
- The keeper log names the same TID.

Otherwise: **STOP**. Kill the keeper. No vehicle is armed yet, so §13 cleanup is safe.

## 7. Vehicle identity and position-probe validation (nothing is armed yet)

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
- On each port, `foreign_autopilot_heartbeats` is `{}`.
- Each port shows `armed: false`.
- **Probe position check:** each vehicle's `enu_x` and `enu_y` are within 2 m of its pad, and `in_open_ground_zone: true`.
  - If not, write `PROBE_POSITION_UNTRUSTED` into `$RUN/probes/21_note.txt`.
  - The flight may still go ahead, but L1 in §11 cannot be met with the probe, so every manual LAND is **BLOCKED** for this run.

## 8. Preflight (automatic in the mission; fails closed)

`takeoff_fleet` runs the fleet connection check and then `fleet_preflight`. If either fails:
- no takeoff command is sent;
- `run()` stops before any guidance.

Both are VERIFIED (code/mock).

Preflight checks:
- both vehicles are connected and bound to their own sysids;
- the identities are unique;
- the pads are at least 2.7 m apart;
- the layers are 20 m and 25 m, below the 40 m geofence and the backend ceiling;
- the pads are inside the geofence;
- battery is at least 60%;
- neither vehicle is already armed;
- each recovery destination is that vehicle's own pad.

The camera-topic check does not apply here (camera off).

The expected log line is `Fleet preflight passed. Launch waves [[…0, …1]], layers {…0: 20.0, …1: 25.0}`.

**Before takeoff:** if the deadline has already passed (for example, if start-up took more than 12 minutes), or if SIGINT arrives before takeoff, the mission ends with `WALL_CLOCK_DEADLINE` or `OPERATOR_SIGINT` and sends no takeoff command.

## 9. Mission

The mission is started in a background subshell that records the exit code. The **Python process PID** is recorded separately; it is the target for SIGINT.

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $PRJ
DEADLINE=$(( $(cat $RUN/T0) + 720 ))                         # T0 + 720 s, T0 taken before `uavsim up` (§5)
( PYTHONDONTWRITEBYTECODE=1 taskset -c 0,1 $PY -u scripts/run_swarm_mission.py \
    --config config/uavsim_2uav_short_hop.yaml --sim-mode sitl --flight-backend ardupilot \
    --uavsim-manifest $RUN/manifest.json --duration 600 --smoke-test --log-dir $RUN/run \
    --deadline-epoch $DEADLINE > $RUN/mission_console.txt 2>&1
  echo "exit=$? at $(date -u +%FT%TZ)" > $RUN/mission_exit.txt ) &
sleep 3
pgrep -f -- "--log-dir $RUN/run" | tee $RUN/mission.pid          # must print exactly ONE pid
ps -o pid=,comm=,args= -p $(cat $RUN/mission.pid) | cut -c1-160      # comm must be python…; args include --deadline-epoch
taskset -cp $(cat $RUN/mission.pid)                               # expect 0,1
oplog "mission started, pid $(cat $RUN/mission.pid), deadline_epoch $DEADLINE"
```

Notes:
- `--duration 600` does not bound the short hop. The bound comes from `--deadline-epoch` plus the profile's own timeouts.
- If `mission.pid` has zero lines or more than one: **STOP before takeoff.** No guidance has been sent before preflight. Send SIGINT to every listed PID, wait for `mission_exit.txt`, then go to §13.

Watch the run in a second tmux pane:

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
tail -F $RUN/mission_console.txt | grep --line-buffered -E "Fleet preflight|Launch complete|NOT released|STOP REQUESTED|SAFETY |FAILSAFE|Short hop rejected|isolated|Executing graceful swarm shutdown|Staggered recovery finished|Recovery confirmed|RECOVERY NOT CONFIRMED|Exit 3|OPERATOR"
```

What the code does. Every row is VERIFIED (code/mock) and UNVERIFIED live:

| Phase | Behaviour | Wall bound | Safety monitoring |
|---|---|---|---|
| Connect, preflight | Sysid-strict connect, then fleet preflight | Connect timeouts | Gate: failure means no takeoff |
| **Launch (climb)** | One wave. Each vehicle climbs vertically over its own pad, to 20 m or 25 m | `climb_timeout_wall_s` **240 s** | **The safety supervisor does NOT monitor the climb.** Protection during the climb is limited to the climb timeout and per-vehicle land-and-isolate on a failed or timed-out climb. A deadline or SIGINT during the climb takes effect only when the climb command returns: **up to 240 s later** |
| Release | Horizontal movement only when both are at their layer ±1.5 m | 240 s | Stop requests are checked every 0.5 s |
| Check | Static leg check against the other leg and the geofence | — | Rejection means zero movement |
| Hold, leg, dwell | Hold 10 s simulated; one 40 m east leg per vehicle at its own layer, ending at (−316, −15) and (−316, −9), both inside the open-ground zone; dwell 20 s simulated | 300 s, 240 s, 300 s | **Hop safety loop** (every 0.5 s): geofence, battery (20% return, 10% critical), FailsafeSupervisor (link, heartbeat, GPS, critical battery without position, operator takeover, navigation). Stop requests are checked continuously |
| Recovery (`shutdown()`) | Both hold at their layer. `LandingScheduler` releases them in turn, vehicle 0 (lowest layer) first: guarded return to its own pad, then descent. The next is released only after **landed and disarmed** | 900 s per vehicle | The hop safety loop keeps running. The vehicle that is returning is owned by its guarded return. A deadline or signal is recorded only, and never stops recovery |
| Confirmation | Every vehicle, isolated ones included, must be disarmed and below 0.5 m | 120 s | Otherwise `RECOVERY_UNCONFIRMED`, status BLOCKED, exit code 3 |

Safety-event effects during the hop (VERIFIED code/mock):

| Event | Effect |
|---|---|
| Geofence, battery return or critical (with a position), supervisor return request | That vehicle's guidance stops. The whole fleet stops progressing (`SAFETY_RECOVERY_REQUIRED`) and goes to staggered recovery |
| Link lost, GPS | That vehicle is suspended and gets no new guidance. **The other vehicle continues** |
| Critical battery without a position | The existing `forced_land()` on that vehicle only. It is declared an emergency, its zone is protected, and it is never re-commanded |
| Operator or mode takeover | That vehicle is isolated and the mission sends it nothing more. The other continues |

The expected end is `SHORT_HOP_COMPLETE` with exit code 0 and `recovery_status: CONFIRMED_LANDED_DISARMED`.

The summary JSON path is printed on the console line `Summary JSON Log:`. Its `fleet_diagnostics` contains:
- `safety_timeline`: `deadline_epoch_s`, `deadline_activated`, `stop`, `signals`, `safety_events`, `recovery_started_epoch_s`, `recovery_completed_epoch_s`, `recovery_status`, `airborne_after_recovery`, `termination_before_recovery`;
- `short_hop`, `recovery`, `hop_recovery_required`, `hop_emergency_landing`;
- per-vehicle `mavlink_isolation`.

## 10. Time budget and the automatic deadline

Estimate (PLANNED, unmeasured; about 0.6× RTF airborne, F2 REPORTED):

| Interval | Estimate (wall) |
|---|---|
| `up` | ~0.5 min |
| §6–§7 | 1–2 min |
| Connect and preflight | ~0.5 min |
| Climbs | 1–2 min |
| Hold, leg and dwell | 1.5–2.5 min |
| Staggered recovery | 3–5 min |
| Cleanup | 1–2 min |
| **Total** | **≈ 8.5–14.5 min** |

The automatic deadline:
- `--deadline-epoch` = T0 + 720 s.
- At that moment the mission logs `=== STOP REQUESTED: WALL_CLOCK_DEADLINE in phase <phase> …`. It then sends no further guidance, holds a vehicle that is still on its leg, and starts the staggered recovery.
- If the deadline falls during the **climb**, the stop takes effect only when the climb command returns, **up to 240 s later**. A climb that started before T0+12:00 may still be completing until about T0+16:00.
- A deadline during recovery is only recorded. Recovery continues to the end, even beyond 15 minutes.

Operator checks:
1. **T0+12:00 to T0+12:30.** Run `grep -n "STOP REQUESTED\|Executing graceful swarm shutdown\|Recovery confirmed\|RECOVERY NOT CONFIRMED" $RUN/mission_console.txt > $RUN/12min_check.txt`. One of these must hold:
   - (a) `mission_exit.txt` exists: the run has ended;
   - (b) `Executing graceful swarm shutdown` appeared before T0+12:00: recovery was already running;
   - (c) `STOP REQUESTED: WALL_CLOCK_DEADLINE` appeared;
   - (d) the last phase line is the launch (`Fleet preflight passed` with no `Launch complete` yet): the climb is delaying the deadline by up to 240 s.
2. **If none of (a)–(d) holds by T0+12:30:** send **one** SIGINT (§11 B) and `oplog` it.
3. **If neither a stop line nor recovery has appeared by T0+16:30:**
   - the mission is unresponsive: **BLOCKED**;
   - do not kill it and do not stop the simulator;
   - follow §11 D for each vehicle, then escalate.
4. Recovery may run past 15 minutes. Record that as `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY`: a benchmark miss, not a safety failure.

## 11. Stops, emergencies and operator intervention

**Principles:**
- Never broadcast a command.
- Never stop Gazebo, Docker or the worker while either vehicle may be airborne.
- Do not invent new failsafe behaviour. The companion-loss failsafe stays OFF.
- Manual actions go to one vehicle, through its own MAVProxy console:
  - tmux `uavsim-rescue:ardupilot_iris_gimbal_0`, master `tcp:127.0.0.1:5760`, sysid 1;
  - tmux `uavsim-rescue:ardupilot_iris_gimbal_1`, master `tcp:127.0.0.1:5770`, sysid 2.

  The windows are REPORTED from F2. Sending commands through them is UNVERIFIED.

**LAND conditions.** A manual `mode LAND` is allowed only when ALL of these hold for that vehicle:

| # | Condition | How to check it |
|---|---|---|
| L1 | The current position is confirmed inside the open-ground zone (x −365…−260, y −250…250) | The probe (5 s) shows `in_open_ground_zone: true`, §7 did not mark the probe untrusted, AND the mission log's latest position for that vehicle agrees within 2 m. If the mission log has no current position (for example, on link loss), the probe alone is not enough: L1 is not met |
| L2 | The other vehicle is at least 4.2 m away horizontally, and not in this vehicle's descent column | Probe both vehicles |
| L3 | The mission is not currently landing this vehicle successfully | No `return-to-spawn finished` for it yet, and the console shows its guarded return making progress. Do not interfere with a working recovery |
| L4 | The command goes to that vehicle's own console | Before sending, `tmux capture-pane` of the window shows the expected master port and sysid |

First stop the clock probe (§12) if it is running: it holds UDP ports 14750 and 14751. Then:

```bash
# [WORKER] read-only state of both vehicles (5 s each)
source ~/gpu_worker/bench/2f1c/env.sh
for i in 0 1; do taskset -c 0,1 $PY $A/extra_out_probe.py udpin:127.0.0.1:1475$i $((i+1)) 5 $RUN/manifest.json; done | tee -a $RUN/probes/40_emergency_state.jsonl
docker exec $C tmux capture-pane -p -S -15 -t uavsim-rescue:ardupilot_iris_gimbal_0 | tee $RUN/consoles/40_pane_v0.txt   # L4 check
# only if L1-L4 all hold, for THIS vehicle only:
docker exec $C tmux send-keys -t uavsim-rescue:ardupilot_iris_gimbal_0 'mode LAND' Enter; oplog "manual LAND v0"
```

Effect on the mission (VERIFIED code/mock):
- After the mode change, the mission treats the vehicle as an operator takeover and isolates it. It sends that vehicle nothing more.
- A guarded return already in progress stops with `OPERATOR_OVERRIDE`. The scheduler locks that vehicle's zone and continues with the other vehicle.
- The confirmation step waits up to 120 s for the vehicle to be disarmed on the ground. If it is not, the run ends `RECOVERY_UNCONFIRMED` (exit code 3).

**Cases:**

**A. One vehicle misbehaving, mission alive.**
- Let the existing per-vehicle handling act:
  - climb-failure land-and-isolate;
  - suspension on link loss or GPS loss;
  - recovery on geofence or battery events.
- If the vehicle endangers the other or leaves the expected area: manual LAND for that vehicle only, subject to L1–L4.

**B. Whole-run stop: Ctrl-C (SIGINT). This is the supported way to stop.**
- Send it **once**:

  ```bash
  kill -INT $(cat $RUN/mission.pid); oplog "SIGINT sent"
  ```

  This is equivalent to Ctrl-C in a foreground terminal.
- Effect (VERIFIED code/mock; **UNVERIFIED live**):
  - The mission logs `STOP REQUESTED: OPERATOR_SIGINT`, ends progression, and runs the staggered recovery in the same event loop, with telemetry alive.
  - The vehicle links close only after recovery.
- Repeated SIGINT, SIGTERM, or a signal during recovery: recorded as `IGNORED_RECOVERY_ALREADY_OWNED`. Nothing more happens and no second recovery starts. **Do not escalate** to SIGKILL.
- During the **climb**, the stop takes effect only when the climb command returns, up to 240 s later.
- Before takeoff: the mission sends no takeoff command and exits.

**C. Both vehicles need to land, mission alive and recovering.**
- Let the staggered recovery work: vehicle 0 first, then vehicle 1.
- Intervene only for a vehicle that L3 shows is not making progress, and only with L1–L4.

**D. Mission process died, or is unresponsive (§10 step 3), while vehicles are airborne.**
- No companion is commanding the vehicles, and no companion-loss failsafe acts (it is OFF). The vehicles keep their last GUIDED target: REPORTED ArduPilot behaviour, not tested here.
- If L1–L4 hold: manual LAND, lowest layer first. Land vehicle 0, wait until §12 shows it landed and disarmed, then land vehicle 1.
- Restarting the mission with airborne vehicles: **BLOCKED** (untested).
- If L1–L4 cannot be met: **BLOCKED** (see the last case in this list).

**E. Exit code 3 (`RECOVERY_UNCONFIRMED`).**
- Meaning: after recovery, at least one vehicle was still armed or above 0.5 m. Listed in `safety_timeline.airborne_after_recovery`.
- `recovery_status` is `BLOCKED`, and the original outcome is in `termination_before_recovery`.
- **Do not stop Gazebo, Docker or the worker. Do not run §13.**
- Probe both vehicles. For each vehicle that is still airborne:
  - identify the reason from `fleet_diagnostics.recovery` (scheduler state and reason) and from `vehicle_outcomes`;
  - then apply §11 D (L1–L4).
- Once §12 shows both landed and disarmed, continue to §13. Record the result as `RECOVERY_UNCONFIRMED_THEN_OPERATOR_LANDED`.

**F. Link loss (operator intervention).**
- During the hop, a vehicle whose companion link is lost is suspended. The other continues.
- At recovery, its guarded return will probably end `TELEMETRY_LOST`. The scheduler then locks its zone and moves on, so expect `RECOVERY_UNCONFIRMED` (exit code 3).
- The mocked tests cannot show this outcome. It is UNVERIFIED.
- The mission log has no current position for that vehicle, so L1 cannot be confirmed from two sources. **Manual LAND is therefore BLOCKED** unless the companion link returns and the mission log shows its position again.
- If MAVProxy itself has also lost the vehicle (the probe shows no heartbeat on its port): **BLOCKED**.
- Keep the simulator running and escalate.

**G. Low battery while waiting in the landing queue.**
- The `LandingScheduler` order is fixed: vehicle 0 first. A queued vehicle with low battery is **not moved forward**. Its battery events are only recorded (`SAFETY BATTERY_…` in phase `RECOVERY`).
- Critical battery without a GPS position still gets the existing automatic forced landing.
- Critical battery **with** a position gets no automatic action while the vehicle waits.
- Operator action: watch `battery_pct` on the probe for the waiting vehicle. If it reaches 10% or less while still waiting, a manual LAND is allowed if L1–L4 hold. Otherwise **BLOCKED**.
- Battery was at least 60% at preflight and the run is short, so this is not expected (PLANNED estimate).

**Any airborne vehicle for which L1–L4 cannot be met: BLOCKED.**
- Do not send LAND, and do not try manual repositioning: no procedure is verified.
- Keep everything running, record it, and escalate to the user.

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
- It runs for a fixed 300 s window and writes its report only at the end.
- While it runs it holds ports 14750 and 14751, so the extra_out probe cannot run until it has finished.
- Camera stamps are not applicable (camera off).
- **Pass condition:** both vehicles' `rtf` differ by less than 1%.

Command isolation is read after the run, from the summary JSON (path on the console line `Summary JSON Log:`):
- `fleet_diagnostics.vehicles.<id>.mavlink_isolation`:
  - `foreign_messages_dropped` is 0, or each drop is explained;
  - `foreign_detail` is complete;
  - `own_messages_by_component` shows only this vehicle's components;
  - `connect_error` is null.
- There is no `SYSID_MISMATCH` anywhere.
- In the tlogs, commands are addressed only to their own `target_system`: `mavlogdump.py --types COMMAND_LONG,SET_POSITION_TARGET_GLOBAL_INT,SET_POSITION_TARGET_LOCAL_NED`.
  - The tlog location is UNVERIFIED. Find it with `docker exec $C find / -xdev -name '*.tlog' -newer $SC 2>/dev/null`.
  - Use only files newer than `$SC`.

**Altitude-hold error:** from the mission's per-vehicle telemetry in `$RUN/run/`, record |altitude − layer| during HOLD, LEG and DWELL. If no such series exists, report UNKNOWN.

**Landed and disarmed: required before §13.**

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
cat $RUN/mission_exit.txt 2>/dev/null || echo "WAIT: mission still running"
kill -0 $(cat $RUN/probes/clocks.pid) 2>/dev/null && echo "WAIT: clock probe still holds 14750/14751"
for i in 0 1; do taskset -c 0,1 $PY $A/extra_out_probe.py udpin:127.0.0.1:1475$i $((i+1)) 10 $RUN/manifest.json; done | tee $RUN/probes/50_landed_check.jsonl
for i in 0 1; do echo "== v$i"; docker exec $C tmux capture-pane -p -S -20 -t uavsim-rescue:ardupilot_iris_gimbal_$i; done > $RUN/consoles/50_panes_after_landing.txt
grep -n "Staggered recovery finished\|Recovery confirmed\|RECOVERY NOT CONFIRMED\|return-to-spawn finished\|Termination Reason" $RUN/mission_console.txt | tee -a $RUN/probes/50_landed_check.jsonl
```

Cleanup is allowed only when **all** of these hold:
1. `mission_exit.txt` reads `exit=0`;
2. the console shows `Recovery confirmed` (`recovery_status: CONFIRMED_LANDED_DISARMED`);
3. both probe lines show `"landed_and_disarmed": true`, `"armed": false` and `rel_alt_m` < 0.5. If `EXTENDED_SYS_STATE` was not received, note that.

Any other result means **no cleanup**:

| Result | Action |
|---|---|
| `exit=3` | §11 E |
| Another non-zero exit (a crash) | Probe both vehicles. Any vehicle airborne: §11 D |
| No exit file but the mission is silent | §10 step 3 |

## 13. Shutdown and cleanup (only after §12 passes, or if nothing was ever armed)

```bash
# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
grep -q "exit=0" $RUN/mission_exit.txt || echo "STOP: no clean exit; do NOT clean up (see §12)"
kill $(cat $RUN/probes/keeper.pid) $(cat $RUN/probes/probes.pids) 2>/dev/null
docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -60 -t uavsim-rescue:$w; done' > $RUN/consoles/21_consoles_tail.txt 2>&1
timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/07_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/07_down.txt
docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' | tee -a $RUN/07_down.txt     # expect 0
echo "cleanup done at T0+$(el)s" | tee $RUN/13_cleanup_done.txt
```

- If nothing was ever armed (for example, `up` failed, or preflight or the deadline stopped the mission before takeoff), cleanup is allowed once the probes in §7 or §12 show both vehicles disarmed.
- If processes remain after `down`, and both vehicles are confirmed landed and disarmed: `docker exec $C bash -c 'pkill -TERM -f "[g]z sim|[a]rducopter|[m]avproxy"'`, inside the benchmark container only, with bracketed patterns.
- Leave the container idle. Deallocating the worker needs the user's approval.

## 14. Evidence copy-back (no `--delete`)

```bash
# [MAIN VM]
RUN_ID=$(cat $P/phase_reports/phase_2F/evidence/live/CURRENT_RUN_ID); LOCAL_EV=$P/phase_reports/phase_2F/evidence/live/$RUN_ID
rsync -a --exclude '*.tlog*' pushpak-spot:gpu_worker/bench/2f1c/runs/$RUN_ID/ $LOCAL_EV/worker/
ssh pushpak-spot 'cd ~/gpu_worker/uavx-project && sha256sum src/uavx/swarm_orchestrator.py src/uavx/flight/fleet_safety.py \
  src/uavx/perception/camera_router.py src/uavx/flight/uavsim_binding.py src/uavx/flight/ardupilot_interface.py \
  scripts/run_swarm_mission.py config/uavsim_2uav_short_hop.yaml' | diff $LOCAL_EV/00_main_sha.txt - && echo "worker source unchanged"
```

Copy the tlogs separately. The evidence set is:

| Item | Files |
|---|---|
| Records | `00_*`, `01_up.txt`, `07_down.txt`, `manifest.json`, `T0`, `T0_deadline.txt`, `12min_check.txt`, `13_cleanup_done.txt` |
| Mission | `mission_console.txt`, `mission_exit.txt`, `mission.pid`, `operator_log.txt`, the summary JSON and the run dir |
| Probes | affinity, identity, clock, resource and landed probes |
| Consoles | console captures |
| tlogs | tlogs, plus the `mavlogdump` extracts |

## 15. Pass criteria for 2F-1c

Both vehicles must:
- connect with their own sysids (1 and 2);
- pass preflight;
- climb to separate layers (20 m and 25 m);
- fly the hop, independently commanded;
- return one at a time;
- land at their own pads.

In addition:
- the run ends with **exit code 0**, `SHORT_HOP_COMPLETE` and `recovery_status: CONFIRMED_LANDED_DISARMED`, and the §12 probe check passes;
- §6 affinity verification passed;
- zero foreign commands and zero identity faults;
- the clock report was produced, with RTF matched within 1%;
- the altitude-hold error was recorded, or reported as UNKNOWN;
- `safety_timeline` is complete: if any deadline, signal or safety event occurred, it has its phase and epoch, with recovery start and completion epochs.

Recorded separately:

| Record | Values |
|---|---|
| Time budget | `WITHIN_15_MIN` or `BUDGET_EXCEEDED_FOR_SAFE_RECOVERY` |
| Deadline | `NOT_REACHED`, or `ACTIVATED_IN_<phase>` |
| Any safety event, SIGINT or manual action | Listed with its outcome |

Results that count as a fail (reported with evidence, not as a safety-system validation):
- exit code 3;
- `RECOVERY_UNCONFIRMED`;
- any manual landing.

**A successful 2F-1c run would show that the nominal path works live once.** It would not validate the failsafe paths: deadline, SIGINT, battery, link loss, geofence and recovery timeout remain mocked-only unless they actually occur and are recorded.

## 16. BLOCKED and UNVERIFIED conditions

| Item | Status |
|---|---|
| Every 2F-1c0 safety behaviour (deadline, hop safety loop, SIGINT recovery, recovery confirmation, exit code 3) | VERIFIED (code/mock) only; **UNVERIFIED live** |
| Deadline or SIGINT during the climb | Delayed until the climb command returns (≤ 240 s). Mid-climb cancellation: **BLOCKED** (no safe verified way) |
| Safety supervisor during the climb | **Not monitored.** Only the climb timeout and per-vehicle land-and-isolate apply |
| Low battery while waiting in the landing queue | No reordering (fixed order). Manual LAND only at 10% or less with L1–L4; otherwise **BLOCKED** (§11 G) |
| Link-lost vehicle at recovery | Expected `TELEMETRY_LOST` and exit code 3. Manual LAND **BLOCKED** without a two-source position (§11 F) |
| Mission process dead or unresponsive while airborne | Manual LAND with L1–L4 only. Mission restart **BLOCKED** (§11 D) |
| Airborne vehicle with L1–L4 not met | **BLOCKED.** No manual repositioning procedure |
| Process killed with SIGKILL, process crash, worker eviction | No companion recovery is possible. The companion-loss failsafe stays OFF. **BLOCKED** |
| Multi-UAV search-loop stop check | Not used by this test (short hop only). Code review only |
| `extra_out_probe.py`, the ENU conversion, tmux `send-keys`, tlog location | UNVERIFIED. §7 validates the probe against the pads before takeoff |
| Two camera streams; camera → detection → GCS | Not part of 2F-1c (cameras off); planned for 2F-1d |
| 5 m spacing budget | To be measured here (altitude-hold error) |
