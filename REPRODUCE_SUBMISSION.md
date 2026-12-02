# Reproduce — PUSHPAK stage2-submission (source 8b8f480)

All commands on the build host; no credentials are needed or included.

## Source
```sh
git checkout stage2-submission           # = 8b8f480 + docs/assets commit (tag; later work on dev/post-submission)
sha256sum -c SHA256SUMS                  # for the source tar.gz in the submission package
```

## Offline tests
```sh
python3 -m pytest -q src/uavx/tests/test_l_chain_executor.py
```

## Lightweight synthetic sim (Class B, about a minute; NOT Webots acceptance)
```sh
# from the lightsim tool worktree (dev/lightsim)
python3 -m tools.lightweight_sim run --num-uavs 14 --speedup 20 --max-sim-s 6000 \
  --src <path to this checkout> --out <out dir>
```
Reference result run24_9fcb36f_full: CHAIN_RELAUNCH_FAILED at 5416.6 sim-s, 2.37 % coverage,
15 rotations, min separation 42.05 m, 14/14 on own pads, 0 battery RTH.

## Webots + ArduPilot SITL (Class C)
1. Bring up the UAVSim Webots world `rescue` (1 km² forest) and 14 ArduPilot SITL instances
   (`sim_vehicle.py -v ArduCopter -f gazebo-iris --model webots-python -I <i> --sysid <i+1>`),
   MAVLink at tcp:127.0.0.1:(5760 + 10*i).
2. `python3 scripts/run_swarm_mission.py --config config/l_chain_14uav.yaml`
3. Outputs: `logs/mission_metrics.json`, `logs/runs/<run>/flight_summary.json`, `fleet_telemetry/`.
Reference: RUN23 (e478ef5), see docs/submission/FINAL_METRICS.md.

## Docker
```sh
LCHAIN_WT=$PWD bash docker/build_lchain.sh $(git rev-parse HEAD)   # builds pushpak:lchain-final
```


## Lightsim results for the submitted revision (8b8f480; Class B OFFLINE SYNTHETIC)
```sh
python3 -m tools.lightweight_sim run --num-uavs 14 --speedup 20 --max-sim-s 6000 --src <this checkout> --out <out>            # fix3_8b8f480
python3 -m tools.lightweight_sim run --num-uavs 14 --speedup 20 --max-sim-s 6000 --src <this checkout> --out <out> --instant-recharge   # fix3ir
```
Recorded: `evidence/lightsim/fix3_8b8f480` (8.28 %, `CHAIN_RELAUNCH_FAILED` 3369.8 s, SEPARATION event 12.20 m) and `evidence/lightsim/fix3ir_8b8f480_instant` (8.24 %, `CHAIN_RELAUNCH_FAILED` 3350.4 s, SEPARATION event 12.02 m). The `tools/lightweight_sim` tool lives on the build host branch `dev/lightsim`/`uavx-wt-lightsim-instant` and is not part of this tree.
Model weights: `models/m001/best.pt`, verify with `sha256sum -c models/m001/SHA256SUMS`.
