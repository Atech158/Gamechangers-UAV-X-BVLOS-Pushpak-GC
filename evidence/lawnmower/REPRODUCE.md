# PUSHPAK lawnmower-final — reproduction guide

Paths are on the build host `techfest-main` (Main). No credentials are needed or included.

## Revisions
| Item | Value |
|---|---|
| Flown base (Webots evidence) | `db50b8965964f2d4b8029561d13861afda9f58a7` (dev/p1.10-1km repair16). Run P1.10-10UAV-STAGEB-16B was judged PASS. |
| Release revision (in image) | `fe0d75d8809479be664c7d21926bf9816cab6f2d`, branch `release/lawnmower-final` (local only, not pushed) = db50b89 + one commit that adds `config/lawnmower_final_10uav.yaml` (detector enabled), `src/uavx/tests/test_lawnmower_final_config.py`, `LAWNMOWER_FINAL_NOTES.md`. There are no strategy, safety or source-code changes. |
| Flown config | `config/p1_10_ten_uav_1km.yaml` sha256 `6675d91d4cb8745de998b20fd93eb81ab0306835dde7c8c31091ea14282640c4` |
| Release config | `config/lawnmower_final_10uav.yaml` sha256 `20ede7ce052bb2d2d38ce32f540cb5f024f2671eb51be0ad19e4098241f03a1e` (flown config + `perception.object_detection_enabled: true` + M001 model keys) |
| Model | M001 five-class YOLO (`survivor, wreckage, tent, supply_crate, signal_fire`), `best.pt` sha256 `c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586` |
| Engine pins (STAGEB-16B) | arducopter sha256 `202c2a8d…`, webots-bin sha256 `3f75a857…` (see evidence `flight_pins.json`) |

## Source
```sh
# archives in ~/grokbot_runs/submission/lawnmower/ (checksums in SHA256SUMS)
tar -xzf source_lawnmower-final_fe0d75d.tar.gz      # release revision
tar -xzf source_stageb16b_db50b89.tar.gz            # exact flown revision
# or from git
git -C ~/uavx-project worktree add ~/uavx-wt-lawnmower-final release/lawnmower-final
```

## Tests and config validation
```sh
cd ~/uavx-wt-lawnmower-final
python3 -m pytest -q src/uavx/tests/test_lawnmower_final_config.py            # 2 passed
python3 -m pytest -q src/uavx/tests/test_p1_10_*.py src/uavx/tests/test_phase1_5_detector.py \
  src/uavx/tests/test_p1_5_search_perception.py src/uavx/tests/test_phase2e_camera_pipeline.py
# Codex sandbox run: 195 passed / 1 skipped / 3 failed (the sandbox blocked sockets). The 3 socket tests pass outside the sandbox (5 passed, 21:35 IST).
```

## Docker image
```sh
cd ~/grokbot_runs/submission/lawnmower
bash docker/build_lawnmower.sh fe0d75d lawnmower_final_10uav.yaml   # FROM cached pushpak/uavx-runtime:wip; rebuilds the app layer only
docker image inspect pushpak:lawnmower-final --format '{{.Id}} {{json .Config.Labels}}'
docker run --rm --network none --entrypoint cat pushpak:lawnmower-final /opt/pushpak/REVISION
docker run --rm --network none pushpak:lawnmower-final --check    # imports + arducopter + webots -> CHECK_OK
```
- Image `pushpak:lawnmower-final` (= `pushpak:lawnmower-final-fe0d75d`), ID `sha256:b07ce1004a4919e6ab5f5e1da34e9151394e0ba4b2465ad4699e74ce351af7fb`, 23.16 GB virtual. It shares its base layers with `pushpak/uavx-runtime:wip`.
- Label `org.opencontainers.image.revision=fe0d75d8809479be664c7d21926bf9816cab6f2d`. `/opt/pushpak/REVISION` holds the revision, branch and config sha. `/opt/pushpak/pip-freeze.txt` is copied to `image_pip_freeze.txt`.
- The entrypoint and launch helpers (`entrypoint.sh`, `launch.py`, `parameters.py`, …) are unchanged from `dev/docker-submission` 0fbc523. `parameters.py` default config is pointed at `config/lawnmower_final_10uav.yaml`.
- Rollback image: `pushpak:lawnmower-final-db50b89` (ID `6d44eae46b54…`) has the exact flown revision and the flown config.

### Run (competition entrypoint, inside the official environment)
```sh
docker run --rm -v $PWD/test:/workspace/test -v $PWD/out:/output pushpak:lawnmower-final --mission   # 10 UAVs, official params
docker run --rm ... pushpak:lawnmower-final --smoke                                                  # 1 UAV
```
**Caution:** in container mode `parameters.py` applies the official overrides: search extent becomes the forest [-500,500]², comm range 100 m and endurance 1200 s. db50b89 was flown only on the Stage B strip extent [-560,-340]×[-30,30]. The full-forest behaviour of this revision has **not** been validated in Webots.

### Run (host Webots + SITL, as flown for STAGEB-16B on Pushpak-Spot)
```sh
# on Spot, with the mission checkout at the revision and env_p110.sh pinned to it
MODE=flight N_SPAWN=10 FLIGHT_ID=<id> WAITN=600 bash ~/grokbot_runs/pipeline/flight_nf_p110_stageb.sh
# inner mission command (flight_nf_p110_stageb.sh:197):
python3 scripts/run_swarm_mission.py --config config/lawnmower_final_10uav.yaml --sim-mode sitl --flight-backend ardupilot \
  --uavsim-manifest <manifest.json> --flight-pins <run>/flight_pins.json --log-dir <run>/mission \
  [--m001-weights /home/azureuser/uavx-artifacts/models/m001/best.pt --m001-python <yolo venv python>]
```
Note: `flight_nf_p110_stageb.sh` hard-requires `CFG=config/p1_10_ten_uav_1km.yaml`. Flying the release config needs `STAGEB_CFG` and that guard adjusted (not done here).

## Metrics and replay from recorded logs
```sh
python3 run_metrics.py evidence/P1.10-10UAV-STAGEB-16B/mission evidence/P1.10-10UAV-STAGEB-16B/mission_console.txt
python3 make_replay.py evidence/P1.10-10UAV-STAGEB-16B/mission replay/STAGEB-16B "title" -560,-340,-30,30   # -> .html + .mp4 (ffmpeg)
```
