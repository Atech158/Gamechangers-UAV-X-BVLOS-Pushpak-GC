#!/bin/bash
# Live camera-to-GCS test, one vehicle, on the official simulator with a TEST-ONLY scenario: explicit open-ground sites
# (documented `targets.rois.positions`) and a fixed test seed. The stack is told neither. Scored from a separate file after the run.
EV=/home/azureuser/uavx-project/phase_reports/phase_2E/evidence; S=$EV/live/${1:-S3}; mkdir -p $S; cd $S
SC=/tmp/uavx_phase2e/test_visible_sites_1uav.yaml; V=ardupilot_iris_gimbal_0; PY=$HOME/uavx-env/bin/python
inc() { docker exec meity_uav_challenge bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; $1"; }
docker cp $EV/live/scenarios/test_visible_sites_1uav.yaml meity_uav_challenge:/tmp/uavx_phase2e/
date -u +%FT%TZ > start_time.txt
inc "./bin/uavsim up $SC --team pushpak_practice_phase2e --seed 1308 2>&1" > 01_up.txt; echo "up rc=$?" | tee -a 01_up.txt
inc "./bin/uavsim verify $SC --live 2>&1" > 02_verify_live.txt
docker cp meity_uav_challenge:/tmp/uavsim/rescue/manifest.json manifest.json
docker exec -d meity_uav_challenge bash -lc "source /opt/ros/humble/setup.bash; python3 /tmp/uavx_phase2e/uavsim_camera_bridge.py --topic /$V/gimbal_cam/image_raw --uav-id $V --port 15800 > /tmp/uavx_phase2e/bridge_e2e.log 2>&1"
$PY -u $EV/tools/clock_timeline.py 03_clock_timeline.csv 2400 udpin:127.0.0.1:14750 > /dev/null 2>&1 &
TL=$!
sleep 200  # about 30 simulated seconds at RTF 0.15: past autopilot boot, as in the earlier flights (those started at 35 s or later)
PYTHONDONTWRITEBYTECODE=1 $PY -u /home/azureuser/uavx-project/scripts/run_swarm_mission.py --config $EV/live/camera_to_gcs_mission.yaml \
  --sim-mode sitl --flight-backend ardupilot --uavsim-manifest $S/manifest.json --uavsim-vehicle $V --duration 300 --smoke-test \
  --log-dir $S/run > mission_console.txt 2>&1
echo "mission rc=$?" | tee 04_mission_rc.txt
kill $TL 2>/dev/null
$EV/tools/resource_sample.sh 05_resources.txt 15
docker exec meity_uav_challenge bash -lc 'tmux capture-pane -p -S -200 -t uavsim-rescue:roi_spawner' > 06_roi_spawner_console.txt 2>&1
# Bridges are ours and survive `uavsim down`. The bracket stops pgrep matching its own shell.
docker exec meity_uav_challenge bash -c 'for p in $(pgrep -f "[u]avsim_camera_bridge.py"); do kill $p; done'
inc "./bin/uavsim down $SC 2>&1" > 07_down.txt; echo "down rc=$?" | tee -a 07_down.txt
date -u +%FT%TZ > end_time.txt
