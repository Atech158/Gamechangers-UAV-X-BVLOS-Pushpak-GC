#!/bin/bash
# Single-UAV benchmark with monitors and a 15-min wall watchdog, around the unchanged bench_1uav.sh
# (same scenario, seed 1308, official parm, mission F1, MAVLink-clock timing).
# usage: bench_single_opt.sh <out dir> <baseline|affinity>
OUT=$1; MODE=$2; B=$HOME/gpu_worker/bench; FS=$B/fleet_scripts; C=meity_uav_challenge
mkdir -p "$OUT"; cd "$OUT" || exit 1
T0=$(date +%s); echo "mode=$MODE start=$(date -u +%FT%TZ)" > 10_wrapper.txt
export UAVX_ROOT=$HOME/gpu_worker/uavx-project PY=$HOME/uavx-env/bin/python ASSETS=$B/assets
PIN=""; [ "$MODE" = affinity ] && PIN="taskset -c 0,1"
$PIN bash $B/scripts/bench_1uav.sh "$OUT" 200 1 > 10_bench_driver.log 2>&1 &
BENCH=$!
until grep -q "up rc" 01_up.txt 2>/dev/null || ! kill -0 $BENCH 2>/dev/null; do sleep 2; done
GZ=$(pgrep -f '^gz sim' | head -1); AP=$(pgrep -x arducopter | tr '\n' ',' | sed 's/,$//')
echo "gz_pid=$GZ arducopter=$AP" >> 10_wrapper.txt
KEEP=""; if [ "$MODE" = affinity ]; then bash $FS/affinity_keeper.sh 11_affinity.log 2 3-7 5 & KEEP=$!; fi
mpstat -P ALL 5 > 12_mpstat.txt 2>&1 & MP=$!
pidstat -t -u -p $GZ,$AP 5 > 13_pidstat_threads.txt 2>&1 & PS=$!
sleep 40; sudo perf stat -e task-clock,context-switches,cpu-migrations -p $GZ -- sleep 20 > 14_perf_idle.txt 2>&1
# In flight: thread snapshot, camera rate, perf. (Fixes the G1/D1 gap where the "airborne" sample came after landing.)
until grep -q "Motors successfully ARMED" mission_console.txt 2>/dev/null || ! kill -0 $BENCH 2>/dev/null; do sleep 1; done
sleep 25
top -H -b -n 2 -d 10 -w 140 -p $GZ | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -16 > 15_top_threads_airborne.txt
top -b -n 2 -d 5 -w 140 | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -20 > 15_top_airborne.txt
nvidia-smi > 15_nvidia_smi_airborne.txt 2>&1; free -m > 15_free_airborne.txt
docker exec $C bash -lc "source /opt/ros/humble/setup.bash; timeout 15 ros2 topic hz /ardupilot_iris_gimbal_0/gimbal_cam/image_raw 2>&1 | tail -4" > 16_camera_hz_airborne.txt 2>&1
sudo perf stat -e task-clock,context-switches,cpu-migrations -p $GZ -- sleep 15 > 14_perf_airborne.txt 2>&1
# Watchdog: wall budget 15 min including cleanup; measurement must end by 13 min.
while kill -0 $BENCH 2>/dev/null; do
  el=$(( $(date +%s) - T0 ))
  [ $el -ge 720 ] && [ ! -f 17_checkpoint_12min.txt ] && { echo "12-min check at $el s: $(tail -1 mission_console.txt | cut -c1-120)" > 17_checkpoint_12min.txt; }
  if [ $el -ge 780 ]; then
    echo "TIMEOUT at $el s: stopping mission and simulator" | tee -a 10_wrapper.txt
    pkill -INT -f "[r]un_swarm_mission.py.*$OUT" ; sleep 10
    docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down /tmp/uavx_phase2e/official_1uav.yaml" > 18_timeout_down.txt 2>&1
    kill $BENCH 2>/dev/null; echo RESULT=TIMEOUT >> 10_wrapper.txt; break
  fi
  sleep 5
done
wait $BENCH 2>/dev/null
kill $MP $PS $KEEP 2>/dev/null
echo "end=$(date -u +%FT%TZ) elapsed_s=$(( $(date +%s) - T0 ))" >> 10_wrapper.txt
