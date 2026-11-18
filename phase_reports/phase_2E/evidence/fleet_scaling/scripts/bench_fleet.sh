#!/bin/bash
# Fleet benchmark for N UAVs on pushpak-spot, hard wall budget 15 min INCLUDING launch and cleanup.
# usage: bench_fleet.sh <out dir> <N> <baseline|affinity>
# Official world, official parm (sha 82fca059...), official physics/camera; only fleet.count changes; seed 1308.
# Timeline (wall, from T0): controller deadline T0+12:30 -> lands everyone; 12:00 evidence check;
# 13:00 watchdog stops anything left; `uavsim down` must finish by ~14:30; 15:00 force-kill of THIS benchmark's
# container processes only (the dedicated benchmark container), then RESULT recorded.
OUT=$1; N=$2; MODE=${3:-baseline}; B=$HOME/gpu_worker/bench; FS=$B/fleet_scripts; C=meity_uav_challenge
PY=$HOME/uavx-env/bin/python; SC=/tmp/uavx_phase2e/official_${N}uav.yaml
mkdir -p "$OUT"; cd "$OUT" || exit 1
T0=$(date +%s); el() { echo $(( $(date +%s) - T0 )); }
echo "N=$N mode=$MODE start=$(date -u +%FT%TZ) t0=$T0" > 10_wrapper.txt
inc() { docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; $1"; }
sed "s/^  count: 1$/  count: $N/" $B/assets/official_1uav.yaml > official_${N}uav.yaml
grep -n "count:" official_${N}uav.yaml >> 10_wrapper.txt
docker exec $C mkdir -p /tmp/uavx_phase2e
docker cp official_${N}uav.yaml $C:$SC; docker cp $B/assets/gazebo-iris-gimbal.official.parm $C:/tmp/uavx_phase2e/
docker exec $C sha256sum /tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm > 00_parm_sha.txt
nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used,memory.total --format=csv -l 2 > gpu_util.csv 2>&1 & GPUMON=$!
mpstat -P ALL 5 > 12_mpstat.txt 2>&1 & MP=$!
( while true; do echo "$(date +%s) $(free -m | awk '/Mem:/{print "used_mib="$3" avail_mib="$7}')"; sleep 5; done ) > 12_mem.txt & MEM=$!
PIN=""; [ "$MODE" = affinity ] && PIN="taskset -c 0,1"
timeout 420 $PIN bash -c "docker exec $C bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim up $SC --team pushpak_fleet_bench --seed 1308 2>&1'" > 01_up.txt; echo "up rc=$? at $(el)s" | tee -a 01_up.txt 10_wrapper.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json manifest.json 2>/dev/null
GZ=$(pgrep -f '^gz sim' | head -1); AP=$(pgrep -x arducopter | tr '\n' ',' | sed 's/,$//')
echo "gz_pid=$GZ arducopter_pids=$AP count=$(pgrep -xc arducopter)" >> 10_wrapper.txt
KEEP=""; if [ "$MODE" = affinity ]; then bash $FS/affinity_keeper.sh 11_affinity.log 2 3-7 5 & KEEP=$!; fi
[ -n "$GZ" ] && { pidstat -t -u -p $GZ 5 > 13_pidstat_gz_threads.txt 2>&1 & PSG=$!; }
[ -n "$AP" ] && { pidstat -u -p $AP 5 > 13_pidstat_arducopter.txt 2>&1 & PSA=$!; }
( while true; do echo "$(date +%s.%N | cut -c1-14) $(docker exec $C bash -lc 'gz topic -e -t /world/rescue/stats -n 1 2>/dev/null' | tr '\n' ' ' | grep -o 'real_time_factor: [0-9.e-]*' | head -1)"; sleep 15; done ) > gz_stats_rtf.txt 2>&1 & GZS=$!
DEADLINE=$(( T0 + 750 ))
$PIN $PY -u $FS/fleet_hover.py "$OUT/ctrl" $N $DEADLINE 60 10 > 20_controller_console.txt 2>&1 & CTRL=$!
# In-flight snapshots once everyone (or some) is airborne
( until [ -f ctrl/ALL_AIRBORNE ] || [ -f ctrl/SOME_AIRBORNE ] || ! kill -0 $CTRL 2>/dev/null; do sleep 2; done
  kill -0 $CTRL 2>/dev/null || exit 0
  sleep 10
  top -H -b -n 2 -d 10 -w 140 -p $GZ | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -16 > 15_top_gz_threads_airborne.txt
  top -b -n 2 -d 5 -w 140 | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -30 > 15_top_airborne.txt
  nvidia-smi > 15_nvidia_smi_airborne.txt 2>&1; free -m > 15_free_airborne.txt
  for i in 0 $((N-1)); do docker exec $C bash -lc "source /opt/ros/humble/setup.bash; timeout 12 ros2 topic hz /ardupilot_iris_gimbal_$i/gimbal_cam/image_raw 2>&1 | tail -3" > 16_camera_hz_v$i.txt 2>&1; done
  sudo perf stat -e task-clock,context-switches,cpu-migrations -p $GZ -- sleep 10 > 14_perf_airborne.txt 2>&1 ) & SNAP=$!
# Watchdog
while kill -0 $CTRL 2>/dev/null; do
  e=$(el)
  [ $e -ge 720 ] && [ ! -f 17_check_12min.txt ] && { echo "12-min check at ${e}s: $(tail -2 ctrl/events.log 2>/dev/null)" > 17_check_12min.txt; }
  if [ $e -ge 780 ]; then echo "WATCHDOG at ${e}s: controller still running; SIGTERM" | tee -a 10_wrapper.txt; kill -TERM $CTRL; sleep 20; kill -9 $CTRL 2>/dev/null; break; fi
  sleep 3
done
wait $CTRL 2>/dev/null; echo "controller ended at $(el)s" >> 10_wrapper.txt
kill $SNAP 2>/dev/null
docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -40 -t uavsim-rescue:$w; done' > 21_consoles_tail.txt 2>&1
kill $KEEP $PSG $PSA $GZS 2>/dev/null
REM=$(( 870 - $(el) )); [ $REM -lt 30 ] && REM=30
timeout $REM bash -c "docker exec $C bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1'" > 07_down.txt; echo "down rc=$? at $(el)s" | tee -a 07_down.txt 10_wrapper.txt
if docker exec $C bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null'; then
  echo "leftover sim processes after down at $(el)s; TERM then KILL (benchmark container only)" >> 10_wrapper.txt
  docker exec $C bash -c 'pkill -TERM -f "[g]z sim|[a]rducopter|[m]avproxy|[r]os2|[p]arameter_bridge"; sleep 5; pkill -KILL -f "[g]z sim|[a]rducopter|[m]avproxy"' >> 10_wrapper.txt 2>&1
  docker exec $C tmux kill-server 2>/dev/null
fi
kill $GPUMON $MP $MEM 2>/dev/null
R=$(python3 -c "import json;print(json.load(open('ctrl/summary.json'))['result'])" 2>/dev/null || echo NO_SUMMARY)
[ $(el) -gt 900 ] && R="$R+OVER_15MIN"
echo "RESULT=$R end=$(date -u +%FT%TZ) elapsed_s=$(el)" | tee -a 10_wrapper.txt
