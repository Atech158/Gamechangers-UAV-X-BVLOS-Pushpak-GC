#!/bin/bash
# Disarmed ground-only RTF benchmark, one repetition, N UAVs, on pushpak-spot.
# usage: bench_ground.sh <out dir> <N>
# Derived from Phase 2E bench_fleet.sh. Differences: PASSIVE controller (ground_rtf.py sends no MAVLink,
# so nothing can arm, take off, change mode or land); no affinity pinning (6 vCPU host); camera rate
# checked in SIMULATED time; renderer checked from the gz process maps; NO SIGKILL anywhere: leftover
# simulator processes after `uavsim down` get one SIGTERM, and if any remain the run exits 5 so the
# series stops.
# Hard wall budget 15 min including launch and cleanup. Caller must hold SIM_LOCK and have started the
# container (04_start_gpu_container.sh).
OUT=$1; N=$2; P=$HOME/gpu_worker/bench/post_resize; A=$HOME/gpu_worker/bench/assets; C=meity_uav_challenge
PY=$HOME/uavx-env/bin/python; SC=/tmp/uavx_phase2e/official_${N}uav.yaml
mkdir -p "$OUT"; cd "$OUT" || exit 1
T0=$(date +%s); el() { echo $(( $(date +%s) - T0 )); }
echo "N=$N start=$(date -u +%FT%TZ) t0=$T0 mono0=$(cut -d' ' -f1 /proc/uptime)" > 10_wrapper.txt
if docker exec $C bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null'; then
  echo "PRECHECK FAIL: simulator processes already running" | tee -a 10_wrapper.txt; exit 4; fi
sed "s/^  count: 1$/  count: $N/" $A/official_1uav.yaml > official_${N}uav.yaml
grep -n "count:" official_${N}uav.yaml >> 10_wrapper.txt
docker exec $C mkdir -p /tmp/uavx_phase2e
docker cp official_${N}uav.yaml $C:$SC; docker cp $A/gazebo-iris-gimbal.official.parm $C:/tmp/uavx_phase2e/
docker exec $C sha256sum /tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm > 00_parm_sha.txt
grep -q '^82fca0591f45c5b5' 00_parm_sha.txt || { echo "PRECHECK FAIL: parm sha" | tee -a 10_wrapper.txt; exit 4; }
nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used,memory.total,clocks.gr,power.draw --format=csv -l 2 > gpu_util.csv 2>&1 & GPUMON=$!
mpstat -P ALL 5 > 12_mpstat.txt 2>&1 & MP=$!
( while true; do echo "$(date +%s) $(free -m | awk '/Mem:/{print "used_mib="$3" avail_mib="$7}') mhz=$(awk -F: '/cpu MHz/{printf "%d,", $2}' /proc/cpuinfo)"; sleep 5; done ) > 12_mem_mhz.txt & MEM=$!
timeout 420 bash -c "docker exec $C bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim up $SC --team pushpak_ground_bench --seed 1308 2>&1'" > 01_up.txt; UPRC=$?
echo "up rc=$UPRC at $(el)s" | tee -a 01_up.txt 10_wrapper.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json manifest.json 2>/dev/null
GZ=$(pgrep -f '^gz sim' | head -1); AP=$(pgrep -x arducopter | tr '\n' ',' | sed 's/,$//')
NAP=$(pgrep -xc arducopter)
echo "gz_pid=$GZ gz_all=$(pgrep -f '[g]z sim' | tr '\n' ',') arducopter_pids=$AP count=$NAP" >> 10_wrapper.txt
[ "$NAP" = "$N" ] && echo "FLEET_COUNT_OK $NAP" >> 10_wrapper.txt || echo "FLEET_COUNT_MISMATCH expected=$N got=$NAP" >> 10_wrapper.txt
# Renderer evidence: which GL/EGL libraries every gz process mapped, and NVIDIA device fds
for p in $(pgrep -f '[g]z sim'); do
  echo "== pid $p $(tr '\0' ' ' < /proc/$p/cmdline | cut -c1-120)"
  sudo -n grep -oE '[^ /]*(EGL|GLX|GLdispatch|nvidia|swrast|llvmpipe|mesa)[^ ]*\.so[.0-9]*' /proc/$p/maps 2>/dev/null | sort -u | tr '\n' ' '; echo
  sudo -n ls -l /proc/$p/fd 2>/dev/null | grep -oE '/dev/(nvidia[^ ]*|dri/[^ ]*)' | sort -u | tr '\n' ' '; echo
done > 18_renderer.txt 2>&1
docker exec $C bash -lc 'cat ~/.gz/rendering/ogre2.log 2>/dev/null | grep -iE "GL_RENDERER|GL_VENDOR|GL_VERSION|renderer|vendor" | head -8' >> 18_renderer.txt 2>&1
[ -n "$GZ" ] && { pidstat -t -u -p $GZ 5 > 13_pidstat_gz_threads.txt 2>&1 & PSG=$!; }
[ -n "$AP" ] && { pidstat -u -p $AP 5 > 13_pidstat_arducopter.txt 2>&1 & PSA=$!; }
( while true; do echo "$(cut -d' ' -f1 /proc/uptime) $(date +%s.%N | cut -c1-14) $(docker exec $C bash -lc 'gz topic -e -t /world/rescue/stats -n 1 2>/dev/null' | tr '\n' ' ' | grep -oE 'sim_time \{ sec: [0-9]+( nsec: [0-9]+)? \}|real_time_factor: [0-9.e-]*' | tr '\n' ' ')"; sleep 10; done ) > gz_stats.txt 2>&1 & GZS=$!
DEADLINE=$(( T0 + 780 ))
$PY -u $P/ground_rtf.py "$OUT/ctrl" $N $DEADLINE 120 420 > 20_controller_console.txt 2>&1 & CTRL=$!
# One steady-state snapshot ~30 s into the steady window
( until grep -q "baseline window done" ctrl/events.log 2>/dev/null || ! kill -0 $CTRL 2>/dev/null; do sleep 2; done
  kill -0 $CTRL 2>/dev/null || exit 0
  sleep 30
  top -H -b -n 2 -d 10 -w 160 -p $GZ | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -20 > 15_top_gz_threads.txt
  top -b -n 2 -d 5 -w 160 | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -30 > 15_top.txt
  nvidia-smi > 15_nvidia_smi.txt 2>&1; free -m > 15_free.txt
  sudo -n perf stat -e task-clock,cycles,instructions,context-switches,cpu-migrations -p $GZ -- sleep 10 > 14_perf.txt 2>&1 ) & SNAP=$!
while kill -0 $CTRL 2>/dev/null; do
  if [ $(el) -ge 800 ]; then echo "WATCHDOG at $(el)s: controller still running; SIGTERM" | tee -a 10_wrapper.txt; kill -TERM $CTRL; sleep 20; break; fi
  sleep 3
done
wait $CTRL 2>/dev/null; CRC=$?; echo "controller ended rc=$CRC at $(el)s" >> 10_wrapper.txt
wait $SNAP 2>/dev/null
# Camera rate in simulated time (after the RTF windows, so the subscriber does not load them)
if [ $(el) -lt 820 ] && [ "$UPRC" = 0 ]; then
  docker cp $P/cam_stamps.py $C:/tmp/uavx_phase2e/cam_stamps.py
  timeout 90 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; python3 /tmp/uavx_phase2e/cam_stamps.py $N 40 /tmp/uavx_phase2e/cam.json" > 16_camera_console.txt 2>&1
  echo "camera rc=$? at $(el)s" >> 10_wrapper.txt
  docker cp $C:/tmp/uavx_phase2e/cam.json 16_camera.json 2>/dev/null
fi
docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -200 -t uavsim-rescue:$w; done' > 21_consoles_tail.txt 2>&1
grep -iE "warn|error|fail|\[Err\]|\[Wrn\]" 21_consoles_tail.txt | sort | uniq -c | sort -rn | head -40 > 22_warnings_summary.txt
kill $PSG $PSA $GZS 2>/dev/null
REM=$(( 870 - $(el) )); [ $REM -lt 30 ] && REM=30
timeout $REM bash -c "docker exec $C bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1'" > 07_down.txt; echo "down rc=$? at $(el)s" | tee -a 07_down.txt 10_wrapper.txt
LEFT=0
if docker exec $C bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null'; then
  echo "leftover sim processes after down at $(el)s; one SIGTERM (no SIGKILL)" >> 10_wrapper.txt
  docker exec $C bash -c 'pgrep -af "[g]z sim|[a]rducopter|[m]avproxy"' >> 10_wrapper.txt 2>&1
  docker exec $C bash -c 'pkill -TERM -f "[g]z sim|[a]rducopter|[m]avproxy|[p]arameter_bridge"' >> 10_wrapper.txt 2>&1; sleep 15
  docker exec $C bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null' && { LEFT=1; echo "LEFTOVER_AFTER_TERM" >> 10_wrapper.txt; }
fi
kill $GPUMON $MP $MEM 2>/dev/null
R=$(python3 -c "import json;print(json.load(open('ctrl/summary.json'))['result'])" 2>/dev/null || echo NO_SUMMARY)
[ $(el) -gt 900 ] && R="$R+OVER_15MIN"
echo "RESULT=$R end=$(date -u +%FT%TZ) elapsed_s=$(el)" | tee -a 10_wrapper.txt
[ $LEFT = 1 ] && exit 5
exit 0
