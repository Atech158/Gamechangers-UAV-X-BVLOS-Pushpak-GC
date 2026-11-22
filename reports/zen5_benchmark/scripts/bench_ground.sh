#!/bin/bash
# Disarmed ground-only RTF benchmark, one repetition, N UAVs, on uavx-zen5 (CPU-only, software rendering).
# usage: bench_ground.sh <series id> <run name> <N>
# Same method as the post-resize A10 benchmark (bench_ground.sh, PR_20261122) and Phase 2E idle RTF:
# PASSIVE controller (ground_rtf.py sends no MAVLink; nothing can arm, take off, change mode or land),
# 60 s baseline window from all-heartbeats, then a steady window to 120 sim-s capped at 420 s wall.
# Changes for this host: no GPU monitor; controller and camera probe run INSIDE the official container
# (host has no buildable pymavlink); output via /bench_runs; extra vmstat/OOM/bridge logging;
# NO SIGKILL anywhere: leftovers after `uavsim down` get one SIGTERM, then exit 5 stops the series.
SID=$1; R=$2; N=$3; Z=$HOME/gpu_worker/bench/zen5; A=$HOME/gpu_worker/bench/assets; C=meity_uav_challenge
OUT=$Z/runs/$SID/$R; CO=/bench_runs/$SID/$R; SC=/tmp/uavx_phase2e/official_${N}uav.yaml
mkdir -p "$OUT"; chmod a+rwx "$OUT"; cd "$OUT" || exit 1
T0=$(date +%s); el() { echo $(( $(date +%s) - T0 )); }
echo "N=$N start=$(date -u +%FT%TZ) t0=$T0 mono0=$(cut -d' ' -f1 /proc/uptime)" > 10_wrapper.txt
if docker exec $C bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null'; then
  echo "PRECHECK FAIL: simulator processes already running" | tee -a 10_wrapper.txt; exit 4; fi
sed "s/^  count: 1$/  count: $N/" $A/official_1uav.yaml > official_${N}uav.yaml
grep -n "count:" official_${N}uav.yaml >> 10_wrapper.txt
docker exec $C mkdir -p /tmp/uavx_phase2e
docker cp official_${N}uav.yaml $C:$SC; docker cp $A/gazebo-iris-gimbal.official.parm $C:/tmp/uavx_phase2e/
docker exec $C sha256sum /tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm $SC > 00_config_sha.txt
grep -q '^82fca0591f45c5b5' 00_config_sha.txt || { echo "PRECHECK FAIL: parm sha" | tee -a 10_wrapper.txt; exit 4; }
sudo -n dmesg | grep -ciE "out of memory|oom-kill" > 09_oom_before.txt 2>&1
mpstat -P ALL 5 > 12_mpstat.txt 2>&1 & MP=$!
vmstat -n 5 > 12_vmstat.txt 2>&1 & VM=$!
( while true; do echo "$(date +%s) $(free -m | awk '/Mem:/{print "used_mib="$3" avail_mib="$7}') mhz=$(awk -F: '/cpu MHz/{printf "%d,", $2}' /proc/cpuinfo)"; sleep 5; done ) > 12_mem_mhz.txt & MEM=$!
timeout 600 bash -c "docker exec $C bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim up $SC --team pushpak_ground_bench --seed 1308 2>&1'" > 01_up.txt; UPRC=$?
echo "up rc=$UPRC at $(el)s" | tee -a 01_up.txt 10_wrapper.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json manifest.json 2>/dev/null
GZ=$(pgrep -f '^gz sim' | head -1); AP=$(pgrep -x arducopter | tr '\n' ',' | sed 's/,$//')
NAP=$(pgrep -xc arducopter); OTH=$(pgrep -f '[p]arameter_bridge|[m]avproxy|[r]os_gz' | tr '\n' ',' | sed 's/,$//')
echo "gz_pid=$GZ gz_all=$(pgrep -f '[g]z sim' | tr '\n' ',') arducopter_pids=$AP count=$NAP bridge_mavproxy_pids=$OTH" >> 10_wrapper.txt
[ "$NAP" = "$N" ] && echo "FLEET_COUNT_OK $NAP" >> 10_wrapper.txt || echo "FLEET_COUNT_MISMATCH expected=$N got=$NAP" >> 10_wrapper.txt
for p in $(pgrep -f '[g]z sim'); do
  echo "== pid $p $(tr '\0' ' ' < /proc/$p/cmdline | cut -c1-120)"
  sudo -n grep -oE '[^ /]*(EGL|GLX|GLdispatch|nvidia|swrast|llvmpipe|gallium|mesa|LLVM)[^ ]*\.so[.0-9]*' /proc/$p/maps 2>/dev/null | sort -u | tr '\n' ' '; echo
  sudo -n ls -l /proc/$p/fd 2>/dev/null | grep -oE '/dev/(nvidia[^ ]*|dri/[^ ]*)' | sort -u | tr '\n' ' '; echo
done > 18_renderer.txt 2>&1
docker exec $C bash -lc 'env | grep -E "^(LIBGL|GALLIUM|MESA|__EGL|__GLX)" ; cat ~/.gz/rendering/ogre2.log 2>/dev/null | grep -iE "GL_RENDERER|GL_VENDOR|GL_VERSION|GPU Vendor" | tail -4' >> 18_renderer.txt 2>&1
[ -n "$GZ" ] && { pidstat -t -u -p $GZ 5 > 13_pidstat_gz_threads.txt 2>&1 & PSG=$!; }
[ -n "$AP" ] && { pidstat -u -p $AP 5 > 13_pidstat_arducopter.txt 2>&1 & PSA=$!; }
[ -n "$OTH" ] && { pidstat -u -p $OTH 5 > 13_pidstat_bridge_mavproxy.txt 2>&1 & PSO=$!; }
( while true; do echo "$(cut -d' ' -f1 /proc/uptime) $(date +%s.%N | cut -c1-14) $(docker exec $C bash -lc 'gz topic -e -t /world/rescue/stats -n 1 2>/dev/null' | tr '\n' ' ' | grep -oE 'real_time_factor: [0-9.e-]*' | head -1)"; sleep 10; done ) > gz_stats.txt 2>&1 & GZS=$!
DEADLINE=$(( T0 + 1080 ))
docker cp $Z/ground_rtf.py $C:/tmp/uavx_phase2e/ground_rtf.py
docker exec -e GROUND_RTF_INIT_TIMEOUT_S=${INIT_TIMEOUT:-240} $C python3 -u /tmp/uavx_phase2e/ground_rtf.py $CO/ctrl $N $DEADLINE 120 420 > 20_controller_console.txt 2>&1 & CTRL=$!
( until grep -q "baseline window done" ctrl/events.log 2>/dev/null || ! kill -0 $CTRL 2>/dev/null; do sleep 2; done
  kill -0 $CTRL 2>/dev/null || exit 0
  sleep 30
  top -H -b -n 2 -d 10 -w 160 -p $GZ | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -24 > 15_top_gz_threads.txt
  top -b -n 2 -d 5 -w 160 | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -40 > 15_top.txt
  free -m > 15_free.txt
  sudo -n perf stat -e task-clock,cycles,instructions,context-switches,cpu-migrations -p $GZ -- sleep 10 > 14_perf.txt 2>&1 ) & SNAP=$!
while kill -0 $CTRL 2>/dev/null; do
  if [ $(el) -ge 1100 ]; then echo "WATCHDOG at $(el)s: controller still running; SIGTERM" | tee -a 10_wrapper.txt; docker exec $C pkill -TERM -f "[g]round_rtf.py"; sleep 20; break; fi
  sleep 3
done
wait $CTRL 2>/dev/null; CRC=$?; echo "controller ended rc=$CRC at $(el)s" >> 10_wrapper.txt
wait $SNAP 2>/dev/null
if [ $(el) -lt 1140 ] && [ "$UPRC" = 0 ]; then
  docker cp $Z/cam_stamps.py $C:/tmp/uavx_phase2e/cam_stamps.py
  timeout 120 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; python3 /tmp/uavx_phase2e/cam_stamps.py $N 40 $CO/16_camera.json" > 16_camera_console.txt 2>&1
  echo "camera rc=$? at $(el)s" >> 10_wrapper.txt
fi
docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -200 -t uavsim-rescue:$w; done' > 21_consoles_tail.txt 2>&1
grep -iE "warn|error|fail|\[Err\]|\[Wrn\]|nan|inf " 21_consoles_tail.txt | sort | uniq -c | sort -rn | head -40 > 22_warnings_summary.txt
kill $PSG $PSA $PSO $GZS 2>/dev/null
REM=$(( 1260 - $(el) )); [ $REM -lt 60 ] && REM=60
timeout $REM bash -c "docker exec $C bash -lc 'source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1'" > 07_down.txt; echo "down rc=$? at $(el)s" | tee -a 07_down.txt 10_wrapper.txt
LEFT=0
if docker exec $C bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null'; then
  echo "leftover sim processes after down at $(el)s; one SIGTERM (no SIGKILL)" >> 10_wrapper.txt
  docker exec $C bash -c 'pgrep -af "[g]z sim|[a]rducopter|[m]avproxy"' >> 10_wrapper.txt 2>&1
  docker exec $C bash -c 'pkill -TERM -f "[g]z sim|[a]rducopter|[m]avproxy|[p]arameter_bridge"' >> 10_wrapper.txt 2>&1; sleep 15
  docker exec $C bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null' && { LEFT=1; echo "LEFTOVER_AFTER_TERM" >> 10_wrapper.txt; }
fi
kill $MP $VM $MEM 2>/dev/null
sudo -n dmesg | grep -ciE "out of memory|oom-kill" > 09_oom_after.txt 2>&1
R=$(python3 -c "import json;print(json.load(open('ctrl/summary.json'))['result'])" 2>/dev/null || echo NO_SUMMARY)
[ $(el) -gt 1320 ] && R="$R+OVER_22MIN"
echo "RESULT=$R end=$(date -u +%FT%TZ) elapsed_s=$(el)" | tee -a 10_wrapper.txt
[ $LEFT = 1 ] && exit 5
exit 0
