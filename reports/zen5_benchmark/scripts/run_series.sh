#!/bin/bash
# Zen 5 benchmark series on uavx-zen5: lock -> container -> runs (sequential) -> container stop -> unlock.
# usage: run_series.sh <series id> "<list of N>"    e.g. run_series.sh Z5_20261122 "1 2 4 10"
# Stops early if a run returns 4/5, if $Z/STOP exists, or if the series budget (default 150 min) would be exceeded.
SID=$1; LIST=$2; Z=$HOME/gpu_worker/bench/zen5; L=$HOME/gpu_worker/bench/SIM_LOCK
S=$Z/runs/$SID; mkdir -p $S; chmod a+rwx $S; LOG=$S/series.log; T0=$(date +%s); BUDGET=${BUDGET:-9000}
log() { echo "$(date -u +%FT%TZ) $*" | tee -a $LOG; }
if ( set -C; echo "SESSION_LOCK_OWNER=zen5_benchmark owner=series $SID since=$(date -u +%FT%TZ)" > $L ) 2>/dev/null; then
  log "LOCK acquired: $(head -1 $L)"
else log "STOP: SIM_LOCK held: $(head -1 $L). Start nothing."; exit 2; fi
release() { grep -q "owner=series $SID" $L && rm -f $L && log "LOCK released"; }
if pgrep -f "[g]z sim|[a]rducopter|[w]ebots" >/dev/null; then log "STOP: simulator processes on host"; release; exit 2; fi
log "container start"; bash $Z/04_start_cpu_container.sh > $S/04_container_start.txt 2>&1
grep -q "Setup complete" $S/04_container_start.txt || { log "STOP: postCreate not complete"; docker stop meity_uav_challenge >/dev/null 2>&1; release; exit 2; }
docker exec meity_uav_challenge bash -lc 'id; env | grep -E "^(LIBGL|GALLIUM|MESA|__EGL|__GLX|GZ_|ROS_DISTRO)"; gz sim --versions 2>/dev/null | head -2; dpkg -l | grep -E "libgz-sim8 |libgz-physics7 |libgz-rendering8 |libgl1-mesa-dri|ros-humble-ros-gz-bridge " | awk "{print \$2, \$3}"; ls /usr/share/glvnd/egl_vendor.d/; python3 -c "import pymavlink;print(\"pymavlink\",pymavlink.__version__)"; ls /workspace/uavsim/build | head -5' > $S/05_container_env.txt 2>&1
log "container env recorded"
k=0; declare -A rep
for N in $LIST; do
  [ -f $Z/STOP ] && { log "STOP file present; ending series"; break; }
  [ $(( $(date +%s) - T0 + 1320 )) -gt $BUDGET ] && { log "series budget reached; ending"; break; }
  rep[$N]=$(( ${rep[$N]:-0} + 1 )); k=$((k+1))
  R=$(printf "%02d_N%d_r%d" $k $N ${rep[$N]})
  log "RUN $R start"
  INIT_TIMEOUT=$([ $N -ge 10 ] && echo 420 || echo 240) bash $Z/bench_ground.sh $SID $R $N > $S/$R.log 2>&1; rc=$?
  log "RUN $R rc=$rc $(grep RESULT= $S/$R/10_wrapper.txt | tail -1)"
  [ $rc -ge 4 ] && { log "STOP: run rc=$rc"; break; }
  sleep 20
done
if docker exec meity_uav_challenge bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null'; then
  log "simulator processes remain; container left running, LOCK KEPT"; exit 6; fi
docker stop meity_uav_challenge >/dev/null 2>&1; log "container stopped: $(docker ps -a --filter name=meity_uav_challenge --format '{{.Status}}')"
release; log "SERIES END"
