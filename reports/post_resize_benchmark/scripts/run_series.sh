#!/bin/bash
# Post-resize benchmark series on pushpak-spot: lock -> container -> runs -> container stop -> unlock.
# usage: run_series.sh <series id> "<list of N>"   e.g. run_series.sh PR_20261122 "1 2 4 1 2 4 1 2 4"
# Interleaved order spreads host drift across scenarios. Stops early if a run returns 4/5,
# if $P/STOP exists, or if the series wall budget (default 120 min) would be exceeded.
SID=$1; LIST=$2; P=$HOME/gpu_worker/bench/post_resize; L=$HOME/gpu_worker/bench/SIM_LOCK
S=$P/runs/$SID; mkdir -p $S; LOG=$S/series.log; T0=$(date +%s); BUDGET=${BUDGET:-7200}
log() { echo "$(date -u +%FT%TZ) $*" | tee -a $LOG; }
if ( set -C; echo "SESSION_LOCK_OWNER=post_resize_benchmark owner=series $SID since=$(date -u +%FT%TZ)" > $L ) 2>/dev/null; then
  log "LOCK acquired: $(head -1 $L)"
else log "STOP: SIM_LOCK held: $(head -1 $L). Start nothing."; exit 2; fi
release() { grep -q "owner=series $SID" $L && rm -f $L && log "LOCK released"; }
if pgrep -f "[g]z sim|[a]rducopter|[w]ebots" >/dev/null; then log "STOP: simulator processes on host"; release; exit 2; fi
log "container start"; bash $HOME/gpu_worker/bench/2f1c/assets/04_start_gpu_container.sh > $S/04_container_start.txt 2>&1
grep -q "Setup complete" $S/04_container_start.txt || { log "STOP: postCreate not complete"; docker stop meity_uav_challenge >/dev/null 2>&1; release; exit 2; }
docker exec meity_uav_challenge nvidia-smi --query-gpu=name,driver_version --format=csv,noheader > $S/05_container_gpu.txt 2>&1
docker exec meity_uav_challenge bash -lc 'env | grep -E "LIBGL|EGL|GLX|NVIDIA"; ls /usr/share/glvnd/egl_vendor.d/' >> $S/05_container_gpu.txt 2>&1
log "container gpu: $(head -1 $S/05_container_gpu.txt)"
k=0; declare -A rep
for N in $LIST; do
  [ -f $P/STOP ] && { log "STOP file present; ending series"; break; }
  [ $(( $(date +%s) - T0 + 900 )) -gt $BUDGET ] && { log "series budget reached; ending"; break; }
  rep[$N]=$(( ${rep[$N]:-0} + 1 )); k=$((k+1))
  R=$(printf "%02d_N%d_r%d" $k $N ${rep[$N]})
  log "RUN $R start"
  bash $P/bench_ground.sh $S/$R $N > $S/$R.log 2>&1; rc=$?
  log "RUN $R rc=$rc $(grep RESULT= $S/$R/10_wrapper.txt | tail -1)"
  [ $rc -ge 4 ] && { log "STOP: run rc=$rc"; break; }
  sleep 20
done
if docker exec meity_uav_challenge bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null'; then
  log "simulator processes remain; container left running, LOCK KEPT"; exit 6; fi
docker stop meity_uav_challenge >/dev/null 2>&1; log "container stopped: $(docker ps -a --filter name=meity_uav_challenge --format '{{.Status}}')"
release; log "SERIES END"
