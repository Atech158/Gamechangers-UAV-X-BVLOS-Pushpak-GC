#!/bin/bash
# EXPERIMENTAL / UNTESTED. A/B RTF benchmark: official gimbal (A) versus primitive-collision gimbal (B), disarmed, on the
# ground, on ONE GPU-equipped worker. NOT RUN: requires the owner to release a worker and authorise this benchmark.
#
# Reuses the post-resize method unchanged (reports/post_resize_benchmark/scripts: ground_rtf.py = passive, sends no
# MAVLink; 60 s baseline window + steady window to 120 sim-s capped at 420 s wall; camera rate in simulated time).
# Order is interleaved A,B,B,A per fleet size so host drift cancels; one SIM_LOCK for the whole series.
#
# usage: run_ab.sh <series id> "<fleet sizes>" [repetition pairs]
#   e.g. run_ab.sh GAB_01 "1 2 4 10" 2       -> per N: A B B A A B B A
# Expects on the worker:
#   ~/gpu_worker/meity_grand_challenge             official checkout at d42d39e (A)
#   ~/gpu_worker/meity_grand_challenge_gimbal_exp  made by prepare_variant_checkout.sh (B)
#   ~/gpu_worker/bench/post_resize/{ground_rtf.py,cam_stamps.py,bench_ground.sh}  (sha as in post_resize SHA256SUMS)
#   ~/gpu_worker/bench/2f1c/assets/04_start_gpu_container.sh (honours WS=)
set -uo pipefail
SID=$1; LIST=$2; PAIRS=${3:-2}
W=$HOME/gpu_worker; P=$W/bench/post_resize; L=$W/bench/SIM_LOCK; S=$W/bench/gimbal_exp/runs/$SID
declare -A WSDIR=([A]=$W/meity_grand_challenge [B]=$W/meity_grand_challenge_gimbal_exp)
declare -A GSHA=([A]=d1b64a418d36bcd8eb416a22ac6af2bd3328fcc1ca05f073e13e86fbd55989ae [B]=a668acae205fbbfc4efde0bd32f2850222389d5fd156b3c4b4585c5805b03176)
mkdir -p "$S"; LOG=$S/series.log
log() { echo "$(date -u +%FT%TZ) $*" | tee -a "$LOG"; }
for v in A B; do echo "${GSHA[$v]}  ${WSDIR[$v]}/uavsim/models/gimbal_small_3d/model.sdf" | sha256sum -c --quiet || { log "STOP: $v gimbal sha mismatch"; exit 2; }; done
if ( set -C; echo "SESSION_LOCK_OWNER=gimbal_ab owner=series $SID since=$(date -u +%FT%TZ)" > "$L" ) 2>/dev/null; then log "LOCK acquired"
else log "STOP: SIM_LOCK held: $(head -1 "$L")"; exit 2; fi
release() { grep -q "owner=series $SID" "$L" && rm -f "$L" && log "LOCK released"; }
pgrep -f "[g]z sim|[a]rducopter" >/dev/null && { log "STOP: simulator already running"; release; exit 2; }
cur=""
k=0
for N in $LIST; do
  ORDER=""; for _ in $(seq 1 "$PAIRS"); do ORDER="$ORDER A B B A"; done
  r=0
  for v in $ORDER; do
    [ -f "$W/bench/gimbal_exp/STOP" ] && { log "STOP file"; break 2; }
    if [ "$cur" != "$v" ]; then
      log "container start variant $v (WS=${WSDIR[$v]})"
      WS=${WSDIR[$v]} bash "$W/bench/2f1c/assets/04_start_gpu_container.sh" > "$S/container_$v.$k.txt" 2>&1
      grep -q "Setup complete" "$S/container_$v.$k.txt" || { log "STOP: postCreate failed for $v"; break 2; }
      docker exec meity_uav_challenge sha256sum /workspace/uavsim/models/gimbal_small_3d/model.sdf >> "$S/container_$v.$k.txt"
      grep -q "${GSHA[$v]}" "$S/container_$v.$k.txt" || { log "STOP: container sees the wrong gimbal for $v"; break 2; }
      cur=$v
    fi
    k=$((k+1)); r=$((r+1)); R=$(printf "%02d_N%d_%s_r%d" $k "$N" "$v" $r)
    log "RUN $R start"
    bash "$P/bench_ground.sh" "$S/$R" "$N" > "$S/$R.log" 2>&1; rc=$?
    log "RUN $R rc=$rc $(grep RESULT= "$S/$R/10_wrapper.txt" | tail -1)"
    [ $rc -ge 4 ] && { log "STOP: run rc=$rc"; break 2; }
    sleep 20
  done
done
if docker exec meity_uav_challenge bash -c 'pgrep -f "[g]z sim|[a]rducopter|[m]avproxy" >/dev/null'; then log "processes remain; LOCK KEPT"; exit 6; fi
docker stop meity_uav_challenge >/dev/null 2>&1; release; log "SERIES END"
