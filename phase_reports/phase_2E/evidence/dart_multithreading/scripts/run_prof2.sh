#!/bin/bash
# waits for run_prof.sh to finish, then P8a: 8 UAVs, profiler only while airborne.
B=$HOME/gpu_worker/bench; D=$HOME/dartmt/prof
until grep -q ALLDONE $D/prof.log 2>/dev/null; do sleep 5; done
O=$D/P8a; mkdir -p $O
AIR_ONLY=1 bash $HOME/gpu_worker/dartmt_prof_side_air.sh $O > $O.side.log 2>&1 &
bash $B/fleet_scripts/bench_fleet.sh $O 8 affinity > $O.log 2>&1
wait; echo "P8a $(date -u +%T) $(grep -o "\"stop_reason\": \"[A-Z_0-9.]*\"" $O/ctrl/summary.json)" >> $D/prof.log; echo ALLDONE2 >> $D/prof.log
