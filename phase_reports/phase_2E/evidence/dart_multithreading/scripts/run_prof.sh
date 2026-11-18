#!/bin/bash
# P8 then P1: unchanged bench_fleet.sh (affinity) + side profiler.
B=$HOME/gpu_worker/bench; D=$HOME/dartmt/prof; mkdir -p $D
for N in 8 1; do O=$D/P$N; mkdir -p $O
  bash $B/../dartmt_prof_side.sh $O > $O.side.log 2>&1 &
  bash $B/fleet_scripts/bench_fleet.sh $O $N affinity > $O.log 2>&1
  wait; echo "P$N $(date -u +%T) $(grep -o '"result": "[A-Z_0-9.]*"' $O/ctrl/summary.json)" >> $D/prof.log
done; echo ALLDONE >> $D/prof.log
