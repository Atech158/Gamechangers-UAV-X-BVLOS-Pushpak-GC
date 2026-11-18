#!/bin/bash
# Side profiler: samples the hottest gz-sim thread on the ground and in flight. Read-only; changes nothing in the sim.
OUT=$1; mkdir -p $OUT/prof; cd $OUT/prof
until GZ=$(pgrep -f '^gz sim' | head -1) && [ -n "$GZ" ] && [ -f $OUT/ctrl/events.log ] && grep -q "heartbeats" $OUT/ctrl/events.log 2>/dev/null; do sleep 2; [ -f $OUT/ctrl/summary.json ] && exit 0; done
hot() { top -H -b -n 2 -d 3 -p $GZ | awk 'BEGIN{n=0} /^top -/{n++} n==2 && $1 ~ /^[0-9]+$/' | sort -k9 -nr | head -1 | awk '{print $1}'; }
prof() { TAG=$1; T=$(hot); echo "$TAG gz=$GZ hot_tid=$T $(date +%s)" >> meta.txt; top -H -b -n 2 -d 3 -p $GZ | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -20 > top_$TAG.txt
  sudo perf record -F 499 -g -t $T -o perf_$TAG.data -- sleep 20 > /dev/null 2>&1
  sudo perf report -i perf_$TAG.data --no-children --sort dso --stdio 2>/dev/null | grep -v '^#' | grep -v '^$' | head -25 > dso_$TAG.txt
  sudo perf report -i perf_$TAG.data --no-children --sort dso,sym --stdio -g none 2>/dev/null | grep -v '^#' | grep -v '^$' | head -60 > sym_$TAG.txt
  sudo perf report -i perf_$TAG.data --children --sort sym --stdio -g none 2>/dev/null | grep -v '^#' | grep -v '^$' | head -80 > children_$TAG.txt; }
[ -z "$AIR_ONLY" ] && { sleep 15; prof ground; }
until [ -f $OUT/ctrl/ALL_AIRBORNE ] || [ -f $OUT/ctrl/summary.json ]; do sleep 2; done
[ -f $OUT/ctrl/ALL_AIRBORNE ] && { sleep 8; prof air; }
sudo chown -R $(id -u) . ; echo done >> meta.txt
