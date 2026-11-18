#!/bin/bash
# usage: resource_sample.sh <out file> [seconds]. Read-only: per-process and per-thread CPU and memory inside the container.
out=$1; secs=${2:-30}
{
  echo "# $(date -u +%FT%TZ) over ${secs}s; host: $(nproc) vCPU, load $(cut -d' ' -f1-3 /proc/loadavg)"
  docker exec meity_uav_challenge bash -lc "top -b -n 2 -d $secs -w 130 | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -22"
  echo "# gz sim threads (busiest), same window"
  docker exec meity_uav_challenge bash -lc "pid=\$(pgrep -f 'gz sim' | head -1); [ -z \"\$pid\" ] && pid=\$(pgrep ruby | head -1); top -H -b -n 2 -d $secs -w 110 -p \$pid | awk 'BEGIN{n=0} /^top -/{n++} n==2' | head -22"
  echo "# OpenGL renderer"
  docker exec meity_uav_challenge bash -lc "cat /proc/\$(pgrep -f 'gz sim' | head -1)/environ 2>/dev/null | tr '\0' '\n' | grep -E '^(LIBGL|MESA|GALLIUM|DISPLAY|OGRE)' ; ls /dev/dri 2>/dev/null; pgrep -af Xvfb | cut -c1-80"
  echo "# host"
  free -m | sed -n 1,2p
  nvidia-smi -L 2>&1 | head -2
} > "$out" 2>&1
