#!/bin/bash
# Poor man's profiler for the Gazebo server inside the container. Each sample attaches gdb for a moment,
# (exec runs as root with --privileged only so gdb gets CAP_SYS_PTRACE past Yama ptrace_scope=1), which slows the simulator briefly: use for where-time-goes only, never for RTF numbers.
# usage: pmp_profile.sh <out file> <samples> <interval s>
OUT=$1; N=${2:-20}; GAP=${3:-3}; C=${C:-meity_uav_challenge}
: > "$OUT"
for i in $(seq 1 $N); do
  docker exec --privileged -u root $C bash -c 'pid=$(pgrep -f "[g]z sim" | head -1); [ -z "$pid" ] && pid=$(pgrep "^ruby$" | head -1);
    gdb -p $pid -batch -nx -ex "set pagination off" -ex "thread apply all bt 25" 2>/dev/null' >> "$OUT"
  echo "=== SAMPLE_END $i" >> "$OUT"
  sleep $GAP
done
