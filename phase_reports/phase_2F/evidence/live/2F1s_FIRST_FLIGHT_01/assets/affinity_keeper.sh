#!/bin/bash
# Reversible CPU-affinity policy for the UAVSim container on pushpak-spot (8 vCPU, no SMT, one L3).
# usage: affinity_keeper.sh <log> [physics_cpus=2] [sim_cpus=3-7] [period_s=5]
#  - Gazebo server main thread (TID == PID of `gz sim`; runs SimulationRunner + DART physics, profiled in D1)
#    gets PHYS cpus to itself.
#  - Every other thread of every process in the container (other gz threads, render, transport, arducopter,
#    mavproxy, ROS 2 bridges, spawner) gets SIM cpus.
#  - CPUs 0-1 stay unassigned for the host OS, interrupts, sshd, Docker and our host-side mission/probes
#    (those are launched with `taskset -c 0,1`).
# Re-applied every period because Gazebo and ROS create threads later (new threads inherit their creator's mask).
# Changes ONLY scheduler affinity: no simulator file, parameter or physics setting is touched.
# Rollback: kill this loop, then `taskset -a -cp 0-7 <pid>` for each container pid, or just `uavsim down`
# (affinity dies with the processes). Nothing persists across process restarts or reboots.
LOG=$1; PHYS=${2:-2}; SIM=${3:-3-7}; PERIOD=${4:-5}; C=${C:-meity_uav_challenge}
CG=/sys/fs/cgroup/system.slice/docker-$(docker inspect -f '{{.Id}}' $C).scope/cgroup.procs
echo "$(date -u +%FT%TZ) keeper start phys=$PHYS sim=$SIM period=$PERIOD cgroup=$CG" >> "$LOG"
while true; do
  gz=$(pgrep -f '^gz sim' | head -1)
  n=0
  for pid in $(cat "$CG" 2>/dev/null); do
    for t in /proc/$pid/task/*; do
      tid=${t##*/}
      if [ "$tid" = "$gz" ]; then want=$PHYS; else want=$SIM; fi
      cur=$(taskset -cp "$tid" 2>/dev/null | awk -F': ' '{print $2}')
      if [ -n "$cur" ] && [ "$cur" != "$want" ]; then taskset -cp "$want" "$tid" >/dev/null 2>&1 && n=$((n+1)); fi
    done
  done
  [ $n -gt 0 ] && echo "$(date -u +%FT%TZ) set $n threads (gz main tid=$gz)" >> "$LOG"
  sleep $PERIOD
done
