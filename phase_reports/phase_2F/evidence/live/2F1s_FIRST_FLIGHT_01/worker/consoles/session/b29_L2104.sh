# [WORKER] NEVER-ARMED (paste as one block)
source ~/gpu_worker/bench/2f1c/env.sh
if bash $A/cleanup_gate.sh never-armed; then
  oplog "cleanup gate PERMITTED (never-armed)"
  kill $(cat $RUN/probes/keeper.pid) $(cat $RUN/probes/probes.pids) 2>/dev/null
  timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/07_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/07_down.txt
  docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' | tee -a $RUN/07_down.txt     # expect 0
  echo "cleanup done at T0+$(el)s" | tee $RUN/13_cleanup_done.txt
else
  oplog "CLEANUP REFUSED (never-armed): see \$RUN/13_cleanup_gate.txt. Gazebo, Docker and the worker stay running."
fi
