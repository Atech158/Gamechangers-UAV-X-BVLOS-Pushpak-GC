# [WORKER] NORMAL COMPLETION (paste as one block)
source ~/gpu_worker/bench/2f1c/env.sh
if bash $A/cleanup_gate.sh normal; then
  oplog "cleanup gate PERMITTED (normal)"
  kill $(cat $RUN/probes/keeper.pid) $(cat $RUN/probes/probes.pids) 2>/dev/null
  docker exec $C bash -lc 'for w in $(tmux list-windows -t uavsim-rescue -F "#W" 2>/dev/null); do echo "=== $w"; tmux capture-pane -p -S -60 -t uavsim-rescue:$w; done' > $RUN/consoles/21_consoles_tail.txt 2>&1
  timeout 300 docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; ./bin/uavsim down $SC 2>&1" > $RUN/07_down.txt; echo "down rc=$? at T0+$(el)s" | tee -a $RUN/07_down.txt
  docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' | tee -a $RUN/07_down.txt     # expect 0
  echo "cleanup done at T0+$(el)s" | tee $RUN/13_cleanup_done.txt
else
  oplog "CLEANUP REFUSED (normal): see \$RUN/13_cleanup_gate.txt. Gazebo, Docker and the worker stay running."
fi
