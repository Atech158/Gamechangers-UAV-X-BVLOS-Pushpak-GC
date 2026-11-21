# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
grep -nE "Speed limit configured|Launch complete|STOP REQUESTED|Mission stopped before takeoff|no further launch wave|deadline reached during|Executing graceful swarm shutdown|return_to_launch ->|Failsafe LAND at|FORCED DESCENT|return-to-spawn finished|Staggered recovery finished|Recovery confirmed|RECOVERY NOT CONFIRMED|CLIMB INTERRUPTED|NOT SENT|DELIVERY UNKNOWN|RECOVERY SUPERVISOR|OPERATOR INTERVENTION" $RUN/mission_console.txt | tail -20
cat $RUN/mission_exit.txt 2>/dev/null || echo "no exit file"; pgrep -f -- "--log-dir $RUN/run" || echo "no mission process"
$PY -I $PRJ/scripts/check_mission_liveness.py $RUN/run/mission_liveness.json; echo "liveness exit $?"   # rev 5, read-only; §12
