# [WORKER] landed-and-disarmed evidence (fail-closed; recorded, used again by the §13 gate)
source ~/gpu_worker/bench/2f1c/env.sh
taskset -c 0,1 $PY -I $A/vehicle_probe.py state --manifest $RUN/manifest.json --seconds 10 > $RUN/probes/50_state.json; echo "state exit $?"
for i in $(seq 0 $((NV - 1))); do echo "== v$i"; docker exec $C tmux capture-pane -p -S -20 -t uavsim-rescue:ardupilot_iris_gimbal_$i; done > $RUN/consoles/50_panes_after_landing.txt
# acceptance analysis (window: Launch complete .. Executing graceful swarm shutdown)
$PY -I $A/vehicle_probe.py analyze --csv $RUN/probes/30_record.csv --console $RUN/mission_console.txt \
  --t0 $RUN/T0 --tz $(cat $RUN/T0_tz) --layers $([ "$NV" = 1 ] && echo 1=20 || echo 1=20,2=25) | tee $RUN/probes/60_analysis.json
