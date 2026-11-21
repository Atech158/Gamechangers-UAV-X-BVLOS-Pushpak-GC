# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh
R=$(cat $RUN/probes/recorder.pid); kill -TERM $R
for i in $(seq 1 30); do kill -0 $R 2>/dev/null || break; sleep 1; done
if kill -0 $R 2>/dev/null; then
  blocked "recorder pid $R did not exit after SIGTERM; probes cannot take the ports"     # never SIGKILL; escalate
elif ! tail -1 "$(cat $RUN/probes/recorder.csv_path 2>/dev/null || echo $RUN/probes/30_record.csv)" | grep -q "^# vehicle_probe record end .* reason SIGTERM"; then   # rev 10: the CSV this recorder wrote
  blocked "recorder exited without its end marker; recording integrity unknown"
elif [ -n "$(ss -Hlun 'sport = :14750 or sport = :14751')" ] || ! ss -Hlun > /dev/null; then
  blocked "extra_out ports still bound (or ss unavailable) after the recorder exited"
else
  oplog "recorder stopped cleanly; ports 14750/14751 free"
fi
