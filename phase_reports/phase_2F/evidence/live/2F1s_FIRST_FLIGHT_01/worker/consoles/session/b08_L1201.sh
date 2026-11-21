# [WORKER] §4.0 + §4: paste as ONE block. The check is read-only; the container script runs only inside the if.
source ~/gpu_worker/bench/2f1c/env.sh
prestart_check() {
  local out=$RUN/04_prestart_check.txt fail=0 st n h d
  echo "== pre-start check $(date -u +%FT%TZ)" > $out
  if ! docker info > /dev/null 2>&1; then echo "STOP: docker does not answer; container state UNKNOWN" | tee -a $out; return 1; fi
  docker ps -a --format '{{.Names}} {{.Status}}' | tee -a $out
  st=$(docker inspect -f '{{.State.Status}}' $C 2>/dev/null) || st=absent
  echo "container $C: $st" | tee -a $out
  case "$st" in
    absent|created|exited|dead) ;;
    running)
      n=$(docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"' 2>/dev/null)
      echo "simulator processes inside $C: '$n'" | tee -a $out
      [ "$n" = 0 ] || { echo "STOP: a simulator may be running in $C (count '$n'); its vehicles' state is UNKNOWN" | tee -a $out; fail=1; } ;;
    *) echo "STOP: container state '$st' is not understood" | tee -a $out; fail=1 ;;
  esac
  h=$(pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy")
  echo "simulator processes host-wide: '$h'" | tee -a $out
  [ "$h" = 0 ] || { echo "STOP: simulator processes exist on the host" | tee -a $out; fail=1; }
  if ! ss -Hlun > /dev/null 2>&1 || [ -n "$(ss -Hlun 'sport = :14750 or sport = :14751')" ]; then
    echo "STOP: extra_out ports 14750/14751 bound (or ss unavailable)" | tee -a $out; fail=1
  fi
  if leftover_mission_check > $RUN/04_mission_process_check.txt 2>&1; then cat $RUN/04_mission_process_check.txt >> $out
  else cat $RUN/04_mission_process_check.txt | tee -a $out; echo "STOP: a mission controller may be alive (RV6-3); nothing is signalled" | tee -a $out; fail=1; fi
  for d in $W/bench/2f1c/runs/*/; do
    d=${d%/}; [ "$d" = "$RUN" ] && continue; [ -e "$d/T0" ] || continue
    [ -e "$d/13_cleanup_done.txt" ] || [ -e "$d/13_authorized_teardown_done.txt" ] || [ -e "$d/RESOLVED_BY_USER.txt" ] && continue
    echo "STOP: earlier run $(basename $d) reached T0 and has no cleanup, authorized-teardown or user-resolution record" | tee -a $out; fail=1
  done
  [ $fail -eq 0 ] && echo "PRESTART_OK $(date -u +%FT%TZ)" | tee -a $out
  return $fail
}
if prestart_check && echo "138510c27d19bcff6adafd9b0ef9bd7013fb4087492f9fd69e996ad36fd7a585  $A/04_start_gpu_container.sh" | sha256sum -c -; then
  bash $A/04_start_gpu_container.sh 2>&1 | tee $RUN/04_container_start.txt   # rm -f + run --init --network host --gpus all; waits for postCreate
  docker ps --format "{{.Names}} {{.Status}}" | tee -a $RUN/04_container_start.txt
  nvidia-smi --query-gpu=name,memory.used --format=csv | tee -a $RUN/04_container_start.txt
  docker exec $C bash -c 'pgrep -fc "[g]z sim|[a]rducopter|[m]avproxy"'                     # must print 0
else
  echo "$(date -u +%FT%TZ) PRESTART REFUSED: nothing was removed or started. See \$RUN/04_prestart_check.txt" | tee -a $RUN/operator_log.txt
fi
