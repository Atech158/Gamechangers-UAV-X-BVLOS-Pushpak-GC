#!/bin/bash
# Phase 2F-1c-E fault injection. Apply one mutation, run the step E tests, restore from good/, verify sha256.
cd /home/azureuser/uavx-project
E=phase_reports/phase_2F/evidence/step_2F_1c_E
OUT=$E/mutation_results.txt
[ -n "$ONLY" ] || : > $OUT
restore() {
  cp $E/good/swarm_orchestrator.py src/uavx/swarm_orchestrator.py
  cp $E/good/fleet_safety.py src/uavx/flight/fleet_safety.py
  cp $E/good/recovery_supervisor.py src/uavx/flight/recovery_supervisor.py
  for pair in "swarm_orchestrator.py src/uavx/swarm_orchestrator.py" "fleet_safety.py src/uavx/flight/fleet_safety.py" \
              "recovery_supervisor.py src/uavx/flight/recovery_supervisor.py"; do
    set -- $pair
    [ "$(sha256sum $E/good/$1 | cut -d' ' -f1)" = "$(sha256sum $2 | cut -d' ' -f1)" ] || { echo "RESTORE FAILED $2" | tee -a $OUT; exit 1; }
  done
}
trap restore EXIT
for m in ${ONLY:-$(PYTHONPATH=$E python3 -c "import mutate_e; print(' '.join(mutate_e.M))")}; do
  restore
  python3 $E/mutate_e.py $m || { echo "$m: APPLY FAILED" >> $OUT; continue; }
  res=$(PYTHONDONTWRITEBYTECODE=1 timeout 900 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q \
        src/uavx/tests/test_phase2f_1c_e_recovery_supervisor.py 2>&1 | tail -1)
  echo "$m: $res" >> $OUT
done
restore
echo "ALL RESTORED (sha256 verified)" >> $OUT
