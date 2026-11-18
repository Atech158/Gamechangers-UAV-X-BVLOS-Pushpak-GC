#!/bin/bash
# Phase 2F-1c-D fault injection. Each mutation: apply, run the step D tests, restore from good/, verify sha256.
cd /home/azureuser/uavx-project
E=phase_reports/phase_2F/evidence/step_2F_1c_D
OUT=$E/mutation_results.txt
[ -n "$ONLY" ] || : > $OUT
restore() {
  cp $E/good/swarm_orchestrator.py src/uavx/swarm_orchestrator.py
  cp $E/good/command_delivery.py src/uavx/flight/command_delivery.py
  cp $E/good/failsafe_policy.py src/uavx/safety/failsafe_policy.py
  cp $E/good/fleet_safety.py src/uavx/flight/fleet_safety.py
  cp $E/good/ardupilot_interface.py src/uavx/flight/ardupilot_interface.py
  (cd $E/good && for f in *.py; do :; done)
  for pair in "swarm_orchestrator.py src/uavx/swarm_orchestrator.py" "command_delivery.py src/uavx/flight/command_delivery.py" \
              "failsafe_policy.py src/uavx/safety/failsafe_policy.py" "fleet_safety.py src/uavx/flight/fleet_safety.py" \
              "ardupilot_interface.py src/uavx/flight/ardupilot_interface.py"; do
    set -- $pair
    a=$(sha256sum $E/good/$1 | cut -d' ' -f1); b=$(sha256sum $2 | cut -d' ' -f1)
    [ "$a" = "$b" ] || { echo "RESTORE FAILED $2" | tee -a $OUT; exit 1; }
  done
}
trap restore EXIT
for m in ${ONLY:-$(PYTHONPATH=$E python3 -c "import mutate_d; print(' '.join(mutate_d.M))")}; do
  restore
  python3 $E/mutate_d.py $m || { echo "$m: APPLY FAILED" >> $OUT; continue; }
  res=$(PYTHONDONTWRITEBYTECODE=1 timeout 900 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q \
        src/uavx/tests/test_phase2f_1c_d_resilience.py 2>&1 | tail -1)
  echo "$m: $res" >> $OUT
done
restore
echo "ALL RESTORED (sha256 verified)" >> $OUT
