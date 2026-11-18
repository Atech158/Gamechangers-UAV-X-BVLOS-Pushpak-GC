#!/bin/bash
# One mutation at a time against test_phase2f_1c_c_landing.py; both source files restored and sha-verified after each.
cd /home/azureuser/uavx-project
E=phase_reports/phase_2F/evidence/step_2F_1c_C
O_SHA=$(sha256sum $E/good/swarm_orchestrator.py | cut -d' ' -f1); F_SHA=$(sha256sum $E/good/fleet_safety.py | cut -d' ' -f1)
: > $E/mutation_results.txt
for m in $(python3 -c "import sys;sys.argv=['x','C01_no_battery_priority'];exec(open('$E/mutate_c.py').read().split('path, old, new')[0]);print(' '.join(M))"); do
  if ! python3 $E/mutate_c.py $m; then echo "$m: MUTATION_NOT_APPLIED" >> $E/mutation_results.txt; continue; fi
  r=$(PYTHONDONTWRITEBYTECODE=1 timeout 600 ~/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_phase2f_1c_c_landing.py 2>&1 | tail -1)
  echo "$m: $r" >> $E/mutation_results.txt
  cp $E/good/swarm_orchestrator.py src/uavx/swarm_orchestrator.py; cp $E/good/fleet_safety.py src/uavx/flight/fleet_safety.py
  [ "$(sha256sum src/uavx/swarm_orchestrator.py | cut -d' ' -f1)" = "$O_SHA" ] && [ "$(sha256sum src/uavx/flight/fleet_safety.py | cut -d' ' -f1)" = "$F_SHA" ] || { echo "RESTORE_FAILED after $m" >> $E/mutation_results.txt; exit 1; }
done
echo DONE
