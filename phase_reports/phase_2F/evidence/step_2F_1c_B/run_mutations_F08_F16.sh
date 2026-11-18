#!/bin/bash
# Runs mutations F08-F16 one at a time; restores and checksum-verifies the orchestrator after each.
cd /home/azureuser/uavx-project
E=phase_reports/phase_2F/evidence/step_2F_1c_B
GOOD=10e7514f0bd7b8c5b0e758f50f69e93e4f2a2d0a6fa5f3c5bb3dfb616a30673d
for m in F08_no_hold_on_interrupt F09_not_idempotent F10_hold_overrides_forced_land F11_land_and_isolate_always_lands F12_no_cooperative_abort F13_recovery_hold_without_link F14_disarm_in_air_ignored F15_overshoot_ignored F16_operator_takeover_ignored; do
  if ! python3 $E/mutate.py $m; then echo "$m: MUTATION_NOT_APPLIED" >> $E/mutation_results.txt; continue; fi
  r=$(timeout 900 python3 -m pytest -q -p no:cacheprovider src/uavx/tests/test_phase2f_1c_b_climb.py 2>&1 | tail -1)
  echo "$m: $r" >> $E/mutation_results.txt
  cp $E/orch_good_B.py src/uavx/swarm_orchestrator.py
  [ "$(sha256sum src/uavx/swarm_orchestrator.py | cut -d' ' -f1)" = "$GOOD" ] || { echo "RESTORE_FAILED after $m" >> $E/mutation_results.txt; exit 1; }
done
echo DONE
