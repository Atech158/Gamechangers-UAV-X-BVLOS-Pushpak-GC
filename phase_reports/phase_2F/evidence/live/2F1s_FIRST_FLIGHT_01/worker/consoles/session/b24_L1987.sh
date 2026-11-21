# [WORKER] any time after §9; safe to repeat
source ~/gpu_worker/bench/2f1c/env.sh
$PY -I $PRJ/scripts/check_mission_liveness.py $RUN/run/mission_liveness.json | tee -a $RUN/probes/45_liveness.jsonl; echo "liveness exit ${PIPESTATUS[0]}"
