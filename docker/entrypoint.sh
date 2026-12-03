#!/bin/sh
set -u
command=${1:-mission}
if [ "$#" -gt 0 ]; then shift; fi
case "$command" in
  mission)
    mkdir -p /out/run || exit $?
    timeout --signal=TERM --kill-after=10 "${MISSION_TIMEOUT_S:-1800}" \
      python3 -m tools.lightweight_sim run --num-uavs 14 --speedup 20 --max-sim-s 6000 \
      --pad-set spread --instant-recharge --out /out/run "$@" > /out/mission.log 2>&1 &
    child=$!
    trap 'kill -TERM "$child" 2>/dev/null; wait "$child"; exit 143' TERM INT
    wait "$child"; mission_status=$?
    python3 tools/verify_run.py /out/run > /out/verify_run.txt 2>&1; verify_status=$?
    cat /out/verify_run.txt
    if [ "$verify_status" -ne 0 ]; then exit "$verify_status"; fi
    exit "$mission_status" ;;
  smoke)
    python3 -c 'import numpy, yaml, pymavlink, cv2, starlette, uvicorn; from uavx.competition import evaluation_params_path, load_evaluation_params; load_evaluation_params(evaluation_params_path())' || exit $?
    exec python3 -m pytest -q tools/lightweight_sim/tests ;;
  tests)
    exec python3 -m pytest -q tools/lightweight_sim/tests src/uavx/tests/test_asee_lchain.py src/uavx/tests/test_p1_9_evaluation_params.py ;;
  panel) exec python3 docker/panel.py "$@" ;;
  shell) exec /bin/sh "$@" ;;
  *) exec "$command" "$@" ;;
esac
