# [WORKER]
source ~/gpu_worker/bench/2f1c/env.sh; cd $PRJ
DEADLINE=$(( $(cat $RUN/T0) + 720 ))                         # T0 + 720 s, T0 taken before `uavsim up` (§5)
if [ -e $RUN/mission.pid ]; then echo "STOP: $RUN/mission.pid already exists; a mission was already started for this run"; else
( PYTHONDONTWRITEBYTECODE=1 bash -c 'echo $$ > "$1/mission.pid"; exec taskset -c 0,1 "$2" -u scripts/run_swarm_mission.py \
    --config config/uavsim_${NV}uav_short_hop.yaml --sim-mode sitl --flight-backend ardupilot \
    --uavsim-manifest "$1/manifest.json" --duration 600 --smoke-test --log-dir "$1/run" \
    --deadline-epoch "$3"' launcher "$RUN" "$PY" "$DEADLINE" > $RUN/mission_console.txt 2>&1
  echo "exit=$? at $(date -u +%FT%TZ)" > $RUN/mission_exit.txt ) &
fi
sleep 3
MPID=$(mission_pid_verified) && echo "mission pid VERIFIED: $MPID" || echo "mission pid NOT VERIFIED (reason above)"
ps -o pid=,comm=,args= -p "$(cat $RUN/mission.pid)" | cut -c1-160    # comm python…; args include --deadline-epoch
taskset -cp "$(cat $RUN/mission.pid)"                               # expect 0,1
oplog "mission started, pid file $(cat $RUN/mission.pid), verified '${MPID:-NO}', deadline_epoch $DEADLINE"
