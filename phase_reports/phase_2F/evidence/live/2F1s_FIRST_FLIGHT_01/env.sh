export RUN_ID=2F1s_FIRST_FLIGHT_01
export W=$HOME/gpu_worker
export A=$W/bench/2f1c/assets
export RUN=$W/bench/2f1c/runs/2F1s_FIRST_FLIGHT_01
export PRJ=$W/uavx-project
export PY=$HOME/uavx-env/bin/python
export C=meity_uav_challenge
export NV=1
export SC=/tmp/uavx_phase2e/official_${NV}uav.yaml
export PARM=/tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm
el() { echo $(( $(date +%s) - $(cat $RUN/T0) )); }
oplog() { echo "$(date -u +%FT%TZ) T0+$(el)s $*" | tee -a $RUN/operator_log.txt; }
blocked() { echo "$(date -u +%FT%TZ) T0+$(el)s BLOCKED: $*" | tee -a $RUN/BLOCKED $RUN/operator_log.txt; }
. $W/bench/2f1c/helpers.sh        # rev 6: mission_pid_verified, mission_sigint (R2)
