#!/bin/bash
# usage: live_run.sh <name> <config yaml> <manifest json> <monitor file> [fault mode]
set -u
name=$1; cfg=$2; manifest=$3; monitor=$4; fault=${5:-}
root=/home/azureuser/uavx-project
dir=$(dirname "$manifest")/$name
mkdir -p "$dir"; cd "$dir"
echo "$(date -u +%FT%TZ) start $name config=$cfg fault=${fault:-none}" | tee run_meta.txt
PYTHONDONTWRITEBYTECODE=1 $HOME/uavx-env/bin/python -u $root/scripts/run_swarm_mission.py --config "$cfg" --sim-mode sitl \
  --flight-backend ardupilot --uavsim-manifest "$manifest" --uavsim-vehicle ardupilot_iris_gimbal_0 \
  --duration 300 --wall-clock-timeout 1000 --smoke-test --log-dir "$dir/run" > mission_console.txt 2>&1 &
pid=$!
echo "mission pid $pid" | tee -a run_meta.txt
drv=
if [ -n "$fault" ]; then
  $HOME/uavx-env/bin/python -u "$root/phase_reports/phase_2D_FIX/evidence/tools/fault_driver.py" "$fault" "$monitor" "$pid" > fault_driver.txt 2>&1 &
  drv=$!
fi
wait $pid; rc=$?
[ -n "$drv" ] && kill $drv 2>/dev/null
echo "$(date -u +%FT%TZ) mission rc=$rc" | tee -a run_meta.txt
grep -E "Termination Reason|Packet Delivery|Safety Compliance|Horizontal Speed|FAILSAFE|Failsafe audit|FAILSAFE AUDIT|return-to-spawn finished|Mission ended by" mission_console.txt | cut -c1-230 | tail -30
