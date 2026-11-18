#!/bin/bash
# Single-UAV RTF benchmark, identical on the main VM and the GPU worker.
# usage: bench_1uav.sh <out dir> [idle_wall_s=200] [fly=1]
# Env: UAVX_ROOT (project root), PY (python with pymavlink), ASSETS (dir holding official_1uav.yaml,
#      gazebo-iris-gimbal.official.parm, nominal.yaml, clock_timeline.py, resource_sample.sh), C (container).
# Same as Phase 2E S1/F1: official forest world, 1 x ardupilot_iris_gimbal, official parm (sha 82fca059...),
# headless, fixed seed 1308, then mission F1 (nominal.yaml, --duration 300 --smoke-test).
# Timing: MAVLink SYSTEM_TIME.time_boot_ms against host monotonic wall time (clock_timeline.py on 14750).
# Cross-check: Gazebo /world/rescue/stats real_time_factor (benchmark only; never given to the mission stack).
OUT=$1; IDLE=${2:-200}; FLY=${3:-1}
UAVX_ROOT=${UAVX_ROOT:-$HOME/uavx-project}; PY=${PY:-$HOME/uavx-env/bin/python}; C=${C:-meity_uav_challenge}
ASSETS=${ASSETS:-$(cd "$(dirname "$0")/../assets" && pwd)}
mkdir -p "$OUT"; cd "$OUT" || exit 1
SC=/tmp/uavx_phase2e/official_1uav.yaml
inc() { docker exec $C bash -lc "source /opt/ros/humble/setup.bash; cd /workspace/uavsim; $1"; }
ts() { date -u +%FT%TZ; }
echo "start $(ts) host $(hostname)" > 00_times.txt
$PY -c "import time; print('unix_minus_monotonic', time.time() - time.monotonic())" >> 00_times.txt
docker exec $C mkdir -p /tmp/uavx_phase2e
docker cp "$ASSETS/official_1uav.yaml" $C:/tmp/uavx_phase2e/
docker cp "$ASSETS/gazebo-iris-gimbal.official.parm" $C:/tmp/uavx_phase2e/
docker exec $C sha256sum /tmp/uavx_phase2e/gazebo-iris-gimbal.official.parm > 00_parm_sha.txt
# Rendering environment as Gazebo will see it
docker exec $C bash -lc 'env | grep -E "^(LIBGL|NVIDIA|__GLX|__EGL|MESA|DISPLAY)" ; ls -l /dev/dri 2>&1; ls /usr/share/glvnd/egl_vendor.d/ 2>&1' > 00_render_env.txt
nvidia-smi --query-gpu=timestamp,utilization.gpu,utilization.memory,memory.used,memory.total,power.draw,clocks.sm \
  --format=csv -l 2 > gpu_util.csv 2>&1 &
GPUMON=$!
inc "./bin/uavsim up $SC --team pushpak_gpu_benchmark --seed 1308 2>&1" > 01_up.txt; echo "up rc=$?" | tee -a 01_up.txt
echo "up_done $(ts)" >> 00_times.txt
docker cp $C:/tmp/uavsim/rescue/manifest.json manifest.json
$PY -u "$ASSETS/clock_timeline.py" clock_timeline.csv 3000 udpin:127.0.0.1:14750 > /dev/null 2>&1 &
TL=$!
( while true; do echo "$(date +%s.%N | cut -c1-14) $(docker exec $C bash -lc 'gz topic -e -t /world/rescue/stats -n 1 2>/dev/null' | tr '\n' ' ' | grep -o 'real_time_factor: [0-9.e-]*' | head -1)"; sleep 10; done ) > gz_stats_rtf.txt 2>&1 &
GZ=$!
sleep 60
"$ASSETS/resource_sample.sh" 02_resources_idle.txt 20
docker exec $C bash -lc 'pid=$(pgrep -f "gz sim" | head -1); [ -z "$pid" ] && pid=$(pgrep ruby | head -1); grep -E "nvidia|libEGL|libGL|llvmpipe|swrast|mesa" /proc/$pid/maps | awk "{print \$6}" | sort -u' > 02_gz_loaded_gl_libs.txt 2>&1
nvidia-smi > 02_nvidia_smi_idle.txt 2>&1
sleep $(( IDLE > 100 ? IDLE - 100 : 0 ))
echo "idle_end $(ts)" >> 00_times.txt
if [ "$FLY" = 1 ]; then
  echo "mission_start $(ts)" >> 00_times.txt
  ( sleep 150; "$ASSETS/resource_sample.sh" 03_resources_airborne.txt 20; nvidia-smi > 03_nvidia_smi_airborne.txt 2>&1 ) &
  RS=$!
  PYTHONDONTWRITEBYTECODE=1 $PY -u "$UAVX_ROOT/scripts/run_swarm_mission.py" --config "$ASSETS/nominal.yaml" \
    --sim-mode sitl --flight-backend ardupilot --uavsim-manifest "$OUT/manifest.json" --uavsim-vehicle ardupilot_iris_gimbal_0 \
    --duration 300 --smoke-test --log-dir "$OUT/run" > mission_console.txt 2>&1
  echo "mission rc=$?" | tee 04_mission_rc.txt
  echo "mission_end $(ts)" >> 00_times.txt
  wait $RS
fi
kill $TL $GZ $GPUMON 2>/dev/null
inc "./bin/uavsim down $SC 2>&1" > 07_down.txt; echo "down rc=$?" | tee -a 07_down.txt
echo "end $(ts)" >> 00_times.txt
