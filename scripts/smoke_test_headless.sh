#!/usr/bin/env bash
# ==============================================================================
# UAV-X Headless Simulation Smoke Test
# Fast verification of multi-UAV SITL, MAVSDK gRPC bridges, and orchestrator startup.
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
LOGS_DIR="$PROJECT_ROOT/logs"
SMOKE_LOG="$LOGS_DIR/smoke_test.log"

mkdir -p "$LOGS_DIR"

cleanup() {
    echo ""
    echo "=========================================================="
    echo " [Smoke Test] Cleaning up simulation processes..."
    echo "=========================================================="
    "$SCRIPT_DIR/stop_multi_px4_sitl.sh" >/dev/null 2>&1 || true
    killall -9 mavsdk_server 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "=========================================================="
echo " [Smoke Test] Starting UAV-X Headless SITL Smoke Test"
echo " Time: $(date -u '+%Y-%m-%dT%H:%M:%SZ')"
echo "=========================================================="

# 1. Clean prior processes
"$SCRIPT_DIR/stop_multi_px4_sitl.sh" >/dev/null 2>&1 || true
killall -9 mavsdk_server 2>/dev/null || true
sleep 1

# 2. Launch 3 UAVs in Headless mode
echo "[1/4] Launching headless 3-vehicle PX4 SITL simulation (World: ${WORLD_NAME:-default})..."
HEADLESS=1 "$SCRIPT_DIR/launch_multi_px4_sitl.sh" 3 > "$SMOKE_LOG" 2>&1

# 3. Wait for PX4 instances and MAVLink sockets (14580-14582)
echo "[2/4] Verifying PX4 SITL instances and MAVLink telemetry sockets..."
PORTS_READY=0
for attempt in {1..30}; do
    PX_COUNT=$(pgrep -c px4 || echo 0)
    P0=$(ss -u -a -n | grep -c ":14580" || true)
    P1=$(ss -u -a -n | grep -c ":14581" || true)
    P2=$(ss -u -a -n | grep -c ":14582" || true)

    if [ "$PX_COUNT" -ge 3 ] && [ "$P0" -gt 0 ] && [ "$P1" -gt 0 ] && [ "$P2" -gt 0 ]; then
        PORTS_READY=1
        echo "  -> All 3 PX4 SITL instances and MAVLink sockets active ($PX_COUNT px4 processes, attempt $attempt/30)."
        break
    fi
    sleep 1
done

if [ "$PORTS_READY" -ne 1 ]; then
    echo "ERROR: Timed out waiting for PX4 SITL instances."
    exit 1
fi

# 4. Run short 10-second orchestrator sanity verification
echo "[3/4] Running 10-second orchestrator flight sanity check..."
PYTHON_BIN="/home/azureuser/uavx-env/bin/python"
if [ ! -x "$PYTHON_BIN" ]; then
    PYTHON_BIN="python3"
fi

WORLD_FLAG=""
if [ -n "${WORLD_NAME:-}" ] && [ "$WORLD_NAME" != "default" ]; then
    WORLD_FLAG="--world $WORLD_NAME"
fi

"$PYTHON_BIN" "$SCRIPT_DIR/run_swarm_mission.py" \
    --sim-mode sitl \
    --num-uavs 3 \
    --smoke-test \
    --duration 10 $WORLD_FLAG "$@" 2>&1 | tee -a "$SMOKE_LOG"

echo "[4/4] Smoke test completed successfully!"
LATEST_SMOKE_RUN=$(ls -td "$LOGS_DIR/smoke_tests"/smoke_* 2>/dev/null | head -1 || echo "N/A")
echo "=========================================================="
echo " SMOKE TEST RESULT: PASSED (Exit code: 0)"
echo " Log file: logs/smoke_test.log"
echo " Smoke Run Artifacts: $LATEST_SMOKE_RUN"
echo "=========================================================="
