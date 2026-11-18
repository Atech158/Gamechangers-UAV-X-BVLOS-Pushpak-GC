#!/usr/bin/env bash
# ==============================================================================
# UAV-X Helper: Launch Multi-UAV (PX4 SITL + Gazebo Simulation)
# ==============================================================================

set -e

# 1. Display & Authority Configuration (Locks to active user XRDP desktop)
export DISPLAY="${DISPLAY:-:11.0}"
export XAUTHORITY="/home/azureuser/.Xauthority"
export XDG_RUNTIME_DIR="/run/user/$(id -u)"
mkdir -p "$XDG_RUNTIME_DIR" && chmod 700 "$XDG_RUNTIME_DIR" 2>/dev/null || true
export QT_X11_NO_MITSHM=1

PX4_DIR="/home/azureuser/PX4-Autopilot"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
LOGS_DIR="$PROJECT_ROOT/logs"

mkdir -p "$LOGS_DIR"
ALL_LOG="$LOGS_DIR/px4_sitl_all.log"
GUI_LOG="$LOGS_DIR/gazebo_gui.log"
SERVER_LOG="$LOGS_DIR/gazebo_server.log"

# Clean up stale processes first to ensure clean state
echo "[$(date -u '+%Y-%m-%dT%H:%M:%SZ')] Cleaning up any prior simulation processes..." | tee -a "$ALL_LOG"
"$SCRIPT_DIR/stop_multi_px4_sitl.sh" >/dev/null 2>&1 || true
sleep 1

if [ ! -d "$PX4_DIR" ] || [ ! -f "$PX4_DIR/build/px4_sitl_default/bin/px4" ]; then
    echo "Error: PX4 SITL binary not found. Please build with 'make px4_sitl_default' first." | tee -a "$ALL_LOG"
    exit 1
fi

HEADLESS=${HEADLESS:-1}
NUM_UAVS=${1:-8}
WORLD_NAME=${WORLD_NAME:-default}

# 2. ABI & Middleware Priorities
source /opt/ros/lyrical/setup.bash 2>/dev/null || true
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds:$PROJECT_ROOT/worlds:$GZ_SIM_RESOURCE_PATH"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_plugins:$GZ_SIM_SYSTEM_PLUGIN_PATH"

GZ_BIN="/opt/ros/lyrical/opt/gz_tools_vendor/bin/gz"
if [ ! -x "$GZ_BIN" ]; then
    GZ_BIN="gz"
fi

# Resolve world SDF file path
if [ "$WORLD_NAME" = "default" ]; then
    WORLD_SDF="$PX4_DIR/Tools/simulation/gz/worlds/default.sdf"
    GZ_WORLD_NAME="default"
else
    WORLD_SDF="$PROJECT_ROOT/worlds/${WORLD_NAME}.sdf"
    GZ_WORLD_NAME="$WORLD_NAME"
    if [ ! -f "$WORLD_SDF" ]; then
        echo "ERROR: World SDF not found: $WORLD_SDF" | tee -a "$ALL_LOG"
        echo "Generate it first: python3 tools/generate_world.py --preset $WORLD_NAME" | tee -a "$ALL_LOG"
        exit 1
    fi
fi

TIMESTAMP=$(date -u '+%Y-%m-%dT%H:%M:%SZ')
{
    echo "=========================================================="
    echo " [$TIMESTAMP] Launching Multi-UAV PX4 SITL Swarm Simulation ($NUM_UAVS Vehicles)"
    echo " Headless Mode: $HEADLESS | Display: $DISPLAY"
    echo " PX4 Directory: $PX4_DIR"
    echo " World: $WORLD_NAME ($WORLD_SDF)"
    echo "=========================================================="
} | tee -a "$ALL_LOG"

# 3. Start Single Gazebo Sim Server with PX4 Sensor Plugins & Config
echo "[$(date -u '+%Y-%m-%dT%H:%M:%SZ')] Starting single Gazebo Sim Server (world: $WORLD_NAME)..." | tee -a "$ALL_LOG"
export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds:$PROJECT_ROOT/worlds:$GZ_SIM_RESOURCE_PATH"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_plugins:$GZ_SIM_SYSTEM_PLUGIN_PATH"
export GZ_SIM_SERVER_CONFIG_PATH="$PX4_DIR/Tools/simulation/gz/server.config"

$GZ_BIN sim -s -r "$WORLD_SDF" > "$SERVER_LOG" 2>&1 &
SERVER_PID=$!
disown $SERVER_PID
echo "  [Gazebo Server PID: $SERVER_PID, Log: $SERVER_LOG]" >> "$ALL_LOG"

# Wait until Gazebo server is publishing /world/<name>/stats and create service is available
echo "[$(date -u '+%Y-%m-%dT%H:%M:%SZ')] Waiting for Gazebo /world/$GZ_WORLD_NAME/stats topic to publish..." | tee -a "$ALL_LOG"
for attempt in {1..30}; do
    if $GZ_BIN topic -l 2>/dev/null | grep -q "/world/$GZ_WORLD_NAME/stats"; then
        echo "[$(date -u '+%Y-%m-%dT%H:%M:%SZ')] Gazebo Sim Server initialized and ready!" | tee -a "$ALL_LOG"
        break
    fi
    sleep 0.5
done

# 4. If GUI mode is requested, launch Gazebo GUI viewer explicitly with session environment
if [ "$HEADLESS" = "0" ]; then
    GUI_CONFIG="${GUI_CONFIG:-$PROJECT_ROOT/config/clean_gazebo_gui.config}"
    echo "[$(date -u '+%Y-%m-%dT%H:%M:%SZ')] Launching Gazebo GUI client on $DISPLAY (Config: $GUI_CONFIG)..." | tee -a "$ALL_LOG"
    if [ -f "$GUI_CONFIG" ]; then
        nohup "$GZ_BIN" sim -g --gui-config "$GUI_CONFIG" > "$GUI_LOG" 2>&1 &
    else
        nohup "$GZ_BIN" sim -g > "$GUI_LOG" 2>&1 &
    fi
    GUI_PID=$!
    echo "  [Gazebo GUI PID: $GUI_PID, Log: $GUI_LOG]" >> "$ALL_LOG"
    sleep 2
fi

# Model spawn positions: Staged at Operational Center X=-75.0m with 20.0m Y-separation [410m-550m] (Rule 7)
# 5. Spawn all drone models into Gazebo world via EntityFactory service
MODEL_SDF="$PX4_DIR/Tools/simulation/gz/models/x500/model.sdf"
for ((i=0; i<NUM_UAVS; i++)); do
    SYSID=$((i + 1))
    X=-75.0
    Y=$(awk "BEGIN {printf \"%.1f\", 410.0 + $i * 20.0}")
    MODEL_NAME="x500_$i"
    
    echo "[$(date -u '+%Y-%m-%dT%H:%M:%SZ')] Spawning $MODEL_NAME into Gazebo world at ($X, $Y, 0.3)..." | tee -a "$ALL_LOG"
    $GZ_BIN service -s /world/$GZ_WORLD_NAME/create \
        --reqtype gz.msgs.EntityFactory \
        --reptype gz.msgs.Boolean \
        --timeout 3000 \
        --req "sdf_filename: '$MODEL_SDF', name: '$MODEL_NAME', pose: {position: {x: $X, y: $Y, z: 0.3}}" >/dev/null 2>&1 || true
done

# 6. Start PX4 SITL instances linked directly to the spawned Gazebo models
PIDS=()
for ((i=0; i<NUM_UAVS; i++)); do
    SYSID=$((i + 1))
    UDP_PORT=$((14540 + i))
    GRPC_PORT=$((50051 + i))
    X=-75.0
    Y=$(awk "BEGIN {printf \"%.1f\", 410.0 + $i * 20.0}")
    UAV_LOG="$LOGS_DIR/px4_sitl_uav_${SYSID}.log"
    
    echo "[$(date -u '+%Y-%m-%dT%H:%M:%SZ')] Starting UAV_$SYSID (Instance: $i, MAVLink UDP: $UDP_PORT, gRPC: $GRPC_PORT, Pose: $X, $Y, 0.3)..." | tee -a "$ALL_LOG"
    
    INSTANCE_DIR="$PX4_DIR/build/px4_sitl_default/instance_$i"
    rm -rf "$INSTANCE_DIR"
    mkdir -p "$INSTANCE_DIR"
    cp -r "$PX4_DIR/build/px4_sitl_default/etc" "$INSTANCE_DIR/"
    
    case $i in
        0) TAKEOFF_ALT=20.0 ;;  # UAV_1: Surveyor 1 (20.0m AGL)
        1) TAKEOFF_ALT=55.0 ;;  # UAV_2: Forward Relay 1 (55.0m AGL)
        2) TAKEOFF_ALT=25.0 ;;  # UAV_3: Surveyor 2 (25.0m AGL)
        3) TAKEOFF_ALT=30.0 ;;  # UAV_4: Surveyor 3 (30.0m AGL)
        4) TAKEOFF_ALT=35.0 ;;  # UAV_5: Surveyor 4 (35.0m AGL)
        5) TAKEOFF_ALT=85.0 ;;  # UAV_6: Backbone High Relay 2 (85.0m AGL)
        6) TAKEOFF_ALT=40.0 ;;  # UAV_7: Surveyor 5 (40.0m AGL)
        7) TAKEOFF_ALT=70.0 ;;  # UAV_8: Intermediate Relay 3 (70.0m AGL)
        *) TAKEOFF_ALT=20.0 ;;
    esac

    cat << EOF >> "$INSTANCE_DIR/etc/config.txt"
param set NAV_RCL_ACT 0
param set NAV_DLL_ACT 0
param set COM_RCL_EXCEPT 4
param set CBRK_SUPPLY_CHK 894281
param set CBRK_IO_SAFETY 22027
param set CBRK_USB_CHK 197848
param set COM_ARM_WO_GPS 1
param set MIS_TAKEOFF_ALT $TAKEOFF_ALT
param set MPC_XY_CRUISE 12.0
param set MPC_XY_VEL_MAX 15.0
param set MPC_ACC_HOR 5.0
param set NAV_ACC_RAD 3.0
EOF
    
    (
        cd "$INSTANCE_DIR"
        export SYS_AUTOSTART=4001
        export PX4_SIM_MODEL="gz_x500"
        export PX4_GZ_MODEL_NAME="x500_${i}"
        export PX4_GZ_WORLD=$GZ_WORLD_NAME
        export PX4_SIM_SPEED_FACTOR=1
        export DISPLAY="${DISPLAY:-:11.0}"
        export XAUTHORITY="/home/azureuser/.Xauthority"
        export XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR"
        export QT_X11_NO_MITSHM=1
        
        if [ "$HEADLESS" = "1" ]; then
            export HEADLESS=1
        else
            export HEADLESS=0
        fi
        
        exec "$PX4_DIR/build/px4_sitl_default/bin/px4" -i $i -d "$PX4_DIR/build/px4_sitl_default/etc" > "$UAV_LOG" 2>&1
    ) &
    PID=$!
    disown $PID
    PIDS+=($PID)
    echo "  [Instance $i PID: $PID, Log: $UAV_LOG]" >> "$ALL_LOG"
    sleep 1.0
done

{
    echo "=========================================================="
    echo "Swarm simulation active! PIDs: ${PIDS[*]}"
    echo "MAVLink UDP ports: 14540 - $((14540 + NUM_UAVS - 1))"
    echo "To terminate the swarm simulation, run: ./scripts/stop_multi_px4_sitl.sh"
    echo "=========================================================="
} | tee -a "$ALL_LOG"
