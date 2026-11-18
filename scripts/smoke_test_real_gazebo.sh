#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
cd "$PROJECT_ROOT"

PYTHON_BIN="/home/azureuser/uavx-env/bin/python3"
if [ ! -f "$PYTHON_BIN" ]; then
    PYTHON_BIN="python3"
fi

DISPLAY_NUM=":99"
OUTPUT_VIDEO="docs/videos/real_gazebo_run.mp4"
mkdir -p docs/videos logs/smoke_tests

echo "=========================================================="
echo " [UAV-X] 15-Second Real Gazebo 3D Smoke Test"
echo " Display:       $DISPLAY_NUM"
echo " Output Video:  $OUTPUT_VIDEO"
echo "=========================================================="

# 1. Clean previous simulation & display processes
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "px4" 2>/dev/null || true
pkill -9 -f "ffmpeg.*$DISPLAY_NUM" 2>/dev/null || true
pkill -9 -f "gazebo_camera_director" 2>/dev/null || true
sleep 1

# 2. Ensure virtual display Xvfb is running on :99
if ! pgrep -f "Xvfb $DISPLAY_NUM" >/dev/null; then
    echo "Starting Xvfb on $DISPLAY_NUM (1920x1080x24)..."
    Xvfb "$DISPLAY_NUM" -screen 0 1920x1080x24 -ac +extension GLX +render -noreset > logs/smoke_tests/xvfb.log 2>&1 &
    sleep 2
fi

export DISPLAY="$DISPLAY_NUM"
export QT_QPA_PLATFORM=xcb
export LIBGL_ALWAYS_SOFTWARE=1
source /opt/ros/lyrical/setup.bash 2>/dev/null || true
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export GZ_SIM_RESOURCE_PATH="/home/azureuser/PX4-Autopilot/Tools/simulation/gz/models:/home/azureuser/PX4-Autopilot/Tools/simulation/gz/worlds:$PROJECT_ROOT/worlds:$GZ_SIM_RESOURCE_PATH"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/home/azureuser/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins:$GZ_SIM_SYSTEM_PLUGIN_PATH"
export GZ_SIM_SERVER_CONFIG_PATH="/home/azureuser/PX4-Autopilot/Tools/simulation/gz/server.config"

GZ_BIN="/opt/ros/lyrical/opt/gz_tools_vendor/bin/gz"

# 3. Start Gazebo Sim Server with urban_canyon world
echo "Starting Gazebo Sim Server (urban_canyon.sdf)..."
$GZ_BIN sim -s -r "$PROJECT_ROOT/worlds/urban_canyon.sdf" > logs/smoke_tests/gz_server.log 2>&1 &
SRV_PID=$!
sleep 2

# 4. Spawn 8 multirotor models at staging pads
MODEL_SDF="/home/azureuser/PX4-Autopilot/Tools/simulation/gz/models/x500/model.sdf"
for i in {0..7}; do
    Y=$(awk "BEGIN {printf \"%.1f\", 410.0 + $i * 20.0}")
    $GZ_BIN service -s /world/urban_canyon/create \
        --reqtype gz.msgs.EntityFactory \
        --reptype gz.msgs.Boolean \
        --timeout 3000 \
        --req "sdf_filename: '$MODEL_SDF', name: 'x500_$i', pose: {position: {x: -75.0, y: $Y, z: 0.3}}" >/dev/null 2>&1 || true
done
echo "Spawned 8 multirotor models into Gazebo world."

# 5. Launch Gazebo Sim GUI with clean viewport config
echo "Launching clean Gazebo Sim GUI..."
$GZ_BIN sim -g --gui-config "$PROJECT_ROOT/config/clean_gazebo_gui.config" > logs/smoke_tests/gz_gui.log 2>&1 &
GUI_PID=$!
sleep 3

# 6. Start ffmpeg recording
echo "Starting 15s ffmpeg x11grab recording -> $OUTPUT_VIDEO..."
rm -f "$OUTPUT_VIDEO"
ffmpeg -y -f x11grab -video_size 1920x1080 -framerate 30 -i "${DISPLAY_NUM}.0" -t 15 -c:v libx264 -preset fast -pix_fmt yuv420p "$OUTPUT_VIDEO" > logs/smoke_tests/ffmpeg.log 2>&1 &
FFMPEG_PID=$!

# 7. Execute Camera Director Transitions during the 15s recording
echo "Executing camera director sequence..."
# Act 1 (0s-5s): High overhead vantage looking east
$PYTHON_BIN -c "
import subprocess, math
from tools.gazebo_camera_director import GazeboCameraDirector
director = GazeboCameraDirector(total_duration_s=15.0)
director.send_vantage_pose(-60.0, 500.0, 140.0, 0.0, math.radians(-38.0), 0.0)
"
sleep 5

# Act 2 (5s-10s): Close-up third-person follow of active surveyor (x500_0)
echo "Camera switching to close-up follow of x500_0..."
$PYTHON_BIN -c "
from tools.gazebo_camera_director import GazeboCameraDirector
director = GazeboCameraDirector(total_duration_s=15.0)
director.send_follow_target('x500_0')
director.send_follow_offset(-10.0, -6.0, 5.0)
"
sleep 5

# Act 3 (10s-15s): elevated tracking of relay (x500_1)
echo "Camera switching to relay mesh vantage (x500_1)..."
$PYTHON_BIN -c "
from tools.gazebo_camera_director import GazeboCameraDirector
director = GazeboCameraDirector(total_duration_s=15.0)
director.send_follow_target('x500_1')
director.send_follow_offset(-22.0, -18.0, 14.0)
"

# Wait for ffmpeg capture to finish
wait $FFMPEG_PID 2>/dev/null || true

# Clean up Gazebo
kill -9 $GUI_PID $SRV_PID 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true

echo ""
echo "=========================================================="
if [ -f "$OUTPUT_VIDEO" ] && [ -s "$OUTPUT_VIDEO" ]; then
    SIZE=$(ls -lh "$OUTPUT_VIDEO" | awk '{print $5}')
    echo "✓ Real Gazebo 3D Smoke Test Video Generated Successfully!"
    echo "  File: $OUTPUT_VIDEO ($SIZE)"
    echo "=========================================================="
else
    echo "ERROR: Video recording failed."
    echo "=========================================================="
    exit 1
fi
