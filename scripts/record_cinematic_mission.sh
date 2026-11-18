#!/usr/bin/env bash
# ==============================================================================
# UAV-X Automated Headless Recording & Cinematic Capture Pipeline
# 1080p60 Demonstration Video Generator
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
cd "$PROJECT_ROOT"

PYTHON_BIN="/home/azureuser/uavx-env/bin/python3"
if [ ! -f "$PYTHON_BIN" ]; then
    PYTHON_BIN="python3"
fi

DISPLAY_NUM=":99"
RAW_VIDEO="/tmp/raw_gazebo_flight.mp4"
FINAL_VIDEO="docs/videos/uavx_demonstration_1080p60.mp4"
mkdir -p docs/videos logs

echo "=========================================================="
echo " [UAV-X] 1080p60 Headless Cinematic Recording Pipeline"
echo " Virtual Display: $DISPLAY_NUM (1920x1080x24)"
echo " Swarm Fleet:     6 Vehicles (4 Surveyors, 2 Relays)"
echo " Target Video:    $FINAL_VIDEO"
echo "=========================================================="

# a) Stop existing instances
echo ""
echo "[Step 1/7] Cleaning up existing simulation, display, and capture processes..."
"$SCRIPT_DIR/stop_multi_px4_sitl.sh" >/dev/null 2>&1 || true
pkill -9 -f "Xvfb $DISPLAY_NUM" >/dev/null 2>&1 || true
pkill -9 -f "ffmpeg.*$DISPLAY_NUM" >/dev/null 2>&1 || true
sleep 1

# b) Launch virtual display
echo ""
echo "[Step 2/7] Spawning virtual X server on $DISPLAY_NUM (1920x1080x24)..."
Xvfb "$DISPLAY_NUM" -screen 0 1920x1080x24 -ac +extension GLX +render -noreset > logs/xvfb.log 2>&1 &
XVFB_PID=$!
export DISPLAY="$DISPLAY_NUM"
sleep 2

cleanup() {
    echo ""
    echo "[Cleanup] Stopping background capture and simulation..."
    kill -INT "$FFMPEG_PID" 2>/dev/null || true
    kill -9 "$DIRECTOR_PID" 2>/dev/null || true
    wait "$FFMPEG_PID" 2>/dev/null || true
    "$SCRIPT_DIR/stop_multi_px4_sitl.sh" >/dev/null 2>&1 || true
    kill -9 "$XVFB_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# c) Launch Gazebo Sim with GUI enabled inside the virtual frame buffer
echo ""
echo "[Step 3/7] Starting 6-UAV PX4 SITL & Gazebo GUI on $DISPLAY_NUM..."
WORLD_NAME=urban_canyon HEADLESS=0 "$SCRIPT_DIR/launch_multi_px4_sitl.sh" 6 &
LAUNCH_PID=$!
sleep 8

# d) Start FFmpeg x11grab
echo ""
echo "[Step 4/7] Initializing FFmpeg 1080p x11grab capture at 30 FPS..."
rm -f "$RAW_VIDEO"
ffmpeg -y \
    -video_size 1920x1080 \
    -framerate 30 \
    -f x11grab \
    -i "${DISPLAY_NUM}.0+0,0" \
    -c:v libx264 \
    -preset ultrafast \
    -pix_fmt yuv420p \
    -crf 20 \
    "$RAW_VIDEO" > logs/ffmpeg_capture.log 2>&1 &
FFMPEG_PID=$!
sleep 2

# e) Launch camera director
echo ""
echo "[Step 5/7] Starting Gazebo Camera Director (7-Phase Sequencer)..."
$PYTHON_BIN tools/gazebo_camera_director.py --duration 135 > logs/camera_director.log 2>&1 &
DIRECTOR_PID=$!
sleep 1

# f) Execute the swarm mission
echo ""
echo "[Step 6/7] Executing 6-UAV Swarm Mission (135s duration)..."
$PYTHON_BIN scripts/run_swarm_mission.py --sim-mode sitl --num-uavs 6 --duration 135

echo ""
echo "Mission completed. Finalizing video capture buffer..."
sleep 3

# Send graceful SIGINT to FFmpeg, stop director
kill -INT "$FFMPEG_PID" 2>/dev/null || true
kill -9 "$DIRECTOR_PID" 2>/dev/null || true
wait "$FFMPEG_PID" 2>/dev/null || true

# g) Post-process raw video into final 1080p60 video
echo ""
echo "[Step 7/7] Post-processing raw footage to 1080p @ 60 FPS (H.264 High Profile)..."
if [ -f "$RAW_VIDEO" ] && [ -s "$RAW_VIDEO" ]; then
    # Use motion interpolation (or high quality 60fps filter)
    ffmpeg -y \
        -i "$RAW_VIDEO" \
        -vf "minterpolate=fps=60:mi_mode=mci" \
        -c:v libx264 \
        -crf 18 \
        -preset medium \
        -pix_fmt yuv420p \
        -movflags +faststart \
        "$FINAL_VIDEO" || \
    ffmpeg -y \
        -i "$RAW_VIDEO" \
        -vf "fps=60" \
        -c:v libx264 \
        -crf 18 \
        -preset medium \
        -pix_fmt yuv420p \
        -movflags +faststart \
        "$FINAL_VIDEO"

    FILE_SIZE=$(du -h "$FINAL_VIDEO" | cut -f1)
    echo ""
    echo "=========================================================="
    echo "✓ DEMONSTRATION VIDEO PRODUCED SUCCESSFULLY!"
    echo "  Location:  $FINAL_VIDEO"
    echo "  File Size: $FILE_SIZE"
    echo "  Format:    1080p @ 60 FPS (H.264 High Profile)"
    echo "=========================================================="
else
    echo "Error: Raw capture file $RAW_VIDEO was not created."
    exit 1
fi
