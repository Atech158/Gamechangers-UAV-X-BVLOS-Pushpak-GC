#!/usr/bin/env bash
# ==============================================================================
# UAV-X Helper: Launch Single PX4 SITL + Gazebo instance
# ==============================================================================

set -e

PX4_DIR="/home/azureuser/PX4-Autopilot"

if [ ! -d "$PX4_DIR" ]; then
    echo "Error: PX4 directory not found at $PX4_DIR"
    exit 1
fi

echo "=========================================================="
echo "Launching PX4 SITL (x500 in Gazebo Sim)..."
echo "MAVLink UDP Port: 14540 (Default)"
echo "Press Ctrl+C to terminate the simulation."
echo "=========================================================="

cd "$PX4_DIR"
# Run with HEADLESS=1 option support if desired: e.g. HEADLESS=1 ./run_single_px4_sitl.sh
if [ "$HEADLESS" = "1" ]; then
    HEADLESS=1 make px4_sitl gz_x500
else
    make px4_sitl gz_x500
fi
