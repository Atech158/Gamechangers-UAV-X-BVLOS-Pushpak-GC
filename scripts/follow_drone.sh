#!/usr/bin/env bash
# ==============================================================================
# UAV-X Follow Drone Camera Controller for Gazebo GUI
# Commands Gazebo Sim's camera tracking / follow system to lock onto a target UAV
# ==============================================================================

set -e

TARGET_INPUT="${1:-x500_0}"
TARGET_LOWER=$(echo "$TARGET_INPUT" | tr '[:upper:]' '[:lower:]')

# Map UAV identifiers to Gazebo model names
case "$TARGET_LOWER" in
    uav_1|uav1|1)
        TARGET_MODEL="x500_0"
        ;;
    uav_2|uav2|2)
        TARGET_MODEL="x500_1"
        ;;
    uav_3|uav3|3)
        TARGET_MODEL="x500_2"
        ;;
    uav_4|uav4|4)
        TARGET_MODEL="x500_3"
        ;;
    uav_5|uav5|5)
        TARGET_MODEL="x500_4"
        ;;
    uav_6|uav6|6)
        TARGET_MODEL="x500_5"
        ;;
    *)
        TARGET_MODEL="$TARGET_INPUT"
        ;;
esac

echo "=========================================================="
echo " [UAV-X Camera Tracker] Locking Gazebo Viewport onto: $TARGET_MODEL"
echo " (Input identifier: $TARGET_INPUT)"
echo "=========================================================="

SUCCESS=0

# Method 1: Publish to /gui/follow topic
if gz topic -t "/gui/follow" -m gz.msgs.StringMsg -p "data: '$TARGET_MODEL'" >/dev/null 2>&1; then
    echo "[Camera Tracker] ✓ Published follow target to /gui/follow topic."
    SUCCESS=1
fi

# Method 2: Call /gui/follow service
if gz service -s "/gui/follow" --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 1500 --req "data: '$TARGET_MODEL'" >/dev/null 2>&1; then
    echo "[Camera Tracker] ✓ Called /gui/follow service."
    SUCCESS=1
fi

# Method 3: Call /gui/move_to service
if gz service -s "/gui/move_to" --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 1500 --req "data: '$TARGET_MODEL'" >/dev/null 2>&1; then
    echo "[Camera Tracker] ✓ Sent move_to command to Gazebo GUI."
    SUCCESS=1
fi

if [ $SUCCESS -eq 0 ]; then
    # If Gazebo GUI is not active, provide informative status
    echo "[Camera Tracker] Notice: Could not connect to active Gazebo GUI camera service."
    echo "                 Ensure Gazebo GUI is running (HEADLESS=0) on DISPLAY=${DISPLAY:-:11.0}."
else
    echo "[Camera Tracker] Camera tracking locked onto $TARGET_MODEL successfully."
fi
echo "=========================================================="
