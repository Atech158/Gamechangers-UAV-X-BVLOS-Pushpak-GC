#!/usr/bin/env bash
# ==============================================================================
# UAV-X Smooth In-Engine Camera Tracker
# Commands Gazebo Sim's camera to smoothly follow any drone model.
#
# Usage:
#   ./scripts/track_drone.sh x500_3
#   ./scripts/track_drone.sh UAV_4
#   ./scripts/track_drone.sh 4
# ==============================================================================

TARGET="$1"

if [ -z "$TARGET" ]; then
    echo "Usage: $0 <model_name | uav_id | instance_index>"
    echo "Examples:"
    echo "  $0 x500_0   # Follow Lead Surveyor UAV_1"
    echo "  $0 x500_1   # Follow Forward Dynamic Relay UAV_2"
    echo "  $0 x500_2   # Follow Mid-Sector Surveyor UAV_3"
    echo "  $0 x500_3   # Follow Tactical Surveyor UAV_4"
    echo "  $0 x500_4   # Follow High-Altitude Surveyor UAV_5"
    echo "  $0 x500_5   # Follow Umbrella Relay UAV_6"
    echo "  $0 UAV_4    # Resolves to x500_3 automatically"
    exit 1
fi

# Normalize UAV_X or integer index to x500_X model entity
case "$TARGET" in
    UAV_1|uav_1|uav1|UAV1) MODEL="x500_0" ;;
    UAV_2|uav_2|uav2|UAV2) MODEL="x500_1" ;;
    UAV_3|uav_3|uav3|UAV3) MODEL="x500_2" ;;
    UAV_4|uav_4|uav4|UAV4) MODEL="x500_3" ;;
    UAV_5|uav_5|uav5|UAV5) MODEL="x500_4" ;;
    UAV_6|uav_6|uav6|UAV6) MODEL="x500_5" ;;
    1) MODEL="x500_0" ;;
    2) MODEL="x500_1" ;;
    3) MODEL="x500_2" ;;
    4) MODEL="x500_3" ;;
    5) MODEL="x500_4" ;;
    6) MODEL="x500_5" ;;
    0) MODEL="x500_0" ;;
    *) MODEL="$TARGET" ;;
esac

echo "[Camera Tracker] Tracking model '$MODEL' in Gazebo Sim GUI..."
gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 --req "data: '$MODEL'"
echo "[Camera Tracker] Command dispatched."
