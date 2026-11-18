#!/usr/bin/env bash
# ==============================================================================
# UAV-X Helper: Cleanly stop all running PX4 SITL and Gazebo instances
# ==============================================================================

echo "Stopping all PX4 SITL and Gazebo Sim instances..."

killall -9 px4 2>/dev/null || true
killall -9 gz-sim-main 2>/dev/null || true
killall -9 gz-sim-gui-client 2>/dev/null || true
killall -9 ruby 2>/dev/null || true
killall -9 mavsdk_server 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "px4 -i" 2>/dev/null || true
pkill -9 -f "build/px4_sitl_default/bin/px4" 2>/dev/null || true

echo "Simulation stopped and processes cleaned."
