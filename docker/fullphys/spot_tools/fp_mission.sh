#!/bin/bash
# usage: fp_mission.sh <image> <name> [args]  -- runs mission, then releases Agent B's Spot lock
D=~/grokbot_runs/fullphys-docker
$D/fp_run.sh "$@"
L=~/webots-v1/MISSION_NEEDS_SPOT
if grep -q "holder=agentB" $L 2>/dev/null; then mkdir -p ~/webots-v1/flag_archive; mv $L ~/webots-v1/flag_archive/MISSION_NEEDS_SPOT.agentB.$(date +%s); fi
echo "lock_released_utc=$(date -u +%FT%TZ)" >> $D/runs/$2/meta.txt
