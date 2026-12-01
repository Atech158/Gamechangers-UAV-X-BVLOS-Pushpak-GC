#!/usr/bin/env bash
# P1.8 test-world campaign; no runtime has been performed.
# shellcheck source=/dev/null
source /home/azureuser/grokbot_runs/nf_phase_acceptance/env_1km.sh
export NF_LABEL="TEST-WORLD late-POI schedule from official draw, test-only Webots spawner"
if [ -d /home/azureuser/webots-v1/p12/mission-p18 ]; then
  export M=/home/azureuser/webots-v1/p12/mission-p18
else
  export M=/home/azureuser/uavx-wt-p1.8-1km
fi
# The orchestrator must re-pin this value to the new mission commit after committing the repair.
export NF_MISSION_COMMIT=11947a22da5226ab3cb3c0154607c24efbe476a1
export EV=/home/azureuser/grokbot_runs/evidence/p1_8_campaign
export CFG=config/p1_8_1km_mission.yaml
export P18_CONFIRM_SPAWN_SOURCE=official-draw+test-only-spawner
export CAMPAIGN_CFG=config/p1_8_1km_campaign.yaml
# On Main/Spot: clone an existing mission checkout into mission-p18, fetch the
# orchestrator-provided bundle, then checkout the pinned commit; verify HEAD.
# Prefer the 1 km generator checkout when present (Spot path from env_1km); else the Main worktree.
if [ ! -f "${NF_GEN:-}/scripts/gen_webots_run.py" ] && [ -f /home/azureuser/uavx-wt-1km-webots/webots/scripts/gen_webots_run.py ]; then
  export NF_GEN=/home/azureuser/uavx-wt-1km-webots
fi
export NF_GEN=/home/azureuser/webots-v1/p12/webots-1km-gen
export PUSHPAK_TEST_SCENE="$NF_GEN/webots/scene/pushpak_test_scene_p1_8.json"
mkdir -p "$EV"

# Slot procedure and priority: ~/grokbot_runs/pipeline/SIM_SLOT.md
nf_hold_slot() {
  mkdir -p /home/azureuser/webots-v1
  if [ -f /home/azureuser/webots-v1/MISSION_NEEDS_SPOT ]; then
    local holder
    holder=$(cat /home/azureuser/webots-v1/MISSION_NEEDS_SPOT)
    echo "$holder" | grep -q "grokbot-p18" || { echo "STOP: MISSION_NEEDS_SPOT held by: $holder"; return 1; }
  else
    echo "grokbot-p18 $(date -u +%FT%TZ) P1.8 campaign (official 6m pads)" > /home/azureuser/webots-v1/MISSION_NEEDS_SPOT
  fi
}

nf_release_slot() {
  if [ -f /home/azureuser/webots-v1/MISSION_NEEDS_SPOT ] && grep -q "grokbot-p18" /home/azureuser/webots-v1/MISSION_NEEDS_SPOT; then
    rm -f /home/azureuser/webots-v1/MISSION_NEEDS_SPOT
    echo "released MISSION_NEEDS_SPOT"
  fi
}
