#!/bin/bash
# Main VM -> pushpak-spot. Main repo is authoritative; worker copy lives in ~/gpu_worker/ (isolated).
# Includes uncommitted changes (working tree, not git). Excludes .git, secrets/plugin manifests, logs,
# historical evidence/run archives, media, caches, simulator build outputs and run logs.
set -euo pipefail
ssh pushpak-spot 'mkdir -p ~/gpu_worker'
rsync -a --delete-excluded \
  --exclude .git/ --exclude .claude/ --exclude .mcp.json --exclude .mcp_context/ --exclude .app.json \
  --exclude .agent-plugin/ --exclude .claude-plugin/ --exclude .codex-plugin/ --exclude .well-known/ \
  --exclude __pycache__/ --exclude .pytest_cache/ --exclude '*.pyc' --exclude logs/ --exclude outputs/ \
  --exclude scratch/ --exclude datasets/ --exclude '*.zip' --exclude '*.mp4' --exclude '*.tlog' \
  --exclude 'phase_reports/*/evidence/live/' --exclude 'phase_reports/phase_2E/evidence/pause/' \
  --exclude '.env*' --exclude '*.pem' --exclude '*.key' \
  ~/uavx-project/ pushpak-spot:~/gpu_worker/uavx-project/
rsync -a --delete-excluded --exclude uavsim/build/ --exclude uavsim/uavsim_runs/ --exclude __pycache__/ \
  ~/meity_grand_challenge/ pushpak-spot:~/gpu_worker/meity_grand_challenge/
ssh pushpak-spot 'cd ~/gpu_worker && du -sh uavx-project meity_grand_challenge && cd meity_grand_challenge && git log -1 --oneline && git status --short'
