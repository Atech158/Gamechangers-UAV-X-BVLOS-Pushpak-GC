#!/usr/bin/env bash
# RECIPE ONLY — do not run until the L-chain HEAD is declared final.
# Builds pushpak:lchain-final from the existing dev/docker-submission Dockerfile.app (same cached
# pushpak/uavx-runtime:wip base, so only the app layer is rebuilt).
# Usage: LCHAIN_WT=~/uavx-wt-ai-strategy build_lchain.sh <final-sha>
set -euo pipefail
SHA=${1:?final L-chain sha required}
LCHAIN_WT=${LCHAIN_WT:-$HOME/uavx-wt-ai-strategy}
DOCKER_SRC=${DOCKER_SRC:-$HOME/uavx-wt-docker}
CTX=$(mktemp -d /tmp/lchain_ctx.XXXX)
git -C "$LCHAIN_WT" archive "$SHA" src/uavx scripts config | tar -x -C "$CTX"
git -C "$DOCKER_SRC" archive HEAD docker | tar -x -C "$CTX"
docker build -f "$CTX/docker/Dockerfile.app" --label org.opencontainers.image.revision="$SHA" -t pushpak:lchain-final -t "pushpak:lchain-final-${SHA:0:7}" "$CTX"
docker run --rm --entrypoint bash pushpak:lchain-final -c 'python3 -c "import uavx,sys;print(uavx.__file__)"'
rm -rf "$CTX"
