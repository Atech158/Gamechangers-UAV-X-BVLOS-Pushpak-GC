#!/usr/bin/env bash
# Execute on Spot from a shipped copy of this worktree; no Docker socket is put in the image.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
stage=${STAGE_DIR:-/tmp/pkdocker_context}
engine=(docker)
if ! docker info >/dev/null 2>&1; then engine=(sudo -n docker); fi
base_id=$("${engine[@]}" image inspect theamanansari/meity-uav-challenge:latest --format '{{.Id}}')
[[ "$base_id" == sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b ]] || { echo "Unexpected base image ID: $base_id" >&2; exit 1; }
if [[ ${SKIP_STAGE:-0} != 1 ]]; then
  "$root/docker/stage_context.sh" "$stage"
else
  sha256sum -c <<< "3f75a857bf6295fb3bed4590bb9533a5c2bf1b5b6c42ad0127819492cac16f98  $stage/webots/bin/webots-bin"
  sha256sum -c <<< "202c2a8d9e2ee2f5be33a7fc72cdb9d3d8b44bcceeea3c38c836e319065b2ae7  $stage/ardupilot/build/sitl/bin/arducopter"
  sha256sum -c <<< "c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586  $stage/model/best.pt"
fi
cp "$root/docker/Dockerfile.deps" "$stage/Dockerfile"
cp "$root/docker/.dockerignore" "$stage/.dockerignore"
"${engine[@]}" build -t pushpak/uavx-deps:1 "$stage"
revision=${IMAGE_REVISION:-$(git -C "$root" rev-parse --short=12 HEAD)}
"${engine[@]}" build -f "$root/docker/Dockerfile.app" -t "pushpak/uavx-submission:$revision" -t pushpak/uavx-submission:latest "$root"
