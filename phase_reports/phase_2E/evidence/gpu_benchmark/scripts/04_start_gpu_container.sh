#!/bin/bash
# GPU variant of the official start_container.sh (same image digest, host network, same /workspace mount),
# plus: --gpus all, NVIDIA_DRIVER_CAPABILITIES=all (graphics => libEGL_nvidia + 10_nvidia.json injected),
# LIBGL_ALWAYS_SOFTWARE=0 overriding the image's baked-in 1, and glvnd vendor forced to NVIDIA.
# Non-interactive (-d) instead of -it so it can run from a script.
set -euo pipefail
WS=${WS:-$HOME/gpu_worker/meity_grand_challenge}
docker rm -f meity_uav_challenge 2>/dev/null || true
docker run -d --init --name meity_uav_challenge --network host --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all -e NVIDIA_VISIBLE_DEVICES=all \
  -e LIBGL_ALWAYS_SOFTWARE=0 -e __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json \
  -e __GLX_VENDOR_LIBRARY_NAME=nvidia -e QT_X11_NO_MITSHM=1 \
  -v "$WS:/workspace" -w /workspace \
  theamanansari/meity-uav-challenge@sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b \
  bash -c "bash .devcontainer/postCreate.sh && sleep infinity"
for i in $(seq 1 120); do docker logs meity_uav_challenge 2>&1 | grep -q "Setup complete" && break; sleep 5; done
docker logs meity_uav_challenge 2>&1 | tail -2
# --init added after G1: without it, PID 1 (sleep infinity) left a zombie ruby and mavproxy after `uavsim down`.
