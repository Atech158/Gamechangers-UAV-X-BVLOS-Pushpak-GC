#!/bin/bash
# CPU-only (no GPU) variant of the organizer's start_container.sh at d42d39e.
# Same image (pinned by digest), --network host, /workspace mount of the clean d42d39e checkout, postCreate.
# Differences from upstream, none of which touch the simulated workload:
#   - no --gpus (this VM has no GPU); the image's own rendering defaults are kept (no LIBGL override)
#   - -d --init instead of -it (scripted; --init reaps children as on the previous worker)
#   - no DISPLAY / X11 socket (the benchmark scenario is headless, as before)
#   - extra bind mount /bench_runs for benchmark output (outside the organizer tree)
set -euo pipefail
WS=${WS:-$HOME/gpu_worker/meity_grand_challenge}
RUNS=${RUNS:-$HOME/gpu_worker/bench/zen5/runs}
mkdir -p "$RUNS"
docker rm -f meity_uav_challenge 2>/dev/null || true
docker run -d --init --name meity_uav_challenge --network host \
  -e QT_X11_NO_MITSHM=1 \
  -v "$WS:/workspace" -v "$RUNS:/bench_runs" -w /workspace \
  theamanansari/meity-uav-challenge@sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b \
  bash -c "bash .devcontainer/postCreate.sh && sleep infinity"
for i in $(seq 1 180); do docker logs meity_uav_challenge 2>&1 | grep -q "Setup complete" && break; sleep 5; done
docker logs meity_uav_challenge 2>&1 | tail -2
