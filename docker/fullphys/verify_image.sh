#!/usr/bin/env bash
# Read-only checks in isolated containers; no simulation or host port mappings.
set -uo pipefail
image=${1:-pushpak/uavx-submission:latest}
engine=(docker)
if ! docker info >/dev/null 2>&1; then engine=(sudo -n docker); fi
name="pkdocker_verify_$$"
cleanup() { "${engine[@]}" rm -f "$name" >/dev/null 2>&1 || true; }
trap cleanup EXIT
run() { echo "\$ $*"; "$@"; rc=$?; echo "exit=$rc"; return "$rc"; }
failed=0
run "${engine[@]}" run --rm --network none --name "$name" "$image" --help || failed=1
run "${engine[@]}" run --rm --network none --name "$name" "$image" --check || failed=1
run "${engine[@]}" run --rm --network none --name "$name" --entrypoint bash "$image" -c 'set -e; source /opt/ros/humble/setup.bash; python3 -c "import ultralytics, cv2, pymavlink, rclpy; assert hasattr(cv2, \"aruco\"); print(\"imports OK\")"; sha256sum /opt/pushpak/model/best.pt /opt/pushpak/webots/bin/webots-bin /opt/pushpak/ardupilot/build/sitl/bin/arducopter; /opt/pushpak/ardupilot/build/sitl/bin/arducopter --help >/dev/null' || failed=1
exit "$failed"
