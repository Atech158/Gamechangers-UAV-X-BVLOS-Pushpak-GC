#!/usr/bin/env bash
set -eo pipefail
case "${PUSHPAK_SIM:-webots}" in
  webots)
    if ! source /opt/ros/humble/setup.bash; then
      echo 'FULL_PHYSICS_FAILED ROS setup failed' >&2
      exit 1
    fi
    if [[ $# -eq 0 ]]; then set -- --mission; fi
    exec /usr/bin/python3 /opt/pushpak/launch.py "$@"
    ;;
  lightsim)
    echo '========== LIGHTWEIGHT SIMULATOR (explicitly selected, NOT full physics) =========='
    if [[ $# -eq 0 || $1 == --mission ]]; then
      if [[ $# -gt 0 ]]; then shift; fi
      set -- mission "$@"
    fi
    exec /opt/pushpak/app/docker/lightsim-entrypoint.sh "$@"
    ;;
  *) echo "Invalid PUSHPAK_SIM: $PUSHPAK_SIM" >&2; exit 2 ;;
esac
