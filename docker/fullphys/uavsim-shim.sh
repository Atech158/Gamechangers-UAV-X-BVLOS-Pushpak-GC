#!/usr/bin/env bash
if [[ ${PUSHPAK_WEBOTS_ADAPTER:-0} == 1 ]]; then
  exec /usr/bin/python3 /opt/pushpak/adapter/gz_adapter/uavsim_webots.py "$@"
fi
exec /opt/pushpak/uavsim/bin/uavsim "$@"
