#!/usr/bin/env bash
set -e
export WEBOTS_HOME=/opt/pushpak/webots
export QT_QPA_PLATFORM=xcb
export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}
exec "$WEBOTS_HOME/bin/ld-pushpak" --library-path "$WEBOTS_HOME/lib/webots:/opt/pushpak/runtime/lib" "$WEBOTS_HOME/bin/webots-bin" "$@"
