#!/usr/bin/env bash
# Start QGroundControl with all its settings/logs kept inside DLS-Px4/tools/qgc-home
# (instead of ~/.config and ~/Documents). It auto-connects to PX4 SITL on UDP 14550.
HERE="$(cd "$(dirname "$0")" && pwd)"
QHOME="$HERE/qgc-home"
mkdir -p "$QHOME"
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
export DISPLAY="${DISPLAY:-:0}"
export HOME="$QHOME" XDG_CONFIG_HOME="$QHOME/.config" XDG_DATA_HOME="$QHOME/.local/share" XDG_CACHE_HOME="$QHOME/.cache"
exec "$HERE/QGroundControl-x86_64.AppImage" "$@"
