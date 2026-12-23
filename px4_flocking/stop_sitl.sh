#!/usr/bin/env bash
# Stop only the PX4 SITL instances listed in sitl/pids (and their children). Never pkill px4 broadly.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PID_FILE="$ROOT/sitl/pids"

if [ ! -f "$PID_FILE" ]; then
    echo "stop_sitl: no pid file ($PID_FILE); nothing to stop"
    exit 0
fi

# Collect listed PIDs plus all their descendants.
descendants() {
    local p c
    for c in $(pgrep -P "$1" 2>/dev/null); do echo "$c"; descendants "$c"; done
}
# Only treat a PID as ours if it is alive and its cmdline contains the px4 binary (bin/px4).
is_our_px4() {
    [ -r "/proc/$1/cmdline" ] && tr '\0' ' ' < "/proc/$1/cmdline" 2>/dev/null | grep -q 'bin/px4'
}
targets=""
while read -r inst pid; do
    [ -z "${pid:-}" ] && continue
    kill -0 "$pid" 2>/dev/null || { echo "stop_sitl: instance $inst pid $pid already stopped"; continue; }
    if ! is_our_px4 "$pid"; then
        echo "stop_sitl: note: pid $pid (instance $inst) is not a px4 process; stale entry, leaving it alone"
        continue
    fi
    targets="$targets $pid $(descendants "$pid")"
    echo "stop_sitl: stopping instance $inst pid $pid"
done < "$PID_FILE"

if [ -n "${targets// /}" ]; then
    kill -TERM $targets 2>/dev/null
    for _ in $(seq 1 50); do           # up to 5 s graceful
        left=""; for p in $targets; do kill -0 "$p" 2>/dev/null && left="$left $p"; done
        [ -z "$left" ] && break
        sleep 0.1
    done
    if [ -n "$left" ]; then
        echo "stop_sitl: forcing (SIGKILL):$left"
        kill -KILL $left 2>/dev/null
        sleep 0.5
    fi
    left=""; for p in $targets; do kill -0 "$p" 2>/dev/null && left="$left $p"; done
    if [ -n "$left" ]; then
        echo "stop_sitl: ERROR: still alive:$left" >&2
        exit 1
    fi
fi

rm -f "$PID_FILE"
echo "stop_sitl: all SITL instances stopped"
exit 0
