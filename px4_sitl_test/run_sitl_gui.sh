#!/usr/bin/env bash
# Visual SITL test: opens QGroundControl (if not already open), starts PX4 SITL (SIH quad),
# waits so QGC can connect, flies fly_test.py, then keeps PX4 running for KEEP_SECONDS
# so you can look around in QGC. Ctrl+C stops PX4 early. QGC stays open.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
VENV="$ROOT/px4-venv"
ROOTFS="$ROOT/PX4-Autopilot/build/px4_sitl_default/rootfs"
KEEP_SECONDS="${KEEP_SECONDS:-60}"

if ! pgrep -f QGroundControl >/dev/null; then
  echo "Opening QGroundControl ..."
  setsid "$ROOT/tools/run_qgc.sh" > "$HERE/qgc.log" 2>&1 < /dev/null &
  sleep 8
fi

pgrep -f "px4_sitl_default/bin/px4" >/dev/null && { echo "PX4 SITL already running - stop it first"; exit 1; }

echo "Starting PX4 SITL (log: $HERE/px4_sitl.log) ..."
(cd "$ROOTFS" && PX4_SIM_MODEL=sihsim_quadx PX4_SIMULATOR=sihsim ../bin/px4 -d \
  < /dev/null > "$HERE/px4_sitl.log" 2>&1) &
PX4_PID=$!
trap 'echo "Stopping PX4 SITL"; pkill -P $PX4_PID 2>/dev/null; kill $PX4_PID 2>/dev/null' EXIT

for _ in $(seq 60); do
  grep -q "Ready for takeoff" "$HERE/px4_sitl.log" 2>/dev/null && break
  sleep 1
done
echo "PX4 ready - giving QGroundControl 10 s to connect ..."
sleep 10

"$VENV/bin/python" "$HERE/fly_test.py" 2>&1 | tee "$HERE/flight_output.log"
status=${PIPESTATUS[0]}

echo "Flight finished (exit $status). PX4 stays up for $KEEP_SECONDS s so you can inspect it in QGC."
sleep "$KEEP_SECONDS"
exit $status
