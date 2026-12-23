#!/usr/bin/env bash
# Start PX4 SITL (SIH quadcopter, headless), run fly_test.py, then stop PX4.
# Everything lives inside DLS-Px4; nothing in $HOME is used.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
VENV="$ROOT/px4-venv"
ROOTFS="$ROOT/PX4-Autopilot/build/px4_sitl_default/rootfs"

if [ ! -x "$ROOTFS/../bin/px4" ]; then
  echo "Building PX4 SITL ..."
  (cd "$ROOT/PX4-Autopilot" && VIRTUAL_ENV="$VENV" PATH="$VENV/bin:$PATH" \
    CMAKE_ARGS="-DPython3_EXECUTABLE=$VENV/bin/python3 -DPYTHON_EXECUTABLE=$VENV/bin/python3" \
    make px4_sitl) || exit 1
fi

echo "Starting PX4 SITL (log: $HERE/px4_sitl.log) ..."
(cd "$ROOTFS" && PX4_SIM_MODEL=sihsim_quadx PX4_SIMULATOR=sihsim ../bin/px4 -d \
  < /dev/null > "$HERE/px4_sitl.log" 2>&1) &
PX4_PID=$!
trap 'pkill -P $PX4_PID 2>/dev/null; kill $PX4_PID 2>/dev/null' EXIT

for _ in $(seq 60); do
  grep -q "Ready for takeoff" "$HERE/px4_sitl.log" 2>/dev/null && break
  sleep 1
done

"$VENV/bin/python" "$HERE/fly_test.py" 2>&1 | tee "$HERE/flight_output.log"
status=${PIPESTATUS[0]}

echo; echo "===== PX4 console ====="
cat "$HERE/px4_sitl.log"
exit $status
