#!/usr/bin/env bash
# Start two PX4 SIH (sihsim_quadx) SITL instances: leader (instance 0) and follower (instance 1).
# See CONTRACT.md. Does not modify the PX4 source tree.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_BUILD="${PX4_BUILD:-/home/om/Desktop/DLS-Px4/PX4-Autopilot/build/px4_sitl_default}"
SITL_DIR="$ROOT/sitl"
PID_FILE="$SITL_DIR/pids"
READY_TIMEOUT="${READY_TIMEOUT:-60}"

# instance -> spawn (lat lon). Follower is 5 m east of leader.
LAT=(47.397742 47.397742)
LON=(8.545594 8.545660)
ROLE=(leader follower)

die() { echo "start_sitl: ERROR: $*" >&2; exit 1; }

# True only if $1 is alive AND is a PX4 SITL binary (cmdline contains bin/px4). A stale pid file
# (reboot/crash, PID reused by an unrelated process) must neither block a start nor get killed.
is_our_px4() {
    [ -r "/proc/$1/cmdline" ] && tr '\0' ' ' < "/proc/$1/cmdline" 2>/dev/null | grep -q 'bin/px4'
}

# Refuse to start if instances from a previous run are still alive.
if [ -f "$PID_FILE" ]; then
    alive=""
    while read -r inst pid; do
        [ -z "${pid:-}" ] && continue
        if is_our_px4 "$pid"; then
            alive="$alive instance_$inst(pid $pid)"
        elif kill -0 "$pid" 2>/dev/null; then
            echo "start_sitl: note: pid $pid (instance $inst) in $PID_FILE is not a px4 process; ignoring stale entry"
        fi
    done < "$PID_FILE"
    [ -n "$alive" ] && die "SITL already running:$alive. Run ./stop_sitl.sh first."
    rm -f "$PID_FILE"
fi
if [ "${1:-}" = "--check" ]; then
    echo "start_sitl: --check: no running SITL instances from $PID_FILE; would start (nothing started)"
    exit 0
fi

PX4_BIN="$PX4_BUILD/bin/px4"
[ -x "$PX4_BIN" ] || die "PX4 binary not found: $PX4_BIN (set PX4_BUILD)"
[ -d "$PX4_BUILD/etc" ] || die "PX4 etc dir not found: $PX4_BUILD/etc"

# Avoid environment leaking into PX4's startup (px4-rc.sihsim would override SIH_LOC_* from these).
unset PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT PX4_HOME_YAW PX4_SYS_AUTOSTART PX4_SIM_GPS_USED

mkdir -p "$SITL_DIR"
: > "$PID_FILE"

cleanup_on_fail() {
    echo "start_sitl: stopping instances started by this attempt" >&2
    "$ROOT/stop_sitl.sh" >&2 || true
}

T0=$(date +%s.%N)
for i in 0 1; do
    wd="$SITL_DIR/instance_$i"
    # Fresh state every run: drop parameters, dataman, logs, etc. from earlier runs.
    rm -rf "$wd"
    mkdir -p "$wd"
    (
        cd "$wd" || exit 1
        export PX4_SIM_MODEL=sihsim_quadx
        # Read by rcS ("Allow overriding parameters via env variables"), applied after the
        # airframe file and before the SIH simulator starts.
        export PX4_PARAM_SIH_LOC_LAT0="${LAT[$i]}"
        export PX4_PARAM_SIH_LOC_LON0="${LON[$i]}"
        # setsid: own process group so stop_sitl.sh can kill the instance and its children.
        exec setsid "$PX4_BIN" -i "$i" -d "$PX4_BUILD/etc" > "$wd/px4.log" 2>&1 < /dev/null
    ) &
    pid=$!
    echo "$i $pid" >> "$PID_FILE"
    echo "start_sitl: started ${ROLE[$i]} instance $i pid $pid (spawn ${LAT[$i]}, ${LON[$i]})"
done

# Wait until both logs contain "Ready for takeoff".
declare -a READY_AT=("" "")
deadline=$(( $(date +%s) + READY_TIMEOUT ))
while :; do
    all=1
    for i in 0 1; do
        pid=$(awk -v i="$i" '$1==i {print $2}' "$PID_FILE")
        if ! kill -0 "$pid" 2>/dev/null; then
            echo "start_sitl: ERROR: instance $i (pid $pid) exited. Last log lines:" >&2
            tail -n 20 "$SITL_DIR/instance_$i/px4.log" >&2
            cleanup_on_fail; exit 1
        fi
        if [ -z "${READY_AT[$i]}" ]; then
            if grep -q "Ready for takeoff" "$SITL_DIR/instance_$i/px4.log" 2>/dev/null; then
                READY_AT[$i]=$(echo "$(date +%s.%N) - $T0" | bc)
            else
                all=0
            fi
        fi
    done
    [ "$all" = 1 ] && break
    if [ "$(date +%s)" -ge "$deadline" ]; then
        echo "start_sitl: ERROR: timeout (${READY_TIMEOUT}s) waiting for 'Ready for takeoff'" >&2
        for i in 0 1; do echo "--- instance_$i/px4.log (tail) ---" >&2; tail -n 15 "$SITL_DIR/instance_$i/px4.log" >&2; done
        cleanup_on_fail; exit 1
    fi
    sleep 0.5
done

echo
echo "SITL status (PX4_BUILD=$PX4_BUILD)"
printf "%-9s %-4s %-8s %-8s %-10s %-24s %s\n" role inst pid sysid udp spawn ready_after_s
for i in 0 1; do
    pid=$(awk -v i="$i" '$1==i {print $2}' "$PID_FILE")
    printf "%-9s %-4s %-8s %-8s %-10s %-24s %.1f\n" "${ROLE[$i]}" "$i" "$pid" "$((i+1))" "$((14540+i))" \
        "${LAT[$i]},${LON[$i]}" "${READY_AT[$i]}"
done
echo "logs: $SITL_DIR/instance_{0,1}/px4.log   pids: $PID_FILE"
exit 0
