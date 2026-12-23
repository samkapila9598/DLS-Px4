# px4_flocking — PX4 SITL leader/follower

Two simulated PX4 multicopters (SIH, no Gazebo) fly a leader/follower pattern driven by an
external Python script over MAVSDK. **Simulation only.** Nothing in the PX4 source tree is modified.

- The **leader** takes off at point A, flies to point B (default 50 m north) at 3 m/s in offboard mode
  (moving position setpoint + velocity feed-forward), and holds at B.
- The **follower** keeps a slot 5 m behind and 5 m to the right of the leader's heading, using the
  leader's *live* global position and velocity, sending offboard setpoints at 20 Hz.
- Both hold at B for 10 s, then land and disarm. Every run writes a 20 Hz CSV log to `runs/`.

## Files

| File | Purpose |
|---|---|
| `start_sitl.sh` / `stop_sitl.sh` | start / stop the two PX4 SIH instances (see "SITL" below) |
| `leader_follower.py` | the flight script |
| `test_flight.py` | checks a flight CSV against the acceptance criteria |
| `requirements.txt` | pinned Python dependencies |
| `CONTRACT.md` | interface contract (ports, CLI, CSV, behaviour) |
| `runs/` | flight CSV logs |

## Setup

The venv already exists in `venv/` (MAVSDK-Python `mavsdk-grpc==4.6.0`, which bundles `mavsdk_server`).
To recreate it:

```bash
cd /home/om/Desktop/DLS-Px4/px4_flocking
python3 -m venv venv
venv/bin/pip install -r requirements.txt
```

The script imports MAVSDK as `from mavsdk_grpc import System` (classic async API).

## Running

```bash
cd /home/om/Desktop/DLS-Px4/px4_flocking
./start_sitl.sh                                   # two PX4 instances, waits until ready
venv/bin/python leader_follower.py                # full flight, CSV in runs/flight_<timestamp>.csv
venv/bin/python test_flight.py --csv runs/flight_<timestamp>.csv
./stop_sitl.sh

# injected leader-loss test: 5 s into the cruise, freeze the leader data for 5 s
# (D must be >= 5 s, and T+D+~4 s must fit in the ~19.5 s cruise, so T <= ~8 with D=5)
venv/bin/python leader_follower.py --test-leader-loss 5,5 --csv runs/loss.csv
# evaluate a leader-loss run
venv/bin/python test_flight.py --csv runs/<file>.csv --expect-leader-loss

# offline unit test of the pure geometry functions (no simulator needed)
venv/bin/python test_flight.py --unit
```

If `leader_follower.py` is killed with SIGKILL (`kill -9`) it cannot clean up, and its two `mavsdk_server`
child processes (gRPC ports 50051/50052) may keep running and block the next run. Find and stop them with:

```bash
pgrep -af mavsdk_server        # list them (PID + command line)
kill <PID>                     # stop the ones listed
```

Restart the SITL (`./stop_sitl.sh && ./start_sitl.sh`) between flights so both drones start on the ground
at their spawn points. Exit code of `leader_follower.py`: 0 = full sequence done (both landed and
disarmed), 1 = abort / error / Ctrl+C, 2 = bad command line.

## Command-line options

| Option | Default | Meaning |
|---|---|---|
| `--north`, `--east` | 50, 0 | point B relative to point A (leader takeoff position), m |
| `--alt` | 10 | takeoff / cruise altitude above home, m |
| `--speed` | 3 | leader cruise speed, m/s |
| `--offset-back`, `--offset-right` | 5, 5 | follower slot relative to the leader heading, m |
| `--hold-time` | 10 | hold at B, s |
| `--rate` | 20 | offboard setpoint rate, Hz (must be >= 10) |
| `--min-sep` | 2.0 | proximity limit (3D), m |
| `--stale-timeout` | 1.0 | leader data age limit, s |
| `--csv` | `runs/flight_<YYYYmmdd_HHMMSS>.csv` | output CSV (default is under this folder's `runs/`) |
| `--test-leader-loss T,D` | off | T s after cruise starts, freeze the follower's view of the leader data for D s (injected fault; PX4 link untouched) |

## How it works

**Connections.** One `System` per drone, each with its own `mavsdk_server`: leader `System(port=50051)` on
`udpin://0.0.0.0:14540` (MAV_SYS_ID 1), follower `System(port=50052)` on `udpin://0.0.0.0:14541`
(MAV_SYS_ID 2). Position, velocity and local-position telemetry are requested at 25 Hz. Every telemetry
message is stamped with the local monotonic time at which it was received.

**Sequence.** `preflight` (connect, wait for `is_global_position_ok` and `is_home_position_ok`) →
`takeoff` (arm, take off to `--alt`, stream setpoints, start offboard on both, let the follower settle
into its slot) → `cruise` (leader A→B) → `hold` (`--hold-time` s at B) → `land` → `landed` (both disarmed).

**Leader.** The leader's position setpoint moves along A→B (starting at the takeoff point A in its own local
frame) with a trapezoidal speed profile, `v = min(--speed, v_prev + a*dt, sqrt(2*a*remaining))`, a = 1 m/s²:
it ramps up, cruises at `--speed`, and decelerates smoothly into B. The velocity feed-forward
`v * unit(A→B)` follows the same profile (no velocity step at B). `hold` starts when the setpoint has reached
B and the leader is within 1 m of B.

**Follower.** Each control tick (`--rate` Hz):
1. Take the leader sample (global lat/lon + NED velocity) and its age = now − receive time. The age is
   computed once per tick and decides the follower mode (`follow` if age <= `--stale-timeout`).
2. Heading = `atan2(ve, vn)` of the leader, updated only during `cruise` while the leader's speed is
   > 0.5 m/s and its velocity points along A→B (positive dot product); otherwise the last heading is kept
   (initially the direction A→B). The heading is frozen during `hold`, so an overshoot at B cannot swing
   the slot around.
3. Dead-reckon the leader to now (`position + velocity * age`), then
   target = `follower_target(lat, lon, heading, back, right)` — a **global** point.
4. Convert the target into the follower's **own local NED frame**: `ned_offset(origin, target)`, where
   `origin` is the follower EKF's global origin (`telemetry.get_gps_global_origin()`, cross-checked against
   the origin derived from paired global + local samples on the ground). The two PX4 instances have
   different local origins, so leader local coordinates are never used for the follower.
5. Send `set_position_velocity_ned(target, leader velocity as feed-forward)`. The commanded position error is
   clamped to 6 m to limit catch-up speed after a hold.

The geometry uses a local tangent-plane approximation with R = 6371000 m, the same constant PX4 uses for
its own local↔global projection.

## Safety behaviour

| Condition | Reaction |
|---|---|
| 3D separation < `--min-sep` | both drones brake and hold (`follower_mode = hold_proximity`, `phase = abort`) for 2 s, then both land; exit 1 |
| leader data age > `--stale-timeout` | follower brakes and holds its current position (`hold_stale`) until fresh leader data returns, then resumes `follow`; the leader continues |
| either drone leaves OFFBOARD during the control loop (e.g. a PX4 failsafe) | abort → land both, exit 1 |
| Ctrl+C / SIGTERM / any exception / timeout | land both (best effort), wait for disarm, exit 1 (a second Ctrl+C gives up waiting) |
| own telemetry of either drone older than 2 s while in offboard | treated as an error → land both, exit 1 |

Details:
- Staleness is measured from when each leader sample was *received* (the older of the position and
  velocity messages). With `--test-leader-loss`, the frozen sample keeps its original receive time, so its
  age grows exactly like on a real link outage.
- While 0 < age <= `--stale-timeout` the follower keeps following the dead-reckoned leader position
  (logged as `follow`, target = that slot). When age > `--stale-timeout` it switches to `hold_stale`: brake
  (setpoint = its own position, zero velocity) until slower than 0.3 m/s, then latch that position;
  `target_*` in the CSV is the hold point. No hold is ever logged as `follow`.
- The `--test-leader-loss` fault only freezes the follower's *view* of the leader. A **real** loss of the
  leader link longer than 2 s also trips the own-telemetry check for the leader, so the whole flight aborts
  and both drones land (the leader is no longer observable, so it is not safe to continue).
- On any land request the script sends `land()` to every connected drone that is armed, whose armed state is
  unknown, or for which arming was attempted (harmless on the ground). A failure before takeoff keeps the
  phase at `preflight` (nothing was armed).
- The proximity check uses the real telemetry of both drones (the injected fault only affects the
  follower's view of the leader).
- Leader age and follower mode are decided together, once per control tick, and logged together, so a
  CSV row with `leader_age_s > --stale-timeout` always has `follower_mode = hold_stale`.

## CSV log

One row every 0.05 s from script start to exit, header:

```
t,phase,follower_mode,leader_lat,leader_lon,leader_alt,leader_vn,leader_ve,follower_lat,follower_lon,follower_alt,follower_vn,follower_ve,target_lat,target_lon,separation_m,follower_error_m,leader_age_s,leader_dist_to_b_m,leader_in_air,follower_in_air,leader_armed,follower_armed
```

| Column | Meaning |
|---|---|
| `t` | seconds since script start |
| (empty cells) | only in `preflight` rows; from `takeoff` on every cell is filled except `target_lat`, `target_lon`, `follower_error_m`, which are empty together or filled together |
| `phase` | `preflight`, `takeoff`, `cruise` (leader moving A→B), `hold` (at B), `land`, `landed`, `abort` |
| `follower_mode` | `follow`, `hold_stale`, `hold_proximity` |
| `leader_lat/lon`, `follower_lat/lon` | global position, deg |
| `leader_alt`, `follower_alt` | altitude relative to each drone's own home, m |
| `*_vn`, `*_ve` | NED velocity north / east, m/s |
| `target_lat/lon` | follower's current target (slot, or hold point); empty before the first target |
| `separation_m` | 3D distance between the drones, m |
| `follower_error_m` | horizontal distance follower → target, m (filled whenever the target is) |
| `leader_age_s` | age of the leader data as seen by the follower logic (includes injected loss), s |
| `leader_dist_to_b_m` | horizontal distance leader → B, m |
| `leader_in_air`, `follower_in_air`, `leader_armed`, `follower_armed` | `1` / `0` |

Empty cells mean "not known yet" (only possible in `preflight` rows, e.g. before the first telemetry message).


## SITL

Two PX4 SIH (`sihsim_quadx`, built-in physics, no Gazebo) instances, started from the existing
PX4 build without changing the PX4 source tree.

```bash
./start_sitl.sh          # starts both, waits (<=60 s, READY_TIMEOUT) for "Ready for takeoff", prints status
./stop_sitl.sh           # stops only the PIDs in sitl/pids (and their children), removes sitl/pids
PX4_BUILD=/path/to/build/px4_sitl_default ./start_sitl.sh   # override build dir
```

| Role | Instance | MAV_SYS_ID | MAVSDK URL | gRPC port | Spawn (SIH_LOC_LAT0/LON0) |
|---|---|---|---|---|---|
| Leader | 0 | 1 | `udpin://0.0.0.0:14540` | 50051 | 47.397742, 8.545594 |
| Follower | 1 | 2 | `udpin://0.0.0.0:14541` | 50052 | 47.397742, 8.545660 (~5 m east) |

- Each instance runs `px4 -i N -d <build>/etc` in `sitl/instance_N/` with `PX4_SIM_MODEL=sihsim_quadx`;
  output goes to `sitl/instance_N/px4.log`. `sitl/pids` holds one line per instance: `<instance> <pid>`.
- Every start wipes `sitl/instance_N/` (parameters, dataman, PX4 logs) so no state leaks between runs.
- `start_sitl.sh` refuses to start (exit 1) if PIDs in `sitl/pids` are still alive px4 processes; on any start
  failure it stops what it started and exits non-zero. `./start_sitl.sh --check` only runs that check (starts nothing).
- Both scripts treat a PID as ours only if `/proc/<pid>/cmdline` contains `bin/px4`; other live PIDs (stale pid
  file after reboot/crash, PID reuse) are reported as stale, left alone, and the pid file is cleaned.
- Spawn offset: `PX4_PARAM_SIH_LOC_LAT0/LON0` env vars. The posix `rcS` applies `PX4_PARAM_*` after the
  airframe file (`10040_sihsim_quadx` does not touch `SIH_LOC_*`) and before `px4-rc.sihsim` starts
  `simulator_sih`. `PX4_HOME_LAT/LON/ALT/YAW` are unset by the script because `px4-rc.sihsim` would
  override with them.
- Quick link check (does not arm): `venv/bin/python sitl/check_link.py` prints sys ids, homes and spacing.
- Notes: SIH lat/lon params are float32, so homes are quantised (~0.4 m in latitude); measured home spacing
  was 4.95–4.98 m east. Both instances report "Ready for takeoff" ~4 s after start; via MAVSDK, global
  position + home OK ~3.5–4.2 s after connecting. Home absolute altitude ~489.4 m.
