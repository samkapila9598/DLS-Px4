# px4_flocking — shared contract (approved by the user; all agents must follow it exactly)

## Goal
External Python leader/follower flight of two PX4 SITL multicopters. Simulation only.
**Never modify anything inside the PX4 source tree** (`~/Desktop/DLS-Px4/PX4-Autopilot`). Read-only use of its build output is fine.

## Paths
- ROOT = `/home/om/Desktop/DLS-Px4/px4_flocking` (do NOT create files in the home folder `~` — user requirement)
- Python venv (already created, `mavsdk-grpc==4.6.0` installed, includes bundled `mavsdk_server`): `ROOT/venv`. Use `ROOT/venv/bin/python`. Do not install anything else without asking the lead.
- PX4 build (already built, do not rebuild unless missing): `/home/om/Desktop/DLS-Px4/PX4-Autopilot/build/px4_sitl_default` (binary `bin/px4`, startup files `etc/`)
- Import MAVSDK as: `from mavsdk_grpc import System` (classic async MAVSDK-Python API; the new `mavsdk` 4.x package has a different API — do not use it).

## Files and owners
| File | Owner |
|---|---|
| `start_sitl.sh`, `stop_sitl.sh` | Simulator agent |
| `leader_follower.py`, `requirements.txt` | Flight code agent |
| `test_flight.py` | Test agent |
| `README.md` | Flight code agent writes it; Simulator agent appends a "SITL" section |
| `sitl/instance_0/`, `sitl/instance_1/`, `sitl/pids` | runtime, created by start_sitl.sh |
| `runs/*.csv` | flight logs |

## Simulator
PX4 SIH (built-in physics, no Gazebo), model `sihsim_quadx`, two instances started as `px4 -i N -d <build>/etc` with working dir `ROOT/sitl/instance_N`, env `PX4_SIM_MODEL=sihsim_quadx`.

| Role | Instance | MAV_SYS_ID | MAVLink offboard UDP (PX4 sends to) | mavsdk_server gRPC port | Spawn |
|---|---|---|---|---|---|
| Leader | 0 | 1 | 14540 | 50051 | lat 47.397742, lon 8.545594 |
| Follower | 1 | 2 | 14541 | 50052 | 5 m east of leader: lat 47.397742, lon 8.545660 |

- PX4's posix rcS sets `MAV_SYS_ID=instance+1` and offboard remote port `14540+instance` automatically.
- Spawn location is set without code changes via env vars read by rcS: `PX4_PARAM_SIH_LOC_LAT0`, `PX4_PARAM_SIH_LOC_LON0` (rcS line ~248 "Allow overriding parameters via env variables").
- An instance is ready when `ROOT/sitl/instance_N/px4.log` contains `Ready for takeoff`.
- `start_sitl.sh` writes PIDs to `ROOT/sitl/pids`; `stop_sitl.sh` kills only those PIDs (never `pkill px4` broadly).
- MAVSDK connection strings: leader `udpin://0.0.0.0:14540`, follower `udpin://0.0.0.0:14541`;
  `System(port=50051)` / `System(port=50052)` so each drone has its own mavsdk_server.

## leader_follower.py CLI
| Option | Default | Meaning |
|---|---|---|
| `--north`, `--east` | 50, 0 | point B relative to point A (leader takeoff position), metres |
| `--alt` | 10 | takeoff/cruise altitude above home, m |
| `--speed` | 3 | leader cruise speed, m/s |
| `--offset-back`, `--offset-right` | 5, 5 | follower slot relative to leader heading, m |
| `--hold-time` | 10 | hold at B, s |
| `--rate` | 20 | offboard setpoint rate, Hz (must be >= 10) |
| `--min-sep` | 2.0 | proximity limit, m |
| `--stale-timeout` | 1.0 | leader data age limit, s |
| `--csv` | `runs/flight_<YYYYmmdd_HHMMSS>.csv` | output CSV |
| `--test-leader-loss T,D` | off | at T s after cruise starts, the follower's view of leader data is frozen for D s (injected fault, PX4 link untouched) |

Exit code 0 when the full sequence completes (both landed and disarmed), 1 on abort/error.

## Behaviour
1. Connect both drones, wait for global position OK + home OK on both, arm both, take off to `--alt`.
2. Both switch to offboard (send setpoints before `offboard.start()`).
3. Leader: offboard, setpoint moves from A toward B at `--speed` with velocity feed-forward, until B; then holds B.
4. Follower: target = leader's live global position shifted `--offset-back` behind and `--offset-right` to the right of the leader heading; converted into the follower's own local NED frame from global positions (different local origins); leader velocity used as feed-forward; sent at `--rate`.
5. Heading = atan2(leader ve, leader vn) when leader horizontal speed > 0.5 m/s, else keep last heading (initially direction A->B).
6. Hold at B for `--hold-time` s, then land both and wait until both disarmed.
7. Safety: separation (3D) < `--min-sep` -> both hold position (`hold_proximity`), sequence aborts and both land.
   Leader data age > `--stale-timeout` -> follower holds its current position (`hold_stale`) until fresh data returns.
   Ctrl+C or any exception -> land both (best effort), exit 1.

## Pure functions in leader_follower.py (importable without side effects; test agent may unit-test them)
- `offset_latlon(lat, lon, north_m, east_m) -> (lat, lon)`
- `ned_offset(lat1, lon1, lat2, lon2) -> (north_m, east_m)`  (position 2 relative to position 1)
- `follower_target(leader_lat, leader_lon, heading_rad, back_m, right_m) -> (lat, lon)`
  (heading 0 = north, pi/2 = east; "right" of north-facing = east)
Module must be importable (`if __name__ == "__main__":` guard).

## CSV (one row every 0.05 s, header row exactly)
```
t,phase,follower_mode,leader_lat,leader_lon,leader_alt,leader_vn,leader_ve,follower_lat,follower_lon,follower_alt,follower_vn,follower_ve,target_lat,target_lon,separation_m,follower_error_m,leader_age_s,leader_dist_to_b_m,leader_in_air,follower_in_air,leader_armed,follower_armed
```
- `t` seconds since script start; `*_alt` relative altitude above own home (m)
- `phase` in {preflight, takeoff, cruise, hold, land, landed, abort}; `cruise` = leader moving A->B; `hold` = the hold at B
- `follower_mode` in {follow, hold_stale, hold_proximity}
- `separation_m` 3D distance between drones; `follower_error_m` horizontal distance follower -> target
- `leader_age_s` age of the leader data as seen by the follower logic (includes injected loss)
- booleans written as `1`/`0`; empty target fields allowed before targets exist

## test_flight.py
`test_flight.py --csv FILE [--expect-leader-loss] [--north 50 --east 0]`
Prints each criterion PASS/FAIL with the measured value; exit non-zero on any failure.
- both reach B: during `hold`, final leader_dist_to_b_m < 1.5 and follower_error_m < 1.5
- both landed: final row leader/follower in_air = 0 and armed = 0
- min separation_m >= 2.0 over the whole file
- mean follower_error_m during `cruise` < 1.5 (rows with follower_mode == follow only)
- with `--expect-leader-loss`: at least one row has leader_age_s > 1; all those rows are `hold_stale`; follower horizontal speed < 0.5 m/s from 1 s after the loss starts until data resumes; follow mode resumes afterwards
- no `abort` phase in a normal run

## Simulator rule
Only one agent may run PX4 at a time. Always run `stop_sitl.sh` (or kill your own PIDs) when done.

## Contract amendments — round 1 (lead decisions after review)
A1. Empty cells: rows with phase `preflight` may have ANY field empty except `t`, `phase`, `follower_mode`.
    From the first non-preflight row on, every field must be filled except `target_lat`, `target_lon`, `follower_error_m`
    (those three are empty together, or filled together). Point B must be known before phase leaves `preflight`.
A2. Preflight rows with no leader data yet: follower_mode = `hold_stale` is acceptable.
A3. Leader data age handling (replaces early braking): while 0 < age <= --stale-timeout the follower keeps following a
    dead-reckoned leader position (last position + last velocity * age), logged as `follow`, target = that slot.
    When age > --stale-timeout: `hold_stale`, follower brakes and holds its own position; the CSV target_* = the hold point.
    Follow resumes when fresh data returns. No unlabelled holding is allowed (every row whose setpoint is a hold must say
    hold_stale or hold_proximity).
A4. Loss test speed criterion: follower horizontal speed < 0.5 m/s from 2.0 s after the first row with age > timeout
    until data resumes (the follower is moving at cruise speed when the timeout hits and needs time to brake).
    Use --test-leader-loss with D >= 5 s for the run.
A5. Heading: updated only while phase is `cruise` and leader velocity has a positive component along A->B
    (dot > 0) and speed > 0.5 m/s; otherwise keep the last heading. Heading is frozen in `hold`.
A6. Leader setpoint must decelerate smoothly into B (e.g. v = min(speed, sqrt(2*a*dist_remaining)), a ~= 1 m/s^2),
    no velocity step to 0 at B.
A7. The row rule "leader_age_s > stale-timeout => follower_mode == hold_stale" applies in every run (only while
    phase is cruise/hold/takeoff; preflight exempt).
