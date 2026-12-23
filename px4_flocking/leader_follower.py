#!/usr/bin/env python3
"""Leader/follower flight of two PX4 SITL multicopters (simulation only).

The leader takes off at point A, flies to point B in offboard mode (moving
position setpoint plus velocity feed-forward) and holds there.  The follower
tracks a slot ``--offset-back`` metres behind and ``--offset-right`` metres to
the right of the leader's heading, using the leader's live global position and
velocity.  The slot is computed in global coordinates and converted into the
follower's own local NED frame (each PX4 instance has its own local origin).

See README.md and CONTRACT.md for the full description.  This module can be
imported without side effects; the flight only runs under ``__main__``.
"""

import argparse
import asyncio
import csv
import math
import os
import signal
import sys
import time
import traceback
from dataclasses import dataclass
from datetime import datetime

try:  # guarded so the pure functions stay importable without MAVSDK
    from mavsdk_grpc import System
    from mavsdk_grpc.offboard import PositionNedYaw, VelocityNedYaw
    from mavsdk_grpc.telemetry import FlightMode
except ImportError:  # pragma: no cover - only outside the venv
    System = None
    PositionNedYaw = VelocityNedYaw = FlightMode = None


# ---------------------------------------------------------------------------
# Pure geodesy helpers (local tangent plane; accurate to mm over the
# few-hundred-metre distances used here)
# ---------------------------------------------------------------------------

EARTH_RADIUS_M = 6371000.0  # same as PX4 CONSTANTS_RADIUS_OF_EARTH (lib/geo), so the
                            # global<->local conversion matches PX4's own projection


def offset_latlon(lat, lon, north_m, east_m):
    """Return (lat, lon) of the point north_m / east_m metres from (lat, lon)."""
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


def ned_offset(lat1, lon1, lat2, lon2):
    """Return (north_m, east_m) of position 2 relative to position 1."""
    north = math.radians(lat2 - lat1) * EARTH_RADIUS_M
    east = math.radians(lon2 - lon1) * EARTH_RADIUS_M * math.cos(math.radians(lat1))
    return north, east


def follower_target(leader_lat, leader_lon, heading_rad, back_m, right_m):
    """Return (lat, lon) of the follower slot.

    The slot is ``back_m`` behind and ``right_m`` to the right of a leader at
    (leader_lat, leader_lon) flying with heading ``heading_rad`` (0 = north,
    pi/2 = east; "right" of a north-facing leader is east).
    """
    c, s = math.cos(heading_rad), math.sin(heading_rad)
    # forward unit = (c, s), right unit = (-s, c) in (north, east)
    north = -back_m * c - right_m * s
    east = -back_m * s + right_m * c
    return offset_latlon(leader_lat, leader_lon, north, east)


def horizontal_distance(lat1, lon1, lat2, lon2):
    n, e = ned_offset(lat1, lon1, lat2, lon2)
    return math.hypot(n, e)


# ---------------------------------------------------------------------------
# Runtime constants
# ---------------------------------------------------------------------------

ROOT = os.path.dirname(os.path.abspath(__file__))
LEADER_CFG = dict(name="leader", port=50051, url="udpin://0.0.0.0:14540")
FOLLOWER_CFG = dict(name="follower", port=50052, url="udpin://0.0.0.0:14541")

CSV_HEADER = [
    "t", "phase", "follower_mode",
    "leader_lat", "leader_lon", "leader_alt", "leader_vn", "leader_ve",
    "follower_lat", "follower_lon", "follower_alt", "follower_vn", "follower_ve",
    "target_lat", "target_lon", "separation_m", "follower_error_m",
    "leader_age_s", "leader_dist_to_b_m",
    "leader_in_air", "follower_in_air", "leader_armed", "follower_armed",
]
CSV_PERIOD_S = 0.05

TELEMETRY_RATE_HZ = 25.0
HEADING_MIN_SPEED = 0.5        # m/s, below this the heading is kept
HOLD_LATCH_SPEED = 0.3         # m/s, brake until slower than this, then latch position
MAX_FOLLOW_STEP_M = 6.0        # clamp of the follower position error sent to PX4
OWN_DATA_TIMEOUT_S = 2.0       # own telemetry older than this during offboard -> error
SETTLE_ERROR_M = 1.0
SETTLE_TIME_S = 1.0
SETTLE_TIMEOUT_S = 20.0
ARRIVE_RADIUS_M = 1.0
ARRIVE_TIMEOUT_S = 15.0
PROXIMITY_HOLD_S = 2.0
LEADER_ACCEL = 1.0             # m/s^2, leader setpoint acceleration / deceleration into B
OFFBOARD_CONFIRM_TIMEOUT_S = 3.0


async def run_both(*coros):
    """Run coroutines concurrently; if one fails the others are cancelled (TaskGroup).

    A single failure is re-raised as itself (not wrapped in an ExceptionGroup).
    """
    try:
        async with asyncio.TaskGroup() as tg:
            tasks = [tg.create_task(c) for c in coros]
    except BaseExceptionGroup as eg:
        if len(eg.exceptions) == 1:
            raise eg.exceptions[0]
        raise
    return [t.result() for t in tasks]


class AbortFlight(Exception):
    """Raised to abort the sequence (safety trigger); both drones then land."""


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


# ---------------------------------------------------------------------------
# Drone wrapper: telemetry cache with receive timestamps
# ---------------------------------------------------------------------------

@dataclass
class LeaderSample:
    lat: float
    lon: float
    abs_alt: float
    rel_alt: float
    vn: float
    ve: float
    vd: float
    t: float  # monotonic receive time (older of the position / velocity messages)


class Drone:
    def __init__(self, name, port, url):
        self.name = name
        self.port = port
        self.url = url
        self.system = None
        self.tasks = []
        # telemetry cache (None until first message); t_* = time.monotonic() at receipt
        self.lat = self.lon = self.abs_alt = self.rel_alt = None
        self.t_pos = None
        self.vn = self.ve = self.vd = None
        self.t_vel = None
        self.local_n = self.local_e = self.local_d = None
        self.t_local = None
        self.in_air = None
        self.armed = None
        self.health = None
        self.flight_mode = None
        self.arm_attempted = False
        self.origin = None  # (lat, lon) of this PX4 instance's local NED origin
        self.ground_n = self.ground_e = self.ground_d = None  # local pos on the ground

    # -- connection ---------------------------------------------------------
    async def connect(self, timeout=60.0):
        if System is None:
            raise RuntimeError("mavsdk_grpc is not importable; use the project venv")
        self.system = System(port=self.port)
        log(f"{self.name}: starting mavsdk_server on gRPC port {self.port}, {self.url}")
        await self.system.connect(system_address=self.url)

        async def wait_connected():
            async for st in self.system.core.connection_state():
                if st.is_connected:
                    return
        await asyncio.wait_for(wait_connected(), timeout)
        log(f"{self.name}: connected")
        for setter in ("set_rate_position", "set_rate_velocity_ned",
                       "set_rate_position_velocity_ned"):
            try:
                await asyncio.wait_for(
                    getattr(self.system.telemetry, setter)(TELEMETRY_RATE_HZ), 5.0)
            except Exception as exc:  # rate request is best effort
                log(f"{self.name}: {setter} failed ({exc!r}), continuing")
        self._start_streams()

    def _start_streams(self):
        tel = self.system.telemetry
        self.tasks = [
            asyncio.create_task(self._stream(tel.position, self._on_position)),
            asyncio.create_task(self._stream(tel.velocity_ned, self._on_velocity)),
            asyncio.create_task(self._stream(tel.position_velocity_ned, self._on_local)),
            asyncio.create_task(self._stream(tel.in_air, self._on_in_air)),
            asyncio.create_task(self._stream(tel.armed, self._on_armed)),
            asyncio.create_task(self._stream(tel.health, self._on_health)),
            asyncio.create_task(self._stream(tel.flight_mode, self._on_flight_mode)),
        ]

    async def _stream(self, subscribe, handler):
        try:
            async for msg in subscribe():
                handler(msg)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            log(f"{self.name}: telemetry stream {subscribe.__name__} ended: {exc!r}")

    def _on_position(self, p):
        self.lat, self.lon = p.latitude_deg, p.longitude_deg
        self.abs_alt, self.rel_alt = p.absolute_altitude_m, p.relative_altitude_m
        self.t_pos = time.monotonic()

    def _on_velocity(self, v):
        self.vn, self.ve, self.vd = v.north_m_s, v.east_m_s, v.down_m_s
        self.t_vel = time.monotonic()

    def _on_local(self, pv):
        self.local_n, self.local_e, self.local_d = (
            pv.position.north_m, pv.position.east_m, pv.position.down_m)
        self.t_local = time.monotonic()

    def _on_in_air(self, v):
        self.in_air = bool(v)

    def _on_armed(self, v):
        self.armed = bool(v)

    def _on_health(self, h):
        self.health = h

    def _on_flight_mode(self, m):
        self.flight_mode = m

    async def close(self):
        for t in self.tasks:
            t.cancel()
        for t in self.tasks:
            try:
                await t
            except BaseException:
                pass
        self.tasks = []

    # -- derived values -----------------------------------------------------
    def has_position(self):
        return self.t_pos is not None and self.t_vel is not None

    def sample(self):
        if not self.has_position():
            return None
        return LeaderSample(self.lat, self.lon, self.abs_alt, self.rel_alt,
                            self.vn, self.ve, self.vd, min(self.t_pos, self.t_vel))

    def horizontal_speed(self):
        if self.vn is None:
            return float("inf")
        return math.hypot(self.vn, self.ve)

    def own_data_age(self, now):
        ts = [self.t_pos, self.t_vel, self.t_local]
        if any(t is None for t in ts):
            return float("inf")
        return now - min(ts)

    def local_from_global(self, lat, lon):
        """Convert a global (lat, lon) into this drone's local NED (north, east)."""
        return ned_offset(self.origin[0], self.origin[1], lat, lon)

    # -- preflight ------------------------------------------------------------
    async def wait_ready(self, timeout=120.0):
        t0 = time.monotonic()
        while True:
            h = self.health
            if (h is not None and h.is_global_position_ok and h.is_home_position_ok
                    and self.has_position() and self.t_local is not None
                    and self.armed is not None and self.in_air is not None):
                break
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(f"{self.name}: no good global position/home within {timeout:.0f} s")
            await asyncio.sleep(0.2)
        log(f"{self.name}: global position and home OK")
        await self._determine_origin()

    async def _determine_origin(self):
        # Origin derived from paired global + local samples while stationary on the ground
        lats, lons, gn, ge, gd = [], [], [], [], []
        for _ in range(10):
            lat0, lon0 = offset_latlon(self.lat, self.lon, -self.local_n, -self.local_e)
            lats.append(lat0)
            lons.append(lon0)
            gn.append(self.local_n)
            ge.append(self.local_e)
            gd.append(self.local_d)
            await asyncio.sleep(0.05)
        derived = (sum(lats) / len(lats), sum(lons) / len(lons))
        self.ground_n, self.ground_e, self.ground_d = (
            sum(gn) / len(gn), sum(ge) / len(ge), sum(gd) / len(gd))
        try:
            o = await asyncio.wait_for(self.system.telemetry.get_gps_global_origin(), 5.0)
            reported = (o.latitude_deg, o.longitude_deg)
            dn, de = ned_offset(reported[0], reported[1], derived[0], derived[1])
            mismatch = math.hypot(dn, de)
            if mismatch < 1.0:
                self.origin = reported
                log(f"{self.name}: EKF origin {reported[0]:.7f},{reported[1]:.7f} "
                    f"(derived origin agrees within {mismatch:.3f} m)")
                return
            log(f"{self.name}: reported origin differs {mismatch:.2f} m from derived; using derived")
        except Exception as exc:
            log(f"{self.name}: get_gps_global_origin failed ({exc!r}); using derived origin")
        self.origin = derived
        log(f"{self.name}: local origin {derived[0]:.7f},{derived[1]:.7f} (derived)")

    async def arm_and_takeoff(self, alt):
        await self.system.action.set_takeoff_altitude(alt)
        last = None
        for attempt in range(10):
            try:
                self.arm_attempted = True
                await self.system.action.arm()
                break
            except Exception as exc:
                last = exc
                log(f"{self.name}: arm attempt {attempt + 1} failed: {exc}")
                await asyncio.sleep(1.0)
        else:
            raise RuntimeError(f"{self.name}: could not arm: {last}")
        log(f"{self.name}: armed, taking off to {alt:.1f} m")
        await self.system.action.takeoff()

    async def send(self, north, east, down, vn, ve, vd, yaw_deg):
        await self.system.offboard.set_position_velocity_ned(
            PositionNedYaw(north, east, down, yaw_deg),
            VelocityNedYaw(vn, ve, vd, yaw_deg))


# ---------------------------------------------------------------------------
# Leader data as seen by the follower logic (with optional injected freeze)
# ---------------------------------------------------------------------------

class LeaderView:
    """Latest leader sample; during the injected loss window the sample is frozen.

    A frozen sample keeps its original receive time, so its age keeps growing
    exactly as it would on a real link outage.
    """

    def __init__(self, leader):
        self.leader = leader
        self.window = None  # (start, end) monotonic; freeze active in [start, end)
        self.frozen = None

    def set_window(self, start, end):
        self.window = (start, end)

    def get(self, now):
        if self.window is not None and self.window[0] <= now < self.window[1]:
            if self.frozen is None:
                self.frozen = self.leader.sample()
                log(f"TEST: leader data frozen for the follower logic "
                    f"({self.window[1] - self.window[0]:.1f} s)")
            return self.frozen
        if self.frozen is not None:
            self.frozen = None
            log("TEST: leader data unfrozen")
        return self.leader.sample()

    def age(self, now):
        s = self.get(now)
        return float("inf") if s is None else now - s.t


class HoldState:
    """Brake to a stop (setpoint = current position, zero velocity), then latch."""

    def __init__(self):
        self.latched = None

    def reset(self):
        self.latched = None

    def update(self, drone):
        if self.latched is not None:
            return self.latched
        if drone.horizontal_speed() <= HOLD_LATCH_SPEED:
            self.latched = (drone.lat, drone.lon)
            return self.latched
        return (drone.lat, drone.lon)


# ---------------------------------------------------------------------------
# Flight sequence
# ---------------------------------------------------------------------------

class Flight:
    def __init__(self, args):
        self.args = args
        self.t0 = time.monotonic()
        self.leader = Drone(**LEADER_CFG)
        self.follower = Drone(**FOLLOWER_CFG)
        self.view = LeaderView(self.leader)
        self.phase = "preflight"
        self.follower_mode = "follow"
        self.tick_age = None        # leader age used by the last control tick (with mode)
        self.control_active = False
        self.target = None          # follower target (lat, lon) as decided (unclamped)
        self.point_a = None
        self.point_b = None
        self.dist_ab = 0.0
        self.unit_ab = (0.0, 0.0)   # unit vector A->B (north, east)
        self.heading = 0.0
        # leader setpoint progress along A->B
        self.leader_s = 0.0
        self.leader_v = 0.0
        self.leader_last_t = None
        self.follower_hold = HoldState()
        self.leader_hold = HoldState()
        self.proximity = False
        self.csv_file = None
        self.csv_writer = None
        self.csv_path = None

    # -- helpers ------------------------------------------------------------
    def set_phase(self, phase):
        if phase != self.phase:
            log(f"phase: {self.phase} -> {phase}")
            self.phase = phase

    def set_mode(self, mode):
        if mode != self.follower_mode:
            log(f"follower mode: {self.follower_mode} -> {mode}")
            self.follower_mode = mode

    def mode_for_age(self, age):
        if self.proximity:
            return "hold_proximity"
        if age > self.args.stale_timeout:
            return "hold_stale"
        return "follow"

    def separation(self):
        L, F = self.leader, self.follower
        if L.lat is None or F.lat is None:
            return None
        n, e = ned_offset(L.lat, L.lon, F.lat, F.lon)
        return math.sqrt(n * n + e * e + (F.abs_alt - L.abs_alt) ** 2)

    def follower_error(self):
        if self.target is None or self.follower.lat is None:
            return None
        return horizontal_distance(self.follower.lat, self.follower.lon, *self.target)

    def leader_dist_to_b(self):
        if self.point_b is None or self.leader.lat is None:
            return None
        return horizontal_distance(self.leader.lat, self.leader.lon, *self.point_b)

    # -- CSV ----------------------------------------------------------------
    def open_csv(self):
        path = self.args.csv
        if path is None:
            path = os.path.join(ROOT, "runs", f"flight_{datetime.now():%Y%m%d_%H%M%S}.csv")
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.csv_path = path
        self.csv_file = open(path, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(CSV_HEADER)
        log(f"logging to {path}")

    def csv_row(self):
        now = time.monotonic()
        L, F = self.leader, self.follower

        def f(v, nd=3):
            return "" if v is None or math.isinf(v) else f"{v:.{nd}f}"

        def b(v):
            return "" if v is None else ("1" if v else "0")

        if self.control_active and self.tick_age is not None:
            # exactly the age and mode decided together by the last control tick
            age, mode = self.tick_age, self.follower_mode
        else:
            age = self.view.age(now)
            mode = self.mode_for_age(age)
        tgt = self.target
        err = self.follower_error() if tgt else None
        if err is None:
            tgt = None  # target_* and follower_error_m are empty together or filled together
        return [
            f"{now - self.t0:.3f}", self.phase, mode,
            f(L.lat, 8), f(L.lon, 8), f(L.rel_alt), f(L.vn), f(L.ve),
            f(F.lat, 8), f(F.lon, 8), f(F.rel_alt), f(F.vn), f(F.ve),
            f(tgt[0], 8) if tgt else "", f(tgt[1], 8) if tgt else "",
            f(self.separation()), f(err),
            f(age), f(self.leader_dist_to_b()),
            b(L.in_air), b(F.in_air), b(L.armed), b(F.armed),
        ]

    async def csv_loop(self):
        next_t = time.monotonic()
        n = 0
        while True:
            self.csv_writer.writerow(self.csv_row())
            n += 1
            if n % 20 == 0:
                self.csv_file.flush()
            next_t += CSV_PERIOD_S
            await asyncio.sleep(max(0.0, next_t - time.monotonic()))

    async def status_loop(self):
        def fmt(v):
            return "-" if v is None else f"{v:.2f}"
        while True:
            await asyncio.sleep(2.0)
            log(f"status phase={self.phase} mode={self.follower_mode} "
                f"alt L/F={fmt(self.leader.rel_alt)}/{fmt(self.follower.rel_alt)} "
                f"sep={fmt(self.separation())} err={fmt(self.follower_error())} "
                f"dist_to_b={fmt(self.leader_dist_to_b())} "
                f"leader_age={fmt(self.view.age(time.monotonic()))}")

    # -- main sequence ----------------------------------------------------------
    async def mission(self):
        a = self.args
        L, F = self.leader, self.follower
        await run_both(L.connect(), F.connect())
        await run_both(L.wait_ready(), F.wait_ready())

        # A and B are fixed (from real telemetry) before leaving preflight
        self.point_a = (L.lat, L.lon)
        self.point_b = offset_latlon(L.lat, L.lon, a.north, a.east)
        self.dist_ab = math.hypot(a.north, a.east)
        if self.dist_ab > 1e-6:
            self.unit_ab = (a.north / self.dist_ab, a.east / self.dist_ab)
            self.heading = math.atan2(a.east, a.north)
        log(f"A = {self.point_a[0]:.7f},{self.point_a[1]:.7f}  "
            f"B = {self.point_b[0]:.7f},{self.point_b[1]:.7f}  ({self.dist_ab:.1f} m)")
        log(f"initial separation {self.separation():.2f} m")

        self.set_phase("takeoff")
        await run_both(L.arm_and_takeoff(a.alt), F.arm_and_takeoff(a.alt))
        await self.wait_altitude(a.alt)
        await self.start_offboard()
        self.control_active = True
        try:
            await self.control_loop()
        finally:
            self.control_active = False

        self.set_phase("land")
        await self.land_both()
        self.set_phase("landed")

    async def wait_altitude(self, alt, timeout=60.0):
        t0 = time.monotonic()
        while True:
            la, fa = self.leader.rel_alt, self.follower.rel_alt
            if la is not None and fa is not None and la >= alt - 0.5 and fa >= alt - 0.5:
                log(f"both at altitude (leader {la:.2f} m, follower {fa:.2f} m)")
                return
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(f"takeoff timeout (leader {la}, follower {fa})")
            await asyncio.sleep(0.1)

    async def start_offboard(self):
        a = self.args
        L, F = self.leader, self.follower
        yaw = math.degrees(self.heading)

        async def initial_setpoints():
            # leader above A, follower in place
            await run_both(
                L.send(L.ground_n, L.ground_e, L.ground_d - a.alt, 0, 0, 0, yaw),
                F.send(F.local_n, F.local_e, F.ground_d - a.alt, 0, 0, 0, yaw))

        # setpoints must stream before offboard.start()
        for _ in range(10):
            await initial_setpoints()
            await asyncio.sleep(0.05)
        await run_both(L.system.offboard.start(), F.system.offboard.start())
        # wait until both report OFFBOARD so the per-tick mode watchdog is valid
        t0 = time.monotonic()
        while not all(d.flight_mode == FlightMode.OFFBOARD for d in (L, F)):
            if time.monotonic() - t0 > OFFBOARD_CONFIRM_TIMEOUT_S:
                raise RuntimeError(f"offboard not confirmed (leader {L.flight_mode}, "
                                   f"follower {F.flight_mode})")
            await initial_setpoints()
            await asyncio.sleep(0.05)
        log("offboard started on both drones")

    def leader_setpoint(self, now, cruising):
        """Leader local setpoint (n, e, d, vn, ve) moving A->B, plus 'at B' flag.

        Trapezoidal profile: the setpoint speed ramps up and decelerates smoothly
        into B, v = min(speed, v_prev + a*dt, sqrt(2*a*remaining)); the velocity
        feed-forward follows the same profile (no step to 0 at B).
        """
        a = self.args
        L = self.leader
        un, ue = self.unit_ab
        dt = 0.0 if self.leader_last_t is None else now - self.leader_last_t
        self.leader_last_t = now
        if cruising and self.dist_ab > 1e-6:
            remaining = self.dist_ab - self.leader_s
            v = min(a.speed, self.leader_v + LEADER_ACCEL * dt,
                    math.sqrt(2.0 * LEADER_ACCEL * max(0.0, remaining)))
            step = v * dt
            if step >= remaining or remaining < 0.01:
                self.leader_s, v = self.dist_ab, 0.0
            else:
                self.leader_s += step
            self.leader_v = v
        else:
            self.leader_v = 0.0
        at_b = cruising and self.leader_s >= self.dist_ab
        n = L.ground_n + un * self.leader_s
        e = L.ground_e + ue * self.leader_s
        return (n, e, L.ground_d - a.alt, un * self.leader_v, ue * self.leader_v), at_b

    def follower_command(self, now):
        """Decide follower mode from ONE leader-age value; return (n, e, d, vn, ve, yaw)."""
        a = self.args
        F = self.follower
        lv = self.view.get(now)
        age = float("inf") if lv is None else max(0.0, now - lv.t)
        mode = self.mode_for_age(age)
        # age, mode and target are updated together with no await in between, so
        # the CSV logger always sees a consistent triple
        self.tick_age = age
        self.set_mode(mode)
        down = F.ground_d - a.alt
        if mode == "follow":
            self.follower_hold.reset()
            speed = math.hypot(lv.vn, lv.ve)
            along = lv.vn * self.unit_ab[0] + lv.ve * self.unit_ab[1]
            if self.phase == "cruise" and speed > HEADING_MIN_SPEED and along > 0.0:
                self.heading = math.atan2(lv.ve, lv.vn)
            # dead-reckon the leader to "now" (age <= stale timeout here)
            lat, lon = offset_latlon(lv.lat, lv.lon, lv.vn * age, lv.ve * age)
            tgt = follower_target(lat, lon, self.heading, a.offset_back, a.offset_right)
            self.target = tgt
            n, e = F.local_from_global(*tgt)
            # clamp the commanded position error (limits catch-up speed)
            fn, fe = F.local_from_global(F.lat, F.lon)
            dn, de = n - fn, e - fe
            d = math.hypot(dn, de)
            if d > MAX_FOLLOW_STEP_M:
                n, e = fn + dn / d * MAX_FOLLOW_STEP_M, fe + de / d * MAX_FOLLOW_STEP_M
            return n, e, down, lv.vn, lv.ve, math.degrees(self.heading)
        # hold_stale / hold_proximity: brake, then hold; target_* = the hold point
        tgt = self.follower_hold.update(F)
        self.target = tgt
        n, e = F.local_from_global(*tgt)
        return n, e, down, 0.0, 0.0, math.degrees(self.heading)

    async def control_loop(self):
        a = self.args
        L, F = self.leader, self.follower
        period = 1.0 / a.rate
        leader_yaw = math.degrees(self.heading)
        cruise_t0 = None
        settle_t0 = time.monotonic()
        settled_since = None
        reached_since = None
        hold_t0 = None
        abort_t0 = None
        # trapezoid duration + margin
        cruise_timeout = self.dist_ab / a.speed + a.speed / LEADER_ACCEL + 2 * ARRIVE_TIMEOUT_S
        next_t = time.monotonic()

        while True:
            now = time.monotonic()
            for d in (L, F):
                if d.own_data_age(now) > OWN_DATA_TIMEOUT_S:
                    raise RuntimeError(f"{d.name}: own telemetry lost")
                if d.flight_mode != FlightMode.OFFBOARD:
                    raise AbortFlight(f"{d.name} left OFFBOARD (flight mode {d.flight_mode})")

            # --- safety: proximity (real telemetry of both drones) ---------------
            sep = self.separation()
            if not self.proximity and sep is not None and sep < a.min_sep:
                log(f"SAFETY: separation {sep:.2f} m < {a.min_sep} m -> hold and abort")
                self.proximity = True
                abort_t0 = now
                self.set_phase("abort")

            # --- leader ----------------------------------------------------------
            if self.proximity:
                ln, le = L.local_from_global(*self.leader_hold.update(L))
                lsp, at_b = (ln, le, L.ground_d - a.alt, 0.0, 0.0), False
            else:
                lsp, at_b = self.leader_setpoint(now, cruise_t0 is not None)

            # --- follower --------------------------------------------------------
            fsp = self.follower_command(now)

            await run_both(L.send(*lsp, 0.0, leader_yaw),
                           F.send(*fsp[:5], 0.0, fsp[5]))

            # --- sequencing ------------------------------------------------------
            if self.proximity:
                if now - abort_t0 >= PROXIMITY_HOLD_S:
                    raise AbortFlight(f"separation below {a.min_sep} m")
            elif cruise_t0 is None:
                err = self.follower_error()
                if err is not None and err < SETTLE_ERROR_M and self.follower_mode == "follow":
                    settled_since = settled_since or now
                else:
                    settled_since = None
                settled = settled_since is not None and now - settled_since >= SETTLE_TIME_S
                if settled or now - settle_t0 > SETTLE_TIMEOUT_S:
                    if not settled:
                        log("follower did not settle in its slot in time; starting anyway")
                    cruise_t0 = now
                    if a.test_leader_loss:
                        T, D = a.test_leader_loss
                        self.view.set_window(cruise_t0 + T, cruise_t0 + T + D)
                        log(f"TEST: leader loss scheduled at cruise +{T:.1f} s for {D:.1f} s")
                    self.set_phase("cruise")
            elif hold_t0 is None:
                dist = self.leader_dist_to_b()
                if at_b:
                    reached_since = reached_since or now
                    if dist is not None and (dist < ARRIVE_RADIUS_M
                                             or now - reached_since > ARRIVE_TIMEOUT_S):
                        hold_t0 = now
                        log(f"leader at B (dist {dist:.2f} m); holding {a.hold_time:.0f} s")
                        self.set_phase("hold")  # heading is frozen from here on
                if hold_t0 is None and now - cruise_t0 > cruise_timeout:
                    raise RuntimeError("cruise timeout")
            elif now - hold_t0 >= a.hold_time:
                log("hold complete")
                return

            next_t += period
            delay = next_t - time.monotonic()
            if delay < -period:  # fell behind (slow RPC); resynchronise
                next_t = time.monotonic()
                delay = 0.0
            await asyncio.sleep(max(0.0, delay))

    @staticmethod
    async def _land(d):
        try:
            await asyncio.wait_for(d.system.action.land(), 10.0)
            log(f"{d.name}: land commanded")
        except Exception as exc:
            log(f"{d.name}: land command failed: {exc!r}")

    async def land_both(self, timeout=90.0):
        await asyncio.gather(self._land(self.leader), self._land(self.follower))
        t0 = time.monotonic()
        disarm_sent = set()
        while True:
            pending = [d for d in (self.leader, self.follower) if d.armed is not False]
            if not pending:
                log("both drones landed and disarmed")
                return
            for d in pending:
                # PX4 auto-disarms after landing; nudge it if it does not
                if (d.in_air is False and time.monotonic() - t0 > 20
                        and d.name not in disarm_sent):
                    disarm_sent.add(d.name)
                    try:
                        await asyncio.wait_for(d.system.action.disarm(), 5.0)
                    except Exception as exc:
                        log(f"{d.name}: disarm failed: {exc!r}")
            if time.monotonic() - t0 > timeout:
                raise RuntimeError("landing/disarm timeout")
            await asyncio.sleep(0.2)

    async def emergency_land(self):
        """Best-effort landing after an abort, error or Ctrl+C.

        land() goes to every connected drone that is armed, whose armed state is
        unknown, or for which arming was attempted (takeoff may be in progress).
        On a drone that is already on the ground this is harmless.
        """
        targets = [d for d in (self.leader, self.follower)
                   if d.system is not None and d.tasks
                   and (d.armed is not False or d.arm_attempted)]
        if not targets:
            log("no drone needs landing")
            return
        if self.phase != "preflight":
            self.set_phase("land")
        await asyncio.gather(*(self._land(d) for d in targets))
        t0 = time.monotonic()
        while any(d.armed is not False for d in targets):
            if time.monotonic() - t0 > 90.0:
                log("emergency landing: timeout waiting for disarm")
                return
            await asyncio.sleep(0.2)
        log("emergency landing complete (disarmed)")
        if self.phase != "preflight":
            self.set_phase("landed")


# ---------------------------------------------------------------------------
# CLI / entry point
# ---------------------------------------------------------------------------

def parse_loss(text):
    try:
        t, d = (float(x) for x in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("expected T,D in seconds, e.g. 5,3")
    if t < 0 or d <= 0:
        raise argparse.ArgumentTypeError("T must be >= 0 and D > 0")
    return t, d


def build_parser():
    p = argparse.ArgumentParser(
        description="PX4 SITL leader/follower flight (simulation only).")
    p.add_argument("--north", type=float, default=50.0, help="point B north of A, m (default 50)")
    p.add_argument("--east", type=float, default=0.0, help="point B east of A, m (default 0)")
    p.add_argument("--alt", type=float, default=10.0, help="takeoff/cruise altitude above home, m (default 10)")
    p.add_argument("--speed", type=float, default=3.0, help="leader cruise speed, m/s (default 3)")
    p.add_argument("--offset-back", type=float, default=5.0, help="follower slot behind the leader, m (default 5)")
    p.add_argument("--offset-right", type=float, default=5.0, help="follower slot right of the leader, m (default 5)")
    p.add_argument("--hold-time", type=float, default=10.0, help="hold at B, s (default 10)")
    p.add_argument("--rate", type=float, default=20.0, help="offboard setpoint rate, Hz, >= 10 (default 20)")
    p.add_argument("--min-sep", type=float, default=2.0, help="proximity limit, m (default 2.0)")
    p.add_argument("--stale-timeout", type=float, default=1.0, help="leader data age limit, s (default 1.0)")
    p.add_argument("--csv", default=None, help="output CSV (default runs/flight_<YYYYmmdd_HHMMSS>.csv)")
    p.add_argument("--test-leader-loss", type=parse_loss, default=None, metavar="T,D",
                   help="injected fault: T s after cruise starts, freeze the follower's view "
                        "of the leader data for D s (PX4 link untouched)")
    return p


def parse_args(argv=None):
    p = build_parser()
    a = p.parse_args(argv)
    if a.rate < 10:
        p.error("--rate must be >= 10 Hz")
    if a.speed <= 0:
        p.error("--speed must be > 0")
    if a.alt <= 0:
        p.error("--alt must be > 0")
    if a.hold_time < 0 or a.min_sep <= 0 or a.stale_timeout <= 0:
        p.error("--hold-time must be >= 0; --min-sep and --stale-timeout must be > 0")
    return a


async def amain(args):
    flight = Flight(args)
    flight.open_csv()
    bg = [asyncio.create_task(flight.csv_loop()), asyncio.create_task(flight.status_loop())]
    loop = asyncio.get_running_loop()
    work = asyncio.create_task(flight.mission())

    def on_signal():
        log("signal received")
        work.cancel()

    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, on_signal)

    rc = 1
    try:
        await work
        rc = 0
    except asyncio.CancelledError:
        log("interrupted (Ctrl+C) -> landing both")
    except AbortFlight as exc:
        log(f"ABORT: {exc} -> landing both")
    except Exception as exc:
        log(f"ERROR: {exc!r} -> landing both")
        traceback.print_exc()

    if rc != 0:
        # A1: preflight rows may be incomplete, all later rows must not, so a failure
        # before takeoff keeps phase 'preflight' (nothing has been armed yet)
        if flight.phase != "preflight":
            flight.set_phase("abort")
        # a second Ctrl+C during the emergency landing gives up immediately
        emergency = asyncio.create_task(flight.emergency_land())
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, emergency.cancel)
        try:
            await emergency
        except asyncio.CancelledError:
            log("emergency landing interrupted")
        except Exception as exc:
            log(f"emergency landing failed: {exc!r}")

    await asyncio.sleep(0.15)  # let the logger record the final state
    for t in bg:
        t.cancel()
    for t in bg:
        try:
            await t
        except BaseException:
            pass
    flight.csv_writer.writerow(flight.csv_row())
    flight.csv_file.close()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.remove_signal_handler(sig)
    await asyncio.gather(flight.leader.close(), flight.follower.close())
    for d in (flight.leader, flight.follower):
        if d.system is not None:
            d.system._stop_mavsdk_server()
    log(f"done, exit code {rc} (csv: {flight.csv_path})")
    return rc


def main(argv=None):
    args = parse_args(argv)
    return asyncio.run(amain(args))


if __name__ == "__main__":
    sys.exit(main())
