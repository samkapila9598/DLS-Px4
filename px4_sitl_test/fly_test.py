#!/usr/bin/env python3
"""PX4 SITL check: take off, fly to one point, come back home, then land.

Start the simulator first:  cd ~/Desktop/DLS-Px4/PX4-Autopilot && source ../px4-venv/bin/activate && make px4_sitl sihsim_quadx
Then run:                   ~/Desktop/DLS-Px4/px4-venv/bin/python fly_test.py   (or ./run_sitl_test.sh)
"""
import asyncio
import math
import time

from mavsdk_grpc import System

CONNECTION = "udpin://0.0.0.0:14540"
TAKEOFF_ALT_M = 10.0      # height above home
TARGET_NORTH_M = 50.0     # target point offset from home
TARGET_EAST_M = 30.0
ARRIVE_RADIUS_M = 1.5

T0 = time.monotonic()


def log(msg):
    print(f"[{time.monotonic() - T0:6.1f}s] {msg}", flush=True)


def offset_latlon(lat, lon, north_m, east_m):
    r = 6378137.0
    dlat = north_m / r
    dlon = east_m / (r * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


def distance_m(lat1, lon1, lat2, lon2):
    r = 6378137.0
    dn = math.radians(lat2 - lat1) * r
    de = math.radians(lon2 - lon1) * r * math.cos(math.radians(lat1))
    return math.hypot(dn, de)


state = {"pos": None, "mode": None, "armed": None, "in_air": None, "batt": None}


async def watch(drone):
    async def pos():
        async for p in drone.telemetry.position():
            state["pos"] = p

    async def mode():
        async for m in drone.telemetry.flight_mode():
            if m != state["mode"]:
                log(f"flight mode -> {m}")
            state["mode"] = m

    async def armed():
        async for a in drone.telemetry.armed():
            if a != state["armed"]:
                log(f"armed -> {a}")
            state["armed"] = a

    async def in_air():
        async for a in drone.telemetry.in_air():
            if a != state["in_air"]:
                log(f"in_air -> {a}")
            state["in_air"] = a

    async def batt():
        async for b in drone.telemetry.battery():
            state["batt"] = b.remaining_percent

    async def status():
        async for s in drone.telemetry.status_text():
            log(f"PX4: [{s.type}] {s.text}")

    await asyncio.gather(pos(), mode(), armed(), in_air(), batt(), status())


def show(home, label):
    p = state["pos"]
    if p is None:
        return
    d = distance_m(home.latitude_deg, home.longitude_deg, p.latitude_deg, p.longitude_deg)
    batt = f"{state['batt']:.0f}%" if state["batt"] is not None else "?"
    log(f"{label:<10} lat={p.latitude_deg:.7f} lon={p.longitude_deg:.7f} "
        f"alt={p.relative_altitude_m:5.2f} m  from_home={d:6.2f} m  batt={batt}")


async def fly_to(drone, home, lat, lon, label, timeout=90):
    abs_alt = home.absolute_altitude_m + TAKEOFF_ALT_M
    log(f"goto {label}: lat={lat:.7f} lon={lon:.7f} alt={TAKEOFF_ALT_M} m above home")
    await drone.action.goto_location(lat, lon, abs_alt, float("nan"))
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        p = state["pos"]
        show(home, label)
        if p and distance_m(lat, lon, p.latitude_deg, p.longitude_deg) < ARRIVE_RADIUS_M:
            log(f"arrived at {label}")
            return
        await asyncio.sleep(1)
    raise TimeoutError(f"did not reach {label} in {timeout}s")


async def main():
    drone = System()
    log(f"connecting to {CONNECTION} ...")
    await drone.connect(system_address=CONNECTION)
    async for cs in drone.core.connection_state():
        if cs.is_connected:
            log("connected to PX4")
            break

    info = await drone.info.get_version()
    log(f"PX4 version {info.flight_sw_major}.{info.flight_sw_minor}.{info.flight_sw_patch} "
        f"(git {info.flight_sw_git_hash[:10]})")

    log("waiting for GPS fix / home position ...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            log("global position and home OK")
            break

    home = await anext(drone.telemetry.home())
    log(f"home: lat={home.latitude_deg:.7f} lon={home.longitude_deg:.7f} "
        f"amsl={home.absolute_altitude_m:.2f} m")

    watcher = asyncio.create_task(watch(drone))
    await asyncio.sleep(1)

    # ---- take off ----
    await drone.action.set_takeoff_altitude(TAKEOFF_ALT_M)
    log("arming ...")
    await drone.action.arm()
    log(f"taking off to {TAKEOFF_ALT_M} m ...")
    await drone.action.takeoff()
    while True:
        show(home, "takeoff")
        if state["pos"] and state["pos"].relative_altitude_m >= TAKEOFF_ALT_M - 0.5:
            break
        await asyncio.sleep(1)
    log("takeoff altitude reached, hovering 3 s")
    await asyncio.sleep(3)

    # ---- fly to target point and back ----
    tlat, tlon = offset_latlon(home.latitude_deg, home.longitude_deg, TARGET_NORTH_M, TARGET_EAST_M)
    log(f"target is {TARGET_NORTH_M} m north, {TARGET_EAST_M} m east "
        f"({math.hypot(TARGET_NORTH_M, TARGET_EAST_M):.1f} m away)")
    await fly_to(drone, home, tlat, tlon, "target")
    await asyncio.sleep(3)
    await fly_to(drone, home, home.latitude_deg, home.longitude_deg, "home")
    await asyncio.sleep(3)

    # ---- land ----
    log("landing ...")
    await drone.action.land()
    while state["in_air"] is not False:
        show(home, "landing")
        await asyncio.sleep(1)
    show(home, "landed")
    while state["armed"]:
        await asyncio.sleep(0.5)
    log("landed and disarmed - SITL test PASSED")
    watcher.cancel()


if __name__ == "__main__":
    asyncio.run(main())
