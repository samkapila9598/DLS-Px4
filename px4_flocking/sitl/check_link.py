#!/usr/bin/env python3
"""Throwaway SITL proof: connect to both PX4 instances concurrently, print ids, homes and spacing.
Does not arm or fly. Run with ROOT/venv/bin/python while start_sitl.sh instances are up."""
import asyncio, math, time
from mavsdk_grpc import System

DRONES = [("leader", 50051, "udpin://0.0.0.0:14540"), ("follower", 50052, "udpin://0.0.0.0:14541")]

async def probe(name, port, url):
    t0 = time.monotonic()
    d = System(port=port)
    await d.connect(system_address=url)
    async for s in d.core.connection_state():
        if s.is_connected:
            break
    t_conn = time.monotonic() - t0
    async for h in d.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    t_ok = time.monotonic() - t0
    sysid = await d.param.get_param_int("MAV_SYS_ID")
    lat0 = await d.param.get_param_float("SIH_LOC_LAT0")
    lon0 = await d.param.get_param_float("SIH_LOC_LON0")
    async for home in d.telemetry.home():
        break
    async for pos in d.telemetry.position():
        break
    async for h in d.telemetry.health():
        break
    async for armed in d.telemetry.armed():
        break
    print(f"[{name}] {url} grpc:{port} connected {t_conn:.1f}s, gpos+home ok {t_ok:.1f}s | "
          f"MAV_SYS_ID={sysid} SIH_LOC_LAT0={lat0:.7f} SIH_LOC_LON0={lon0:.7f} | "
          f"home lat={home.latitude_deg:.7f} lon={home.longitude_deg:.7f} abs_alt={home.absolute_altitude_m:.2f} | "
          f"pos lat={pos.latitude_deg:.7f} lon={pos.longitude_deg:.7f} | "
          f"global_position_ok={h.is_global_position_ok} home_ok={h.is_home_position_ok} "
          f"armable={h.is_armable} armed={armed}", flush=True)
    return home

def dist(a, b):
    r = 6371000.0
    dn = math.radians(b.latitude_deg - a.latitude_deg) * r
    de = math.radians(b.longitude_deg - a.longitude_deg) * r * math.cos(math.radians(a.latitude_deg))
    return dn, de, math.hypot(dn, de)

async def main():
    h0, h1 = await asyncio.wait_for(asyncio.gather(*(probe(*x) for x in DRONES)), 60)
    dn, de, d = dist(h0, h1)
    print(f"follower home relative to leader home: north={dn:.2f} m east={de:.2f} m horizontal={d:.2f} m")

if __name__ == "__main__":
    asyncio.run(main())
