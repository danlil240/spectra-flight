#!/usr/bin/env python3
"""The test flight of the SITL gate, flown with MAVSDK against PX4 SIH.

Take off to 10 m; 30 s in Position mode with centred sticks; a four-waypoint mission at 8 m/s;
20 s of offboard velocity setpoints (a 2 m/s square); return and land. Centred sticks are sent
at 20 Hz from before Position mode to the landing, so that no mode sees manual control lost.

    python3 fly.py [ADDRESS]        # default udpin://0.0.0.0:14540

Exits 0 when the vehicle landed and disarmed after the whole flight, 1 on any MAVSDK error or
a step that did not finish in time.
"""

from __future__ import annotations

import asyncio
import math
import os
import sys
import time

from mavsdk import System
from mavsdk.mission import MissionError, MissionItem, MissionPlan, MissionResult
from mavsdk.offboard import VelocityNedYaw
from mavsdk.telemetry import FlightMode

ADDRESS = "udpin://0.0.0.0:14540"
ALTITUDE_M = 10.0
HOLD_S = 30.0
STICK_HZ = 20.0
MISSION_SPEED_M_S = 8.0
MISSION_SIDE_M = 80.0  # a square: north, north-east, east, back over the takeoff point
OFFBOARD_SPEED_M_S = 2.0
OFFBOARD_LEG_S = 5.0  # four legs: north, east, south, west
EARTH_RADIUS_M = 6_371_000.0


def log(text: str) -> None:
    print(f"[fly {time.strftime('%H:%M:%S')}] {text}", flush=True)


async def first(stream, predicate, timeout_s: float, what: str):
    """The first item of a telemetry stream that satisfies predicate, or a TimeoutError."""

    async def scan():
        async for item in stream:
            if predicate(item):
                return item

    try:
        return await asyncio.wait_for(scan(), timeout_s)
    except asyncio.TimeoutError:
        raise TimeoutError(f"{what}: not within {timeout_s:.0f} s") from None


async def centred_sticks(drone: System) -> None:
    """Centred sticks (throttle at mid) at STICK_HZ until cancelled."""
    period = 1.0 / STICK_HZ
    while True:
        await drone.manual_control.set_manual_control_input(0.0, 0.0, 0.5, 0.0)
        await asyncio.sleep(period)


def offset(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> tuple[float, float]:
    dlat = math.degrees(north_m / EARTH_RADIUS_M)
    dlon = math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg))))
    return lat_deg + dlat, lon_deg + dlon


def waypoint(lat: float, lon: float) -> MissionItem:
    nan = float("nan")
    return MissionItem(
        lat, lon, ALTITUDE_M, MISSION_SPEED_M_S, True, nan, nan,
        MissionItem.CameraAction.NONE, nan, nan, nan, nan, nan, MissionItem.VehicleAction.NONE,
    )


async def wait_mode(drone: System, mode: FlightMode, timeout_s: float = 10.0) -> None:
    await first(drone.telemetry.flight_mode(), lambda m: m == mode, timeout_s, f"mode {mode}")


async def start_mission(drone: System, tries: int = 10) -> None:
    """Start the uploaded mission. PX4 refuses Mission mode until its navigator has checked the
    new mission (it can take a moment after the upload), so a refusal is tried again."""
    for attempt in range(1, tries + 1):
        try:
            await drone.mission.start_mission()
            return
        except MissionError as exc:
            if exc._result.result != MissionResult.Result.DENIED or attempt == tries:
                raise
            log(f"start mission denied, try {attempt} of {tries}")
            await asyncio.sleep(1.0)


async def fly(address: str) -> None:
    drone = System()
    await drone.connect(system_address=address)
    await first(drone.core.connection_state(), lambda s: s.is_connected, 60, "connection")
    log("connected")
    await first(
        drone.telemetry.health(),
        lambda h: h.is_global_position_ok and h.is_home_position_ok and h.is_armable,
        180, "ready to arm",
    )
    home = await first(drone.telemetry.home(), lambda _: True, 10, "home position")
    log(f"home at {home.latitude_deg:.6f}, {home.longitude_deg:.6f}")

    sticks = asyncio.create_task(centred_sticks(drone))
    try:
        await asyncio.sleep(1.0)
        await drone.action.set_takeoff_altitude(ALTITUDE_M)
        await drone.action.arm()
        await drone.action.takeoff()
        await first(
            drone.telemetry.position(), lambda p: p.relative_altitude_m > ALTITUDE_M - 0.5,
            60, "takeoff",
        )
        await asyncio.sleep(3.0)
        log("took off")

        await drone.manual_control.start_position_control()
        await wait_mode(drone, FlightMode.POSCTL)
        log(f"Position mode, centred sticks for {HOLD_S:.0f} s")
        await asyncio.sleep(HOLD_S)

        corners = [(MISSION_SIDE_M, 0.0), (MISSION_SIDE_M, MISSION_SIDE_M),
                   (0.0, MISSION_SIDE_M), (0.0, 0.0)]
        items = [waypoint(*offset(home.latitude_deg, home.longitude_deg, n, e))
                 for n, e in corners]
        await drone.mission.set_return_to_launch_after_mission(False)
        await drone.mission.upload_mission(MissionPlan(items))
        await start_mission(drone)
        await wait_mode(drone, FlightMode.MISSION)
        log(f"mission: {len(items)} waypoints at {MISSION_SPEED_M_S:.0f} m/s")
        await first(
            drone.mission.mission_progress(), lambda p: p.total > 0 and p.current == p.total,
            180, "mission",
        )
        await asyncio.sleep(3.0)
        log("mission done")

        heading = await first(drone.telemetry.heading(), lambda _: True, 5, "heading")
        yaw = heading.heading_deg
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, yaw))
        await drone.offboard.start()
        await wait_mode(drone, FlightMode.OFFBOARD)
        log(f"offboard: a {OFFBOARD_SPEED_M_S:.0f} m/s square, {4 * OFFBOARD_LEG_S:.0f} s")
        v = OFFBOARD_SPEED_M_S
        for north, east in ((v, 0.0), (0.0, v), (-v, 0.0), (0.0, -v)):
            await drone.offboard.set_velocity_ned(VelocityNedYaw(north, east, 0.0, yaw))
            await asyncio.sleep(OFFBOARD_LEG_S)
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, yaw))
        await asyncio.sleep(1.0)
        await drone.offboard.stop()

        await drone.action.return_to_launch()
        await wait_mode(drone, FlightMode.RETURN_TO_LAUNCH)
        log("return")
        await first(drone.telemetry.in_air(), lambda a: not a, 180, "landing")
        await first(drone.telemetry.armed(), lambda a: not a, 30, "disarm")
        log("landed and disarmed")
        if sticks.done():
            sticks.result()  # the stick sender stopped early: raise its error
    finally:
        sticks.cancel()


def main(argv: list[str]) -> int:
    address = argv[1] if len(argv) > 1 else ADDRESS
    try:
        asyncio.run(fly(address))
    except Exception as exc:  # any MAVSDK error or timeout ends the flight with exit 1
        log(f"FAILED: {type(exc).__name__}: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    code = main(sys.argv)
    sys.stdout.flush()
    # os._exit: the open telemetry streams of MAVSDK can keep the interpreter from exiting
    os._exit(code)
