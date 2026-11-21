#!/usr/bin/env python3
"""The test flights of the SITL gate, flown with MAVSDK against PX4 SIH.

`--pattern gate` (the default): take off to 10 m; 30 s in Position mode with centred sticks; a
four-waypoint mission at 8 m/s; 20 s of offboard velocity setpoints (a 2 m/s square); return
and land.

`--pattern drag`: take off to 15 m; offboard velocity legs at 2, 4, 6, 8 and 10 m/s, out and
back on the north-south line, then on the east-west line, each 6 s at speed with a 2 s hold
between legs; the whole set at yaw 0, 90, 180 and 270 degrees, so that the legs cover both body
axes in both directions and the drag fit can tell the wind from the accelerometer biases;
return and land. About 15 minutes.

Centred sticks are sent at 20 Hz from before the first mode change to the landing, so that no
mode sees manual control lost.

    python3 fly.py [--pattern gate|drag] [ADDRESS]    # default udpin://0.0.0.0:14540

Exits 0 when the vehicle landed and disarmed after the whole flight, 1 on any MAVSDK error or
a step that did not finish in time.
"""

from __future__ import annotations

import argparse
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

DRAG_ALTITUDE_M = 15.0
DRAG_SPEEDS_M_S = (2.0, 4.0, 6.0, 8.0, 10.0)  # under MPC_XY_VEL_MAX (12 m/s in v1.15.4)
DRAG_YAWS_DEG = (0.0, 90.0, 180.0, 270.0)
DRAG_LINES = ((1.0, 0.0), (0.0, 1.0))  # north-south, then east-west: (north, east) of "out"
DRAG_AT_SPEED_S = 6.0  # a leg's time at speed, counted from DRAG_REACH of it
DRAG_REACH = 0.9  # the fraction of the leg's speed, along the leg, that counts as at speed
DRAG_REACH_TIMEOUT_S = 10.0  # a leg that never gets there starts its 6 s after this anyway
DRAG_HOLD_S = 2.0  # zero velocity between legs
DRAG_YAW_SETTLE_S = 5.0  # zero velocity after turning to the next yaw
SETPOINT_HZ = 10.0
ALTITUDE_GAIN = 0.5  # 1/s: the legs' down velocity holds DRAG_ALTITUDE_M
ALTITUDE_RATE_MAX = 1.0  # m/s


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


async def return_and_land(drone: System) -> None:
    await drone.action.return_to_launch()
    await wait_mode(drone, FlightMode.RETURN_TO_LAUNCH)
    log("return")
    await first(drone.telemetry.in_air(), lambda a: not a, 180, "landing")
    await first(drone.telemetry.armed(), lambda a: not a, 30, "disarm")
    log("landed and disarmed")


async def fly_gate(drone: System, home) -> None:
    """The gate's flight: hover in Position mode, a mission, an offboard square."""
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

    await return_and_land(drone)


async def track(drone: System, state: dict) -> None:
    """The latest local position and velocity (NED) in state["pv"], until cancelled."""
    async for pv in drone.telemetry.position_velocity_ned():
        state["pv"] = pv


async def velocity_leg(
    drone: System, state: dict, north: float, east: float, yaw: float, seconds: float,
    target_down: float,
) -> None:
    """Velocity setpoints (north, east) at SETPOINT_HZ for `seconds`, counted from when the
    velocity along the leg reaches DRAG_REACH of it (from the start for a hold), the down
    component holding the height target_down (local NED, m)."""
    loop = asyncio.get_running_loop()
    speed = math.hypot(north, east)
    begun = loop.time()
    start = begun if speed == 0.0 else None
    while True:
        now = loop.time()
        pv = state.get("pv")
        if start is None:
            along = 0.0 if pv is None else (
                pv.velocity.north_m_s * north + pv.velocity.east_m_s * east) / speed
            if along >= DRAG_REACH * speed:
                start = now
            elif now - begun > DRAG_REACH_TIMEOUT_S:
                log(f"leg ({north:+.0f}, {east:+.0f}) m/s at yaw {yaw:.0f}: {along:.1f} m/s "
                    f"after {DRAG_REACH_TIMEOUT_S:.0f} s, flown on")
                start = now
        if start is not None and now - start >= seconds:
            return
        down = 0.0
        if pv is not None:
            down = max(-ALTITUDE_RATE_MAX, min(
                ALTITUDE_RATE_MAX, ALTITUDE_GAIN * (target_down - pv.position.down_m)))
        await drone.offboard.set_velocity_ned(VelocityNedYaw(north, east, down, yaw))
        await asyncio.sleep(1.0 / SETPOINT_HZ)


async def fly_drag(drone: System, home) -> None:
    """The drag flight: offboard legs at five speeds, out and back on two lines, at four
    yaws."""
    state: dict = {}
    tracker = asyncio.create_task(track(drone, state))
    try:
        for _ in range(100):  # one subscription only: wait for the tracker's first sample
            if "pv" in state:
                break
            await asyncio.sleep(0.1)
        else:
            raise TimeoutError("local position: not within 10 s")
        await asyncio.sleep(1.0)
        ground_down = state["pv"].position.down_m
        target_down = ground_down - DRAG_ALTITUDE_M
        await drone.action.set_takeoff_altitude(DRAG_ALTITUDE_M)
        await drone.action.arm()
        await drone.action.takeoff()
        await first(
            drone.telemetry.position(), lambda p: p.relative_altitude_m > DRAG_ALTITUDE_M - 0.5,
            60, "takeoff",
        )
        await asyncio.sleep(3.0)
        log("took off")

        await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, DRAG_YAWS_DEG[0]))
        await drone.offboard.start()
        await wait_mode(drone, FlightMode.OFFBOARD)
        for yaw in DRAG_YAWS_DEG:
            log(f"drag legs at yaw {yaw:.0f}")
            await velocity_leg(drone, state, 0.0, 0.0, yaw, DRAG_YAW_SETTLE_S, target_down)
            for north, east in DRAG_LINES:
                for speed in DRAG_SPEEDS_M_S:
                    for sign in (1.0, -1.0):
                        await velocity_leg(drone, state, sign * speed * north,
                                           sign * speed * east, yaw, DRAG_AT_SPEED_S,
                                           target_down)
                        await velocity_leg(drone, state, 0.0, 0.0, yaw, DRAG_HOLD_S,
                                           target_down)
        log("drag legs done")
        await drone.offboard.stop()
    finally:
        tracker.cancel()

    await return_and_land(drone)


PATTERNS = {"gate": fly_gate, "drag": fly_drag}


async def fly(address: str, pattern: str) -> None:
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
        await PATTERNS[pattern](drone, home)
        if sticks.done():
            sticks.result()  # the stick sender stopped early: raise its error
    finally:
        sticks.cancel()


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Fly the SITL gate's test flight.")
    parser.add_argument("--pattern", choices=sorted(PATTERNS), default="gate")
    parser.add_argument("address", nargs="?", default=ADDRESS)
    args = parser.parse_args(argv[1:])
    log(f"pattern {args.pattern}")
    try:
        asyncio.run(fly(args.address, args.pattern))
    except Exception as exc:  # any MAVSDK error or timeout ends the flight with exit 1
        log(f"FAILED: {type(exc).__name__}: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    code = main(sys.argv)
    sys.stdout.flush()
    # os._exit: the open telemetry streams of MAVSDK can keep the interpreter from exiting
    os._exit(code)
