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

`--pattern model`: take off to 10 m and hover 10 s; then Offboard body-rate and thrust setpoints
(`AttitudeRate`, 50 Hz) from a loop in this script that holds the height, the attitude and the
position between the manoeuvres: 10 s of trim hover, then five doublets on each of roll, pitch
and yaw rate (0.5 s at +A, then 0.5 s at -A, open loop on that axis; 40 deg/s on roll and
pitch, which tilts the vehicle about 20 deg, each started once the tilt is under 5 deg or after
10 s; 60 deg/s on yaw) and five vertical steps (the thrust at +15 % of the trim for 1 s, then
at -15 %; `--step FRACTION` sets another size), each followed by 4 s of hold; the whole set
twice. Then Position mode and land. About 5 minutes. A tilt over 28 deg stops the pattern: the
vehicle lands and fly.py exits 1. It is the flight the model fit (`model`) needs: the
rotational parts are graded on the doublets, the thrust on the summed command's spread.

`--pattern replay --plan FILE`: fly a replay plan (`spectra-flight replay-plan`, plan.json)
from 60 m: for each segment, a reposition over the takeoff point at 60 m and the segment's
start heading (Hold), 3 s to settle, then Offboard attitude, yaw rate and thrust setpoints
(SET_ATTITUDE_TARGET through MAVSDK's mavlink_direct, at the plan's rate: the yaw rate is the
real flight's feed-forward, which the Offboard plugin's `Attitude` cannot carry) through the
segment's samples, paced by the autopilot's clock (the attitude telemetry's timestamp: SIH runs
a little slower than the wall clock), the sample chosen by the time since the segment started;
then Hold. The thrust is the plan's as flown: no height controller
(a climb or sink is the result). A segment is cut short when the height leaves 15 to 150 m.
One line per segment ("segment 3: flown 15.0 s", or "segment 3: cut short at 9.4 s, height
14.8 m"); then back over the takeoff point, return and land. The helpers are replay_lib.py's,
beside this file (run_sitl.sh copies both in with PLAN).

Centred sticks are sent at 20 Hz from before the first mode change to the landing, so that no
mode sees manual control lost.

    python3 fly.py [--pattern gate|drag|model|replay] [--plan FILE] [--step FRACTION]
                   [ADDRESS]                           # default udpin://0.0.0.0:14540

Exits 0 when the vehicle landed and disarmed after the whole flight, 1 on any MAVSDK error or
a step that did not finish in time.
"""

from __future__ import annotations

import argparse
import asyncio
import functools
import json
import math
import os
import sys
import time

from mavsdk import System
from mavsdk.mavlink_direct import MavlinkMessage
from mavsdk.mission import MissionError, MissionItem, MissionPlan, MissionResult
from mavsdk.offboard import AttitudeRate, VelocityNedYaw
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

MODEL_ALTITUDE_M = 10.0
MODEL_HOVER_S = 10.0  # in Hold after the takeoff, then the same in Offboard to settle the trim
MODEL_HZ = 50.0  # body-rate setpoints, and the telemetry rate asked for
MODEL_ROUNDS = 2  # the whole set of doublets and steps, flown this many times
MODEL_DOUBLETS = 5  # per axis and round; also the vertical steps per round
MODEL_HALF_S = 0.5  # each sign of a doublet
MODEL_SETTLE_S = 4.0  # hold after each doublet and each half of a vertical step
MODEL_RATE_DEG_S = {"roll": 40.0, "pitch": 40.0, "yaw": 60.0}  # 40 deg/s for 0.5 s: 20 deg
MODEL_STEP = 0.15  # the vertical steps: the thrust at (1 +- this) times the trim (--step)
MODEL_STEP_MAX = 0.5
MODEL_STEP_S = 1.0
MODEL_LEVEL_DEG = 5.0  # a roll or pitch doublet starts only once the tilt is under this ...
MODEL_LEVEL_TIMEOUT_S = 10.0  # ... or after this long holding (then flown anyway, and logged)
MODEL_TILT_ABORT_DEG = 28.0  # beyond this the pattern stops, and the vehicle lands (exit 1)
G = 9.81
# The holding loop between manoeuvres: height (on accelerations, m/s^2 per m, per m/s, per m s),
# position (m/s^2 per m and per m/s, as a tilt) and attitude (deg/s per deg).
Z_KP, Z_KD, Z_KI = 1.0, 1.5, 0.3
XY_KP, XY_KD, XY_ACCEL_MAX = 0.3, 0.8, 2.0  # at most about 11 deg of tilt to hold position
ATT_KP = 3.0
YAW_KP = 2.0

# The replay pattern's reposition counts as arrived within these (horizontal and height, m;
# yaw, deg); the rest of its constants are replay_lib.py's.
REPLAY_ARRIVE_M = 3.0
REPLAY_ARRIVE_DEG = 5.0
# PX4 must report Offboard within this of the command that asks for it, or the flight fails.
REPLAY_OFFBOARD_S = 5.0
# The replay's messages go to PX4's autopilot (SITL's first instance: MAV_SYS_ID 1, component
# MAV_COMP_ID_AUTOPILOT1), named both as mavlink_direct's target and in the message's own
# target_system and target_component.
PX4_SYSTEM_ID, PX4_COMPONENT_ID = 1, 1
MAV_RESULT_ACCEPTED = 0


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


class Holder:
    """Body-rate and thrust setpoints that hold the height, the attitude and the position of
    the start, with an axis left open loop while it flies a manoeuvre."""

    def __init__(self, drone: System, state: dict, trim: float, target_down: float,
                 north: float, east: float, yaw_deg: float) -> None:
        self.drone, self.state = drone, state
        self.trim0, self.integral = trim, 0.0
        self.target_down, self.north, self.east, self.yaw = target_down, north, east, yaw_deg

    def trim(self) -> float:
        """The thrust that holds the height, as the integrator has it now."""
        return self.trim0 * (1.0 + self.integral / G)

    def setpoint(self, dt: float, open_axes: dict, thrust: float | None) -> AttitudeRate:
        """The setpoint for now: `open_axes` maps an axis to its open-loop rate (deg/s);
        `thrust`, when given, replaces the height loop and holds its integrator."""
        pv, att = self.state["pv"], self.state["att"]
        up_error = pv.position.down_m - self.target_down
        up_velocity = -pv.velocity.down_m_s
        if thrust is None:
            self.integral = max(-0.5 * G, min(0.5 * G, self.integral + Z_KI * up_error * dt))
            accel = Z_KP * up_error - Z_KD * up_velocity + self.integral
            tilt = max(0.5, math.cos(math.radians(att.roll_deg))
                       * math.cos(math.radians(att.pitch_deg)))
            thrust = self.trim0 * (1.0 + accel / G) / tilt
        # The position hold, as a tilt: an acceleration north and east, in the heading's frame.
        a_n = XY_KP * (self.north - pv.position.north_m) - XY_KD * pv.velocity.north_m_s
        a_e = XY_KP * (self.east - pv.position.east_m) - XY_KD * pv.velocity.east_m_s
        a_n = max(-XY_ACCEL_MAX, min(XY_ACCEL_MAX, a_n))
        a_e = max(-XY_ACCEL_MAX, min(XY_ACCEL_MAX, a_e))
        psi = math.radians(att.yaw_deg)
        forward = math.cos(psi) * a_n + math.sin(psi) * a_e
        right = -math.sin(psi) * a_n + math.cos(psi) * a_e
        pitch_ref = -math.degrees(math.atan2(forward, G))
        roll_ref = math.degrees(math.atan2(right, G))
        yaw_error = (self.yaw - att.yaw_deg + 180.0) % 360.0 - 180.0
        rates = {
            "roll": ATT_KP * (roll_ref - att.roll_deg),
            "pitch": ATT_KP * (pitch_ref - att.pitch_deg),
            "yaw": YAW_KP * yaw_error,
        }
        rates.update(open_axes)
        return AttitudeRate(rates["roll"], rates["pitch"], rates["yaw"],
                            max(0.05, min(0.95, thrust)))

    def tilt_deg(self) -> float:
        att = self.state["att"]
        return max(abs(att.roll_deg), abs(att.pitch_deg))

    async def fly(self, seconds: float, open_axes: dict | None = None,
                  thrust: float | None = None) -> None:
        """Stream setpoints at MODEL_HZ for `seconds`. PatternAborted beyond
        MODEL_TILT_ABORT_DEG of tilt."""
        loop = asyncio.get_running_loop()
        start = last = loop.time()
        while True:
            now = loop.time()
            if now - start >= seconds:
                return
            if self.tilt_deg() > MODEL_TILT_ABORT_DEG:
                raise PatternAborted(f"tilt {self.tilt_deg():.0f} deg, over "
                                     f"{MODEL_TILT_ABORT_DEG:.0f}")
            await self.drone.offboard.set_attitude_rate(
                self.setpoint(now - last, open_axes or {}, thrust))
            last = now
            await asyncio.sleep(1.0 / MODEL_HZ)

    async def level(self) -> None:
        """Hold until the tilt is under MODEL_LEVEL_DEG, or MODEL_LEVEL_TIMEOUT_S has passed."""
        loop = asyncio.get_running_loop()
        start = loop.time()
        while self.tilt_deg() >= MODEL_LEVEL_DEG:
            if loop.time() - start > MODEL_LEVEL_TIMEOUT_S:
                log(f"tilt {self.tilt_deg():.1f} deg after {MODEL_LEVEL_TIMEOUT_S:.0f} s of "
                    "holding; the doublet is flown anyway")
                return
            await self.fly(0.1)


class PatternAborted(Exception):
    """The model pattern tilted too far; the vehicle is landed and the flight fails."""


async def track_attitude(drone: System, state: dict) -> None:
    """The latest attitude (Euler angles, deg) in state["att"], until cancelled."""
    async for att in drone.telemetry.attitude_euler():
        state["att"] = att


async def fly_model(drone: System, home, step: float = MODEL_STEP) -> None:
    """The model flight: doublets on each axis and vertical steps (the thrust at 1 +- `step`
    times the trim), in Offboard body-rate and thrust mode."""
    state: dict = {}
    for name, setter in (("attitude", drone.telemetry.set_rate_attitude_euler),
                         ("position", drone.telemetry.set_rate_position_velocity_ned)):
        try:
            await setter(MODEL_HZ)
        except Exception as exc:  # the default rate holds too, if less tightly
            log(f"{name} telemetry rate not set: {exc}")
    tasks = [asyncio.create_task(track(drone, state)),
             asyncio.create_task(track_attitude(drone, state))]
    try:
        for _ in range(100):  # one subscription each: wait for both trackers' first samples
            if "pv" in state and "att" in state:
                break
            await asyncio.sleep(0.1)
        else:
            raise TimeoutError("local position and attitude: not within 10 s")
        try:
            trim = await drone.param.get_param_float("MPC_THR_HOVER")
        except Exception as exc:
            trim = 0.5
            log(f"MPC_THR_HOVER not read ({exc}), trim {trim}")
        await asyncio.sleep(1.0)
        target_down = state["pv"].position.down_m - MODEL_ALTITUDE_M
        await drone.action.set_takeoff_altitude(MODEL_ALTITUDE_M)
        await drone.action.arm()
        await drone.action.takeoff()
        await first(
            drone.telemetry.position(), lambda p: p.relative_altitude_m > MODEL_ALTITUDE_M - 0.5,
            60, "takeoff",
        )
        log(f"took off, hover {MODEL_HOVER_S:.0f} s")
        await asyncio.sleep(MODEL_HOVER_S)

        pv, att = state["pv"], state["att"]
        holder = Holder(drone, state, trim, target_down, pv.position.north_m,
                        pv.position.east_m, att.yaw_deg)
        await drone.offboard.set_attitude_rate(holder.setpoint(0.0, {}, None))
        await drone.offboard.start()
        await wait_mode(drone, FlightMode.OFFBOARD)
        log(f"offboard body rates and thrust, trim from MPC_THR_HOVER {trim:.2f}")
        try:
            await holder.fly(MODEL_HOVER_S)
            for round_ in range(1, MODEL_ROUNDS + 1):
                log(f"round {round_}: trim thrust {holder.trim():.3f}")
                for axis, rate in MODEL_RATE_DEG_S.items():
                    log(f"round {round_}: {MODEL_DOUBLETS} {axis} doublets at {rate:.0f} deg/s")
                    for _ in range(MODEL_DOUBLETS):
                        if axis in ("roll", "pitch"):
                            await holder.level()
                        await holder.fly(MODEL_HALF_S, {axis: rate})
                        await holder.fly(MODEL_HALF_S, {axis: -rate})
                        await holder.fly(MODEL_SETTLE_S)
                log(f"round {round_}: {MODEL_DOUBLETS} vertical steps of "
                    f"{100 * step:.0f} % thrust")
                for _ in range(MODEL_DOUBLETS):
                    for sign in (1.0, -1.0):
                        thrust = holder.trim() * (1.0 + sign * step)
                        await holder.fly(MODEL_STEP_S, thrust=thrust)
                        await holder.fly(MODEL_SETTLE_S)
            log(f"manoeuvres done, trim thrust {holder.trim():.3f}")
        except PatternAborted as exc:
            aborted = exc
            log(f"pattern aborted: {exc}; landing")
        else:
            aborted = None
        await drone.offboard.stop()
    finally:
        for task in tasks:
            task.cancel()

    await drone.manual_control.start_position_control()
    await wait_mode(drone, FlightMode.POSCTL)
    log("Position mode")
    await asyncio.sleep(5.0)
    await drone.action.land()
    await first(drone.telemetry.in_air(), lambda a: not a, 120, "landing")
    await first(drone.telemetry.armed(), lambda a: not a, 30, "disarm")
    log("landed and disarmed")
    if aborted is not None:
        raise aborted  # the flight is not the pattern: exit 1


async def track_position(drone: System, state: dict) -> None:
    """The latest global position (with the height above home) in state["pos"], until
    cancelled."""
    async for pos in drone.telemetry.position():
        state["pos"] = pos


async def track_mode(drone: System, state: dict) -> None:
    """The latest flight mode in state["mode"] (from PX4's HEARTBEAT, 1 Hz), until
    cancelled."""
    async for mode in drone.telemetry.flight_mode():
        state["mode"] = mode


async def track_acks(drone: System, state: dict) -> None:
    """PX4's acknowledgement of MAV_CMD_DO_SET_MODE, read through mavlink_direct, in
    state["ack"] as (MAV_RESULT, the attitude telemetry's timestamp when it came) once
    replay_segment has cleared it to None, until cancelled."""
    import replay_lib as rl

    async for message in drone.mavlink_direct.message("COMMAND_ACK"):
        fields = json.loads(message.fields_json)
        if state.get("ack", 0) is None and fields.get("command") == rl.DO_SET_MODE \
                and "att" in state:
            state["ack"] = (fields.get("result"), state["att"].timestamp_us)


async def until(predicate, timeout_s: float, what: str) -> None:
    """Poll predicate() at 10 Hz until it holds, or a TimeoutError."""
    loop = asyncio.get_running_loop()
    start = loop.time()
    while not predicate():
        if loop.time() - start > timeout_s:
            raise TimeoutError(f"{what}: not within {timeout_s:.0f} s")
        await asyncio.sleep(0.1)


async def reposition(drone: System, state: dict, home, heading_deg: float) -> None:
    """Hold over the takeoff point at REPLAY_ALTITUDE_M, facing heading_deg: wait until within
    REPLAY_ARRIVE_M and REPLAY_ARRIVE_DEG, or log after RETURN_S and go on."""
    import replay_lib as rl

    await drone.action.goto_location(home.latitude_deg, home.longitude_deg,
                                     home.absolute_altitude_m + rl.REPLAY_ALTITUDE_M, heading_deg)
    loop = asyncio.get_running_loop()
    start = loop.time()
    while True:
        pos, att = state["pos"], state["att"]
        north = math.radians(pos.latitude_deg - home.latitude_deg) * EARTH_RADIUS_M
        east = (math.radians(pos.longitude_deg - home.longitude_deg) * EARTH_RADIUS_M
                * math.cos(math.radians(home.latitude_deg)))
        away = math.hypot(north, east)
        height = pos.relative_altitude_m - rl.REPLAY_ALTITUDE_M
        yaw = (heading_deg - att.yaw_deg + 180.0) % 360.0 - 180.0
        if away < REPLAY_ARRIVE_M and abs(height) < REPLAY_ARRIVE_M \
                and abs(yaw) < REPLAY_ARRIVE_DEG:
            return
        if loop.time() - start > rl.RETURN_S:
            log(f"reposition: {away:.1f} m away, {height:+.1f} m in height, {yaw:+.0f} deg off "
                f"heading {heading_deg:.0f} after {rl.RETURN_S:.0f} s; flown on")
            return
        await asyncio.sleep(0.1)


async def send_direct(drone: System, name: str, fields: dict) -> None:
    """A MAVLink message to PX4's autopilot through MAVSDK's mavlink_direct (MavlinkDirectError
    when it cannot be sent)."""
    fields = dict(fields, target_system=PX4_SYSTEM_ID, target_component=PX4_COMPONENT_ID)
    await drone.mavlink_direct.send_message(MavlinkMessage(
        name, 0, 0, PX4_SYSTEM_ID, PX4_COMPONENT_ID, json.dumps(fields)))


async def replay_segment(drone: System, state: dict, number: int, segment: dict,
                         hz: float) -> None:
    """Offboard attitude, yaw rate and thrust setpoints through the segment's samples, sent as
    SET_ATTITUDE_TARGET through mavlink_direct at hz (the plan's sample rate) and paced by the
    autopilot's clock (the attitude telemetry's timestamp): the sample is the one held at the
    autopilot's time since the start, never a count of sends.
    SIH does not keep the wall clock exactly (about 2 % slow in the smoke run), and the log,
    which the comparison reads, is in the autopilot's time.
    Entering: the first sample for OFFBOARD_PRIME_S (PX4 takes Offboard only with setpoints
    coming), then MAV_CMD_DO_SET_MODE to Offboard, the first sample on until PX4 acknowledges
    it. The clock starts at the acknowledgement (track_acks: PX4's commander sends it as it
    switches), as MAVSDK's Offboard plugin's start() did; started at the command, each segment
    ran 16 to 24 ms ahead of PX4's Offboard span. The flight mode MAVSDK reports, which comes
    with PX4's 1 Hz HEARTBEAT, must then be Offboard within REPLAY_OFFBOARD_S: started when that
    reports it, each segment would be held at its first sample up to 1 s longer. A refusal, or
    no acknowledgement or Offboard within REPLAY_OFFBOARD_S, fails the flight. The Offboard
    plugin is not used: it re-sends its own last setpoint, without the yaw rate. Cut short
    outside the height band; then Hold."""
    import replay_lib as rl

    length = rl.duration_s(segment, hz)
    loop = asyncio.get_running_loop()
    first_sample = rl.attitude_target(*rl.setpoint(segment, 0.0, hz))
    primed = loop.time()
    tick = 0
    while loop.time() - primed < rl.OFFBOARD_PRIME_S:
        await send_direct(drone, "SET_ATTITUDE_TARGET", first_sample)
        tick += 1
        await asyncio.sleep(max(0.0, primed + tick / hz - loop.time()))
    state["ack"] = None
    await send_direct(drone, "COMMAND_LONG", rl.offboard_command())
    asked = loop.time()
    while state["ack"] is None:
        if loop.time() - asked > REPLAY_OFFBOARD_S:
            raise TimeoutError(f"segment {number}: no acknowledgement of Offboard "
                               f"{REPLAY_OFFBOARD_S:.0f} s after the command")
        await send_direct(drone, "SET_ATTITUDE_TARGET", first_sample)
        tick += 1
        await asyncio.sleep(max(0.0, primed + tick / hz - loop.time()))
    result, start_us = state["ack"]
    if result != MAV_RESULT_ACCEPTED:
        raise RuntimeError(f"segment {number}: PX4 refused Offboard (MAV_RESULT {result})")
    start = loop.time()
    tick = 0
    cut = None
    while True:
        elapsed = (state["att"].timestamp_us - start_us) / 1e6
        if elapsed >= length:
            break
        if state.get("mode") != FlightMode.OFFBOARD \
                and loop.time() - start > REPLAY_OFFBOARD_S:
            raise TimeoutError(f"segment {number}: mode {state.get('mode')}, not Offboard "
                               f"{REPLAY_OFFBOARD_S:.0f} s after PX4 acknowledged it")
        if loop.time() - start > 2.0 * length + 5.0:
            raise TimeoutError(f"segment {number}: the autopilot's clock (attitude timestamp) "
                               f"is at {elapsed:.1f} s of {length:.1f} s after "
                               f"{loop.time() - start:.0f} s")
        height = state["pos"].relative_altitude_m
        if rl.outside_band(height):
            cut = (elapsed, height)
            break
        await send_direct(drone, "SET_ATTITUDE_TARGET",
                          rl.attitude_target(*rl.setpoint(segment, elapsed, hz)))
        tick += 1
        await asyncio.sleep(max(0.0, start + tick / hz - loop.time()))
    if state.get("mode") != FlightMode.OFFBOARD:  # over before PX4 reported Offboard
        raise TimeoutError(f"segment {number}: mode {state.get('mode')} at its end "
                           f"({elapsed:.1f} s), not Offboard")
    await drone.action.hold()
    if cut is None:
        log(f"segment {number}: flown {length:.1f} s")
    else:
        log(f"segment {number}: cut short at {cut[0]:.1f} s, height {cut[1]:.1f} m")


async def fly_replay(drone: System, home, plan: dict) -> None:
    """The replay flight: each segment of the plan flown in Offboard attitude, yaw rate and
    thrust from a hover over the takeoff point at REPLAY_ALTITUDE_M. A telemetry rate that
    cannot be set fails the flight: the pacing reads the attitude's timestamps."""
    import replay_lib as rl

    state: dict = {}
    for name, setter in (("attitude", drone.telemetry.set_rate_attitude_euler),
                         ("position", drone.telemetry.set_rate_position)):
        try:
            await setter(plan["sample_hz"])
        except Exception as exc:  # the pacing and the height band read these at the plan's rate
            raise RuntimeError(f"{name} telemetry rate not set: {exc}") from exc
    tasks = [asyncio.create_task(track_position(drone, state)),
             asyncio.create_task(track_attitude(drone, state)),
             asyncio.create_task(track_mode(drone, state)),
             asyncio.create_task(track_acks(drone, state))]
    try:
        # one subscription each: wait for the trackers' first samples
        await until(lambda: "pos" in state and "att" in state and "mode" in state, 10,
                    "position, attitude and flight mode")
        await asyncio.sleep(1.0)
        await drone.action.set_takeoff_altitude(rl.REPLAY_ALTITUDE_M)
        await drone.action.arm()
        await drone.action.takeoff()
        await until(lambda: state["pos"].relative_altitude_m > rl.REPLAY_ALTITUDE_M - 0.5,
                    rl.TAKEOFF_S, "takeoff")
        segments = plan["segments"]
        log(f"took off to {rl.REPLAY_ALTITUDE_M:.0f} m; {len(segments)} segments of "
            f"{plan.get('log', 'the plan')}")
        for number, segment in enumerate(segments):
            await reposition(drone, state, home, float(segment["heading_deg"]))
            await asyncio.sleep(rl.SETTLE_S)
            await replay_segment(drone, state, number, segment, plan["sample_hz"])
        await reposition(drone, state, home, float(segments[-1]["heading_deg"]))
        log("segments done")
    finally:
        for task in tasks:
            task.cancel()

    await return_and_land(drone)


CRASH_FAILURES = ("motor", "battery", "gps", "rc", "kill")
CRASH_HOVER_S = 15.0  # clean pre-onset hover baseline (also usable with --model)
CRASH_POST_S = 5.0  # keep recording briefly after failure injection


async def fly_crash(drone: System, home, failure: str = "motor",
                    sticks: asyncio.Task | None = None) -> None:
    """Take off to 15 m, establish a clean hover baseline, then inject a known PX4 failure
    (requires SYS_FAILURE_EN=1 in PX4 for motor/battery/gps/rc) or mid-air kill switch."""
    from mavsdk.failure import FailureType, FailureUnit

    await drone.action.set_takeoff_altitude(15.0)
    await drone.action.arm()
    await drone.action.takeoff()
    await first(drone.telemetry.in_air(), lambda a: a, 30, "takeoff")
    await first(drone.telemetry.position(), lambda p: p.relative_altitude_m >= 12.0,
                30, "climb to 15 m")
    await drone.manual_control.start_position_control()
    await wait_mode(drone, FlightMode.POSCTL)
    log(f"crash pattern: clean hover {CRASH_HOVER_S:.0f} s before injecting {failure}")
    await asyncio.sleep(CRASH_HOVER_S)

    if failure == "kill":
        log("injecting mid-air kill switch")
        await drone.action.kill()
    else:
        await drone.param.set_param_int("SYS_FAILURE_EN", 1)
        if failure == "rc" and sticks is not None:
            sticks.cancel()
        unit_map = {
            "motor": (FailureUnit.SYSTEM_MOTOR, FailureType.OFF, 1),
            "battery": (FailureUnit.SYSTEM_BATTERY, FailureType.OFF, 0),
            "gps": (FailureUnit.SENSOR_GPS, FailureType.OFF, 0),
            "rc": (FailureUnit.SYSTEM_RC_SIGNAL, FailureType.OFF, 0),
        }
        unit, ftype, instance = unit_map[failure]
        log(f"injecting {failure} failure ({unit.name}, instance {instance})")
        await drone.failure.inject(unit, ftype, instance)

    await asyncio.sleep(CRASH_POST_S)
    try:
        if failure in ("gps", "rc", "battery"):
            await first(drone.telemetry.armed(), lambda a: not a, 90, "post-failsafe disarm")
    except TimeoutError:
        log("post-failure wait timed out; finishing log capture")


PATTERNS = {
    "gate": fly_gate,
    "drag": fly_drag,
    "model": fly_model,
    "replay": fly_replay,
    "crash": fly_crash,
}


async def fly(address: str, pattern: str, plan: dict | None = None,
              step: float = MODEL_STEP, failure: str = "motor") -> None:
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

    flight = PATTERNS[pattern]
    if plan is not None:  # the replay pattern's plan; the others take (drone, home) only
        flight = functools.partial(flight, plan=plan)
    if pattern == "model":
        flight = functools.partial(flight, step=step)
    sticks = asyncio.create_task(centred_sticks(drone))
    if pattern == "crash":
        flight = functools.partial(flight, failure=failure, sticks=sticks)
    try:
        await flight(drone, home)
        if sticks.done() and not sticks.cancelled():
            sticks.result()  # the stick sender stopped early: raise its error
    finally:
        sticks.cancel()


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Fly the SITL gate's test flight.")
    parser.add_argument("--pattern", choices=sorted(PATTERNS), default="gate")
    parser.add_argument("--plan", metavar="FILE",
                        help="the replay plan (plan.json): required with --pattern replay, "
                             "ignored by the other patterns")
    parser.add_argument("--step", metavar="FRACTION", type=float, default=MODEL_STEP,
                        help=f"the model pattern's vertical steps: the thrust at 1 +- this times "
                             f"the trim (default {MODEL_STEP:g}, more than 0, at most "
                             f"{MODEL_STEP_MAX:g}); ignored by the other patterns")
    parser.add_argument("--failure", choices=CRASH_FAILURES, default="motor",
                        help="failure to inject with --pattern crash (default: motor)")
    parser.add_argument("address", nargs="?", default=ADDRESS)
    args = parser.parse_args(argv[1:])
    if not 0.0 < args.step <= MODEL_STEP_MAX:
        parser.error(f"--step {args.step:g}: more than 0 and at most {MODEL_STEP_MAX:g}")
    plan = None
    if args.pattern == "replay":
        if args.plan is None:
            parser.error("--pattern replay needs --plan FILE")
        import replay_lib  # beside this file; only the replay pattern needs it

        try:
            plan = replay_lib.load_plan(args.plan)
        except ValueError as exc:
            parser.error(str(exc))
    log(f"pattern {args.pattern}{f' {args.plan}' if plan is not None else ''}"
        f"{f', steps of {100 * args.step:.0f} %' if args.pattern == 'model' else ''}"
        f"{f', failure={args.failure}' if args.pattern == 'crash' else ''}")
    try:
        if args.pattern == "crash":
            asyncio.run(fly(args.address, args.pattern, plan, args.step, failure=args.failure))
        else:
            asyncio.run(fly(args.address, args.pattern, plan, args.step))
    except Exception as exc:  # any MAVSDK error or timeout ends the flight with exit 1
        log(f"FAILED: {type(exc).__name__}: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    code = main(sys.argv)
    sys.stdout.flush()
    # os._exit: the open telemetry streams of MAVSDK can keep the interpreter from exiting
    os._exit(code)
