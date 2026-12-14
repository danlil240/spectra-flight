"""Synthetic flight logs with known answers, shared by every analyzer test.

Import as `from tests.synth import quad_hover_log`. Nothing is written to disk: builders return
an in-memory FlightLog. Everything is vectorised; the only Python loops run over the dozens of
rate-setpoint doublets, never over samples.
"""

from __future__ import annotations

import math
import re
from collections.abc import Callable
from dataclasses import dataclass, replace
from datetime import datetime

import numpy as np
from scipy.signal import butter, cont2discrete, lfilter, sosfilt

from spectra_flight.engine.signals import FlightLog, LogMessage

# Times (s from log start) of the flight events in quad_hover_log. With end_in_air=True the
# vehicle never lands or disarms, so "land" and "disarm" do not happen.
EVENTS = {"arm": 5.0, "takeoff": 8.0, "mission": 60.0, "land": 110.0, "disarm": 112.0}

NAV_ALTCTL = 1
NAV_POSCTL = 2
NAV_AUTO_MISSION = 3
NAV_AUTO_LOITER = 4
NAV_ACRO = 10
MODE_FLICKER_S = 30.0
ARMING_DISARMED = 1
ARMING_ARMED = 2

START_TIME_UTC = "2026-01-01T12:00:00Z"

# Knobs a test may override, with their defaults.
DEFAULTS: dict[str, float | int | bool] = {
    "rate_delay_s": 0.020,  # delay between rate setpoint and the vehicle responding to it
    "natural_freq": 40.0,  # rad/s, second-order rate response
    "damping": 0.6,
    "rate_noise": 0.01,  # rad/s, measurement noise on the angular velocity
    "end_in_air": False,  # True: no landing and no disarm before the log ends
    "vehicle_type": 1,  # vehicle_status.vehicle_type: 1 rotary wing, 2 fixed wing
    "is_vtol": False,
    "never_armed": False,  # True: the vehicle never arms or flies; the log is a bench recording
    "failure_roll_s": 0.0,  # > 0: failure detector roll bit raised from this time (s) on
    "mode_flicker": False,  # True: one 0.1 s nav_state blip (AUTO_LOITER) at 30 s
    "rate_osc_hz": 0.0,  # > 0: a roll-rate oscillation of this frequency between 30 and 40 s
    "rate_osc_amp": 1.0,  # rad/s, amplitude of that oscillation
    "flat_setpoint": False,  # True: the rate setpoints stay at zero (no excitation)
    "accel_clip_s": 0.0,  # > 0: IMU 0 accel_clipping[0] counter steps from 0 to 7 at this time (s)
    "battery_packs": 1,  # battery_status instances; pack k: 0.4 V lower, 20 % more charge per k
    "dropout_s": 0.0,  # > 0: a 1 s logging dropout at this time (s) in FlightLog.dropouts
    "motor_saturation_s": 0.0,  # > 0: motor 0 pinned at 1.0 for this many seconds from 30 s
    # True: a 50 Hz rate_ctrl_status whose roll integrator sits at 0.95 * MC_RR_INT_LIM from
    # 30 to 40 s and is 0 otherwise (pitch and yaw stay 0)
    "integrator_windup": False,
    # True: a 10 Hz vehicle_local_position_setpoint whose velocity is the flight's profile plus
    # +-2 m/s steps every 8 s on one axis at a time; the measured velocity is that setpoint
    # through a second-order response (VELOCITY_WN, VELOCITY_ZETA) delayed by VELOCITY_DELAY_S;
    # positions, measured and setpoint, are the integrals of the velocities. The same setpoint
    # is the demand: a 10 Hz trajectory_setpoint with that velocity and position (see
    # commands for the offboard stream in it). The synthetic controller adds no correction of
    # the position error, so the two topics agree; PX4's does not.
    "velocity_loop": False,
    # True: a 2 kHz sensor_gyro_fifo, 4 samples per message with the last message of each
    # second (every 500th) holding 2, junk past `samples`, no gap between messages, counts =
    # (measured rate + a GYRO_LINE_AMP sine at GYRO_LINE_HZ) / GYRO_FIFO_SCALE, board frame =
    # body frame; a 1 Hz sensor_gyro, as on the public logs; params IMU_GYRO_CUTOFF 30,
    # IMU_DGYRO_CUTOFF 20, SENS_BOARD_ROT 0.
    # vehicle_angular_velocity is unchanged.
    "gyro_fifo": False,
    # True: the rate setpoint comes from a closed attitude loop (ATTITUDE_P) on a stick
    # (manual_control_setpoint at STICK_HZ) flown in ALTCTL: stick doublets on one axis at a time,
    # roll/pitch the tilt command (TILT_SCALE), yaw a held rate command (YAW_RATE_SCALE) that is
    # also fed forward to the rate setpoint, as PX4 does. Needs rate_delay_s a whole number of
    # samples.
    "closed_loop": False,
    # rad/s std: closed loop only; a low-passed (DISTURBANCE_CORNER_HZ) white disturbance added
    # to the vehicle's rate, independent per axis
    "rate_disturbance": 0.0,
    # closed loop only: the pilot corrects roll and pitch, the attitude setpoint is the command
    # minus this gain times the attitude PILOT_DELAY_S ago
    "pilot_feedback": 0.0,
    # True: ACRO throughout; the rate setpoints are the usual doublets and the stick topic is that
    # setpoint over ACRO_RATE_SCALE
    "acro": False,
    # > 0: closed loop only; no stick doublet starts after this time (s)
    "stick_end_s": 0.0,
    # True: what the commands job reads. vehicle_status.nav_state_user_intention (equal to
    # nav_state); OFFBOARD from OFFBOARD_S[0] to OFFBOARD_S[1] with a 10 Hz
    # offboard_control_mode and a 5 Hz trajectory_setpoint of positions only (velocity NaN)
    # around it, which replaces the demand's samples there; vehicle_command and
    # vehicle_command_ack (COMMANDS, each accepted 10 ms later); vehicle_local_position.ax/ay
    # (the derivative of the velocity); the MPC_* limits (MPC_LIMITS) in the parameters.
    "commands": False,
    # m, > 0: commands only; a position hold to check. POSCTL becomes a hover: the cruise in x/y
    # starts at the mission switch (60 s) instead of 16 s (the climb, descent and mission legs
    # are unchanged); a 10 Hz vehicle_local_position_setpoint and trajectory_setpoint hold the
    # flight's profile (velocity) and its integral (position), unless velocity_loop already
    # publishes them; the
    # measured north position, which follows that setpoint otherwise, is moved north by this
    # offset wherever nav_state is POSCTL and the horizontal velocity setpoint is zero (8-60 s in
    # the air). The measured velocity is unchanged. 0: no change at all.
    "hold_offset_m": 0.0,
}

OFFBOARD_S = (80.0, 100.0)
NAV_OFFBOARD = 14
# (seconds before the event, event, MAVLink command id): arm, takeoff, mission start
COMMANDS = ((0.5, "arm", 400), (1.0, "takeoff", 22), (0.2, "mission", 300))
# PX4 defaults, except the descent limit: the flight comes down at 3.5 m/s before it lands
# (with velocity_loop), past the default 1.5 m/s.
MPC_LIMITS = {
    "MPC_XY_VEL_MAX": 12.0, "MPC_TILTMAX_AIR": 45.0, "MPC_MAN_TILT_MAX": 35.0,
    "MPC_Z_VEL_MAX_UP": 3.0, "MPC_Z_VEL_MAX_DN": 4.0, "MPC_ACC_HOR_MAX": 5.0,
}

TILT_SCALE = math.radians(35)  # rad of roll/pitch per unit stick
YAW_RATE_SCALE = math.radians(150)  # rad/s of yaw rate per unit stick
ACRO_RATE_SCALE = 1.0  # rad/s per unit stick
ATTITUDE_P = (6.5, 6.5, 2.8 * 0.4)  # roll, pitch, yaw (MC_*_P, yaw times MC_YAW_WEIGHT)
PILOT_DELAY_S = 0.25
STICK_HZ = 50.0
DISTURBANCE_CORNER_HZ = 1.0
_STICK_AMPLITUDE = (0.3, 0.5)
_STICK_HALF_S = (0.5, 0.5, 1.5)  # roll, pitch, yaw

VELOCITY_WN = 4.0  # rad/s
VELOCITY_ZETA = 0.7
VELOCITY_DELAY_S = 0.2
_VELOCITY_STEP = 2.0  # m/s
_VELOCITY_STEP_S = 8.0

GYRO_FIFO_HZ = 2000.0
GYRO_FIFO_SCALE = 0.00106526  # rad/s per count, as on the public quad logs
GYRO_LINE_HZ = 120.0
GYRO_LINE_AMP = 0.05  # rad/s
_FIFO_JUNK = 32767  # in the slots past `samples`


_NO_LOCAL_SETPOINT = re.compile(
    r"(velocity|position) (north|east|down): the log has no \1_setpoint\.[xyz]"
)


def other_reasons(not_applicable: list[dict]) -> list[dict]:
    """The not-applicable entries other than the velocity and position loops' missing
    setpoint, which the synthetic log holds only with velocity_loop=True, and the noise
    analyzer's missing raw gyro, which it holds only with gyro_fifo=True."""
    return [
        r for r in not_applicable
        if not _NO_LOCAL_SETPOINT.fullmatch(r["reason"])
        and not (r["analyzer"] == "noise" and r["reason"].startswith("no raw gyro"))
    ]

_HOVER_THROTTLE = 0.5
_IDLE_THROTTLE = 0.1
_ARM_LENGTH = 0.15  # m, rotor offset from the centre in x and y
# PX4 quad-X rotor order: front right, rear left, front left, rear right (x forward, y right).
_ROTOR_XY = [(1.0, 1.0), (-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0)]
_ROTOR_KM = [0.05, 0.05, -0.05, -0.05]
_DOUBLET_AXIS_AMPLITUDE = (0.9, 0.9, 0.5)  # rad/s, roll pitch yaw
_DOUBLET_LENGTH_S = 0.5
_DOUBLET_SPACING_S = 3.0
_INT_LIM = 0.3  # MC_{RR,PR,YR}_INT_LIM, the rate integrator limits


def _grid(duration_s: float, rate_hz: float) -> np.ndarray:
    # Division (not multiplication by dt) keeps integer-second instants exactly representable.
    return np.arange(int(round(duration_s * rate_hz))) / rate_hz


def _topic(t: np.ndarray, **fields: np.ndarray) -> dict[str, np.ndarray]:
    return {"timestamp": t, **fields}


def _euler_to_quaternion(roll: np.ndarray, pitch: np.ndarray, yaw: np.ndarray) -> np.ndarray:
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.stack([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def _rate_setpoints(t: np.ndarray, rate_hz: float, last_s: float, rng) -> np.ndarray:
    """Roll/pitch/yaw rate setpoints: zero, with a +a/-a doublet on one axis every 3 s."""
    sp = np.zeros((3, len(t)))
    n_doublets = int((last_s - 12.0) // _DOUBLET_SPACING_S)
    for k in range(n_doublets):
        axis = k % 3
        amplitude = _DOUBLET_AXIS_AMPLITUDE[axis] * rng.uniform(0.6, 1.0) * (-1) ** (k // 3)
        i0 = int(round((12.0 + _DOUBLET_SPACING_S * k) * rate_hz))
        half = int(round(_DOUBLET_LENGTH_S * rate_hz))
        sp[axis, i0:i0 + half] = amplitude
        sp[axis, i0 + half:i0 + 2 * half] = -amplitude
    return sp


def _stick_doublets(n: int, last_s: float, stick_end_s: float, rng) -> np.ndarray:
    """Roll/pitch/yaw stick on the STICK_HZ grid: a +a/-a doublet on one axis every 3 s from 12 s,
    a in 0.3..0.5 with the sign alternating each round of three axes."""
    stick = np.zeros((3, n))
    n_doublets = int((last_s - 12.0) // _DOUBLET_SPACING_S)
    if stick_end_s > 0:
        n_doublets = min(n_doublets, max(0, int((stick_end_s - 12.0) // _DOUBLET_SPACING_S) + 1))
    for k in range(n_doublets):
        axis = k % 3
        amplitude = rng.uniform(*_STICK_AMPLITUDE) * (-1) ** (k // 3)
        i0 = int(round((12.0 + _DOUBLET_SPACING_S * k) * STICK_HZ))
        half = int(round(_STICK_HALF_S[axis] * STICK_HZ))
        stick[axis, i0:i0 + half] = amplitude
        stick[axis, i0 + half:i0 + 2 * half] = -amplitude
    return stick


def _lowpassed_noise(shape: tuple[int, int], rate_hz: float, std: float, rng) -> np.ndarray:
    """White noise through a first-order low-pass at DISTURBANCE_CORNER_HZ, scaled to `std`."""
    a = math.exp(-2 * math.pi * DISTURBANCE_CORNER_HZ / rate_hz)
    filtered = lfilter([1.0 - a], [1.0, -a], rng.normal(0.0, 1.0, shape), axis=1)
    return filtered * std / math.sqrt((1.0 - a) / (1.0 + a))


def _closed_attitude_loop(
    stick: np.ndarray, d: np.ndarray, rate_hz: float, wn: float, zeta: float, lag: int,
    pilot_feedback: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Rate setpoint, rate, attitude and attitude setpoint of the closed attitude loop.

    omega = G(omega_sp) + d with G = z^-lag N/D the generator's zoh response, theta = integral of
    omega, theta_sp = r - g theta(t - PILOT_DELAY_S), omega_sp = K (theta_sp - theta) + f, where r
    is the stick's attitude command and f the yaw feedforward. Solved per axis with one lfilter:
    omega [D (1-z^-1) + K dt z^-lag N (1 + g z^-P)]
        = K z^-lag N (1-z^-1) r + z^-lag N (1-z^-1) f + D (1-z^-1) d.
    """
    dt = 1.0 / rate_hz
    num, den, _ = cont2discrete(([wn * wn], [1.0, 2 * zeta * wn, wn * wn]), dt, method="zoh")
    delayed_num = np.concatenate([np.zeros(lag), num.ravel()])
    differentiate = np.array([1.0, -1.0])
    d_diff = np.convolve(den, differentiate)
    n_diff = np.convolve(delayed_num, differentiate)
    pilot_lag = int(round(PILOT_DELAY_S * rate_hz))
    omega, theta, theta_sp, omega_sp = (np.empty_like(stick) for _ in range(4))
    for axis in range(3):
        k_p = ATTITUDE_P[axis]
        if axis == 2:
            feedforward = stick[axis] * YAW_RATE_SCALE
            command = np.cumsum(feedforward) * dt
            g = 0.0
        else:
            feedforward = np.zeros(stick.shape[1])
            command = stick[axis] * TILT_SCALE
            g = pilot_feedback
        feedback = np.zeros(pilot_lag + 1)
        feedback[0] = 1.0
        feedback[pilot_lag] += g
        loop = np.convolve(delayed_num, feedback) * k_p * dt
        denominator = np.zeros(max(len(d_diff), len(loop)))
        denominator[:len(d_diff)] += d_diff
        denominator[:len(loop)] += loop
        omega[axis] = (
            lfilter(k_p * n_diff, denominator, command)
            + lfilter(n_diff, denominator, feedforward)
            + lfilter(d_diff, denominator, d[axis])
        )
        theta[axis] = np.cumsum(omega[axis]) * dt
        theta_sp[axis] = command
        if g:
            theta_sp[axis, pilot_lag:] -= g * theta[axis, :-pilot_lag]
        omega_sp[axis] = k_p * (theta_sp[axis] - theta[axis]) + feedforward
    return omega_sp, omega, theta, theta_sp


def _velocity_profile(
    t: np.ndarray, end_in_air: bool, cruise_s: float = 16.0
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """NED velocity: climb 8..16 s, cruise in x/y from `cruise_s` to 100 s, descend 102..110 s."""
    vz = np.interp(t, [8.0, 9.0, 15.0, 16.0], [0.0, -1.5, -1.5, 0.0], left=0.0, right=0.0)
    if not end_in_air:
        vz = vz + np.interp(t, [102.0, 103.0, 109.0, 110.0], [0.0, 1.5, 1.5, 0.0],
                            left=0.0, right=0.0)
    envelope = np.interp(t, [cruise_s, cruise_s + 2.0, 98.0, 100.0], [0.0, 1.0, 1.0, 0.0],
                         left=0.0, right=0.0)
    vx = 3.0 * np.sin(2 * np.pi * (t - 16.0) / 40.0) * envelope
    vy = 2.0 * np.sin(2 * np.pi * (t - 16.0) / 25.0) * envelope
    return vx, vy, vz


def _velocity_loop(
    duration_s: float, last_step_s: float, end_in_air: bool, cruise_s: float = 16.0
) -> tuple[tuple[np.ndarray, ...], dict[str, np.ndarray]]:
    """The measured NED velocity at 50 Hz and the 10 Hz vehicle_local_position_setpoint topic.

    The velocity setpoint is the flight's profile plus a +-_VELOCITY_STEP step held for
    _VELOCITY_STEP_S on one axis at a time (north, east, down in turn, from 12 s; the sign
    alternates each round, down first going up). The measured velocity is that setpoint, held
    between its samples, through VELOCITY_WN and VELOCITY_ZETA, delayed by exactly
    VELOCITY_DELAY_S. The position setpoint integrates the held setpoint as the measured
    position integrates the measured velocity, so the position loop has the same response.
    """
    t10 = _grid(duration_s, 10.0)
    sp = np.stack(_velocity_profile(t10, end_in_air, cruise_s))
    n_steps = int((last_step_s - 12.0) // _VELOCITY_STEP_S)
    for k in range(n_steps):
        axis = k % 3
        sign = (-1) ** (k // 3) * (-1 if axis == 2 else 1)  # down: up first, so z returns
        i0 = int(round((12.0 + _VELOCITY_STEP_S * k) * 10.0))
        sp[axis, i0:i0 + int(round(_VELOCITY_STEP_S * 10.0))] += sign * _VELOCITY_STEP
    per = 5  # 50 Hz samples per 10 Hz setpoint sample
    n_pos = len(_grid(duration_s, 50.0))
    held = sp[:, np.minimum(np.arange(n_pos) // per, len(t10) - 1)]
    dt = 1.0 / 50.0
    num, den, _ = cont2discrete(
        ([VELOCITY_WN**2], [1.0, 2 * VELOCITY_ZETA * VELOCITY_WN, VELOCITY_WN**2]), dt,
        method="zoh",
    )
    lag = int(round(VELOCITY_DELAY_S * 50.0))
    delayed = np.concatenate([np.zeros((3, lag)), held[:, :-lag]], axis=1)
    measured = lfilter(num.ravel(), den, delayed, axis=1)
    position_sp = (np.cumsum(held, axis=1) / 50.0)[:, ::per]
    topic = _topic(
        t10, x=position_sp[0], y=position_sp[1], z=position_sp[2], vx=sp[0], vy=sp[1], vz=sp[2]
    )
    return tuple(measured), topic


def _gyro_fifo(
    duration_s: float, t: np.ndarray, measured: np.ndarray
) -> dict[tuple[str, int], dict[str, np.ndarray]]:
    """The sensor_gyro_fifo and 1 Hz sensor_gyro topics of the gyro_fifo knob.

    The samples tile time at 1 / GYRO_FIFO_HZ with no gap: messages of 4, each 500th of 2 (the
    last message of each second), timestamp_sample the time of a message's last sample.
    """
    t_raw = _grid(duration_s, GYRO_FIFO_HZ)
    rate = np.stack([np.interp(t_raw, t, m) for m in measured])
    rate = rate + GYRO_LINE_AMP * np.sin(2 * np.pi * GYRO_LINE_HZ * t_raw)
    counts = np.round(rate / GYRO_FIFO_SCALE).astype(np.int16)
    per_second = [4] * 499 + [2]
    samples = np.resize(per_second, len(t_raw) // 2)
    ends = np.cumsum(samples)
    samples, ends = samples[ends <= len(t_raw)], ends[ends <= len(t_raw)]
    starts = ends - samples
    m = len(samples)
    k = np.arange(32)
    valid = k[None, :] < samples[:, None]
    index = np.minimum(starts[:, None] + k[None, :], len(t_raw) - 1)
    fifo: dict[str, np.ndarray] = {
        "timestamp": t_raw[ends - 1] + 50e-6,
        "timestamp_sample": t_raw[ends - 1],
        "device_id": np.full(m, 2490402, np.uint32),
        "dt": np.full(m, 1e6 / GYRO_FIFO_HZ, np.float32),
        "scale": np.full(m, GYRO_FIFO_SCALE, np.float32),
        "samples": samples.astype(np.uint8),
    }
    for axis, c in zip("xyz", counts, strict=True):
        slots = np.where(valid, c[index], _FIFO_JUNK).astype(np.int16)
        for i in range(32):
            fifo[f"{axis}[{i}]"] = slots[:, i]
    t1 = _grid(duration_s, 1.0)
    slow = {axis: np.interp(t1, t_raw, r) for axis, r in zip("xyz", rate, strict=True)}
    return {
        ("sensor_gyro_fifo", 0): fifo,
        ("sensor_gyro", 0): _topic(t1 + 1e-4, timestamp_sample=t1, **slow),
    }


def quad_hover_log(
    duration_s: float = 120.0,
    rate_hz: float = 250.0,
    seed: int = 1,
    **overrides: float | int | bool,
) -> FlightLog:
    """A quadrotor flight with known answers.

    Arms at 5 s, takes off at 8 s, flies POSCTL then AUTO_MISSION (switch at 60 s), lands at
    110 s and disarms at 112 s (see EVENTS). Rate setpoints are doublets; the measured rate is
    the setpoint through a second-order response (natural_freq, damping) delayed by exactly
    rate_delay_s, plus noise. Overrides: the keys of DEFAULTS. `duration_s` must be at least
    113 s unless end_in_air=True.
    """
    unknown = set(overrides) - set(DEFAULTS)
    if unknown:
        raise TypeError(f"unknown override(s) {sorted(unknown)}; known: {sorted(DEFAULTS)}")
    opts = {**DEFAULTS, **overrides}
    end_in_air = bool(opts["end_in_air"])
    if not end_in_air and duration_s < EVENTS["disarm"] + 1.0:
        raise ValueError("duration_s must be at least 113 s unless end_in_air=True")
    rng = np.random.default_rng(seed)
    arm, takeoff, mission = EVENTS["arm"], EVENTS["takeoff"], EVENTS["mission"]
    land, disarm = EVENTS["land"], EVENTS["disarm"]

    # --- rates ---------------------------------------------------------------------------
    closed_loop, acro = bool(opts["closed_loop"]), bool(opts["acro"])
    if closed_loop and acro:
        raise ValueError("closed_loop and acro are exclusive")
    if float(opts["pilot_feedback"]) and not closed_loop:
        raise ValueError("pilot_feedback needs closed_loop")
    hold_offset = float(opts["hold_offset_m"])
    if hold_offset and not opts["commands"]:
        raise ValueError("hold_offset_m needs commands")
    t = _grid(duration_s, rate_hz)
    dt = 1.0 / rate_hz
    last_doublet_s = duration_s - 3.0 if end_in_air else land - 12.0
    wn, zeta = float(opts["natural_freq"]), float(opts["damping"])
    stick = None
    if closed_loop:
        lag = rate_hz * float(opts["rate_delay_s"])
        if abs(lag - round(lag)) > 1e-6:
            raise ValueError("closed_loop needs rate_delay_s a whole number of samples")
        t_stick = _grid(duration_s, STICK_HZ)
        stick = _stick_doublets(len(t_stick), last_doublet_s, float(opts["stick_end_s"]), rng)
        if opts["flat_setpoint"]:
            stick = np.zeros_like(stick)
        # The stick is sampled at STICK_HZ and held onto the fast grid.
        held = stick[:, np.minimum(np.floor(t * STICK_HZ + 1e-9).astype(int), len(t_stick) - 1)]
        disturbance = np.zeros((3, len(t)))
        if float(opts["rate_disturbance"]) > 0:
            disturbance = _lowpassed_noise(
                disturbance.shape, rate_hz, float(opts["rate_disturbance"]), rng)
        setpoint, response, angles, angles_sp = _closed_attitude_loop(
            held, disturbance, rate_hz, wn, zeta, int(round(lag)), float(opts["pilot_feedback"]))
        if float(opts["pilot_feedback"]):
            at_stick = np.minimum(np.round(t_stick * rate_hz).astype(int), len(t) - 1)
            stick[:2] = angles_sp[:2, at_stick] / TILT_SCALE
    else:
        setpoint = _rate_setpoints(t, rate_hz, last_doublet_s, rng)
        if opts["flat_setpoint"]:
            setpoint = np.zeros_like(setpoint)
        if acro:
            t_stick = _grid(duration_s, STICK_HZ)
            at_stick = np.minimum(np.round(t_stick * rate_hz).astype(int), len(t) - 1)
            stick = setpoint[:, at_stick] / ACRO_RATE_SCALE
    # Zero-order hold of a piecewise-constant input is exact at the sample instants, so the
    # response is the continuous one sampled; its first numerator coefficient is 0 (y[k]
    # reflects u[k-1]), which is the physics, not an extra delay.
    if not closed_loop:
        num, den, _ = cont2discrete(([wn * wn], [1.0, 2 * zeta * wn, wn * wn]), dt, method="zoh")
        delayed = np.stack([
            np.interp(t - float(opts["rate_delay_s"]), t, sp, left=0.0) for sp in setpoint
        ])
        response = lfilter(num.ravel(), den, delayed, axis=1)
    measured = response + rng.normal(0.0, float(opts["rate_noise"]), response.shape)
    if float(opts["rate_osc_hz"]) > 0:
        burst = (t >= 30.0) & (t < 40.0)
        measured[0] += burst * float(opts["rate_osc_amp"]) * np.sin(
            2 * np.pi * float(opts["rate_osc_hz"]) * t
        )

    if not closed_loop:
        angles = np.cumsum(measured, axis=1) * dt
        angles_sp = np.cumsum(setpoint, axis=1) * dt
    q = _euler_to_quaternion(*angles)
    q_d = _euler_to_quaternion(*angles_sp)

    # --- motors --------------------------------------------------------------------------
    armed_fast = (t >= arm) if end_in_air else (t >= arm) & (t < disarm)
    if opts["never_armed"]:
        armed_fast = np.zeros_like(armed_fast)
    if end_in_air:
        profile = np.interp(
            t, [arm, takeoff, takeoff + 1.0], [_IDLE_THROTTLE, _IDLE_THROTTLE, _HOVER_THROTTLE]
        )
    else:
        profile = np.interp(
            t,
            [arm, takeoff, takeoff + 1.0, land - 1.0, land, disarm],
            [_IDLE_THROTTLE, _IDLE_THROTTLE, _HOVER_THROTTLE, _HOVER_THROTTLE,
             _IDLE_THROTTLE, _IDLE_THROTTLE],
        )
    rate_error = setpoint - measured
    controls = np.full((12, len(t)), np.nan)
    for i, ((sx, sy), km) in enumerate(zip(_ROTOR_XY, _ROTOR_KM, strict=True)):
        mix = 0.12 * (-sy * rate_error[0] + sx * rate_error[1]) + 0.3 * km * rate_error[2]
        controls[i] = np.where(armed_fast, np.clip(profile + mix, 0.0, 1.0), 0.0)
    if float(opts["motor_saturation_s"]) > 0:
        pinned = (t >= 30.0) & (t < 30.0 + float(opts["motor_saturation_s"])) & armed_fast
        controls[0][pinned] = 1.0
    mean_throttle = np.nanmean(controls[:4], axis=0)

    # PX4's xyz_derivative: the rate's derivative through a 2nd-order low-pass at the logged
    # IMU_DGYRO_CUTOFF (causal, as on the vehicle)
    dgyro_cutoff = 20.0
    # (a log slower than 2.2 x the cutoff filters at 0.9 x its Nyquist frequency instead)
    rate_derivative = sosfilt(
        butter(2, min(dgyro_cutoff, 0.45 * rate_hz), fs=rate_hz, output="sos"),
        np.gradient(measured, dt, axis=1), axis=1)

    # --- local position (50 Hz) ----------------------------------------------------------
    t_pos = _grid(duration_s, 50.0)
    cruise_s = mission if hold_offset else 16.0
    vx, vy, vz = _velocity_profile(t_pos, end_in_air, cruise_s)
    position_setpoint = None
    if opts["velocity_loop"]:
        last_step_s = duration_s - 3.0 if end_in_air else land - 2.0
        (vx, vy, vz), position_setpoint = _velocity_loop(
            duration_s, last_step_s, end_in_air, cruise_s)
    elif hold_offset:  # the profile as the setpoint, held at 10 Hz (no steps, no response)
        position_setpoint = _velocity_loop(duration_s, 0.0, end_in_air, cruise_s)[1]
    x, y, z = (np.cumsum(v) / 50.0 for v in (vx, vy, vz))
    n_pos = len(t_pos)

    # --- slow topics (10 Hz) -------------------------------------------------------------
    t10 = _grid(duration_s, 10.0)
    armed = (t10 >= arm) if end_in_air else (t10 >= arm) & (t10 < disarm)
    landed = (t10 < takeoff) if end_in_air else (t10 < takeoff) | (t10 >= land)
    if opts["never_armed"]:
        armed = np.zeros_like(armed)
        landed = np.ones_like(landed)
    if closed_loop or acro:
        nav_state = np.full(len(t10), NAV_ALTCTL if closed_loop else NAV_ACRO, np.uint8)
    else:
        nav_state = np.where(t10 >= mission, NAV_AUTO_MISSION, NAV_POSCTL).astype(np.uint8)
    if opts["mode_flicker"]:
        nav_state[int(round(MODE_FLICKER_S * 10.0))] = NAV_AUTO_LOITER
    if opts["commands"]:
        nav_state[(t10 >= OFFBOARD_S[0]) & (t10 < OFFBOARD_S[1])] = NAV_OFFBOARD
    if hold_offset:  # the 10 Hz nav_state and setpoint, held onto the 50 Hz position
        at10 = np.minimum(np.arange(n_pos) // 5, len(t10) - 1)
        still = np.hypot(position_setpoint["vx"], position_setpoint["vy"]) == 0.0
        x = x + hold_offset * ((nav_state == NAV_POSCTL) & still)[at10]
    arming_state = np.where(armed, ARMING_ARMED, ARMING_DISARMED).astype(np.uint8)
    n10 = len(t10)
    clip_s = float(opts["accel_clip_s"])
    clip_counter = np.where((clip_s > 0) & (t10 >= clip_s), 7, 0).astype(np.uint32)
    failure_detector = np.where(
        (float(opts["failure_roll_s"]) > 0) & (t10 >= float(opts["failure_roll_s"])), 1, 0
    ).astype(np.uint16)  # FAILURE_ROLL = 1

    current = 1.0 + 48.0 * np.interp(t10, t, mean_throttle)
    voltage = np.linspace(16.4, 14.9, n10) + rng.normal(0.0, 0.003, n10)
    discharged_mah = np.cumsum(current) * 0.1 / 3.6
    capacity_mah = 5000.0

    t5 = _grid(duration_s, 5.0)
    start_utc = datetime.fromisoformat(START_TIME_UTC.replace("Z", "+00:00"))
    utc_us = (int(start_utc.timestamp() * 1e6) + np.round(t5 * 1e6)).astype(np.uint64)

    def zeros(n: int, dtype) -> np.ndarray:
        return np.zeros(n, dtype=dtype)

    topics: dict[tuple[str, int], dict[str, np.ndarray]] = {
        ("vehicle_angular_velocity", 0): _topic(
            t, **{f"xyz[{i}]": measured[i] for i in range(3)},
            **{f"xyz_derivative[{i}]": rate_derivative[i] for i in range(3)}),
        ("vehicle_rates_setpoint", 0): _topic(
            t, roll=setpoint[0], pitch=setpoint[1], yaw=setpoint[2]),
        ("vehicle_attitude", 0): _topic(
            t, **{f"q[{i}]": q[i] for i in range(4)}, quat_reset_counter=zeros(len(t), np.uint8)),
        # the collective thrust (body z, negative up) is the hover throttle profile while armed
        ("vehicle_attitude_setpoint", 0): _topic(
            t, **{f"q_d[{i}]": q_d[i] for i in range(4)},
            **{"thrust_body[0]": np.zeros(len(t)), "thrust_body[1]": np.zeros(len(t)),
               "thrust_body[2]": -np.where(armed_fast, profile, 0.0)}),
        ("actuator_motors", 0): _topic(t, **{f"control[{i}]": controls[i] for i in range(12)}),
        ("vehicle_local_position", 0): _topic(
            t_pos, x=x, y=y, z=z, vx=vx, vy=vy, vz=vz,
            xy_valid=np.ones(n_pos, np.int8), z_valid=np.ones(n_pos, np.int8),
            dist_bottom=np.maximum(-z, 0.0),
            xy_reset_counter=zeros(n_pos, np.uint8), z_reset_counter=zeros(n_pos, np.uint8),
            vxy_reset_counter=zeros(n_pos, np.uint8), vz_reset_counter=zeros(n_pos, np.uint8),
            heading_reset_counter=zeros(n_pos, np.uint8)),
        **{
            ("battery_status", k): _topic(
                t10, voltage_v=voltage - 0.4 * k, current_a=current,
                discharged_mah=discharged_mah * (1.0 + 0.2 * k),
                remaining=np.clip(1.0 - discharged_mah * (1.0 + 0.2 * k) / capacity_mah, 0.0, 1.0))
            for k in range(int(opts["battery_packs"]))
        },
        ("vehicle_status", 0): _topic(
            t10, nav_state=nav_state, arming_state=arming_state,
            vehicle_type=np.full(n10, int(opts["vehicle_type"]), np.uint8),
            is_vtol=np.full(n10, int(bool(opts["is_vtol"])), np.int8),
            failsafe=zeros(n10, np.int8), gcs_connection_lost=zeros(n10, np.int8),
            failure_detector_status=failure_detector,
            system_type=np.full(n10, 2, np.uint8)),
        ("vehicle_land_detected", 0): _topic(t10, landed=landed.astype(np.int8)),
        ("vehicle_imu_status", 0): _topic(
            t10,
            **{f"accel_clipping[{i}]": clip_counter if i == 0 else zeros(n10, np.uint32)
               for i in range(3)},
            accel_vibration_metric=0.2 + np.abs(rng.normal(0.0, 0.02, n10)),
            gyro_vibration_metric=0.01 + np.abs(rng.normal(0.0, 0.002, n10)),
            delta_angle_coning_metric=np.abs(rng.normal(0.0, 1e-4, n10))),
        ("vehicle_gps_position", 0): _topic(
            t5, fix_type=np.full(len(t5), 3, np.uint8),
            satellites_used=np.full(len(t5), 12, np.uint8),
            eph=0.8 + np.abs(rng.normal(0.0, 0.05, len(t5))), time_utc_usec=utc_us),
        ("input_rc", 0): _topic(
            t10, rc_lost=zeros(n10, np.int8), rc_failsafe=zeros(n10, np.int8)),
        ("failsafe_flags", 0): _topic(
            t10, manual_control_signal_lost=zeros(n10, np.int8)),
    }

    # Hovering well inside the motors' range, the allocator delivers all the torque asked for.
    topics[("control_allocator_status", 0)] = _topic(
        t_pos, **{f"unallocated_torque[{i}]": zeros(n_pos, np.float32) for i in range(3)})
    if position_setpoint is not None:
        topics[("vehicle_local_position_setpoint", 0)] = position_setpoint
        topics[("trajectory_setpoint", 0)] = _topic(
            position_setpoint["timestamp"],
            **{f"position[{i}]": position_setpoint[a].copy() for i, a in enumerate("xyz")},
            **{f"velocity[{i}]": position_setpoint[f"v{a}"].copy() for i, a in enumerate("xyz")})
    if stick is not None:
        topics[("manual_control_setpoint", 0)] = _topic(
            _grid(duration_s, STICK_HZ), roll=stick[0], pitch=stick[1], yaw=stick[2])
    if opts["gyro_fifo"]:
        topics.update(_gyro_fifo(duration_s, t, measured))
    if opts["commands"]:
        status = topics[("vehicle_status", 0)]
        status["nav_state_user_intention"] = status["nav_state"].copy()
        position = topics[("vehicle_local_position", 0)]
        position["ax"] = np.gradient(position["vx"], t_pos)
        position["ay"] = np.gradient(position["vy"], t_pos)
        sent = np.array([EVENTS[event] - before for before, event, _ in COMMANDS])
        ids = np.array([command for _, _, command in COMMANDS], np.uint32)
        topics[("vehicle_command", 0)] = _topic(
            sent, command=ids, from_external=np.ones(len(ids), np.uint8))
        topics[("vehicle_command_ack", 0)] = _topic(
            sent + 0.01, command=ids, result=zeros(len(ids), np.uint8))
        t_ob = np.arange(OFFBOARD_S[0] - 2.0, OFFBOARD_S[1] + 2.0, 0.1)
        topics[("offboard_control_mode", 0)] = _topic(
            t_ob, position=np.ones(len(t_ob), np.int8))
        t_sp = np.arange(OFFBOARD_S[0] - 2.0, OFFBOARD_S[1] + 2.0, 0.2)
        nan = np.full(len(t_sp), np.nan)
        stream = _topic(
            t_sp, **{"position[0]": 0.5 * (t_sp - t_sp[0]), "position[1]": zeros(len(t_sp), float),
                     "position[2]": np.full(len(t_sp), -5.0)},
            **{f"velocity[{i}]": nan for i in range(3)})
        demand = topics.get(("trajectory_setpoint", 0))
        if demand is not None:  # the flight's demand outside the stream's time
            away = (demand["timestamp"] < t_sp[0]) | (demand["timestamp"] > t_sp[-1])
            order = np.argsort(np.concatenate([demand["timestamp"][away], t_sp]), kind="stable")
            stream = {k: np.concatenate([demand[k][away], stream[k]])[order] for k in stream}
        topics[("trajectory_setpoint", 0)] = stream
    if opts["integrator_windup"]:
        roll_integ = np.where((t_pos >= 30.0) & (t_pos < 40.0), 0.95 * _INT_LIM, 0.0)
        topics[("rate_ctrl_status", 0)] = _topic(
            t_pos, rollspeed_integ=roll_integ, pitchspeed_integ=zeros(n_pos, np.float64),
            yawspeed_integ=zeros(n_pos, np.float64))

    params = {
        "SYS_AUTOSTART": 4001.0,
        "MAV_TYPE": 2.0,
        "CA_ROTOR_COUNT": 4.0,
        "MC_ROLLRATE_P": 0.15, "MC_ROLLRATE_I": 0.2, "MC_ROLLRATE_D": 0.003,
        "MC_PITCHRATE_P": 0.15, "MC_PITCHRATE_I": 0.2, "MC_PITCHRATE_D": 0.003,
        "MC_YAWRATE_P": 0.2, "MC_YAWRATE_I": 0.1, "MC_YAWRATE_D": 0.0,
        "MC_RR_INT_LIM": _INT_LIM, "MC_PR_INT_LIM": _INT_LIM, "MC_YR_INT_LIM": _INT_LIM,
    }
    if opts["gyro_fifo"]:
        params.update({"IMU_GYRO_CUTOFF": 30.0, "IMU_DGYRO_CUTOFF": 20.0, "SENS_BOARD_ROT": 0.0})
    if opts["commands"]:
        params.update(MPC_LIMITS)
    if closed_loop or acro:
        params.update({"MC_ROLL_P": 6.5, "MC_PITCH_P": 6.5, "MC_YAW_P": 2.8, "MC_YAW_WEIGHT": 0.4})
    for i, ((sx, sy), km) in enumerate(zip(_ROTOR_XY, _ROTOR_KM, strict=True)):
        params[f"CA_ROTOR{i}_PX"] = sx * _ARM_LENGTH
        params[f"CA_ROTOR{i}_PY"] = sy * _ARM_LENGTH
        params[f"CA_ROTOR{i}_PZ"] = 0.0
        params[f"CA_ROTOR{i}_KM"] = km
        params.update({f"CA_ROTOR{i}_AX": 0.0, f"CA_ROTOR{i}_AY": 0.0, f"CA_ROTOR{i}_AZ": -1.0})
    params.setdefault("IMU_DGYRO_CUTOFF", dgyro_cutoff)

    messages = [
        LogMessage(arm, "info", "[commander] Armed by RC switch"),
        LogMessage(takeoff, "info", "[commander] Takeoff detected"),
    ]
    if not (closed_loop or acro):
        messages.append(LogMessage(mission, "info", "[commander] Switched to AUTO_MISSION"))
    if not end_in_air:
        messages += [
            LogMessage(land, "info", "[commander] Landing detected"),
            LogMessage(disarm, "info", "[commander] Disarmed by landing"),
        ]

    return FlightLog(
        path=None,
        duration_s=float(duration_s),
        start_time_utc=START_TIME_UTC,
        topics=topics,
        logged_topics=sorted(topics),
        params=params,
        default_params={},
        changed_params=[],
        messages=messages,
        info={"ver_sw_release": "17826559", "sys_name": "PX4", "ver_hw": "SYNTHETIC"},
        dropouts=[(float(opts["dropout_s"]), 1.0)] if float(opts["dropout_s"]) > 0 else [],
    )


# --- the drag flight ---------------------------------------------------------------------
#
# A multicopter flying legs out and back at several speeds and yaws on two perpendicular lines,
# whose body x/y specific force is exactly EKF2's multirotor drag model (PX4 v1.15.4
# drag_fusion.cpp, Ekf::fuseDrag):
#     a_i = b_i - 0.5 rho k_eff u_i |u| - mu sqrt(rho / 1.225) u_i,  i = body x, y,
#     k_eff = |(k_x u_x, k_y u_y)| / |(u_x, u_y)|  (EKF2's blend, when both BCOEF are above 1),
# with k_i = 1 / EKF2_BCOEF_i, mu = EKF2_MCOEF, u = R_bn^T (v - (w_n, w_e, 0)) and |u| its 3D
# norm. The attitude comes from force balance: thrust along body -z, that drag and gravity give
# the flown acceleration.

DRAG_RATE_HZ = 100.0
DRAG_HEIGHT_M = 10.0
_DRAG_CLIMB_S = 7.0  # cosine climb (and descent) of DRAG_HEIGHT_M
_DRAG_RAMP_S = 2.0  # cosine speed ramps, at least
_DRAG_RAMP_RATE = 4.0  # m/s per s of ramp: longer ramps above 8 m/s keep the reversals gentle
_DRAG_STEADY_S = 5.0  # steady speed on each leg
_DRAG_SLEW_S = 4.0  # cosine yaw slew between the yaws, in a hover
_DRAG_HOVER_S = 2.0  # after the climb and before the descent
GRAVITY = 9.80665
_ATTITUDE_TOL = 1e-10  # m/s^2, max |body x/y specific force - drag model| of the solved attitude
# EKF2's model has no body z drag, so a drag too strong for the flight can be "balanced" by
# tilting until the air comes along body z; a solved tilt beyond this is refused
_MAX_TILT_DEG = 80.0

DRAG_KNOBS: dict[str, object] = {
    "bcoef": (40.0, 50.0),  # EKF2_BCOEF_X, EKF2_BCOEF_Y (kg/m^2)
    "mcoef": 0.15,  # EKF2_MCOEF (1/s)
    "wind_ne": (3.0, -2.0),  # m/s, at takeoff
    "wind_turn_deg": 0.0,  # the wind direction turns linearly by this much, takeoff to landing
    "bias_xy": (0.0, 0.0),  # m/s^2, added to the measured body x, y specific force
    "board_tilt_deg": 0.0,  # the accelerometer is rotated about body y by this much
    "accel_scale": 1.0,  # the measured specific force (all three axes) is this times the true one
    "rho": 1.18,  # kg/m^3
    "log_rho": True,  # False: no vehicle_air_data topic
    "accel_topic": "vehicle_acceleration",  # or "sensor_combined"
    "speeds": (3, 6, 9, 12),  # m/s
    "yaws_deg": (0, 90, 180, 270),
    "noise": 0.15,  # m/s^2, white, on each axis of the 100 Hz specific force
    "params": {},  # merged into FlightLog.params last
    # "airspeed" | "drag": a wind topic and the matching EKF2 parameter ("airspeed" also logs
    # airspeed_validated, the sensor's true airspeed)
    "autopilot_wind": None,
    "nose_first": False,  # True: at each yaw, only the line along the heading (air along body x)
    "seed": 1,
}


def _ramp_s(speed: float) -> float:
    return max(_DRAG_RAMP_S, speed / _DRAG_RAMP_RATE)


def _block_s(speed: float) -> float:
    """Out, reverse, back, stop: three ramps and two steady stretches."""
    return 3 * _ramp_s(speed) + 2 * _DRAG_STEADY_S


def _drag_timeline(speeds, yaws_deg, nose_first=False) -> tuple[dict[str, float], list[tuple]]:
    """The flight's events and its blocks: ("legs", t0, yaw_deg, direction (n, e), speed) and
    ("slew", t0, yaw_from_deg, yaw_to_deg). Nose first: only the line along each heading."""
    takeoff = 5.0
    t = takeoff + _DRAG_CLIMB_S + _DRAG_HOVER_S
    blocks: list[tuple] = []
    for j, yaw in enumerate(yaws_deg):
        if j:
            blocks.append(("slew", t, float(yaws_deg[j - 1]), float(yaw)))
            t += _DRAG_SLEW_S
        lines = ((1.0, 0.0), (0.0, 1.0))
        if nose_first:
            lines = ((math.cos(math.radians(yaw)), math.sin(math.radians(yaw))),)
        for direction in lines:
            for speed in speeds:
                blocks.append(("legs", t, float(yaw), direction, float(speed)))
                t += _block_s(float(speed))
    land = t + _DRAG_HOVER_S + _DRAG_CLIMB_S
    events = {"arm": 2.0, "takeoff": takeoff, "legs": takeoff + _DRAG_CLIMB_S + _DRAG_HOVER_S,
              "land": land, "disarm": land + 2.0, "end": land + 3.0}
    return events, blocks


def _cos_step(x: np.ndarray) -> np.ndarray:
    """0 -> 1 over x in 0..1 with zero slope at both ends; clipped outside."""
    return (1.0 - np.cos(np.pi * np.clip(x, 0.0, 1.0))) / 2.0


def _leg_shape(tau: np.ndarray, r: float) -> np.ndarray:
    """Speed fraction over one block with ramps of r s: ramp to +1, steady, ramp to -1, steady,
    ramp to 0. Its integral is zero, so the vehicle ends the block where it started."""
    s = _DRAG_STEADY_S
    return (_cos_step(tau / r) - 2.0 * _cos_step((tau - r - s) / r)
            + _cos_step((tau - 2 * r - 2 * s) / r))


def _attitude_from(thrust_dir: np.ndarray, yaw: np.ndarray) -> np.ndarray:
    """Body-to-NED rotations (n, 3, 3) with body z = -thrust_dir and heading `yaw` (PX4's
    bodyzToAttitude)."""
    z_b = -thrust_dir
    y_c = np.stack([-np.sin(yaw), np.cos(yaw), np.zeros_like(yaw)], axis=1)
    x_b = np.cross(y_c, z_b)
    x_b /= np.linalg.norm(x_b, axis=1, keepdims=True)
    y_b = np.cross(z_b, x_b)
    return np.stack([x_b, y_b, z_b], axis=2)


def _euler_dcm(roll: np.ndarray, pitch: np.ndarray, yaw: np.ndarray) -> np.ndarray:
    """Body-to-NED rotations (n, 3, 3) from ZYX Euler angles."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.stack([
        np.stack([cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy], axis=-1),
        np.stack([cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy], axis=-1),
        np.stack([-sp, sr * cp, cr * cp], axis=-1),
    ], axis=1)


def _solve_attitude(f_ned: np.ndarray, v_air: np.ndarray, yaw: np.ndarray, drag) -> np.ndarray:
    """Body-to-NED rotations (n, 3, 3) with heading `yaw` whose body x/y specific force,
    (R^T f_ned)_xy, equals drag(R^T v_air), shape (n, 2). Newton per sample on roll and pitch
    (Jacobian by finite differences, steps capped at 0.2 rad), from the drag-free attitude.
    Raises RuntimeError when it does not reach _ATTITUDE_TOL."""
    start = _attitude_from(f_ned / np.linalg.norm(f_ned, axis=1, keepdims=True), yaw)
    roll = np.arctan2(start[:, 2, 1], start[:, 2, 2])
    pitch = -np.arcsin(np.clip(start[:, 2, 0], -1.0, 1.0))

    def residual(roll: np.ndarray, pitch: np.ndarray) -> np.ndarray:
        r = _euler_dcm(roll, pitch, yaw)
        return (np.einsum("nji,nj->ni", r, f_ned)[:, :2]
                - drag(np.einsum("nji,nj->ni", r, v_air)))

    h = 1e-7
    error = np.inf
    for _ in range(60):
        res = residual(roll, pitch)
        error = float(np.abs(res).max())
        if error < _ATTITUDE_TOL:
            r = _euler_dcm(roll, pitch, yaw)
            thrust = -np.einsum("nji,nj->ni", r, f_ned)[:, 2]  # along body -z, per unit mass
            if np.any(thrust <= 0.0):
                raise RuntimeError(
                    "drag_flight_log: the force balance has no upright attitude (thrust would "
                    "point down); the drag is too strong for the flight")
            if np.any(r[:, 2, 2] < math.cos(math.radians(_MAX_TILT_DEG))):
                raise RuntimeError(
                    f"drag_flight_log: the force balance tilts the vehicle beyond "
                    f"{_MAX_TILT_DEG:g} deg; the drag is too strong for the flight")
            return r
        d_roll = (residual(roll + h, pitch) - res) / h
        d_pitch = (residual(roll, pitch + h) - res) / h
        det = d_roll[:, 0] * d_pitch[:, 1] - d_pitch[:, 0] * d_roll[:, 1]
        step_roll = (d_pitch[:, 1] * res[:, 0] - d_pitch[:, 0] * res[:, 1]) / det
        step_pitch = (d_roll[:, 0] * res[:, 1] - d_roll[:, 1] * res[:, 0]) / det
        scale = np.minimum(1.0, 0.2 / np.maximum(np.hypot(step_roll, step_pitch), 1e-300))
        roll = roll - scale * step_roll
        pitch = pitch - scale * step_pitch
    raise RuntimeError(
        f"drag_flight_log: the attitude did not converge (max |specific force - drag| "
        f"{error:.2e} m/s^2); the drag is too strong for the flight's accelerations")


def _dcm_to_quaternion(r: np.ndarray) -> np.ndarray:
    """PX4 quaternions [w, x, y, z], shape (4, n), from rotations (n, 3, 3); w >= 0."""
    trace = r[:, 0, 0] + r[:, 1, 1] + r[:, 2, 2]
    diagonal = np.stack([1 + trace, 1 + 2 * r[:, 0, 0] - trace, 1 + 2 * r[:, 1, 1] - trace,
                         1 + 2 * r[:, 2, 2] - trace])
    # candidate c is the quaternion scaled by 4 q_c; the largest q_c is the best conditioned
    candidates = np.stack([
        np.stack([diagonal[0], r[:, 2, 1] - r[:, 1, 2], r[:, 0, 2] - r[:, 2, 0],
                  r[:, 1, 0] - r[:, 0, 1]]),
        np.stack([r[:, 2, 1] - r[:, 1, 2], diagonal[1], r[:, 0, 1] + r[:, 1, 0],
                  r[:, 0, 2] + r[:, 2, 0]]),
        np.stack([r[:, 0, 2] - r[:, 2, 0], r[:, 0, 1] + r[:, 1, 0], diagonal[2],
                  r[:, 1, 2] + r[:, 2, 1]]),
        np.stack([r[:, 1, 0] - r[:, 0, 1], r[:, 0, 2] + r[:, 2, 0], r[:, 1, 2] + r[:, 2, 1],
                  diagonal[3]]),
    ])
    best = np.argmax(diagonal, axis=0)
    q = candidates[best, :, np.arange(r.shape[0])].T
    q = q / np.linalg.norm(q, axis=0)
    return q * np.where(q[0] < 0, -1.0, 1.0)


def _offboard_state_topics(t10: np.ndarray, events: dict[str, float]) -> dict:
    """vehicle_status (OFFBOARD throughout, a rotary wing, armed from events["arm"] to
    events["disarm"]) and vehicle_land_detected (in the air from events["takeoff"] to
    events["land"]) on the 10 Hz grid t10."""
    n10 = len(t10)
    armed = (t10 >= events["arm"]) & (t10 < events["disarm"])
    landed = (t10 < events["takeoff"]) | (t10 >= events["land"])
    return {
        ("vehicle_status", 0): _topic(
            t10, nav_state=np.full(n10, NAV_OFFBOARD, np.uint8),
            nav_state_user_intention=np.full(n10, NAV_OFFBOARD, np.uint8),
            arming_state=np.where(armed, ARMING_ARMED, ARMING_DISARMED).astype(np.uint8),
            vehicle_type=np.ones(n10, np.uint8), is_vtol=np.zeros(n10, np.int8),
            failsafe=np.zeros(n10, np.int8), gcs_connection_lost=np.zeros(n10, np.int8),
            failure_detector_status=np.zeros(n10, np.uint16),
            system_type=np.full(n10, 2, np.uint8)),
        ("vehicle_land_detected", 0): _topic(t10, landed=landed.astype(np.int8)),
    }


def _local_position_topic(t: np.ndarray, pos: np.ndarray, vel: np.ndarray) -> dict:
    """vehicle_local_position from NED positions and velocities (n, 3), valid throughout, the
    ground at z = 0."""
    n = len(t)
    return _topic(
        t, x=pos[:, 0], y=pos[:, 1], z=pos[:, 2], vx=vel[:, 0], vy=vel[:, 1], vz=vel[:, 2],
        xy_valid=np.ones(n, np.int8), z_valid=np.ones(n, np.int8), dist_bottom=-pos[:, 2],
        **{f"{name}_reset_counter": np.zeros(n, np.uint8)
           for name in ("xy", "z", "vxy", "vz", "heading")})


def drag_specific_force(u: np.ndarray, rho: float, k: np.ndarray, mu: float) -> np.ndarray:
    """EKF2's drag specific force (n, 2) on body x, y, from the body air velocity (n, 3), as
    Ekf::fuseDrag predicts it: |u| is the 3D norm, and k_i = 1/BCOEF_i (0 for a BCOEF of 1 or
    less, which EKF2 does not use) is blended to |(k_x u_x, k_y u_y)| / |(u_x, u_y)| on both
    axes when both BCOEF are above 1."""
    k = np.where(np.asarray(k) < 1.0, np.asarray(k, dtype=np.float64), 0.0)  # BCOEF > 1
    speed = np.linalg.norm(u, axis=1)[:, None]
    k_eff = np.broadcast_to(k, u[:, :2].shape)
    if k[0] > 0.0 and k[1] > 0.0:
        horizontal = np.hypot(u[:, 0], u[:, 1])
        blend = np.hypot(k[0] * u[:, 0], k[1] * u[:, 1]) / np.where(horizontal > 0.0,
                                                                     horizontal, 1.0)
        k_eff = blend[:, None]
    return -0.5 * rho * k_eff * u[:, :2] * speed - mu * math.sqrt(rho / 1.225) * u[:, :2]


# Times (s) of the default drag flight's events: arm, takeoff, first leg, land, disarm, end.
DRAG_EVENTS: dict[str, float] = _drag_timeline(DRAG_KNOBS["speeds"], DRAG_KNOBS["yaws_deg"])[0]


def drag_flight_log(**overrides) -> FlightLog:
    """A multicopter drag flight with known EKF2 drag coefficients, wind, bias and density.

    Arms at 2 s, takes off at 5 s and climbs DRAG_HEIGHT_M in 7 s. Then, at each yaw, on a
    north-south and then an east-west line, one block per speed: a cosine ramp to the speed,
    5 s steady, a ramp to the reverse speed, 5 s steady, a ramp to a stop (out and back, ending
    where it started); ramps last 2 s, or speed / (4 m/s^2) when that is longer. Between yaws it
    hovers through a 4 s yaw slew. Then it descends in 7 s, lands, and disarms 2 s later
    (DRAG_EVENTS holds the default times; 580 s in all). OFFBOARD throughout. Knobs: the keys
    of DRAG_KNOBS.

    The 100 Hz attitude is solved per sample from force balance (Newton: the drag depends on
    the attitude), so the body x/y specific force is the drag model to 1e-10 m/s^2 while
    airborne; RuntimeError if it cannot be solved. The measured specific force is that, rotated
    about body y by board_tilt_deg and scaled by accel_scale, plus bias_xy and white noise.
    """
    unknown = set(overrides) - set(DRAG_KNOBS)
    if unknown:
        raise TypeError(f"unknown override(s) {sorted(unknown)}; known: {sorted(DRAG_KNOBS)}")
    o = {**DRAG_KNOBS, **overrides}
    if o["accel_topic"] not in ("vehicle_acceleration", "sensor_combined"):
        raise ValueError(f"unknown accel_topic {o['accel_topic']!r}")
    if o["autopilot_wind"] not in (None, "airspeed", "drag"):
        raise ValueError(f"unknown autopilot_wind {o['autopilot_wind']!r}")
    rng = np.random.default_rng(int(o["seed"]))
    rho, mu = float(o["rho"]), float(o["mcoef"])
    k = 1.0 / np.asarray(o["bcoef"], dtype=np.float64)
    events, blocks = _drag_timeline(o["speeds"], o["yaws_deg"], bool(o["nose_first"]))
    takeoff, land, end = events["takeoff"], events["land"], events["end"]

    # --- trajectory (100 Hz) -------------------------------------------------------------
    t = _grid(end, DRAG_RATE_HZ)
    n = len(t)
    vel = np.zeros((n, 3))
    yaw = np.full(n, math.radians(float(o["yaws_deg"][0])))
    for block in blocks:
        if block[0] == "legs":
            _, t0, yaw_deg, direction, speed = block
            inside = (t >= t0) & (t < t0 + _block_s(speed))
            shape = speed * _leg_shape(t[inside] - t0, _ramp_s(speed))
            vel[inside, 0] = shape * direction[0]
            vel[inside, 1] = shape * direction[1]
        else:
            _, t0, y0, y1 = block
            after = t >= t0
            yaw[after] = math.radians(y0) + math.radians(y1 - y0) * _cos_step(
                (t[after] - t0) / _DRAG_SLEW_S)
    z = -DRAG_HEIGHT_M * (_cos_step((t - takeoff) / _DRAG_CLIMB_S)
                          - _cos_step((t - land + _DRAG_CLIMB_S) / _DRAG_CLIMB_S))
    vel[:, 2] = np.gradient(z, t)
    pos = np.zeros((n, 3))
    pos[1:, :2] = np.cumsum(vel[1:, :2] + vel[:-1, :2], axis=0) / (2.0 * DRAG_RATE_HZ)
    pos[:, 2] = z
    a_kin = np.gradient(vel, t, axis=0)
    airborne = ((t >= takeoff) & (t < land))[:, None]

    # --- wind and force balance ----------------------------------------------------------
    turn = math.radians(float(o["wind_turn_deg"])) * np.clip(
        (t - takeoff) / (land - takeoff), 0.0, 1.0)
    wn0, we0 = (float(w) for w in o["wind_ne"])
    wind = np.stack([wn0 * np.cos(turn) - we0 * np.sin(turn),
                     wn0 * np.sin(turn) + we0 * np.cos(turn), np.zeros(n)], axis=1)
    f_ned = a_kin - np.array([0.0, 0.0, GRAVITY])
    r = _solve_attitude(
        f_ned, vel - wind, yaw, lambda u: drag_specific_force(u, rho, k, mu) * airborne)
    q = _dcm_to_quaternion(r)
    specific = np.einsum("nji,nj->ni", r, f_ned)  # x, y: the drag at this attitude
    tilt = math.radians(float(o["board_tilt_deg"]))
    c, s = math.cos(tilt), math.sin(tilt)
    measured = specific @ np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]).T
    measured *= float(o["accel_scale"])  # a scale error: before the bias and the noise
    measured[:, :2] += np.asarray(o["bias_xy"], dtype=np.float64)
    measured += rng.normal(0.0, float(o["noise"]), measured.shape)
    w_skew = np.einsum("nji,njk->nik", r, np.gradient(r, t, axis=0))  # R^T dR/dt
    rates = np.stack([w_skew[:, 2, 1], w_skew[:, 0, 2], w_skew[:, 1, 0]])

    # --- topics --------------------------------------------------------------------------
    t_pos = _grid(end, 50.0)
    at_pos = np.round(t_pos * DRAG_RATE_HZ).astype(int)
    t10 = _grid(end, 10.0)
    at10 = np.round(t10 * DRAG_RATE_HZ).astype(int)
    n10 = len(t10)
    topics: dict[tuple[str, int], dict[str, np.ndarray]] = {
        **_offboard_state_topics(t10, events),
        ("vehicle_local_position", 0): _local_position_topic(t_pos, pos[at_pos], vel[at_pos]),
        ("vehicle_attitude", 0): _topic(
            t, **{f"q[{i}]": q[i] for i in range(4)}, quat_reset_counter=np.zeros(n, np.uint8)),
        ("vehicle_angular_velocity", 0): _topic(t, **{f"xyz[{i}]": rates[i] for i in range(3)}),
    }
    if o["accel_topic"] == "vehicle_acceleration":
        topics[("vehicle_acceleration", 0)] = _topic(
            t, **{f"xyz[{i}]": measured[:, i] for i in range(3)})
    else:
        topics[("sensor_combined", 0)] = _topic(
            t, **{f"accelerometer_m_s2[{i}]": measured[:, i] for i in range(3)},
            **{f"gyro_rad[{i}]": rates[i] for i in range(3)})
    if o["log_rho"]:
        topics[("vehicle_air_data", 0)] = _topic(
            t10, rho=np.full(n10, rho), baro_alt_meter=-pos[at10, 2])
    if o["autopilot_wind"] is not None:  # the estimator's wind, here the true one
        topics[("wind", 0)] = _topic(
            t10, windspeed_north=wind[at10, 0], windspeed_east=wind[at10, 1],
            variance_north=np.full(n10, 0.1), variance_east=np.full(n10, 0.1))
    if o["autopilot_wind"] == "airspeed":  # the sensor EKF2 took the wind from
        air_speed = np.linalg.norm((vel - wind)[at10], axis=1)
        topics[("airspeed_validated", 0)] = _topic(
            t10, true_airspeed_m_s=air_speed, calibrated_airspeed_m_s=air_speed,
            indicated_airspeed_m_s=air_speed)

    params = {
        "SYS_AUTOSTART": 1100.0, "MAV_TYPE": 2.0, "CA_ROTOR_COUNT": 4.0,
        "EKF2_ARSP_THR": 5.0 if o["autopilot_wind"] == "airspeed" else 0.0,
        "EKF2_DRAG_CTRL": 1.0 if o["autopilot_wind"] == "drag" else 0.0,
    }
    params.update({name: float(value) for name, value in dict(o["params"]).items()})
    messages = [
        LogMessage(events["arm"], "info", "[commander] Armed by external command"),
        LogMessage(takeoff, "info", "[commander] Takeoff detected"),
        LogMessage(land, "info", "[commander] Landing detected"),
        LogMessage(events["disarm"], "info", "[commander] Disarmed by landing"),
    ]
    return FlightLog(
        path=None, duration_s=float(end), start_time_utc=START_TIME_UTC, topics=topics,
        logged_topics=sorted(topics), params=params, default_params={}, changed_params=[],
        messages=messages,
        info={"ver_sw_release": "17826559", "sys_name": "PX4", "ver_hw": "SYNTHETIC"},
        dropouts=[],
    )


# --- the model flight --------------------------------------------------------------------
#
# A multicopter whose rotational dynamics and vertical channel are exactly the vehicle model's
# reduced form (docs/design/2026-11-22-vehicle-model-multicopter.md, "Model and fit"), simulated
# at MODEL_SIM_HZ. Per rotor, a delay tau_d then a first-order lag tau_m on the command u:
#     tau_m dub/dt = u(t - tau_d) - ub,   f = (1 - a) ub + a ub^2,   g = f (V / V_ref)^c
# and thrust T_max g along body -z. In the air:
#     f_z  = -(T_max/m) sum g - mu_z w_z            (w_z: body z ground velocity, no wind)
#     wdot = (T_max/I_xx sum -y g, T_max/I_yy sum x g, T_max kappa/I_zz sum s g) - d w
#            + (l v_y, m v_x, 0) + b                (l, m: speed_moment, 0 by default)
# with s the spin. Nothing else: no gyroscopic term, no body x/y force, no other torque.

MODEL_SIM_HZ = 1000.0
MODEL_CONTROL_HZ = 250.0  # the controller's rate; each command is held until the next
MODEL_HEIGHT_M = 10.0
MODEL_KM = 0.05  # |CA_ROTORn_KM| logged: PX4's allocation value, not kappa
MODEL_GYRO_CUTOFF_HZ = 40.0  # IMU_GYRO_CUTOFF's default: the gyro noise's low-pass
# rad/s per axis, model_flight_log's default gyro noise, fed back: least squares then comes out
# 8 to 10 % low on the roll and pitch effectiveness and 12 to 15 % on their damping (seed 1),
# SIH's size (the record's R-8); yaw is kept small (its doublets are small)
GYRO_FEEDBACK_NOISE = (0.07, 0.07, 0.01)

MODEL_KNOBS: dict[str, object] = {
    "t_max_n": 5.0,  # N, one rotor's thrust at full command and V_ref
    "mass_kg": 1.0,
    "a": 0.3,  # thrust curve: f = (1 - a) ub + a ub^2
    # THR_MDL_FAC logged: the controller's curve inversion, and what actuator_motors is logged
    # through (the logged thrust demand is (1 - f) c + f c^2 of the ESC command c, as PX4 does)
    "thr_mdl_fac_param": 0.3,
    "volt_exp": 1.0,  # c in (V / V_ref)^c
    "v_start": 16.8,  # V at the log's start, falling linearly to v_end at its end
    "v_end": 14.8,
    "voltage": True,  # False: thrust ignores the voltage and no battery_status is logged
    "tau_m": 0.04,  # s, motor lag
    "tau_d": 0.012,  # s, motor delay (rounded to the 1 ms simulation step)
    "inertia": (0.025, 0.028, 0.045),  # kg m^2, xx yy zz
    "kappa": 0.016,  # m, rotor torque per thrust
    "damping": (0.8, 0.8, 0.5),  # 1/s, d per axis (D / I)
    "mu_z": 0.6,  # 1/s, body z drag
    "trim": (0.3, -0.2, 0.1),  # rad/s^2, b per axis
    # (roll per body y velocity, pitch per body x velocity), rad/s^2 per m/s: the moment of the
    # air flowing across the rotors (speed stability: negative in roll, positive in pitch)
    "speed_moment": (0.0, 0.0),
    "positions": ((0.2, 0.2), (-0.2, -0.2), (0.2, -0.2), (-0.2, 0.2)),  # m, body x y, CA order
    "spins": (1, 1, -1, -1),  # the sign of CA_ROTORn_KM
    "rate_hz": 250.0,  # vehicle_angular_velocity, vehicle_acceleration, vehicle_attitude
    "motor_rate_hz": 250.0,  # actuator_motors
    "duration_s": 300.0,
    "doublets": True,  # rate doublets on roll, pitch, yaw in turn
    # None: the doublets are of the rate setpoint. Three amplitudes in rad (roll, pitch, yaw; 0
    # for an axis with none): the doublets are steps of the attitude setpoint instead, with the
    # same timing, so they are in the logged q_d (what a replay of the attitude setpoint flies)
    "angle_doublets": None,
    "vertical_steps": True,  # altitude steps of +-2 m, every 20 s
    # hover_thrust_estimate is the true hover thrust demand (the hover ESC command through
    # THR_MDL_FAC, in actuator_motors' units, as PX4 estimates it) times 1 + this
    "hover_thrust_error": 0.0,
    # None, or (start s, duration s, rate rad/s): with angle_doublets, the yaw setpoint turns
    # at rate over that time on top of the doublets, fed forward into the yaw rate setpoint as
    # PX4's attitude loop does, and vehicle_attitude_setpoint logs yaw_sp_move_rate (the rate in
    # the turn, 0 elsewhere); the default flight logs no yaw_sp_move_rate
    "yaw_turn": None,
    "dgyro_cutoff_hz": 30.0,  # IMU_DGYRO_CUTOFF, the xyz_derivative filter
    "wdot_noise": 0.5,  # rad/s^2, white, on the logged xyz_derivative
    # rad/s, white gyro noise per logged sample (a number, or one per axis), which the rate loop
    # sees and feeds back into the motor commands: logged in the angular velocity and, as its
    # differences, in xyz_derivative (as PX4 does). The default biases an ordinary least squares
    # fit about as SIH's gyro noise does (the record's R-8)
    "gyro_feedback_noise": GYRO_FEEDBACK_NOISE,
    "fz_noise": 0.3,  # m/s^2, white, on the logged specific force
    "seed": 1,
}

_MODEL_CLIMB_S = 6.0  # cosine climb to MODEL_HEIGHT_M
_MODEL_DESCENT_S = 8.0  # cosine descent to 1 m below the ground, ending at the landing
_MODEL_SETTLE_S = 2.0  # between the climb and the programme, and the programme and the descent
_MODEL_IDLE = 0.1  # command while armed on the ground
_MODEL_DOUBLET_EVERY_S = 6.0
_MODEL_DOUBLET_HALF_S = 0.5
_MODEL_DOUBLET_RATE = (1.0, 1.0, 0.4)  # rad/s, roll pitch yaw
_MODEL_STEP_EVERY_S = 20.0
_MODEL_STEPS_M = (2.0, -2.0)  # altitude offsets, in turn
_MODEL_KP_XY, _MODEL_KD_XY = 0.8, 1.5  # position loop, 1/s^2 and 1/s
_MODEL_KP_Z, _MODEL_KD_Z = 3.0, 2.5
_MODEL_AZ_MAX = 5.0  # m/s^2, the altitude loop's acceleration limit
_MODEL_TILT_MAX = 0.3  # rad, the position loop's tilt limit
_MODEL_K_ATT = (5.0, 5.0, 3.0)  # 1/s, attitude error to rate setpoint
_MODEL_K_RATE = (12.0, 12.0, 3.0)  # 1/s, rate error to angular acceleration demand
# angular acceleration demand per unit of the logged (filtered, noisy) rate derivative, PX4's
# rate D term: what feeds the gyro's noise back most directly, as on SIH. Without noise it
# changes nothing the fit sees; with it, it is what biases least squares as SIH does (a gain of
# 1 gives a 1.5 % bias at the default noise, 2.5 gives 8 to 10 %; 3 makes the loop ring)
_MODEL_K_D = (2.5, 2.5, 0.0)


def model_events(duration_s: float) -> dict[str, float]:
    """The model flight's events (s): arm, takeoff, programme start and end, descent, land,
    disarm."""
    takeoff = 5.0
    land = duration_s - 3.0
    descent = land - _MODEL_DESCENT_S
    return {"arm": 2.0, "takeoff": takeoff,
            "programme": takeoff + _MODEL_CLIMB_S + _MODEL_SETTLE_S,
            "programme_end": descent - _MODEL_SETTLE_S, "descent": descent, "land": land,
            "disarm": land + 2.0}


def _model_references(t: np.ndarray, ev: dict[str, float], doublets: bool, steps: bool,
                      amplitudes=None):
    """Height above the ground (m) and the doublets (3, n) at times t, of the amplitudes per
    axis (None: _MODEL_DOUBLET_RATE, read at the call, so a test may patch it)."""
    if amplitudes is None:
        amplitudes = _MODEL_DOUBLET_RATE
    height = (MODEL_HEIGHT_M * _cos_step((t - ev["takeoff"]) / _MODEL_CLIMB_S)
              - (MODEL_HEIGHT_M + 1.0) * _cos_step((t - ev["descent"]) / _MODEL_DESCENT_S))
    start, end = ev["programme"], ev["programme_end"]
    inside = (t >= start) & (t < end)
    if steps:
        block = np.floor((t - start) / _MODEL_STEP_EVERY_S).astype(int) % len(_MODEL_STEPS_M)
        height = height + np.where(inside, np.asarray(_MODEL_STEPS_M)[block], 0.0)
    rates = np.zeros((3, len(t)))
    k = 0
    while doublets and start + _MODEL_DOUBLET_EVERY_S * k + 2 * _MODEL_DOUBLET_HALF_S <= end:
        t0 = start + _MODEL_DOUBLET_EVERY_S * k
        axis, sign = k % 3, (-1.0) ** (k // 3)
        amplitude = sign * amplitudes[axis]
        rates[axis, (t >= t0) & (t < t0 + _MODEL_DOUBLET_HALF_S)] = amplitude
        rates[axis, (t >= t0 + _MODEL_DOUBLET_HALF_S)
              & (t < t0 + 2 * _MODEL_DOUBLET_HALF_S)] = -amplitude
        k += 1
    return height, rates


def _curve_inverse(thrust: float, a: float) -> float:
    """The command whose (1 - a) u + a u^2 is `thrust` (PX4's THR_MDL_FAC inversion)."""
    if a <= 0.0:
        return thrust
    return (-(1.0 - a) + math.sqrt((1.0 - a) ** 2 + 4.0 * a * thrust)) / (2.0 * a)


def _zyx_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """The quaternion (w, x, y, z) of ZYX Euler angles (rad)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cyw, syw = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cyw + sr * sp * syw, sr * cp * cyw - cr * sp * syw,
            cr * sp * cyw + sr * cp * syw, cr * cp * syw - sr * sp * cyw)


def model_flight_log(**overrides) -> FlightLog:
    """A multicopter flight whose dynamics are exactly the vehicle model with known
    coefficients (the knobs of MODEL_KNOBS; see the equations above this function).

    Arms at 2 s, takes off at 5 s and climbs MODEL_HEIGHT_M in 6 s; after 2 s, the programme:
    rate doublets (0.5 s each sign) on roll, pitch and yaw in turn every 6 s, and altitude
    steps to 2 m above and 2 m below MODEL_HEIGHT_M in turn every 20 s (the summed command then
    spans about 0.3 to 0.8); 2 s after it, it descends in 8 s, lands 3 s before the end and
    disarms 2 s after landing (model_events). OFFBOARD throughout.

    Simulated at MODEL_SIM_HZ (semi-implicit Euler; the lag exact for the held input; tau_d
    rounded to the step); a controller at MODEL_CONTROL_HZ (position and altitude PD loops on the
    true state, a P attitude loop, a rate loop plus the doublets: P on the gyro's rate, D on its
    filtered derivative, both noisy, so the gyro's noise is fed back into the commands as PX4's
    rate loop does on SIH) asks for collective and angular
    accelerations, allocated with the pseudo-inverse of the mixing matrix (rows: 1, -y, x, s)
    and inverted through thr_mdl_fac_param, clipped to [0, 1] (a doublet during an altitude step
    can pin a motor at 1 briefly: about 0.13 s once in the default flight). On the ground the
    vehicle is held still (no rotation, specific force -g), so the equations hold in the air
    only.

    V_ref is the median of the logged 10 Hz battery voltage between takeoff and landing. The
    gyro's noise is gyro_feedback_noise per sample at rate_hz (from its own random stream, so
    the other draws do not move with it) through a 2nd-order low-pass at MODEL_GYRO_CUTOFF_HZ;
    the logged angular velocity is the true one plus it, and the logged xyz_derivative is the
    true wdot plus the noise's differences, sampled at rate_hz through a causal 2nd-order
    Butterworth at dgyro_cutoff_hz (at fs = rate_hz), plus wdot_noise (not fed back); the
    controller reads the latest of both. The rate setpoint (attitude loop plus doublet) is logged
    in vehicle_rates_setpoint at MODEL_CONTROL_HZ, and so is vehicle_attitude_setpoint: q_d the
    attitude the attitude loop tracks (yaw 0, but for angle_doublets' yaw), thrust_body (0, 0,
    -collective), the collective the mean thrust demand over the rotors before the
    thr_mdl_fac_param inversion (0 to 1, as PX4's); level and 0 on the ground. With
    angle_doublets the doublets are steps of that attitude instead of the rate setpoint's (same
    timing). The specific force is sampled at rate_hz
    plus fz_noise. Attitude and the 50 Hz local position are logged without noise;
    actuator_motors holds the thrust demand in force at each instant:
    the ESC command c that drives the motors, logged as (1 - f) c + f c^2 with f =
    thr_mdl_fac_param (PX4 applies THR_MDL_FAC after actuator_motors, in the output module)
    (NaN past the rotor count).
    """
    return _model_flight(_model_knobs(overrides))


def _model_knobs(overrides: dict) -> dict:
    """MODEL_KNOBS with the overrides; TypeError naming an unknown one."""
    unknown = set(overrides) - set(MODEL_KNOBS)
    if unknown:
        raise TypeError(f"unknown override(s) {sorted(unknown)}; known: {sorted(MODEL_KNOBS)}")
    return {**MODEL_KNOBS, **overrides}


@dataclass(frozen=True)
class _Replay:
    """What turns model_flight_log's flight into a replay of a plan (replay_pair): its events,
    its height above the ground (a function of the controller's times), the segments flown in
    Offboard (start tick at MODEL_CONTROL_HZ, ticks flown, the plan's samples) and the knobs the
    controller was tuned for (the real vehicle's: PX4's gains do not change with the simulated
    physics)."""

    events: dict[str, float]
    height: Callable[[np.ndarray], np.ndarray]
    segments: list[tuple[int, int, object]]  # (first tick, ticks flown, replay.Segment)
    controller: dict
    sample_hz: float  # the plan's samples per second (REPLAY_HZ)
    # the plan's yaw rate: None, not flown and no yaw_sp_move_rate logged; True, fed forward
    # in each segment and logged (0 outside them); False, not flown and logged NaN
    feed_forward: bool | None = None


def _model_flight(o: dict, replay: _Replay | None = None) -> FlightLog:
    """model_flight_log's flight of the knobs o; with replay, the replay's flight instead: no
    programme, the height replay.height over the position loop (in HOLD), and in each of its
    segments (in OFFBOARD) the plan's attitude and thrust in place of the position and altitude
    loops, as flown (no tilt compensation: the thrust is the collective as logged)."""
    positions = np.asarray(o["positions"], dtype=np.float64)
    spins = np.asarray(o["spins"], dtype=np.float64)
    n_rot = len(spins)
    if (positions.ndim != 2 or positions.shape != (n_rot, 2) or not 1 <= n_rot <= 12
            or not np.all(np.abs(spins) == 1.0)):
        raise ValueError("positions must be (x, y) pairs, one per spin, at most 12, spins +-1")
    duration = float(o["duration_s"])
    ev = model_events(duration) if replay is None else replay.events
    if replay is None and ev["programme_end"] <= ev["programme"]:
        raise ValueError("duration_s is too short for the flight")
    rng = np.random.default_rng(int(o["seed"]))
    t_max, mass = float(o["t_max_n"]), float(o["mass_kg"])
    a, c = float(o["a"]), float(o["volt_exp"])
    a_ctrl = float(o["thr_mdl_fac_param"])
    ixx, iyy, izz = (float(v) for v in o["inertia"])
    kappa, mu_z = float(o["kappa"]), float(o["mu_z"])
    d_x, d_y, d_z = (float(v) for v in o["damping"])
    b_x, b_y, b_z = (float(v) for v in o["trim"])
    tau_m = float(o["tau_m"])

    # --- voltage ---------------------------------------------------------------------------
    sim_dt = 1.0 / MODEL_SIM_HZ
    n_steps = int(round(duration * MODEL_SIM_HZ))
    t_sim = np.arange(n_steps) / MODEL_SIM_HZ
    t10 = _grid(duration, 10.0)
    v_start, v_end = float(o["v_start"]), float(o["v_end"])

    def volts(t: np.ndarray) -> np.ndarray:
        return v_start + (v_end - v_start) * t / duration

    v10 = volts(t10)
    if o["voltage"]:
        v_ref = float(np.median(v10[(t10 >= ev["takeoff"]) & (t10 < ev["land"])]))
        vfac = ((volts(t_sim) / v_ref) ** c).tolist()
    else:
        vfac = [1.0] * n_steps

    # --- controller references, mixing ----------------------------------------------------
    per = int(round(MODEL_SIM_HZ / MODEL_CONTROL_HZ))
    t_ctrl = np.arange(0, n_steps, per) / MODEL_SIM_HZ
    offboard = None  # per controller tick: the replayed (roll, pitch, yaw, thrust), or None
    # per controller tick: the yaw rate fed forward (rad/s; None: none) and the logged
    # yaw_sp_move_rate (None: not logged)
    ff_ticks = ff_logged = None
    if replay is None:
        height_ref, doublet = _model_references(t_ctrl, ev, bool(o["doublets"]),
                                                bool(o["vertical_steps"]))
    else:
        height_ref, doublet = replay.height(t_ctrl), np.zeros((3, len(t_ctrl)))
        offboard = [None] * len(t_ctrl)
        ff_plan = np.zeros(len(t_ctrl))
        ticks_per_sample = int(round(MODEL_CONTROL_HZ / replay.sample_hz))
        for first, flown, segment in replay.segments:
            for jc in range(first, min(first + flown, len(t_ctrl))):
                k = (jc - first) // ticks_per_sample
                offboard[jc] = (math.radians(segment.roll_deg[k]),
                                math.radians(segment.pitch_deg[k]),
                                math.radians(segment.yaw_deg[k]), segment.thrust[k])
                ff_plan[jc] = math.radians(segment.yaw_rate_deg_s[k])
        if replay.feed_forward:
            ff_ticks = ff_logged = ff_plan.tolist()
        elif replay.feed_forward is not None:
            ff_logged = [math.nan] * len(t_ctrl)
    angle_dbl = None  # the attitude doublets (rad, per axis), in place of the rate doublets
    if replay is None and o["angle_doublets"] is not None:
        amplitudes = tuple(float(v) for v in o["angle_doublets"])
        if len(amplitudes) != 3:
            raise ValueError("angle_doublets must be three amplitudes in rad: roll, pitch, yaw")
        angle_dbl = [row.tolist() for row in _model_references(
            t_ctrl, ev, bool(o["doublets"]), False, amplitudes)[1]]
        doublet = np.zeros_like(doublet)
    turn_yaw = None  # per controller tick: yaw_turn's yaw (rad), added to the yaw doublet
    if replay is None and o["yaw_turn"] is not None:
        if angle_dbl is None:
            raise ValueError("yaw_turn needs angle_doublets")
        start, length, rate = (float(v) for v in o["yaw_turn"])
        turn_yaw = (rate * np.clip(t_ctrl - start, 0.0, length)).tolist()
        ff_ticks = ff_logged = np.where((t_ctrl >= start) & (t_ctrl < start + length), rate,
                                        0.0).tolist()
    z_ref = (-height_ref).tolist()
    dbl_x, dbl_y, dbl_z = (row.tolist() for row in doublet)
    xs, ys = positions[:, 0], positions[:, 1]
    mixing = np.vstack([np.ones(n_rot), -ys, xs, spins])  # (collective, roll, pitch, yaw)
    alloc = np.linalg.pinv(mixing).tolist()  # (n_rot, 4)
    k_ax, k_ay, k_az = _MODEL_K_ATT
    k_rx, k_ry, k_rz = _MODEL_K_RATE
    rotors = list(zip((-ys).tolist(), xs.tolist(), spins.tolist(), strict=True))

    # --- simulation -------------------------------------------------------------------------
    nd = int(round(float(o["tau_d"]) * MODEL_SIM_HZ))
    lag = math.exp(-sim_dt / tau_m) if tau_m > 0.0 else 0.0
    l_v, m_u = (float(v) for v in o["speed_moment"])
    c_lin, c_sq = 1.0 - a, a
    tm_over_m = t_max / mass
    k_x, k_y, k_z = t_max / ixx, t_max / iyy, t_max * kappa / izz
    # what the controller's gains were tuned for: the vehicle itself, or a replay's real vehicle
    ctrl = o if replay is None else {**o, **replay.controller}
    c_t_max, c_mass = float(ctrl["t_max_n"]), float(ctrl["mass_kg"])
    c_ixx, c_iyy, c_izz = (float(v) for v in ctrl["inertia"])
    c_kappa = float(ctrl["kappa"])
    c_tm_over_m = c_t_max / c_mass
    zero = [0.0] * n_rot
    idle = [_MODEL_IDLE] * n_rot
    cmds: list[list[float]] = []
    ub = [0.0] * n_rot
    rate_hz, motor_rate_hz = float(o["rate_hz"]), float(o["motor_rate_hz"])
    i_rate = np.round(_grid(duration, rate_hz) * MODEL_SIM_HZ).astype(int)
    gyro_std = np.broadcast_to(np.asarray(o["gyro_feedback_noise"], dtype=np.float64), (3,))
    gyro_noise = np.random.default_rng([int(o["seed"]), 1]).normal(
        0.0, 1.0, (len(i_rate), 3)) * gyro_std
    # through the gyro's own low-pass (PX4's IMU_GYRO_CUTOFF), as the controller and the log see it
    gyro_noise = sosfilt(butter(2, min(MODEL_GYRO_CUTOFF_HZ, 0.45 * rate_hz), fs=rate_hz,
                                output="sos"), gyro_noise, axis=0)
    # the gyro sample the controller reads at each tick: the latest logged one
    seen = gyro_noise[np.maximum(np.searchsorted(i_rate, np.arange(0, n_steps, per),
                                                 side="right") - 1, 0)].tolist()
    # the gyro's noise reaches xyz_derivative as its differences, through the derivative filter;
    # the controller's D term reads the latest filtered sample (the filter runs in the loop)
    noise_rate = np.diff(gyro_noise, axis=0, prepend=gyro_noise[:1]) * rate_hz
    sos = butter(2, min(float(o["dgyro_cutoff_hz"]), 0.45 * rate_hz), fs=rate_hz, output="sos")
    fb0, fb1, fb2, _, fa1, fa2 = sos[0].tolist()
    filt = [[0.0, 0.0] for _ in range(3)]  # per axis, the filter's state (direct form II T)
    dmeas = [0.0, 0.0, 0.0]  # the latest filtered derivative, as logged without wdot_noise
    noise_rate_l = noise_rate.tolist()
    is_rate = np.zeros(n_steps, dtype=bool)
    is_rate[i_rate] = True
    is_rate = is_rate.tolist()
    k_rate_sample = 0

    def derivative_sample(wd: tuple[float, float, float], k: int) -> None:
        for i in range(3):
            x = wd[i] + noise_rate_l[k][i]
            st = filt[i]
            y = fb0 * x + st[0]
            st[0] = fb1 * x - fa1 * y + st[1]
            st[1] = fb2 * x - fa2 * y
            dmeas[i] = y

    k_dx, k_dy, k_dz = _MODEL_K_D
    rate_sp: list[tuple[float, float, float]] = []
    # per controller tick: the attitude the attitude loop tracks (q_d) and the collective, the
    # mean thrust demand over the rotors before the THR_MDL_FAC inversion
    att_sp: list[tuple[float, float, float, float, float]] = []
    i_pos = np.round(_grid(duration, 50.0) * MODEL_SIM_HZ).astype(int)
    need = np.zeros(n_steps, dtype=bool)
    need[i_rate] = need[i_pos] = True
    need = need.tolist()
    rec_i: list[int] = []
    rec: list[tuple] = []
    takeoff, descent, land, arm, disarm = (ev[k] for k in
                                           ("takeoff", "descent", "land", "arm", "disarm"))
    qw, qx, qy, qz = 1.0, 0.0, 0.0, 0.0
    wx = wy = wz = 0.0
    px = py = pz = vx = vy = vz = 0.0
    on_ground, done = True, False
    for j in range(n_steps):
        t = j * sim_dt
        if j % per == 0:  # --- the controller ---
            jc = j // per
            sp_rates = (0.0, 0.0, 0.0)
            setpoint = (1.0, 0.0, 0.0, 0.0, 0.0)  # level, yaw 0, no thrust: on the ground
            if t < arm or t >= disarm:
                cmd = zero
            elif t < takeoff or t >= land or done:
                cmd = idle
            else:
                nx, ny, nz = seen[jc]
                replayed = None if offboard is None else offboard[jc]
                if replayed is None:  # the position and altitude loops
                    ax = -_MODEL_KP_XY * px - _MODEL_KD_XY * vx
                    ay = -_MODEL_KP_XY * py - _MODEL_KD_XY * vy
                    az = _MODEL_KP_Z * (z_ref[jc] - pz) - _MODEL_KD_Z * vz
                    az = min(max(az, -_MODEL_AZ_MAX), _MODEL_AZ_MAX)
                    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                    cy, sy = math.cos(yaw), math.sin(yaw)
                    pitch_d = min(max(-(cy * ax + sy * ay) / GRAVITY, -_MODEL_TILT_MAX),
                                  _MODEL_TILT_MAX)
                    roll_d = min(max((-sy * ax + cy * ay) / GRAVITY, -_MODEL_TILT_MAX),
                                 _MODEL_TILT_MAX)
                if replayed is not None:  # Offboard: the plan's attitude and thrust, as flown
                    dw, dx, dy, dz = _zyx_quaternion(*replayed[:3])
                elif angle_dbl is None:
                    cr, sr = math.cos(roll_d / 2), math.sin(roll_d / 2)
                    cp, sp = math.cos(pitch_d / 2), math.sin(pitch_d / 2)
                    dw, dx, dy, dz = cr * cp, sr * cp, cr * sp, -sr * sp  # yaw_d = 0
                else:  # the attitude doublets on top, yaw_d the yaw doublet (ZYX Euler angles)
                    roll_d += angle_dbl[0][jc]
                    pitch_d += angle_dbl[1][jc]
                    cr, sr = math.cos(roll_d / 2), math.sin(roll_d / 2)
                    cp, sp = math.cos(pitch_d / 2), math.sin(pitch_d / 2)
                    yaw_d = angle_dbl[2][jc] if turn_yaw is None else (
                        angle_dbl[2][jc] + turn_yaw[jc])
                    cyw, syw = math.cos(yaw_d / 2), math.sin(yaw_d / 2)
                    dw = cr * cp * cyw + sr * sp * syw
                    dx = sr * cp * cyw - cr * sp * syw
                    dy = cr * sp * cyw + sr * cp * syw
                    dz = cr * cp * syw - sr * sp * cyw
                # error rotation, body frame: conj(q) * q_d
                ew = qw * dw + qx * dx + qy * dy + qz * dz
                ex = qw * dx - qx * dw - qy * dz + qz * dy
                ey = qw * dy + qx * dz - qy * dw - qz * dx
                ez = qw * dz - qx * dy + qy * dx - qz * dw
                sgn = 2.0 if ew >= 0.0 else -2.0
                sp_rates = (k_ax * sgn * ex + dbl_x[jc], k_ay * sgn * ey + dbl_y[jc],
                            k_az * sgn * ez + dbl_z[jc])
                if ff_ticks is not None:  # the yaw feed-forward, about the body z axis
                    sp_rates = (sp_rates[0], sp_rates[1], sp_rates[2] + ff_ticks[jc])
                # on the gyro's (noisy) rates and their filtered derivative
                alpha_x = k_rx * (sp_rates[0] - wx - nx) - k_dx * dmeas[0]
                alpha_y = k_ry * (sp_rates[1] - wy - ny) - k_dy * dmeas[1]
                alpha_z = k_rz * (sp_rates[2] - wz - nz) - k_dz * dmeas[2]
                if replayed is None:
                    tilt_cos = max(1.0 - 2.0 * (qx * qx + qy * qy), 0.5)
                    collective = (GRAVITY - az) / tilt_cos / c_tm_over_m
                else:  # the logged collective is the mean over the rotors
                    collective = replayed[3] * n_rot
                m_x = c_ixx * alpha_x / c_t_max
                m_y = c_iyy * alpha_y / c_t_max
                m_z = c_izz * alpha_z / (c_t_max * c_kappa)
                cmd = []
                s_want = 0.0
                for p0, p1, p2, p3 in alloc:
                    want = max(p0 * collective + p1 * m_x + p2 * m_y + p3 * m_z, 0.0)
                    s_want += want
                    cmd.append(min(_curve_inverse(want, a_ctrl), 1.0))
                setpoint = (dw, dx, dy, dz, s_want / n_rot)
            cmds.append(cmd)
            rate_sp.append(sp_rates)
            att_sp.append(setpoint)

        # --- motors: delay, lag, thrust curve, voltage ---
        ud = cmds[(j - nd) // per] if j >= nd else zero
        vf = vfac[j]
        s_g = s_roll = s_pitch = s_yaw = 0.0
        for i, (r_roll, r_pitch, r_yaw) in enumerate(rotors):
            b = ub[i]
            g = (c_lin * b + c_sq * b * b) * vf
            s_g += g
            s_roll += r_roll * g
            s_pitch += r_pitch * g
            s_yaw += r_yaw * g
            ub[i] = ud[i] + (b - ud[i]) * lag

        # --- the model ---
        bzx = 2.0 * (qx * qz + qw * qy)  # body z axis in NED
        bzy = 2.0 * (qy * qz - qw * qx)
        bzz = 1.0 - 2.0 * (qx * qx + qy * qy)
        f_z = -tm_over_m * s_g - mu_z * (bzx * vx + bzy * vy + bzz * vz)
        an, ae, ad = bzx * f_z, bzy * f_z, bzz * f_z + GRAVITY
        if on_ground and (done or t < takeoff or ad >= 0.0):  # held by the ground
            wdx = wdy = wdz = 0.0
            f_log = (-GRAVITY * 2.0 * (qx * qz - qw * qy), -GRAVITY * 2.0 * (qy * qz + qw * qx),
                     -GRAVITY * bzz)
            if need[j]:
                rec_i.append(j)
                rec.append((wx, wy, wz, wdx, wdy, wdz, *f_log, qw, qx, qy, qz,
                            px, py, pz, vx, vy, vz))
            if is_rate[j]:
                derivative_sample((wdx, wdy, wdz), k_rate_sample)
                k_rate_sample += 1
            continue
        on_ground = False
        v_fwd = ((1.0 - 2.0 * (qy * qy + qz * qz)) * vx + 2.0 * (qx * qy + qw * qz) * vy
                 + 2.0 * (qx * qz - qw * qy) * vz)  # body x and y velocity
        v_side = (2.0 * (qx * qy - qw * qz) * vx + (1.0 - 2.0 * (qx * qx + qz * qz)) * vy
                  + 2.0 * (qy * qz + qw * qx) * vz)
        wdx = k_x * s_roll - d_x * wx + b_x + l_v * v_side
        wdy = k_y * s_pitch - d_y * wy + b_y + m_u * v_fwd
        wdz = k_z * s_yaw - d_z * wz + b_z
        if need[j]:
            rec_i.append(j)
            rec.append((wx, wy, wz, wdx, wdy, wdz, 0.0, 0.0, f_z, qw, qx, qy, qz,
                        px, py, pz, vx, vy, vz))
        if is_rate[j]:
            derivative_sample((wdx, wdy, wdz), k_rate_sample)
            k_rate_sample += 1

        # --- integration (semi-implicit Euler) ---
        wx += sim_dt * wdx
        wy += sim_dt * wdy
        wz += sim_dt * wdz
        h = 0.5 * sim_dt
        qw, qx, qy, qz = (qw - h * (qx * wx + qy * wy + qz * wz),
                          qx + h * (qw * wx + qy * wz - qz * wy),
                          qy + h * (qw * wy - qx * wz + qz * wx),
                          qz + h * (qw * wz + qx * wy - qy * wx))
        norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        qw, qx, qy, qz = qw / norm, qx / norm, qy / norm, qz / norm
        vx += sim_dt * an
        vy += sim_dt * ae
        vz += sim_dt * ad
        px += sim_dt * vx
        py += sim_dt * vy
        pz += sim_dt * vz
        if pz > 0.0:  # touchdown: held level and still from here
            on_ground, done = True, t >= descent
            pz = vx = vy = vz = wx = wy = wz = 0.0
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            qw, qx, qy, qz = math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)

    # --- logged topics -----------------------------------------------------------------------
    recorded = np.asarray(rec)
    at = np.searchsorted(np.asarray(rec_i), i_rate)
    fast = recorded[at]
    t_rate = i_rate / MODEL_SIM_HZ
    wdot = sosfilt(sos, fast[:, 3:6] + noise_rate, axis=0)  # as the loop's filter gave it
    wdot += rng.normal(0.0, float(o["wdot_noise"]), wdot.shape)
    gyro = fast[:, 0:3] + gyro_noise
    force = fast[:, 6:9] + rng.normal(0.0, float(o["fz_noise"]), (len(fast), 3))
    q = fast[:, 9:13].T
    slow = recorded[np.searchsorted(np.asarray(rec_i), i_pos)]
    t_pos = i_pos / MODEL_SIM_HZ
    attitude_sp = np.asarray(att_sp).T  # (5, n): q_d and the collective

    i_motor = np.round(_grid(duration, motor_rate_hz) * MODEL_SIM_HZ).astype(int)
    commands = np.asarray(cmds)[i_motor // per]
    controls = np.full((12, len(i_motor)), np.nan)
    controls[:n_rot] = ((1.0 - a_ctrl) * commands + a_ctrl * commands ** 2).T  # the demand

    hover_esc = _curve_inverse(GRAVITY * mass / (n_rot * t_max), a)
    hover = (1.0 - a_ctrl) * hover_esc + a_ctrl * hover_esc ** 2  # in actuator_motors' units
    in_air = (t10 >= takeoff) & (t10 < land)
    mean_command = np.interp(t10, i_motor / MODEL_SIM_HZ, commands.mean(axis=1))
    current = 1.0 + 40.0 * mean_command
    discharged_mah = np.cumsum(current) * 0.1 / 3.6
    capacity_mah = 5000.0

    topics: dict[tuple[str, int], dict[str, np.ndarray]] = {
        **_offboard_state_topics(t10, ev),
        ("vehicle_local_position", 0): _local_position_topic(
            t_pos, slow[:, 13:16], slow[:, 16:19]),
        ("vehicle_attitude", 0): _topic(
            t_rate, **{f"q[{i}]": q[i] for i in range(4)},
            quat_reset_counter=np.zeros(len(t_rate), np.uint8)),
        ("vehicle_angular_velocity", 0): _topic(
            t_rate, **{f"xyz[{i}]": gyro[:, i] for i in range(3)},
            **{f"xyz_derivative[{i}]": wdot[:, i] for i in range(3)}),
        ("vehicle_rates_setpoint", 0): _topic(
            t_ctrl, **dict(zip(("roll", "pitch", "yaw"), np.asarray(rate_sp).T, strict=True))),
        ("vehicle_attitude_setpoint", 0): _topic(
            t_ctrl, **{f"q_d[{i}]": attitude_sp[i] for i in range(4)},
            **{"thrust_body[0]": np.zeros(len(t_ctrl)), "thrust_body[1]": np.zeros(len(t_ctrl)),
               "thrust_body[2]": -attitude_sp[4]},
            **({} if ff_logged is None else {"yaw_sp_move_rate": np.asarray(ff_logged)})),
        ("vehicle_acceleration", 0): _topic(
            t_rate, **{f"xyz[{i}]": force[:, i] for i in range(3)}),
        ("actuator_motors", 0): _topic(
            i_motor / MODEL_SIM_HZ, **{f"control[{i}]": controls[i] for i in range(12)}),
        ("hover_thrust_estimate", 0): _topic(
            t10, hover_thrust=np.full(len(t10), hover * (1.0 + float(o["hover_thrust_error"]))),
            valid=in_air.astype(np.int8)),
    }
    if o["voltage"]:
        topics[("battery_status", 0)] = _topic(
            t10, voltage_v=v10, current_a=current, discharged_mah=discharged_mah,
            remaining=np.clip(1.0 - discharged_mah / capacity_mah, 0.0, 1.0))
    if replay is not None:  # HOLD, but OFFBOARD while a segment is flown
        nav = np.full(len(t10), NAV_AUTO_LOITER, np.uint8)
        for first, flown, _ in replay.segments:
            t0 = first / MODEL_CONTROL_HZ
            nav[(t10 >= t0) & (t10 < t0 + flown / MODEL_CONTROL_HZ)] = NAV_OFFBOARD
        status = topics[("vehicle_status", 0)]
        status["nav_state"] = nav
        status["nav_state_user_intention"] = nav.copy()

    params = {
        "SYS_AUTOSTART": 4001.0, "MAV_TYPE": float({6: 13, 8: 14}.get(n_rot, 2)),
        "CA_ROTOR_COUNT": float(n_rot), "THR_MDL_FAC": a_ctrl,
        "IMU_DGYRO_CUTOFF": float(o["dgyro_cutoff_hz"]), "MPC_THR_HOVER": 0.5,
    }
    for i in range(n_rot):
        params.update({
            f"CA_ROTOR{i}_PX": float(xs[i]), f"CA_ROTOR{i}_PY": float(ys[i]),
            f"CA_ROTOR{i}_PZ": 0.0, f"CA_ROTOR{i}_AX": 0.0, f"CA_ROTOR{i}_AY": 0.0,
            f"CA_ROTOR{i}_AZ": -1.0, f"CA_ROTOR{i}_KM": float(spins[i]) * MODEL_KM,
        })
    messages = [
        LogMessage(arm, "info", "[commander] Armed by external command"),
        LogMessage(takeoff, "info", "[commander] Takeoff detected"),
        LogMessage(land, "info", "[commander] Landing detected"),
        LogMessage(disarm, "info", "[commander] Disarmed by landing"),
    ]
    return FlightLog(
        path=None, duration_s=duration, start_time_utc=START_TIME_UTC, topics=topics,
        logged_topics=sorted(topics), params=params, default_params={}, changed_params=[],
        messages=messages,
        info={"ver_sw_release": "17826559", "sys_name": "PX4", "ver_hw": "SYNTHETIC"},
        dropouts=[],
    )


# --- a replay of a model flight's plan, for compare (engine/compare.py) ------------------------
# The real flight: the model flight with its doublets as attitude setpoint steps (a replay flies
# the attitude setpoint; the default flight's rate doublets are added after the attitude loop,
# which no attitude setpoint holds), 100 s (five full 15 s segments and an 11.5 s one) and no
# battery sag (a pack's sag is not the vehicle's physics, and SIH has none). These amplitudes pin
# no motor: the plan skips nothing in the programme.
REPLAY_DOUBLETS = (0.15, 0.15, 0.1)  # rad: roll, pitch, yaw
REPLAY_REAL_KNOBS: dict[str, object] = {"duration_s": 100.0, "voltage": False}
REPLAY_SHA256 = "ab" * 32  # the real flight's, in its plan
_REPLAY_HEIGHT_M = 30.0  # the simulated flight's hover height, as a replay's REPLAY_ALTITUDE_M
_REPLAY_CLIMB_S = 10.0
_REPLAY_HOLD_S = 5.0  # in HOLD before each segment and after the last
# The first Offboard starts this long after a 10 Hz vehicle_status sample, so a segment's start
# falls between two of them, as in a real replay: the span's edge is not the segment's start
_REPLAY_OFFSET_S = 0.052
_REPLAY_DESCENT_S = 15.0
_REPLAY_CUT_S = 6.0  # cut_short: the segment ends this long after its start
_REPLAY_TAKEOFF_S = 5.0
# What the simulated PX4's gains were tuned for: the real vehicle's, whatever the simulated
# physics (the replay's controller.params are the real flight's)
_CONTROLLER_KNOBS = ("t_max_n", "mass_kg", "inertia", "kappa")


def _replay_ticks(plan, cut_short: int | None) -> list[tuple[int, int]]:
    """(first controller tick, ticks flown) of each segment of the plan in the simulated
    flight: HOLD for _REPLAY_HOLD_S, then the segment in OFFBOARD (cut_short: segment
    cut_short ends after _REPLAY_CUT_S)."""
    from spectra_flight.engine.replay import REPLAY_HZ

    per_sample = int(round(MODEL_CONTROL_HZ / REPLAY_HZ))
    tick = int(round((_REPLAY_TAKEOFF_S + _REPLAY_CLIMB_S + _REPLAY_OFFSET_S) * MODEL_CONTROL_HZ))
    hold = int(round(_REPLAY_HOLD_S * MODEL_CONTROL_HZ))
    out = []
    for k, segment in enumerate(plan.segments):
        tick += hold
        flown = len(segment.roll_deg) * per_sample
        if k == cut_short:
            flown = min(flown, int(round(_REPLAY_CUT_S * MODEL_CONTROL_HZ)))
        out.append((tick, flown))
        tick += flown
    return out


def replay_timeline(plan, cut_short: int | None = None) -> list[tuple[float, float]]:
    """The truth of replay_pair's simulated flight: (the log time its first sample was
    commanded, the seconds flown) of each segment of the plan."""
    return [(first / MODEL_CONTROL_HZ, flown / MODEL_CONTROL_HZ)
            for first, flown in _replay_ticks(plan, cut_short)]


def replay_pair(sim_overrides: dict | None = None, cut_short: int | None = None,
                angle_doublets=REPLAY_DOUBLETS, min_height_m: float = 3.0, yaw_turn=None,
                sim_feed_forward: bool = True, thrust_scale: tuple[float, ...] = ()):
    """(real flight, simulated flight, plan): a model flight with angle_doublets (rad: roll,
    pitch, yaw) as the real flight and its replay plan (log "real.ulg", REPLAY_SHA256, sih);
    and a replay of it by the same synthetic vehicle (with sim_overrides on its knobs; the
    controller's gains stay the real vehicle's) with the same loops: armed at 2 s, takes off at
    5 s to _REPLAY_HEIGHT_M, then per segment hovers _REPLAY_HOLD_S in HOLD (the position and
    altitude loops over the takeoff point) and flies the segment's attitude and thrust samples
    in OFFBOARD (replay_timeline), HOLD again after the last, descends and lands. Its own
    vehicle_attitude_setpoint is logged as the model flight's. cut_short=k ends segment k after
    _REPLAY_CUT_S. Its gyro noise is another draw (seed + 1): another flight. The plan is cut
    at min_height_m, 3 m as plan 2 cut it (a test pins this flight's comparison; the engine's
    1 m would start every segment about 1 s earlier).

    yaw_turn (start s, duration s, rate rad/s): the real flight turns (MODEL_KNOBS' yaw_turn) and
    its plan carries the yaw rate; the simulated flight feeds the plan's yaw rate forward and
    logs it (sim_feed_forward), or flies none and logs NaN, as a replay whose feed-forward was
    not sent. thrust_scale: the simulated flight flies segment k's thrust times thrust_scale[k]
    (1 past its end), a thrust error per segment; the plan returned is unchanged."""
    from unittest import mock

    from spectra_flight.engine import replay as replay_module
    from spectra_flight.engine.pipeline import build_context
    from spectra_flight.engine.replay import REPLAY_HZ, plan_replay

    real_knobs = _model_knobs({**REPLAY_REAL_KNOBS, "angle_doublets": tuple(angle_doublets),
                               **({} if yaw_turn is None else {"yaw_turn": tuple(yaw_turn)})})
    real = _model_flight(real_knobs)
    with mock.patch.object(replay_module, "REPLAY_MIN_HEIGHT_M", min_height_m):
        plan = plan_replay(build_context(real), "real.ulg", REPLAY_SHA256, "sih")
    ticks = _replay_ticks(plan, cut_short)
    descent = (ticks[-1][0] + ticks[-1][1]) / MODEL_CONTROL_HZ + _REPLAY_HOLD_S
    land = descent + _REPLAY_DESCENT_S
    events = {"arm": 2.0, "takeoff": _REPLAY_TAKEOFF_S, "descent": descent, "land": land,
              "disarm": land + 2.0}

    def height(t: np.ndarray) -> np.ndarray:
        return (_REPLAY_HEIGHT_M * _cos_step((t - _REPLAY_TAKEOFF_S) / _REPLAY_CLIMB_S)
                - (_REPLAY_HEIGHT_M + 1.0) * _cos_step((t - descent) / _REPLAY_DESCENT_S))

    sim_knobs = _model_knobs({
        **real_knobs, **(sim_overrides or {}), "duration_s": land + 3.0, "doublets": False,
        "angle_doublets": None, "yaw_turn": None, "vertical_steps": False,
        "seed": int(real_knobs["seed"]) + 1})

    def flown(k: int):
        segment = plan.segments[k]
        if k >= len(thrust_scale):
            return segment
        return replace(segment, thrust=[x * thrust_scale[k] for x in segment.thrust])

    replay = _Replay(events=events, height=height,
                     segments=[(first, n, flown(k)) for k, (first, n) in enumerate(ticks)],
                     controller={k: real_knobs[k] for k in _CONTROLLER_KNOBS},
                     sample_hz=REPLAY_HZ,
                     feed_forward=None if yaw_turn is None else bool(sim_feed_forward))
    return real, _model_flight(sim_knobs, replay), plan


# --- multicopter power curve & vertical drag synthetic flights --------------------------------


def power_curve_log(
    *,
    p0_w: float = 90.0,
    pi_w: float = 130.0,
    c3: float = 0.08,
    vh_ms: float = 6.0,
    voltage_v: float = 16.0,
    n_packs: int = 1,
    batt_rate_hz: float = 5.0,
    power_noise_w: float = 2.0,
    current_override: float | None = None,
    seed: int = 7,
    **drag_overrides,
) -> FlightLog:
    """A multicopter drag flight with realistic single- or multi-pack battery power following
    the momentum-theory law P(V) = p0_w + pi_w * phi(V / vh_ms) + c3 * V^3."""
    from spectra_flight.engine.analyzers.drag.power import eval_power

    defaults = {"speeds": (0.5, 3.0, 6.0, 9.0, 12.0), "wind_ne": (2.5, -1.5)}
    defaults.update(drag_overrides)
    log = drag_flight_log(**defaults)

    # Extract true airspeed from local position & wind
    pos = log.topics[("vehicle_local_position", 0)]
    t_pos = pos["timestamp"]
    vx, vy = pos["vx"], pos["vy"]
    w_n, w_e = defaults["wind_ne"]
    v_air_xy = np.hypot(vx - w_n, vy - w_e)

    rng = np.random.default_rng(seed)
    t_batt = _grid(log.duration_s, batt_rate_hz)
    v_at = np.interp(t_batt, t_pos, v_air_xy)
    p_true = eval_power(v_at, p0_w, pi_w, c3, vh_ms)
    p_meas = np.maximum(10.0, p_true + rng.normal(0.0, power_noise_w, len(t_batt)))

    topics = dict(log.topics)
    # Remove any pre-existing battery_status instances
    for key in [k for k in topics if k[0] == "battery_status"]:
        del topics[key]
    for inst in range(n_packs):
        v_pack = np.full(len(t_batt), float(voltage_v), dtype=np.float64)
        if current_override is not None:
            i_pack = np.full(len(t_batt), float(current_override), dtype=np.float64)
        else:
            i_pack = (p_meas / float(n_packs)) / v_pack
        topics[("battery_status", inst)] = _topic(
            t_batt,
            voltage_v=v_pack,
            current_a=i_pack,
            remaining=np.linspace(0.95, 0.45, len(t_batt)),
            discharged_mah=np.linspace(0.0, 1200.0 / n_packs, len(t_batt)),
        )
    return replace(log, topics=topics, logged_topics=sorted(topics))


def vertical_drag_log(
    *,
    bcoef_z: float | None = 18.0,
    mu_z: float = 0.25,
    mass_kg: float = 2.0,
    t_max_n: float = 12.0,
    a: float = 0.3,
    thr_mdl_fac: float = 0.3,
    rho: float = 1.225,
    vz_amplitudes: tuple[float, ...] = (2.5, 4.0, 5.5),
    noise_ms2: float = 0.08,
    static_offset_ms2: float = 0.0,
    rate_hz: float = 50.0,
    seed: int = 11,
) -> FlightLog:
    """A multicopter executing axial climbs and descents above 10 m with exact vertical force
    balance: f_z = static_offset - T(c)/m - 0.5*rho*k_z*w_z*|w_z| - mu_z*sqrt(rho/1.225)*w_z."""
    rng = np.random.default_rng(seed)
    k_z = 0.0 if (bcoef_z is None or not math.isfinite(bcoef_z)) else 1.0 / float(bcoef_z)
    t_per_kg = t_max_n / mass_kg

    # Build timeline: arm(2), takeoff(4), climb to 15 m (4..10), cycles of climb/descend, land
    t_start_prog = 12.0
    cycle_s = 16.0  # 4s climb up, 4s hold, 4s descend, 4s hold
    n_cycles = len(vz_amplitudes) * 2
    t_end_prog = t_start_prog + n_cycles * cycle_s
    t_land = t_end_prog + 8.0
    duration_s = t_land + 4.0

    t = _grid(duration_s, rate_hz)
    n = len(t)
    z = np.zeros(n, dtype=np.float64)
    vz = np.zeros(n, dtype=np.float64)
    az = np.zeros(n, dtype=np.float64)

    # Initial takeoff climb to z = -25 m (25 m altitude)
    h_base = 25.0
    for k, ti in enumerate(t):
        if ti < 4.0:
            z[k], vz[k], az[k] = 0.0, 0.0, 0.0
        elif ti < 10.0:
            u = (ti - 4.0) / 6.0
            z[k] = -h_base * (0.5 - 0.5 * math.cos(math.pi * u))
            vz[k] = -h_base * (0.5 * math.pi / 6.0) * math.sin(math.pi * u)
            az[k] = -h_base * (0.5 * (math.pi / 6.0) ** 2) * math.cos(math.pi * u)
        elif ti < t_start_prog:
            z[k], vz[k], az[k] = -h_base, 0.0, 0.0
        elif ti < t_end_prog:
            cyc = int((ti - t_start_prog) // cycle_s)
            amp = vz_amplitudes[cyc % len(vz_amplitudes)]
            tau = (ti - t_start_prog) - cyc * cycle_s
            # Smooth sinusoidal velocity pulse up then down (net delta-z = 0 per cycle)
            omega = 2.0 * math.pi / cycle_s
            vz[k] = -amp * math.sin(omega * tau)
            az[k] = -amp * omega * math.cos(omega * tau)
            z[k] = -h_base - (amp / omega) * (1.0 - math.cos(omega * tau))
        elif ti < t_land:
            u = (ti - t_end_prog) / (t_land - t_end_prog)
            dt_l = t_land - t_end_prog
            z[k] = -h_base * (0.5 + 0.5 * math.cos(math.pi * u))
            vz[k] = h_base * (0.5 * math.pi / dt_l) * math.sin(math.pi * u)
            az[k] = h_base * (0.5 * (math.pi / dt_l) ** 2) * math.cos(math.pi * u)
        else:
            z[k], vz[k], az[k] = 0.0, 0.0, 0.0

    # Level hover attitude (q = [1, 0, 0, 0]): body z == NED down, f_z = az - g
    in_air = (t >= 4.0) & (t < t_land)
    f_z_true = np.where(in_air, az - GRAVITY, -GRAVITY)
    w_z = np.where(in_air, vz, 0.0)
    drag_z = -0.5 * rho * k_z * w_z * np.abs(w_z) - mu_z * math.sqrt(rho / 1.225) * w_z

    # Force balance: f_z_true = static_offset - a_thrust + drag_z
    a_thrust = np.where(
        in_air, np.clip(static_offset_ms2 + drag_z - f_z_true, 1.0, 3.8 * t_per_kg), 0.0
    )
    # Per-rotor normalised thrust f(c) = a_thrust / (4 * t_per_kg)
    f_per_rotor = np.clip(a_thrust / (4.0 * t_per_kg), 0.0, 0.98)
    c_esc = np.array([_curve_inverse(float(fv), a) if fv > 0.0 else 0.0 for fv in f_per_rotor])
    # Logged actuator_motors is u = (1 - thr_mdl_fac) * c + thr_mdl_fac * c^2
    u_log = (1.0 - thr_mdl_fac) * c_esc + thr_mdl_fac * (c_esc ** 2)

    f_z_meas = f_z_true + rng.normal(0.0, noise_ms2, n)
    zeros = np.zeros(n, dtype=np.float64)
    ones = np.ones(n, dtype=np.float64)

    events = {"arm": 2.0, "takeoff": 4.0, "land": t_land, "disarm": t_land + 2.0}
    t10 = _grid(duration_s, 10.0)
    topics = _offboard_state_topics(t10, events)
    pos = np.column_stack([zeros, zeros, z])
    vel = np.column_stack([zeros, zeros, vz])
    topics[("vehicle_local_position", 0)] = _local_position_topic(t, pos, vel)
    topics[("vehicle_attitude", 0)] = _topic(
        t, **{"q[0]": ones, "q[1]": zeros, "q[2]": zeros, "q[3]": zeros}
    )
    topics[("vehicle_angular_velocity", 0)] = _topic(
        t, **{"xyz[0]": zeros, "xyz[1]": zeros, "xyz[2]": zeros}
    )
    topics[("vehicle_acceleration", 0)] = _topic(
        t,
        **{
            "xyz[0]": rng.normal(0.0, noise_ms2, n),
            "xyz[1]": rng.normal(0.0, noise_ms2, n),
            "xyz[2]": f_z_meas,
        },
    )
    topics[("actuator_motors", 0)] = _topic(
        t, **{f"control[{i}]": u_log for i in range(4)}
    )
    topics[("vehicle_air_data", 0)] = _topic(t10, rho=np.full(len(t10), rho))
    topics[("battery_status", 0)] = _topic(
        t10, voltage_v=np.full(len(t10), 16.0), current_a=np.full(len(t10), 15.0)
    )

    params: dict[str, float] = {
        "SYS_AUTOSTART": 4001.0,
        "MAV_TYPE": 2.0,
        "CA_ROTOR_COUNT": 4.0,
        "THR_MDL_FAC": float(thr_mdl_fac),
    }
    for i, ((sx, sy), km) in enumerate(zip(_ROTOR_XY, _ROTOR_KM, strict=True)):
        params[f"CA_ROTOR{i}_PX"] = sx * _ARM_LENGTH
        params[f"CA_ROTOR{i}_PY"] = sy * _ARM_LENGTH
        params[f"CA_ROTOR{i}_PZ"] = 0.0
        params[f"CA_ROTOR{i}_KM"] = km
        params[f"CA_ROTOR{i}_AX"] = 0.0
        params[f"CA_ROTOR{i}_AY"] = 0.0
        params[f"CA_ROTOR{i}_AZ"] = -1.0

    return FlightLog(
        path=None,
        duration_s=duration_s,
        start_time_utc=START_TIME_UTC,
        topics=topics,
        logged_topics=sorted(topics),
        params=params,
        default_params={},
        changed_params=[],
        messages=[],
        info={"ver_sw_release": "17826559", "sys_name": "PX4", "ver_hw": "SYNTHETIC"},
        dropouts=[],
    )
