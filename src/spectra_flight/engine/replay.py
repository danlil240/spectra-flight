"""The replay plan (docs/design/2026-11-25-validation-export-multicopter.md, "Replay plan"): a
log's attitude and thrust setpoints, cut into segments that a simulated PX4 can fly in Offboard,
and the log's own controller parameters, so that the simulated attitude and rate loops are the
real vehicle's.

A plan belongs to a log, never to a model: the same plan is flown against the stock simulator
and against an export. Replayable time is in the air and above REPLAY_MIN_HEIGHT_M (the
land detector calls a takeoff's thrust ramp and a touchdown "in the air", while the ground
still holds the vehicle); a segment records its lowest height, and the comparison keeps one that
went under the model fit's minimum height out of the thrust fit. Also with the attitude setpoint
logged (no gap over SETPOINT_GAP_S), not in ACRO (a rate-controlled stretch has no attitude
setpoint to replay) and with no motor saturated; every other stretch is skipped with its reason.
The setpoints are held onto a REPLAY_HZ grid as the controller holds them; the angles are the
ZYX Euler angles of `q_d` in degrees, the yaw rate is the log's feed-forward (`yaw_sp_move_rate`)
in degrees per second, and the thrust is the collective of `thrust_body`, as flown (the
anti-goal: no height controller hides a thrust error).

This module writes files; it never starts a simulator.
"""

from __future__ import annotations

import fnmatch
import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from spectra_flight import __version__

from . import topic_map
from .analyzers.base import AnalysisContext
from .analyzers.drag.samples import min_height, stacked
from .analyzers.model.samples import saturated_spans
from .export import ExportError
from .export.gazebo import MAX_ROTORS as GAZEBO_MAX_ROTORS
from .export.sih import SIH_SLOTS, sih_slots
from .formatting import sig6, text6
from .model_file import write_text_atomic
from .rotors import RotorGeometry
from .signals import parse_ref

REPLAY_FORMAT, REPLAY_VERSION = "spectra-flight-replay", 2
READ_VERSIONS = (1, 2)  # a version 1 plan reads as one with no yaw rate, at 50 Hz
REPLAY_MIN_HEIGHT_M = 1.0  # a flight is replayable above this height over the takeoff point
REPLAY_HZ, SEGMENT_S, MAX_S, MIN_SEGMENT_S = 50.0, 15.0, 300.0, 4.0
SETPOINT_GAP_S = 0.2  # a longer gap between attitude setpoints is not replayed
TARGET_VERSION = "PX4 v1.15.4"
PLAN_FILE, PARAMS_FILE = "plan.json", "controller.params"
_MAX_ROTORS = 12  # motors.output0..11
# What a plan reads, besides the flight's segmentation
REQUIRED_TOPICS: set[str] = topic_map.topics_for([
    *(f"attitude_setpoint.q{i}" for i in range(4)), "attitude_setpoint.thrust_z",
    *(f"attitude.q{i}" for i in range(4)), *(f"motors.output{i}" for i in range(_MAX_ROTORS)),
    "position.z", "attitude_setpoint.yaw_sp_move_rate",
])

# The parameters that shape the attitude and rate loops, as exact names and fnmatch patterns.
# The brief's list, completed against v1.15.4 with IMU_GYRO_RATEMAX (the rate loop's own rate),
# MC_BAT_SCALE_EN and IMU_GYRO_DNF_EN (both written 0 when on; see controller_params). Left out
# on purpose: MC_ACRO_* (a replay is never in Acro), MC_AT_* (autotune), MC_SLOW_* (slow mode's
# velocity limits), MC_MAN_TILT_TAU (manual tilt), MC_ORBIT_RAD_MAX, the other IMU_GYRO_DNF_*
# and IMU_GYRO_FFT_* (no ESC speed or FFT in the simulators) and IMU_GYRO_CAL_EN (calibration).
ALLOW = (
    "MC_ROLL_P", "MC_PITCH_P", "MC_YAW_P", "MC_YAW_WEIGHT",
    "MC_ROLLRATE_*", "MC_PITCHRATE_*", "MC_YAWRATE_*",
    "MC_RR_INT_LIM", "MC_PR_INT_LIM", "MC_YR_INT_LIM", "MC_AIRMODE",
    "IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF", "IMU_GYRO_NF0_*", "IMU_GYRO_NF1_*",
    "IMU_GYRO_RATEMAX", "MC_BAT_SCALE_EN", "IMU_GYRO_DNF_EN",
)
# ALLOW resolved against the parameter names of the pinned PX4 v1.15.4 px4_sitl build (its own
# parameters.json, 1885 names, read 2026-11-25; the names file is not in the repository). A
# log's parameter that matches ALLOW and is not here is left out and noted (a log from a later
# PX4 may carry names nobody listed).
IN_TARGET = (
    "IMU_DGYRO_CUTOFF", "IMU_GYRO_CUTOFF", "IMU_GYRO_DNF_EN", "IMU_GYRO_NF0_BW",
    "IMU_GYRO_NF0_FRQ", "IMU_GYRO_NF1_BW", "IMU_GYRO_NF1_FRQ", "IMU_GYRO_RATEMAX", "MC_AIRMODE",
    "MC_BAT_SCALE_EN", "MC_PITCHRATE_D", "MC_PITCHRATE_FF", "MC_PITCHRATE_I", "MC_PITCHRATE_K",
    "MC_PITCHRATE_MAX", "MC_PITCHRATE_P", "MC_PITCH_P", "MC_PR_INT_LIM", "MC_ROLLRATE_D",
    "MC_ROLLRATE_FF", "MC_ROLLRATE_I", "MC_ROLLRATE_K", "MC_ROLLRATE_MAX", "MC_ROLLRATE_P",
    "MC_ROLL_P", "MC_RR_INT_LIM", "MC_YAWRATE_D", "MC_YAWRATE_FF", "MC_YAWRATE_I",
    "MC_YAWRATE_K", "MC_YAWRATE_MAX", "MC_YAWRATE_P", "MC_YAW_P", "MC_YAW_WEIGHT",
    "MC_YR_INT_LIM",
)

# Why a stretch is skipped, in order of precedence where several apply
_GROUND, _LOW, _ACRO, _NO_SETPOINT, _NO_THRUST, _SATURATED = range(6)
_REASONS = {
    _GROUND: "on the ground",
    _ACRO: "ACRO: rate controlled, no attitude setpoint to replay",
    _NO_THRUST: "no thrust setpoint",
    _SATURATED: "a motor was saturated",
}
_SHORT = f"shorter than {MIN_SEGMENT_S:g} s"

Span = tuple[float, float]


class ReplayError(ValueError):
    """The log cannot be replayed (the message lists why), or a plan file cannot be used."""


@dataclass(frozen=True)
class Segment:
    t0: float  # s, log time
    t1: float
    heading_deg: float  # the vehicle's yaw at t0
    roll_deg: list[float]
    pitch_deg: list[float]
    yaw_deg: list[float]
    thrust: list[float]  # 0..1; sample k is at t0 + k / REPLAY_HZ
    yaw_rate_deg_s: list[float]  # the log's yaw_sp_move_rate, held; 0 where NaN or absent
    min_height_m: float | None  # its lowest height above the takeoff point; None: no height


@dataclass(frozen=True)
class Plan:
    log: str
    sha256: str
    target: str
    segments: list[Segment]
    skipped: list[dict]  # {"t0", "t1", "reason"}
    notes: list[str] = field(default_factory=list)  # what the reader of the plan should know
    sample_hz: float = REPLAY_HZ
    fit_min_height_m: float = 3.0  # min_height(ctx): under it a segment's thrust is not judged
    engine_version: str = ""
    controller_notes: list[str] = field(default_factory=list)  # controller_params' notes


def _sig(value: float) -> float:
    """A number at 6 significant figures; never -0."""
    try:
        return sig6(value)
    except ValueError:
        raise ReplayError(f"{value} cannot be written to the plan: not a finite number") from None


def _step(value: float) -> float:
    """The last of 6 significant figures' place value at value (0 < value)."""
    return 10.0 ** (math.floor(math.log10(abs(value))) - 5)


def _sig_up(value: float) -> float:
    """The smallest number at 6 significant figures that is not below value: a segment starts
    inside its stretch."""
    rounded = _sig(value)
    return _sig(rounded + _step(value)) if rounded < value else rounded


def _sig_down(value: float) -> float:
    """The largest number at 6 significant figures that is not above value: a segment ends
    inside its stretch."""
    rounded = _sig(value)
    return _sig(rounded - _step(value)) if rounded > value else rounded


def span_text(t0: float, t1: float) -> str:
    """A stretch of log time as "4.7-19.7 s", to 0.1 s; never -0.0."""
    return f"{round(t0, 1) + 0.0:.1f}-{round(t1, 1) + 0.0:.1f} s"


def _wrap_deg(angle: float) -> float:
    """An angle in degrees in (-180, 180]."""
    return angle + 360.0 if angle <= -180.0 else angle


def euler_deg(q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """ZYX Euler angles (roll, pitch, yaw) in degrees of quaternions (4, n), w first."""
    w, x, y, z = q / np.linalg.norm(q, axis=0)
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)


def held(t_sample: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Index of the sample in force at each time t (the last at or before it)."""
    return np.maximum(np.searchsorted(t_sample, t, side="right") - 1, 0)


# --- the replayable time -------------------------------------------------------------------


def _complement(spans: Sequence[Span], within: Span) -> list[Span]:
    out, start = [], within[0]
    for t0, t1 in sorted(spans):
        if t0 > start:
            out.append((start, min(t0, within[1])))
        start = max(start, t1)
    if start < within[1]:
        out.append((start, within[1]))
    return [(a, b) for a, b in out if b > a]


def setpoints(ctx: AnalysisContext) -> tuple[np.ndarray, np.ndarray, np.ndarray | None]:
    """(times, q_d (4, n), the thrust's body z or None) of the finite attitude setpoints."""
    signals = [topic_map.get(ctx.log, f"attitude_setpoint.q{i}") for i in range(4)]
    if any(s is None for s in signals):
        return np.empty(0), np.empty((4, 0)), None
    t = np.asarray(signals[0].t, dtype=np.float64)
    q = np.stack([np.asarray(s.y, dtype=np.float64) for s in signals])
    thrust_s = topic_map.get(ctx.log, "attitude_setpoint.thrust_z")
    thrust = None if thrust_s is None else np.asarray(thrust_s.y, dtype=np.float64)
    ok = np.isfinite(t) & np.isfinite(q).all(axis=0) & (np.linalg.norm(q, axis=0) > 0.0)
    if thrust is not None:
        ok &= np.isfinite(thrust)
    return t[ok], q[:, ok], None if thrust is None else thrust[ok]


def _covered(t: np.ndarray) -> list[Span]:
    """The time the setpoints cover: first to last sample, less every gap over SETPOINT_GAP_S."""
    if len(t) == 0:
        return []
    gaps = np.flatnonzero(np.diff(t) > SETPOINT_GAP_S)
    starts = np.concatenate([[t[0]], t[gaps + 1]])
    ends = np.concatenate([t[gaps], [t[-1]]])
    return [(float(a), float(b)) for a, b in zip(starts, ends, strict=True) if b > a]


_NOT_LOOKED_FOR = "a saturated motor was not looked for, and a segment may hold one"


def _saturated(ctx: AnalysisContext) -> tuple[list[Span], str | None]:
    """The spans a motor was pinned at 0 or 1 (as the model's samples drop them), and the plan's
    note when they could not be looked for. Only the normalised commands of actuator_motors say
    so; PWM outputs are in other units."""
    ref = topic_map.resolve(ctx.log, "motors.output0")
    if ref is None:
        return [], f"the log has no motor outputs: {_NOT_LOOKED_FOR}"
    if parse_ref(ref)[1] != "actuator_motors":
        return [], ("the log's motor outputs are not normalised commands (actuator_motors): "
                    + _NOT_LOOKED_FOR)
    raw = ctx.log.params.get("CA_ROTOR_COUNT")
    count = int(raw) if raw is not None and math.isfinite(raw) and 1 <= raw <= _MAX_ROTORS \
        else _MAX_ROTORS
    motors = [topic_map.get(ctx.log, f"motors.output{i}") for i in range(count)]
    motors = [m for m in motors if m is not None and np.isfinite(m.y.astype(np.float64)).any()]
    if not motors or len(motors[0].t) < 2:
        return [], f"the log has no motor outputs: {_NOT_LOOKED_FOR}"
    u = np.stack([np.asarray(m.y, dtype=np.float64) for m in motors], axis=1)
    return saturated_spans(np.asarray(motors[0].t, dtype=np.float64), u), None


def _partition(timeline: Sequence[Span], bad: list[tuple[int, list[Span]]]
               ) -> list[tuple[float, float, int | None]]:
    """The timeline cut where any bad span starts or ends; each piece carries the first kind
    (in the order of `bad`) whose spans hold it, None when none does. Adjacent pieces of one
    kind are merged."""
    pieces: list[tuple[float, float, int | None]] = []
    for a, b in timeline:
        cuts = {a, b}
        for _, spans in bad:
            cuts.update(t for span in spans for t in span if a < t < b)
        edges = sorted(cuts)
        for t0, t1 in zip(edges[:-1], edges[1:], strict=True):
            mid = 0.5 * (t0 + t1)
            kind = next((k for k, spans in bad if any(s0 <= mid < s1 for s0, s1 in spans)), None)
            if pieces and pieces[-1][2] == kind and pieces[-1][1] == t0:
                pieces[-1] = (pieces[-1][0], t1, kind)
            else:
                pieces.append((t0, t1, kind))
    return pieces


def _heights(ctx: AnalysisContext) -> tuple[np.ndarray, np.ndarray] | None:
    """(times, height above the takeoff point) of the logged local position, the height against
    its value at the first takeoff (as the model's samples apply it); None when the log has no
    height."""
    height_ned = stacked(ctx, ["position.z"])
    if height_ned is None or not ctx.segments.in_air:
        return None
    t, z = height_ned[0], height_ned[1][:, 0]
    z0 = float(np.interp(ctx.segments.in_air[0].t0, t, z))
    return t, -(z - z0)


def _low(heights: tuple[np.ndarray, np.ndarray] | None, h_min: float) -> list[Span] | None:
    """The spans below h_min above the takeoff point, each from the last sample above to the
    next sample above; None when the log has no height to apply it to."""
    if heights is None:
        return None
    t, h = heights
    low = h < h_min
    edges = np.diff(np.concatenate([[0], low.astype(np.int8), [0]]))
    spans = []
    for i, j in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1), strict=True):
        # samples i..j-1 are low: the height crossed the limit after sample i-1 and before j
        spans.append((float(t[max(i - 1, 0)]) if i > 0 else -math.inf,
                      float(t[j]) if j < len(t) else math.inf))
    return spans


def _lowest(heights: tuple[np.ndarray, np.ndarray] | None, t0: float, t1: float) -> float | None:
    """The lowest height over [t0, t1]: the samples inside it and the interpolated ends."""
    if heights is None:
        return None
    t, h = heights
    inside = h[(t >= t0) & (t <= t1)]
    ends = np.interp([t0, t1], t, h)
    return float(min(inside.min(initial=math.inf), ends.min()))


def _reason(kind: int, t0: float, t1: float) -> str:
    if kind == _LOW:
        return f"below {REPLAY_MIN_HEIGHT_M:g} m: taking off or landing"
    if kind == _NO_SETPOINT:
        return f"no attitude setpoint for {t1 - t0:.1f} s"
    return _REASONS[kind]


def _skip(t0: float, t1: float, reason: str) -> dict:
    return {"t0": _sig(t0), "t1": _sig(t1), "reason": reason}


# --- the plan ----------------------------------------------------------------------------


def _yaw_rate(ctx: AnalysisContext) -> tuple[np.ndarray, np.ndarray] | None:
    """(times, the setpoint's yaw rate in rad/s, NaN, PX4's "none", read as 0); None when the
    log has no yaw_sp_move_rate."""
    signal = topic_map.get(ctx.log, "attitude_setpoint.yaw_sp_move_rate")
    if signal is None or len(signal.t) == 0:
        return None
    t = np.asarray(signal.t, dtype=np.float64)
    ok = np.isfinite(t)
    return t[ok], np.nan_to_num(np.asarray(signal.y, dtype=np.float64)[ok], posinf=0.0,
                                neginf=0.0)


def _segment(t0: float, n: int, t_sp: np.ndarray, q_d: np.ndarray, thrust_z: np.ndarray,
             heading: tuple[np.ndarray, np.ndarray],
             yaw_rate: tuple[np.ndarray, np.ndarray] | None,
             heights: tuple[np.ndarray, np.ndarray] | None) -> Segment:
    times = t0 + np.arange(n) / REPLAY_HZ
    i = held(t_sp, times)
    roll, pitch, yaw = euler_deg(q_d[:, i])
    thrust = np.clip(-thrust_z[i], 0.0, 1.0)
    t_att, q_att = heading
    yaw0 = euler_deg(q_att[:, held(t_att, np.array([t0]))])[2][0]
    if yaw_rate is None or len(yaw_rate[0]) == 0:
        rate = np.zeros(n)
    else:
        t_rate, ff = yaw_rate
        rate = np.where(times < t_rate[0], 0.0, np.degrees(ff[held(t_rate, times)]))
    t1 = _sig_down(t0 + n / REPLAY_HZ)
    lowest = _lowest(heights, t0, t1)
    return Segment(
        t0=t0, t1=t1, heading_deg=_wrap_deg(_sig(yaw0)),
        roll_deg=[_sig(v) for v in roll], pitch_deg=[_sig(v) for v in pitch],
        yaw_deg=[_wrap_deg(_sig(v)) for v in yaw], thrust=[_sig(v) for v in thrust],
        yaw_rate_deg_s=[_sig(v) for v in rate],
        min_height_m=None if lowest is None else _sig(lowest))


def _activity(segment: Segment) -> float:
    """The summed variance of the three angle setpoints (yaw unwrapped)."""
    yaw = np.degrees(np.unwrap(np.radians(segment.yaw_deg)))
    return float(np.var(segment.roll_deg) + np.var(segment.pitch_deg) + np.var(yaw))


def _length(segment: Segment) -> float:
    return len(segment.roll_deg) / REPLAY_HZ


def _attitude(ctx: AnalysisContext) -> tuple[np.ndarray, np.ndarray]:
    signals = [topic_map.get(ctx.log, f"attitude.q{i}") for i in range(4)]
    if any(s is None for s in signals):
        raise ReplayError("the log has no attitude (vehicle_attitude): a segment's heading is "
                          "the vehicle's yaw at its start")
    t = np.asarray(signals[0].t, dtype=np.float64)
    q = np.stack([np.asarray(s.y, dtype=np.float64) for s in signals])
    ok = np.isfinite(q).all(axis=0) & (np.linalg.norm(q, axis=0) > 0.0)
    if not ok.any():
        raise ReplayError("the log's attitude holds no finite sample")
    return t[ok], q[:, ok]


def plan_replay(ctx: AnalysisContext, log_name: str, sha256: str, target: str,
                segment_s: float = SEGMENT_S, max_s: float = MAX_S) -> Plan:
    """The replay plan of a log: its replayable time cut into consecutive segments of
    segment_s (a remnant of MIN_SEGMENT_S or more is a segment of its own), the most active
    ones kept when they exceed max_s, and every stretch left out with its reason, in time order.
    Raises ReplayError when no segment is left (the message lists every skipped stretch), or
    for options that cannot be used."""
    if not math.isfinite(segment_s) or segment_s < MIN_SEGMENT_S:
        raise ReplayError(f"--segment-s {segment_s:g}: a segment must be at least "
                          f"{MIN_SEGMENT_S:g} s")
    if not math.isfinite(max_s) or max_s < segment_s:
        raise ReplayError(f"--max-s {max_s:g}: must be at least a segment's {segment_s:g} s")
    flight = ctx.segments
    timeline = [(s.t0, s.t1) for s in flight.armed] or [(0.0, float(ctx.log.duration_s))]
    whole = (timeline[0][0], timeline[-1][1])
    t_sp, q_d, thrust_z = setpoints(ctx)
    covered = _covered(t_sp)
    fit_min = min_height(ctx)
    heights = _heights(ctx)
    low = _low(heights, REPLAY_MIN_HEIGHT_M)
    notes = [] if low is not None or not flight.in_air else [
        "the log has no height above takeoff (vehicle_local_position.z): the "
        f"{REPLAY_MIN_HEIGHT_M:g} m minimum was not applied, only the land detector's in-air "
        "time; a segment may hold a takeoff or a landing"]
    saturated, saturation_note = _saturated(ctx)
    if saturation_note is not None:
        notes.append(saturation_note)
    bad = [
        (_GROUND, _complement([(s.t0, s.t1) for s in flight.in_air], whole)),
        (_LOW, low or []),
        (_ACRO, [(m.t0, m.t1) for m in flight.in_mode("ACRO")]),
        (_NO_SETPOINT, _complement(covered, whole)),
        (_NO_THRUST, [] if thrust_z is not None else [whole]),
        (_SATURATED, saturated),
    ]

    skipped: list[dict] = []
    stretches: list[Span] = []
    for t0, t1, kind in _partition(timeline, bad):
        if kind is not None:
            skipped.append(_skip(t0, t1, _reason(kind, t0, t1)))
        elif t1 - t0 < MIN_SEGMENT_S:
            skipped.append(_skip(t0, t1, _SHORT))
        else:
            stretches.append((t0, t1))

    segments: list[Segment] = []
    if stretches:
        heading = _attitude(ctx)
        yaw_rate = _yaw_rate(ctx)
        full = int(round(segment_s * REPLAY_HZ))
        for a, b in stretches:
            start = a
            while True:
                t0 = _sig_up(start)
                n = full if b - t0 >= full / REPLAY_HZ else int(
                    math.floor((b - t0) * REPLAY_HZ + 1e-9))
                if n < MIN_SEGMENT_S * REPLAY_HZ:
                    # under one sample is the grid's remainder, not a stretch to fly
                    if b - start >= 1.0 / REPLAY_HZ:
                        skipped.append(_skip(start, b, _SHORT))
                    break
                segments.append(
                    _segment(t0, n, t_sp, q_d, thrust_z, heading, yaw_rate, heights))
                start = t0 + n / REPLAY_HZ
                if n < full:
                    break

    if sum(_length(s) for s in segments) > max_s + 1e-9:
        # the most active first, up to the first that would go over max_s: a shorter, less
        # active remnant never fills the room a more active segment could not take
        ranked = sorted(segments, key=lambda s: (-_activity(s), s.t0))
        kept, used = set(), 0.0
        for s in ranked:
            if used + _length(s) > max_s + 1e-9:
                break
            kept.add(id(s))
            used += _length(s)
        reason = (f"beyond the {max_s:g} s kept: less setpoint activity than the segments "
                  "kept")
        skipped += [_skip(s.t0, s.t1, reason) for s in segments if id(s) not in kept]
        segments = [s for s in segments if id(s) in kept]

    skipped.sort(key=lambda s: s["t0"])
    if not segments:
        listed = "; ".join(f"{span_text(s['t0'], s['t1'])}: {s['reason']}" for s in skipped)
        raise ReplayError(f"{log_name}: nothing to replay: {listed or 'the log is empty'}")
    under = sum(1 for s in segments if s.min_height_m is not None and s.min_height_m < fit_min)
    if under:
        notes.append(f"{under} of {len(segments)} segments go under {fit_min:g} m: their thrust "
                     "is not judged")
    return Plan(log=log_name, sha256=sha256, target=target, segments=segments, skipped=skipped,
                notes=notes, sample_hz=REPLAY_HZ, fit_min_height_m=fit_min,
                engine_version=__version__)


# --- the controller's parameters -----------------------------------------------------------


def _allowed(name: str) -> bool:
    return any(fnmatch.fnmatchcase(name, pattern) for pattern in ALLOW)


def controller_params(params: Mapping[str, float], geometry: RotorGeometry, target: str
                      ) -> tuple[dict[str, float], list[str]]:
    """The log's values of the parameters that shape the attitude and rate loops (ALLOW, as far
    as PX4 v1.15.4 has them) and its allocation geometry, in file order, with the notes on what
    was changed or left out. For `sih` each of the log's rotors goes to SIH's slot in its
    quadrant, without KM (the SIH airframe's spins are fixed in its code; ReplayError for a
    layout that is not one rotor per quadrant); for any other target (`gazebo`) the log's own
    order with KM, and CA_ROTOR_COUNT, so any rotor count flies; for `gazebo` at most the 8
    motor outputs of PX4 v1.15.4's Gazebo (ReplayError beyond), with a note that the plan
    flies on a Gazebo export of the log's vehicle, the stock x500 having its own four rotors in
    its own order. Never the simulator's physics (SIH_*, SIM_*) or THR_MDL_FAC: those belong
    to the export."""
    values: dict[str, float] = {}
    notes: list[str] = []
    for name in sorted(params):
        if _allowed(name) and name not in IN_TARGET:
            notes.append(f"{name}: not a parameter of {TARGET_VERSION}")
    for name in IN_TARGET:
        value = params.get(name)
        if value is None or not math.isfinite(value):
            continue
        if name == "MC_BAT_SCALE_EN" and value != 0.0:
            notes.append("MC_BAT_SCALE_EN: written 0, the log flew with it on (the simulators "
                         "have no battery sag to compensate)")
            value = 0.0
        elif name == "IMU_GYRO_DNF_EN" and value != 0.0:
            notes.append(f"IMU_GYRO_DNF_EN: written 0, the log has {value:g} (the simulators "
                         "give no ESC speed or FFT to drive the dynamic notch)")
            value = 0.0
        values[name] = float(value)

    rotors = list(zip(geometry.x.tolist(), geometry.y.tolist(), strict=True))
    if target == "sih":
        try:
            slots = sih_slots(rotors, whose="the log")
        except ExportError as exc:
            raise ReplayError(str(exc)) from None
        for k, i in enumerate(slots):
            values[f"CA_ROTOR{k}_PX"] = float(rotors[i][0])
            values[f"CA_ROTOR{k}_PY"] = float(rotors[i][1])
        moved = [f"{i} to slot {k}" for k, i in enumerate(slots) if i != k]
        corner = ", ".join("{}x {}y".format(*("+" if s > 0 else "-" for s in signs))
                           for signs in SIH_SLOTS)
        notes.append(
            "CA_ROTOR0-3_PX/PY: the log's rotors in SIH's slots (" + corner + ")"
            + (f"; rotor {', '.join(moved)}" if moved else "")
            + "; CA_ROTORn_KM stays the SIH airframe's")
    else:
        if target == "gazebo" and len(rotors) > GAZEBO_MAX_ROTORS:
            raise ReplayError(
                f"Gazebo in {TARGET_VERSION} has {GAZEBO_MAX_ROTORS} motor outputs "
                f"(SIM_GZ_EC_FUNC1 to {GAZEBO_MAX_ROTORS}): the log has {len(rotors)} rotors")
        values["CA_ROTOR_COUNT"] = float(len(rotors))
        for i, (x, y) in enumerate(rotors):
            values[f"CA_ROTOR{i}_PX"] = float(x)
            values[f"CA_ROTOR{i}_PY"] = float(y)
            km = params.get(f"CA_ROTOR{i}_KM")
            if km is not None and math.isfinite(km):
                values[f"CA_ROTOR{i}_KM"] = float(km)
        if target == "gazebo":
            notes.append(
                f"CA_ROTOR_COUNT {len(rotors)} and CA_ROTORn_PX/PY/KM are the log's rotors in "
                "the log's order: the plan flies on a Gazebo export of this log's vehicle "
                "(run_sitl.sh's EXPORT), and on the stock x500 only when the log's rotors are "
                "the x500's layout and order")
    return values, notes


# --- the files -----------------------------------------------------------------------------


def _fmt(value: float) -> str:
    """A parameter value at 6 significant figures; never -0."""
    try:
        return text6(value)
    except ValueError:
        raise ReplayError(
            f"{value} cannot be written to a parameter file: not a finite number") from None


def _plan_json(plan: Plan) -> str:
    """The plan as JSON in the fixed key order, each sample list on one line."""
    lists: list[list[float]] = []

    def put(values: list[float]) -> str:
        lists.append(values)
        return f"@@{len(lists) - 1}@@"

    data = {
        "format": REPLAY_FORMAT, "version": REPLAY_VERSION,
        "engine_version": plan.engine_version, "log": plan.log, "sha256": plan.sha256,
        "target": plan.target, "sample_hz": plan.sample_hz,
        "fit_min_height_m": plan.fit_min_height_m,
        "segments": [{"t0": s.t0, "t1": s.t1, "heading_deg": s.heading_deg,
                      "min_height_m": s.min_height_m,
                      "roll_deg": put(s.roll_deg), "pitch_deg": put(s.pitch_deg),
                      "yaw_deg": put(s.yaw_deg), "yaw_rate_deg_s": put(s.yaw_rate_deg_s),
                      "thrust": put(s.thrust)}
                     for s in plan.segments],
        "skipped": [{"t0": s["t0"], "t1": s["t1"], "reason": s["reason"]} for s in plan.skipped],
        "notes": list(plan.notes), "controller_notes": list(plan.controller_notes),
    }
    text = json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)
    for k, values in enumerate(lists):
        text = text.replace(f'"@@{k}@@"', json.dumps(values, allow_nan=False), 1)
    return text + "\n"


def _params_text(plan: Plan, controller: Mapping[str, float]) -> str:
    lines = [f"# {TARGET_VERSION} controller parameters of {plan.log} (sha256 {plan.sha256}), "
             f"for a replay on {plan.target}, written by spectra-flight replay-plan"]
    lines += [f"# {note}" for note in plan.controller_notes]
    lines += [f"{name} {_fmt(value)}" for name, value in controller.items()]
    return "\n".join(lines) + "\n"


def _check_out(out_dir: Path) -> None:
    """The folder must not exist, be empty, or hold a previous plan (its plan.json)."""
    if not out_dir.exists():
        return
    if not out_dir.is_dir():
        raise ReplayError(f"--out {out_dir} is not a folder")
    if not any(out_dir.iterdir()):
        return
    try:
        previous = json.loads((out_dir / PLAN_FILE).read_text(encoding="utf-8"))
        ours = isinstance(previous, dict) and previous.get("format") == REPLAY_FORMAT
    except (OSError, ValueError):
        ours = False
    if not ours:
        raise ReplayError(f"--out {out_dir} is not empty and holds no earlier replay plan (no "
                          f"{PLAN_FILE} of format {REPLAY_FORMAT}): choose another folder")


def write_plan(plan: Plan, controller: dict[str, float], out_dir: Path) -> None:
    """Write plan.json and controller.params (the plan's controller notes as comments at the
    top) to out_dir.
    Raises ReplayError when the folder is not empty and holds no earlier plan; nothing is
    written then. OSError when a file cannot be written."""
    out_dir = Path(out_dir)
    _check_out(out_dir)
    plan_text = _plan_json(plan)
    params_text = _params_text(plan, controller)
    out_dir.mkdir(parents=True, exist_ok=True)
    write_text_atomic(out_dir / PLAN_FILE, plan_text)
    write_text_atomic(out_dir / PARAMS_FILE, params_text)


def _floats(values) -> list[float]:
    if not isinstance(values, list):
        raise TypeError("a sample list is not a list")
    return [float(v) for v in values]


def _optional(value) -> float | None:
    return None if value is None else float(value)


def read_plan(path: Path) -> Plan:
    """Read a plan.json. Raises ReplayError (naming the key) for another format or version, a
    sample_hz or fit_min_height_m that is not a positive number, or a file that is not a
    plan."""
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, ValueError) as exc:
        raise ReplayError(f"{path}: cannot read the replay plan: {exc}") from exc
    if not isinstance(data, dict):
        raise ReplayError(f"{path}: not a replay plan")
    if data.get("format") != REPLAY_FORMAT:
        raise ReplayError(f"{path}: format is {data.get('format')!r}, not {REPLAY_FORMAT!r}")
    version = data.get("version")
    if isinstance(version, bool) or version not in READ_VERSIONS:
        raise ReplayError(f"{path}: version is {version!r}; this spectra-flight reads versions "
                          f"{' and '.join(str(v) for v in READ_VERSIONS)}")
    v1 = version == 1
    try:
        segments = [Segment(t0=float(s["t0"]), t1=float(s["t1"]),
                            heading_deg=float(s["heading_deg"]),
                            roll_deg=_floats(s["roll_deg"]), pitch_deg=_floats(s["pitch_deg"]),
                            yaw_deg=_floats(s["yaw_deg"]), thrust=_floats(s["thrust"]),
                            yaw_rate_deg_s=[0.0] * len(s["thrust"]) if v1
                            else _floats(s["yaw_rate_deg_s"]),
                            min_height_m=3.0 if v1 else _optional(s["min_height_m"]))
                    for s in data["segments"]]
        skipped = [{"t0": float(s["t0"]), "t1": float(s["t1"]), "reason": str(s["reason"])}
                   for s in data["skipped"]]
        notes = data["notes"]
        if not isinstance(notes, list):
            raise TypeError("notes is not a list")
        controller_notes = [] if v1 else data["controller_notes"]
        if not isinstance(controller_notes, list):
            raise TypeError("controller_notes is not a list")
        plan = Plan(log=str(data["log"]), sha256=str(data["sha256"]),
                    target=str(data["target"]), segments=segments, skipped=skipped,
                    notes=[str(n) for n in notes],
                    sample_hz=50.0 if v1 else float(data["sample_hz"]),
                    fit_min_height_m=3.0 if v1 else float(data["fit_min_height_m"]),
                    engine_version="" if v1 else str(data["engine_version"]),
                    controller_notes=[str(n) for n in controller_notes])
    except (KeyError, TypeError, ValueError) as exc:
        raise ReplayError(f"{path}: not a replay plan: {type(exc).__name__}: {exc}") from exc
    for key in ("sample_hz", "fit_min_height_m"):  # compare reads its samples and heights by them
        value = getattr(plan, key)
        if not 0.0 < value < math.inf:
            raise ReplayError(f"{path}: {key} is {value!r}, not a positive number")
    return plan
