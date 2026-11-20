"""The control loops the tuning job looks at, and the resampling helpers they share."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ... import topic_map
from ...results import Segment
from ...signals import Signal
from .._common import Span, labels
from ..base import AnalysisContext
from .attitude import attitude_signals


@dataclass(frozen=True)
class Loop:
    name: str
    axes: tuple[str, ...]
    # Canonical names the loop reads. Source "canonical": one setpoint and one measurement per
    # axis, in the order of `axes`. Source "attitude": the setpoint and measured quaternion
    # components, from which every axis is computed (attitude.py).
    setpoint: tuple[str, ...]
    measured: tuple[str, ...]
    unit: str
    window_s: float  # length of the window the step and frequency analyses work on
    response_s: float  # how long a response is followed after a setpoint step
    min_input: float  # setpoint activity below this is too quiet to analyse
    source: str = "canonical"  # "canonical" or "attitude": how loop_pair gets the signals
    # Deconvolve the sample-to-sample changes (step_response.deconvolve): for loops whose
    # signals are integrals, with a red spectrum and an arbitrary level (attitude angles).
    differenced: bool = False
    # How the step analysis puts the setpoint on its grid. True: held (zero order), for
    # step-like setpoints (sticks, doublets). False: linearly interpolated, for a setpoint that
    # samples a smooth trajectory (the 10 Hz position setpoint), which held would lag by half
    # a sample period and bias the delay by as much.
    hold_setpoint: bool = True
    # One canonical per axis, in the order of `axes`: a signal that drives the setpoint from
    # outside the loop (the pilot's stick for the rate loop), used as an instrument.
    instrument: tuple[str, ...] | None = None


AXES = topic_map.AXES  # body axes: roll, pitch, yaw
NED_AXES = ("north", "east", "down")  # local position x, y, z
N_MOTORS = 12  # motors.output0 .. output11
RATE_HINT = "log at a higher rate (SDLOG_PROFILE bit 4, High rate, value 16)"

LOOPS: dict[str, Loop] = {
    "rate": Loop(
        "rate",
        AXES,
        tuple(f"rate.{a}.setpoint" for a in AXES),
        tuple(f"rate.{a}.measured" for a in AXES),
        "rad/s",
        1.5,
        0.5,
        0.05,
        instrument=tuple(f"stick.{a}" for a in AXES),
    ),
    "attitude": Loop(
        "attitude",
        AXES,
        tuple(f"attitude_setpoint.q{i}" for i in range(4)),
        tuple(f"attitude.q{i}" for i in range(4)),
        "rad",
        3.0,
        1.0,
        0.02,
        "attitude",
        differenced=True,
    ),
    "velocity": Loop(
        "velocity",
        NED_AXES,
        tuple(f"velocity_setpoint.{c}" for c in "xyz"),
        tuple(f"velocity.{c}" for c in "xyz"),
        "m/s",
        10.0,
        3.0,
        0.2,
    ),
    # Positions are integrals with an arbitrary origin, like attitude angles: differenced.
    "position": Loop(
        "position",
        NED_AXES,
        tuple(f"position_setpoint.{c}" for c in "xyz"),
        tuple(f"position.{c}" for c in "xyz"),
        "m",
        20.0,
        5.0,
        0.3,
        differenced=True,
        hold_setpoint=False,
    ),
}


# A canonical setpoint whose last sample is older than this many of its median sample periods
# is not being published: PX4 publishes vehicle_local_position_setpoint only while position
# control runs (not in Stabilized or Acro), and the topic then stops rather than turning NaN.
# Held or interpolated across the silence it would be compared with a flight it never
# commanded. Five periods is 0.5 s at the 10 Hz the local position setpoint is logged at, the
# attitude loop's HOLD_MAX_S, and far beyond logging jitter; at the rate setpoint's hundreds of
# Hz it finds only lost messages, which are cut out as well.
STALE_PERIODS = 5.0


def setpoint_silences(t: np.ndarray, hold: bool) -> list[tuple[float, float]]:
    """(start, end), in time order, of each stretch where a setpoint sampled at the sorted
    unique times `t` is not published: before its first sample, after its last, and inside
    every gap longer than STALE_PERIODS median periods. Held (zero order), a silence starts
    STALE_PERIODS periods after the last sample; interpolated, at that sample, since any
    point inside the gap mixes in a value from its far side. Empty for under two samples."""
    t = np.asarray(t, dtype=np.float64)
    if len(t) < 2:
        return []
    dt = np.diff(t)
    limit = STALE_PERIODS * float(np.median(dt[dt > 0])) if (dt > 0).any() else math.inf
    lag = limit if hold else 0.0
    out = [(-math.inf, float(t[0]))]
    out += [(float(t[i]) + lag, float(t[i + 1])) for i in np.flatnonzero(dt > limit)]
    out.append((float(t[-1]) + lag, math.inf))
    return out


def silent(t: np.ndarray, silences: list[tuple[float, float]]) -> np.ndarray:
    """True at the times strictly inside one of the (start, end) stretches (setpoint_silences)."""
    t = np.asarray(t, dtype=np.float64)
    if not silences:
        return np.zeros(len(t), dtype=bool)
    starts = np.array([a for a, _ in silences])
    ends = np.array([b for _, b in silences])
    k = np.searchsorted(starts, t, side="left") - 1  # the last stretch starting before t
    kk = np.clip(k, 0, len(starts) - 1)
    return (k >= 0) & (t < ends[kk])


def loop_signals(
    ctx: AnalysisContext, loop: Loop, axis: str
) -> tuple[Signal, Signal, Signal] | str:
    """Setpoint, measurement and tracking error (setpoint minus measured, at the measured
    samples) of one loop axis; a str says what the log lacks.

    Source "canonical": the logged signals, named by their references, and the setpoint
    interpolated onto the measured times; the error is NaN where the setpoint is not published
    (setpoint_silences). Source "attitude": derived angles named
    "derived:attitude.<axis>.setpoint" and ".measured", and the rotation error
    "derived:attitude.<axis>.error", all at the measured attitude's samples.
    """
    log = ctx.log
    if loop.source == "attitude":
        ref = topic_map.resolve(log, loop.measured[0])
        t_ref = np.unique(np.asarray(log.signal(ref).t, dtype=np.float64)) if ref else np.empty(0)
        got = attitude_signals(log, t_ref)
        if isinstance(got, str):
            return got
        i = loop.axes.index(axis)
        return got[0][i], got[1][i], got[2][i]
    i = loop.axes.index(axis)
    sp_name, meas_name = loop.setpoint[i], loop.measured[i]
    sp_ref, meas_ref = topic_map.resolve(log, sp_name), topic_map.resolve(log, meas_name)
    missing = [n for n, r in ((sp_name, sp_ref), (meas_name, meas_ref)) if r is None]
    if missing:
        return f"the log has no {', '.join(missing)}"
    sp, meas = log.signal(sp_ref), log.signal(meas_ref)
    t = meas.t
    error = sp.at(t) - np.asarray(meas.y, dtype=np.float64)  # NaN outside the setpoint
    error[silent(t, setpoint_silences(clean(sp)[0], hold=False))] = np.nan
    return sp, meas, Signal(f"derived:{loop.name}.{axis}.error", t, error, loop.unit)


def loop_pair(ctx: AnalysisContext, loop: Loop, axis: str) -> tuple[Signal, Signal] | str:
    """Setpoint and measurement of one loop axis, whatever the loop's source (loop_signals);
    a str says what the log lacks."""
    got = loop_signals(ctx, loop, axis)
    return got if isinstance(got, str) else (got[0], got[1])


def no_setpoint_in_flight(loop: Loop, sp: Signal, spans: list[Span]) -> str | None:
    """Why the loop axis cannot be measured when its setpoint has no finite sample in flight
    (PX4 logs NaN on axes the flight mode does not control, and the attitude setpoint is not
    held in Acro); None when it has one."""
    t = np.asarray(sp.t, dtype=np.float64)
    y = np.asarray(sp.y, dtype=np.float64)
    if np.isfinite(y[labels(t, spans) >= 0]).any():
        return None
    return f"no {loop.name} setpoint in flight (likely not controlled in the modes flown)"


# ULog records a dropout's duration in whole milliseconds. One of 0 ms lost under a millisecond
# of log time: at most one sample of a loop signal logged at up to 1 kHz, which interpolation
# bridges, and the raw gyro FIFO finds its own holes (spectrum.unbroken_runs). Cutting at it
# only left sub-millisecond slivers of air time (the octo FIFO logs hold hundreds of them), so
# dropouts shorter than this are ignored.
MIN_DROPOUT_S = 1e-3


def split_spans(
    spans: list[Span], dropouts: list[tuple[float, float]], min_s: float = MIN_DROPOUT_S
) -> list[Span]:
    """The spans cut at every dropout (start, duration) of at least `min_s`, so no analysis
    straddles lost data. Callers cutting at gaps of their own (a missing setpoint) pass 0."""
    out = list(spans)
    for d0, dur in sorted(dropouts):
        if dur < min_s:
            continue
        d1 = d0 + dur
        cut: list[Span] = []
        for t0, t1 in out:
            if d1 <= t0 or d0 >= t1:
                cut.append((t0, t1))
                continue
            if d0 > t0:
                cut.append((t0, d0))
            if d1 < t1:
                cut.append((d1, t1))
        out = cut
    return out


def longest(spans: list[Span]) -> float:
    """Length of the longest span, 0 when there is none."""
    return max((t1 - t0 for t0, t1 in spans), default=0.0)


def hull(spans: list[Span]) -> Span:
    """From the first span's start to the last one's end: the window of a finding that covers
    all of the air time, or has no better place to point."""
    return float(min(t0 for t0, _ in spans)), float(max(t1 for _, t1 in spans))


def no_room(
    what: str,
    length_s: float,
    spans: list[Span],
    in_air: list[Span] | None,
    shown: list[Span] | None = None,
) -> str:
    """Why no `what` (length_s long) fits in `spans`, the in-air spans cut at the logging
    dropouts. The dropouts are named only when they are why: the air time before they cut it
    (`in_air`) held one and `spans` hold none. Otherwise no unbroken span is long enough (a
    short flight, say). The longest of `shown` (default `spans`) is given."""
    cut = in_air is not None and longest(in_air) >= length_s and longest(spans) < length_s
    where = "in-air span between logging dropouts" if cut else "unbroken in-air span"
    most = longest(spans if shown is None else shown)
    return f"no {where} holds {what} (the longest is {most:.2g} s)"


def motor_number(ref: str) -> int:
    """1-based motor number from "actuator_motors.control[i]"."""
    return int(ref[ref.index("[") + 1 : ref.index("]")]) + 1


def evidence_spans(spans: list[Span], window_s: float) -> list[Span]:
    """The spans an evidence window of window_s may be laid in: those at least
    min(window_s, the longest span) long. A sliver between two dropouts holds a few samples
    whose mean can beat any real window; when no span holds a window, the longest stands in."""
    floor = min(window_s, longest(spans)) - 1e-9
    return [(t0, t1) for t0, t1 in spans if t1 - t0 >= floor]


def clean(s: Signal) -> tuple[np.ndarray, np.ndarray]:
    """Time-sorted float samples, one per timestamp (the last of a repeat wins)."""
    t = np.asarray(s.t, dtype=np.float64)
    y = np.asarray(s.y, dtype=np.float64)
    order = np.argsort(t, kind="stable")
    t, y = t[order], y[order]
    keep = np.append(t[1:] != t[:-1], True)
    return t[keep], y[keep]


def pair_on_grid(
    sp: tuple[np.ndarray, np.ndarray],
    meas: tuple[np.ndarray, np.ndarray],
    t0: float,
    t1: float,
    fs: float,
    hold: bool = True,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """uniform_pair on signals already passed through `clean`, so a caller resampling many
    windows sorts each signal once. A setpoint sample within a millionth of a period after a
    grid point counts as at it, so float rounding of the grid never delays the hold. With
    hold=False the setpoint is linearly interpolated instead (Loop.hold_setpoint); a NaN sample
    then makes the grid points on either side of it NaN."""
    n = int(np.floor((t1 - t0) * fs + 1e-9)) + 1
    grid = t0 + np.arange(n) / fs
    st, sy = sp
    mt, my = meas
    if not hold:
        return grid, np.interp(grid, st, sy), np.interp(grid, mt, my)
    idx = np.searchsorted(st, grid + 1e-6 / fs, side="right") - 1
    idx = np.clip(idx, 0, len(st) - 1)
    return grid, sy[idx], np.interp(grid, mt, my)


def uniform_pair(
    sp: Signal, meas: Signal, t0: float, t1: float, fs: float, hold: bool = True
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Grid t0 + k/fs over [t0, t1], the setpoint held (zero order; the first value before its
    first sample) or, with hold=False, linearly interpolated, and the measurement linearly
    interpolated onto it."""
    return pair_on_grid(clean(sp), clean(meas), t0, t1, fs, hold)


def percent(fraction: float) -> str:
    """A fraction as whole percent, the way every tuning detail writes it: "40 %", never
    "-0 %" (a value that rounds to zero is "0 %")."""
    return f"{round(100.0 * fraction)} %"  # round() gives an int, which has no -0


def median_rate(t: np.ndarray) -> float:
    """Sample rate in Hz from the median of the positive time steps; NaN (no warning) when
    there are not two distinct times."""
    dt = np.diff(np.asarray(t, dtype=np.float64))
    dt = dt[dt > 0]
    return float(1.0 / np.median(dt)) if len(dt) else math.nan


# Flight modes by how the pilot's stick reaches the rate loop. In Acro the stick is the rate
# setpoint itself (open loop through the attitude controller); in these it commands an angle or
# a climb rate, so the attitude loop sits between the stick and the rate setpoint.
OPEN_LOOP_MODES = frozenset({"ACRO"})
STICK_MODES = frozenset({"MANUAL", "STAB", "ALTCTL"})

# A stick topic is logged on change or at a low rate: a held stick is not a gap. A silence is
# any stretch longer than this after a sample.
STICK_HOLD_S = 0.5


def _merged(parts: list[Span]) -> list[Span]:
    out: list[Span] = []
    for a, b in sorted(parts):
        if out and a <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def _clip(spans: list[Span], keep: list[Span]) -> list[Span]:
    """The parts of `spans` inside the sorted, disjoint `keep` spans."""
    out: list[Span] = []
    for s0, s1 in spans:
        for k0, k1 in keep:
            a, b = max(s0, k0), min(s1, k1)
            if b > a:
                out.append((a, b))
    return _merged(out)


def mode_spans(
    spans: list[Span], modes: list[Segment], names: frozenset[str] | None
) -> list[Span]:
    """The parts of `spans` inside mode segments named in `names`. With names=None, the parts
    outside every OPEN_LOOP_MODES | STICK_MODES segment ("other"), time with no segment
    included. Sorted and disjoint; adjacent segments of the class merge."""
    wanted = names if names is not None else OPEN_LOOP_MODES | STICK_MODES
    inside = _merged([(m.t0, m.t1) for m in modes if m.kind == "mode" and m.name in wanted])
    if names is not None:
        return _clip(spans, inside)
    if not spans:
        return []
    lo, hi = min(t0 for t0, _ in spans), max(t1 for _, t1 in spans)
    outside: list[Span] = []
    edge = lo
    for a, b in inside:
        if a > edge:
            outside.append((edge, min(a, hi)))
        edge = max(edge, b)
    if edge < hi:
        outside.append((edge, hi))
    return _clip(spans, outside)


def stick_gaps(t: np.ndarray, spans: list[Span]) -> list[tuple[float, float]]:
    """(start, duration), for split_spans, of the time the stick topic `t` says nothing about:
    before its first sample, after its last plus STICK_HOLD_S, and from every sample plus
    STICK_HOLD_S to the next one when that is later. Unbounded ends are clipped just outside
    the spans (as in step_response._setpoint_gaps)."""
    if not spans:
        return []
    t = np.sort(np.asarray(t, dtype=np.float64))
    lo = min(t0 for t0, _ in spans) - 1.0
    hi = max(t1 for _, t1 in spans) + 1.0
    if len(t) == 0:
        return [(lo, hi - lo)]
    gaps = [(lo, float(t[0]) - lo)]
    for i in np.flatnonzero(np.diff(t) > STICK_HOLD_S):
        gaps.append((float(t[i]) + STICK_HOLD_S, float(t[i + 1] - t[i]) - STICK_HOLD_S))
    end = float(t[-1]) + STICK_HOLD_S
    gaps.append((end, hi - end))
    return [(a, d) for a, d in gaps if d > 0]


def loop_instrument(ctx: AnalysisContext, loop: Loop, axis: str) -> Signal | None:
    """The stick signal of one loop axis, None when the loop has no instrument or the log
    lacks it."""
    if loop.instrument is None:
        return None
    ref = topic_map.resolve(ctx.log, loop.instrument[loop.axes.index(axis)])
    return ctx.log.signal(ref) if ref else None
