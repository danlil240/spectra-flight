"""The control loops the tuning job looks at, and the resampling helpers they share."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ... import topic_map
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


_RATE_AXES = ("roll", "pitch", "yaw")
_NED_AXES = ("north", "east", "down")  # local position x, y, z

LOOPS: dict[str, Loop] = {
    "rate": Loop(
        "rate",
        _RATE_AXES,
        tuple(f"rate.{a}.setpoint" for a in _RATE_AXES),
        tuple(f"rate.{a}.measured" for a in _RATE_AXES),
        "rad/s",
        1.5,
        0.5,
        0.05,
    ),
    "attitude": Loop(
        "attitude",
        _RATE_AXES,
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
        _NED_AXES,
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
        _NED_AXES,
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


def loop_signals(
    ctx: AnalysisContext, loop: Loop, axis: str
) -> tuple[Signal, Signal, Signal] | str:
    """Setpoint, measurement and tracking error (setpoint minus measured, at the measured
    samples) of one loop axis; a str says what the log lacks.

    Source "canonical": the logged signals, named by their references, and the setpoint
    interpolated onto the measured times. Source "attitude": derived angles named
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


def split_spans(spans: list[Span], dropouts: list[tuple[float, float]]) -> list[Span]:
    """The spans cut at every dropout (start, duration), so no analysis straddles lost data."""
    out = list(spans)
    for d0, dur in sorted(dropouts):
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


def median_rate(t: np.ndarray) -> float:
    """Sample rate in Hz from the median of the positive time steps; NaN (no warning) when
    there are not two distinct times."""
    dt = np.diff(np.asarray(t, dtype=np.float64))
    dt = dt[dt > 0]
    return float(1.0 / np.median(dt)) if len(dt) else math.nan
