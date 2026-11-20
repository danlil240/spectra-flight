"""The control loops the tuning job looks at, and the resampling helpers they share."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ...signals import Signal
from .._common import Span


@dataclass(frozen=True)
class Loop:
    name: str
    axes: tuple[str, ...]
    setpoint: tuple[str, ...]  # canonical names, one per axis, in the order of `axes`
    measured: tuple[str, ...]
    unit: str
    window_s: float  # length of the window the step and frequency analyses work on
    response_s: float  # how long a response is followed after a setpoint step
    min_input: float  # setpoint activity below this is too quiet to analyse


_RATE_AXES = ("roll", "pitch", "yaw")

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
}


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
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """uniform_pair on signals already passed through `clean`, so a caller resampling many
    windows sorts each signal once. A setpoint sample within a millionth of a period after a
    grid point counts as at it, so float rounding of the grid never delays the hold."""
    n = int(np.floor((t1 - t0) * fs + 1e-9)) + 1
    grid = t0 + np.arange(n) / fs
    st, sy = sp
    mt, my = meas
    idx = np.searchsorted(st, grid + 1e-6 / fs, side="right") - 1
    idx = np.clip(idx, 0, len(st) - 1)
    return grid, sy[idx], np.interp(grid, mt, my)


def uniform_pair(
    sp: Signal, meas: Signal, t0: float, t1: float, fs: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Grid t0 + k/fs over [t0, t1], the setpoint held (zero order; the first value before its
    first sample) and the measurement linearly interpolated onto it."""
    return pair_on_grid(clean(sp), clean(meas), t0, t1, fs)


def median_rate(t: np.ndarray) -> float:
    """Sample rate in Hz from the median of the positive time steps."""
    dt = np.diff(np.asarray(t, dtype=np.float64))
    dt = dt[dt > 0]
    return float(1.0 / np.median(dt))
