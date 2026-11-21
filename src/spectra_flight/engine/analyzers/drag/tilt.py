"""The tilt cross-check: the drag the attitude shows against the drag the fit found.

In steady level flight the thrust is along body z and balances weight and drag, so the horizontal
drag per unit mass is g tan(tilt), from the attitude alone. It does not use the accelerometer, so
it catches an accelerometer scale error or a biased fit. The fit's drag is its prediction less
the constant (bias or offset), so a bias is not read as disagreement. The two are compared as
magnitudes, per steady sample; the agreement is the median of fit / tilt, less 1. Its interval is
a block bootstrap over the steady samples, with the fit's own block resampling.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .fit import DragFit, block_weights
from .samples import FIT_RATE_HZ, DragSamples

G = 9.80665  # m/s^2
MAX_ACCEL_MS2 = 0.3  # steady: the kinematic acceleration is below this
MAX_CLIMB_MS = 0.3  # level: the climb rate is below this
MIN_DRAG_MS2 = 0.2  # a sample whose drag by tilt is below this has too little to compare
MIN_SAMPLES = 600  # 60 s: six bootstrap blocks of BLOCK_S; less is too little to put an interval on
TILT_WARN_PCT = 20.0  # a warning needs the agreement further than this, in %
RESAMPLES = 200
SEED = 0
_CONTIGUOUS_S = 1.5 / FIT_RATE_HZ  # neighbours further apart than this are not a difference


@dataclass(frozen=True)
class TiltCheck:
    agreement_pct: float  # median(fit drag / tilt drag) - 1, in %
    interval_pct: tuple[float, float]  # 95 %
    samples: int  # the steady level samples compared


def _kinematic_acceleration(s: DragSamples) -> np.ndarray:
    """|dv/dt| (n,) by central differences of the 10 Hz velocity, nan where a neighbour is
    missing, in another stretch, or not the next bin (a dropped one)."""
    n = len(s.t)
    out = np.full(n, np.nan)
    if n < 3:
        return out
    starts = np.array([t0 for t0, _ in s.stretches])
    label = np.searchsorted(starts, s.t, side="right") - 1
    dt_prev, dt_next = s.t[1:-1] - s.t[:-2], s.t[2:] - s.t[1:-1]
    ok = ((label[1:-1] == label[:-2]) & (label[1:-1] == label[2:])
          & (dt_prev <= _CONTIGUOUS_S) & (dt_next <= _CONTIGUOUS_S))
    accel = np.linalg.norm(s.v_ned[2:] - s.v_ned[:-2], axis=1) / (s.t[2:] - s.t[:-2])
    out[1:-1] = np.where(ok, accel, np.nan)
    return out


def _weighted_median(values: np.ndarray, weights: np.ndarray) -> np.ndarray:
    """Median of `values` (m,) for each row of weights (count, m)."""
    order = np.argsort(values)
    cum = np.cumsum(weights[:, order], axis=1)
    at = (cum >= 0.5 * cum[:, -1:]).argmax(axis=1)
    return values[order][at]


def tilt_check(s: DragSamples, fit: DragFit) -> TiltCheck | None:
    """The agreement of the fit's horizontal drag with g tan(tilt) on the steady level samples
    (|a| < MAX_ACCEL_MS2, |climb| < MAX_CLIMB_MS, drag by tilt of MIN_DRAG_MS2 or more; the
    rotation rate is below MAX_RATE_RAD_S in every sample already); None with fewer than
    MIN_SAMPLES of them."""
    constant = fit.bias if fit.bias is not None else fit.offset
    by_tilt = G * np.tan(s.tilt)
    with np.errstate(invalid="ignore"):
        steady = ((_kinematic_acceleration(s) < MAX_ACCEL_MS2)
                  & (np.abs(s.v_ned[:, 2]) < MAX_CLIMB_MS) & (by_tilt >= MIN_DRAG_MS2))
    idx = np.nonzero(steady)[0]
    if len(idx) < MIN_SAMPLES:
        return None
    by_fit = np.linalg.norm(fit.predicted[idx] - constant, axis=1)
    ratio = by_fit / by_tilt[idx]
    agreement = float(np.median(ratio)) - 1.0
    weights = block_weights(s, idx, RESAMPLES, np.random.default_rng(SEED))
    lo, hi = np.percentile(_weighted_median(ratio, weights) - 1.0, [2.5, 97.5])
    return TiltCheck(100.0 * agreement, (100.0 * float(lo), 100.0 * float(hi)), len(idx))


def steady_seconds(check: TiltCheck) -> float:
    return check.samples / FIT_RATE_HZ



