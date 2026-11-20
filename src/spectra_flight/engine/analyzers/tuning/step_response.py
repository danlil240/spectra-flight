"""A control loop's step response estimated from ordinary flight, and a model fitted to it.

The impulse response is found by least-squares (Wiener-Hopf) deconvolution in the time domain
over windows with stick input: every window whose setpoint moves enough contributes its normal
equations, the pooled equations are solved with a little ridge regularisation, and the running
sum of the impulse response is the step response. A second-order system with a pure delay,
gain * wn^2 / (s^2 + 2 zeta wn s + wn^2) * e^(-s delay), is fitted to it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy.optimize import least_squares

from ...signals import Signal
from .._common import Span
from .loops import Loop, uniform_pair

HOP_FRACTION = 0.25  # window hop as a fraction of the window length
REGULARISATION = 1e-3  # ridge, as a fraction of the mean diagonal of the normal equations
MIN_WINDOWS = 5  # fewer windows with enough input give no curve
MAX_NRMSE = 0.1  # fit residual RMS over the curve's range above which the fit is refused
MIN_RISE_SAMPLES = 5  # a rise shorter than this many samples is not resolved by the log
BOOTSTRAP = 30  # resamples of the kept windows for the spread of the curve and the fit
_SEED = 0  # the bootstrap's, so results are reproducible
_FINE = 10  # rise time and overshoot are read off the model on a grid this much finer
# Per-window normal equations are kept for the bootstrap; above this many bytes consecutive
# windows are pooled into blocks and the blocks are resampled instead.
_MAX_EQUATION_BYTES = 256 * 2**20


@dataclass
class StepCurve:
    t: np.ndarray  # s after the step, 0, 1/fs, ...
    mean: np.ndarray  # step response from all kept windows pooled
    std: np.ndarray  # spread of the bootstrap step responses at each t
    windows: list[Span]  # one per kept window
    inputs: np.ndarray  # setpoint standard deviation in each kept window
    curves: np.ndarray  # the step response of each bootstrap resample, one row per resample


@dataclass
class StepFit:
    gain: float
    wn: float  # rad/s
    zeta: float
    delay_s: float
    rise_time_s: float  # 10 to 90 % of the gain
    overshoot: float  # (peak - gain) / gain, 0 when the response never exceeds its gain
    nrmse: float  # fit residual RMS over the range of the averaged curve
    std: dict[str, float]  # bootstrap spread of delay_s, rise_time_s and overshoot


def _windows(spans: list[Span], window_s: float) -> list[Span]:
    """Windows of window_s, hopped by HOP_FRACTION of it, each inside one span."""
    hop = HOP_FRACTION * window_s
    out: list[Span] = []
    for t0, t1 in spans:
        k = 0
        while t0 + k * hop + window_s <= t1 + 1e-9:
            w0 = t0 + k * hop
            out.append((w0, w0 + window_s))
            k += 1
    return out


def _normal_equations(x: np.ndarray, y: np.ndarray, n: int) -> tuple[np.ndarray, np.ndarray]:
    """(X^T X, X^T y) of the covariance method: y[k] regressed on x[k], x[k-1] .. x[k-n+1],
    only rows whose whole input history lies inside the window; no taper, no mean removal.
    (The frequency-domain per-window method biased the curve on short windows.)"""
    rows = sliding_window_view(x, n)[:, ::-1]
    return rows.T @ rows, rows.T @ y[n - 1:]


def _step(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Step response from pooled normal equations, ridge-regularised."""
    n = len(b)
    ridge = REGULARISATION * float(np.trace(a)) / n
    return np.cumsum(np.linalg.solve(a + ridge * np.eye(n), b))


def deconvolve(
    sp: Signal, meas: Signal, spans: list[Span], loop: Loop, fs: float
) -> StepCurve | str:
    """The loop's step response from the windows of `spans` whose setpoint moves at least
    loop.min_input (standard deviation), with its bootstrap spread; a str says why there is
    none."""
    if len(sp.t) == 0 or len(meas.t) == 0:
        return f"the log has no {loop.name} setpoint or measurement samples"
    if not math.isfinite(fs) or fs <= 0:
        return f"the {loop.name} measurement has too few samples to tell its sample rate"
    n_resp = int(round(loop.response_s * fs))
    if n_resp < 2:
        return f"the {loop.name} loop is logged too slowly ({fs:.0f} Hz) to follow a response"
    windows: list[Span] = []
    inputs: list[float] = []
    equations: list[tuple[np.ndarray, np.ndarray]] = []
    for w0, w1 in _windows(spans, loop.window_s):
        x, y = uniform_pair(sp, meas, w0, w1, fs)[1:]
        if len(x) <= n_resp or not (np.isfinite(x).all() and np.isfinite(y).all()):
            continue
        spread = float(np.std(x))
        if spread < loop.min_input:
            continue
        windows.append((float(w0), float(w1)))
        inputs.append(spread)
        equations.append(_normal_equations(x, y, n_resp))
    if len(equations) < MIN_WINDOWS:
        return (
            f"only {len(equations)} windows of {loop.window_s:g} s have enough setpoint input "
            f"(standard deviation at least {loop.min_input:g} {loop.unit}); "
            f"{MIN_WINDOWS} are needed"
        )
    # Resampling units: the windows, or blocks of consecutive windows when they would not fit.
    max_units = max(MIN_WINDOWS, _MAX_EQUATION_BYTES // (8 * n_resp * (n_resp + 1)))
    per_unit = math.ceil(len(equations) / max_units)
    units = [equations[i:i + per_unit] for i in range(0, len(equations), per_unit)]
    a_units = np.stack([sum(a for a, _ in u) for u in units])
    b_units = np.stack([sum(b for _, b in u) for u in units])
    mean = _step(a_units.sum(axis=0), b_units.sum(axis=0))
    rng = np.random.default_rng(_SEED)
    curves = np.empty((BOOTSTRAP, n_resp))
    for i in range(BOOTSTRAP):
        counts = np.bincount(rng.integers(0, len(units), len(units)), minlength=len(units))
        curves[i] = _step(
            np.tensordot(counts, a_units, axes=1), np.tensordot(counts, b_units, axes=1)
        )
    return StepCurve(
        np.arange(n_resp) / fs, mean, curves.std(axis=0, ddof=1), windows, np.array(inputs),
        curves,
    )


def _unit_step(t: np.ndarray, wn: float, zeta: float) -> np.ndarray:
    """Unit step response of wn^2 / (s^2 + 2 zeta wn s + wn^2) at t >= 0, for any zeta > 0.

    Written as 1 - e^(-zeta wn t) (cosh(a t) + zeta wn sinh(a t) / a), a^2 = wn^2 (zeta^2 - 1),
    which is continuous through critical damping; strongly overdamped responses use the two
    decaying exponentials so nothing overflows.
    """
    sigma = zeta * wn
    q = wn * wn * (zeta * zeta - 1.0)
    if q < 0.0:
        w = math.sqrt(-q)
        return 1.0 - np.exp(-sigma * t) * (np.cos(w * t) + sigma * np.sin(w * t) / w)
    a = math.sqrt(q)
    if a * float(t[-1]) < 20.0:
        s = t if a == 0.0 else np.sinh(a * t) / a
        return 1.0 - np.exp(-sigma * t) * (np.cosh(a * t) + sigma * s)
    slow, fast = np.exp((a - sigma) * t), np.exp(-(a + sigma) * t)
    return 1.0 - 0.5 * (slow + fast) - sigma * (slow - fast) / (2.0 * a)


def _model(p: np.ndarray, t: np.ndarray) -> np.ndarray:
    gain, wn, zeta, delay = p
    td = np.maximum(t - delay, 0.0)
    return gain * _unit_step(td, wn, zeta)


def _fit(mean: np.ndarray, t: np.ndarray, starts: list[np.ndarray], lo, hi) -> np.ndarray:
    best = None
    for x0 in starts:
        r = least_squares(
            lambda p: _model(p, t) - mean, np.clip(x0, lo, hi), bounds=(lo, hi), x_scale="jac"
        )
        if best is None or r.cost < best.cost:
            best = r
    assert best is not None
    return best.x


def _measures(p: np.ndarray, t_end: float, fs: float) -> tuple[float, float]:
    """(rise time, overshoot) of the fitted model on a _FINE times finer grid."""
    gain, wn, zeta, _ = p
    t = np.arange(int(round(t_end * fs * _FINE)) + 1) / (fs * _FINE)
    y = _unit_step(t, wn, zeta)

    def crossing(level: float) -> float:
        i = int(np.argmax(y >= level))
        if y[i] < level:
            return math.inf  # never reached within the grid
        if i == 0:
            return 0.0
        return float(t[i - 1] + (level - y[i - 1]) / (y[i] - y[i - 1]) * (t[i] - t[i - 1]))

    rise = crossing(0.9) - crossing(0.1)
    return rise, max(0.0, float(y.max()) - 1.0)  # unit model: the gain cancels


def fit_step(curve: StepCurve, fs: float) -> StepFit | str:
    """A second-order-plus-delay fit to curve.mean; a str says why it cannot be trusted."""
    t, mean = curve.t, curve.mean
    t_end = float(t[-1])
    lo = np.array([0.2, 1.0, 0.05, 0.0])
    hi = np.array([2.0, math.pi * fs, 3.0, len(t) / fs / 2.0])  # delay up to response_s / 2
    tail = mean[int(0.8 * len(mean)):]
    gain0 = float(np.median(tail)) if len(tail) else 1.0
    starts = [
        np.array([gain0, wn0, zeta0, d0])
        for wn0 in (10.0, 50.0, 200.0)
        for zeta0 in (0.5, 1.0)
        for d0 in (0.0, 0.05 * hi[3], 0.3 * hi[3])
    ]
    p = _fit(mean, t, starts, lo, hi)
    rise, overshoot = _measures(p, t_end, fs)
    if rise < MIN_RISE_SAMPLES / fs:
        return (
            f"logged too slowly: the response rises in {rise * 1000:.0f} ms, under "
            f"{MIN_RISE_SAMPLES} samples at {fs:.0f} Hz; log at a higher rate "
            "(SDLOG_PROFILE bit 4, High rate, value 16)"
        )
    if not math.isfinite(rise):
        return f"the step response does not reach 90 % of its gain within {len(t) / fs:g} s"
    span = float(np.ptp(mean))
    nrmse = float(np.sqrt(np.mean((_model(p, t) - mean) ** 2)) / span) if span > 0 else math.inf
    if not nrmse <= MAX_NRMSE:
        return (
            f"the step response does not fit a second-order loop (residual {nrmse:.0%} of its "
            f"range, over the {MAX_NRMSE:.0%} limit)"
        )

    samples: list[tuple[float, float, float]] = []
    for row in curve.curves:
        pb = _fit(row, t, [p], lo, hi)
        samples.append((float(pb[3]), *_measures(pb, t_end, fs)))
    arr = np.array(samples)
    arr[~np.isfinite(arr)] = np.nan
    spread = np.nanstd(arr, axis=0, ddof=1)
    gain, wn, zeta, delay = (float(v) for v in p)
    return StepFit(
        gain, wn, zeta, delay, float(rise), float(overshoot), nrmse,
        {"delay_s": float(spread[0]), "rise_time_s": float(spread[1]),
         "overshoot": float(spread[2])},
    )
