"""A control loop's step response estimated from ordinary flight, and a model fitted to it.

The impulse response is found by least-squares (Wiener-Hopf) deconvolution in the time domain
over windows with stick input: every window whose setpoint moves enough contributes its normal
equations, the pooled equations are solved with a little ridge regularisation, and the running
sum of the impulse response is the step response. A loop whose signals are integrals of
others (attitude angles of rates) is deconvolved on its sample-to-sample changes (Loop.
differenced): a linear system maps the changes through the same impulse response, the offset
(heading, say) drops out, and the changes' flatter spectrum keeps the ridge from smoothing the
response; its fit is still judged on the signals themselves (_level_skill).

Two gates refuse the curve. Variance accounted for (not differenced loops): when the model
explains under MIN_VAF of the measurement's variance in the kept windows, the response is
mostly not the setpoint's doing. Skill (every loop): when the model's squared error is not
under 1 - MIN_SKILL of that of a model with no response (measured = setpoint), the measurement
follows its setpoint without dynamics the log can show; a setpoint regenerated from the
measurement (PX4's yaw while the pilot yaws) is the case. A second-order system with a pure
delay, gain * wn^2 / (s^2 + 2 zeta wn s + wn^2) * e^(-s delay), is fitted to the curve,
unless the curve first moves the wrong way (MAX_INVERSE): closed-loop data, which no loop
model separates.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy.optimize import least_squares

from ...signals import Signal
from .._common import Span
from .loops import (
    RATE_HINT,
    Loop,
    clean,
    no_room,
    pair_on_grid,
    percent,
    setpoint_silences,
    split_spans,
)

HOP_FRACTION = 0.25  # window hop as a fraction of the window length
REGULARISATION = 1e-3  # ridge, as a fraction of the mean diagonal of the normal equations
MIN_WINDOWS = 5  # fewer windows with enough input give no curve
# The impulse-response model must explain at least this fraction of the measurement's variance
# over the kept windows (variance accounted for); below it the response is mostly not the
# setpoint's doing and a fitted curve would look precise and not be.
MIN_VAF = 0.5
# The model's squared error must be at most 1 - MIN_SKILL of a model with no response
# (measured = setpoint), over the same rows: a curve that does no better than passing the
# setpoint straight through reads dynamics into a measurement that shows none.
MIN_SKILL = 0.5
MAX_NRMSE = 0.1  # fit residual RMS over the curve's range above which the fit is refused
MIN_RISE_SAMPLES = 5  # a rise shorter than this many samples is not resolved by the log
# A curve whose minimum before it first reaches 10 % of its final value lies below this
# fraction of that final value moves the wrong way first. Closed-loop data do that: a setpoint
# that reacts to the measured motion (the attitude loop's rate setpoint while it holds the
# attitude) makes the regression read the reverse path, which no loop model separates.
MAX_INVERSE = 0.2
# The gate judges only a curve whose final value is at least this fraction of its range: a
# curve that ends near zero has no steady response to measure a wrong-way move against. At
# 0.1 the reported fraction is at most 10 in size.
MIN_FINAL_OF_RANGE = 0.1
# The curve has reached 10 % of its final value once it stays there this many samples, so a
# one-sample noise crossing does not end the search early.
REACHED_SAMPLES = 3
# Flight modes (topic_map.NAV_STATES names) that hold position: the attitude and velocity
# setpoints come from the position controller. Every AUTO_ mode counts too.
POSITION_MODES = frozenset({"POSCTL", "POSITION_SLOW", "OFFBOARD", "ORBIT"})
# Modes that also run the outer loop of velocity and position on the vertical axis.
_ALTITUDE_MODES = POSITION_MODES | {"ALTCTL"}
_NEUTRAL = (
    "the setpoint reacts to the measured motion, or an oscillation masks the response "
    "(closed loop)",
    "fly with sharp stick inputs",
)


def _closed_loop(loop: str, mode: str | None) -> tuple[str, str]:
    """(why, what to fly) for a curve that moves the wrong way first, from the loop and the
    flight mode over its kept windows; a cause is named only when the mode implies it."""
    in_position = mode is not None and (mode in POSITION_MODES or mode.startswith("AUTO_"))
    if loop == "rate" and mode is not None and mode != "ACRO":
        return ("the rate setpoint follows the measured attitude in this mode (closed loop)",
                "fly in Acro or with sharp stick inputs")
    if loop == "attitude" and in_position:
        return ("the attitude setpoint follows the measured velocity or position in this mode "
                "(closed loop)", "fly in Stabilized or with sharp stick inputs")
    if loop == "velocity" and (in_position or mode in _ALTITUDE_MODES):
        return ("the velocity setpoint follows the measured position in this mode "
                "(closed loop)", "fly with sharp stick inputs")
    if loop == "position" and (in_position or mode in _ALTITUDE_MODES):
        return ("the position setpoint is regenerated from the measured position "
                "(closed loop)", "fly with sharp stick inputs or steps in a mission")
    return _NEUTRAL
BOOTSTRAP = 30  # resamples of the kept windows for the spread of the curve and the fit
_SEED = 0  # the bootstrap's, so results are reproducible
_FINE = 10  # rise time and overshoot are read off the model on a grid this much finer
# The bootstrap resamples blocks of consecutive kept windows, not single windows: windows
# overlap (4 at a hop of 0.25 cover one window of new data), so single ones are not independent.
# Blocks are at least _MIN_BLOCK windows and there are at most about _MAX_BLOCKS of them, which
# also bounds the memory the normal equations take.
_MIN_BLOCK = 4
_MAX_BLOCKS = 200


@dataclass
class StepCurve:
    t: np.ndarray  # s after the step, 0, 1/fs, ...
    mean: np.ndarray  # step response from all kept windows pooled
    std: np.ndarray  # spread of the bootstrap step responses at each t
    windows: list[Span]  # one per kept window
    inputs: np.ndarray  # setpoint standard deviation in each kept window
    curves: np.ndarray  # the step response of each bootstrap resample, one row per resample
    vaf: float  # fraction of the measurement's variance the model explains; NaN if differenced
    skill: float  # 1 - the model's squared error over that of a model with no response
    path: str = "setpoint"  # what was regressed on: "setpoint" (today's), "stick" or "acro"
    mode: str | None = None  # the flight mode the kept windows spend most time in (new paths)
    instrument: float = math.nan  # strength of the stage-one fit of a projected regressor


@dataclass
class StepFit:
    gain: float
    wn: float  # rad/s
    zeta: float
    delay_s: float
    rise_time_s: float  # 10 to 90 % of the gain
    overshoot: float  # (peak - gain) / gain, 0 when the response never exceeds its gain
    nrmse: float  # fit residual RMS over the range of the averaged curve
    # bootstrap spread of delay_s, rise_time_s, overshoot, zeta and wn (NaN: unknown)
    std: dict[str, float]
    note: str = ""  # why the spread is unknown, when it is


def _windows(spans: list[Span], window_s: float, t_meas: np.ndarray) -> list[Span]:
    """Windows of window_s, hopped by HOP_FRACTION of it, each inside one span and starting on
    the first measurement sample at or after its nominal start. Starting on a sample keeps the
    held setpoint and the interpolated measurement in phase; a start between samples would bias
    the delay by up to a sample."""
    hop = HOP_FRACTION * window_s
    out: list[Span] = []
    for t0, t1 in spans:
        k = 0
        while t0 + k * hop + window_s <= t1 + 1e-9:
            i = int(np.searchsorted(t_meas, t0 + k * hop - 1e-9, side="left"))
            k += 1
            if i >= len(t_meas):
                break
            w0 = float(t_meas[i])
            if w0 + window_s > t1 + 1e-9:
                break
            if not out or w0 != out[-1][0]:
                out.append((w0, w0 + window_s))
    return out


def _length(spans: list[Span]) -> float:
    return float(sum(t1 - t0 for t0, t1 in spans))


def _setpoint_gaps(
    sp: tuple[np.ndarray, np.ndarray], hold: bool, margin: float, spans: list[Span]
) -> list[tuple[float, float]]:
    """(start, duration) of each time the setpoint is missing on the grid, for split_spans.
    A run of non-finite samples, held (zero order), spoils the grid from its first sample to
    the next finite one; interpolated, from the finite sample before it to the one after. A
    setpoint not published (loops.setpoint_silences: before its first sample, after its last,
    and in gaps of more than STALE_PERIODS sample periods) is missing too. Each is widened by
    `margin` (a grid step) so float rounding never lets a spoilt point in; unbounded ends are
    clipped just outside the spans."""
    st, sy = sp
    if not spans or len(st) == 0:
        return []
    lo = min(t0 for t0, _ in spans) - 1.0
    hi = max(t1 for _, t1 in spans) + 1.0
    gaps: list[tuple[float, float]] = []

    def add(a: float, b: float) -> None:
        a, b = max(a - margin, lo), min(b + margin, hi)
        if b > a:
            gaps.append((a, b - a))

    for a, b in setpoint_silences(st, hold):
        add(a, b)
    bad = np.flatnonzero(~np.isfinite(sy))
    if len(bad) == 0:
        return gaps
    breaks = np.flatnonzero(np.diff(bad) > 1)
    firsts = bad[np.concatenate([[0], breaks + 1])]
    lasts = bad[np.concatenate([breaks, [len(bad) - 1]])]
    for i, j in zip(firsts, lasts, strict=True):
        # held or interpolated, the grid before the first sample takes its value
        a = -math.inf if i == 0 else float(st[i] if hold else st[i - 1])
        b = float(st[j + 1]) if j + 1 < len(st) else math.inf
        add(a, b)
    return gaps


def _normal_equations(x: np.ndarray, y: np.ndarray, n: int) -> tuple[np.ndarray, np.ndarray]:
    """(X^T X, X^T y) of the covariance method: y[k] regressed on x[k], x[k-1] .. x[k-n+1],
    only rows whose whole input history lies inside the window; no taper, no mean removal.
    (The frequency-domain per-window method biased the curve on short windows.)"""
    rows = sliding_window_view(x, n)[:, ::-1]
    return rows.T @ rows, rows.T @ y[n - 1:]


def _impulse(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Impulse response from pooled normal equations, ridge-regularised."""
    n = len(b)
    ridge = REGULARISATION * float(np.trace(a)) / n
    return np.linalg.solve(a + ridge * np.eye(n), b)


def _step(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Step response from pooled normal equations: the running sum of the impulse response."""
    return np.cumsum(_impulse(a, b))


def _detrended_sse(r: np.ndarray) -> float:
    """Sum of squares of r after removing its least-squares straight line."""
    k = np.arange(len(r), dtype=np.float64)
    k -= k.mean()
    r = r - r.mean()
    kk = float(k @ k)
    if kk > 0:
        r = r - (float(k @ r) / kk) * k
    return float(r @ r)


def _skill(model_sse: float, baseline_sse: float) -> float:
    """1 - model / baseline; 0 when the baseline is perfect (nothing left to explain)."""
    return 1.0 - model_sse / baseline_sse if baseline_sse > 0 else 0.0


def _level_skill(
    h: np.ndarray,
    windows: list[Span],
    sp: tuple[np.ndarray, np.ndarray],
    meas: tuple[np.ndarray, np.ndarray],
    fs: float,
    hold: bool = True,
) -> float:
    """Skill of a differenced loop, judged on the signals themselves: the measurement predicted
    by convolving the setpoint with h against the setpoint passed straight through, each
    residual detrended per window (an offset or drift, heading say, is no evidence either way).
    Judged on the changes instead, the disturbances that dominate an attitude's sample-to-sample
    motion would refuse curves the angles are well explained by."""
    n = len(h)
    model, baseline = 0.0, 0.0
    for w0, w1 in windows:
        x, y = pair_on_grid(sp, meas, w0, w1, fs, hold)[1:]
        y = y[n - 1:]
        model += _detrended_sse(y - np.convolve(x, h, mode="valid"))
        baseline += _detrended_sse(y - x[n - 1:])
    return _skill(model, baseline)


class _Pool:
    """What deconvolve sums over its kept windows: the regressor's normal equations in blocks of
    consecutive windows (the bootstrap resamples the blocks), the gate totals, and the windows
    and their inputs. `curve` runs the checks and the bootstrap on them.

    The gates judge the structural model y ~ setpoint * h, so their residual needs the
    setpoint's own normal equations. When the regressor is the setpoint (the very same array,
    as deconvolve passes it), those are the pooled ones and the residual is computed from them
    exactly as it always was. When a window's regressor is another array (a projection of the
    setpoint), `setpoint_a`, `setpoint_b` and `setpoint_yty` are accumulated separately and the
    residual uses those. A pool is one or the other (`split`), fixed by its first add."""

    def __init__(self, n_resp: int, n_candidates: int):
        self.n_resp = n_resp
        self.block = max(_MIN_BLOCK, math.ceil(n_candidates / _MAX_BLOCKS))
        n_blocks = math.ceil(n_candidates / self.block)
        # Zeros are allocated lazily, so unused blocks cost nothing.
        self.a_blocks = np.zeros((n_blocks, n_resp, n_resp))
        self.b_blocks = np.zeros((n_blocks, n_resp))
        self.windows: list[Span] = []
        self.inputs: list[float] = []
        # Not differenced, for the gates: sum of y^2, sum of y, the number of regression rows
        # and the squared error of a model with no response (y = setpoint). Scalars, so they
        # are kept as totals; the model's residual follows from A and b (see curve).
        self.yty, self.y_sum, self.rows, self.identity_sse = 0.0, 0.0, 0, 0.0
        self.split: bool | None = None  # regressor is not the setpoint; None before an add
        self.setpoint_a = np.zeros((n_resp, n_resp))
        self.setpoint_b = np.zeros(n_resp)
        self.setpoint_yty = 0.0
        self.missing = 0.0  # s of air time without a setpoint, for the "too few windows" reason

    def add(
        self,
        regressor: np.ndarray,
        target: np.ndarray,
        setpoint: np.ndarray,
        window: Span,
        spread: float,
    ) -> None:
        """One kept window; `regressor` is `setpoint` itself on the setpoint's own path, and
        `spread` is the setpoint's standard deviation in the window."""
        n = self.n_resp
        split = regressor is not setpoint
        if self.split is None:
            self.split = split
        elif self.split != split:
            raise ValueError("a pool takes the setpoint or another regressor, not both")
        j = len(self.windows) // self.block
        a, b = _normal_equations(regressor, target, n)
        self.a_blocks[j] += a
        self.b_blocks[j] += b
        y_rows = target[n - 1:]
        self.yty += float(y_rows @ y_rows)
        self.y_sum += float(y_rows.sum())
        self.rows += len(y_rows)
        d = y_rows - setpoint[n - 1:]
        self.identity_sse += float(d @ d)
        if split:
            sa, sb = _normal_equations(setpoint, target, n)
            self.setpoint_a += sa
            self.setpoint_b += sb
            self.setpoint_yty += float(y_rows @ y_rows)
        self.windows.append(window)
        self.inputs.append(spread)

    def curve(self, loop: Loop, sp_clean, meas_clean, fs: float) -> StepCurve | str:
        """The checks (windows, blocks, VAF, skill) and the bootstrap; a str says why none."""
        windows, block, n_resp = self.windows, self.block, self.n_resp
        if len(windows) < MIN_WINDOWS:
            need = (
                f"(standard deviation at least {loop.min_input:g} {loop.unit}); "
                f"{MIN_WINDOWS} are needed"
            )
            # Named as a cause only when it could have cost a window: a few seconds missing
            # beside a quiet setpoint is not why there are no windows.
            if self.missing >= loop.window_s:
                return (
                    f"the {loop.name} setpoint is missing for {self.missing:.0f} s of the air "
                    f"time, leaving only {len(windows)} windows of {loop.window_s:g} s with "
                    f"enough setpoint input {need}"
                )
            return (
                f"only {len(windows)} windows of {loop.window_s:g} s have enough setpoint "
                f"input " + need
            )
        used = math.ceil(len(windows) / block)
        if used < 2:
            return (
                f"the {len(windows)} windows with enough setpoint input fill one block of "
                f"{block}; the spread of the step response needs at least two"
            )
        a_blocks, b_blocks = self.a_blocks[:used], self.b_blocks[:used]
        a_all, b_all = a_blocks.sum(axis=0), b_blocks.sum(axis=0)
        h = _impulse(a_all, b_all)
        if loop.differenced:
            vaf = math.nan
            skill = _level_skill(h, windows, sp_clean, meas_clean, fs, loop.hold_setpoint)
        else:
            # sum (y - X h)^2 = y'y - 2 h'b + h'A h, over every regression row of the kept
            # windows, X the setpoint's: the pooled equations when they are the regressor's too
            if self.split:
                yty, b_sp, a_sp = self.setpoint_yty, self.setpoint_b, self.setpoint_a
            else:
                yty, b_sp, a_sp = self.yty, b_all, a_all
            residual = yty - 2.0 * float(h @ b_sp) + float(h @ a_sp @ h)
            total = self.yty - self.y_sum * self.y_sum / self.rows
            vaf = 1.0 - residual / total if total > 0 else 0.0
            if not vaf >= MIN_VAF:
                return (
                    f"the measured {loop.name} follows its setpoint too loosely to estimate a "
                    f"step response: the model explains {percent(max(vaf, 0.0))} of it, under "
                    f"{percent(MIN_VAF)}"
                )
            skill = _skill(residual, self.identity_sse)
        if not skill >= MIN_SKILL:
            return (
                f"the measured {loop.name} follows its setpoint without measurable dynamics: a "
                f"model with no response explains it as well (skill {percent(skill)})"
            )
        mean = np.cumsum(h)
        rng = np.random.default_rng(_SEED)
        curves = np.empty((BOOTSTRAP, n_resp))
        for i in range(BOOTSTRAP):
            counts = np.bincount(rng.integers(0, used, used), minlength=used).astype(np.float64)
            curves[i] = _step(
                np.tensordot(counts, a_blocks, axes=1), np.tensordot(counts, b_blocks, axes=1)
            )
        return StepCurve(
            np.arange(n_resp) / fs, mean, curves.std(axis=0, ddof=1), windows,
            np.array(self.inputs), curves, float(vaf), float(skill),
        )


def deconvolve(
    sp: Signal,
    meas: Signal,
    spans: list[Span],
    loop: Loop,
    fs: float,
    in_air: list[Span] | None = None,
) -> StepCurve | str:
    """The loop's step response from the windows of `spans` whose setpoint moves at least
    loop.min_input (standard deviation), with its bootstrap spread; a str says why there is
    none. The spans are first cut where the setpoint is missing (NaN: an axis the flight mode
    does not control), so windows are laid on the time it exists. `in_air`, the spans before
    logging dropouts cut them, lets the reason blame the dropouts only when they are why no
    window fits."""
    if len(sp.t) == 0 or len(meas.t) == 0:
        return f"the log has no {loop.name} setpoint or measurement samples"
    if not math.isfinite(fs) or fs <= 0:
        return f"the {loop.name} measurement has too few samples to tell its sample rate"
    n_resp = int(round(loop.response_s * fs))
    if n_resp < 2:
        return (
            f"the {loop.name} loop is logged too slowly ({fs:.0f} Hz) to follow a response; "
            + RATE_HINT
        )
    sp_clean, meas_clean = clean(sp), clean(meas)
    # Windows are laid on the time the setpoint exists, so a finite run is never lost to the
    # hop grid; the in-air time without one is counted for the reason.
    gaps = _setpoint_gaps(sp_clean, loop.hold_setpoint, 1.0 / fs, spans)
    covered = split_spans(spans, gaps, min_s=0.0)
    missing = _length(spans) - _length(covered)
    candidates = _windows(covered, loop.window_s, meas_clean[0])
    if not candidates and missing < loop.window_s:
        # No window was there to look at: the stick is not the cause. The dropouts are, when
        # the air time before they cut it held a window and after it holds none.
        return no_room(f"one {loop.window_s:g} s window", loop.window_s, spans, in_air, covered)
    pool = _Pool(n_resp, len(candidates))
    pool.missing = missing
    for w0, w1 in candidates:
        x, y = pair_on_grid(sp_clean, meas_clean, w0, w1, fs, loop.hold_setpoint)[1:]
        if not (np.isfinite(x).all() and np.isfinite(y).all()):
            continue
        spread = float(np.std(x))
        if spread < loop.min_input:
            continue
        if loop.differenced:  # same impulse response, no offset, input spectrum flattened
            x, y = np.diff(x), np.diff(y)
        if len(x) <= n_resp:
            continue
        pool.add(x, y, x, (w0, w1), spread)
    return pool.curve(loop, sp_clean, meas_clean, fs)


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


def fitted_step(fit: StepFit, t: np.ndarray) -> np.ndarray:
    """The fitted model's step response at the lags t (s after the step)."""
    return _model(np.array([fit.gain, fit.wn, fit.zeta, fit.delay_s]), np.asarray(t, float))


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


def _inverse(mean: np.ndarray, final: float) -> float | None:
    """How far the curve moves the wrong way before it first reaches 10 % of `final` (and
    stays there REACHED_SAMPLES samples), as a fraction of `final` (negative), when that is
    beyond MAX_INVERSE; else None. A final value under MIN_FINAL_OF_RANGE of the curve's range
    is not judged."""
    if not final > 0 or final < MIN_FINAL_OF_RANGE * float(np.ptp(mean)):
        return None
    above = mean >= 0.1 * final
    k = REACHED_SAMPLES
    held = np.flatnonzero(sliding_window_view(above, k).all(axis=1)) if len(above) >= k else []
    before = mean[: held[0]] if len(held) else mean
    if len(before) == 0:
        return None
    low = float(before.min()) / final
    return low if low < -MAX_INVERSE else None


def fit_step(
    curve: StepCurve, fs: float, loop: str = "", mode: str | None = None
) -> StepFit | str:
    """A second-order-plus-delay fit to curve.mean; a str says why it cannot be trusted.
    `loop` (the loop's name) and `mode` (the flight mode over the kept windows, a
    topic_map.NAV_STATES name) word the reason when the curve moves the wrong way first."""
    t, mean = curve.t, curve.mean
    if len(t) < 4 or len(mean) != len(t):
        return "the step response is too short to fit"
    t_end = float(t[-1])
    lo = np.array([0.2, 1.0, 0.05, 0.0])
    hi = np.array([2.0, math.pi * fs, 3.0, len(t) / fs / 2.0])  # delay up to response_s / 2
    tail = mean[int(0.8 * len(mean)):]
    gain0 = float(np.median(tail)) if len(tail) else 1.0
    inverse = _inverse(mean, gain0)
    if inverse is not None:
        why, fix = _closed_loop(loop, mode)
        return (
            f"the step response first moves the wrong way (to {inverse:.2f} of its final "
            f"value): {why}, so the step cannot be separated; {fix}"
        )
    starts = [
        np.array([gain0, wn0, zeta0, d0])
        for wn0 in (10.0, 50.0, 200.0)
        for zeta0 in (0.5, 1.0)
        for d0 in (0.0, 0.05 * hi[3], 0.3 * hi[3])
    ]
    p = _fit(mean, t, starts, lo, hi)
    # The fit is judged first: a rise time read off a model that does not fit is no evidence
    # of slow logging.
    span = float(np.ptp(mean))
    nrmse = float(np.sqrt(np.mean((_model(p, t) - mean) ** 2)) / span) if span > 0 else math.inf
    if not nrmse <= MAX_NRMSE:
        return (
            f"the step response does not fit a second-order loop (residual {percent(nrmse)} of its "
            f"range, over the {percent(MAX_NRMSE)} limit)"
        )
    rise, overshoot = _measures(p, t_end, fs)
    if rise < MIN_RISE_SAMPLES / fs:
        return (
            f"logged too slowly: the response rises in {rise * 1000:.0f} ms, under "
            f"{MIN_RISE_SAMPLES} samples at {fs:.0f} Hz; " + RATE_HINT
        )
    if not math.isfinite(rise):
        return f"the step response does not reach 90 % of its gain within {len(t) / fs:g} s"

    keys = ("delay_s", "rise_time_s", "overshoot", "zeta", "wn")
    samples = np.array([
        (float(pb[3]), *_measures(pb, t_end, fs), float(pb[2]), float(pb[1]))
        for pb in (_fit(row, t, [p], lo, hi) for row in curve.curves)
    ]).reshape(-1, len(keys))
    good = np.isfinite(samples).all(axis=1)
    failed = len(samples) - int(good.sum())
    note = ""
    if int(good.sum()) < 2 or failed > len(samples) / 2:
        spread = np.full(len(keys), np.nan)
        note = (
            f"spread unknown: {failed} of {len(samples)} bootstrap refits never reached 90 % "
            "of their gain"
        )
    else:
        spread = samples[good].std(axis=0, ddof=1)
    gain, wn, zeta, delay = (float(v) for v in p)
    return StepFit(
        gain, wn, zeta, delay, float(rise), float(overshoot), nrmse,
        {key: float(v) for key, v in zip(keys, spread, strict=True)},
        note,
    )
