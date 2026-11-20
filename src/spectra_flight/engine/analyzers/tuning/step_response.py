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

Outside Acro the rate setpoint is the attitude controller's reaction to the measured attitude,
so least squares on it is biased. `estimate` separates it through the pilot's stick: stage one
predicts the setpoint from the stick (x-hat), and stage two is the deconvolution above solved
as an instrumental-variable regression, (X-hat^T X) h = X-hat^T y with an intercept per window
(_iv_equations): x-hat's lags instrument the actual setpoint's lags. Regressing on x-hat's lags
instead (plain two-stage least squares) is consistent only if stage one's residual is
orthogonal to every lag of x-hat, which a stage one of finite horizon does not give: on the
synthetic closed loop without a disturbance it puts the delay measurably off the true one,
where the instrumental-variable solve does not. That solve needs only x-hat to be exogenous,
which it is, being a function of the stick alone.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy.optimize import least_squares

from ...results import Segment
from ...signals import Signal
from .._common import Span
from .loops import (
    OPEN_LOOP_MODES,
    RATE_HINT,
    STICK_MODES,
    Loop,
    clean,
    mode_spans,
    no_room,
    pair_on_grid,
    percent,
    setpoint_silences,
    split_spans,
    stick_gaps,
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


def _closed_loop(loop: str, mode: str | None, path: str = "setpoint") -> tuple[str, str]:
    """(why, what to fly) for a curve that moves the wrong way first, from the loop and the
    flight mode over its kept windows; a cause is named only when the mode implies it. On the
    stick path the reaction through the stick is what is left."""
    if path == "stick":
        return (
            "even separated through the stick, an oscillation or a pilot reacting to the "
            "motion masks the response", "fly with sharp stick inputs",
        )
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
    inputs: np.ndarray  # regressor standard deviation in each kept window (stick path: x-hat's)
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
    # bootstrap spread of delay_s, rise_time_s, overshoot, zeta, wn and gain (NaN: unknown)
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


def _iv_equations(
    z: np.ndarray, x: np.ndarray, y: np.ndarray, n: int
) -> tuple[np.ndarray, np.ndarray]:
    """(Z^T X, Z^T y): the instrumental-variable normal equations of y[k] on x[k] .. x[k-n+1]
    with z[k] .. z[k-n+1] as the instruments, on the covariance method's rows, with an
    intercept per window: X's columns and y are demeaned over those rows. Not symmetric.

    The intercept keeps the solve consistent. Demeaned over the whole window instead, y and x
    leave a constant per window in the structural error (y lags x, so y's window mean is not
    the gain times x's), and the instruments' lags correlate with it: a held stick (yaw) then
    biases gain and delay even without a disturbance. Demeaned over the rows, the constant is
    gone; z needs no demeaning, as Z^T X~ = Z~^T X~ when X~'s columns sum to zero."""
    zr = sliding_window_view(z, n)[:, ::-1]
    xr = sliding_window_view(x, n)[:, ::-1]
    xr = xr - xr.mean(axis=0)
    y_rows = y[n - 1:]
    return zr.T @ xr, zr.T @ (y_rows - y_rows.mean())


def _impulse(a: np.ndarray, b: np.ndarray, iv: bool = False) -> np.ndarray:
    """Impulse response from pooled normal equations, ridge-regularised. The ridge scales with
    the mean diagonal; `iv` (non-symmetric instrumental-variable equations) takes its
    magnitude, which can be negative there."""
    n = len(b)
    diagonal = float(np.abs(np.diagonal(a)).sum()) if iv else float(np.trace(a))
    ridge = REGULARISATION * diagonal / n
    return np.linalg.solve(a + ridge * np.eye(n), b)


def _step(a: np.ndarray, b: np.ndarray, iv: bool = False) -> np.ndarray:
    """Step response from pooled normal equations: the running sum of the impulse response."""
    return np.cumsum(_impulse(a, b, iv))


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
    setpoint's own normal equations, which every window adds to `setpoint_a`, `setpoint_b` and
    `setpoint_yty`. When the regressor is the setpoint (the very same array, as deconvolve and
    the Acro windows pass it), those are the window's regressor equations, added a second time
    at no extra cost. A window whose regressor is another array (the stick's part of the
    setpoint) makes the pool `split`: its blocks then hold the instrumental-variable equations
    (that array's lags as instruments, the setpoint's as regressors; _iv_equations), and the
    residual uses the setpoint totals. A pool with no split window computes it from the pooled
    blocks, exactly as it always was.

    On a split pool the gates judge the structural model without the per-window intercept the IV
    solve allows for. That is conservative: VAF and skill can only fall."""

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
        self.split = False  # some window's regressor is not its setpoint
        self.setpoint_a = np.zeros((n_resp, n_resp))
        self.setpoint_b = np.zeros(n_resp)
        self.setpoint_yty = 0.0
        self.missing = 0.0  # s of air time without a setpoint, for the "too few windows" reason
        self.stick = False  # some window is the stick path's: its refusals say "stick input"

    def add(
        self,
        regressor: np.ndarray,
        target: np.ndarray,
        setpoint: np.ndarray,
        window: Span,
        spread: float,
    ) -> None:
        """One kept window; `regressor` is `setpoint` itself on the setpoint's own path, and
        `spread` is the regressor's standard deviation in the window."""
        n = self.n_resp
        split = regressor is not setpoint
        j = len(self.windows) // self.block
        if split:  # the regressor instruments the setpoint
            a, b = _iv_equations(regressor, setpoint, target, n)
        else:
            a, b = _normal_equations(regressor, target, n)
        self.a_blocks[j] += a
        self.b_blocks[j] += b
        y_rows = target[n - 1:]
        yy = float(y_rows @ y_rows)
        self.yty += yy
        self.y_sum += float(y_rows.sum())
        self.rows += len(y_rows)
        d = y_rows - setpoint[n - 1:]
        self.identity_sse += float(d @ d)
        if split:
            self.split = True
            a, b = _normal_equations(setpoint, target, n)
        self.setpoint_a += a
        self.setpoint_b += b
        self.setpoint_yty += yy
        self.windows.append(window)
        self.inputs.append(spread)

    def curve(self, loop: Loop, sp_clean, meas_clean, fs: float) -> StepCurve | str:
        """The checks (windows, blocks, VAF, skill) and the bootstrap; a str says why none."""
        windows, block, n_resp = self.windows, self.block, self.n_resp
        kind = "stick" if self.stick else "setpoint"
        if len(windows) < MIN_WINDOWS:
            if self.stick:
                need = (
                    f"(the stick's part of the setpoint moving at least {loop.min_input:g} "
                    f"{loop.unit}); {MIN_WINDOWS} are needed"
                )
            else:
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
                    f"enough {kind} input {need}"
                )
            return (
                f"only {len(windows)} windows of {loop.window_s:g} s have enough {kind} "
                f"input " + need
            )
        used = math.ceil(len(windows) / block)
        if used < 2:
            return (
                f"the {len(windows)} windows with enough {kind} input fill one block of "
                f"{block}; the spread of the step response needs at least two"
            )
        a_blocks, b_blocks = self.a_blocks[:used], self.b_blocks[:used]
        a_all, b_all = a_blocks.sum(axis=0), b_blocks.sum(axis=0)
        h = _impulse(a_all, b_all, self.split)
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
                np.tensordot(counts, a_blocks, axes=1), np.tensordot(counts, b_blocks, axes=1),
                self.split,
            )
        return StepCurve(
            np.arange(n_resp) / fs, mean, curves.std(axis=0, ddof=1), windows,
            np.array(self.inputs), curves, float(vaf), float(skill),
        )


def _unusable(sp: Signal, meas: Signal, loop: Loop, fs: float) -> str | None:
    """Why the signals cannot give a step response whatever the windows; None when they can."""
    if len(sp.t) == 0 or len(meas.t) == 0:
        return f"the log has no {loop.name} setpoint or measurement samples"
    if not math.isfinite(fs) or fs <= 0:
        return f"the {loop.name} measurement has too few samples to tell its sample rate"
    if int(round(loop.response_s * fs)) < 2:
        return (
            f"the {loop.name} loop is logged too slowly ({fs:.0f} Hz) to follow a response; "
            + RATE_HINT
        )
    return None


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
    unusable = _unusable(sp, meas, loop, fs)
    if unusable is not None:
        return unusable
    n_resp = int(round(loop.response_s * fs))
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
    for w in candidates:
        got = _setpoint_window(sp_clean, meas_clean, w, loop, fs, n_resp)
        if got is not None:
            x, y, spread = got
            pool.add(x, y, x, w, spread)
    return pool.curve(loop, sp_clean, meas_clean, fs)


def _setpoint_window(
    sp_clean, meas_clean, window: Span, loop: Loop, fs: float, n_resp: int
) -> tuple[np.ndarray, np.ndarray, float] | None:
    """One window regressed on its setpoint (today's path, and Acro's): setpoint, measurement
    and the setpoint's standard deviation; None when a sample is missing, the setpoint moves
    less than loop.min_input, or the window is too short for the response."""
    w0, w1 = window
    x, y = pair_on_grid(sp_clean, meas_clean, w0, w1, fs, loop.hold_setpoint)[1:]
    if not (np.isfinite(x).all() and np.isfinite(y).all()):
        return None
    spread = float(np.std(x))
    if spread < loop.min_input:
        return None
    if loop.differenced:  # same impulse response, no offset, input spectrum flattened
        x, y = np.diff(x), np.diff(y)
    if len(x) <= n_resp:
        return None
    return x, y, spread


# --- the stick-separated path ------------------------------------------------------------------

# Stage one must explain at least this fraction of the rate setpoint (1 - SSE / sum of squares,
# over the windows where the stick moves); below it the stick's part of the setpoint is too
# small a share to separate the response from the attitude controller's reaction.
MIN_INSTRUMENT = 0.2
STICK_MIN_INPUT = 0.02  # a window's stick moves when its standard deviation (full stick 1) is this
STAGE1_S = 0.5  # s of stick history stage one regresses the setpoint on
STAGE1_RIDGE = 1e-6  # stage one's ridge, as a fraction of the mean diagonal of its equations


def _held(sig: tuple[np.ndarray, np.ndarray], grid: np.ndarray, fs: float) -> np.ndarray:
    """A clean signal held (zero order) onto `grid`, by pair_on_grid's hold rule."""
    st, sy = sig
    idx = np.searchsorted(st, grid + 1e-6 / fs, side="right") - 1
    return sy[np.clip(idx, 0, len(st) - 1)]


def _stage1_rows(s: np.ndarray, m: int) -> np.ndarray:
    """Stage one's regressors on a window's rows, from the stick `s` held on the grid that
    starts m + 1 samples before the window: row k holds the changes s[k] - s[k-1] ..
    s[k-m+1] - s[k-m], then the level s[k-m] minus its mean over the rows. The changes span a
    filter on the stick without the near-collinear columns of its levels; the one level term
    carries a stick held longer than the horizon (a yaw-rate command)."""
    n = len(s) - m - 1
    rows = np.empty((n, m + 1))
    rows[:, :m] = sliding_window_view(np.diff(s)[1:], m)[:, ::-1]
    level = s[1:n + 1]
    rows[:, m] = level - level.mean()
    return rows


@dataclass
class _StickWindow:
    window: Span
    stick: np.ndarray  # held on the grid from m + 1 samples before the window to its end
    setpoint: np.ndarray  # on the window's rows
    measured: np.ndarray  # on the window's rows
    moving: bool  # the stick's standard deviation on the rows is at least STICK_MIN_INPUT
    xhat: np.ndarray | None = None  # stage one's prediction of the setpoint on the rows


@dataclass
class _StageOne:
    windows: list[_StickWindow]  # every stick window with all its samples, each with x-hat
    moving: int  # how many of them have a moving stick
    strength: float  # 1 - SSE / sum of squares over the moving windows; NaN without one


def _stage_one(
    stick_clean, sp_clean, meas_clean, candidates: list[Span], loop: Loop, fs: float
) -> _StageOne:
    """The stick's part of the rate setpoint in each window: the setpoint, demeaned per window,
    regressed on the stick's recent changes and level (_stage1_rows), with one coefficient
    vector from the normal equations pooled over every window, whether or not its stick
    moves (a still stick adds nothing). Solved once: the bootstrap resamples stage two only."""
    m = int(round(STAGE1_S * fs))
    a, b = np.zeros((m + 1, m + 1)), np.zeros(m + 1)
    windows: list[_StickWindow] = []
    for w0, w1 in candidates:
        grid, x, y = pair_on_grid(sp_clean, meas_clean, w0, w1, fs, loop.hold_setpoint)
        s = _held(stick_clean, w0 + np.arange(-(m + 1), len(grid)) / fs, fs)
        if not (np.isfinite(x).all() and np.isfinite(y).all() and np.isfinite(s).all()):
            continue
        rows = _stage1_rows(s, m)
        a += rows.T @ rows
        b += rows.T @ (x - x.mean())
        moving = float(np.std(s[m + 1:])) >= STICK_MIN_INPUT
        windows.append(_StickWindow((w0, w1), s, x, y, moving))
    moving = sum(w.moving for w in windows)
    if moving == 0:
        return _StageOne(windows, 0, math.nan)
    ridge = STAGE1_RIDGE * float(np.trace(a)) / (m + 1)
    theta = np.linalg.solve(a + ridge * np.eye(m + 1), b)
    sse, total = 0.0, 0.0
    for w in windows:
        w.xhat = _stage1_rows(w.stick, m) @ theta
        if w.moving:
            target = w.setpoint - w.setpoint.mean()
            r = target - w.xhat
            sse += float(r @ r)
            total += float(target @ target)
    return _StageOne(windows, moving, 1.0 - sse / total if total > 0 else 0.0)


def _mode(windows: list[Span], modes: list[Segment]) -> str | None:
    """The flight mode the windows spend the most time in; None without mode segments."""
    time: dict[str, float] = {}
    for w0, w1 in windows:
        for m in modes:
            overlap = min(w1, m.t1) - max(w0, m.t0)
            if m.kind == "mode" and overlap > 0:
                time[m.name] = time.get(m.name, 0.0) + overlap
    return max(time, key=lambda name: time[name]) if time else None


def _mode_names(spans: list[Span], modes: list[Segment], names: frozenset[str]) -> str:
    """The modes of `names` flown in `spans`, in time order, joined by " and "."""
    out: list[str] = []
    for m in sorted(modes, key=lambda m: m.t0):
        if m.name in names and m.name not in out and mode_spans(spans, [m], names):
            out.append(m.name)
    return " and ".join(out)


def estimate(
    sp: Signal,
    meas: Signal,
    stick: Signal | None,
    spans: list[Span],
    loop: Loop,
    fs: float,
    modes: list[Segment],
    in_air: list[Span] | None = None,
) -> StepCurve | str:
    """The loop's step response, with the windows chosen by the flight mode they lie in; a str
    says why there is none. `stick` is the loop axis's instrument (Loop.instrument; None when
    the log lacks it) and `modes` the flight's mode segments.

    Outside Acro the rate setpoint is the attitude controller's reaction to the measured
    attitude, so a disturbance on the rate reaches it and least squares on it is biased. The
    windows in OPEN_LOOP_MODES are regressed on their setpoint (today's estimate: there the
    setpoint is the pilot's command), those in STICK_MODES on their setpoint with the stick's
    part of it (_stage_one) as the instrument (_iv_equations). When those windows reach
    MIN_WINDOWS they alone give the curve (path "stick" or "acro"). Otherwise today's deconvolve
    runs on the time in the other modes only (path "setpoint"); a window that spans a mode
    change belongs to no class. When neither gives a curve, the reasons of the stick path lead
    on a flight with Stabilized or Altitude time, after the dropouts and the missing setpoint.
    A loop with no instrument, and a flight with no Acro, Stabilized or Altitude time, get
    deconvolve on `spans` unchanged."""
    stick_time = mode_spans(spans, modes, STICK_MODES)
    if loop.instrument is None or not (stick_time or mode_spans(spans, modes, OPEN_LOOP_MODES)):
        return deconvolve(sp, meas, spans, loop, fs, in_air)
    unusable = _unusable(sp, meas, loop, fs)
    if unusable is not None:
        return unusable
    if stick is not None and len(stick.t) == 0:
        stick = None
    n_resp = int(round(loop.response_s * fs))
    sp_clean, meas_clean = clean(sp), clean(meas)
    covered = split_spans(spans, _setpoint_gaps(sp_clean, loop.hold_setpoint, 1.0 / fs, spans),
                          min_s=0.0)
    missing = _length(spans) - _length(covered)
    t_meas = meas_clean[0]
    acro = _windows(mode_spans(covered, modes, OPEN_LOOP_MODES), loop.window_s, t_meas)

    stage: _StageOne | None = None
    if stick is not None:
        stick_clean = clean(stick)
        held = mode_spans(covered, modes, STICK_MODES)
        held = split_spans(held, stick_gaps(stick_clean[0], held), min_s=0.0)
        # Stage one looks STAGE1_S back from each window's first row, plus the one sample its
        # first change needs, so a window starts that much into its span.
        lead = STAGE1_S + 1.0 / fs
        held = [(t0 + lead, t1) for t0, t1 in held if t1 > t0 + lead]
        candidates = _windows(held, loop.window_s, t_meas)
        stage = _stage_one(stick_clean, sp_clean, meas_clean, candidates, loop, fs)
    separated = stage is not None and stage.moving > 0 and stage.strength >= MIN_INSTRUMENT

    entries: list[tuple[Span, _StickWindow | None]] = [(w, None) for w in acro]
    if separated:
        entries += [(w.window, w) for w in stage.windows]
    entries.sort(key=lambda e: e[0][0])  # blocks of consecutive windows for the bootstrap
    pool = _Pool(n_resp, len(entries))
    pool.missing = missing
    kept_stick = 0
    for w, sw in entries:
        if sw is None:
            got = _setpoint_window(sp_clean, meas_clean, w, loop, fs, n_resp)
            if got is not None:
                x, y, spread = got
                pool.add(x, y, x, w, spread)
            continue
        # Judged on the excitation the stick put in, not on the raw setpoint. x-hat instruments
        # the setpoint, which the gates judge too (_Pool); both demeaned as stage one's
        # target is.
        spread = float(np.std(sw.xhat))
        if spread < loop.min_input or len(sw.xhat) <= n_resp:
            continue
        pool.add(sw.xhat, sw.measured - sw.measured.mean(), sw.setpoint - sw.setpoint.mean(),
                 w, spread)
        kept_stick += 1
    pool.stick = kept_stick > 0
    if len(pool.windows) >= MIN_WINDOWS:
        curve = pool.curve(loop, sp_clean, meas_clean, fs)
        if isinstance(curve, str):
            return curve
        return replace(
            curve, path="stick" if kept_stick else "acro", mode=_mode(curve.windows, modes),
            instrument=stage.strength if kept_stick and stage is not None else math.nan,
        )

    other = mode_spans(spans, modes, None)
    if other:
        today = deconvolve(sp, meas, other, loop, fs, in_air)
        if isinstance(today, StepCurve) or not stick_time:
            return today
    if not _windows(covered, loop.window_s, t_meas) and missing < loop.window_s:
        return no_room(f"one {loop.window_s:g} s window", loop.window_s, spans, in_air, covered)
    if missing >= loop.window_s or not stick_time:
        return pool.curve(loop, sp_clean, meas_clean, fs)  # today's setpoint reasons
    flown = _mode_names(spans, modes, STICK_MODES)
    if stage is None:
        return (
            "the log has no stick input (manual_control_setpoint) to separate the rate "
            f"response from the attitude controller's reaction in {flown}"
        )
    if stage.windows and stage.moving == 0:
        return (
            f"the stick does not move in {flown}, so the rate response cannot be separated "
            "from the attitude controller's reaction; fly with stick inputs"
        )
    if stage.moving and stage.strength < MIN_INSTRUMENT:
        return (
            f"the stick explains {percent(max(stage.strength, 0.0))} of the {loop.name} "
            f"setpoint, under {percent(MIN_INSTRUMENT)}: the response cannot be separated "
            "from the attitude controller's reaction; fly with sharper stick inputs"
        )
    return (
        f"only {kept_stick} windows of {loop.window_s:g} s in {flown} have enough stick input "
        f"(the stick's part of the setpoint moving at least {loop.min_input:g} {loop.unit}); "
        f"{MIN_WINDOWS} are needed"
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
        why, fix = _closed_loop(loop, mode, curve.path)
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

    keys = ("delay_s", "rise_time_s", "overshoot", "zeta", "wn", "gain")
    samples = np.array([
        (float(pb[3]), *_measures(pb, t_end, fs), float(pb[2]), float(pb[1]), float(pb[0]))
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
