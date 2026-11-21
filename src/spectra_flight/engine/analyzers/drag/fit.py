"""EKF2's multirotor drag model fitted to a flight, with the wind solved jointly.

Per body axis i in {x, y}, in EKF2's exact form (drag_fusion.cpp):

    a_i = b_i - 1/2 rho k_i u_i |u| - mu sqrt(rho / 1.225) u_i

with k_i = 1/BCOEF_i, mu = MCOEF, b_i a constant accelerometer bias, u = R_bn^T (v - (w_n, w_e, 0))
the body air velocity and |u| the norm of its horizontal pair. For a given wind the model is
linear in (k_x, k_y, mu, b_x, b_y): a bounded least-squares problem (k, mu >= 0) solved exactly
from its 5x5 normal equations. The wind is found by minimising what that solve leaves (variable
projection) with Nelder-Mead over (w_n, w_e).

The wind enters the body frame through R(yaw)^T w; at one yaw its linear part is a constant, the
same as a bias. With too little yaw spread the free constants are therefore reported as one
offset per axis in place of bias + wind, and the wind is not reported ("not separated"); it is
still solved, so the speed-squared term sees the air velocity. When EKF2 fused airspeed, its
wind is used as it is and only the linear part is solved ("autopilot"): with drag fusion alone the
autopilot's wind comes from the logged coefficients and would hand them back. Otherwise the wind
is always solved first: the yaw spread counts samples by airspeed, which needs it.

The 95 % intervals come from a moving-block bootstrap over BLOCK_S blocks within each stretch, so
thousands of correlated samples are not treated as independent; each resample's outer solve
starts from the optimum. The wind is also re-solved, with k and mu held and the biases re-fitted,
on consecutive windows of at least WINDOW_S, each grown until it has its own yaw spread; a window
that differs from the global wind by more than WIND_CHANGE_MS and its own bootstrap half-width
marks it as changing.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize

from .samples import DragSamples

SEPARATION_SPREAD = 0.25  # yaw spread below which wind and bias are not separated
BLOCK_S = 10.0  # s, the bootstrap's block length
WINDOW_S = 120.0  # s, the wind steadiness check's shortest window
WIND_CHANGE_MS = 1.0  # m/s, a window wind this far from the global one (beyond its interval)

SPREAD_AIRSPEED_MS = 2.0  # yaw spread counts samples above this airspeed
RHO_REF = 1.225  # kg/m^3, EKF2's reference density for the momentum drag
START_SPEED_MS = 5.0  # the outer solve also starts from the four compass points at this speed
START_STEP_MS = 1.0  # initial simplex edge from a cold start
RESAMPLE_STEP_MS = 0.2  # initial simplex edge from the optimum (bootstrap, windows)
_XATOL = 1e-4  # m/s
_FATOL = 1e-12  # (m/s^2)^2, on the mean squared residual
_MAXITER = 400

_KEYS = ("k_x", "k_y", "mcoef", "bias_x", "bias_y", "wind_n", "wind_e")
# the bounded variables (k_x, k_y, mu) each either free or held at 0: the 8 faces of the box
_FREE = np.array([[bool(m >> i & 1) for i in range(3)] + [True, True] for m in range(8)])


@dataclass(frozen=True, eq=False)
class DragFit:
    """The fitted coefficients, wind and their 95 % intervals. Body FRD, NED."""

    k: np.ndarray  # (2,) 1/BCOEF_x, 1/BCOEF_y, m^2/kg
    mcoef: float  # MCOEF, 1/s
    bias: np.ndarray | None  # (2,) m/s^2, body x, y accelerometer bias; None when not separated
    offset: np.ndarray | None  # (2,) m/s^2, the bias not separated from the wind; only then
    wind_ne: np.ndarray | None  # (2,) m/s north, east: solved, or the autopilot's mean
    wind_mode: str  # "solved" | "autopilot" | "not_separated"
    # 95 %: k_x k_y mcoef wind_n wind_e bias_x bias_y; (nan, nan) for what was not solved, and
    # offset_x offset_y when not separated
    interval: dict[str, tuple[float, float]]
    resolved: dict[str, bool]  # k_x, k_y: interval's lower end above 0
    predicted: np.ndarray  # (n, 2) m/s^2, the model's body x, y specific force
    residual_rms: float  # m/s^2, per axis
    r2: float  # of f_xy about its mean
    yaw_spread: float  # 1 - |mean(exp(i yaw))| over samples with airspeed > 2 m/s, the airspeed
    # taken with the solved wind (the autopilot's in autopilot mode)
    airspeed_p95: np.ndarray  # (2,) m/s, 95th percentile of |u_x|, |u_y| with the fit's wind
    # (n, 2) m/s, body x, y air velocity u of each sample with the wind the fit used: the solved
    # one, the autopilot's per sample, or, when not separated, the one solved but not reported
    air_xy: np.ndarray
    wind_windows: list[tuple[float, float, float, float]]  # (t0, t1, w_n, w_e), when solved
    wind_changing: bool


# --- the linear part ------------------------------------------------------------------------


def _normal_equations(
    q: np.ndarray, lin: np.ndarray, f: np.ndarray, wt: np.ndarray
) -> tuple[np.ndarray, np.ndarray, float]:
    """The weighted normal equations G x = h of the stacked x and y rows, columns
    [q_x, 0, lin_x, 1, 0] and [0, q_y, lin_y, 0, 1] against f, and sum(wt f^2); q, lin and f
    are (n, 2)."""
    z = np.vstack([q.T, lin.T, np.ones(len(wt)), f.T])
    return _from_gram((z * wt) @ z.T)


def _from_gram(m: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """The normal equations from the weighted Gram matrix of the rows
    q_x q_y lin_x lin_y 1 f_x f_y."""
    g = np.array([
        [m[0, 0], 0.0, m[0, 2], m[0, 4], 0.0],
        [0.0, m[1, 1], m[1, 3], 0.0, m[1, 4]],
        [m[0, 2], m[1, 3], m[2, 2] + m[3, 3], m[2, 4], m[3, 4]],
        [m[0, 4], 0.0, m[2, 4], m[4, 4], 0.0],
        [0.0, m[1, 4], m[3, 4], 0.0, m[4, 4]],
    ])
    h = np.array([m[0, 5], m[1, 6], m[2, 5] + m[3, 6], m[4, 5], m[4, 6]])
    return g, h, float(m[5, 5] + m[6, 6])


def _bounded_solve(g: np.ndarray, h: np.ndarray, ff: float) -> tuple[np.ndarray, float]:
    """argmin |A x - b|^2 with x[0:3] >= 0, from its normal equations, and that minimum.

    The problem is convex, so its minimum is the unconstrained minimum on one face of the box;
    every face's is solved in one batched call and the best feasible one kept."""
    free = _FREE
    gg = g * (free[:, :, None] & free[:, None, :]) + np.eye(5) * ~free[:, None, :]
    gg = gg + np.eye(5) * (1e-12 * max(np.trace(g), 1e-300))  # a hover gives an empty column
    x = np.linalg.solve(gg, (h * free)[:, :, None])[:, :, 0]
    cost = ff - 2.0 * x @ h + np.einsum("bi,ij,bj->b", x, g, x)
    cost[(x[:, :3] < 0.0).any(axis=1)] = np.inf
    best = int(np.argmin(cost))
    return x[best], float(cost[best])


class _Problem:
    """The samples' fixed parts, stored by row (2, n) for speed: the ground velocity in body
    x, y, the body x, y of a unit north and a unit east wind, density terms and the measured
    specific force. `z` is the work array of the rows q_x q_y lin_x lin_y 1 f_x f_y."""

    def __init__(self, s: DragSamples, sel: np.ndarray | slice = slice(None)):
        r = s.r_bn[sel]
        self.u_ground = np.ascontiguousarray(np.einsum("nji,nj->in", r, s.v_ned[sel])[:2])
        self.per_north = np.ascontiguousarray(r[:, 0, :2].T)  # R^T (1, 0, 0), body x, y
        self.per_east = np.ascontiguousarray(r[:, 1, :2].T)
        rho = s.rho[sel]
        self.half_rho = 0.5 * rho
        self.root_rho = np.sqrt(rho / RHO_REF)
        self.f = np.ascontiguousarray(s.f_xy[sel].T)
        self.n = len(rho)
        self.z = np.empty((7, self.n))
        self.z[4] = 1.0
        self.z[5:] = self.f

    def air(self, wind: np.ndarray) -> np.ndarray:
        """Body air velocity (2, n) for a wind (2,) or (n, 2)."""
        if wind.ndim == 1:
            return self.u_ground - wind[0] * self.per_north - wind[1] * self.per_east
        return self.u_ground - wind[:, 0] * self.per_north - wind[:, 1] * self.per_east

    def _fill(self, wind: np.ndarray) -> None:
        """Rows 0-3 of z: the k column (-1/2 rho u_i |u|) and the mu column
        (-sqrt(rho/1.225) u_i) for this wind."""
        u = self.air(wind)
        speed = np.sqrt(u[0] * u[0] + u[1] * u[1])
        np.multiply(u, -self.half_rho * speed, out=self.z[0:2])
        np.multiply(u, -self.root_rho, out=self.z[2:4])

    def solve(self, wind: np.ndarray, wt: np.ndarray | None = None) -> tuple[np.ndarray, float]:
        """(k_x, k_y, mu, b_x, b_y) for this wind and the weighted mean squared residual;
        wt None weighs every sample 1."""
        self._fill(wind)
        gram = self.z @ (self.z if wt is None else self.z * wt).T
        x, cost = _bounded_solve(*_from_gram(gram))
        return x, cost / (2.0 * gram[4, 4])

    def _model(self, x: np.ndarray, wind: np.ndarray) -> np.ndarray:
        self._fill(wind)
        z = self.z
        return np.stack([x[0] * z[0] + x[2] * z[2] + x[3], x[1] * z[1] + x[2] * z[3] + x[4]])

    def predict(self, x: np.ndarray, wind: np.ndarray) -> np.ndarray:
        """The model's body x, y specific force (n, 2)."""
        return self._model(x, wind).T

    def held_cost(self, x: np.ndarray, wind: np.ndarray, wt: np.ndarray | None = None
                  ) -> float:
        """Weighted mean squared residual with the coefficients x[0:3] held and the biases
        fitted (the weighted mean of what the drag leaves)."""
        res = self.f - self._model(np.concatenate([x[:3], [0.0, 0.0]]), wind)
        if wt is None:
            return float(res.var(axis=1).sum() / 2.0)
        total = wt.sum()
        res = res - (res @ wt / total)[:, None]
        return float(wt @ (res[0] * res[0] + res[1] * res[1]) / (2.0 * total))


def _nelder_mead(cost: Callable[[np.ndarray], float], start: np.ndarray, step: float
                 ) -> tuple[np.ndarray, float]:
    start = np.asarray(start, dtype=np.float64)
    simplex = np.array([start, start + [step, 0.0], start + [0.0, step]])
    res = minimize(cost, start, method="Nelder-Mead", options={
        "initial_simplex": simplex, "xatol": _XATOL, "fatol": _FATOL, "maxiter": _MAXITER})
    return np.asarray(res.x), float(res.fun)


# --- resampling -----------------------------------------------------------------------------


def _groups(s: DragSamples, idx: np.ndarray) -> list[np.ndarray]:
    """Positions within idx of the samples of each stretch (and of any outside them)."""
    t = s.t[idx]
    starts = np.array([t0 for t0, _ in s.stretches]) if s.stretches else np.array([t[0]])
    label = np.searchsorted(starts, t, side="right") - 1
    return [np.nonzero(label == k)[0] for k in np.unique(label)]


def _block_length(t: np.ndarray) -> int:
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 1.0
    return max(1, round(BLOCK_S / dt))


def _resample_weights(groups: list[np.ndarray], n: int, block: int, count: int,
                      rng: np.random.Generator) -> np.ndarray:
    """(count, n) sample counts of moving-block resamples: each group is rebuilt from blocks
    drawn at random within it, cut to its own length."""
    w = np.zeros((count, n))
    for g in groups:
        m = len(g)
        b = min(block, m)
        starts = rng.integers(0, m - b + 1, size=(count, math.ceil(m / b)))
        pos = (starts[:, :, None] + np.arange(b)).reshape(count, starts.shape[1] * b)[:, :m]
        np.add.at(w, (np.repeat(np.arange(count), m), g[pos].ravel()), 1.0)
    return w


def block_weights(s: DragSamples, idx: np.ndarray, count: int, rng: np.random.Generator
                  ) -> np.ndarray:
    """(count, len(idx)) sample counts of moving-block resamples of the samples `idx` (sorted
    indices into s), blocks of BLOCK_S drawn within each stretch: the fit's own resampling, for
    other statistics of the same samples."""
    return _resample_weights(_groups(s, idx), len(idx), _block_length(s.t[idx]), count, rng)


def _percentiles(values: np.ndarray) -> list[tuple[float, float]]:
    """2.5 / 97.5 % per column of (count, k), or (nan, nan) without resamples."""
    if len(values) == 0:
        return [(math.nan, math.nan)] * values.shape[1]
    lo, hi = np.percentile(values, [2.5, 97.5], axis=0)
    return [(float(a), float(b)) for a, b in zip(lo, hi, strict=True)]


# --- the fit --------------------------------------------------------------------------------


def _yaw_spread(yaw: np.ndarray, u: np.ndarray) -> float:
    """1 - |mean(exp(i yaw))| over the samples whose body air velocity u (2, n) is above
    SPREAD_AIRSPEED_MS; 0 without any."""
    fast = np.hypot(u[0], u[1]) > SPREAD_AIRSPEED_MS
    if not fast.any():
        return 0.0
    return float(1.0 - abs(np.exp(1j * yaw[fast]).mean()))


def _window_spans(s: DragSamples, u: np.ndarray) -> list[tuple[float, float, np.ndarray]]:
    """Consecutive windows (t0, t1, sample indices), each at least WINDOW_S long and grown by
    BLOCK_S steps until its own yaw spread (airspeed u (2, n)) reaches SEPARATION_SPREAD. A
    tail that never reaches it is left out."""
    spans = []
    start, t_last = float(s.t[0]), float(s.t[-1])
    while start <= t_last:
        end = start + WINDOW_S
        while True:
            idx = np.nonzero((s.t >= start) & (s.t < end))[0]
            if len(idx) >= 2 and _yaw_spread(s.yaw[idx], u[:, idx]) >= SEPARATION_SPREAD:
                spans.append((start, min(end, t_last), idx))
                break
            if end > t_last:
                return spans
            end += BLOCK_S
        start = end
    return spans


def _wind_windows(s: DragSamples, x: np.ndarray, wind: np.ndarray, u: np.ndarray,
                  bootstrap: int, rng: np.random.Generator
                  ) -> tuple[list[tuple[float, float, float, float]], bool]:
    """The wind re-solved on each of _window_spans, the coefficients x[0:3] held and the
    biases re-fitted (a window's yaw spread is what separates them from its wind), and whether
    any window differs from `wind` by more than WIND_CHANGE_MS and its own bootstrap
    half-width."""
    windows, changing = [], False
    for t0, t1, idx in _window_spans(s, u):
        p = _Problem(s, idx)
        w_win, _ = _nelder_mead(lambda w, p=p: p.held_cost(x, w), wind, RESAMPLE_STEP_MS)
        weights = _resample_weights(_groups(s, idx), p.n, _block_length(s.t[idx]), bootstrap,
                                    rng)
        draws = np.array([
            _nelder_mead(lambda w, p=p, wt=wt: p.held_cost(x, w, wt), w_win, RESAMPLE_STEP_MS)[0]
            for wt in weights]).reshape(-1, 2)
        (lo_n, hi_n), (lo_e, hi_e) = _percentiles(draws)
        half = math.hypot((hi_n - lo_n) / 2.0, (hi_e - lo_e) / 2.0)
        off = float(np.hypot(*(w_win - wind)))
        beyond_interval = not off <= half  # also when there were no resamples (nan)
        changing |= bool(off > WIND_CHANGE_MS and beyond_interval)
        windows.append((t0, t1, float(w_win[0]), float(w_win[1])))
    return windows, changing


def _outer_solve(p: _Problem) -> np.ndarray:
    """The wind minimising the inner solve's residual: Nelder-Mead from calm and from the four
    compass points at START_SPEED_MS, the best kept."""
    return min(
        (_nelder_mead(lambda w: p.solve(w)[1], np.array(start), START_STEP_MS)
         for start in ((0.0, 0.0), (START_SPEED_MS, 0.0), (0.0, START_SPEED_MS),
                       (-START_SPEED_MS, 0.0), (0.0, -START_SPEED_MS))),
        key=lambda found: found[1])[0]


def fit_drag(s: DragSamples, *, bootstrap: int = 100, seed: int = 0) -> DragFit:
    """The drag coefficients, biases and wind of a flight, with bootstrap intervals."""
    rng = np.random.default_rng(seed)
    p = _Problem(s)
    weights = _resample_weights(_groups(s, np.arange(p.n)), p.n, _block_length(s.t), bootstrap,
                                rng)

    if s.wind_fusion == "airspeed" and s.autopilot_wind is not None:
        mode, wind = "autopilot", np.asarray(s.autopilot_wind, dtype=np.float64)
        spread = _yaw_spread(s.yaw, p.air(wind))
    else:
        # the yaw spread counts airspeed, so it is taken with the solved wind. With too little,
        # the wind's linear part is not separated from the biases: the constants are reported
        # as offsets and the wind not at all, but the wind stays in the fit, so the speed-squared
        # term still sees the air velocity (a body-frame constant would not: tilt turns R^T w)
        wind = _outer_solve(p)
        spread = _yaw_spread(s.yaw, p.air(wind))
        mode = "solved" if spread >= SEPARATION_SPREAD else "not_separated"
    x, _ = p.solve(wind)

    draws = np.empty((bootstrap, 7))
    for r, wt in enumerate(weights):
        w_r = wind
        if mode != "autopilot":
            w_r, _ = _nelder_mead(lambda w, wt=wt: p.solve(w, wt)[1], wind, RESAMPLE_STEP_MS)
        draws[r, :5] = p.solve(w_r, wt)[0]
        draws[r, 5:] = w_r if w_r.ndim == 1 else wt @ w_r / wt.sum()
    interval = dict(zip(_KEYS, _percentiles(draws), strict=True))
    if mode == "not_separated":
        interval["offset_x"], interval["offset_y"] = interval["bias_x"], interval["bias_y"]
        for key in ("bias_x", "bias_y", "wind_n", "wind_e"):
            interval[key] = (math.nan, math.nan)

    u = p.air(wind)
    predicted = p.predict(x, wind)
    res = s.f_xy - predicted
    ss_res = float((res * res).sum())
    ss_tot = float(((s.f_xy - s.f_xy.mean(axis=0)) ** 2).sum())
    windows, changing = ([], False)
    if mode == "solved":
        windows, changing = _wind_windows(s, x, wind, u, bootstrap, rng)
    wind_ne = None
    if mode != "not_separated":
        wind_ne = wind.copy() if wind.ndim == 1 else wind.mean(axis=0)
    return DragFit(
        k=x[:2].copy(),
        mcoef=float(x[2]),
        bias=None if mode == "not_separated" else x[3:5].copy(),
        offset=x[3:5].copy() if mode == "not_separated" else None,
        wind_ne=wind_ne,
        wind_mode=mode,
        interval=interval,
        resolved={key: bool(interval[key][0] > 0.0) for key in ("k_x", "k_y")},
        predicted=predicted,
        residual_rms=math.sqrt(ss_res / (2 * p.n)),
        r2=1.0 - ss_res / ss_tot if ss_tot > 0.0 else 0.0,
        yaw_spread=spread,
        airspeed_p95=np.percentile(np.abs(u), 95.0, axis=1),
        air_xy=u.T.copy(),
        wind_windows=windows,
        wind_changing=changing,
    )
