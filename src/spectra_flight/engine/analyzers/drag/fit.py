"""EKF2's multirotor drag model fitted to a flight, with the wind solved jointly.

In EKF2's exact form (PX4 v1.15.4, src/modules/ekf2/EKF/drag_fusion.cpp, Ekf::fuseDrag), per
body axis i in {x, y}:

    a_i = b_i - 1/2 rho k_eff u_i |u| - mu sqrt(rho / 1.225) u_i
    k_eff = |(k_x u_x, k_y u_y)| / |(u_x, u_y)|

with k_i = 1/BCOEF_i, mu = MCOEF, b_i a constant accelerometer bias,
u = R_bn^T (v - (w_n, w_e, 0)) the body air velocity and |u| its full 3D norm
(rel_wind_body.norm(), the vertical included). EKF2 blends the two coefficients this way
("elliptic") whenever both BCOEF are above 1, which they always are once proposed (an
unresolved one is proposed at its upper limit), so the fit uses the blended form throughout.

With (k_x, k_y) = kappa (cos phi, sin phi), phi in [0, pi/2], the model is linear in
(kappa, mu, b_x, b_y) for a given wind and phi: a bounded least-squares problem
(kappa, mu >= 0) solved exactly from its 4x4 normal equations. The wind and phi are found by
minimising what that solve leaves (variable projection) with Nelder-Mead over (w_n, w_e, phi):
coarsely from five cold starts, then the best refined. The search clips phi into [0, pi/2],
so the cost is flat beyond either end: an axis without drag lands at k exactly 0, as kappa does
in the bounded solve, and its interval then starts at 0 (not resolved).

The wind enters the body frame through R(yaw)^T w; at one yaw its linear part is a constant, the
same as a bias. With too little yaw spread the free constants are therefore reported as one
offset per axis in place of bias + wind, and the wind is not reported ("not separated"); it is
still solved, so the speed-squared term sees the air velocity. When EKF2 fused airspeed, its
wind is used as it is and only phi and the linear part are solved ("autopilot"): with drag
fusion alone the autopilot's wind comes from the logged coefficients and would hand them back.
Otherwise the wind is always solved first: the yaw spread counts samples by airspeed, which
needs it.

The 95 % intervals come from a moving-block bootstrap over BLOCK_S blocks within each stretch, so
thousands of correlated samples are not treated as independent; each resample's outer solve
starts from the optimum. k_x and k_y are taken per resample from its kappa and phi, so their
intervals, and which counts as resolved, read per axis. The wind is also re-solved, with kappa,
phi and mu held and the biases re-fitted, on consecutive windows of at least WINDOW_S, each grown
until it has its own yaw spread; a window that differs from the global wind by more than
WIND_CHANGE_MS and its own bootstrap half-width marks it as changing.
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
PHI_START = math.pi / 4.0  # rad, phi of a cold start: k_x = k_y
PHI_STEP = 0.3  # rad, initial simplex edge in phi from a cold start
PHI_RESAMPLE_STEP = 0.1  # rad, from the optimum
_XATOL = 1e-4  # m/s and rad
_FATOL = 1e-12  # (m/s^2)^2, on the mean squared residual
_COARSE_XATOL = 0.05  # the cold starts stop here; the best is then refined
_COARSE_FATOL = 1e-5
_MAXITER = 600

_KEYS = ("k_x", "k_y", "mcoef", "bias_x", "bias_y", "wind_n", "wind_e")
# the bounded variables (kappa, mu) each either free or held at 0: the 4 faces of the box
_FREE = np.array([[bool(m >> i & 1) for i in range(2)] + [True, True] for m in range(4)])


@dataclass(frozen=True, eq=False)
class DragFit:
    """The fitted coefficients, wind and their 95 % intervals. Body FRD, NED."""

    k: np.ndarray  # (2,) 1/BCOEF_x, 1/BCOEF_y, m^2/kg: kappa (cos phi, sin phi)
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
    [q_x, lin_x, 1, 0] and [q_y, lin_y, 0, 1] against f, and sum(wt f^2); q, lin and f are
    (n, 2). The unknowns are (kappa, mu, b_x, b_y)."""
    z = np.vstack([q.T, lin.T, np.ones(len(wt)), f.T])
    return _from_gram((z * wt) @ z.T)


def _from_gram(m: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """The normal equations from the weighted Gram matrix of the rows
    q_x q_y lin_x lin_y 1 f_x f_y."""
    g = np.array([
        [m[0, 0] + m[1, 1], m[0, 2] + m[1, 3], m[0, 4], m[1, 4]],
        [m[0, 2] + m[1, 3], m[2, 2] + m[3, 3], m[2, 4], m[3, 4]],
        [m[0, 4], m[2, 4], m[4, 4], 0.0],
        [m[1, 4], m[3, 4], 0.0, m[4, 4]],
    ])
    h = np.array([m[0, 5] + m[1, 6], m[2, 5] + m[3, 6], m[4, 5], m[4, 6]])
    return g, h, float(m[5, 5] + m[6, 6])


def _bounded_solve(g: np.ndarray, h: np.ndarray, ff: float) -> tuple[np.ndarray, float]:
    """argmin |A x - b|^2 with x[0:2] >= 0, from its normal equations, and that minimum.

    The problem is convex, so its minimum is the unconstrained minimum on one face of the box;
    every face's is solved in one batched call and the best feasible one kept."""
    free = _FREE
    size = len(h)
    gg = g * (free[:, :, None] & free[:, None, :]) + np.eye(size) * ~free[:, None, :]
    gg = gg + np.eye(size) * (1e-12 * max(np.trace(g), 1e-300))  # a hover gives an empty column
    x = np.linalg.solve(gg, (h * free)[:, :, None])[:, :, 0]
    cost = ff - 2.0 * x @ h + np.einsum("bi,ij,bj->b", x, g, x)
    cost[(x[:, :2] < 0.0).any(axis=1)] = np.inf
    best = int(np.argmin(cost))
    return x[best], float(cost[best])


def _clipped(phi: float) -> float:
    """phi clipped into [0, pi/2]."""
    return min(max(float(phi), 0.0), math.pi / 2.0)


def _per_axis(kappa: float, phi: float) -> np.ndarray:
    """(k_x, k_y) = kappa (cos phi, sin phi), phi clipped into [0, pi/2]; exactly 0 at an end."""
    phi = _clipped(phi)
    if phi == 0.0 or phi == math.pi / 2.0:
        return kappa * np.array([float(phi == 0.0), float(phi != 0.0)])
    return kappa * np.array([math.cos(phi), math.sin(phi)])


class _Problem:
    """The samples' fixed parts, stored by row (3, n) for speed: the ground velocity in body
    axes, the body axes of a unit north and a unit east wind, density terms and the measured
    specific force. `z` is the work array of the rows q_x q_y lin_x lin_y 1 f_x f_y."""

    def __init__(self, s: DragSamples, sel: np.ndarray | slice = slice(None)):
        r = s.r_bn[sel]
        self.u_ground = np.ascontiguousarray(np.einsum("nji,nj->in", r, s.v_ned[sel]))
        # (3, n, 2): R^T (1, 0, 0) and R^T (0, 1, 0), the body axes of a unit north and east wind
        self.per_wind = np.ascontiguousarray(np.transpose(r[:, :2, :], (2, 0, 1)))
        rho = s.rho[sel]
        self.neg_half_rho = -0.5 * rho
        self.neg_root_rho = -np.sqrt(rho / RHO_REF)
        self.f = np.ascontiguousarray(s.f_xy[sel].T)
        self.n = len(rho)
        self.z = np.empty((7, self.n))
        self.z[4] = 1.0
        self.z[5:] = self.f
        # the Gram block of the rows that do not depend on the wind (1 f_x f_y), for the last
        # weights it was taken with (None: all ones)
        self._fixed_wt: np.ndarray | None = None
        self._fixed = self.z[4:] @ self.z[4:].T

    def air(self, wind: np.ndarray) -> np.ndarray:
        """Body air velocity (3, n) for a horizontal wind (2,) or (n, 2)."""
        if wind.ndim == 1:
            return self.u_ground - self.per_wind @ wind
        return self.u_ground - np.einsum("ink,nk->in", self.per_wind, wind)

    def _fill(self, wind: np.ndarray, phi: float) -> None:
        """Rows 0-3 of z: the kappa column (-1/2 rho u_i |u| times the blend at phi) and the mu
        column (-sqrt(rho/1.225) u_i) for this wind."""
        u = self.air(wind)
        xx, yy = u[0] * u[0], u[1] * u[1]
        horizontal = xx + yy
        cc = math.cos(_clipped(phi)) ** 2
        # |u| times the blend |(cos phi u_x, sin phi u_y)| / |(u_x, u_y)| under one root;
        # the floor makes it 0 where there is no horizontal air
        xx *= cc
        yy *= 1.0 - cc
        xx += yy  # cos^2 u_x^2 + sin^2 u_y^2
        np.multiply(u[2], u[2], out=yy)
        yy += horizontal  # |u|^2
        xx *= yy
        xx /= np.maximum(horizontal, 1e-30, out=horizontal)
        np.sqrt(xx, out=xx)
        xx *= self.neg_half_rho
        np.multiply(u[:2], xx, out=self.z[0:2])
        np.multiply(u[:2], self.neg_root_rho, out=self.z[2:4])

    def solve(self, wind: np.ndarray, phi: float, wt: np.ndarray | None = None
              ) -> tuple[np.ndarray, float]:
        """(kappa, mu, b_x, b_y) for this wind and phi and the weighted mean squared residual;
        wt None weighs every sample 1."""
        self._fill(wind, phi)
        z = self.z
        gram = np.empty((7, 7))
        gram[:4] = (z[:4] if wt is None else z[:4] * wt) @ z.T
        gram[4:, :4] = gram[:4, 4:].T
        if wt is not self._fixed_wt:  # the bootstrap holds one resample's weights many times
            self._fixed_wt = wt
            self._fixed = (z[4:] if wt is None else z[4:] * wt) @ z[4:].T
        gram[4:, 4:] = self._fixed
        x, cost = _bounded_solve(*_from_gram(gram))
        return x, cost / (2.0 * gram[4, 4])

    def _model(self, x: np.ndarray, wind: np.ndarray, phi: float) -> np.ndarray:
        self._fill(wind, phi)
        z = self.z
        return np.stack([x[0] * z[0] + x[1] * z[2] + x[2], x[0] * z[1] + x[1] * z[3] + x[3]])

    def predict(self, x: np.ndarray, wind: np.ndarray, phi: float) -> np.ndarray:
        """The model's body x, y specific force (n, 2)."""
        return self._model(x, wind, phi).T

    def held_cost(self, x: np.ndarray, wind: np.ndarray, phi: float,
                  wt: np.ndarray | None = None) -> float:
        """Weighted mean squared residual with kappa, mu (x[0:2]) and phi held and the biases
        fitted (the weighted mean of what the drag leaves)."""
        res = self.f - self._model(np.array([x[0], x[1], 0.0, 0.0]), wind, phi)
        if wt is None:
            return float(res.var(axis=1).sum() / 2.0)
        total = wt.sum()
        res = res - (res @ wt / total)[:, None]
        return float(wt @ (res[0] * res[0] + res[1] * res[1]) / (2.0 * total))


def _nelder_mead(cost: Callable[[np.ndarray], float], start: np.ndarray,
                 steps: tuple[float, ...], xatol: float = _XATOL, fatol: float = _FATOL
                 ) -> tuple[np.ndarray, float]:
    """Nelder-Mead from `start`, its initial simplex `steps` long along each axis."""
    start = np.asarray(start, dtype=np.float64)
    simplex = np.vstack([start, start + np.diag(np.asarray(steps, dtype=np.float64))])
    res = minimize(cost, start, method="Nelder-Mead", options={
        "initial_simplex": simplex, "xatol": xatol, "fatol": fatol, "maxiter": _MAXITER})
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
    """1 - |mean(exp(i yaw))| over the samples whose horizontal body air velocity (rows 0 and 1
    of u) is above SPREAD_AIRSPEED_MS; 0 without any."""
    fast = np.hypot(u[0], u[1]) > SPREAD_AIRSPEED_MS
    if not fast.any():
        return 0.0
    return float(1.0 - abs(np.exp(1j * yaw[fast]).mean()))


def _window_spans(s: DragSamples, u: np.ndarray) -> list[tuple[float, float, np.ndarray]]:
    """Consecutive windows (t0, t1, sample indices), each at least WINDOW_S long and grown by
    BLOCK_S steps until its own yaw spread (body air velocity u, rows x, y first) reaches
    SEPARATION_SPREAD. A tail that never reaches it is left out."""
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


def _wind_windows(s: DragSamples, x: np.ndarray, phi: float, wind: np.ndarray, u: np.ndarray,
                  bootstrap: int, rng: np.random.Generator
                  ) -> tuple[list[tuple[float, float, float, float]], bool]:
    """The wind re-solved on each of _window_spans, kappa and mu (x[0:2]) and phi held and the
    biases re-fitted (a window's yaw spread is what separates them from its wind), and whether
    any window differs from `wind` by more than WIND_CHANGE_MS and its own bootstrap
    half-width."""
    windows, changing = [], False
    steps = (RESAMPLE_STEP_MS, RESAMPLE_STEP_MS)
    for t0, t1, idx in _window_spans(s, u):
        p = _Problem(s, idx)
        w_win, _ = _nelder_mead(lambda w, p=p: p.held_cost(x, w, phi), wind, steps)
        weights = _resample_weights(_groups(s, idx), p.n, _block_length(s.t[idx]), bootstrap,
                                    rng)
        draws = np.array([
            _nelder_mead(lambda w, p=p, wt=wt: p.held_cost(x, w, phi, wt), w_win, steps)[0]
            for wt in weights]).reshape(-1, 2)
        (lo_n, hi_n), (lo_e, hi_e) = _percentiles(draws)
        half = math.hypot((hi_n - lo_n) / 2.0, (hi_e - lo_e) / 2.0)
        off = float(np.hypot(*(w_win - wind)))
        beyond_interval = not off <= half  # also when there were no resamples (nan)
        changing |= bool(off > WIND_CHANGE_MS and beyond_interval)
        windows.append((t0, t1, float(w_win[0]), float(w_win[1])))
    return windows, changing


def _wind_search(cost: Callable[[np.ndarray], float], extra: tuple[float, ...] = (),
                 cold_steps: tuple[float, ...] = (), fine_steps: tuple[float, ...] = ()
                 ) -> np.ndarray:
    """(w_n, w_e, *extra) minimising `cost`: Nelder-Mead from calm and from the four compass
    points at START_SPEED_MS, any further variables starting at `extra`, to the coarse
    tolerances; the best is then refined to the fine ones."""
    best = min(
        (_nelder_mead(cost, np.array([*start, *extra]),
                      (START_STEP_MS, START_STEP_MS, *cold_steps), _COARSE_XATOL, _COARSE_FATOL)
         for start in ((0.0, 0.0), (START_SPEED_MS, 0.0), (0.0, START_SPEED_MS),
                       (-START_SPEED_MS, 0.0), (0.0, -START_SPEED_MS))),
        key=lambda found: found[1])[0]
    return _nelder_mead(cost, best, (RESAMPLE_STEP_MS, RESAMPLE_STEP_MS, *fine_steps))[0]


def _outer_solve(p: _Problem) -> np.ndarray:
    """(w_n, w_e, phi) minimising the inner solve's residual, phi starting at PHI_START."""
    return _wind_search(lambda z: p.solve(z[:2], z[2])[1], (PHI_START,), (PHI_STEP,),
                        (PHI_RESAMPLE_STEP,))


def fit_drag(s: DragSamples, *, bootstrap: int = 100, seed: int = 0) -> DragFit:
    """The drag coefficients, biases and wind of a flight, with bootstrap intervals."""
    rng = np.random.default_rng(seed)
    p = _Problem(s)
    weights = _resample_weights(_groups(s, np.arange(p.n)), p.n, _block_length(s.t), bootstrap,
                                rng)

    if s.wind_fusion == "airspeed" and s.autopilot_wind is not None:
        mode, wind = "autopilot", np.asarray(s.autopilot_wind, dtype=np.float64)
        phi = _clipped(_nelder_mead(lambda z: p.solve(wind, z[0])[1], np.array([PHI_START]),
                                    (PHI_STEP,))[0][0])
        spread = _yaw_spread(s.yaw, p.air(wind))
    else:
        # the yaw spread counts airspeed, so it is taken with the solved wind. With too little,
        # the wind's linear part is not separated from the biases: the constants are reported
        # as offsets and the wind not at all, but the wind stays in the fit, so the speed-squared
        # term still sees the air velocity (a body-frame constant would not: tilt turns R^T w)
        found = _outer_solve(p)
        wind, phi = found[:2], _clipped(found[2])
        spread = _yaw_spread(s.yaw, p.air(wind))
        mode = "solved" if spread >= SEPARATION_SPREAD else "not_separated"
    x, _ = p.solve(wind, phi)

    draws = np.empty((bootstrap, 7))
    for r, wt in enumerate(weights):
        if mode == "autopilot":
            w_r = wind
            phi_r = _clipped(_nelder_mead(lambda z, wt=wt: p.solve(wind, z[0], wt)[1],
                                          np.array([phi]), (PHI_RESAMPLE_STEP,))[0][0])
        else:
            found = _nelder_mead(lambda z, wt=wt: p.solve(z[:2], z[2], wt)[1],
                                 np.array([*wind, phi]),
                                 (RESAMPLE_STEP_MS, RESAMPLE_STEP_MS, PHI_RESAMPLE_STEP))[0]
            w_r, phi_r = found[:2], _clipped(found[2])
        x_r = p.solve(w_r, phi_r, wt)[0]
        draws[r, :2] = _per_axis(x_r[0], phi_r)
        draws[r, 2:5] = x_r[1:]
        draws[r, 5:] = w_r if w_r.ndim == 1 else wt @ w_r / wt.sum()
    interval = dict(zip(_KEYS, _percentiles(draws), strict=True))
    if mode == "not_separated":
        interval["offset_x"], interval["offset_y"] = interval["bias_x"], interval["bias_y"]
        for key in ("bias_x", "bias_y", "wind_n", "wind_e"):
            interval[key] = (math.nan, math.nan)

    u = p.air(wind)
    predicted = p.predict(x, wind, phi)
    res = s.f_xy - predicted
    ss_res = float((res * res).sum())
    ss_tot = float(((s.f_xy - s.f_xy.mean(axis=0)) ** 2).sum())
    windows, changing = ([], False)
    if mode == "solved":
        windows, changing = _wind_windows(s, x, phi, wind, u, bootstrap, rng)
    wind_ne = None
    if mode != "not_separated":
        wind_ne = wind.copy() if wind.ndim == 1 else wind.mean(axis=0)
    return DragFit(
        k=_per_axis(x[0], phi),
        mcoef=float(x[1]),
        bias=None if mode == "not_separated" else x[2:4].copy(),
        offset=x[2:4].copy() if mode == "not_separated" else None,
        wind_ne=wind_ne,
        wind_mode=mode,
        interval=interval,
        resolved={key: bool(interval[key][0] > 0.0) for key in ("k_x", "k_y")},
        predicted=predicted,
        residual_rms=math.sqrt(ss_res / (2 * p.n)),
        r2=1.0 - ss_res / ss_tot if ss_tot > 0.0 else 0.0,
        yaw_spread=spread,
        airspeed_p95=np.percentile(np.abs(u[:2]), 95.0, axis=1),
        air_xy=u[:2].T.copy(),
        wind_windows=windows,
        wind_changing=changing,
    )


# --- the coefficients held ----------------------------------------------------------------


@dataclass(frozen=True, eq=False)
class HeldDrag:
    """The drag model with given coefficients against a flight: only the wind and the bias
    solved. Body FRD, NED."""

    wind_ne: np.ndarray  # (2,) m/s, solved with the coefficients held (the autopilot's mean
    # when EKF2 fused airspeed, as fit_drag takes it)
    bias: np.ndarray  # (2,) m/s^2, body x, y, solved with them
    measured: np.ndarray  # (n, 2) m/s^2, body x, y specific force
    predicted: np.ndarray  # (n, 2)
    # (2,) m/s, 95th percentile of |u_x|, |u_y| with this wind, as DragFit.airspeed_p95 (what
    # limits.flown reads)
    airspeed_p95: np.ndarray


def held_drag(
    s: DragSamples,
    k: np.ndarray,
    mcoef: float,
    *,
    strict: bool = False,
    wind_ne: tuple[float, float] | np.ndarray | None = None,
) -> HeldDrag:
    """fit_drag's model and wind search with k = (1/BCOEF_x, 1/BCOEF_y) (0 for an axis without
    drag) and MCOEF held. In conditional mode (strict=False), solves wind (unless autopilot
    airspeed wind or explicit wind_ne is given) and body x/y accel bias on the scored samples.
    In strict mode (strict=True), freezes accel bias to 0 and uses only independent wind
    (explicit wind_ne, autopilot airspeed wind, or zero)."""
    k = np.asarray(k, dtype=np.float64)
    kappa = float(np.hypot(k[0], k[1]))
    phi = math.atan2(float(k[1]), float(k[0])) if kappa > 0.0 else PHI_START
    held = np.array([kappa, float(mcoef), 0.0, 0.0])
    p = _Problem(s)
    if wind_ne is not None:
        wind = np.asarray(wind_ne, dtype=np.float64)
    elif s.wind_fusion == "airspeed" and s.autopilot_wind is not None:
        wind = np.asarray(s.autopilot_wind, dtype=np.float64)
    elif strict:
        wind = np.zeros(2, dtype=np.float64)
    else:
        wind = _wind_search(lambda w: p.held_cost(held, w, phi))
    if strict:
        bias = np.zeros(2, dtype=np.float64)
    else:
        bias = (s.f_xy - p.predict(held, wind, phi)).mean(axis=0)
    return HeldDrag(
        wind_ne=wind.copy() if wind.ndim == 1 else wind.mean(axis=0),
        bias=bias,
        measured=s.f_xy,
        predicted=p.predict(np.array([kappa, float(mcoef), *bias]), wind, phi),
        airspeed_p95=np.percentile(np.abs(p.air(wind)[:2]), 95.0, axis=1),
    )
