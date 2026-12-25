"""Direct motor identification from ``esc_status`` rotor RPM.

Identifies transport delay ``tau_d``, spin-up/spin-down motor lag ``tau_m_up`` / ``tau_m_down``,
voltage scaling exponent ``gamma_v``, and steady-state ``u -> omega`` curve directly from ESC
commands ``u`` and measured rotor angular velocities ``omega = (2 * pi / 60) * RPM``:

    tau_m(u_d, u_bar) * du_bar/dt = u(t - tau_d) - u_bar
    omega_pred(t) = (V(t) / V_ref)^gamma_v * (p_0 + p_1 u_bar + p_2 u_bar^2)

Because the regression operates purely on ``(u, V) -> omega`` with no gyro derivative noise or
closed-loop aerodynamic feedback, it resolves ``tau_d`` vs ``tau_m`` and spin-up/spin-down
asymmetry cleanly even on gentle flights, and yields ``omega_max = omega_ss(u=1, V=V_ref)`` so
RPM-driven ``(omega / omega_max)^2`` thrust/torque regressors in ``fit.py`` preserve exact
``T_max`` (full-command) units.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import minimize

from ... import topic_map
from ...rotors import GeometryError, hover_rotor_geometry, rotor_geometry
from ...signals import parse_ref
from .._common import air
from ..base import AnalysisContext
from .samples import (
    RPM_TO_RAD_S,
    ModelSamples,
    _rate_hz,
    esc_channel_series,
    esc_command,
    esc_slot_map,
)

# --- thresholds & bounds ---------------------------------------------------------------------
MIN_ACTIVE_RPM = 100.0  # exclude stopped/windmilling rotors
MIN_ACTIVE_CMD = 0.02  # exclude disarmed/idle-cut commands
MIN_STRETCH_S = 0.5  # minimum contiguous active stretch duration
MIN_SAMPLES = 50  # minimum active samples across flights
MIN_CMD_SPAN = 0.03  # minimum 1st-99th percentile command span to identify dynamics
QUAD_MIN_SPAN = 0.25  # minimum command span to allow a quadratic u -> omega curve
QUAD_MIN_SSR_DROP = 0.05  # >= 5% SSR reduction required to prefer quadratic over linear
V_MIN_SPAN = 0.02  # voltage span (fraction of V_ref) needed to fit voltage exponent
BLOCK_S = 2.0  # block length for block bootstrap
DEFAULT_BOOTSTRAP = 100
INTERVAL_PERCENTILES = (5.0, 95.0)
DECIMATE_RATE_HZ = 250.0  # cap internal identification rate for speed

RPM_TAU_D_BOUNDS = (0.0, 0.1)  # s
RPM_TAU_M_BOUNDS = (0.0, 0.6)  # s (large VTOL props can coast down over 0.3-0.5 s)
RPM_VOLT_EXP_BOUNDS = (0.0, 1.5)  # omega ~ (V / V_ref)^gamma_v

RPM_ASYM_MIN_DIFF_S = 0.003  # >= 3 ms up vs down difference to report asymmetry
RPM_ASYM_MIN_RATIO = 1.10  # >= 10% ratio
RPM_ASYM_MAX_RATIO = 6.0  # reject extreme peak-detector ratios
RPM_ASYM_MIN_SSR_DROP = 0.015  # >= 1.5% SSR drop over symmetric fit
RPM_LAG_SPLIT_MS = 10.0  # both tau_d and tau_m 90% CIs narrower than this -> lag_split


@dataclass(frozen=True)
class EscMotorId:
    """Direct motor dynamics and steady-state curve identified from ``esc_status`` RPM."""

    tau_d: float  # transport delay (s)
    tau_m: float  # symmetric or mean motor lag (s)
    tau_m_up: float  # spin-up time constant (s)
    tau_m_down: float  # spin-down time constant (s)
    asymmetric: bool  # True when spin-up != spin-down is supported
    lag_total: float  # tau_d + tau_m (s)
    lag_split: bool  # True when tau_d and tau_m are separately resolved
    curve_coeffs: tuple[float, ...]  # (p0, p1) or (p0, p1, p2) in rad/s vs ESC command u
    voltage_exp: float  # gamma_v in (V / V_ref)^gamma_v (0.0 when held)
    voltage_fitted: bool  # True when voltage spanned enough to fit gamma_v
    v_ref: float | None  # first flight's reference voltage (V)
    omega_max_rad_s: float  # steady-state omega(u=1, V=V_ref) in rad/s
    a_rpm: float  # equivalent thrust-curve factor a in (1 - a) u + a u^2
    r2: float  # pooled R^2 of omega_pred vs omega_meas
    rms_rad_s: float  # pooled residual RMS (rad/s)
    rms_rpm: float  # pooled residual RMS (RPM)
    per_motor_r2: tuple[float, ...]  # per-rotor R^2
    per_motor_rms_rpm: tuple[float, ...]  # per-rotor residual RMS (RPM)
    per_motor_error_pct: tuple[float, ...]  # per-rotor RMS / median flying RPM (%)
    intervals: dict[str, tuple[float, float]] = field(default_factory=dict)
    bootstrap_draws: dict[str, np.ndarray] = field(default_factory=dict)
    n_samples: int = 0
    esc_rate_hz: float = 0.0
    esc_topic_rate_hz: float = 0.0


@dataclass
class _EscFlight:
    """One flight's cleaned, decimated ``(t, u, omega, v_ratio)`` pieces & bootstrap blocks."""

    t: np.ndarray  # (n,) s
    u: np.ndarray  # (n, N) ESC command
    omega: np.ndarray  # (n, N) rad/s
    stretch: np.ndarray  # (n,) int
    pieces: list[tuple[int, int]]
    piece_meta: list[tuple[int, int, np.ndarray, np.ndarray, np.ndarray, bool, float]]
    v_ref: float | None
    v_ratio: np.ndarray | None
    log_v: np.ndarray | None
    starts: np.ndarray  # block start indices within this flight
    block_ids: np.ndarray
    groups: list[np.ndarray]
    esc_rate_hz: float
    esc_topic_rate_hz: float


def _pieces(stretch: np.ndarray) -> list[tuple[int, int]]:
    if len(stretch) == 0:
        return []
    edges = np.nonzero(np.diff(stretch) != 0)[0] + 1
    bounds = np.concatenate([[0], edges, [len(stretch)]])
    return [(int(a), int(b)) for a, b in zip(bounds[:-1], bounds[1:], strict=True)]


def _build_esc_flight(
    t: np.ndarray,
    u: np.ndarray,
    rpm: np.ndarray,
    stretch: np.ndarray,
    voltage: np.ndarray | None,
    esc_rate_hz: float,
    esc_topic_rate_hz: float,
    block_offset: int,
) -> _EscFlight | None:
    if len(t) < 20 or u.ndim != 2 or rpm.shape != u.shape:
        return None
    ok = (
        np.isfinite(t)
        & np.isfinite(u).all(axis=1)
        & np.isfinite(rpm).all(axis=1)
        & (rpm > MIN_ACTIVE_RPM).all(axis=1)
    )
    idx = np.flatnonzero(ok)
    if len(idx) < 20:
        return None
    t_k = t[idx]
    u_k = u[idx]
    om_k = rpm[idx] * RPM_TO_RAD_S
    st_src = stretch[idx]
    dt_med = float(np.median(np.diff(t_k))) if len(t_k) > 1 else 0.01
    gap_thr = max(0.1, 3.0 * dt_med)
    new = np.concatenate([
        [True],
        (np.diff(idx) > 1) | (np.diff(st_src) != 0) | (np.diff(t_k) > gap_thr),
    ])
    st_k = (np.cumsum(new) - 1).astype(np.int64)

    # Keep stretches >= MIN_STRETCH_S with >= 10 samples; decimate if > DECIMATE_RATE_HZ
    fs = 1.0 / dt_med if dt_med > 0.0 else 100.0
    step = max(1, int(1.01 * fs / DECIMATE_RATE_HZ))
    raw_pieces = [
        (i0, i1) for i0, i1 in _pieces(st_k)
        if (i1 - i0) >= 10 and (t_k[i1 - 1] - t_k[i0]) >= MIN_STRETCH_S
    ]
    if not raw_pieces:
        return None

    t_parts, u_parts, om_parts, v_parts, st_parts = [], [], [], [], []
    v_k = None if voltage is None else voltage[idx]
    for sid, (i0, i1) in enumerate(raw_pieces):
        at = np.arange(i0, i1, step)
        if len(at) < 5:
            continue
        counts = np.diff(np.append(at, i1))[:, None]
        t_parts.append(t_k[at])
        u_parts.append(np.add.reduceat(u_k[i0:i1], at - i0, axis=0) / counts)
        om_parts.append(np.add.reduceat(om_k[i0:i1], at - i0, axis=0) / counts)
        if v_k is not None:
            v_parts.append(np.add.reduceat(v_k[i0:i1], at - i0) / counts[:, 0])
        st_parts.append(np.full(len(at), sid, dtype=np.int64))
    if not t_parts:
        return None

    t_f = np.concatenate(t_parts)
    u_f = np.concatenate(u_parts)
    om_f = np.concatenate(om_parts)
    st_f = np.concatenate(st_parts)
    pieces = _pieces(st_f)

    v_ref: float | None = None
    v_ratio: np.ndarray | None = None
    log_v: np.ndarray | None = None
    if v_parts:
        vf = np.concatenate(v_parts)
        fin_v = vf[np.isfinite(vf) & (vf > 1.0)]
        if len(fin_v) == len(vf):
            v_ref = float(np.median(vf))
            v_ratio = vf / v_ref
            log_v = np.log(v_ratio)

    piece_meta = []
    for i0, i1 in pieces:
        ts = t_f[i0:i1]
        dt_p = np.diff(ts) if (i1 - i0) > 1 else np.zeros(0, dtype=np.float64)
        dt0_p = float(dt_p[0]) if len(dt_p) else 0.0
        even_p = (
            bool(float(np.ptp(dt_p)) <= 1e-9 * dt0_p)
            if len(dt_p) and dt0_p > 0.0
            else True
        )
        piece_meta.append((i0, i1, ts, u_f[i0:i1], dt_p, even_p, dt0_p))

    # Build bootstrap blocks within each piece
    total_dur = sum(float(t_f[i1 - 1] - t_f[i0]) for i0, i1 in pieces)
    blk_s = BLOCK_S if total_dur >= 10.0 else max(0.5, total_dur / 6.0)
    block = np.empty(len(t_f), dtype=np.int64)
    groups: list[np.ndarray] = []
    nb = block_offset
    for i0, i1 in pieces:
        local = np.floor((t_f[i0:i1] - t_f[i0]) / blk_s).astype(np.int64)
        _, local = np.unique(local, return_inverse=True)
        block[i0:i1] = nb + local
        groups.append(np.arange(nb, nb + int(local.max()) + 1))
        nb += int(local.max()) + 1
    block_ids = np.arange(block_offset, nb)
    starts = np.searchsorted(block, block_ids)

    return _EscFlight(
        t=t_f,
        u=u_f,
        omega=om_f,
        stretch=st_f,
        pieces=pieces,
        piece_meta=piece_meta,
        v_ref=v_ref,
        v_ratio=v_ratio,
        log_v=log_v,
        starts=starts,
        block_ids=block_ids,
        groups=groups,
        esc_rate_hz=esc_rate_hz,
        esc_topic_rate_hz=esc_topic_rate_hz,
    )


def _eval_ub(f: _EscFlight, tau_d: float, tau_up: float, tau_down: float | None) -> np.ndarray:
    """Effective delayed & lagged command across all pieces of ``f``."""
    from .fit import _interp_delayed, _lag_asymmetric

    out = np.empty_like(f.u)
    for i0, i1, ts, us, dt_p, even_p, dt0_p in f.piece_meta:
        x = _interp_delayed(us, ts, tau_d, even=even_p, dt0=dt0_p) if tau_d > 0.0 else us
        out[i0:i1] = _lag_asymmetric(x, ts, tau_up, tau_down, dt_pre=dt_p, even_pre=even_p)
    return out


def _solve_curve(
    flights: Sequence[_EscFlight],
    tau_d: float,
    tau_up: float,
    tau_down: float | None,
    gamma_v: float,
    degree: int,
) -> tuple[np.ndarray, float, list[np.ndarray]]:
    """Solve steady-state polynomial ``omega = s_v * (p0 + p1*ub [+ p2*ub^2])`` in closed form.

    Returns ``(coeffs, ssr, ub_list)``.
    """
    m = degree + 1
    xtx = np.zeros((m, m), dtype=np.float64)
    xty = np.zeros(m, dtype=np.float64)
    yy = 0.0
    ub_list: list[np.ndarray] = []
    for f in flights:
        ub = _eval_ub(f, tau_d, tau_up, tau_down)
        ub_list.append(ub)
        sv = (
            np.exp(gamma_v * f.log_v)[:, None]
            if (f.log_v is not None and gamma_v != 0.0)
            else None
        )
        n_rot = ub.shape[1]
        if sv is None:
            c0 = np.ones(ub.size, dtype=np.float64)
            c1 = ub.ravel()
            cols = [c0, c1, c1 * c1] if degree == 2 else [c0, c1]
        else:
            s_flat = np.broadcast_to(sv, ub.shape).ravel()
            c1 = ub.ravel()
            cols = [s_flat, s_flat * c1, s_flat * c1 * c1] if degree == 2 else [s_flat, s_flat * c1]
        x_mat = np.stack(cols, axis=1)
        y_vec = f.omega.ravel()
        # Weight inversely by rotor count so multi-flight sums stay balanced
        _ = n_rot
        xtx += x_mat.T @ x_mat
        xty += x_mat.T @ y_vec
        yy += float(np.dot(y_vec, y_vec))
    try:
        coef = np.linalg.solve(xtx, xty)
    except np.linalg.LinAlgError:
        coef = np.linalg.lstsq(xtx, xty, rcond=None)[0]
    ssr = max(float(yy - 2.0 * np.dot(coef, xty) + coef @ xtx @ coef), 0.0)
    return coef, ssr, ub_list


def _solve_nnls_2x2_batch(
    s11: np.ndarray,
    s12: np.ndarray,
    s22: np.ndarray,
    s1y: np.ndarray,
    s2y: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Closed-form non-negative least squares for ``c1 * u + c2 * u^2 ≈ y`` (``c1, c2 >= 0``)."""
    det = s11 * s22 - s12 * s12
    safe_det = np.where(np.abs(det) > 1e-18, det, 1.0)
    c1_u = np.where(np.abs(det) > 1e-18, (s22 * s1y - s12 * s2y) / safe_det, -1.0)
    c2_u = np.where(np.abs(det) > 1e-18, (s11 * s2y - s12 * s1y) / safe_det, -1.0)
    valid_u = (c1_u >= 0.0) & (c2_u >= 0.0) & np.isfinite(c1_u) & np.isfinite(c2_u)

    # Boundary candidates: (c1, 0) and (0, c2)
    c1_b1 = np.where(s11 > 1e-18, np.maximum(s1y / np.where(s11 > 1e-18, s11, 1.0), 0.0), 0.0)
    c2_b2 = np.where(s22 > 1e-18, np.maximum(s2y / np.where(s22 > 1e-18, s22, 1.0), 0.0), 0.0)

    # Objective delta (c^T A c - 2 c^T b) for each boundary candidate
    q_b1 = s11 * c1_b1 * c1_b1 - 2.0 * s1y * c1_b1
    q_b2 = s22 * c2_b2 * c2_b2 - 2.0 * s2y * c2_b2
    pick_b1 = q_b1 <= q_b2
    c1_b = np.where(pick_b1, c1_b1, 0.0)
    c2_b = np.where(pick_b1, 0.0, c2_b2)

    return np.where(valid_u, c1_u, c1_b), np.where(valid_u, c2_u, c2_b)


def _solve_thrust_curve_omega2(
    flights: Sequence[_EscFlight],
    ub_list: Sequence[np.ndarray],
    gamma_v: float,
) -> tuple[float, float, float]:
    """Fit ``(omega / s_v)^2 ≈ c1 * ub + c2 * ub^2`` with ``c1, c2 >= 0``.

    Returns ``(omega_max_rad_s, a_rpm, ssr_in_omega_units)`` where
    ``omega_max = sqrt(c1 + c2)`` and ``a_rpm = c2 / (c1 + c2) in [0, 1]``.
    Matches the normalized thrust regressor ``(omega / omega_max)^2`` directly to the
    command curve ``(1 - a) u + a u^2`` without concave-parabola extrapolation bias at ``u = 1``.
    """
    s11 = s12 = s22 = s1y = s2y = 0.0
    for f, ub in zip(flights, ub_list, strict=True):
        sv = (
            np.exp(gamma_v * f.log_v)[:, None]
            if (f.log_v is not None and gamma_v != 0.0)
            else 1.0
        )
        om2 = (f.omega / sv) ** 2
        u1 = ub.ravel()
        u2 = u1 * u1
        y = om2.ravel()
        s11 += float(np.dot(u1, u1))
        s12 += float(np.dot(u1, u2))
        s22 += float(np.dot(u2, u2))
        s1y += float(np.dot(u1, y))
        s2y += float(np.dot(u2, y))
    c1_arr, c2_arr = _solve_nnls_2x2_batch(
        np.array([s11]), np.array([s12]), np.array([s22]), np.array([s1y]), np.array([s2y])
    )
    c1, c2 = float(c1_arr[0]), float(c2_arr[0])
    c_sum = c1 + c2
    if not math.isfinite(c_sum) or c_sum <= 1e-12:
        return 0.0, 0.0, math.inf
    om_max = math.sqrt(c_sum)
    a_val = float(np.clip(c2 / c_sum, 0.0, 1.0))
    ssr_om = 0.0
    for f, ub in zip(flights, ub_list, strict=True):
        sv = (
            np.exp(gamma_v * f.log_v)[:, None]
            if (f.log_v is not None and gamma_v != 0.0)
            else 1.0
        )
        om_pred = sv * np.sqrt(np.maximum(c1 * ub + c2 * ub * ub, 0.0))
        res = f.omega - om_pred
        ssr_om += float(np.sum(res * res))
    return om_max, a_val, ssr_om


def _block_stats_at(
    flights: Sequence[_EscFlight],
    tau_d: float,
    tau_up: float,
    tau_down: float | None,
    gamma_v: float,
    degree: int,
    n_blocks: int,
    *,
    need_omega2: bool = False,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray | None]:
    """Per-block sufficient statistics ``(X^T X, X^T y, y^T y[, omega2_stats])`` over rotors."""
    m = degree + 1
    b_xtx = np.zeros((n_blocks, m, m), dtype=np.float64)
    b_xty = np.zeros((n_blocks, m), dtype=np.float64)
    b_yy = np.zeros(n_blocks, dtype=np.float64)
    b_om2 = np.zeros((n_blocks, 5), dtype=np.float64) if need_omega2 else None
    for f in flights:
        ub = _eval_ub(f, tau_d, tau_up, tau_down)
        sv = (
            np.exp(gamma_v * f.log_v)[:, None]
            if (f.log_v is not None and gamma_v != 0.0)
            else None
        )
        # Sum per time-step across rotors, then reduceat across blocks
        n_t, n_r = ub.shape
        if sv is None:
            s1 = np.full(n_t, float(n_r), dtype=np.float64)
            su1 = ub.sum(axis=1)
            su2 = (ub * ub).sum(axis=1)
            sy0 = f.omega.sum(axis=1)
            sy1 = (ub * f.omega).sum(axis=1)
            syy = (f.omega * f.omega).sum(axis=1)
            if degree == 2:
                su3 = (ub * ub * ub).sum(axis=1)
                su4 = (ub * ub * ub * ub).sum(axis=1)
                sy2 = (ub * ub * f.omega).sum(axis=1)
        else:
            s = sv[:, 0]
            s2 = s * s
            s1 = s2 * float(n_r)
            su1 = s2 * ub.sum(axis=1)
            su2 = s2 * (ub * ub).sum(axis=1)
            sy0 = s * f.omega.sum(axis=1)
            sy1 = s * (ub * f.omega).sum(axis=1)
            syy = (f.omega * f.omega).sum(axis=1)
            if degree == 2:
                su3 = s2 * (ub * ub * ub).sum(axis=1)
                su4 = s2 * (ub * ub * ub * ub).sum(axis=1)
                sy2 = s * (ub * ub * f.omega).sum(axis=1)

        ids = f.block_ids
        st = f.starts
        r_s1 = np.add.reduceat(s1, st)
        r_u1 = np.add.reduceat(su1, st)
        r_u2 = np.add.reduceat(su2, st)
        b_xtx[ids, 0, 0] = r_s1
        b_xtx[ids, 0, 1] = b_xtx[ids, 1, 0] = r_u1
        b_xtx[ids, 1, 1] = r_u2
        b_xty[ids, 0] = np.add.reduceat(sy0, st)
        b_xty[ids, 1] = np.add.reduceat(sy1, st)
        b_yy[ids] = np.add.reduceat(syy, st)
        if degree == 2:
            r_u3 = np.add.reduceat(su3, st)
            r_u4 = np.add.reduceat(su4, st)
            b_xtx[ids, 0, 2] = b_xtx[ids, 2, 0] = r_u2
            b_xtx[ids, 1, 2] = b_xtx[ids, 2, 1] = r_u3
            b_xtx[ids, 2, 2] = r_u4
            b_xty[ids, 2] = np.add.reduceat(sy2, st)
        if b_om2 is not None:
            om2 = (f.omega / sv) ** 2 if sv is not None else (f.omega * f.omega)
            ub2 = ub * ub
            b_om2[ids, 0] = np.add.reduceat(ub2.sum(axis=1), st)
            b_om2[ids, 1] = np.add.reduceat((ub2 * ub).sum(axis=1), st)
            b_om2[ids, 2] = np.add.reduceat((ub2 * ub2).sum(axis=1), st)
            b_om2[ids, 3] = np.add.reduceat((ub * om2).sum(axis=1), st)
            b_om2[ids, 4] = np.add.reduceat((ub2 * om2).sum(axis=1), st)
    return b_xtx, b_xty, b_yy, b_om2


def _quad_monotone_ok(coef: np.ndarray) -> bool:
    """Check quadratic ``p0 + p1 u + p2 u^2`` is strictly increasing on [0, 1] and positive at 1."""
    p0, p1, p2 = float(coef[0]), float(coef[1]), float(coef[2])
    om0 = p0
    om1 = p0 + p1 + p2
    if not (math.isfinite(om0) and math.isfinite(om1) and om1 > 0.0 and om1 > om0):
        return False
    if p1 <= 0.0 or (p1 + 2.0 * p2) <= 0.0:
        return False
    if om0 < -0.25 * om1:
        return False
    return True


def _eval_curve_ss(coef: np.ndarray, u: np.ndarray) -> np.ndarray:
    if len(coef) == 3:
        return coef[0] + coef[1] * u + coef[2] * u * u
    return coef[0] + coef[1] * u


def _equivalent_a(coef: np.ndarray, u_lo: float, u_hi: float) -> float:
    """Equivalent PX4 thrust-curve factor ``a`` matching ``(omega_ss(u)/omega_max)^2``."""
    om_max = float(np.sum(coef))
    if not math.isfinite(om_max) or om_max <= 0.0:
        return 0.0
    lo = max(0.05, min(float(u_lo), 0.5))
    hi = min(1.0, max(float(u_hi), 0.8))
    grid = np.linspace(lo, hi, 50, dtype=np.float64)
    om = np.maximum(_eval_curve_ss(coef, grid), 0.0)
    f_rpm = (om / om_max) ** 2
    d = grid * grid - grid
    denom = float(np.dot(d, d))
    if denom <= 1e-12:
        return 0.0
    a_val = float(np.dot(f_rpm - grid, d) / denom)
    return float(np.clip(a_val, 0.0, 1.0))


def _bootstrap_esc(
    flights: Sequence[_EscFlight],
    n_blocks: int,
    td_opt: float,
    tu_opt: float,
    tdn_opt: float,
    asymmetric: bool,
    gamma_v: float,
    fit_voltage: bool,
    degree: int,
    u_lo: float,
    u_hi: float,
    bootstrap: int,
    seed: int,
    use_omega2_curve: bool = False,
    om_max_pt: float | None = None,
    a_rpm_pt: float | None = None,
) -> tuple[dict[str, tuple[float, float]], dict[str, np.ndarray]]:
    """Fast local quadratic-stencil block bootstrap for direct RPM motor parameters."""
    from .fit import _basis, _quadratic_minimum, _solve_m

    if bootstrap <= 0 or n_blocks < 2:
        return {}, {}
    rng = np.random.default_rng(seed)
    w = np.zeros((bootstrap, n_blocks), dtype=np.float64)
    rows = np.arange(bootstrap)[:, None]
    for f in flights:
        for blocks in f.groups:
            picks = rng.integers(0, len(blocks), size=(bootstrap, len(blocks)))
            np.add.at(w, (np.broadcast_to(rows, picks.shape), blocks[picks]), 1.0)

    if asymmetric:
        center_l = [td_opt, tu_opt, tdn_opt]
        lower_l = [RPM_TAU_D_BOUNDS[0], RPM_TAU_M_BOUNDS[0], RPM_TAU_M_BOUNDS[0]]
        upper_l = [RPM_TAU_D_BOUNDS[1], RPM_TAU_M_BOUNDS[1], RPM_TAU_M_BOUNDS[1]]
        step_l = [0.002, max(0.003, 0.08 * tu_opt), max(0.003, 0.08 * tdn_opt)]
        floor_l = [5e-4, 1e-3, 1e-3]
        names_l = ["tau_d", "tau_m_up", "tau_m_down"]
    else:
        center_l = [td_opt, tu_opt]
        lower_l = [RPM_TAU_D_BOUNDS[0], RPM_TAU_M_BOUNDS[0]]
        upper_l = [RPM_TAU_D_BOUNDS[1], RPM_TAU_M_BOUNDS[1]]
        step_l = [0.002, max(0.003, 0.08 * tu_opt)]
        floor_l = [5e-4, 1e-3]
        names_l = ["tau_d", "tau_m"]
    if fit_voltage:
        center_l.append(gamma_v)
        lower_l.append(RPM_VOLT_EXP_BOUNDS[0])
        upper_l.append(RPM_VOLT_EXP_BOUNDS[1])
        step_l.append(0.05)
        floor_l.append(0.01)
        names_l.append("voltage_exp")

    center = np.array(center_l, dtype=np.float64)
    lower = np.array(lower_l, dtype=np.float64)
    upper = np.array(upper_l, dtype=np.float64)
    step = np.array(step_l, dtype=np.float64)
    floor = np.array(floor_l, dtype=np.float64)
    names = tuple(names_l)

    d = len(center)
    max_step = (upper - lower) / 2.0
    step = np.clip(step, floor, max_step)
    opt = np.full((bootstrap, d), np.nan)
    om_max_grid: list[np.ndarray] = []
    a_grid: list[np.ndarray] = []
    pinv = np.zeros((1, 1))
    s_coords = np.zeros((1, d))

    for attempt in range(3):
        first = np.empty(d)
        for j in range(d):
            first[j] = (
                min(max(center[j] - step[j], lower[j]), upper[j] - 2.0 * step[j]) - center[j]
            ) / step[j]
        s_coords = np.array(list(itertools.product(*(f0 + np.arange(3.0) for f0 in first))))
        xs = center[None, :] + s_coords * step[None, :]
        n_pts = len(xs)
        costs = np.empty((bootstrap, n_pts), dtype=np.float64)
        om_max_grid = []
        a_grid = []
        for idx_p, pt in enumerate(xs):
            td_p = float(pt[0])
            tu_p = float(pt[1])
            tdn_p = float(pt[2]) if asymmetric else None
            gv_p = float(pt[-1]) if fit_voltage else gamma_v
            b_xtx, b_xty, b_yy, b_om2 = _block_stats_at(
                flights, td_p, tu_p, tdn_p, gv_p, degree, n_blocks,
                need_omega2=use_omega2_curve,
            )
            w_xtx = np.einsum("rb,bij->rij", w, b_xtx)
            w_xty = np.einsum("rb,bi->ri", w, b_xty)
            w_yy = w @ b_yy
            coef_r = _solve_m(w_xtx, w_xty[:, :, None])[:, :, 0]
            ssr_r = np.maximum(
                w_yy - 2.0 * np.einsum("ri,ri->r", coef_r, w_xty)
                + np.einsum("ri,rij,rj->r", coef_r, w_xtx, coef_r),
                1e-300,
            )
            costs[:, idx_p] = np.log(ssr_r)
            if use_omega2_curve and b_om2 is not None:
                w_om2 = w @ b_om2
                c1_r, c2_r = _solve_nnls_2x2_batch(
                    w_om2[:, 0], w_om2[:, 1], w_om2[:, 2], w_om2[:, 3], w_om2[:, 4]
                )
                csum_r = np.maximum(c1_r + c2_r, 1e-12)
                om_max_grid.append(np.sqrt(csum_r))
                a_grid.append(np.clip(c2_r / csum_r, 0.0, 1.0))
            else:
                om_max_grid.append(np.sum(coef_r, axis=1))
                a_grid.append(np.array([_equivalent_a(c, u_lo, u_hi) for c in coef_r]))

        pinv = np.linalg.pinv(_basis(s_coords))
        lo_b = (lower - center) / step
        hi_b = (upper - center) / step
        lo = np.maximum(first - 1.0, lo_b)
        hi = np.minimum(first + 3.0, hi_b)
        ok = np.isfinite(costs).all(axis=1)
        if not ok.any():
            return {}, {}
        opt = np.full((bootstrap, d), np.nan)
        opt[ok] = [_quadratic_minimum(c, d, lo, hi) for c in costs[ok] @ pinv.T]
        at_edge = (
            (np.mean((opt[ok] <= lo + 1e-6) & (lo > lo_b), axis=0) > 0.05)
            | (np.mean((opt[ok] >= hi - 1e-6) & (hi < hi_b), axis=0) > 0.05)
        )
        wanted = np.clip(2.0 * opt[ok].std(axis=0) * step, floor, max_step)
        wanted = np.where(at_edge, np.minimum(np.maximum(wanted, 3.0 * step), max_step), wanted)
        if attempt == 2 or (not np.any(at_edge & (step < max_step * (1.0 - 1e-9)))):
            break
        step = wanted

    draws: dict[str, np.ndarray] = {}
    for j, name in enumerate(names):
        draws[name] = np.clip(center[j] + opt[:, j] * step[j], lower[j], upper[j])
    if asymmetric:
        draws["tau_m"] = 0.5 * (draws["tau_m_up"] + draws["tau_m_down"])
    else:
        draws["tau_m_up"] = draws["tau_m"].copy()
        draws["tau_m_down"] = draws["tau_m"].copy()
    draws["lag_total"] = draws["tau_d"] + draws["tau_m"]

    basis = _basis(opt)
    om_exact = np.stack(om_max_grid, axis=1)
    draws["omega_max_rad_s"] = np.einsum("rq,rq->r", om_exact @ pinv.T, basis)
    a_exact = np.stack(a_grid, axis=1)
    draws["a_rpm"] = np.clip(np.einsum("rq,rq->r", a_exact @ pinv.T, basis), 0.0, 1.0)

    if fit_voltage and "voltage_exp" in draws:
        draws["c"] = 2.0 * draws["voltage_exp"]

    point_vals = {
        "tau_d": td_opt,
        "tau_m": 0.5 * (tu_opt + tdn_opt) if asymmetric else tu_opt,
        "tau_m_up": tu_opt,
        "tau_m_down": tdn_opt if asymmetric else tu_opt,
        "lag_total": td_opt + (0.5 * (tu_opt + tdn_opt) if asymmetric else tu_opt),
        "voltage_exp": gamma_v,
        "c": 2.0 * gamma_v,
    }
    if om_max_pt is not None and math.isfinite(om_max_pt):
        point_vals["omega_max_rad_s"] = om_max_pt
    if a_rpm_pt is not None and math.isfinite(a_rpm_pt):
        point_vals["a_rpm"] = a_rpm_pt
    intervals: dict[str, tuple[float, float]] = {}
    for k, arr in draws.items():
        fin = arr[np.isfinite(arr)]
        if len(fin) >= 5:
            lo_v, hi_v = (float(x) for x in np.percentile(fin, INTERVAL_PERCENTILES))
            if k in point_vals:
                lo_v = min(lo_v, point_vals[k])
                hi_v = max(hi_v, point_vals[k])
            intervals[k] = (lo_v, hi_v)
    return intervals, draws


def _identify_from_flights(
    flights: Sequence[_EscFlight], *, bootstrap: int = DEFAULT_BOOTSTRAP, seed: int = 0
) -> EscMotorId | None:
    if not flights:
        return None
    n_total = sum(len(f.t) for f in flights)
    if n_total < MIN_SAMPLES:
        return None
    u_all = np.concatenate([f.u.ravel() for f in flights])
    u_lo, u_hi = (float(x) for x in np.percentile(u_all, (1.0, 99.0)))
    u_span = u_hi - u_lo
    if u_span < MIN_CMD_SPAN:
        return None

    om_all = np.concatenate([f.omega.ravel() for f in flights])
    sst = float(np.sum((om_all - np.mean(om_all)) ** 2))
    if sst <= 1e-6:
        return None

    # Voltage span check
    ratios = [f.v_ratio for f in flights if f.v_ratio is not None]
    v_span = 0.0
    if ratios and len(ratios) == len(flights):
        r_all = np.concatenate(ratios)
        v_lo, v_hi = np.percentile(r_all, (1.0, 99.0))
        v_span = float(v_hi - v_lo)
    fit_voltage = v_span >= V_MIN_SPAN

    # 1. Coarse grid search for symmetric (tau_d, tau_m) with linear curve
    best_td, best_tm, best_ssr = 0.0, 0.03, math.inf
    for td_g in (0.0, 0.005, 0.015, 0.03, 0.06):
        for tm_g in (0.005, 0.015, 0.035, 0.075, 0.15, 0.30):
            _, ssr_g, _ = _solve_curve(flights, td_g, tm_g, None, 0.0, degree=1)
            if ssr_g < best_ssr:
                best_td, best_tm, best_ssr = td_g, tm_g, ssr_g

    lo_d, hi_d = RPM_TAU_D_BOUNDS
    lo_m, hi_m = RPM_TAU_M_BOUNDS
    lo_v, hi_v = RPM_VOLT_EXP_BOUNDS

    def _pen(val: float, lo: float, hi: float) -> float:
        if val < lo:
            return 1e6 * (lo - val) ** 2
        if val > hi:
            return 1e6 * (val - hi) ** 2
        return 0.0

    # 2. Polish symmetric (tau_d, tau_m[, gamma_v]) with linear curve first
    if fit_voltage:
        z0 = np.array([best_td / 0.01, best_tm / 0.02, 0.5 / 0.3], dtype=np.float64)
        simp = np.vstack([z0, z0 + [0.5, 0, 0], z0 + [0, 0.5, 0], z0 + [0, 0, 0.8]])

        def obj_sym(z):
            td = float(z[0]) * 0.01
            tm = float(z[1]) * 0.02
            gv = float(z[2]) * 0.3
            p = _pen(td, lo_d, hi_d) + _pen(tm, lo_m, hi_m) + _pen(gv, lo_v, hi_v)
            _, ssr, _ = _solve_curve(
                flights,
                min(max(td, lo_d), hi_d),
                min(max(tm, lo_m), hi_m),
                None,
                min(max(gv, lo_v), hi_v),
                degree=1,
            )
            return math.log(max(ssr, 1e-12)) + p

        res_sym = minimize(
            obj_sym, z0, method="Nelder-Mead",
            options={"initial_simplex": simp, "xatol": 1e-3, "fatol": 1e-6, "maxiter": 250},
        )
        td_sym = float(np.clip(res_sym.x[0] * 0.01, lo_d, hi_d))
        tm_sym = float(np.clip(res_sym.x[1] * 0.02, lo_m, hi_m))
        gamma_v = float(np.clip(res_sym.x[2] * 0.3, lo_v, hi_v))
    else:
        z0 = np.array([best_td / 0.01, best_tm / 0.02], dtype=np.float64)
        simp = np.vstack([z0, z0 + [0.5, 0], z0 + [0, 0.5]])

        def obj_sym2(z):
            td = float(z[0]) * 0.01
            tm = float(z[1]) * 0.02
            p = _pen(td, lo_d, hi_d) + _pen(tm, lo_m, hi_m)
            _, ssr, _ = _solve_curve(
                flights,
                min(max(td, lo_d), hi_d),
                min(max(tm, lo_m), hi_m),
                None,
                0.0,
                degree=1,
            )
            return math.log(max(ssr, 1e-12)) + p

        res_sym = minimize(
            obj_sym2, z0, method="Nelder-Mead",
            options={"initial_simplex": simp, "xatol": 1e-3, "fatol": 1e-6, "maxiter": 200},
        )
        td_sym = float(np.clip(res_sym.x[0] * 0.01, lo_d, hi_d))
        tm_sym = float(np.clip(res_sym.x[1] * 0.02, lo_m, hi_m))
        gamma_v = 0.0

    # 3. Decide linear vs quadratic steady-state u -> omega curve
    coef_lin, ssr_lin, _ = _solve_curve(flights, td_sym, tm_sym, None, gamma_v, degree=1)
    degree = 1
    if u_span >= QUAD_MIN_SPAN:
        coef_q, ssr_q, _ = _solve_curve(flights, td_sym, tm_sym, None, gamma_v, degree=2)
        if _quad_monotone_ok(coef_q) and ssr_q <= (1.0 - QUAD_MIN_SSR_DROP) * ssr_lin:
            degree = 2
            # Re-polish (tau_d, tau_m) with degree=2 curve
            z2 = np.array([td_sym / 0.01, tm_sym / 0.02], dtype=np.float64)
            s2 = np.vstack([z2, z2 + [0.4, 0], z2 + [0, 0.4]])

            def obj_q(z):
                td = float(z[0]) * 0.01
                tm = float(z[1]) * 0.02
                p = _pen(td, lo_d, hi_d) + _pen(tm, lo_m, hi_m)
                _, ssr, _ = _solve_curve(
                    flights,
                    min(max(td, lo_d), hi_d),
                    min(max(tm, lo_m), hi_m),
                    None,
                    gamma_v,
                    degree=2,
                )
                return math.log(max(ssr, 1e-12)) + p

            rq = minimize(
                obj_q, z2, method="Nelder-Mead",
                options={"initial_simplex": s2, "xatol": 1e-3, "fatol": 1e-6, "maxiter": 150},
            )
            td_cand = float(np.clip(rq.x[0] * 0.01, lo_d, hi_d))
            tm_cand = float(np.clip(rq.x[1] * 0.02, lo_m, hi_m))
            cq2, ssr_q2, _ = _solve_curve(flights, td_cand, tm_cand, None, gamma_v, degree=2)
            if _quad_monotone_ok(cq2) and ssr_q2 <= ssr_q:
                td_sym, tm_sym = td_cand, tm_cand

    coef_sym, ssr_sym, _ = _solve_curve(flights, td_sym, tm_sym, None, gamma_v, degree=degree)
    if degree == 1 and (coef_sym[1] <= 0.0 or float(np.sum(coef_sym)) <= 0.0):
        return None
    if degree == 2 and not _quad_monotone_ok(coef_sym):
        degree = 1
        coef_sym, ssr_sym, _ = _solve_curve(flights, td_sym, tm_sym, None, gamma_v, degree=1)
        if coef_sym[1] <= 0.0 or float(np.sum(coef_sym)) <= 0.0:
            return None

    # 4. Asymmetric spin-up / spin-down probe + optimization
    asymmetric = False
    td_opt, tu_opt, tdn_opt = td_sym, tm_sym, tm_sym
    if tm_sym >= 0.004:
        delta_p = max(0.004, 0.35 * tm_sym)
        lo_p = max(0.002, tm_sym - delta_p)
        hi_p = min(hi_m - 0.005, 2.0 * tm_sym - lo_p)
        best_p_ssr, start_u, start_d = ssr_sym, tm_sym, tm_sym
        for su, sd in ((lo_p, hi_p), (hi_p, lo_p)):
            _, sp, _ = _solve_curve(flights, td_sym, su, sd, gamma_v, degree=degree)
            if sp < best_p_ssr:
                best_p_ssr, start_u, start_d = sp, su, sd
        if best_p_ssr < 0.997 * ssr_sym:
            za = np.array([td_sym / 0.01, start_u / 0.02, start_d / 0.02], dtype=np.float64)
            sa = np.vstack([za, za + [0.3, 0, 0], za + [0, 0.5, 0], za + [0, 0, 0.5]])

            def obj_asym(z):
                td = float(z[0]) * 0.01
                tu = float(z[1]) * 0.02
                tdn = float(z[2]) * 0.02
                p = _pen(td, lo_d, hi_d) + _pen(tu, lo_m, hi_m) + _pen(tdn, lo_m, hi_m)
                _, ssr, _ = _solve_curve(
                    flights,
                    min(max(td, lo_d), hi_d),
                    min(max(tu, lo_m), hi_m),
                    min(max(tdn, lo_m), hi_m),
                    gamma_v,
                    degree=degree,
                )
                return math.log(max(ssr, 1e-12)) + p

            ra = minimize(
                obj_asym, za, method="Nelder-Mead",
                options={"initial_simplex": sa, "xatol": 2e-3, "fatol": 1e-6, "maxiter": 180},
            )
            td_a = float(np.clip(ra.x[0] * 0.01, lo_d, hi_d))
            tu_a = float(np.clip(ra.x[1] * 0.02, lo_m, hi_m))
            tdn_a = float(np.clip(ra.x[2] * 0.02, lo_m, hi_m))
            coef_a, ssr_a, _ = _solve_curve(flights, td_a, tu_a, tdn_a, gamma_v, degree=degree)
            diff_a = abs(tu_a - tdn_a)
            ratio_a = max(tu_a, tdn_a) / max(min(tu_a, tdn_a), 1e-4)
            curve_ok = (
                (degree == 1 and coef_a[1] > 0.0 and float(np.sum(coef_a)) > 0.0)
                or (degree == 2 and _quad_monotone_ok(coef_a))
            )
            if (
                curve_ok
                and diff_a >= RPM_ASYM_MIN_DIFF_S
                and RPM_ASYM_MIN_RATIO <= ratio_a <= RPM_ASYM_MAX_RATIO
                and ssr_a <= (1.0 - RPM_ASYM_MIN_SSR_DROP) * ssr_sym
            ):
                asymmetric = True
                td_opt, tu_opt, tdn_opt = td_a, tu_a, tdn_a

    # 5. Final curve & per-motor residuals
    coef_opt, ssr_opt, ub_list = _solve_curve(
        flights, td_opt, tu_opt, tdn_opt if asymmetric else None, gamma_v, degree=degree
    )
    n_rotors = flights[0].u.shape[1]
    per_res_sq = np.zeros(n_rotors, dtype=np.float64)
    per_om_list: list[np.ndarray] = []
    per_n = 0
    for f, ub in zip(flights, ub_list, strict=True):
        sv = (
            np.exp(gamma_v * f.log_v)[:, None]
            if (f.log_v is not None and gamma_v != 0.0)
            else 1.0
        )
        pred = sv * _eval_curve_ss(coef_opt, ub)
        res = f.omega - pred
        if res.shape[1] == n_rotors:
            per_res_sq += np.sum(res * res, axis=0)
            per_om_list.append(f.omega)
            per_n += len(f.t)

    om_cat = np.concatenate(per_om_list, axis=0) if per_om_list else np.zeros((0, n_rotors))
    per_r2: list[float] = []
    per_rms_rpm: list[float] = []
    per_err_pct: list[float] = []
    for j in range(n_rotors):
        if per_n > 0:
            rms_j = math.sqrt(float(per_res_sq[j]) / per_n)
            rms_rpm_j = rms_j / RPM_TO_RAD_S
            col = om_cat[:, j]
            sst_j = float(np.sum((col - np.mean(col)) ** 2))
            r2_j = 1.0 - float(per_res_sq[j]) / sst_j if sst_j > 1e-6 else math.nan
            med_om_j = float(np.median(col))
            err_pct_j = 100.0 * rms_j / med_om_j if med_om_j > 1e-3 else math.nan
        else:
            rms_rpm_j = r2_j = err_pct_j = math.nan
        per_r2.append(r2_j)
        per_rms_rpm.append(rms_rpm_j)
        per_err_pct.append(err_pct_j)

    om_max = float(np.sum(coef_opt))
    a_rpm = _equivalent_a(coef_opt, u_lo, u_hi)
    use_omega2_curve = False
    if u_span >= QUAD_MIN_SPAN:
        om_sq, a_sq, ssr_om_sq = _solve_thrust_curve_omega2(flights, ub_list, gamma_v)
        concave_quad = degree == 2 and float(coef_opt[2]) < 0.0
        if om_sq > 0.0 and (concave_quad or ssr_om_sq <= 1.25 * ssr_opt):
            om_max = om_sq
            a_rpm = a_sq
            use_omega2_curve = True

    n_blocks = int(flights[-1].block_ids[-1]) + 1
    intervals, draws = _bootstrap_esc(
        flights, n_blocks, td_opt, tu_opt, tdn_opt, asymmetric, gamma_v, fit_voltage, degree,
        u_lo, u_hi, bootstrap, seed,
        use_omega2_curve=use_omega2_curve, om_max_pt=om_max, a_rpm_pt=a_rpm,
    )
    tau_m_eff = 0.5 * (tu_opt + tdn_opt) if asymmetric else tu_opt
    lag_split = False
    if "tau_d" in intervals and "tau_m" in intervals:
        w_d = intervals["tau_d"][1] - intervals["tau_d"][0]
        w_m = intervals["tau_m"][1] - intervals["tau_m"][0]
        lag_split = (w_d < RPM_LAG_SPLIT_MS / 1000.0) and (w_m < RPM_LAG_SPLIT_MS / 1000.0)

    r2_all = 1.0 - ssr_opt / sst
    rms_rad_s = math.sqrt(ssr_opt / max(om_all.size, 1))

    return EscMotorId(
        tau_d=td_opt,
        tau_m=tau_m_eff,
        tau_m_up=tu_opt,
        tau_m_down=tdn_opt,
        asymmetric=asymmetric,
        lag_total=td_opt + tau_m_eff,
        lag_split=lag_split,
        curve_coeffs=tuple(float(c) for c in coef_opt),
        voltage_exp=gamma_v,
        voltage_fitted=fit_voltage,
        v_ref=flights[0].v_ref,
        omega_max_rad_s=om_max,
        a_rpm=a_rpm,
        r2=float(r2_all),
        rms_rad_s=rms_rad_s,
        rms_rpm=rms_rad_s / RPM_TO_RAD_S,
        per_motor_r2=tuple(per_r2),
        per_motor_rms_rpm=tuple(per_rms_rpm),
        per_motor_error_pct=tuple(per_err_pct),
        intervals=intervals,
        bootstrap_draws=draws,
        n_samples=n_total,
        esc_rate_hz=min(f.esc_rate_hz for f in flights),
        esc_topic_rate_hz=max(f.esc_topic_rate_hz for f in flights),
    )


def identify_motor_from_rpm(
    samples: ModelSamples | Sequence[ModelSamples],
    *,
    bootstrap: int = DEFAULT_BOOTSTRAP,
    seed: int = 0,
) -> EscMotorId | None:
    """Identify motor delay, spin-up/spin-down lag, and steady-state ``u -> omega`` curve
    directly from ``ModelSamples.esc_rpm``. Returns ``None`` when ESC RPM is absent or
    insufficient."""
    seq = [samples] if isinstance(samples, ModelSamples) else list(samples)
    flights: list[_EscFlight] = []
    offset = 0
    for s in seq:
        if s.esc_rpm is None:
            continue
        volt = s.voltage
        if volt is None and s.esc_voltage is not None:
            volt = np.nanmean(s.esc_voltage, axis=1)
        ef = _build_esc_flight(
            s.t, s.u, s.esc_rpm, s.stretch, volt, s.esc_rate_hz, s.esc_topic_rate_hz, offset
        )
        if ef is not None:
            flights.append(ef)
            offset = int(ef.block_ids[-1]) + 1
    return _identify_from_flights(flights, bootstrap=bootstrap, seed=seed)


def identify_motor_from_log(
    ctx: AnalysisContext,
    *,
    motor_indices: Sequence[int] | None = None,
    bootstrap: int = DEFAULT_BOOTSTRAP,
    seed: int = 0,
) -> EscMotorId | None:
    """Direct motor identification straight from a log's ``esc_status`` + ``actuator_motors``.

    Works even on flights that fail rigid-body ``model_samples`` gates (such as low-altitude
    flights under 3 m or VTOLs with canted hover rotors).
    """
    log = ctx.log
    ref = topic_map.resolve(log, "motors.output0")
    if ref is None or parse_ref(ref)[1] != "actuator_motors":
        return None
    if motor_indices is None:
        try:
            if ctx.vehicle.vtol_type is not None:
                _, motor_indices, _ = hover_rotor_geometry(log.params, ctx.vehicle_data)
            else:
                geom = rotor_geometry(log.params, ctx.vehicle_data)
                motor_indices = tuple(range(geom.count))
        except GeometryError:
            slots_all = esc_slot_map(log)
            if not slots_all:
                return None
            # For VTOLs whose hover rotors failed cant-angle checks, exclude forward pushers
            # (CA_ROTORi_AX > 0.5) so hover rotors and pushers are not pooled into one curve.
            if ctx.vehicle.vtol_type is not None:
                hover_only = [
                    m for m in sorted(slots_all)
                    if abs(float(log.params.get(f"CA_ROTOR{m}_AX", 0.0))) < 0.5
                ]
                motor_indices = tuple(hover_only) if hover_only else tuple(sorted(slots_all))
            else:
                motor_indices = tuple(sorted(slots_all))
    slots = esc_slot_map(log, motor_indices)
    if len(slots) != len(motor_indices) or not motor_indices:
        return None

    motors = [topic_map.get(log, f"motors.output{m}") for m in motor_indices]
    if any(m is None for m in motors):
        return None
    tm = np.asarray(motors[0].t, dtype=np.float64)
    if len(tm) < 20:
        return None
    thr_mdl_fac = float(log.params.get("THR_MDL_FAC", 0.0))
    um = esc_command(
        np.stack([np.asarray(m.y, dtype=np.float64) for m in motors], axis=1), thr_mdl_fac
    )

    series = [esc_channel_series(log, "esc.rpm", slots[int(m)]) for m in motor_indices]
    if any(s is None for s in series):
        return None
    # Use the first motor's fresh ESC timestamps as the common grid
    t_base = series[0][0]
    t0_all = max(float(tm[0]), *(float(s[0][0]) for s in series))
    t1_all = min(float(tm[-1]), *(float(s[0][-1]) for s in series))
    spans = air(ctx)
    if spans:
        inside = np.zeros(len(t_base), dtype=bool)
        for a, b in spans:
            inside |= (t_base >= a) & (t_base <= b)
        t_sel = t_base[inside & (t_base >= t0_all) & (t_base <= t1_all)]
    else:
        t_sel = t_base[(t_base >= t0_all) & (t_base <= t1_all)]
    if len(t_sel) < MIN_SAMPLES:
        t_sel = t_base[(t_base >= t0_all) & (t_base <= t1_all)]
    if len(t_sel) < MIN_SAMPLES:
        return None

    u_grid = np.stack([np.interp(t_sel, tm, um[:, j]) for j in range(len(motor_indices))], axis=1)
    rpm_grid = np.stack([np.interp(t_sel, s[0], s[1]) for s in series], axis=1)
    volt = None
    bat = topic_map.get(log, "battery.voltage")
    if bat is not None and len(bat.t) >= 2:
        tv, yv = np.asarray(bat.t, dtype=np.float64), np.asarray(bat.y, dtype=np.float64)
        ok_v = np.isfinite(tv) & np.isfinite(yv)
        if int(ok_v.sum()) >= 2:
            volt = np.interp(t_sel, tv[ok_v], yv[ok_v])

    per_rates = [_rate_hz(s[0]) for s in series]
    topic_rate = max(s[2] for s in series)
    stretch = np.zeros(len(t_sel), dtype=np.int64)
    ef = _build_esc_flight(
        t_sel, u_grid, rpm_grid, stretch, volt, min(per_rates), topic_rate, 0
    )
    if ef is None:
        return None
    return _identify_from_flights([ef], bootstrap=bootstrap, seed=seed)
