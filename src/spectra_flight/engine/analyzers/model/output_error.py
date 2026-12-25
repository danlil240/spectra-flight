"""Level-2 nonlinear output-error / multiple-shooting refinement for multicopter dynamics.

Minimizes integrated angular-rate trajectory error over multi-second shooting segments using
recorded actuator commands, reducing reliance on noisy differentiated angular acceleration:

    J(theta) = sum_{s, k} || R^{-1/2} (w_hat_{s,k}(theta) - w_meas_{s,k}) ||^2
               + || P_0^{-1/2} (theta - theta_0) ||^2

Supports:
- Transport delay (tau_d) and symmetric or asymmetric motor lag (tau_m_up, tau_m_down); a
  Level-1 fit with an asymmetric motor is simulated with its up/down lag held, so the refined
  parameters are tuned on the motor the saved model and validation use
- Per-flight, per-axis excitation weights from the Level-1 fit (a flight gated out of an axis
  adds nothing to that axis's residuals; a flight that excites only yaw still refines yaw)
- Rotational effectiveness (eff_x/y/z), damping (damp_x/y/z), speed stability (speed_x/y)
- Optional rigid-body Euler cross-coupling (coupling_x/y/z) via coupled RK2 integration
- Optional Bayesian physical priors (theta_0, P_0) for weakly observable parameters
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import least_squares, nnls

from ...rotors import RotorGeometry
from .fit import (
    BOUNDS,
    CHANNELS,
    ModelFit,
    _interp_delayed,
    _lag_asymmetric,
    _pieces,
    predict,
)
from .samples import ModelSamples

_AXES = ("roll", "pitch", "yaw")
_AXIS_SUFFIX = ("x", "y", "z")
_PREROLL_S = 0.35

# Gated angular-momentum rotor spin-up yaw inertia probe:
#   dr/dt + damp_z * r = eff_z * M_z + yaw_inertia * d(M_spin)/dt + trim_z
# integrated without differentiation via h = r - yaw_inertia * M_spin, M_spin = sum(spin_i * ub_i).
YAW_INERTIA_SEGMENT_S = 2.0
YAW_INERTIA_STRIDE_S = 1.5
YAW_INERTIA_MAX_SEGMENTS = 32
YAW_INERTIA_MIN = 0.02  # rad/s floor (rejects tiny noise artifacts)
YAW_INERTIA_MIN_COST_DROP = 0.08  # require >= 8% reduction in yaw trajectory cost
YAW_INERTIA_MIN_SNR = 2.0  # require k_spin >= 2 * SE (95% above zero)


@dataclass(frozen=True)
class OutputErrorConfig:
    """Configuration for Level-2 multiple-shooting output-error refinement."""

    segment_s: float = 3.0
    stride_s: float = 2.5
    max_segments: int = 24
    max_rate_hz: float | None = 100.0
    include_coupling: bool = False
    include_asymmetric_lag: bool = False
    use_fit_priors: bool = False
    include_yaw_inertia: bool = False
    loss: str = "linear"  # "linear" | "soft_l1" | "huber"
    max_nfev: int = 80


@dataclass(frozen=True)
class OutputErrorResult:
    """Refined parameters, trajectory-level errors, and Gauss-Newton uncertainties."""

    values: dict[str, float]
    trims: list[np.ndarray]
    initial_rate_rms: dict[str, float]
    refined_rate_rms: dict[str, float]
    initial_norm_error: dict[str, float]
    refined_norm_error: dict[str, float]
    cost_before: float
    cost_after: float
    n_segments: int
    nfev: int
    converged: bool
    param_std: dict[str, float]
    # flight index -> shooting segments selected from it
    segments_per_flight: dict[int, int] = field(default_factory=dict)


@dataclass(frozen=True)
class _Segment:
    flight_idx: int
    t: np.ndarray  # (m,) including preroll
    u: np.ndarray  # (m, N) including preroll
    stretch: np.ndarray  # (m,) zeros
    w: np.ndarray  # (m, 3) measured body rates
    v_xy: np.ndarray  # (m, 2) body horizontal air velocity
    v_ratio: np.ndarray | None  # (m,) V / v_ref
    mix_rot: np.ndarray  # (3, N) rows: -y, x, spin
    start_idx: int  # index in segment where scored shooting window begins
    axis_energy: np.ndarray  # (3,) weighted rate variance per axis, for segment selection
    axis_weight: np.ndarray  # (3,) the flight's Level-1 weight of roll, pitch and yaw


_WEIGHT_KEYS = ("x", "y", "yaw")


def _axis_weights(flight_weights: Sequence[Mapping[str, float]], count: int) -> np.ndarray:
    """(count, 3) per-flight weights of roll, pitch and yaw from the Level-1 fit: 1 where the
    fit gave none, and an axis no flight is weighted on counts every flight (as Level 1 does)."""
    out = np.ones((count, 3), dtype=np.float64)
    for fi in range(min(count, len(flight_weights))):
        for ax, key in enumerate(_WEIGHT_KEYS):
            out[fi, ax] = max(float(flight_weights[fi].get(key, 1.0)), 0.0)
    for ax in range(3):
        if not np.any(out[:, ax] > 0.0):
            out[:, ax] = 1.0
    return out


def _select(candidates: list[_Segment], max_segments: int) -> list[_Segment]:
    """The top-excited segments, with each axis given its share: the best `max_segments / 3`
    per axis (by that axis's weighted rate variance) first, then the best overall."""
    if not candidates:
        return []
    energy = np.array([c.axis_energy for c in candidates])  # (n, 3)
    top = np.max(energy, axis=0)
    norm = energy / np.where(top > 0.0, top, 1.0)
    total = norm.sum(axis=1)
    k = max(1, max_segments)
    chosen: list[int] = []
    per_axis = max(1, k // 3)
    for ax in range(3):
        order = [i for i in np.argsort(-norm[:, ax], kind="stable") if norm[i, ax] > 0.0]
        for i in order[:per_axis]:
            if i not in chosen and len(chosen) < k:
                chosen.append(int(i))
    for i in np.argsort(-total, kind="stable"):
        if len(chosen) >= k:
            break
        if int(i) not in chosen:
            chosen.append(int(i))
    return [candidates[i] for i in chosen]


def _decimate_segment(seg: _Segment, step: int) -> _Segment:
    """Decimate a shooting segment by integer factor `step`, aligning `start_idx` onto the
    decimated grid and bin-averaging motor commands over each step (matching `fit.py`'s
    step-averaged ZOH lag discretization so phase lag is preserved)."""
    if step <= 1:
        return seg
    m = len(seg.t)
    offset = seg.start_idx % step
    at = np.arange(offset, m, step, dtype=np.int64)
    new_start = (seg.start_idx - offset) // step
    if len(at) - new_start < 15:
        return seg
    counts = np.diff(np.append(at, m))[:, None]
    u_dec = np.add.reduceat(seg.u, at, axis=0) / counts
    return _Segment(
        flight_idx=seg.flight_idx,
        t=np.ascontiguousarray(seg.t[at]),
        u=np.ascontiguousarray(u_dec),
        stretch=np.zeros(len(at), dtype=np.int64),
        w=np.ascontiguousarray(seg.w[at]),
        v_xy=np.ascontiguousarray(seg.v_xy[at]),
        v_ratio=None if seg.v_ratio is None else np.ascontiguousarray(seg.v_ratio[at]),
        mix_rot=seg.mix_rot,
        start_idx=new_start,
        axis_energy=seg.axis_energy,
        axis_weight=seg.axis_weight,
    )


def _decimation_step(rate_hz: float, max_rate_hz: float | None) -> int:
    """Largest integer stride keeping effective rate at or above `max_rate_hz` (1% jitter)."""
    if max_rate_hz is None or max_rate_hz <= 0.0 or rate_hz <= 0.0:
        return 1
    return max(1, int(1.01 * rate_hz / max_rate_hz))


def _build_segments(
    flights: Sequence[tuple[ModelSamples, RotorGeometry]],
    v_refs: Sequence[float | None],
    cfg: OutputErrorConfig,
    flight_weights: Sequence[Mapping[str, float]] = (),
) -> list[_Segment]:
    """Slice dynamic flights into top-excited multiple-shooting segments with motor preroll.

    `flight_weights` (from a multi-flight Level-1 fit) are applied per axis: a flight gated out
    of every rotational axis is skipped, and segments are chosen so each axis gets its share
    from the flights weighted on it."""
    candidates: list[_Segment] = []
    weights = _axis_weights(flight_weights, len(flights))
    steps = [_decimation_step(float(s.rate_hz), cfg.max_rate_hz) for s, _ in flights]
    for fi, (s, g) in enumerate(flights):
        if not s.dynamic or len(s.t) < 20:
            continue
        aw = weights[fi]
        if not np.any(aw > 0.0):
            continue
        mix_rot = np.vstack([-g.y, g.x, g.spin])
        v_ref = v_refs[fi] if fi < len(v_refs) else None
        if v_ref is None and s.voltage is not None and len(s.voltage):
            v_ref = float(np.median(s.voltage))
        v_ratio_all = (
            np.asarray(s.voltage, dtype=np.float64) / v_ref
            if (s.voltage is not None and v_ref is not None and v_ref > 0.0)
            else None
        )
        v_xy_all = (
            np.asarray(s.v_xy, dtype=np.float64)
            if s.v_xy is not None
            else np.zeros((len(s.t), 2), dtype=np.float64)
        )
        for i0, i1 in _pieces(np.asarray(s.stretch)):
            ts = s.t[i0:i1]
            if len(ts) < 20 or float(ts[-1] - ts[0]) < cfg.segment_s + _PREROLL_S:
                continue
            t_cur = float(ts[0]) + _PREROLL_S
            while t_cur + cfg.segment_s <= float(ts[-1]) + 1e-6:
                k_pre = int(np.searchsorted(ts, t_cur - _PREROLL_S))
                k0 = int(np.searchsorted(ts, t_cur))
                k1 = int(np.searchsorted(ts, t_cur + cfg.segment_s))
                if k1 - k0 >= 15:
                    w_win = s.w[i0 + k0 : i0 + k1]
                    energy = np.var(w_win, axis=0) * aw
                    sl = slice(i0 + k_pre, i0 + k1)
                    candidates.append(
                        _Segment(
                            flight_idx=fi,
                            t=np.asarray(s.t[sl], dtype=np.float64),
                            u=np.asarray(s.u[sl], dtype=np.float64),
                            stretch=np.zeros(k1 - k_pre, dtype=np.int64),
                            w=np.asarray(s.w[sl], dtype=np.float64),
                            v_xy=v_xy_all[sl],
                            v_ratio=None if v_ratio_all is None else v_ratio_all[sl],
                            mix_rot=mix_rot,
                            start_idx=k0 - k_pre,
                            axis_energy=energy,
                            axis_weight=aw.copy(),
                        )
                    )
                t_cur += cfg.stride_s

    if not candidates:
        raise ValueError("no dynamic segments long enough for output-error refinement")
    selected = _select(candidates, cfg.max_segments)
    return [_decimate_segment(seg, steps[seg.flight_idx]) for seg in selected]


def _integrate_decoupled(
    w0: np.ndarray,
    drive: np.ndarray,
    t: np.ndarray,
    damp: np.ndarray,
    *,
    dt_pre: np.ndarray | None = None,
    damp_cache: dict[tuple[int, float], tuple[np.ndarray, np.ndarray] | None] | None = None,
) -> np.ndarray:
    """2nd-order exponential midpoint integration of decoupled 3-axis rate ODE (m, 3)."""
    dt = np.diff(t) if dt_pre is None else dt_pre
    m = len(t)
    out = np.empty((m, 3), dtype=np.float64)
    out[0] = w0
    x_mid = 0.5 * (drive[:-1] + drive[1:])
    for ax in range(3):
        d = float(damp[ax])
        x = x_mid[:, ax]
        if abs(d) < 1e-9:
            out[1:, ax] = float(w0[ax]) + np.cumsum(x * dt)
            continue
        factors: tuple[np.ndarray, np.ndarray] | None
        key = (ax, d)
        if damp_cache is not None and key in damp_cache:
            factors = damp_cache[key]
        else:
            big_d = np.cumsum(d * dt)
            if float(np.max(np.abs(big_d))) < 50.0:
                exp_neg = np.exp(-big_d)
                coeff = ((1.0 - np.exp(-d * dt)) / d) * (1.0 / exp_neg)
                factors = (exp_neg, coeff)
            else:
                factors = None
            if damp_cache is not None:
                if len(damp_cache) >= 24:
                    damp_cache.clear()
                damp_cache[key] = factors
        if factors is not None:
            exp_neg, coeff = factors
            out[1:, ax] = exp_neg * (float(w0[ax]) + np.cumsum(x * coeff))
        else:
            e_arr = np.exp(-d * dt)
            gain = x * (1.0 - e_arr) / d
            wk = float(w0[ax])
            for k in range(m - 1):
                wk = wk * float(e_arr[k]) + float(gain[k])
                out[k + 1, ax] = wk
    return out


def _integrate_yaw_spin(
    r0: float,
    drive: np.ndarray,
    dt: np.ndarray,
    damp: float,
    m_spin: np.ndarray | None = None,
    k_spin: float = 0.0,
) -> np.ndarray:
    """Exact angular-momentum exponential midpoint integration of:
        dr/dt + damp * r = drive + k_spin * d(m_spin)/dt
    via h = r - k_spin * m_spin => dh/dt + damp * h = drive - damp * k_spin * m_spin."""
    m = len(drive)
    if m_spin is not None and k_spin != 0.0:
        h0 = float(r0) - k_spin * float(m_spin[0])
        rhs = drive - damp * k_spin * m_spin
    else:
        h0 = float(r0)
        rhs = drive
    xm = 0.5 * (rhs[:-1] + rhs[1:])
    h = np.empty(m, dtype=np.float64)
    h[0] = h0
    if abs(damp) < 1e-9:
        h[1:] = h0 + np.cumsum(xm * dt)
    else:
        big_d = np.cumsum(damp * dt)
        if float(np.max(np.abs(big_d))) < 50.0:
            exp_neg = np.exp(-big_d)
            coeff = ((1.0 - np.exp(-damp * dt)) / damp) * (1.0 / exp_neg)
            h[1:] = exp_neg * (h0 + np.cumsum(xm * coeff))
        else:
            e_arr = np.exp(-damp * dt)
            gain = xm * (1.0 - e_arr) / damp
            hk = h0
            for k in range(m - 1):
                hk = hk * float(e_arr[k]) + float(gain[k])
                h[k + 1] = hk
    if m_spin is not None and k_spin != 0.0:
        return h + k_spin * m_spin
    return h


def _probe_yaw_inertia(
    flights: Sequence[tuple[ModelSamples, RotorGeometry]],
    initial_fit: ModelFit,
    out_values: Mapping[str, float],
    out_trims: Sequence[np.ndarray],
    held_asym: tuple[float, float] | None,
    cfg: OutputErrorConfig,
    a_val: float,
    c_val: float,
) -> tuple[float, float, float, dict[int, float], dict[str, float]] | None:
    """Gated yaw-only OE probe for rotor spin-up inertial reaction `yaw_inertia` (rad/s).

    Holds `(tau_d, tau_m_up, tau_m_down)` at the joint OE optimum so roll, pitch, thrust, and
    motor lag are untouched. Returns `(eff_z, damp_z, yaw_inertia, trims_z_by_flight, stds)`
    when the inertial term is positive, statistically resolved, and lowers yaw trajectory cost
    by at least `YAW_INERTIA_MIN_COST_DROP`; otherwise None.
    """
    weights = _axis_weights(initial_fit.flight_weights, len(flights))
    steps = [_decimation_step(float(s.rate_hz), cfg.max_rate_hz) for s, _ in flights]

    td = float(out_values.get("tau_d", 0.01))
    if held_asym is not None:
        tu, tdn = held_asym
    elif cfg.include_asymmetric_lag:
        tu = float(out_values.get("tau_m_up", out_values.get("tau_m", 0.03)))
        tdn: float | None = float(out_values.get("tau_m_down", out_values.get("tau_m", 0.03)))
    else:
        tu = float(out_values.get("tau_m", 0.03))
        tdn = None

    raw_cands: list[tuple[float, _Segment]] = []
    for fi, (s, g) in enumerate(flights):
        aw = weights[fi]
        if not s.dynamic or len(s.t) < 20 or aw[2] <= 0.0:
            continue
        mix_rot = np.vstack([-g.y, g.x, g.spin])
        v_ref = initial_fit.v_ref[fi] if fi < len(initial_fit.v_ref) else None
        if v_ref is None and s.voltage is not None and len(s.voltage):
            v_ref = float(np.median(s.voltage))
        v_ratio_all = (
            np.asarray(s.voltage, dtype=np.float64) / v_ref
            if (s.voltage is not None and v_ref is not None and v_ref > 0.0)
            else None
        )
        v_xy_zeros = np.zeros((len(s.t), 2), dtype=np.float64)
        for i0, i1 in _pieces(np.asarray(s.stretch)):
            ts = s.t[i0:i1]
            if len(ts) < 20 or float(ts[-1] - ts[0]) < YAW_INERTIA_SEGMENT_S + _PREROLL_S:
                continue
            t_cur = float(ts[0]) + _PREROLL_S
            while t_cur + YAW_INERTIA_SEGMENT_S <= float(ts[-1]) + 1e-6:
                k_pre = int(np.searchsorted(ts, t_cur - _PREROLL_S))
                k0 = int(np.searchsorted(ts, t_cur))
                k1 = int(np.searchsorted(ts, t_cur + YAW_INERTIA_SEGMENT_S))
                if k1 - k0 >= 15:
                    r_win = s.w[i0 + k0 : i0 + k1, 2]
                    energy_z = float(np.var(r_win)) * float(aw[2])
                    if energy_z > 1e-6:
                        sl = slice(i0 + k_pre, i0 + k1)
                        raw_cands.append(
                            (
                                energy_z,
                                _Segment(
                                    flight_idx=fi,
                                    t=np.asarray(s.t[sl], dtype=np.float64),
                                    u=np.asarray(s.u[sl], dtype=np.float64),
                                    stretch=np.zeros(k1 - k_pre, dtype=np.int64),
                                    w=np.asarray(s.w[sl], dtype=np.float64),
                                    v_xy=v_xy_zeros[sl],
                                    v_ratio=None if v_ratio_all is None else v_ratio_all[sl],
                                    mix_rot=mix_rot,
                                    start_idx=k0 - k_pre,
                                    axis_energy=np.array([0.0, 0.0, energy_z], dtype=np.float64),
                                    axis_weight=aw.copy(),
                                ),
                            )
                        )
                t_cur += YAW_INERTIA_STRIDE_S

    if len(raw_cands) < 4:
        return None
    raw_cands.sort(key=lambda item: -item[0])
    chosen = [
        _decimate_segment(seg, steps[seg.flight_idx])
        for _, seg in raw_cands[:YAW_INERTIA_MAX_SEGMENTS]
    ]

    # Precompute fixed motor signals mz and m_spin = sum(spin_i * ub_i) once for all segments
    seg_data: list[tuple[int, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]] = []
    tot_pts = 0.0
    ref_sq = 0.0
    xs_nnls: list[np.ndarray] = []
    ys_nnls: list[np.ndarray] = []
    for seg in chosen:
        dt_full = np.diff(seg.t)
        if len(dt_full) == 0:
            continue
        even = bool(np.ptp(dt_full) <= 1e-9 * dt_full[0])
        dt0 = float(dt_full[0])
        x = _interp_delayed(seg.u, seg.t, td, even=even, dt0=dt0) if td > 0.0 else seg.u
        ub_sc = _lag_asymmetric(x, seg.t, tu, tdn, dt_pre=dt_full, even_pre=even)[seg.start_idx :]
        f_m = (1.0 - a_val) * ub_sc + a_val * ub_sc * ub_sc
        if seg.v_ratio is not None and c_val != 0.0:
            f_m = f_m * (seg.v_ratio[seg.start_idx :, None] ** c_val)
        spin = seg.mix_rot[2]
        mz_sc = f_m @ spin
        m_spin_sc = ub_sc @ spin
        t_sc = seg.t[seg.start_idx :]
        dt_sc = dt_full[seg.start_idx :]
        r_sc = seg.w[seg.start_idx :, 2]
        wz = float(seg.axis_weight[2])
        tot_pts += wz * len(r_sc)
        diff0 = r_sc - r_sc[0]
        ref_sq += wz * float(np.dot(diff0, diff0))
        seg_data.append((seg.flight_idx, dt_sc, r_sc, mz_sc, m_spin_sc, wz))
        if len(r_sc) >= 10:
            rdot_s = np.gradient(r_sc, t_sc)
            dm_s = np.gradient(m_spin_sc, t_sc)
            x_s = np.column_stack([mz_sc, dm_s, -r_sc])
            xs_nnls.append(x_s - x_s.mean(axis=0, keepdims=True))
            ys_nnls.append(rdot_s - rdot_s.mean())

    if len(seg_data) < 4 or ref_sq <= 1e-6 or tot_pts <= 0.0:
        return None

    r_scale = math.sqrt(max(ref_sq / tot_pts, 1e-4))
    scales = [math.sqrt(wz / tot_pts) / r_scale for _, _, _, _, _, wz in seg_data]
    fids = sorted({fi for fi, *_ in seg_data})
    fmap = {fi: idx for idx, fi in enumerate(fids)}
    n_f = len(fids)

    eff0 = max(float(out_values.get("eff_z", 1.0)), 0.05)
    damp0 = max(float(out_values.get("damp_z", 0.3)), 0.0)
    trims_init = [
        min(
            max(
                float(out_trims[fi][2])
                if fi < len(out_trims) and math.isfinite(out_trims[fi][2])
                else 0.0,
                -19.9,
            ),
            19.9,
        )
        for fi in fids
    ]
    eff_hi = max(5.0 * abs(eff0), 1e3)

    # 1. Baseline yaw-only OE (k_spin = 0) on the same 2 s segments
    x0_base = np.array([min(eff0, eff_hi - 1e-4), min(damp0, 19.9), *trims_init], dtype=np.float64)
    lo_base = np.array([0.0, 0.0, *[-20.0] * n_f], dtype=np.float64)
    hi_base = np.array([eff_hi, 20.0, *[20.0] * n_f], dtype=np.float64)

    def res_base(x: np.ndarray) -> np.ndarray:
        eff_v, damp_v = float(x[0]), float(x[1])
        parts = []
        for (fi, dt_sc, r_sc, mz_sc, _, _), sc in zip(seg_data, scales, strict=True):
            tr = float(x[2 + fmap[fi]])
            rhat = _integrate_yaw_spin(float(r_sc[0]), eff_v * mz_sc + tr, dt_sc, damp_v)
            parts.append((rhat - r_sc) * sc)
        return np.concatenate(parts)

    sol0 = least_squares(
        res_base, x0_base, bounds=(lo_base, hi_base), method="trf", x_scale="jac", max_nfev=60
    )
    c0 = float(sol0.cost)
    if not math.isfinite(c0) or c0 <= 1e-12:
        return None

    # 2. Seed k_spin via NNLS on segment gradients, then run angular-momentum yaw OE
    k_init = 0.1
    e_init = float(sol0.x[0])
    d_init = float(sol0.x[1])
    if xs_nnls:
        b_nnls, _ = nnls(np.vstack(xs_nnls), np.concatenate(ys_nnls))
        if b_nnls[1] > YAW_INERTIA_MIN:
            e_init = min(max(float(b_nnls[0]), 0.05), eff_hi - 1e-4)
            k_init = min(max(float(b_nnls[1]), YAW_INERTIA_MIN), 49.0)
            d_init = min(max(float(b_nnls[2]), 0.0), 19.9)

    x0_spin = np.array([e_init, d_init, k_init, *sol0.x[2:]], dtype=np.float64)
    lo_spin = np.array([0.0, 0.0, 0.0, *[-20.0] * n_f], dtype=np.float64)
    hi_spin = np.array([eff_hi, 20.0, 50.0, *[20.0] * n_f], dtype=np.float64)

    def res_spin(x: np.ndarray) -> np.ndarray:
        eff_v, damp_v, k_v = float(x[0]), float(x[1]), float(x[2])
        parts = []
        for (fi, dt_sc, r_sc, mz_sc, m_spin_sc, _), sc in zip(seg_data, scales, strict=True):
            tr = float(x[3 + fmap[fi]])
            rhat = _integrate_yaw_spin(
                float(r_sc[0]), eff_v * mz_sc + tr, dt_sc, damp_v, m_spin_sc, k_v
            )
            parts.append((rhat - r_sc) * sc)
        return np.concatenate(parts)

    sol1 = least_squares(
        res_spin, x0_spin, bounds=(lo_spin, hi_spin), method="trf", x_scale="jac", max_nfev=80
    )
    if not sol1.success:
        return None
    c1 = float(sol1.cost)
    k_opt = float(sol1.x[2])
    if k_opt < YAW_INERTIA_MIN or c1 > (1.0 - YAW_INERTIA_MIN_COST_DROP) * c0:
        return None

    # Gauss-Newton SE for significance gate
    jac = sol1.jac
    n_res, n_par = jac.shape
    dof = max(n_res - n_par, 1)
    r_opt = sol1.fun
    s2 = float(np.dot(r_opt, r_opt)) / dof
    try:
        cov = np.linalg.pinv(jac.T @ jac) * s2
        se_eff = math.sqrt(max(float(cov[0, 0]), 1e-18))
        se_damp = math.sqrt(max(float(cov[1, 1]), 1e-18))
        se_k = math.sqrt(max(float(cov[2, 2]), 1e-18))
    except np.linalg.LinAlgError:
        return None

    if not math.isfinite(se_k) or k_opt < YAW_INERTIA_MIN_SNR * se_k:
        return None

    trims_out = {fi: float(sol1.x[3 + fmap[fi]]) for fi in fids}
    return (
        float(sol1.x[0]),
        float(sol1.x[1]),
        k_opt,
        trims_out,
        {"eff_z": se_eff, "damp_z": se_damp, "yaw_inertia": se_k},
    )


def _integrate_coupled(
    w0: np.ndarray,
    drive: np.ndarray,
    t: np.ndarray,
    damp: np.ndarray,
    coup: np.ndarray,
    *,
    dt_list: list[float] | None = None,
) -> np.ndarray:
    """RK2 midpoint integration of coupled Euler rotational dynamics (m, 3)."""
    m = len(t)
    dt = np.diff(t).tolist() if dt_list is None else dt_list
    dx, dy, dz = float(damp[0]), float(damp[1]), float(damp[2])
    cx, cy, cz = float(coup[0]), float(coup[1]), float(coup[2])
    u0 = drive[:, 0].tolist()
    u1 = drive[:, 1].tolist()
    u2 = drive[:, 2].tolist()

    px, py, pz = float(w0[0]), float(w0[1]), float(w0[2])
    out = np.empty((m, 3), dtype=np.float64)
    out[0] = (px, py, pz)
    for k in range(m - 1):
        h = dt[k]
        ux, uy, uz = u0[k], u1[k], u2[k]
        # Stage 1
        k1x = ux - dx * px + cx * py * pz
        k1y = uy - dy * py + cy * px * pz
        k1z = uz - dz * pz + cz * px * py
        # Midpoint state
        mx = px + 0.5 * h * k1x
        my = py + 0.5 * h * k1y
        mz = pz + 0.5 * h * k1z
        uxm = 0.5 * (ux + u0[k + 1])
        uym = 0.5 * (uy + u1[k + 1])
        uzm = 0.5 * (uz + u2[k + 1])
        # Stage 2
        k2x = uxm - dx * mx + cx * my * mz
        k2y = uym - dy * my + cy * mx * mz
        k2z = uzm - dz * mz + cz * mx * my
        px += h * k2x
        py += h * k2y
        pz += h * k2z
        # Soft clamp to prevent numerical blow-up during exploratory solver steps
        if abs(px) > 50.0 or abs(py) > 50.0 or abs(pz) > 50.0:
            px = min(max(px, -50.0), 50.0)
            py = min(max(py, -50.0), 50.0)
            pz = min(max(pz, -50.0), 50.0)
        out[k + 1, 0] = px
        out[k + 1, 1] = py
        out[k + 1, 2] = pz
    return out


def refine_output_error(
    flights: Sequence[tuple[ModelSamples, RotorGeometry]],
    initial_fit: ModelFit,
    *,
    priors: Mapping[str, tuple[float, float]] | None = None,
    config: OutputErrorConfig | None = None,
) -> OutputErrorResult:
    """Refine rotational and motor parameters by minimizing integrated angular-rate trajectory
    error over multiple-shooting segments, optionally regularized by physical priors."""
    cfg = config or OutputErrorConfig()
    segments = _build_segments(flights, initial_fit.v_ref, cfg, initial_fit.flight_weights)
    prior_map = dict(priors or {})
    if cfg.use_fit_priors:
        # Automatically anchor well-identified Level-1 effectiveness & lag using bootstrap SEs
        # so trajectory integration refines damping/speed/lag without attenuating effectiveness.
        for k, min_rel in (
            ("eff_x", 0.08),
            ("eff_y", 0.08),
            ("eff_z", 0.12),
            ("tau_d", 0.0),
            ("tau_m", 0.0),
        ):
            if k in prior_map:
                continue
            v = float(initial_fit.values.get(k, math.nan))
            lo, hi = initial_fit.intervals.get(k, (math.nan, math.nan))
            if not math.isfinite(v):
                continue
            se = (
                (hi - lo) / (2.0 * 1.645)
                if (math.isfinite(lo) and math.isfinite(hi) and hi > lo)
                else 0.0
            )
            floor = 0.008 if k in ("tau_d", "tau_m") else max(min_rel * abs(v), 1e-3)
            prior_map[k] = (v, max(se, floor))

    vals0 = dict(initial_fit.values)
    trims0 = [
        (np.array(tr, dtype=np.float64) if np.all(np.isfinite(tr)) else np.zeros(3))
        for tr in initial_fit.trims
    ]
    while len(trims0) < len(flights):
        trims0.append(np.zeros(3))

    a_val = float(vals0.get("a", 0.0))
    a_val = a_val if math.isfinite(a_val) else float(flights[0][0].thr_mdl_fac)
    c_val = float(vals0.get("c", 0.0))
    c_val = c_val if math.isfinite(c_val) else 0.0

    # Determine active parameter vector to optimize
    names: list[str] = []
    theta0: list[float] = []
    lo_b: list[float] = []
    hi_b: list[float] = []

    def add_param(name: str, init: float, lo: float, hi: float) -> None:
        v = float(init) if math.isfinite(init) else 0.5 * (lo + hi)
        v = min(max(v, lo + 1e-6), hi - 1e-6)
        names.append(name)
        theta0.append(v)
        lo_b.append(lo)
        hi_b.append(hi)

    # Motor delay & lag. A Level-1 asymmetric motor is held (its up/down lag simulated as
    # identified) unless include_asymmetric_lag refines it: the motor the saved model and
    # validation use is the one the other parameters are tuned on.
    td0 = float(vals0.get("tau_d", 0.01))
    tm0 = float(vals0.get("tau_m", 0.03))
    held_asym = (
        None if cfg.include_asymmetric_lag or not initial_fit.motor_asymmetric
        or initial_fit.tau_m_up is None or initial_fit.tau_m_down is None
        else (float(initial_fit.tau_m_up), float(initial_fit.tau_m_down))
    )
    add_param("tau_d", td0, BOUNDS["tau_d"][0], BOUNDS["tau_d"][1])
    if held_asym is not None:
        pass
    elif cfg.include_asymmetric_lag:
        tu0 = initial_fit.tau_m_up if initial_fit.tau_m_up is not None else tm0
        tdn0 = initial_fit.tau_m_down if initial_fit.tau_m_down is not None else tm0
        add_param("tau_m_up", tu0, BOUNDS["tau_m"][0], BOUNDS["tau_m"][1])
        add_param("tau_m_down", tdn0, BOUNDS["tau_m"][0], BOUNDS["tau_m"][1])
    else:
        add_param("tau_m", tm0, BOUNDS["tau_m"][0], BOUNDS["tau_m"][1])

    # Rotational effectiveness & damping
    for ax in _AXIS_SUFFIX:
        eff_k = f"eff_{ax}"
        damp_k = f"damp_{ax}"
        e0 = float(vals0.get(eff_k, 10.0))
        d0 = float(vals0.get(damp_k, 0.5))
        if eff_k in prior_map and not math.isfinite(e0):
            e0 = prior_map[eff_k][0]
        if damp_k in prior_map and not math.isfinite(d0):
            d0 = prior_map[damp_k][0]
        add_param(eff_k, max(e0, 0.1), 0.0, max(5.0 * abs(e0), 1e4))
        add_param(damp_k, max(d0, 0.0), -2.0, 20.0)

    # Speed stability when active in initial fit
    active_speed = [
        ax for ax in ("x", "y")
        if f"speed_{ax}" not in initial_fit.held
        and math.isfinite(float(vals0.get(f"speed_{ax}", math.nan)))
        and abs(float(vals0.get(f"speed_{ax}", 0.0))) > 0.0
    ]
    for ax in active_speed:
        add_param(f"speed_{ax}", float(vals0[f"speed_{ax}"]), -10.0, 10.0)

    # Cross-axis speed stability (held at Level-1 estimate when active)
    sx_vx = (
        float(initial_fit.speed_x_vx)
        if initial_fit.speed_x_vx is not None and math.isfinite(initial_fit.speed_x_vx)
        else 0.0
    )
    sy_vy = (
        float(initial_fit.speed_y_vy)
        if initial_fit.speed_y_vy is not None and math.isfinite(initial_fit.speed_y_vy)
        else 0.0
    )

    # Optional rigid-body Euler cross-coupling
    if cfg.include_coupling:
        for ax in _AXIS_SUFFIX:
            ck = f"coupling_{ax}"
            c0 = float(vals0.get(ck, 0.0))
            add_param(ck, c0 if math.isfinite(c0) else 0.0, -1.0, 1.0)

    # Per-flight rotational trims: only optimize axes where the flight has non-zero Level-1 weight
    # (otherwise an unexcited gated-out axis has zero gradient and can drift arbitrarily).
    seg_flights = sorted({seg.flight_idx for seg in segments})
    flight_axis_active: dict[int, np.ndarray] = {}
    for seg in segments:
        if seg.flight_idx not in flight_axis_active:
            flight_axis_active[seg.flight_idx] = seg.axis_weight > 0.0
        else:
            flight_axis_active[seg.flight_idx] |= seg.axis_weight > 0.0
    for fi in seg_flights:
        for ax_i, ax in enumerate(_AXIS_SUFFIX):
            if flight_axis_active[fi][ax_i]:
                add_param(f"trim_{fi}_{ax}", float(trims0[fi][ax_i]), -20.0, 20.0)

    idx_of = {name: i for i, name in enumerate(names)}

    # Normalize each axis by its rate signal spread across the scored segments, each segment's
    # points counted with its flight's weight on that axis
    axis_ref_sq = np.zeros(3, dtype=np.float64)
    axis_pts = np.zeros(3, dtype=np.float64)
    for seg in segments:
        w_sc = seg.w[seg.start_idx :]
        axis_pts += seg.axis_weight * len(w_sc)
        diff0 = w_sc - w_sc[0]
        axis_ref_sq += seg.axis_weight * np.sum(diff0 * diff0, axis=0)
    axis_scale = np.sqrt(np.maximum(axis_ref_sq / np.maximum(axis_pts, 1.0), 1e-4))
    # per segment, per axis: sqrt(weight / points) / scale, so with all weights 1 each axis's
    # cost is its mean squared normalised error, as before
    col_scale = [
        np.sqrt(seg.axis_weight / np.maximum(axis_pts, 1.0)) / axis_scale for seg in segments
    ]

    # Prior residual scaling: keep prior term well-scaled relative to total data weight
    prior_entries = [
        (idx_of[k], float(mu), max(float(sd), 1e-6))
        for k, (mu, sd) in prior_map.items()
        if k in idx_of and math.isfinite(mu) and math.isfinite(sd) and sd > 0.0
    ]

    # Precompute invariant per-segment metadata outside the solver loop
    @dataclass(frozen=True)
    class _PrepSegment:
        t: np.ndarray
        u: np.ndarray
        dt_full: np.ndarray
        even: bool
        dt0: float
        k0: int
        mix_rot_T: np.ndarray
        v_scale_sc: np.ndarray | None
        t_sc: np.ndarray
        dt_sc: np.ndarray
        dt_sc_list: list[float] | None
        w_sc: np.ndarray
        v_xy_sc: np.ndarray
        scale: np.ndarray
        axis_weight: np.ndarray
        trim_idx: tuple[int | None, int | None, int | None]
        trim_fallback: tuple[float, float, float]
        res_start: int
        res_end: int
        damp_cache: dict[tuple[int, float], tuple[np.ndarray, np.ndarray] | None]

    prep: list[_PrepSegment] = []
    res_offset = 0
    for seg, scale in zip(segments, col_scale, strict=True):
        dt_full = np.diff(seg.t)
        even = bool(len(dt_full) > 0 and np.ptp(dt_full) <= 1e-9 * dt_full[0])
        dt0 = float(dt_full[0]) if len(dt_full) > 0 else 0.0
        k0 = seg.start_idx
        t_sc = seg.t[k0:]
        dt_sc = dt_full[k0:]
        w_sc = seg.w[k0:]
        v_scale_sc = (
            seg.v_ratio[k0:, None] ** c_val
            if (seg.v_ratio is not None and c_val != 0.0)
            else None
        )
        n_seg_res = w_sc.size
        t_indices = (
            idx_of.get(f"trim_{seg.flight_idx}_x"),
            idx_of.get(f"trim_{seg.flight_idx}_y"),
            idx_of.get(f"trim_{seg.flight_idx}_z"),
        )
        t_fb = (
            float(trims0[seg.flight_idx][0]),
            float(trims0[seg.flight_idx][1]),
            float(trims0[seg.flight_idx][2]),
        )
        prep.append(
            _PrepSegment(
                t=seg.t,
                u=seg.u,
                dt_full=dt_full,
                even=even,
                dt0=dt0,
                k0=k0,
                mix_rot_T=np.ascontiguousarray(seg.mix_rot.T),
                v_scale_sc=v_scale_sc,
                t_sc=t_sc,
                dt_sc=dt_sc,
                dt_sc_list=dt_sc.tolist() if cfg.include_coupling else None,
                w_sc=w_sc,
                v_xy_sc=seg.v_xy[k0:],
                scale=scale,
                axis_weight=seg.axis_weight,
                trim_idx=t_indices,
                trim_fallback=t_fb,
                res_start=res_offset,
                res_end=res_offset + n_seg_res,
                damp_cache={},
            )
        )
        res_offset += n_seg_res

    total_res_len = res_offset + len(prior_entries)
    i_td = idx_of["tau_d"]
    i_tu = idx_of.get("tau_m_up") if cfg.include_asymmetric_lag else idx_of.get("tau_m")
    i_tdn = idx_of.get("tau_m_down") if cfg.include_asymmetric_lag else None
    i_eff = (idx_of["eff_x"], idx_of["eff_y"], idx_of["eff_z"])
    i_damp = (idx_of["damp_x"], idx_of["damp_y"], idx_of["damp_z"])
    i_sx = idx_of.get("speed_x")
    i_sy = idx_of.get("speed_y")
    i_coup = (
        (idx_of["coupling_x"], idx_of["coupling_y"], idx_of["coupling_z"])
        if cfg.include_coupling
        else None
    )

    # Cache (tau_d, tau_m_up, tau_m_down) -> per-segment scored torque arrays so Jacobian FD
    # perturbations of non-motor parameters (eff, damp, speed, coupling, trims) reuse torques.
    motor_cache: dict[tuple[float, float, float | None], list[np.ndarray]] = {}

    def simulate_errors(theta: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        td = float(theta[i_td])
        if held_asym is not None:
            tu, tdn = held_asym
        elif cfg.include_asymmetric_lag:
            assert i_tu is not None and i_tdn is not None
            tu = float(theta[i_tu])
            tdn: float | None = float(theta[i_tdn])
        else:
            assert i_tu is not None
            tu = float(theta[i_tu])
            tdn = None

        motor_key = (td, tu, tdn)
        cached_torques = motor_cache.get(motor_key)
        if cached_torques is None:
            cached_torques = []
            for p in prep:
                x = (
                    _interp_delayed(p.u, p.t, td, even=p.even, dt0=p.dt0)
                    if td > 0.0
                    else p.u
                )
                ub_sc = _lag_asymmetric(
                    x, p.t, tu, tdn, dt_pre=p.dt_full, even_pre=p.even
                )[p.k0 :]
                f_m = (1.0 - a_val) * ub_sc + a_val * ub_sc * ub_sc
                if p.v_scale_sc is not None:
                    f_m = f_m * p.v_scale_sc
                cached_torques.append(f_m @ p.mix_rot_T)
            if len(motor_cache) >= 4:
                motor_cache.clear()
            motor_cache[motor_key] = cached_torques

        eff = np.array(
            [theta[i_eff[0]], theta[i_eff[1]], theta[i_eff[2]]], dtype=np.float64
        )
        damp = np.array(
            [theta[i_damp[0]], theta[i_damp[1]], theta[i_damp[2]]], dtype=np.float64
        )
        sx = float(theta[i_sx]) if i_sx is not None else 0.0
        sy = float(theta[i_sy]) if i_sy is not None else 0.0
        coup = (
            np.array(
                [theta[i_coup[0]], theta[i_coup[1]], theta[i_coup[2]]], dtype=np.float64
            )
            if i_coup is not None
            else None
        )

        out_res = np.empty(total_res_len, dtype=np.float64)
        raw_sq = np.zeros(3, dtype=np.float64)
        for p, torques in zip(prep, cached_torques, strict=True):
            ti0, ti1, ti2 = p.trim_idx
            fb0, fb1, fb2 = p.trim_fallback
            drive = torques * eff
            drive[:, 0] += float(theta[ti0]) if ti0 is not None else fb0
            drive[:, 1] += float(theta[ti1]) if ti1 is not None else fb1
            drive[:, 2] += float(theta[ti2]) if ti2 is not None else fb2
            if sx != 0.0:
                drive[:, 0] += sx * p.v_xy_sc[:, 1]
            if sx_vx != 0.0:
                drive[:, 0] += sx_vx * p.v_xy_sc[:, 0]
            if sy != 0.0:
                drive[:, 1] += sy * p.v_xy_sc[:, 0]
            if sy_vy != 0.0:
                drive[:, 1] += sy_vy * p.v_xy_sc[:, 1]

            if coup is not None:
                w_hat = _integrate_coupled(
                    p.w_sc[0], drive, p.t_sc, damp, coup, dt_list=p.dt_sc_list
                )
            else:
                w_hat = _integrate_decoupled(
                    p.w_sc[0],
                    drive,
                    p.t_sc,
                    damp,
                    dt_pre=p.dt_sc,
                    damp_cache=p.damp_cache,
                )
            err = w_hat - p.w_sc
            raw_sq += p.axis_weight * np.sum(err * err, axis=0)
            out_res[p.res_start : p.res_end] = (err * p.scale).ravel()

        if prior_entries:
            for j, (idx, mu, sd) in enumerate(prior_entries):
                out_res[res_offset + j] = (float(theta[idx]) - mu) / sd

        return out_res, raw_sq

    x0 = np.array(theta0, dtype=np.float64)
    r0, sq0 = simulate_errors(x0)
    cost0 = float(0.5 * np.dot(r0, r0))

    sol = least_squares(
        lambda x: simulate_errors(x)[0],
        x0,
        bounds=(np.array(lo_b, dtype=np.float64), np.array(hi_b, dtype=np.float64)),
        method="trf",
        loss=cfg.loss,
        max_nfev=cfg.max_nfev,
        x_scale="jac",
    )

    x_opt = sol.x
    r1, sq1 = simulate_errors(x_opt)
    cost1 = float(0.5 * np.dot(r1, r1))

    # Gauss-Newton posterior standard errors from Jacobian at optimum
    param_std: dict[str, float] = {}
    jac = sol.jac
    n_res, n_par = jac.shape
    dof = max(n_res - n_par, 1)
    s2 = float(np.dot(r1, r1)) / dof
    jtj = jac.T @ jac
    try:
        cov = np.linalg.pinv(jtj) * s2
        for name, i in idx_of.items():
            if not name.startswith("trim_"):
                param_std[name] = math.sqrt(max(float(cov[i, i]), 1e-18))
    except np.linalg.LinAlgError:
        for name in idx_of:
            if not name.startswith("trim_"):
                param_std[name] = math.nan

    # Assemble refined values & trims
    out_values = dict(vals0)
    for name, i in idx_of.items():
        if not name.startswith("trim_"):
            out_values[name] = float(x_opt[i])
    if held_asym is not None:
        out_values["tau_m_up"], out_values["tau_m_down"] = held_asym
    if held_asym is not None or cfg.include_asymmetric_lag:
        out_values["tau_m"] = 0.5 * (out_values["tau_m_up"] + out_values["tau_m_down"])
    out_values["lag_total"] = out_values["tau_d"] + out_values["tau_m"]

    out_trims = [t.copy() for t in trims0]
    for fi in seg_flights:
        out_trims[fi] = np.array(
            [
                float(x_opt[idx_of[f"trim_{fi}_{ax}"]])
                if f"trim_{fi}_{ax}" in idx_of
                else float(trims0[fi][ax_i])
                for ax_i, ax in enumerate(_AXIS_SUFFIX)
            ],
            dtype=np.float64,
        )

    # Optional gated yaw-only probe for rotor spin-up inertial reaction (yaw_inertia)
    if cfg.include_yaw_inertia and not cfg.include_coupling and sol.success and cost1 < cost0:
        yi_res = _probe_yaw_inertia(
            flights, initial_fit, out_values, out_trims, held_asym, cfg, a_val, c_val
        )
        if yi_res is not None:
            eff_z_yi, damp_z_yi, k_spin_yi, trims_z_yi, stds_yi = yi_res
            out_values["eff_z"] = eff_z_yi
            out_values["damp_z"] = damp_z_yi
            out_values["yaw_inertia"] = k_spin_yi
            param_std.update(stds_yi)
            for fi, tr_z in trims_z_yi.items():
                if fi < len(out_trims):
                    out_trims[fi][2] = tr_z

    init_rms = {
        ax: math.sqrt(float(sq0[i]) / max(float(axis_pts[i]), 1.0))
        for i, ax in enumerate(_AXES)
    }
    ref_rms = {
        ax: math.sqrt(float(sq1[i]) / max(float(axis_pts[i]), 1.0))
        for i, ax in enumerate(_AXES)
    }
    init_norm = {
        ax: math.sqrt(float(sq0[i]) / max(float(axis_ref_sq[i]), 1e-12))
        for i, ax in enumerate(_AXES)
    }
    ref_norm = {
        ax: math.sqrt(float(sq1[i]) / max(float(axis_ref_sq[i]), 1e-12))
        for i, ax in enumerate(_AXES)
    }

    return OutputErrorResult(
        values=out_values,
        trims=out_trims,
        initial_rate_rms=init_rms,
        refined_rate_rms=ref_rms,
        initial_norm_error=init_norm,
        refined_norm_error=ref_norm,
        cost_before=cost0,
        cost_after=cost1,
        n_segments=len(segments),
        nfev=int(sol.nfev),
        converged=bool(sol.success),
        param_std=param_std,
        segments_per_flight={fi: sum(1 for seg in segments if seg.flight_idx == fi)
                             for fi in seg_flights},
    )


# --- taking a refinement into a ModelFit ---------------------------------------------------

_Z90 = 1.645  # half-width of a 90 % normal interval in standard errors
_REFINED_NOTE = ("the output-error refinement moved it outside the Level-1 interval (Level-1 "
                 "estimate {old:.4g}): the two estimates disagree")
# Maximum allowed drop in a previously valid rotational channel's acceleration R² before
# per-axis OE damping is pulled back toward Level-1 to prevent open-loop drift over-damping.
MAX_OE_R2_DROP = 0.05


def _refined_interval(key: str, new: float, old: float, interval: tuple[float, float],
                      std: float) -> tuple[float, float]:
    """The refined value's interval: the Level-1 interval's half-widths (or the refinement's
    Gauss-Newton 90 % half-width, the wider) about the refined value. It is not widened to hold
    the Level-1 estimate: the refinement is there to correct that estimate's bias, and an
    interval reaching back to it grows past grade C exactly when the correction is largest (the
    note says so instead). A Level-1 interval of no width (no bootstrap) stays one: no interval
    is made up from the refinement's Gauss-Newton s.e. alone, which its autocorrelated residuals
    make too small."""
    lo, hi = interval
    if not (math.isfinite(lo) and math.isfinite(hi)) or hi <= lo or not math.isfinite(old):
        return (new, new)
    gn = _Z90 * std if math.isfinite(std) else 0.0
    out_lo = new - max(old - lo, gn)
    out_hi = new + max(hi - old, gn)
    if key in BOUNDS:
        out_lo, out_hi = max(out_lo, BOUNDS[key][0]), min(out_hi, BOUNDS[key][1])
    return (out_lo, out_hi)


def _fit_quality(fit: ModelFit, values: Mapping[str, float], trims: Sequence[np.ndarray],
                 tau_d_per_flight: Sequence[float] | None,
                 flights: Sequence[tuple[ModelSamples, RotorGeometry]]
                 ) -> tuple[dict[str, float], dict[str, float], dict]:
    """R^2 and residual RMS per channel over all flights, as Level 1 defines them (weighted by
    the flights' channel weights; the total about the pooled mean), and the first flight's
    curves, at `values`."""
    weights = fit.flight_weights
    sums: dict[str, list[float]] = {ch: [0.0, 0.0, 0.0, 0.0] for ch in CHANNELS}  # ssr y yy n
    curves: dict = {}
    for fi, (s, g) in enumerate(flights):
        given = dict(values)
        if tau_d_per_flight is not None and fi < len(tau_d_per_flight):
            given["tau_d"] = float(tau_d_per_flight[fi])
        trim = trims[fi] if fi < len(trims) else None
        trim = None if trim is None or not np.all(np.isfinite(trim)) else list(trim)
        v_ref = fit.v_ref[fi] if fi < len(fit.v_ref) else None
        try:
            p = predict(s, g, given, trim=trim, v_ref=v_ref, fit_rate_hz=fit.fit_rate_hz)
        except ValueError:
            continue
        if fi == 0:
            curves = {ch: (p.t, p.measured[ch], p.predicted[ch]) for ch in p.measured}
        for ch in p.measured:
            w = float(weights[fi].get(ch, 1.0)) if fi < len(weights) else 1.0
            y, err = p.measured[ch], p.measured[ch] - p.predicted[ch]
            acc = sums[ch]
            acc[0] += w * float(np.dot(err, err))
            acc[1] += w * float(np.sum(y))
            acc[2] += w * float(np.dot(y, y))
            acc[3] += w * len(y)
    r2 = dict(fit.r2)
    rms = dict(fit.residual_rms)
    for ch, (ssr, sy, syy, n) in sums.items():
        if n <= 0.0:
            continue
        sst = syy - sy * sy / n
        r2[ch] = 1.0 - ssr / sst if sst > 0.0 else math.nan
        rms[ch] = math.sqrt(max(ssr, 0.0) / n)
    return r2, rms, curves


def apply_refinement(
    fit: ModelFit,
    oe: OutputErrorResult,
    flights: Sequence[tuple[ModelSamples, RotorGeometry]],
) -> tuple[ModelFit, list[str]]:
    """The Level-1 fit with an output-error refinement taken in, and the warnings: the fit
    unchanged when the solver did not converge or the refinement did not lower its cost.

    What follows the refined values: their intervals (_refined_interval) and notes, the
    bootstrap draws (shifted by the refinement), the trims, R^2, residual RMS and curves
    (recomputed at the refined values), per-flight delays (shifted with tau_d), the
    asymmetric motor's up/down lag, and AT_BOUND (dropped where the value moved)."""
    if not oe.converged:
        return fit, [f"output-error refinement not used: the solver did not converge in "
                     f"{oe.nfev} evaluations (the Level-1 fit is kept)"]
    if not oe.cost_after < oe.cost_before:
        return fit, ["output-error refinement not used: it did not lower the trajectory cost "
                     "(the Level-1 fit is kept)"]

    old = fit.values
    values = {k: (float(oe.values[k]) if k in oe.values else v) for k, v in old.items()}
    refined = [k for k in oe.param_std if k in old]
    tau_m_up, tau_m_down = fit.tau_m_up, fit.tau_m_down
    if fit.motor_asymmetric and "tau_m_up" in oe.values and "tau_m_down" in oe.values:
        tau_m_up, tau_m_down = float(oe.values["tau_m_up"]), float(oe.values["tau_m_down"])
        values["tau_m"] = 0.5 * (tau_m_up + tau_m_down)
    if math.isfinite(values.get("tau_d", math.nan)) and math.isfinite(values.get("tau_m",
                                                                                  math.nan)):
        values["lag_total"] = values["tau_d"] + values["tau_m"]

    std = dict(oe.param_std)
    if "tau_d" in refined or "tau_m" in refined:
        refined.append("lag_total")
        std["lag_total"] = math.sqrt(std.get("tau_d", 0.0) ** 2 + std.get("tau_m", 0.0) ** 2)

    intervals = dict(fit.intervals)
    notes = dict(fit.notes)
    draws = dict(fit.bootstrap_draws)
    at_bound = dict(fit.at_bound)
    for key in refined:
        new, before = values[key], old[key]
        lo1, hi1 = fit.intervals.get(key, (math.nan, math.nan))
        intervals[key] = _refined_interval(key, new, before, (lo1, hi1), std.get(key, math.nan))
        if new != before:
            if hi1 > lo1 and not lo1 <= new <= hi1:  # a disagreement worth a grade C
                note = _REFINED_NOTE.format(old=before)
                notes[key] = f"{notes[key]}; {note}" if key in notes else note
            if key in draws:
                draws[key] = np.asarray(draws[key], dtype=np.float64) + (new - before)
            at_bound.pop(key, None)

    trims = [
        np.asarray(fit.trims[fi], dtype=np.float64)
        if fi < len(fit.trims) and not np.any(np.isfinite(fit.trims[fi]))
        else np.asarray(oe.trims[fi], dtype=np.float64)
        for fi in range(len(oe.trims))
    ]
    tau_d_per_flight = fit.tau_d_per_flight
    if tau_d_per_flight is not None:
        shift = values["tau_d"] - old["tau_d"]
        tau_d_per_flight = [float(td) + shift for td in tau_d_per_flight]

    predict_values = dict(values)
    if fit.motor_asymmetric and tau_m_up is not None and tau_m_down is not None:
        predict_values["tau_m_up"], predict_values["tau_m_down"] = tau_m_up, tau_m_down
    if fit.speed_x_vx is not None:
        predict_values["speed_x_vx"] = fit.speed_x_vx
    if fit.speed_y_vy is not None:
        predict_values["speed_y_vy"] = fit.speed_y_vy
    yaw_inertia: float | None = None
    yaw_inertia_interval: tuple[float, float] | None = None
    yi_raw = oe.values.get("yaw_inertia", math.nan)
    if math.isfinite(yi_raw) and yi_raw > 0.0:
        yaw_inertia = float(yi_raw)
        predict_values["yaw_inertia"] = yaw_inertia
        se_yi = float(oe.param_std.get("yaw_inertia", math.nan))
        if math.isfinite(se_yi) and se_yi > 0.0:
            yaw_inertia_interval = (
                max(0.0, yaw_inertia - _Z90 * se_yi),
                yaw_inertia + _Z90 * se_yi,
            )
        else:
            yaw_inertia_interval = (yaw_inertia, yaw_inertia)
    r2, rms, curves = _fit_quality(fit, predict_values, trims, tau_d_per_flight, flights)

    # Guard against over-damping collapse on quiet/weakly-excited logs: OE can lower integrated
    # rate RMS toward ||0 - w|| by pushing damping to its upper bound, which destroys acceleration
    # R^2. Reject the refinement whenever a previously valid rotational channel drops below the
    # minimum gradeable R^2 threshold.
    from .grade import GRADE_C_MIN_R2_ROTATIONAL

    degraded = [
        ch
        for ch in ("x", "y", "yaw")
        if math.isfinite(fit.r2.get(ch, math.nan))
        and fit.r2[ch] >= GRADE_C_MIN_R2_ROTATIONAL
        and (
            not math.isfinite(r2.get(ch, math.nan))
            or r2[ch] < GRADE_C_MIN_R2_ROTATIONAL
        )
    ]
    if degraded:
        names = ", ".join(degraded)
        return fit, [
            f"output-error refinement not used: it degraded rotational R² on {names} "
            f"below {GRADE_C_MIN_R2_ROTATIONAL:.2f} (the Level-1 fit is kept)"
        ]

    # Per-axis over-damping guard: on outdoor/noisy flights with slow wind or trim drift,
    # 3 s open-loop shooting can suppress drift by inflating rotational damping (e.g. 3-4 1/s),
    # degrading physical acceleration R² (e.g. 0.80 -> 0.54) while healthy fits stay within
    # ~0.002. When a valid rotational channel stays above the hard floor (>= 0.15) yet drops
    # more than MAX_OE_R2_DROP AND OE increased its damping, bisect that axis's refined
    # parameters back toward Level-1 (with non-negative damping floor) to the largest step
    # that keeps R² within MAX_OE_R2_DROP.
    capped_warnings: list[str] = []
    capped_any = False
    for ax_i, (ch, ax_s) in enumerate((("x", "x"), ("y", "y"), ("yaw", "z"))):
        r2_0 = fit.r2.get(ch, math.nan)
        r2_1 = r2.get(ch, math.nan)
        dk = f"damp_{ax_s}"
        d_old = float(old.get(dk, 0.0))
        d_floor = max(d_old, 0.0) if math.isfinite(d_old) else 0.0
        d_new = float(values.get(dk, math.nan))
        if not (
            math.isfinite(r2_0)
            and r2_0 >= GRADE_C_MIN_R2_ROTATIONAL
            and math.isfinite(r2_1)
            and r2_1 < r2_0 - MAX_OE_R2_DROP
            and math.isfinite(d_new)
            and d_new > d_floor + 1e-4
        ):
            continue
        target_r2 = r2_0 - MAX_OE_R2_DROP
        ek = f"eff_{ax_s}"
        sk = f"speed_{ax_s}" if ax_s in ("x", "y") and f"speed_{ax_s}" in refined else None
        e_old = float(old.get(ek, values[ek]))
        e_new = float(values[ek])
        s_old = float(old.get(sk, 0.0)) if sk is not None else 0.0
        s_new = float(values[sk]) if sk is not None else 0.0
        tr_old = [
            float(fit.trims[fi][ax_i])
            if fi < len(fit.trims) and math.isfinite(fit.trims[fi][ax_i])
            else float(trims[fi][ax_i])
            for fi in range(len(trims))
        ]
        tr_new = [float(trims[fi][ax_i]) for fi in range(len(trims))]

        def _eval_alpha(
            alpha: float,
            *,
            _ch: str = ch,
            _ax_i: int = ax_i,
            _dk: str = dk,
            _ek: str = ek,
            _sk: str | None = sk,
            _d_floor: float = d_floor,
            _d_new: float = d_new,
            _e_old: float = e_old,
            _e_new: float = e_new,
            _s_old: float = s_old,
            _s_new: float = s_new,
            _tr_old: list[float] = tr_old,
            _tr_new: list[float] = tr_new,
            _trims: list[np.ndarray] = trims,
        ) -> tuple[float, dict[str, float], list[np.ndarray]]:
            pv = dict(predict_values)
            pv[_dk] = _d_floor + alpha * (_d_new - _d_floor)
            pv[_ek] = _e_old + alpha * (_e_new - _e_old)
            if _sk is not None:
                pv[_sk] = _s_old + alpha * (_s_new - _s_old)
            tr_try = [t.copy() for t in _trims]
            for fi in range(len(tr_try)):
                if math.isfinite(_tr_old[fi]) and math.isfinite(_tr_new[fi]):
                    tr_try[fi][_ax_i] = _tr_old[fi] + alpha * (_tr_new[fi] - _tr_old[fi])
            r2_try, _, _ = _fit_quality(fit, pv, tr_try, tau_d_per_flight, flights)
            return float(r2_try.get(_ch, math.nan)), pv, tr_try

        r2_zero, _, _ = _eval_alpha(0.0)
        if not (math.isfinite(r2_zero) and r2_zero > r2_1):
            continue
        lo_a, hi_a = 0.0, 1.0
        if r2_zero >= target_r2:
            for _ in range(8):
                mid = 0.5 * (lo_a + hi_a)
                r2_m, _, _ = _eval_alpha(mid)
                if math.isfinite(r2_m) and r2_m >= target_r2:
                    lo_a = mid
                else:
                    hi_a = mid
            best_a = lo_a
        else:
            best_a = 0.0

        r2_best, pv_best, tr_best = _eval_alpha(best_a)
        for k_adj in (dk, ek, *(() if sk is None else (sk,))):
            values[k_adj] = pv_best[k_adj]
            predict_values[k_adj] = pv_best[k_adj]
            before = old[k_adj]
            lo1, hi1 = fit.intervals.get(k_adj, (math.nan, math.nan))
            intervals[k_adj] = _refined_interval(
                k_adj, values[k_adj], before, (lo1, hi1), std.get(k_adj, math.nan)
            )
            base_note = fit.notes.get(k_adj)
            if values[k_adj] != before and hi1 > lo1 and not lo1 <= values[k_adj] <= hi1:
                note = _REFINED_NOTE.format(old=before)
                notes[k_adj] = f"{base_note}; {note}" if base_note else note
            elif base_note is not None:
                notes[k_adj] = base_note
            else:
                notes.pop(k_adj, None)
            if k_adj in fit.bootstrap_draws:
                draws[k_adj] = (
                    np.asarray(fit.bootstrap_draws[k_adj], dtype=np.float64)
                    + (values[k_adj] - before)
                )
        trims = tr_best
        capped_any = True
        capped_warnings.append(
            f"output-error damping on {ch} bounded from {d_new:.2f} to {values[dk]:.2f} 1/s "
            f"to keep acceleration R² >= {target_r2:.2f} (Level-1 R² {r2_0:.2f}, uncapped "
            f"OE R² {r2_1:.2f})"
        )

    if capped_any:
        r2, rms, curves = _fit_quality(fit, predict_values, trims, tau_d_per_flight, flights)

    # When yaw_inertia explains a substantial share of Level-1's yaw acceleration residual,
    # Level-1's bootstrap half-widths for eff_z/damp_z were inflated by the unmodeled spin-up
    # residual; scale their carried Level-1 half-widths by the yaw RMS reduction (floored at
    # 0.35 and still bounded below by the Gauss-Newton 90% half-width) so valid post-inertia
    # damp_z is not spuriously dropped to grade "none".
    rms_yaw_before = fit.residual_rms.get("yaw", math.nan)
    rms_yaw_after = rms.get("yaw", math.nan)
    if (
        yaw_inertia is not None
        and math.isfinite(rms_yaw_before)
        and math.isfinite(rms_yaw_after)
        and rms_yaw_before > 0.0
        and rms_yaw_after < rms_yaw_before
    ):
        yaw_rms_scale = max(rms_yaw_after / rms_yaw_before, 0.35)
        for key in ("eff_z", "damp_z"):
            if key not in refined:
                continue
            lo1, hi1 = fit.intervals.get(key, (math.nan, math.nan))
            if not (math.isfinite(lo1) and math.isfinite(hi1)) or hi1 <= lo1:
                continue
            new, before = values[key], old[key]
            gn = _Z90 * std.get(key, math.nan) if math.isfinite(std.get(key, math.nan)) else 0.0
            out_lo = new - max((before - lo1) * yaw_rms_scale, gn)
            out_hi = new + max((hi1 - before) * yaw_rms_scale, gn)
            if key in BOUNDS:
                out_lo, out_hi = max(out_lo, BOUNDS[key][0]), min(out_hi, BOUNDS[key][1])
            intervals[key] = (out_lo, out_hi)

    return dataclasses.replace(
        fit, values=values, intervals=intervals, notes=notes, bootstrap_draws=draws,
        at_bound=at_bound, trims=trims, r2=r2, residual_rms=rms,
        curves=curves or fit.curves, tau_d_per_flight=tau_d_per_flight,
        tau_m_up=tau_m_up, tau_m_down=tau_m_down,
        yaw_inertia=yaw_inertia, yaw_inertia_interval=yaw_inertia_interval,
    ), capped_warnings
