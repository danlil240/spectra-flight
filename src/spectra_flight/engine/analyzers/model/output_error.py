"""Level-2 nonlinear output-error / multiple-shooting refinement for multicopter dynamics.

Minimizes integrated angular-rate trajectory error over multi-second shooting segments using
recorded actuator commands, reducing reliance on noisy differentiated angular acceleration:

    J(theta) = sum_{s, k} || R^{-1/2} (w_hat_{s,k}(theta) - w_meas_{s,k}) ||^2
               + || P_0^{-1/2} (theta - theta_0) ||^2

Supports:
- Transport delay (tau_d) and symmetric or asymmetric motor lag (tau_m_up, tau_m_down)
- Rotational effectiveness (eff_x/y/z), damping (damp_x/y/z), speed stability (speed_x/y)
- Optional rigid-body Euler cross-coupling (coupling_x/y/z) via coupled RK2 integration
- Optional Bayesian physical priors (theta_0, P_0) for weakly observable parameters
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares

from ...rotors import RotorGeometry
from .fit import BOUNDS, ModelFit, _pieces, effective_command
from .samples import ModelSamples

_AXES = ("roll", "pitch", "yaw")
_AXIS_SUFFIX = ("x", "y", "z")
_PREROLL_S = 0.35


@dataclass(frozen=True)
class OutputErrorConfig:
    """Configuration for Level-2 multiple-shooting output-error refinement."""

    segment_s: float = 3.0
    stride_s: float = 2.5
    max_segments: int = 24
    include_coupling: bool = False
    include_asymmetric_lag: bool = False
    use_fit_priors: bool = False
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
    score_energy: float  # excitation energy for top-k segment selection


def _build_segments(
    flights: Sequence[tuple[ModelSamples, RotorGeometry]],
    v_refs: Sequence[float | None],
    cfg: OutputErrorConfig,
    flight_weights: Sequence[Mapping[str, float]] = (),
) -> list[_Segment]:
    """Slice dynamic flights into top-excited multiple-shooting segments with motor preroll.

    When `flight_weights` is present from a multi-flight Level-1 fit, flights whose roll and
    pitch weights are both zero are skipped so quiet/closed-loop hover logs do not pollute
    rotational shooting segments.
    """
    candidates: list[_Segment] = []
    has_active_rp = any(
        (w.get("x", 0.0) > 0.0 or w.get("y", 0.0) > 0.0) for w in flight_weights
    )
    for fi, (s, g) in enumerate(flights):
        if not s.dynamic or len(s.t) < 20:
            continue
        if has_active_rp and fi < len(flight_weights):
            fw = flight_weights[fi]
            if fw.get("x", 0.0) <= 0.0 and fw.get("y", 0.0) <= 0.0:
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
                    energy = float(np.sum(np.var(w_win, axis=0)))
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
                            score_energy=energy,
                        )
                    )
                t_cur += cfg.stride_s

    if not candidates:
        raise ValueError("no dynamic segments long enough for output-error refinement")
    candidates.sort(key=lambda seg: seg.score_energy, reverse=True)
    return candidates[: max(1, cfg.max_segments)]


def _integrate_decoupled(
    w0: np.ndarray, drive: np.ndarray, t: np.ndarray, damp: np.ndarray
) -> np.ndarray:
    """Exact per-step exponential integration of decoupled 3-axis rate ODE (m, 3)."""
    dt = np.diff(t)
    m = len(t)
    out = np.empty((m, 3), dtype=np.float64)
    out[0] = w0
    for ax in range(3):
        d = float(damp[ax])
        x = drive[:-1, ax]
        if abs(d) < 1e-9:
            out[1:, ax] = float(w0[ax]) + np.cumsum(x * dt)
        else:
            big_d = np.cumsum(d * dt)
            gain = x * (1.0 - np.exp(-d * dt)) / d
            # Guard against overflow in exp(big_d) for large d*T
            if float(np.max(np.abs(big_d))) < 50.0:
                out[1:, ax] = np.exp(-big_d) * (
                    float(w0[ax]) + np.cumsum(gain * np.exp(big_d))
                )
            else:
                e_arr = np.exp(-d * dt)
                wk = float(w0[ax])
                for k in range(m - 1):
                    wk = wk * float(e_arr[k]) + float(gain[k])
                    out[k + 1, ax] = wk
    return out


def _integrate_coupled(
    w0: np.ndarray,
    drive: np.ndarray,
    t: np.ndarray,
    damp: np.ndarray,
    coup: np.ndarray,
) -> np.ndarray:
    """RK2 midpoint integration of coupled Euler rotational dynamics (m, 3)."""
    m = len(t)
    dt = np.diff(t).tolist()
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

    # Motor delay & lag
    td0 = float(vals0.get("tau_d", 0.01))
    tm0 = float(vals0.get("tau_m", 0.03))
    add_param("tau_d", td0, BOUNDS["tau_d"][0], BOUNDS["tau_d"][1])
    if cfg.include_asymmetric_lag:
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

    # Optional rigid-body Euler cross-coupling
    if cfg.include_coupling:
        for ax in _AXIS_SUFFIX:
            ck = f"coupling_{ax}"
            c0 = float(vals0.get(ck, 0.0))
            add_param(ck, c0 if math.isfinite(c0) else 0.0, -1.0, 1.0)

    # Per-flight rotational trims (for flights appearing in segments)
    seg_flights = sorted({seg.flight_idx for seg in segments})
    for fi in seg_flights:
        for ax_i, ax in enumerate(_AXIS_SUFFIX):
            add_param(f"trim_{fi}_{ax}", float(trims0[fi][ax_i]), -20.0, 20.0)

    idx_of = {name: i for i, name in enumerate(names)}

    # Normalize each axis by its rate signal spread across all scored segments
    axis_ref_sq = np.zeros(3, dtype=np.float64)
    total_scored_pts = 0
    for seg in segments:
        w_sc = seg.w[seg.start_idx :]
        total_scored_pts += len(w_sc)
        diff0 = w_sc - w_sc[0]
        axis_ref_sq += np.sum(diff0 * diff0, axis=0)
    axis_scale = np.sqrt(np.maximum(axis_ref_sq / max(total_scored_pts, 1), 1e-4))
    inv_sqrt_n = 1.0 / math.sqrt(max(total_scored_pts, 1))

    # Prior residual scaling: keep prior term well-scaled relative to total data weight
    prior_entries = [
        (idx_of[k], float(mu), max(float(sd), 1e-6))
        for k, (mu, sd) in prior_map.items()
        if k in idx_of and math.isfinite(mu) and math.isfinite(sd) and sd > 0.0
    ]

    def simulate_errors(theta: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        td = float(theta[idx_of["tau_d"]])
        if cfg.include_asymmetric_lag:
            tu = float(theta[idx_of["tau_m_up"]])
            tdn: float | None = float(theta[idx_of["tau_m_down"]])
        else:
            tu = float(theta[idx_of["tau_m"]])
            tdn = None

        eff = np.array([theta[idx_of[f"eff_{ax}"]] for ax in _AXIS_SUFFIX], dtype=np.float64)
        damp = np.array([theta[idx_of[f"damp_{ax}"]] for ax in _AXIS_SUFFIX], dtype=np.float64)
        sx = float(theta[idx_of["speed_x"]]) if "speed_x" in idx_of else 0.0
        sy = float(theta[idx_of["speed_y"]]) if "speed_y" in idx_of else 0.0
        coup = (
            np.array([theta[idx_of[f"coupling_{ax}"]] for ax in _AXIS_SUFFIX], dtype=np.float64)
            if cfg.include_coupling
            else None
        )

        err_list = []
        raw_sq = np.zeros(3, dtype=np.float64)
        for seg in segments:
            ub = effective_command(seg.u, seg.t, seg.stretch, td, tu, tdn)
            f_m = (1.0 - a_val) * ub + a_val * ub * ub
            if seg.v_ratio is not None and c_val != 0.0:
                f_m = f_m * (seg.v_ratio[:, None] ** c_val)
            torques = f_m @ seg.mix_rot.T  # (m, 3)

            tr = np.array(
                [theta[idx_of[f"trim_{seg.flight_idx}_{ax}"]] for ax in _AXIS_SUFFIX],
                dtype=np.float64,
            )
            drive = torques * eff[None, :] + tr[None, :]
            if sx != 0.0:
                drive[:, 0] += sx * seg.v_xy[:, 1]
            if sy != 0.0:
                drive[:, 1] += sy * seg.v_xy[:, 0]

            k0 = seg.start_idx
            t_sc = seg.t[k0:]
            d_sc = drive[k0:]
            w_sc = seg.w[k0:]
            if coup is not None:
                w_hat = _integrate_coupled(w_sc[0], d_sc, t_sc, damp, coup)
            else:
                w_hat = _integrate_decoupled(w_sc[0], d_sc, t_sc, damp)
            err = w_hat - w_sc
            raw_sq += np.sum(err * err, axis=0)
            err_list.append((err / axis_scale[None, :]).ravel() * inv_sqrt_n)

        if prior_entries:
            p_res = np.array(
                [(float(theta[idx]) - mu) / sd for idx, mu, sd in prior_entries],
                dtype=np.float64,
            )
            err_list.append(p_res)

        return np.concatenate(err_list), raw_sq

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
    if cfg.include_asymmetric_lag:
        out_values["tau_m"] = 0.5 * (out_values["tau_m_up"] + out_values["tau_m_down"])
    out_values["lag_total"] = out_values["tau_d"] + out_values["tau_m"]

    out_trims = [t.copy() for t in trims0]
    for fi in seg_flights:
        out_trims[fi] = np.array(
            [float(x_opt[idx_of[f"trim_{fi}_{ax}"]]) for ax in _AXIS_SUFFIX],
            dtype=np.float64,
        )

    init_rms = {
        ax: math.sqrt(float(sq0[i]) / max(total_scored_pts, 1))
        for i, ax in enumerate(_AXES)
    }
    ref_rms = {
        ax: math.sqrt(float(sq1[i]) / max(total_scored_pts, 1))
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
    )
