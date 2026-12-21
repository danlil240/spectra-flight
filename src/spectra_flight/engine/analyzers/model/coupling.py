"""Rigid-body Euler cross-coupling identification for multicopter rotational dynamics.

Extends the decoupled rotational identification equations:
    p_dot = K_x U_x - d_x p + C_x (q r) + S_x v_y + b_x
    q_dot = K_y U_y - d_y q + C_y (p r) + S_y v_x + b_y
    r_dot = K_z U_z - d_z r + C_z (p q) + b_z

where the dimensionless principal-inertia coupling ratios are:
    C_x = (I_yy - I_zz) / I_xx
    C_y = (I_zz - I_xx) / I_yy
    C_z = (I_xx - I_yy) / I_zz

For any physically valid rigid body (I_xx, I_yy, I_zz > 0 satisfying the triangle inequality
I_a + I_b >= I_c), the three ratios satisfy:
    |C_i| <= 1   and   C_x + C_y + C_z + C_x * C_y * C_z = 0.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize

from ...rotors import RotorGeometry
from .fit import CHANNELS, ModelFit, _Flight
from .samples import ModelSamples

COUPLING_KEYS = ("coupling_x", "coupling_y", "coupling_z")
COUPLING_MIN_RMS = 0.25  # rad^2/s^2 RMS of (qr, pr, pq) required to attempt identification
COUPLING_MIN_Z = 2.0  # |C_i| / SE(C_i) significance threshold
COUPLING_MIN_DR2 = 0.002  # minimum rotational R^2 gain required to activate coupling
COUPLING_MAX_UNCONSTRAINED = 1.5  # reject |C_i| > 1.5 as confounded (physical rigid body <= 1)


@dataclass(frozen=True)
class CouplingResult:
    """Identified rigid-body Euler cross-coupling coefficients and diagnostics."""

    values: dict[str, float]  # coupling_x, coupling_y, coupling_z (0.0 when inactive)
    unconstrained: dict[str, float]  # per-axis unconstrained estimates (nan when unexcited)
    se: dict[str, float]  # block-level standard errors (nan when unexcited)
    rms: dict[str, float]  # RMS of filtered (qr, pr, pq) per axis
    active: dict[str, bool]  # whether coupling is active on each axis
    inertia_ratios: tuple[float, float, float] | None  # projected (1, I_yy/I_xx, I_zz/I_xx)
    r2_before: dict[str, float]  # rotational R^2 without coupling
    r2_after: dict[str, float]  # rotational R^2 with coupling
    adjusted_linear: dict[str, float]  # re-estimated eff/damp/speed jointly with coupling
    trims: list[np.ndarray]  # per-flight trims with coupling


def inertia_to_coupling(ixx: float, iyy: float, izz: float) -> tuple[float, float, float]:
    """Compute dimensionless Euler coupling ratios (C_x, C_y, C_z) from principal inertias."""
    if ixx <= 0.0 or iyy <= 0.0 or izz <= 0.0:
        raise ValueError("principal inertias must be positive")
    return (
        (iyy - izz) / ixx,
        (izz - ixx) / iyy,
        (ixx - iyy) / izz,
    )


def project_physical_coupling(
    cx: float,
    cy: float,
    cz: float,
    weights: Sequence[float] = (1.0, 1.0, 1.0),
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Project unconstrained (C_x, C_y, C_z) onto the exact physical rigid-body inertia manifold.

    Parameterizes principal inertia ratios as (1, r_y, r_z) > 0 subject to the rigid-body
    triangle inequality:
        1 + r_y >= r_z,  1 + r_z >= r_y,  r_y + r_z >= 1.

    Returns ((C_x_proj, C_y_proj, C_z_proj), (1.0, r_y, r_z)).
    """
    target = np.array([cx, cy, cz], dtype=np.float64)
    w = np.array([max(float(v), 0.0) for v in weights], dtype=np.float64)
    if float(np.sum(w)) <= 0.0:
        w = np.ones(3, dtype=np.float64)

    def _from_uv(u: float, v: float) -> tuple[float, float, float, float, float]:
        # Smooth exact parameterization of triangle inequality:
        # Let a, b, c >= 0 be the 3 half-perimeters (I_x = b + c, I_y = a + c, I_z = a + b).
        # Fixing b + c = 1 gives a = exp(u), c = 1 / (1 + exp(-v)), b = 1 - c in (0, 1).
        # Then I_x = 1, I_y = a + c, I_z = a + 1 - c ALWAYS satisfy the triangle inequality!
        a = math.exp(min(max(u, -8.0), 8.0))
        c_frac = 1.0 / (1.0 + math.exp(-min(max(v, -12.0), 12.0)))
        ix = 1.0
        iy = a + c_frac
        iz = a + (1.0 - c_frac)
        return (iy - iz) / ix, (iz - ix) / iy, (ix - iy) / iz, iy, iz

    def obj(params: np.ndarray) -> float:
        pcx, pcy, pcz, _, _ = _from_uv(float(params[0]), float(params[1]))
        diff = np.array([pcx, pcy, pcz]) - target
        return float(np.sum(w * diff * diff))

    best_res = None
    for u0 in (-2.0, 0.0, 1.0):
        for v0 in (-2.0, 0.0, 2.0):
            res = minimize(obj, np.array([u0, v0]), method="Nelder-Mead",
                           options={"xatol": 1e-6, "fatol": 1e-12, "maxiter": 600})
            if best_res is None or res.fun < best_res.fun:
                best_res = res

    assert best_res is not None
    pcx, pcy, pcz, ry, rz = _from_uv(float(best_res.x[0]), float(best_res.x[1]))
    return (float(pcx), float(pcy), float(pcz)), (1.0, float(ry), float(rz))


def _solve_axis_with_coupling(
    flights: list[_Flight],
    regs: list[np.ndarray],
    axis: int,
    include_speed: bool,
    use_iv: bool,
    fixed_coupling: float | None = None,
) -> tuple[np.ndarray, float, float, list[float], float]:
    """Solve one rotational axis with optional coupling regressor (qr, pr, or pq).

    Returns (beta, coupling_est, coupling_se, trims, r2).
    """
    xs_list, ys_list, zs_list = [], [], []
    block_slices: list[tuple[np.ndarray, np.ndarray]] = []
    flight_means: list[tuple[np.ndarray, float]] = []

    for fi, f in enumerate(flights):
        if not f.dynamic:
            continue
        r_col = regs[fi][axis + 1]
        w_col = -f.w[axis]
        c_col = f.w_cross[axis]
        y_col = f.wdot[axis]

        cols = [r_col, w_col]
        if include_speed:
            cols.append(f.v[axis])
        if fixed_coupling is None:
            cols.append(c_col)
            y_adj = y_col
        else:
            y_adj = y_col - fixed_coupling * c_col

        x_raw = np.column_stack(cols)
        x_mean = x_raw.mean(axis=0)
        y_mean = float(y_adj.mean())
        flight_means.append((x_mean, y_mean))
        x_dem = x_raw - x_mean
        y_dem = y_adj - y_mean
        xs_list.append(x_dem)
        ys_list.append(y_dem)

        # Split into blocks for block-level SE estimation
        starts = list(f.starts) + [f.n]
        for b0, b1 in zip(starts[:-1], starts[1:], strict=True):
            if b1 > b0:
                block_slices.append((x_dem[b0:b1], y_dem[b0:b1]))

        if use_iv and f.z is not None:
            # Instruments: existing rate-setpoint lags + rate-setpoint cross-product
            z_cols = [f.z[axis].T]
            if include_speed:
                z_cols.append(f.v[axis][:, None])
            if fixed_coupling is None:
                # Cross-product of filtered rates / setpoints as additional instrument
                z_cross = c_col[:, None]
                z_cols.append(z_cross)
            z_raw = np.hstack(z_cols)
            zs_list.append(z_raw - z_raw.mean(axis=0))

    x_all = np.vstack(xs_list)
    y_all = np.concatenate(ys_list)

    if use_iv and len(zs_list) == len(xs_list) and zs_list:
        z_all = np.vstack(zs_list)
        ztz = z_all.T @ z_all
        ztx = z_all.T @ x_all
        zty = z_all.T @ y_all
        p_ztx = np.linalg.pinv(ztz) @ ztx
        x_hat_t_x = ztx.T @ p_ztx
        x_hat_t_y = p_ztx.T @ zty
        beta = np.linalg.pinv(x_hat_t_x) @ x_hat_t_y
    else:
        beta, _, _, _ = np.linalg.lstsq(x_all, y_all, rcond=None)

    resid = y_all - x_all @ beta
    ssr = float(np.dot(resid, resid))
    sst = float(np.dot(y_all, y_all))
    r2 = 1.0 - ssr / sst if sst > 0.0 else math.nan

    # Compute per-flight trims
    trims = [float(ym - float(np.dot(xm, beta))) for xm, ym in flight_means]

    if fixed_coupling is not None:
        return beta, float(fixed_coupling), 0.0, trims, r2

    c_est = float(beta[-1])
    # Clustered (block-level) sandwich standard error for coupling coefficient
    xtx_inv = np.linalg.pinv(x_all.T @ x_all)
    meat = np.zeros((x_all.shape[1], x_all.shape[1]), dtype=np.float64)
    for xb, yb in block_slices:
        eb = yb - xb @ beta
        g_b = xb.T @ eb
        meat += np.outer(g_b, g_b)
    n_b = max(len(block_slices), 1)
    dof_scale = n_b / max(n_b - 1, 1)
    cov = dof_scale * (xtx_inv @ meat @ xtx_inv)
    c_var = float(cov[-1, -1])
    c_se = math.sqrt(max(c_var, 0.0))
    return beta, c_est, c_se, trims, r2


def identify_coupling(
    flights: Sequence[tuple[ModelSamples, RotorGeometry]],
    fit: ModelFit,
    *,
    enforce_physical: bool = True,
    fit_rate_hz: float | None = None,
) -> CouplingResult:
    """Identify rigid-body Euler cross-coupling (C_x, C_y, C_z) alongside rotational linear
    parameters, with optional projection onto the physical rigid-body inertia manifold.
    """
    rate = fit.fit_rate_hz if fit_rate_hz is None else float(fit_rate_hz)
    built = [
        _Flight(s, g, 0, rate, instruments=bool(s.dynamic and s.w_sp is not None))
        for s, g in flights
    ]
    dyn_flights = [f for f in built if f.dynamic]

    tau_d0 = float(fit.values.get("tau_d", 0.0))
    tau_d0 = tau_d0 if math.isfinite(tau_d0) else 0.0
    tau_m0 = float(fit.values.get("tau_m", 0.0))
    tau_m0 = tau_m0 if math.isfinite(tau_m0) else 0.0
    tau_up = fit.tau_m_up if fit.motor_asymmetric and fit.tau_m_up is not None else tau_m0
    tau_dn = fit.tau_m_down if fit.motor_asymmetric and fit.tau_m_down is not None else None
    a_val = float(fit.values.get("a", 0.0))
    a_val = a_val if math.isfinite(a_val) else 0.0
    c_val = float(fit.values.get("c", 0.0))
    c_val = c_val if math.isfinite(c_val) else 0.0

    regs: list[np.ndarray] = []
    for fi, f in enumerate(dyn_flights):
        td_i = (
            float(fit.tau_d_per_flight[fi])
            if fit.tau_d_per_flight is not None and fi < len(fit.tau_d_per_flight)
            else tau_d0
        )
        a_part, b_part = f.filtered(td_i, tau_up, c_val, tau_dn)
        regs.append((1.0 - a_val) * a_part + a_val * b_part)

    rms_map: dict[str, float] = {}
    unconstrained: dict[str, float] = {}
    se_map: dict[str, float] = {}
    active_map: dict[str, bool] = {}
    r2_before: dict[str, float] = {}
    r2_after: dict[str, float] = {}

    axis_names = ("x", "y", "z")
    ch_names = CHANNELS[1:]  # ("x", "y", "yaw")

    for ax, (ax_name, ch_name) in enumerate(zip(axis_names, ch_names, strict=True)):
        key = f"coupling_{ax_name}"
        if not dyn_flights:
            rms_map[key] = 0.0
            unconstrained[key] = math.nan
            se_map[key] = math.nan
            active_map[key] = False
            r2_before[ch_name] = math.nan
            r2_after[ch_name] = math.nan
            continue

        cross_all = np.concatenate([f.w_cross[ax] for f in dyn_flights])
        rms_val = float(np.sqrt(np.mean((cross_all - cross_all.mean()) ** 2)))
        rms_map[key] = rms_val
        include_speed = (
            ax < 2
            and f"speed_{ax_name}" not in fit.held
            and math.isfinite(float(fit.values.get(f"speed_{ax_name}", math.nan)))
        )
        use_iv = fit.method.get(ch_name) == "instruments"

        _, _, _, _, r2_0 = _solve_axis_with_coupling(
            dyn_flights, regs, ax, include_speed, use_iv, fixed_coupling=0.0
        )
        r2_before[ch_name] = r2_0

        if rms_val < COUPLING_MIN_RMS:
            unconstrained[key] = math.nan
            se_map[key] = math.nan
            active_map[key] = False
            r2_after[ch_name] = r2_0
            continue

        _, c_est, c_se, _, r2_1 = _solve_axis_with_coupling(
            dyn_flights, regs, ax, include_speed, use_iv, fixed_coupling=None
        )
        unconstrained[key] = c_est
        se_map[key] = c_se
        z_stat = abs(c_est) / max(c_se, 1e-9)
        is_active = (
            math.isfinite(c_est)
            and abs(c_est) <= COUPLING_MAX_UNCONSTRAINED
            and z_stat >= COUPLING_MIN_Z
            and math.isfinite(r2_1)
            and (r2_1 - r2_0) >= COUPLING_MIN_DR2
        )
        active_map[key] = is_active
        r2_after[ch_name] = r2_1 if is_active else r2_0

    # Physical inertia-manifold projection
    values = {k: 0.0 for k in COUPLING_KEYS}
    inertia_ratios: tuple[float, float, float] | None = None
    active_keys = [k for k in COUPLING_KEYS if active_map[k]]

    if active_keys:
        if enforce_physical and len(active_keys) == 3:
            w_proj = [1.0 / max(se_map[k] ** 2, 1e-4) for k in COUPLING_KEYS]
            proj, inertia_ratios = project_physical_coupling(
                unconstrained["coupling_x"],
                unconstrained["coupling_y"],
                unconstrained["coupling_z"],
                weights=w_proj,
            )
            for k, v in zip(COUPLING_KEYS, proj, strict=True):
                values[k] = v
        else:
            for k in active_keys:
                v = unconstrained[k]
                values[k] = float(min(max(v, -1.0), 1.0)) if enforce_physical else float(v)

    # Re-solve linear parameters jointly with final coupling values
    adjusted_linear: dict[str, float] = {}
    trims_per_axis: list[list[float]] = []
    for ax, (ax_name, ch_name) in enumerate(zip(axis_names, ch_names, strict=True)):
        key = f"coupling_{ax_name}"
        if not dyn_flights:
            trims_per_axis.append([])
            continue
        include_speed = (
            ax < 2
            and f"speed_{ax_name}" not in fit.held
            and math.isfinite(float(fit.values.get(f"speed_{ax_name}", math.nan)))
        )
        use_iv = fit.method.get(ch_name) == "instruments"
        beta, _, _, tr_ax, r2_final = _solve_axis_with_coupling(
            dyn_flights, regs, ax, include_speed, use_iv, fixed_coupling=values[key]
        )
        r2_after[ch_name] = r2_final
        adjusted_linear[f"eff_{ax_name}"] = float(beta[0])
        adjusted_linear[f"damp_{ax_name}"] = float(beta[1])
        if include_speed:
            adjusted_linear[f"speed_{ax_name}"] = float(beta[2])
        trims_per_axis.append(tr_ax)

    trims_out: list[np.ndarray] = []
    dyn_idx = 0
    for f in built:
        if f.dynamic:
            trims_out.append(
                np.array([trims_per_axis[ax][dyn_idx] for ax in range(3)], dtype=np.float64)
            )
            dyn_idx += 1
        else:
            trims_out.append(np.full(3, math.nan))

    return CouplingResult(
        values=values,
        unconstrained=unconstrained,
        se=se_map,
        rms=rms_map,
        active=active_map,
        inertia_ratios=inertia_ratios,
        r2_before=r2_before,
        r2_after=r2_after,
        adjusted_linear=adjusted_linear,
        trims=trims_out,
    )
