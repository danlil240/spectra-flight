"""Mission 7 tests: rigid-body cross-coupling (C_x q r, C_y p r, C_z p q), physical inertia
consistency projection, IV treatment on simultaneous multi-axis maneuvers, and prediction.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.model.coupling import (
    identify_coupling,
    inertia_to_coupling,
    project_physical_coupling,
)
from spectra_flight.engine.analyzers.model.fit import fit_model, predict
from spectra_flight.engine.analyzers.model.samples import ModelSamples
from spectra_flight.engine.benchmark import _quad_x_geometry


def _coupled_synth_flight(
    *,
    seed: int = 1,
    duration_s: float = 90.0,
    rate_hz: float = 250.0,
    inertia: tuple[float, float, float] = (0.020, 0.035, 0.050),
    simultaneous: bool = True,
    tau_d: float = 0.008,
    tau_m: float = 0.035,
    wdot_noise: float = 1.0,
) -> tuple[ModelSamples, object, tuple[float, float, float]]:
    """Closed-loop multicopter with exact Euler rigid-body cross-coupling omega x (I omega)."""
    rng = np.random.default_rng(seed)
    g = _quad_x_geometry()
    ixx, iyy, izz = inertia
    cx, cy, cz = inertia_to_coupling(ixx, iyy, izz)
    t_max = 10.0
    mass = 2.0
    kappa = 0.025
    eff = (t_max / ixx, t_max / iyy, t_max * kappa / izz)
    damp = (0.8, 0.7, 0.4)
    a = 0.4

    n = int(round(duration_s * rate_hz))
    dt = 1.0 / rate_hz
    t = np.arange(n, dtype=np.float64) * dt

    w_sp = np.zeros((n, 3), dtype=np.float64)
    if simultaneous:
        # Overlapping multi-axis maneuvers so qr, pr, pq are all strongly excited
        w_sp[:, 0] = 2.8 * np.sin(2.0 * math.pi * 0.45 * t) + 1.5 * np.sin(2.0 * math.pi * 1.1 * t)
        w_sp[:, 1] = 2.5 * np.cos(2.0 * math.pi * 0.37 * t) + 1.4 * np.sin(2.0 * math.pi * 0.9 * t)
        w_sp[:, 2] = 2.2 * np.sin(2.0 * math.pi * 0.29 * t + 0.5)
    else:
        # Strictly sequential single-axis doublets: qr == pr == pq == 0
        k = 0
        t0 = 4.0
        while t0 + 2.0 < duration_s - 4.0:
            axis = k % 3
            w_sp[(t >= t0) & (t < t0 + 0.5), axis] = 1.8
            w_sp[(t >= t0 + 0.5) & (t < t0 + 1.0), axis] = -1.8
            t0 += 4.0
            k += 1

    mix = np.vstack([np.ones(4), -g.y, g.x, g.spin])
    pinv = np.linalg.pinv(mix)
    hover_f = (mass * 9.80665) / (4.0 * t_max)
    hover_u = (-(1.0 - a) + math.sqrt((1.0 - a) ** 2 + 4.0 * a * hover_f)) / (2.0 * a)

    delay_steps = max(0, int(round(tau_d * rate_hz)))
    e_lag = math.exp(-dt / tau_m)
    kp_w = np.array([12.0, 12.0, 6.0])
    eff_arr = np.array(eff, dtype=np.float64)

    u_cmd = np.zeros((n, 4), dtype=np.float64)
    u_lag = np.full(4, hover_u, dtype=np.float64)
    w = np.zeros((n, 3), dtype=np.float64)
    wdot = np.zeros((n, 3), dtype=np.float64)
    f_z = np.zeros(n, dtype=np.float64)
    w_z = np.zeros(n, dtype=np.float64)
    w_cur = np.zeros(3, dtype=np.float64)
    vz_cur = 0.0

    for i in range(n):
        w[i] = w_cur
        w_z[i] = vz_cur
        des_alpha = kp_w * (w_sp[i] - w_cur)
        des_f = np.clip(4.0 * hover_u + 0.08 * vz_cur, 0.4, 3.6)
        des_m = des_alpha / eff_arr
        alloc = pinv @ np.array([des_f, des_m[0], des_m[1], des_m[2]])
        u_cmd[i] = np.clip(alloc, 0.05, 0.98)

        if i == 0:
            u_lag = u_cmd[0].copy()
        else:
            prev_idx = i - 1 - delay_steps
            u_del = u_cmd[prev_idx] if prev_idx >= 0 else u_cmd[0]
            u_lag = e_lag * u_lag + (1.0 - e_lag) * u_del

        f_motor = (1.0 - a) * u_lag + a * u_lag * u_lag
        fz_i = -(t_max / mass) * float(np.sum(f_motor)) - 0.3 * vz_cur
        f_z[i] = fz_i
        p_w, q_w, r_w = w_cur[0], w_cur[1], w_cur[2]
        wdot_i = np.array(
            [
                eff[0] * float(-g.y @ f_motor) - damp[0] * p_w + cx * q_w * r_w,
                eff[1] * float(g.x @ f_motor) - damp[1] * q_w + cy * p_w * r_w,
                eff[2] * float(g.spin @ f_motor) - damp[2] * r_w + cz * p_w * q_w,
            ],
            dtype=np.float64,
        )
        wdot[i] = wdot_i
        w_cur = w_cur + wdot_i * dt
        vz_cur = vz_cur + (fz_i + 9.80665) * dt

    samples = ModelSamples(
        t=t,
        u=u_cmd,
        w=w,
        wdot=wdot + rng.normal(0.0, wdot_noise, size=wdot.shape),
        f_z=f_z + rng.normal(0.0, 0.2, size=f_z.shape),
        w_z=w_z,
        voltage=np.full(n, 15.6, dtype=np.float64),
        stretch=np.zeros(n, dtype=np.int64),
        rate_hz=rate_hz,
        motor_rate_hz=rate_hz,
        dynamic=True,
        dgyro_cutoff_hz=None,
        accel_cutoff_hz=None,
        w_z_source="ground velocity",
        thr_mdl_fac=a,
        hover_thrust=hover_f,
        w_sp=w_sp,
        v_xy=np.zeros((n, 2), dtype=np.float64),
    )
    return samples, g, (cx, cy, cz)


def test_physical_inertia_projection_satisfies_euler_identity_and_triangle_inequality():
    """Projected coupling ratios satisfy |C_i| <= 1, triangle inequality, and
    C_x + C_y + C_z + C_x*C_y*C_z == 0."""
    cx, cy, cz = inertia_to_coupling(0.020, 0.035, 0.050)
    assert cx + cy + cz + cx * cy * cz == pytest.approx(0.0, abs=1e-12)

    # Perturbed unphysical measurements (violate identity and |C| <= 1)
    proj, ratios = project_physical_coupling(cx + 0.15, cy - 0.12, cz + 0.08)
    pcx, pcy, pcz = proj
    assert all(abs(c) <= 1.0 + 1e-9 for c in proj)
    assert pcx + pcy + pcz + pcx * pcy * pcz == pytest.approx(0.0, abs=1e-9)
    ix, iy, iz = ratios
    assert ix + iy >= iz - 1e-9 and iy + iz >= ix - 1e-9 and iz + ix >= iy - 1e-9


def test_identify_coupling_recovers_euler_ratios_and_improves_prediction():
    """On a simultaneously excited flight, identify_coupling recovers C_x, C_y, C_z closely,
    improves rotational R^2, and integrates cleanly into predict."""
    s, g, (cx_true, cy_true, cz_true) = _coupled_synth_flight(
        seed=1, inertia=(0.020, 0.035, 0.050), simultaneous=True
    )
    fit = fit_model([(s, g)], bootstrap=30, seed=0)
    res = identify_coupling([(s, g)], fit, enforce_physical=True)

    assert all(res.active.values()), res.active
    assert res.values["coupling_x"] == pytest.approx(cx_true, abs=0.12)
    assert res.values["coupling_y"] == pytest.approx(cy_true, abs=0.12)
    assert res.values["coupling_z"] == pytest.approx(cz_true, abs=0.12)
    assert res.r2_after["x"] > res.r2_before["x"]
    assert res.r2_after["y"] > res.r2_before["y"]

    # predict with coupling beats predict without coupling
    p_with = predict(s, g, {**fit.values, **res.adjusted_linear, **res.values})
    p_without = predict(s, g, fit.values)
    rms_with = float(np.sqrt(np.mean((p_with.predicted["x"] - p_with.measured["x"]) ** 2)))
    rms_without = float(np.sqrt(np.mean((p_without.predicted["x"] - p_without.measured["x"]) ** 2)))
    assert rms_with < rms_without


def test_single_axis_flight_leaves_coupling_inactive():
    """When axes are excited one at a time (qr == pr == pq ~ 0), coupling stays inactive."""
    s, g, _ = _coupled_synth_flight(seed=2, simultaneous=False)
    fit = fit_model([(s, g)], bootstrap=20, seed=0)
    res = identify_coupling([(s, g)], fit)
    assert not any(res.active.values()), res
    assert all(v == 0.0 for v in res.values.values())


def test_coupling_rejects_unphysical_or_negligible_dr2_confounders():
    """An unphysical (>1.5) or negligible-dR^2 cross-term must not activate."""
    s, g, _ = _coupled_synth_flight(seed=3, inertia=(0.030, 0.030, 0.030), simultaneous=True)
    # Equal principal inertias => true C_x == C_y == C_z == 0.0 despite huge qr, pr, pq
    fit = fit_model([(s, g)], bootstrap=20, seed=0)
    res = identify_coupling([(s, g)], fit, enforce_physical=True)
    assert not any(res.active.values()), res
    assert all(v == 0.0 for v in res.values.values())
