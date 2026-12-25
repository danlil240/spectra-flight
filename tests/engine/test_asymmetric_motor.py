"""Mission 6 tests: asymmetric motor dynamics (spin-up tau_m_up vs spin-down tau_m_down)
across effective_command, fit_model, predict, physical, Gazebo SDF, and MATLAB export.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.model.fit import (
    effective_command,
    fit_model,
    predict,
)
from spectra_flight.engine.analyzers.model.samples import ModelSamples
from spectra_flight.engine.benchmark import _quad_x_geometry
from spectra_flight.engine.export import ExportOptions, gazebo, matlab
from spectra_flight.engine.export.physical import physical
from spectra_flight.engine.model_file import Coefficient
from tests.engine.test_export_physical import _model


def _asym_synth_flight(
    *,
    seed: int = 1,
    duration_s: float = 100.0,
    rate_hz: float = 250.0,
    tau_d: float = 0.010,
    tau_up: float = 0.020,
    tau_down: float = 0.080,
    a: float = 0.5,
    thrust_per_kg: float = 5.0,
    eff: tuple[float, float, float] = (110.0, 95.0, 12.0),
    damp: tuple[float, float, float] = (0.8, 0.7, 0.4),
    wdot_noise: float = 1.0,
) -> tuple[ModelSamples, object]:
    """Closed-loop multicopter synthetic dataset with exact asymmetric motor lag."""
    rng = np.random.default_rng(seed)
    g = _quad_x_geometry()
    n = int(round(duration_s * rate_hz))
    dt = 1.0 / rate_hz
    t = np.arange(n, dtype=np.float64) * dt

    w_sp = np.zeros((n, 3), dtype=np.float64)
    col_step = np.zeros(n, dtype=np.float64)
    k = 0
    t0 = 3.0
    while t0 + 2.0 < duration_s - 3.0:
        axis = k % 3
        amp = 2.0 if axis < 2 else 1.4
        sign = 1.0 if (k // 3) % 2 == 0 else -1.0
        w_sp[(t >= t0) & (t < t0 + 0.5), axis] = sign * amp
        w_sp[(t >= t0 + 0.5) & (t < t0 + 1.0), axis] = -sign * amp
        t0 += 3.5
        k += 1
    step_t = 5.0
    idx = 0
    while step_t + 3.0 < duration_s - 3.0:
        sign = 1.0 if idx % 2 == 0 else -1.0
        col_step[(t >= step_t) & (t < step_t + 1.2)] = sign * 0.28
        col_step[(t >= step_t + 1.2) & (t < step_t + 2.4)] = -sign * 0.28
        step_t += 9.0
        idx += 1

    voltage = np.full(n, 15.6, dtype=np.float64)
    mix = np.vstack([np.ones(4), -g.y, g.x, g.spin])
    pinv = np.linalg.pinv(mix)
    hover_f = 9.80665 / (4.0 * thrust_per_kg)
    hover_u = (-(1.0 - a) + math.sqrt((1.0 - a) ** 2 + 4.0 * a * hover_f)) / (2.0 * a)

    delay_steps = max(0, int(round(tau_d * rate_hz)))
    e_up = math.exp(-dt / tau_up) if tau_up > 1e-6 else 0.0
    e_dn = math.exp(-dt / tau_down) if tau_down > 1e-6 else 0.0
    kp_w = np.array([12.0, 12.0, 6.0])
    eff_arr = np.array(eff, dtype=np.float64)

    u_cmd = np.zeros((n, 4), dtype=np.float64)
    u_lag = np.full(4, hover_u, dtype=np.float64)
    w = np.zeros((n, 3), dtype=np.float64)
    wdot = np.zeros((n, 3), dtype=np.float64)
    f_z = np.zeros(n, dtype=np.float64)
    w_z = np.zeros(n, dtype=np.float64)
    v_xy = np.zeros((n, 2), dtype=np.float64)

    w_cur = np.zeros(3, dtype=np.float64)
    vz_cur = 0.0
    for i in range(n):
        w[i] = w_cur
        w_z[i] = vz_cur
        des_alpha = kp_w * (w_sp[i] - w_cur)
        des_f = np.clip(4.0 * (hover_u + col_step[i]) + 0.08 * vz_cur, 0.35, 3.65)
        des_m = des_alpha / eff_arr
        alloc = pinv @ np.array([des_f, des_m[0], des_m[1], des_m[2]])
        u_cmd[i] = np.clip(alloc, 0.05, 0.98)

        if i == 0:
            u_lag = u_cmd[0].copy()
        else:
            prev_idx = i - 1 - delay_steps
            u_del = u_cmd[prev_idx] if prev_idx >= 0 else u_cmd[0]
            e = np.where(u_del > u_lag, e_up, e_dn)
            u_lag = e * u_lag + (1.0 - e) * u_del

        f_motor = (1.0 - a) * u_lag + a * u_lag * u_lag
        fz_i = -thrust_per_kg * float(np.sum(f_motor)) - 0.35 * vz_cur
        f_z[i] = fz_i
        wdot_i = np.array(
            [
                eff[0] * float(-g.y @ f_motor) - damp[0] * w_cur[0],
                eff[1] * float(g.x @ f_motor) - damp[1] * w_cur[1],
                eff[2] * float(g.spin @ f_motor) - damp[2] * w_cur[2],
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
        f_z=f_z + rng.normal(0.0, 0.25, size=f_z.shape),
        w_z=w_z,
        voltage=voltage,
        stretch=np.zeros(n, dtype=np.int64),
        rate_hz=rate_hz,
        motor_rate_hz=rate_hz,
        dynamic=True,
        dgyro_cutoff_hz=None,
        accel_cutoff_hz=None,
        w_z_source="ground velocity",
        thr_mdl_fac=0.0,
        hover_thrust=hover_f,
        w_sp=w_sp,
        v_xy=v_xy,
    )
    return samples, g


def test_effective_command_asymmetric_exact_step_response():
    """Spin-up follows tau_m_up, spin-down follows tau_m_down, and equal taus match symmetric."""
    rate_hz = 250.0
    t = np.arange(500, dtype=np.float64) / rate_hz
    u = np.full((500, 2), 0.2, dtype=np.float64)
    u[50:250, :] = 0.8
    stretch = np.zeros(500, dtype=np.int64)

    sym_ref = effective_command(u, t, stretch, tau_d=0.0, tau_m=0.040)
    sym_eq = effective_command(u, t, stretch, tau_d=0.0, tau_m=0.040, tau_m_down=0.040)
    assert np.allclose(sym_ref, sym_eq, atol=1e-12)

    asym = effective_command(u, t, stretch, tau_d=0.0, tau_m=0.020, tau_m_down=0.080)
    # 0.020 s (5 steps) after step up at k=50: should reach ~1 - e^-1 = 63.2% of step
    frac_up = (asym[55, 0] - 0.2) / 0.6
    assert frac_up == pytest.approx(1.0 - math.exp(-1.0), abs=0.02)
    # 0.020 s (5 steps) after step down at k=250: should drop only ~1 - e^-0.25 = 22.1%
    frac_dn = (0.8 - asym[255, 0]) / 0.6
    assert frac_dn == pytest.approx(1.0 - math.exp(-0.25), abs=0.02)


def test_fit_model_identifies_asymmetric_motor_dynamics():
    """fit_model detects asymmetric motor spin-up/spin-down when present and stays symmetric
    when the plant is symmetric."""
    s_asym, g_asym = _asym_synth_flight(seed=1, tau_d=0.010, tau_up=0.020, tau_down=0.080)
    fit_asym = fit_model([(s_asym, g_asym)], bootstrap=30, seed=0)
    assert fit_asym.motor_asymmetric is True
    assert fit_asym.tau_m_up is not None and fit_asym.tau_m_down is not None
    assert fit_asym.tau_m_up == pytest.approx(0.020, abs=0.008)
    assert fit_asym.tau_m_down == pytest.approx(0.080, abs=0.012)
    assert fit_asym.tau_m_down > fit_asym.tau_m_up + 0.02

    # Asymmetric predict matches the asymmetric flight better than symmetric average lag
    p_asym = predict(
        s_asym, g_asym,
        {**fit_asym.values, "tau_m_up": fit_asym.tau_m_up, "tau_m_down": fit_asym.tau_m_down},
    )
    p_sym = predict(s_asym, g_asym, fit_asym.values)
    err_asym = float(np.sqrt(np.mean((p_asym.predicted["x"] - p_asym.measured["x"]) ** 2)))
    err_sym = float(np.sqrt(np.mean((p_sym.predicted["x"] - p_sym.measured["x"]) ** 2)))
    assert err_asym < err_sym

    # Symmetric plant must NOT trigger false asymmetry
    s_sym, g_sym = _asym_synth_flight(seed=2, tau_d=0.010, tau_up=0.040, tau_down=0.040)
    fit_sym = fit_model([(s_sym, g_sym)], bootstrap=30, seed=0)
    assert fit_sym.motor_asymmetric is False
    assert fit_sym.tau_m_up is None and fit_sym.tau_m_down is None
    assert fit_sym.values["tau_m"] == pytest.approx(0.040, abs=0.005)


def test_asymmetric_lag_without_setpoints_is_not_held_to_the_thrust_channels():
    """One lag fitted to the thrust channel reads the mean of a lag up and a lag down 9 ms short
    here: a thrust lag below the joint one is no closed-loop bias, and does not hold the fit."""
    s, g = _asym_synth_flight(seed=1, tau_d=0.010, tau_up=0.030, tau_down=0.060)
    fit = fit_model([(dataclasses.replace(s, w_sp=None), g)], bootstrap=30, seed=0)
    assert "thrust_lag_s" not in fit.lag_diagnostics
    assert fit.motor_asymmetric is True
    assert fit.tau_m_up == pytest.approx(0.030, abs=0.006)
    assert fit.tau_m_down == pytest.approx(0.060, abs=0.008)
    assert fit.values["lag_total"] == pytest.approx(0.055, abs=0.003)


def test_asymmetric_motor_flows_to_physical_gazebo_and_matlab_export():
    """Optional tau_m_up / tau_m_down coefficients flow cleanly to Physical, Gazebo SDF,
    and MATLAB dynamics export."""
    model = _model(
        tau_m_up=Coefficient(0.020, "s", "B", "identified", (0.017, 0.023)),
        tau_m_down=Coefficient(0.080, "s", "B", "identified", (0.072, 0.088)),
    )
    phys, exported, _ = physical(model)
    assert phys.lag_up_s == pytest.approx(0.020)
    assert phys.lag_down_s == pytest.approx(0.080)

    gz = gazebo.export(model, ExportOptions(name="asym_quad"))
    sdf = gz.files["model/asym_quad/model.sdf"]
    assert "<timeConstantUp>0.02</timeConstantUp>" in sdf
    assert "<timeConstantDown>0.08</timeConstantDown>" in sdf

    ml = matlab.export(model, ExportOptions(name="asym_quad"))
    params_m = ml.files["asym_quad_params.m"]
    dyn_m = ml.files["asym_quad_dynamics.m"]
    assert "p.tau_m_up = 0.02" in params_m
    assert "p.tau_m_down = 0.08" in params_m
    assert "tau_m_up" in dyn_m and "tau_m_down" in dyn_m
