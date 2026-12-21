"""Tests for closed-loop instrumental variables (2SLS) in fixed-wing model identification."""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest
from scipy.signal import sosfilt, sosfilt_zi

from spectra_flight.engine.analyzers.model import fixed_wing as fw
from spectra_flight.engine.filters import lowpass as causal_lowpass


def _closed_loop_fw_samples(
    *,
    gyro_noise: float = 0.05,
    att_noise: float = 0.015,
    dgyro_hz: float = 20.0,
    duration_s: float = 150.0,
    l_da: float = 3.0,
    l_p: float = 8.0,
    m_de: float = 1.5,
    m_q: float = 5.0,
    m_alpha: float = -0.35,
    n_dr: float = 0.15,
    n_r: float = 0.8,
    kp_rate: tuple[float, float, float] = (0.05, 0.25, 0.25),
    with_setpoints: bool = True,
    constant_setpoints: bool = False,
    seed: int = 42,
) -> tuple[fw.FWModelSamples, dict[str, float]]:
    """Build a synthetic closed-loop FW dataset with gyro noise fed back into control surfaces."""
    rng = np.random.default_rng(seed)
    fs = 100.0
    dt = 1.0 / fs
    n = int(round(duration_s * fs))
    t = np.arange(n, dtype=np.float64) * dt
    v = 10.0 + 1.5 * np.sin(2.0 * math.pi * 0.05 * t)
    qbar = 0.5 * fw.RHO_SEA_LEVEL * v * v

    stick = np.zeros((n, 3), dtype=np.float64)
    k_ev = 0
    t0 = 3.0
    while t0 + 1.5 < duration_s - 2.0:
        ax = k_ev % 3
        amp = 0.8 if ax < 2 else 0.6
        sgn = 1.0 if (k_ev // 3) % 2 == 0 else -1.0
        stick[(t >= t0) & (t < t0 + 0.6), ax] = sgn * amp
        stick[(t >= t0 + 0.6) & (t < t0 + 1.2), ax] = -sgn * amp
        t0 += 4.5
        k_ev += 1

    alpha_true = math.radians(2.0) + math.radians(3.0) * np.sin(2.0 * math.pi * 0.13 * t)
    gnoise = rng.normal(0.0, gyro_noise, (n, 3))
    anoise = rng.normal(0.0, att_noise, (n, 3))
    w_true = np.zeros((n, 3), dtype=np.float64)
    ang = np.zeros((n, 3), dtype=np.float64)
    w_sp = np.zeros((n, 3), dtype=np.float64)
    surf = np.zeros((n, 3), dtype=np.float64)
    integ = np.zeros(3, dtype=np.float64)
    ctrl_true = np.array([l_da, m_de, n_dr], dtype=np.float64)
    damp_true = np.array([l_p, m_q, n_r], dtype=np.float64)
    kp = np.array(kp_rate, dtype=np.float64)

    for k in range(n):
        w_n = w_true[k] + gnoise[k]
        ang_n = ang[k] + anoise[k]
        sp_k = stick[k] - 1.5 * ang_n
        w_sp[k] = sp_k
        err = sp_k - w_n
        integ = np.clip(integ + 0.4 * err * dt, -0.5, 0.5)
        u_cmd = np.clip(kp * err + integ, -0.95, 0.95)
        surf[k] = u_cmd
        acc = qbar[k] * (ctrl_true * u_cmd - damp_true * (w_true[k] / v[k]))
        acc[1] += qbar[k] * m_alpha * alpha_true[k]
        if k + 1 < n:
            w_true[k + 1] = w_true[k] + acc * dt
            ang[k + 1] = ang[k] + w_true[k] * dt

    w_meas = w_true + gnoise
    raw_d = np.gradient(w_meas, dt, axis=0)
    sos_dg = causal_lowpass(dgyro_hz, fs)
    assert sos_dg is not None
    wdot_meas = np.empty_like(raw_d)
    for ax in range(3):
        wdot_meas[:, ax], _ = sosfilt(sos_dg, raw_d[:, ax], zi=sosfilt_zi(sos_dg) * raw_d[0, ax])

    sp_out: np.ndarray | None
    if not with_setpoints:
        sp_out = None
    elif constant_setpoints:
        sp_out = np.zeros((n, 3), dtype=np.float64)
    else:
        sp_out = w_sp

    samples = fw.FWModelSamples(
        t=t,
        stretch=np.zeros(n, dtype=np.int64),
        v_tas=v,
        rho=np.full(n, fw.RHO_SEA_LEVEL),
        qbar=qbar,
        rates=w_meas,
        ang_accel=wdot_meas,
        surfaces=surf,
        alpha=alpha_true,
        az_b=None,
        rate_hz=fs,
        v_ref=float(np.median(v)),
        surface_map_note="synth_closed_loop",
        rho_source="isa_default",
        dgyro_cutoff_hz=dgyro_hz,
        rate_sp=sp_out,
    )
    truth = {
        "roll_ctrl_eff": l_da,
        "roll_damp": l_p,
        "pitch_ctrl_eff": m_de,
        "pitch_damp": m_q,
        "pitch_alpha": m_alpha,
        "yaw_ctrl_eff": n_dr,
        "yaw_damp": n_r,
    }
    return samples, truth


def test_fw_iv_removes_closed_loop_gyro_bias(monkeypatch):
    samples, truth = _closed_loop_fw_samples(seed=42)

    fit_iv = fw.fit_fw_model([samples], None)
    grades_iv = fw.grade_fw_fit(fit_iv)

    monkeypatch.setattr(fw, "INSTRUMENTS", False)
    fit_ols = fw.fit_fw_model([samples], None)

    for axis in ("roll", "pitch", "yaw"):
        af_iv = fit_iv.axes[axis]
        af_ols = fit_ols.axes[axis]
        assert af_iv.method == "instruments"
        assert af_iv.first_stage_f is not None and af_iv.first_stage_f >= fw.IV_MIN_F
        assert af_iv.r2_iv is not None and af_iv.r2_iv > 0.85
        assert af_iv.r2_rate is not None and af_iv.r2_rate > 0.85
        assert af_ols.method == "ols"

        # IV must recover true control effectiveness & damping far better than biased OLS
        ck, dk = af_iv.ctrl_key, af_iv.damp_key
        assert af_iv.ctrl_val == pytest.approx(truth[ck], rel=0.15)
        assert af_iv.damp_val == pytest.approx(truth[dk], rel=0.15)
        assert abs(af_iv.ctrl_val - truth[ck]) < 0.5 * abs(af_ols.ctrl_val - truth[ck])
        assert abs(af_iv.damp_val - truth[dk]) < 0.5 * abs(af_ols.damp_val - truth[dk])
        assert grades_iv[ck].grade in ("A", "B")
        assert grades_iv[dk].grade in ("A", "B")

        # Block-bootstrap CIs must be finite and bracket a realistic interval
        assert af_iv.ctrl_ci is not None and af_iv.ctrl_ci[0] < af_iv.ctrl_ci[1]
        assert af_iv.damp_ci is not None and af_iv.damp_ci[0] < af_iv.damp_ci[1]

    # Pitch alpha derivative recovered cleanly under closed-loop IV
    assert fit_iv.axes["pitch"].alpha_val == pytest.approx(truth["pitch_alpha"], rel=0.25)


def test_fw_iv_fallback_without_or_with_constant_or_weak_setpoints(monkeypatch):
    s_no_sp, _ = _closed_loop_fw_samples(with_setpoints=False, seed=7)
    fit_no_sp = fw.fit_fw_model([s_no_sp], None)
    for ax in ("roll", "pitch", "yaw"):
        assert fit_no_sp.axes[ax].method == "ols"
        assert fit_no_sp.axes[ax].method_note == fw.NO_SETPOINTS_NOTE

    s_const, _ = _closed_loop_fw_samples(constant_setpoints=True, seed=7)
    fit_const = fw.fit_fw_model([s_const], None)
    for ax in ("roll", "pitch", "yaw"):
        assert fit_const.axes[ax].method == "ols"
        assert "excitation too low" in fit_const.axes[ax].method_note

    # One flight missing setpoints forces OLS on the joint fit
    s_with_sp, _ = _closed_loop_fw_samples(with_setpoints=True, seed=8)
    fit_mixed = fw.fit_fw_model([s_with_sp, s_no_sp], None)
    for ax in ("roll", "pitch", "yaw"):
        assert fit_mixed.axes[ax].method == "ols"
        assert fit_mixed.axes[ax].method_note == fw.NO_SETPOINTS_NOTE

    # Unreasonably high F threshold forces weak-instrument fallback with diagnostic note
    monkeypatch.setattr(fw, "IV_MIN_F", 1e9)
    fit_weak = fw.fit_fw_model([s_with_sp], None)
    for ax in ("roll", "pitch", "yaw"):
        assert fit_weak.axes[ax].method == "ols"
        assert "weak rate-setpoint instruments" in fit_weak.axes[ax].method_note
        assert "< 1e+09" in fit_weak.axes[ax].method_note

    # Failing only rho^2 must NOT claim F failed
    monkeypatch.setattr(fw, "IV_MIN_F", 1.0)
    monkeypatch.setattr(fw, "IV_MIN_RHO2", 0.9999)
    fit_rho = fw.fit_fw_model([s_with_sp], None)
    for ax in ("roll", "pitch", "yaw"):
        note = fit_rho.axes[ax].method_note
        assert fit_rho.axes[ax].method == "ols"
        assert "< 1" not in note
        assert "rho²=" in note and "< 0.9999" in note


def test_fw_samples_distinguishes_all_nan_airspeed_topic():
    """An airspeed_validated topic containing only NaNs produces a clear N/A message."""
    from spectra_flight.engine.analyzers.base import AnalysisContext, NotApplicable
    from spectra_flight.engine.results import Segment
    from spectra_flight.engine.segments import FlightSegments
    from spectra_flight.engine.signals import FlightLog
    from spectra_flight.engine.vehicle import VehicleInfo

    t = np.linspace(0.0, 20.0, 100)
    topics = {
        ("airspeed_validated", 0): {
            "timestamp": t,
            "true_airspeed_m_s": np.full(len(t), np.nan),
            "indicated_airspeed_m_s": np.full(len(t), np.nan),
        }
    }
    log = FlightLog(
        path=None, duration_s=20.0, start_time_utc=None, topics=topics,
        logged_topics=list(topics), params={}, default_params={}, changed_params=[],
        messages=[], info={}, dropouts=[],
    )
    ctx = AnalysisContext(
        log=log,
        vehicle=VehicleInfo("fixed_wing", False, 13100, 0, [], "v1.17.0", "CUAV_NORA", "PX4", "t"),
        segments=FlightSegments(
            armed=[Segment("armed", "armed", 0.0, 20.0)],
            in_air=[Segment("in_air", "in_air", 1.0, 19.0)],
            modes=[],
        ),
        vehicle_data=None,
    )
    with pytest.raises(NotApplicable, match="no finite airspeed readings"):
        fw.fw_model_samples(ctx)


def test_fw_grade_uses_iv_and_rate_r2_not_negative_raw_accel_r2():
    af_good = fw.FWAxisFit(
        axis="roll", ctrl_key="roll_ctrl_eff", damp_key="roll_damp", alpha_key=None,
        ctrl_val=3.1, ctrl_ci=(2.9, 3.3), damp_val=8.0, damp_ci=(7.4, 8.6),
        alpha_val=None, alpha_ci=None, trims_per_pa=[0.0], r2=-0.35, n_samples=1000,
        servo_std=0.1, rate_std=0.3, alpha_std=0.0, alpha_used=False, alpha_reason="",
        skip_reason="", method="instruments", first_stage_f=90.0, first_stage_rho2=0.3,
        r2_iv=0.92, r2_rate=0.95,
    )
    af_bad = dataclasses.replace(af_good, r2_iv=0.08, r2_rate=-0.5)
    assert fw._axis_grade_r2(af_good) == pytest.approx(0.92)
    assert fw._axis_grade_r2(af_bad) == pytest.approx(-0.5)

    empty_lift = fw.FWLiftFit(None, None, None, None, 0.0, 0, "none")
    fit_good = fw.FWModelFit(
        axes={"roll": af_good}, lift=empty_lift, v_refs=[10.0],
        trims_rad_s2=[[0.0, None, None]], plot_t={}, plot_measured={}, plot_predicted={},
    )
    fit_bad = dataclasses.replace(fit_good, axes={"roll": af_bad})
    assert fw.grade_fw_fit(fit_good)["roll_ctrl_eff"].grade == "A"
    assert fw.grade_fw_fit(fit_bad)["roll_ctrl_eff"].grade == "none"


def test_fw_servo_lag_identification_and_zero_lag_preservation():
    """fit_fw_model recovers a true 30 ms control-surface servo lag and keeps 0.0 when lag is 0."""
    s0, truth = _closed_loop_fw_samples(with_setpoints=False, seed=11)
    fit0 = fw.fit_fw_model([s0], None)
    assert fit0.servo_lag_s == 0.0

    dt = 1.0 / s0.rate_hz
    tau_true = 0.030
    alpha_l = math.exp(-dt / tau_true)
    u_cmd = s0.surfaces.copy()
    delta = u_cmd.copy()
    for k in range(1, len(delta)):
        delta[k] = alpha_l * delta[k - 1] + (1.0 - alpha_l) * u_cmd[k - 1]
    qbar = s0.qbar
    v = s0.v_tas
    ang_accel = np.column_stack([
        qbar * (truth["roll_ctrl_eff"] * delta[:, 0] - truth["roll_damp"] * s0.rates[:, 0] / v),
        qbar * (
            truth["pitch_ctrl_eff"] * delta[:, 1]
            - truth["pitch_damp"] * s0.rates[:, 1] / v
            + truth["pitch_alpha"] * s0.alpha
        ),
        qbar * (truth["yaw_ctrl_eff"] * delta[:, 2] - truth["yaw_damp"] * s0.rates[:, 2] / v),
    ])
    s_lag = dataclasses.replace(s0, surfaces=u_cmd, ang_accel=ang_accel)
    fit_lag = fw.fit_fw_model([s_lag], None)
    assert fit_lag.servo_lag_s == pytest.approx(tau_true, abs=0.010)
    assert fit_lag.axes["roll"].ctrl_val == pytest.approx(truth["roll_ctrl_eff"], rel=0.10)
    assert fit_lag.axes["pitch"].ctrl_val == pytest.approx(truth["pitch_ctrl_eff"], rel=0.10)

    vals = {
        "roll_ctrl_eff": fit_lag.axes["roll"].ctrl_val,
        "roll_damp": fit_lag.axes["roll"].damp_val,
        "pitch_ctrl_eff": fit_lag.axes["pitch"].ctrl_val,
        "pitch_damp": fit_lag.axes["pitch"].damp_val,
        "pitch_alpha": fit_lag.axes["pitch"].alpha_val,
        "yaw_ctrl_eff": fit_lag.axes["yaw"].ctrl_val,
        "yaw_damp": fit_lag.axes["yaw"].damp_val,
        "servo_lag": fit_lag.servo_lag_s,
    }
    p_lag = fw.predict_fw(s_lag, vals)
    p_nolag = fw.predict_fw(s_lag, {k: v for k, v in vals.items() if k != "servo_lag"})
    rms_lag = float(np.sqrt(np.mean((p_lag.predicted["x"] - p_lag.measured["x"]) ** 2)))
    rms_nolag = float(np.sqrt(np.mean((p_nolag.predicted["x"] - p_nolag.measured["x"]) ** 2)))
    assert rms_lag < 0.35 * rms_nolag
