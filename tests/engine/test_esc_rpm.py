"""M6.3: esc_status rotor-RPM ingestion, direct motor ID, omega^2 regressors, and ESC health."""

from __future__ import annotations

import dataclasses
import json

import numpy as np
import pytest

from spectra_flight.engine import topic_map
from spectra_flight.engine.analyzers import model as model_analyzer
from spectra_flight.engine.analyzers import summary as summary_analyzer
from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.model.esc_motor import (
    identify_motor_from_log,
    identify_motor_from_rpm,
)
from spectra_flight.engine.analyzers.model.fit import effective_command, fit_model
from spectra_flight.engine.analyzers.model.grade import grade_fit
from spectra_flight.engine.analyzers.model.samples import (
    RPM_TO_RAD_S,
    esc_slot_map,
    model_samples,
    within,
)
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.rotors import rotor_geometry
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import MODEL_KNOBS, model_flight_log


def _ctx(log):
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log))


def _attach_esc_status(
    log,
    *,
    tau_d: float | None = None,
    tau_m_up: float | None = None,
    tau_m_down: float | None = None,
    omega_max_rad_s: float = 1200.0,
    curve_mode: str = "thrust_matched",  # "thrust_matched" | "linear" | "quadratic"
    a_true: float | None = None,
    volt_exp: float | None = None,
    esc_rate_hz: float = 200.0,
    slot_permutation: tuple[int, ...] = (0, 1, 2, 3),
    include_vit: bool = True,
    round_robin_hz: float | None = None,
    rpm_noise_std: float = 5.0,
    seed: int = 42,
):
    """Attach a physically consistent ``esc_status`` topic to a synthetic ``model_flight_log``."""
    rng = np.random.default_rng(seed)
    tau_d = MODEL_KNOBS["tau_d"] if tau_d is None else tau_d
    tau_m_up = MODEL_KNOBS["tau_m"] if tau_m_up is None else tau_m_up
    tau_m_down = tau_m_up if tau_m_down is None else tau_m_down
    a_true = MODEL_KNOBS["a"] if a_true is None else a_true
    volt_exp = MODEL_KNOBS["volt_exp"] if volt_exp is None else volt_exp

    mot = log.topics[("actuator_motors", 0)]
    tm = np.asarray(mot["timestamp"], dtype=np.float64)
    fac = float(log.params.get("THR_MDL_FAC", 0.0))
    from spectra_flight.engine.analyzers.model.samples import esc_command

    n_rot = len(slot_permutation)
    u_raw = np.stack([np.asarray(mot[f"control[{i}]"], dtype=np.float64) for i in range(n_rot)], 1)
    u_esc = esc_command(u_raw, fac)

    t_esc = np.arange(tm[0], tm[-1], 1.0 / esc_rate_hz)
    u_grid = np.stack([np.interp(t_esc, tm, u_esc[:, i]) for i in range(n_rot)], axis=1)
    ub = effective_command(
        u_grid, t_esc, np.zeros(len(t_esc), dtype=np.int64), tau_d, tau_m_up, tau_m_down
    )

    bat = log.topics.get(("battery_status", 0))
    v_scale = np.ones((len(t_esc), 1), dtype=np.float64)
    v_esc = np.full(len(t_esc), 16.0, dtype=np.float64)
    if bat is not None:
        v_esc = np.interp(t_esc, bat["timestamp"], bat["voltage_v"])
        v_ref = float(np.median(v_esc))
        if v_ref > 0.0 and volt_exp != 0.0:
            v_scale = ((v_esc / v_ref) ** (0.5 * volt_exp))[:, None]

    if curve_mode == "thrust_matched":
        # T ~ omega^2 = T_max * ((1 - a)*ub + a*ub^2) * (V/V_ref)^c
        f_u = np.maximum((1.0 - a_true) * ub + a_true * ub * ub, 0.0)
        omega = omega_max_rad_s * np.sqrt(f_u) * v_scale
    elif curve_mode == "linear":
        omega = (200.0 + (omega_max_rad_s - 200.0) * ub) * v_scale
    elif curve_mode == "quadratic":
        omega = (150.0 + 700.0 * ub + (omega_max_rad_s - 850.0) * ub * ub) * v_scale
    else:
        raise ValueError(curve_mode)

    rpm_true = omega / RPM_TO_RAD_S
    noisy = np.maximum(rpm_true + rng.normal(0.0, rpm_noise_std, rpm_true.shape), 0.0)
    rpm_noisy = np.where(ub > 0.01, noisy, 0.0)

    n = len(t_esc)
    topic: dict[str, np.ndarray] = {
        "timestamp": t_esc,
        "esc_count": np.full(n, n_rot, dtype=np.uint8),
        "esc_online_flags": np.full(n, (1 << n_rot) - 1, dtype=np.uint16),
        "esc_armed_flags": np.full(n, (1 << n_rot) - 1, dtype=np.uint16),
    }

    # Optional DroneCAN-style round-robin per-ESC timestamp downsampling
    rr_stride = max(1, int(round(esc_rate_hz / round_robin_hz))) if round_robin_hz else 1
    for slot, m_idx in enumerate(slot_permutation):
        rpm_col = rpm_noisy[:, m_idx].copy()
        ts_us = (t_esc * 1e6 + 1_000_000.0).astype(np.uint64)
        if rr_stride > 1:
            # Hold each ESC's value between its staggered update ticks
            held_idx = (np.arange(n) - slot) // rr_stride * rr_stride + slot
            held_idx = np.clip(held_idx, 0, n - 1)
            rpm_col = rpm_col[held_idx]
            ts_us = ts_us[held_idx]
        topic[f"esc[{slot}].esc_rpm"] = rpm_col.astype(np.int32)
        topic[f"esc[{slot}].actuator_function"] = np.full(n, 101 + m_idx, dtype=np.uint8)
        topic[f"esc[{slot}].timestamp"] = ts_us
        topic[f"esc[{slot}].esc_errorcount"] = np.zeros(n, dtype=np.uint32)
        topic[f"esc[{slot}].failures"] = np.zeros(n, dtype=np.uint16)
        if include_vit:
            topic[f"esc[{slot}].esc_voltage"] = v_esc.astype(np.float32)
            topic[f"esc[{slot}].esc_current"] = (2.0 + 18.0 * ub[:, m_idx]).astype(np.float32)
            topic[f"esc[{slot}].esc_temperature"] = (30.0 + 15.0 * ub[:, m_idx]).astype(np.float32)
        else:
            topic[f"esc[{slot}].esc_voltage"] = np.zeros(n, dtype=np.float32)
            topic[f"esc[{slot}].esc_current"] = np.zeros(n, dtype=np.float32)
            topic[f"esc[{slot}].esc_temperature"] = np.zeros(n, dtype=np.float32)

    return dataclasses.replace(log, topics={**log.topics, ("esc_status", 0): topic})


# --- 1. topic_map & samples ingestion ---------------------------------------------------------


def test_esc_topic_map_and_permuted_slot_ingestion():
    base = model_flight_log(duration_s=60.0, gyro_feedback_noise=0.0)
    # Permuted wiring matching real PX4 DShot logs (e.g. 7298cf23: [2, 1, 0, 3])
    log = _attach_esc_status(base, slot_permutation=(2, 1, 0, 3), include_vit=True)
    assert topic_map.resolve(log, "esc.rpm0") == "esc_status.esc[0].esc_rpm"
    assert topic_map.resolve(log, "esc.voltage3") == "esc_status.esc[3].esc_voltage"
    assert topic_map.resolve(log, "esc.current2") == "esc_status.esc[2].esc_current"
    assert topic_map.resolve(log, "esc.temperature1") == "esc_status.esc[1].esc_temperature"

    slots = esc_slot_map(log, (0, 1, 2, 3))
    assert slots == {0: 2, 1: 1, 2: 0, 3: 3}

    s = model_samples(_ctx(log))
    assert s.esc_rpm is not None and s.esc_rpm.shape == s.u.shape
    assert s.esc_voltage is not None and s.esc_voltage.shape == s.u.shape
    assert s.esc_current is not None and s.esc_current.shape == s.u.shape
    assert s.esc_temperature is not None and s.esc_temperature.shape == s.u.shape
    assert s.esc_rate_hz == pytest.approx(200.0, rel=0.05)

    # Motor 0's ingested RPM must correlate best with motor 0's command, not slot 0's (motor 2)
    corrs = [float(np.corrcoef(s.u[:, 0], s.esc_rpm[:, j])[0, 1]) for j in range(4)]
    assert int(np.argmax(corrs)) == 0

    # within() slices ESC arrays consistently
    sub = within(s, [(float(s.t[10]), float(s.t[110]))])
    assert sub.esc_rpm is not None and sub.esc_rpm.shape == sub.u.shape
    assert sub.esc_voltage is not None and sub.esc_voltage.shape == sub.u.shape


def test_dshot_zero_vit_returns_none_and_round_robin_measures_per_motor_rate():
    base = model_flight_log(duration_s=60.0, gyro_feedback_noise=0.0)
    log = _attach_esc_status(
        base, esc_rate_hz=200.0, round_robin_hz=20.0, include_vit=False
    )
    s = model_samples(_ctx(log))
    assert s.esc_rpm is not None
    assert s.esc_voltage is None
    assert s.esc_current is None
    assert s.esc_temperature is None
    # Topic publishes at 200 Hz, but each ESC updates at 20 Hz via esc[i].timestamp
    assert s.esc_topic_rate_hz == pytest.approx(200.0, rel=0.05)
    assert s.esc_rate_hz == pytest.approx(20.0, rel=0.10)


# --- 2. Direct motor identification from RPM --------------------------------------------------


def test_direct_rpm_id_recovers_delay_lag_curve_and_splits_lags():
    base = model_flight_log(
        duration_s=80.0, tau_d=0.014, tau_m=0.042, a=0.35, volt_exp=1.0
    )
    log = _attach_esc_status(
        base, tau_d=0.014, tau_m_up=0.042, tau_m_down=0.042, a_true=0.35,
        volt_exp=1.0, omega_max_rad_s=1400.0, curve_mode="linear",
    )
    s = model_samples(_ctx(log))
    em = identify_motor_from_rpm(s, bootstrap=80, seed=1)
    assert em is not None
    assert em.r2 > 0.99
    assert em.tau_d == pytest.approx(0.014, abs=0.002)
    assert em.tau_m == pytest.approx(0.042, abs=0.003)
    assert em.asymmetric is False
    assert em.lag_split is True
    assert em.omega_max_rad_s == pytest.approx(1400.0, rel=0.03)
    assert em.voltage_fitted is True
    assert em.voltage_exp == pytest.approx(0.5, abs=0.08)


def test_direct_rpm_id_recovers_asymmetric_spin_up_and_spin_down():
    base = model_flight_log(duration_s=80.0, tau_d=0.008, tau_m=0.045)
    log = _attach_esc_status(
        base, tau_d=0.008, tau_m_up=0.022, tau_m_down=0.072,
        omega_max_rad_s=1300.0, curve_mode="linear", volt_exp=0.0,
    )
    s = model_samples(_ctx(log))
    em = identify_motor_from_rpm(s, bootstrap=60, seed=2)
    assert em is not None
    assert em.asymmetric is True
    assert em.tau_d == pytest.approx(0.008, abs=0.0025)
    assert em.tau_m_up == pytest.approx(0.022, abs=0.004)
    assert em.tau_m_down == pytest.approx(0.072, abs=0.006)
    assert em.r2 > 0.995


def test_direct_rpm_id_recovers_quadratic_curve():
    base = model_flight_log(duration_s=80.0, tau_d=0.010, tau_m=0.035)
    log = _attach_esc_status(
        base, tau_d=0.010, tau_m_up=0.035, omega_max_rad_s=1500.0,
        curve_mode="quadratic", volt_exp=0.0,
    )
    s = model_samples(_ctx(log))
    em = identify_motor_from_rpm(s, bootstrap=40, seed=3)
    assert em is not None
    assert len(em.curve_coeffs) == 3
    assert em.omega_max_rad_s == pytest.approx(1500.0, rel=0.04)
    assert em.r2 > 0.995


# --- 3. RPM-driven (omega^2) regressors in fit.py --------------------------------------------


def test_fit_model_uses_omega_squared_regressors_at_50hz_plus():
    base = model_flight_log(
        duration_s=80.0, tau_d=0.015, tau_m=0.040, a=0.30, volt_exp=1.0
    )
    log = _attach_esc_status(
        base, tau_d=0.015, tau_m_up=0.040, a_true=0.30, volt_exp=1.0,
        omega_max_rad_s=1200.0, curve_mode="thrust_matched", esc_rate_hz=200.0,
        slot_permutation=(3, 1, 0, 2),
    )
    s = model_samples(_ctx(log))
    g = rotor_geometry(log.params, None)

    fit = fit_model([(s, g)], bootstrap=80, seed=0)
    assert fit.regressor_source == "esc_rpm"
    assert fit.esc_motor is not None
    assert fit.lag_split is True

    t_max, (ixx, iyy, izz) = MODEL_KNOBS["t_max_n"], MODEL_KNOBS["inertia"]
    assert fit.values["tau_d"] == pytest.approx(0.015, abs=0.0025)
    assert fit.values["tau_m"] == pytest.approx(0.040, abs=0.003)
    assert fit.values["thrust_per_kg"] == pytest.approx(t_max / MODEL_KNOBS["mass_kg"], rel=0.06)
    assert fit.values["eff_x"] == pytest.approx(t_max / ixx, rel=0.06)
    assert fit.values["eff_y"] == pytest.approx(t_max / iyy, rel=0.06)
    assert fit.values["eff_z"] == pytest.approx(t_max * MODEL_KNOBS["kappa"] / izz, rel=0.08)
    assert fit.values["damp_x"] == pytest.approx(MODEL_KNOBS["damping"][0], rel=0.10)
    assert fit.values["damp_y"] == pytest.approx(MODEL_KNOBS["damping"][1], rel=0.10)
    assert fit.values["a"] == pytest.approx(0.30, abs=0.06)
    assert fit.values["c"] == pytest.approx(1.0, abs=0.15)
    grades = grade_fit(fit)
    assert grades["tau_d"].grade in ("A", "B")
    assert grades["tau_m"].grade in ("A", "B")
    assert grades["eff_x"].grade in ("A", "B")

    # Explicit opt-out falls back to command-driven regressors
    fit_cmd = fit_model([(s, g)], bootstrap=20, seed=0, use_rpm=False)
    assert fit_cmd.regressor_source == "command"
    assert fit_cmd.esc_motor is None


def test_fit_model_keeps_command_mode_below_50hz_and_errors_if_forced():
    base = model_flight_log(duration_s=60.0, gyro_feedback_noise=0.0)
    log = _attach_esc_status(base, esc_rate_hz=20.0, include_vit=False)
    s = model_samples(_ctx(log))
    g = rotor_geometry(log.params, None)
    assert s.esc_rate_hz < 50.0

    fit = fit_model([(s, g)], bootstrap=20, seed=0)
    assert fit.regressor_source == "command"
    assert fit.esc_motor is not None  # direct ID still captured for inspection

    with pytest.raises(ValueError, match=">= 50 Hz"):
        fit_model([(s, g)], bootstrap=0, use_rpm=True)


def test_model_analyzer_reports_rpm_measures_and_findings():
    base = model_flight_log(duration_s=60.0, gyro_feedback_noise=0.0)
    log = _attach_esc_status(base, esc_rate_hz=200.0)
    results, _ = analyze_log(log, analyzers=[model_analyzer.ANALYZER])
    known = {info.name for info in model_analyzer.MEASURES}
    assert set(results.measures) <= known
    assert "model.esc_rpm_r2" in results.measures
    assert "model.omega_max_rad_s" in results.measures
    by_id = {f.id: f for f in results.findings}
    assert "esc_status" in by_id["model.motor"].detail
    assert "ω²" in by_id["model.thrust"].detail


# --- 4. ESC RPM-tracking & dropout health checks ---------------------------------------------


def test_summary_esc_health_passes_on_clean_esc_log():
    base = model_flight_log(duration_s=60.0, gyro_feedback_noise=0.0)
    log = _attach_esc_status(base, esc_rate_hz=100.0, include_vit=True)
    results, _ = analyze_log(log, analyzers=[summary_analyzer.ANALYZER])
    by_id = {f.id: f for f in results.findings}
    assert "summary.esc_dropouts" in by_id
    assert "summary.esc_rpm_tracking" in by_id
    assert by_id["summary.esc_dropouts"].level == "pass"
    assert by_id["summary.esc_rpm_tracking"].level == "pass"
    assert results.measures["summary.esc_dropout_s"] == 0.0
    assert results.measures["summary.esc_rpm_tracking_error_pct"] < 5.0
    assert "°C" in by_id["summary.esc_dropouts"].detail
    # Plain JSON serializable
    json.dumps(results.measures, allow_nan=False)


def test_summary_esc_health_detects_dropouts_and_tracking_fault():
    base = model_flight_log(duration_s=60.0, gyro_feedback_noise=0.0)
    log = _attach_esc_status(base, esc_rate_hz=100.0, include_vit=False)
    esc = dict(log.topics[("esc_status", 0)])
    t = esc["timestamp"]

    # Inject a 1.5 s zero-RPM dropout on ESC 1 while commanded in flight (t in 30..31.5 s)
    rpm1 = esc["esc[1].esc_rpm"].copy()
    rpm1[(t >= 30.0) & (t < 31.5)] = 0
    esc["esc[1].esc_rpm"] = rpm1

    # Degrade ESC 2 steady RPM by -25% throughout flight -> poor RPM tracking
    esc["esc[2].esc_rpm"] = (esc["esc[2].esc_rpm"] * 0.72).astype(np.int32)

    faulty = dataclasses.replace(log, topics={**log.topics, ("esc_status", 0): esc})
    results, _ = analyze_log(faulty, analyzers=[summary_analyzer.ANALYZER])
    by_id = {f.id: f for f in results.findings}
    assert by_id["summary.esc_dropouts"].level == "warning"
    assert results.measures["summary.esc_dropout_s"] == pytest.approx(1.5, abs=0.15)
    assert by_id["summary.esc_rpm_tracking"].level == "warning"
    assert results.measures["summary.esc_rpm_tracking_error_pct"] > 15.0


def test_summary_esc_health_ignores_stopped_rotor_when_command_is_zero():
    """VTOL hover motors shut off in cruise (cmd=0, rpm<=0) must not trigger dropout warnings."""
    base = model_flight_log(duration_s=60.0, gyro_feedback_noise=0.0)
    log = _attach_esc_status(base, esc_rate_hz=100.0, include_vit=False)
    esc = dict(log.topics[("esc_status", 0)])
    mot = dict(log.topics[("actuator_motors", 0)])
    t_esc = esc["timestamp"]
    t_mot = mot["timestamp"]

    # Command motor 0 to 0.0 and let ESC 0 windmill at -150 RPM for 5 s in flight
    c0 = mot["control[0]"].copy()
    c0[(t_mot >= 30.0) & (t_mot < 35.0)] = 0.0
    mot["control[0]"] = c0
    r0 = esc["esc[0].esc_rpm"].copy()
    r0[(t_esc >= 30.0) & (t_esc < 35.0)] = -150
    esc["esc[0].esc_rpm"] = r0

    vtol_like = dataclasses.replace(
        log, topics={**log.topics, ("esc_status", 0): esc, ("actuator_motors", 0): mot}
    )
    results, _ = analyze_log(vtol_like, analyzers=[summary_analyzer.ANALYZER])
    assert results.measures["summary.esc_dropout_s"] == 0.0
    by_id = {f.id: f for f in results.findings}
    assert by_id["summary.esc_dropouts"].level == "pass"


def test_identify_motor_from_log_works_without_model_samples():
    base = model_flight_log(duration_s=60.0, tau_d=0.012, tau_m=0.038)
    log = _attach_esc_status(base, tau_d=0.012, tau_m_up=0.038, curve_mode="linear")
    em = identify_motor_from_log(_ctx(log), bootstrap=30, seed=0)
    assert em is not None
    assert em.tau_d == pytest.approx(0.012, abs=0.0025)
    assert em.tau_m == pytest.approx(0.038, abs=0.003)
    assert em.r2 > 0.97


def test_fit_model_ignores_zero_lag_command_echo_esc_status():
    """Un-lagged command-echo esc_status (e.g. Gazebo bridge) must not override real motor lag."""
    base = model_flight_log(duration_s=80.0, tau_d=0.010, tau_m=0.035, gyro_feedback_noise=0.0)
    # Attach a fake zero-lag esc_status that mirrors command u with 0 ms delay/lag
    log = _attach_esc_status(base, tau_d=0.0, tau_m_up=0.0, tau_m_down=0.0, esc_rate_hz=200.0)
    s = model_samples(_ctx(log))
    g = rotor_geometry(log.params, None)
    fit = fit_model([(s, g)], bootstrap=30, seed=0)
    assert fit.regressor_source == "command"
    assert fit.values["lag_total"] == pytest.approx(0.045, abs=0.008)


def test_esc_rpm_concave_sqrt_curve_recovers_exact_omega_max_and_unbiased_thrust():
    """Thrust-linearized ESC (a=0, omega = omega_max * sqrt(u)) must not suffer concave-parabola
    extrapolation collapse of omega_max at u=1, which would bias thrust_per_kg and eff_*."""
    base = model_flight_log(
        duration_s=80.0, tau_d=0.005, tau_m=0.045, a=0.0, volt_exp=0.0, gyro_feedback_noise=0.0
    )
    log = _attach_esc_status(
        base, tau_d=0.005, tau_m_up=0.045, a_true=0.0, volt_exp=0.0,
        omega_max_rad_s=950.0, curve_mode="thrust_matched", esc_rate_hz=200.0,
    )
    s = model_samples(_ctx(log))
    g = rotor_geometry(log.params, None)
    fit = fit_model([(s, g)], bootstrap=40, seed=0)
    assert fit.regressor_source == "esc_rpm"
    assert fit.esc_motor is not None
    assert fit.esc_motor.omega_max_rad_s == pytest.approx(950.0, rel=0.02)
    assert fit.values["a"] == pytest.approx(0.0, abs=0.03)
    t_max, (ixx, iyy, _) = MODEL_KNOBS["t_max_n"], MODEL_KNOBS["inertia"]
    assert fit.values["thrust_per_kg"] == pytest.approx(t_max / MODEL_KNOBS["mass_kg"], rel=0.03)
    assert fit.values["eff_x"] == pytest.approx(t_max / ixx, rel=0.04)
    assert fit.values["eff_y"] == pytest.approx(t_max / iyy, rel=0.04)
