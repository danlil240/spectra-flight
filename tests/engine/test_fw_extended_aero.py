"""Mission 11 tests: wind-aware air-relative alpha/beta, 6-component fixed-wing
aerodynamic derivatives, excitation/evidence gating, validation, and MATLAB export.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers import ALL
from spectra_flight.engine.analyzers.model import fixed_wing as fw_model
from spectra_flight.engine.analyzers.model.build import build_model
from spectra_flight.engine.dynamics import (
    FixedWingDynamics,
    check_matlab_consistency,
    dynamics_from_model,
)
from spectra_flight.engine.export import ExportOptions, write_export
from spectra_flight.engine.model_file import (
    FW_COEFFICIENTS,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.signals import FlightLog
from spectra_flight.engine.validation import score_log
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth_fw import RHO_SEA_LEVEL, _euler_to_quat, fixed_wing_flight_log

G = 9.80665

_SIX_COMP_TRUTH: dict[str, float] = {
    "mass_kg": 2.2,
    "wing_area_m2": 0.44,
    "wing_span_m": 1.76,
    "inertia_xx": 0.085,
    "inertia_yy": 0.130,
    "inertia_zz": 0.195,
    "cd0": 0.032,
    "induced_k": 0.055,
    "cd_beta": 0.38,
    "cl_0": 0.24,
    "cl_alpha": 4.9,
    "cl_q": 3.8,
    "cl_de": 0.42,
    "cm_0": 0.035,
    "cm_alpha": -0.58,
    "cm_q": -11.5,
    "cm_de": -0.95,
    "cy_beta": -0.52,
    "cy_p": -0.14,
    "cy_r": 0.28,
    "cy_dr": 0.24,
    "cl_beta": -0.11,
    "cl_p": -0.52,
    "cl_r": 0.16,
    "cl_da": 0.22,
    "cl_dr": 0.045,
    "cn_beta": 0.14,
    "cn_p": -0.07,
    "cn_r": -0.19,
    "cn_da": -0.055,
    "cn_dr": -0.13,
}


def _six_comp_vehicle() -> VehicleData:
    k = _SIX_COMP_TRUTH
    return VehicleData(
        vehicle="aero6_plane",
        mass_kg=k["mass_kg"],
        wing_area_m2=k["wing_area_m2"],
        wing_span_m=k["wing_span_m"],
        inertia_xx_kg_m2=k["inertia_xx"],
        inertia_yy_kg_m2=k["inertia_yy"],
        inertia_zz_kg_m2=k["inertia_zz"],
        mass_source="file",
        source="aero6_plane.yaml",
    )


def _six_comp_log(
    *,
    wind_ne: tuple[float, float] = (3.5, -4.5),
    ekf_airspeed: bool = True,
    with_unpowered_sideslip: bool = True,
    seed: int = 21,
) -> FlightLog:
    """Synthetic fixed-wing flight log obeying the full 6-component aero model under wind."""
    k = _SIX_COMP_TRUTH
    s_area = k["wing_area_m2"]
    b_span = k["wing_span_m"]
    c_chord = s_area / b_span
    ixx, iyy, izz = k["inertia_xx"], k["inertia_yy"], k["inertia_zz"]
    oswald_e = 1.0 / (math.pi * k["induced_k"] * ((b_span ** 2) / s_area))

    base = fixed_wing_flight_log(
        duration_s=120.0,
        mass_kg=k["mass_kg"],
        wing_area_m2=s_area,
        wing_span_m=b_span,
        cd0=k["cd0"],
        oswald_e=oswald_e,
        include_glides=True,
        seed=seed,
    )
    rng = np.random.default_rng(seed + 500)
    t = base.topics[("vehicle_angular_velocity", 0)]["timestamp"]
    n = len(t)
    rho = RHO_SEA_LEVEL

    fly = (t >= 5.0) & (t < 116.0)
    powered = ((t >= 12.0) & (t < 44.0)) | ((t >= 91.0) & (t < 107.0))
    glide_win = (t >= 45.0) & (t < 89.5)

    # Smooth uncorrelated airspeed & flight-path variations
    v_tas = np.maximum(base.topics[("airspeed_validated", 0)]["true_airspeed_m_s"].copy(), 0.0)
    v_tas[powered] = 19.0 + 3.2 * np.sin(2.0 * math.pi * 0.11 * t[powered])

    # Uncorrelated control surface excitations
    servos = np.zeros((4, n))
    servos[0, powered] = (
        0.24 * np.sin(2.0 * math.pi * 0.53 * t[powered] + 0.1)
        + 0.18 * np.cos(2.0 * math.pi * 1.37 * t[powered] + 0.8)
        + 0.18 * np.sin(2.0 * math.pi * 3.70 * t[powered] + 0.4)
    )
    servos[1, powered] = (
        0.25 * np.sin(2.0 * math.pi * 0.71 * t[powered] + 0.5)
        + 0.18 * np.cos(2.0 * math.pi * 1.63 * t[powered] + 1.3)
        + 0.12 * np.sin(2.0 * math.pi * 3.10 * t[powered] + 0.7)
    )
    servos[2, powered] = (
        0.22 * np.sin(2.0 * math.pi * 0.43 * t[powered] + 1.0)
        + 0.16 * np.cos(2.0 * math.pi * 1.19 * t[powered] + 2.1)
        + 0.14 * np.sin(2.0 * math.pi * 2.90 * t[powered] + 1.5)
    )
    if with_unpowered_sideslip:
        # Rudder excitation during unpowered glides to excite beta^2 drag without steep bank
        servos[2, glide_win] = 0.22 * np.sin(2.0 * math.pi * 0.37 * t[glide_win])

    # Independent alpha and beta trajectories in the air-relative frame (uncorrelated with servos)
    alpha = np.full(n, math.radians(3.0))
    beta = np.zeros(n)
    alpha[powered] = (
        math.radians(3.5)
        + math.radians(5.5) * np.sin(2.0 * math.pi * 0.19 * t[powered] + 0.4)
        + math.radians(2.5) * np.cos(2.0 * math.pi * 0.31 * t[powered] + 1.7)
    )
    beta[powered] = (
        math.radians(6.0) * np.sin(2.0 * math.pi * 0.23 * t[powered] + 1.2)
        + math.radians(3.0) * np.cos(2.0 * math.pi * 0.37 * t[powered] + 2.4)
    )
    if with_unpowered_sideslip:
        beta[glide_win] = math.radians(8.5) * np.sin(2.0 * math.pi * 0.37 * t[glide_win] + 0.6)

    # Integrate exact 6-DOF rotational dynamics [p, q, r] under aerodynamic moments
    dt = float(np.median(np.diff(t)))
    qbar = 0.5 * rho * (v_tas ** 2)
    da, de, dr = servos[0], servos[1], servos[2]
    rates = np.zeros((3, n))
    acc_true = np.zeros((3, n))
    inertia_vec = np.array([ixx, iyy, izz], dtype=np.float64)

    def _wdot_at(idx: int, om: np.ndarray) -> np.ndarray:
        if not fly[idx] or v_tas[idx] < 5.0:
            return np.zeros(3, dtype=np.float64)
        vi = float(v_tas[idx])
        qb = float(qbar[idx])
        ph = float(om[0]) * b_span / (2.0 * vi)
        qh = float(om[1]) * c_chord / (2.0 * vi)
        rh = float(om[2]) * b_span / (2.0 * vi)
        ai, bi = float(alpha[idx]), float(beta[idx])
        dai, dei, dri = float(da[idx]), float(de[idx]), float(dr[idx])
        c_roll_i = (
            k["cl_beta"] * bi + k["cl_p"] * ph + k["cl_r"] * rh
            + k["cl_da"] * dai + k["cl_dr"] * dri
        )
        c_pitch_i = k["cm_0"] + k["cm_alpha"] * ai + k["cm_q"] * qh + k["cm_de"] * dei
        c_yaw_i = (
            k["cn_beta"] * bi + k["cn_p"] * ph + k["cn_r"] * rh
            + k["cn_da"] * dai + k["cn_dr"] * dri
        )
        tau = qb * s_area * np.array([b_span * c_roll_i, c_chord * c_pitch_i, b_span * c_yaw_i])
        return (tau - np.cross(om, inertia_vec * om)) / inertia_vec

    for i in range(n - 1):
        if not fly[i] or v_tas[i] < 5.0:
            rates[:, i + 1] = 0.0
            continue
        om = rates[:, i]
        k1 = _wdot_at(i, om)
        k2 = _wdot_at(i, om + 0.5 * dt * k1)
        acc_true[:, i] = k1
        rates[:, i + 1] = om + dt * k2
    acc_true[:, -1] = acc_true[:, -2]

    # Build body air velocity consistent with (v_tas, alpha, beta):
    # v_a = V * sin(beta), u_a = V * cos(beta)*cos(alpha), w_a = V * cos(beta)*sin(alpha)
    u_a = v_tas * np.cos(beta) * np.cos(alpha)
    v_a = v_tas * np.sin(beta)
    w_a = v_tas * np.cos(beta) * np.sin(alpha)

    # Choose attitude R_bn (varying yaw separates ground vs air; pitch = gamma + alpha
    # preserves exact flight-path sink rate vz_base for the glide polar)
    loc = dict(base.topics[("vehicle_local_position", 0)])
    vz_base = loc["vz"].copy()
    yaw = 0.35 * np.sin(2.0 * math.pi * 0.04 * t)
    gamma = np.where(
        fly & (v_tas > 5.0),
        np.arcsin(np.clip(-vz_base / np.maximum(v_tas, 1.0), -0.5, 0.5)),
        0.0,
    )
    pitch = np.where(fly, gamma + alpha, math.radians(3.0))
    roll = np.zeros(n)
    q_meas = _euler_to_quat(roll, pitch, yaw)  # (4, n)
    qw, qx, qy, qz = q_meas
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qw * qz)
    r02 = 2.0 * (qx * qz + qw * qy)
    r10 = 2.0 * (qx * qy + qw * qz)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qw * qx)
    r20 = 2.0 * (qx * qz - qw * qy)
    r21 = 2.0 * (qy * qz + qw * qx)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    v_ned = np.column_stack([
        r00 * u_a + r01 * v_a + r02 * w_a + wind_ne[0],
        r10 * u_a + r11 * v_a + r12 * w_a + wind_ne[1],
        np.where(glide_win, vz_base, r20 * u_a + r21 * v_a + r22 * w_a),
    ])
    v_ned[~fly] = 0.0

    # Exact 6-component aerodynamic forces
    v_safe = np.maximum(v_tas, 1.0)
    p_hat = rates[0] * b_span / (2.0 * v_safe)
    q_hat = rates[1] * c_chord / (2.0 * v_safe)
    r_hat = rates[2] * b_span / (2.0 * v_safe)

    cl = k["cl_0"] + k["cl_alpha"] * alpha + k["cl_q"] * q_hat + k["cl_de"] * de
    cd = k["cd0"] + k["induced_k"] * (cl ** 2) + k["cd_beta"] * (beta ** 2)
    cy = k["cy_beta"] * beta + k["cy_p"] * p_hat + k["cy_r"] * r_hat + k["cy_dr"] * dr

    lift = qbar * s_area * cl
    drag = qbar * s_area * cd
    side = qbar * s_area * cy
    thrust = np.where(glide_win, 0.0, drag)
    ca, sa = np.cos(alpha), np.sin(alpha)
    ax_b = np.where(fly, (thrust - drag * ca + lift * sa) / k["mass_kg"], 0.0)
    ay_b = np.where(fly, side / k["mass_kg"], 0.0)
    az_b = np.where(fly, (-drag * sa - lift * ca) / k["mass_kg"], -G)

    acc_meas = acc_true + rng.normal(0.0, 0.03, (3, n))
    rates_meas = rates + rng.normal(0.0, 0.001, (3, n))
    ax_meas = ax_b + rng.normal(0.0, 0.02, n)
    ay_meas = ay_b + rng.normal(0.0, 0.02, n)
    az_meas = az_b + rng.normal(0.0, 0.03, n)

    topics = dict(base.topics)
    loc = dict(base.topics[("vehicle_local_position", 0)])
    loc["vx"], loc["vy"], loc["vz"] = v_ned[:, 0], v_ned[:, 1], v_ned[:, 2]
    topics[("vehicle_local_position", 0)] = loc
    topics[("vehicle_attitude", 0)] = {
        "timestamp": t,
        "q[0]": q_meas[0], "q[1]": q_meas[1], "q[2]": q_meas[2], "q[3]": q_meas[3],
        "quat_reset_counter": np.zeros(n, dtype=np.uint8),
    }
    topics[("vehicle_angular_velocity", 0)] = {
        "timestamp": t,
        "xyz[0]": rates_meas[0], "xyz[1]": rates_meas[1], "xyz[2]": rates_meas[2],
        "xyz_derivative[0]": acc_meas[0],
        "xyz_derivative[1]": acc_meas[1],
        "xyz_derivative[2]": acc_meas[2],
    }
    topics[("actuator_servos", 0)] = {
        "timestamp": t,
        **{f"control[{i}]": servos[i] for i in range(4)},
        **{f"control[{i}]": np.full(n, np.nan) for i in range(4, 8)},
    }
    topics[("sensor_combined", 0)] = {
        "timestamp": t,
        "accelerometer_m_s2[0]": ax_meas,
        "accelerometer_m_s2[1]": ay_meas,
        "accelerometer_m_s2[2]": az_meas,
    }
    topics[("airspeed_validated", 0)] = {
        "timestamp": t,
        "true_airspeed_m_s": np.where(v_tas > 0.5, v_tas + rng.normal(0.0, 0.02, n), v_tas),
        "indicated_airspeed_m_s": v_tas,
        "calibrated_airspeed_m_s": v_tas,
        "airspeed_source": np.ones(n, dtype=np.int8),
    }
    throttle = base.topics[("actuator_motors", 0)]["control[0]"].copy()
    throttle[glide_win] = 0.0
    topics[("actuator_motors", 0)] = {"timestamp": t, "control[0]": throttle}

    params = dict(base.params)
    if ekf_airspeed:
        params["EKF2_ARSP_THR"] = 5.0
        topics[("wind", 0)] = {
            "timestamp": t,
            "windspeed_north": np.full(n, wind_ne[0]),
            "windspeed_east": np.full(n, wind_ne[1]),
        }

    return FlightLog(
        path=None,
        duration_s=base.duration_s,
        start_time_utc=base.start_time_utc,
        topics=topics,
        logged_topics=frozenset(k_[0] for k_ in topics),
        params=params,
        default_params={},
        changed_params=[],
        messages=[],
        info=dict(base.info),
        dropouts=list(base.dropouts),
    )


def test_fw_samples_uses_air_relative_velocity_for_alpha_and_beta():
    """fw_model_samples resolves wind via air_velocity and computes air-relative alpha/beta."""
    wind = (4.0, -5.0)
    log = _six_comp_log(wind_ne=wind, ekf_airspeed=True, seed=1)
    ctx = pipeline.build_context(log, _six_comp_vehicle())
    samples = fw_model.fw_model_samples(ctx)

    assert samples.wind_source == "autopilot_airspeed"
    assert samples.wind_ne == pytest.approx(wind, abs=1e-4)
    assert samples.beta is not None
    assert samples.alpha is not None
    assert np.nanstd(samples.beta) > math.radians(2.0)

    # Without EKF wind fusion, explicit wind_ne still recovers identical air-relative beta
    log_no_wind = _six_comp_log(wind_ne=wind, ekf_airspeed=False, seed=1)
    ctx_nw = pipeline.build_context(log_no_wind, _six_comp_vehicle())
    samples_ground = fw_model.fw_model_samples(ctx_nw)
    samples_explicit = fw_model.fw_model_samples(ctx_nw, wind_ne=wind)
    assert samples_ground.wind_source == "ground_velocity"
    assert samples_explicit.wind_source == "explicit"
    assert np.allclose(samples_explicit.beta, samples.beta, atol=1e-5, equal_nan=True)
    assert np.allclose(samples_explicit.alpha, samples.alpha, atol=1e-5, equal_nan=True)
    # Ground velocity disagrees significantly under 5 m/s crosswind
    both_ok = np.isfinite(samples_ground.beta) & np.isfinite(samples.beta)
    diff_b = samples_ground.beta[both_ok] - samples.beta[both_ok]
    beta_diff_rms = float(np.sqrt(np.mean(diff_b * diff_b)))
    assert beta_diff_rms > math.radians(5.0)


def test_fixed_wing_dynamics_6component_forces_and_moments():
    """FixedWingDynamics evaluates the complete 6-component nondimensional derivative model."""
    k = _SIX_COMP_TRUTH
    c = k["wing_area_m2"] / k["wing_span_m"]
    dyn = FixedWingDynamics.from_coefficients(
        mass_kg=k["mass_kg"],
        inertia=np.array([k["inertia_xx"], k["inertia_yy"], k["inertia_zz"]]),
        wing_area_m2=k["wing_area_m2"],
        wing_span_m=k["wing_span_m"],
        mean_chord_m=c,
        t_max_n=18.0,
        cl_0=k["cl_0"],
        cl_alpha=k["cl_alpha"],
        cl_q=k["cl_q"],
        cl_de=k["cl_de"],
        cd0=k["cd0"],
        induced_k=k["induced_k"],
        cd_beta=k["cd_beta"],
        cm_0=k["cm_0"],
        cm_alpha=k["cm_alpha"],
        cm_q=k["cm_q"],
        cm_de=k["cm_de"],
        cy_beta=k["cy_beta"],
        cy_p=k["cy_p"],
        cy_r=k["cy_r"],
        cy_dr=k["cy_dr"],
        cl_beta=k["cl_beta"],
        cl_p=k["cl_p"],
        cl_r=k["cl_r"],
        cl_da=k["cl_da"],
        cl_dr=k["cl_dr"],
        cn_beta=k["cn_beta"],
        cn_p=k["cn_p"],
        cn_r=k["cn_r"],
        cn_da=k["cn_da"],
        cn_dr=k["cn_dr"],
    )

    v_air = np.array([18.0, 1.8, 1.2], dtype=np.float64)
    omega = np.array([0.4, -0.3, 0.25], dtype=np.float64)
    u = np.array([0.2, -0.15, 0.1, 0.5], dtype=np.float64)
    rho = 1.18
    f_body, tau_aero = dyn.aero_wrench(v_air, omega, u, rho=rho)

    v_mag = float(np.linalg.norm(v_air))
    qbar = 0.5 * rho * v_mag * v_mag
    alpha = math.atan2(v_air[2], v_air[0])
    beta = math.asin(v_air[1] / v_mag)
    p_hat = omega[0] * k["wing_span_m"] / (2.0 * v_mag)
    q_hat = omega[1] * c / (2.0 * v_mag)
    r_hat = omega[2] * k["wing_span_m"] / (2.0 * v_mag)

    cl = k["cl_0"] + k["cl_alpha"] * alpha + k["cl_q"] * q_hat + k["cl_de"] * u[1]
    cd = k["cd0"] + k["induced_k"] * cl * cl + k["cd_beta"] * beta * beta
    cy = k["cy_beta"] * beta + k["cy_p"] * p_hat + k["cy_r"] * r_hat + k["cy_dr"] * u[2]
    lift = qbar * k["wing_area_m2"] * cl
    drag = qbar * k["wing_area_m2"] * cd
    side = qbar * k["wing_area_m2"] * cy
    expected_f = np.array([
        18.0 * 0.5 - drag * math.cos(alpha) + lift * math.sin(alpha),
        side,
        -drag * math.sin(alpha) - lift * math.cos(alpha),
    ])
    expected_tau = qbar * k["wing_area_m2"] * np.array([
        k["wing_span_m"] * (
            k["cl_beta"] * beta + k["cl_p"] * p_hat + k["cl_r"] * r_hat
            + k["cl_da"] * u[0] + k["cl_dr"] * u[2]
        ),
        c * (k["cm_0"] + k["cm_alpha"] * alpha + k["cm_q"] * q_hat + k["cm_de"] * u[1]),
        k["wing_span_m"] * (
            k["cn_beta"] * beta + k["cn_p"] * p_hat + k["cn_r"] * r_hat
            + k["cn_da"] * u[0] + k["cn_dr"] * u[2]
        ),
    ])
    assert np.allclose(f_body, expected_f, rtol=1e-10, atol=1e-10)
    assert np.allclose(tau_aero, expected_tau, rtol=1e-10, atol=1e-10)


def test_fw_analyzer_recovers_6component_derivatives_under_wind(tmp_path: Path):
    """analyze_log & ModelFile recover all 6 aerodynamic derivative components under crosswind."""
    log = _six_comp_log(wind_ne=(3.5, -4.5), ekf_airspeed=True, seed=21)
    vd = _six_comp_vehicle()
    results, _ = pipeline.analyze_log(log, ALL, vehicle_data=vd)
    assert results.model is not None
    m = results.model
    k = _SIX_COMP_TRUTH

    # Verify all new keys are part of FW_COEFFICIENTS and results.model
    for key in (
        "cl_0", "cl_alpha", "cl_q", "cl_de",
        "cd0", "induced_k", "cd_beta",
        "cm_0", "cm_alpha", "cm_q", "cm_de",
        "cy_beta", "cy_p", "cy_r", "cy_dr",
        "cl_beta", "cl_p", "cl_r", "cl_da", "cl_dr",
        "cn_beta", "cn_p", "cn_r", "cn_da", "cn_dr",
    ):
        assert key in FW_COEFFICIENTS
        assert m[key]["value"] is not None, f"{key} was not determined: {m[key]['note']}"
        assert m[key]["grade"] in ("A", "B", "C"), f"{key} failed grade: {m[key]}"

    assert m["cl_0"]["value"] == pytest.approx(k["cl_0"], abs=0.05)
    assert m["cl_alpha"]["value"] == pytest.approx(k["cl_alpha"], rel=0.08)
    assert m["cl_q"]["value"] == pytest.approx(k["cl_q"], rel=0.25)
    assert m["cl_de"]["value"] == pytest.approx(k["cl_de"], rel=0.20)
    assert m["cd_beta"]["value"] == pytest.approx(k["cd_beta"], rel=0.25)

    assert m["cm_0"]["value"] == pytest.approx(k["cm_0"], abs=0.015)
    assert m["cm_alpha"]["value"] == pytest.approx(k["cm_alpha"], rel=0.10)
    assert m["cm_q"]["value"] == pytest.approx(k["cm_q"], rel=0.10)
    assert m["cm_de"]["value"] == pytest.approx(k["cm_de"], rel=0.08)

    assert m["cy_beta"]["value"] == pytest.approx(k["cy_beta"], rel=0.12)
    assert m["cy_p"]["value"] == pytest.approx(k["cy_p"], rel=0.25)
    assert m["cy_r"]["value"] == pytest.approx(k["cy_r"], rel=0.20)
    assert m["cy_dr"]["value"] == pytest.approx(k["cy_dr"], rel=0.20)

    assert m["cl_beta"]["value"] == pytest.approx(k["cl_beta"], rel=0.15)
    assert m["cl_p"]["value"] == pytest.approx(k["cl_p"], rel=0.10)
    assert m["cl_r"]["value"] == pytest.approx(k["cl_r"], rel=0.18)
    assert m["cl_da"]["value"] == pytest.approx(k["cl_da"], rel=0.08)
    assert m["cl_dr"]["value"] == pytest.approx(k["cl_dr"], rel=0.20)

    assert m["cn_beta"]["value"] == pytest.approx(k["cn_beta"], rel=0.15)
    assert m["cn_p"]["value"] == pytest.approx(k["cn_p"], rel=0.20)
    assert m["cn_r"]["value"] == pytest.approx(k["cn_r"], rel=0.10)
    assert m["cn_da"]["value"] == pytest.approx(k["cn_da"], rel=0.18)
    assert m["cn_dr"]["value"] == pytest.approx(k["cn_dr"], rel=0.08)


def test_fw_extended_derivatives_gate_out_weakly_excited_or_zero_terms():
    """When extended terms (beta, cl_q, cl_de, cross-coupling) are unexcited or absent,
    evidence gating marks them not_determined without degrading primary derivatives."""
    from tests.synth_fw import FW_MODEL_KNOBS, fw_model_log

    log = fw_model_log(seed=17)
    vd = VehicleData(
        vehicle="skywalker_x8",
        mass_kg=FW_MODEL_KNOBS["mass_kg"],
        wing_area_m2=FW_MODEL_KNOBS["wing_area_m2"],
        wing_span_m=FW_MODEL_KNOBS["wing_span_m"],
        inertia_xx_kg_m2=FW_MODEL_KNOBS["inertia_xx"],
        inertia_yy_kg_m2=FW_MODEL_KNOBS["inertia_yy"],
        inertia_zz_kg_m2=FW_MODEL_KNOBS["inertia_zz"],
        mass_source="file",
        source="skywalker.yaml",
    )
    results, _ = pipeline.analyze_log(log, ALL, vehicle_data=vd)
    assert results.model is not None
    m = results.model

    # Primary terms remain tightly determined
    assert m["roll_ctrl_eff"]["value"] == pytest.approx(FW_MODEL_KNOBS["roll_ctrl_eff"], rel=0.06)
    assert m["pitch_ctrl_eff"]["value"] == pytest.approx(FW_MODEL_KNOBS["pitch_ctrl_eff"], rel=0.06)
    assert m["yaw_ctrl_eff"]["value"] == pytest.approx(FW_MODEL_KNOBS["yaw_ctrl_eff"], rel=0.06)
    assert m["cl_alpha"]["value"] == pytest.approx(FW_MODEL_KNOBS["cl_alpha"], rel=0.08)

    # Unexcited / zero extended terms fall back honestly to not_determined
    for key in (
        "cl_q", "cl_de", "cd_beta",
        "cy_beta", "cy_p", "cy_r", "cy_dr",
        "cl_beta", "cl_r", "cl_dr",
        "cn_beta", "cn_p", "cn_da",
    ):
        assert m[key]["value"] is None, f"expected {key} to be gated out, got {m[key]}"
        assert m[key]["source"] == "not_determined"


def test_fw_validation_and_matlab_export_with_6component_model(monkeypatch, tmp_path: Path):
    """6-component ModelFile round-trips through build_model, strict validation with wind,
    dynamics_from_model, and MATLAB export consistency check."""
    train = _six_comp_log(wind_ne=(3.5, -4.5), ekf_airspeed=True, seed=31)
    held = _six_comp_log(wind_ne=(-2.0, 5.0), ekf_airspeed=False, seed=32)

    p_train = tmp_path / "train6.ulg"
    p_train.write_bytes(b"train6")
    monkeypatch.setattr(pipeline, "load_ulog", lambda path, topics=None: train)
    model, _ = build_model([p_train], _six_comp_vehicle())

    m_path = tmp_path / "aero6.model.yaml"
    write_model_file(model, m_path)
    assert read_model_file(m_path) == model

    # Validation under explicit wind outperforms ground-velocity scoring on held-out flight
    ctx_held = pipeline.build_context(held, _six_comp_vehicle())
    sc_wind = score_log(ctx_held, model, "new_sha", mode="strict", wind_ne=(-2.0, 5.0))
    sc_nowind = score_log(ctx_held, model, "new_sha", mode="strict")
    assert sc_wind.axes["roll"].grade in ("A", "B")
    assert sc_wind.axes["yaw"].grade in ("A", "B")
    assert sc_wind.axes["roll"].error < sc_nowind.axes["roll"].error
    assert sc_wind.axes["yaw"].error < sc_nowind.axes["yaw"].error

    # Unified dynamics & MATLAB export
    dyn = dynamics_from_model(model)
    assert isinstance(dyn, FixedWingDynamics)
    assert abs(dyn.cl_beta) > 0.05
    assert abs(dyn.cn_beta) > 0.05
    assert abs(dyn.cy_beta) > 0.2

    out_dir = tmp_path / "matlab6"
    write_export(model, m_path, "matlab", ExportOptions(), out_dir)
    params_m = (out_dir / "aero6_plane_params.m").read_text(encoding="utf-8")
    dyn_m = (out_dir / "aero6_plane_dynamics.m").read_text(encoding="utf-8")
    assert "p.aero.cl_beta" in params_m
    assert "p.aero.cn_beta" in params_m
    assert "p.aero.cy_beta" in params_m
    assert "beta = asin(" in dyn_m
    report = check_matlab_consistency(model)
    assert report.ok, report.mismatches
