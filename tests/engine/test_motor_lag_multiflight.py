"""Mission 1 tests: multi-flight motor lag identification, quiet-flight robustness,
per-log transport delay with shared motor lag, unresolved delay/lag split detection,
and motor-lag diagnostics.
"""

from __future__ import annotations

import math

import numpy as np

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.model.fit import fit_model
from spectra_flight.engine.analyzers.model.grade import grade_fit
from spectra_flight.engine.analyzers.model.samples import model_samples
from spectra_flight.engine.rotors import rotor_geometry
from tests import synth


def _flight(
    *,
    amplitudes=None,
    drop_setpoints: bool = False,
    **overrides,
):
    old = synth._MODEL_DOUBLET_RATE
    try:
        if amplitudes is not None:
            synth._MODEL_DOUBLET_RATE = amplitudes
        log = synth.model_flight_log(**overrides)
    finally:
        synth._MODEL_DOUBLET_RATE = old
    if drop_setpoints:
        log.topics.pop(("vehicle_rates_setpoint", 0), None)
    ctx = pipeline.build_context(log)
    return model_samples(ctx), rotor_geometry(log.params, None)


def test_quiet_flight_does_not_degrade_excited_motor_lag():
    """Adding a long, higher-rate, poorly excited flight must not materially degrade
    an excited flight's identified motor lag, delay, or effectiveness."""
    excited = _flight(
        seed=1, duration_s=90.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, gyro_feedback_noise=0.0, drop_setpoints=True,
    )
    # Long quiet flight at higher sampling rate (400 Hz) with closed-loop feedback noise
    # and no doublets/steps (mimics adding a quiet hover flight to a doublet flight).
    quiet = _flight(
        seed=2, duration_s=180.0, rate_hz=400.0, motor_rate_hz=400.0,
        tau_d=0.012, tau_m=0.040, doublets=False, vertical_steps=False,
        drop_setpoints=True,
    )
    alone = fit_model([excited], bootstrap=0)
    joint = fit_model([excited, quiet], bootstrap=0)

    assert abs(joint.values["tau_m"] - alone.values["tau_m"]) < 0.005, (
        alone.values["tau_m"], joint.values["tau_m"]
    )
    assert abs(joint.values["tau_d"] - alone.values["tau_d"]) < 0.005, (
        alone.values["tau_d"], joint.values["tau_d"]
    )
    assert abs(joint.values["eff_x"] - alone.values["eff_x"]) / alone.values["eff_x"] < 0.10, (
        alone.values["eff_x"], joint.values["eff_x"]
    )


def test_axis_specialized_flights_recover_shared_motor_lag_and_all_axes():
    """Combining a roll/pitch-only flight with a longer, higher-rate yaw-only flight
    must recover both roll/pitch and yaw effectiveness plus the true motor lag."""
    rp = _flight(
        seed=3, duration_s=90.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, amplitudes=(1.2, 1.2, 0.0), vertical_steps=True,
        gyro_feedback_noise=0.0, drop_setpoints=True,
    )
    yaw_only = _flight(
        seed=4, duration_s=160.0, rate_hz=400.0, motor_rate_hz=400.0,
        tau_d=0.012, tau_m=0.040, amplitudes=(0.0, 0.0, 0.8), vertical_steps=False,
        drop_setpoints=True,
    )
    joint = fit_model([rp, yaw_only], bootstrap=0)
    assert abs(joint.values["tau_d"] - 0.012) < 0.004, joint.values["tau_d"]
    assert abs(joint.values["tau_m"] - 0.040) < 0.005, joint.values["tau_m"]
    assert abs(joint.values["eff_x"] - 200.0) < 15.0, joint.values["eff_x"]
    assert abs(joint.values["eff_y"] - 5.0 / 0.028) < 15.0, joint.values["eff_y"]
    assert abs(joint.values["eff_z"] - 5.0 * 0.016 / 0.045) < 0.25, joint.values["eff_z"]


def test_different_per_log_transport_delays_recover_shared_motor_lag():
    """When two flights share physical tau_m but have different logging/transport delays
    tau_d_j, the joint fit must detect per-log delays and preserve the shared tau_m."""
    f1 = _flight(
        seed=5, duration_s=90.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.004, tau_m=0.040, gyro_feedback_noise=0.0,
    )
    f2 = _flight(
        seed=6, duration_s=90.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.020, tau_m=0.040, gyro_feedback_noise=0.0,
    )
    joint = fit_model([f1, f2], bootstrap=40, seed=0)
    assert joint.tau_d_per_flight is not None, "expected per-log transport delays"
    assert len(joint.tau_d_per_flight) == 2
    assert abs(joint.tau_d_per_flight[0] - 0.004) < 0.004, joint.tau_d_per_flight
    assert abs(joint.tau_d_per_flight[1] - 0.020) < 0.004, joint.tau_d_per_flight
    assert abs(joint.values["tau_m"] - 0.040) < 0.005, joint.values["tau_m"]


def test_matching_per_log_delays_keep_shared_transport_delay():
    """When two flights share the same transport delay, per-log delays must not be activated."""
    f1 = _flight(
        seed=7, duration_s=90.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, gyro_feedback_noise=0.0,
    )
    f2 = _flight(
        seed=8, duration_s=90.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, gyro_feedback_noise=0.0,
    )
    joint = fit_model([f1, f2], bootstrap=20, seed=0)
    assert joint.tau_d_per_flight is None, joint.tau_d_per_flight
    assert abs(joint.values["tau_d"] - 0.012) < 0.004, joint.values["tau_d"]
    assert abs(joint.values["tau_m"] - 0.040) < 0.005, joint.values["tau_m"]


def test_adding_hover_flight_does_not_hide_thrust_curve_span():
    """A long hover flight must not dilute another flight's thrust command span below A_MIN_SPAN."""
    excited = _flight(
        seed=9, duration_s=80.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, a=0.3, thr_mdl_fac_param=0.3,
        vertical_steps=True, gyro_feedback_noise=0.0,
    )
    hover = _flight(
        seed=10, duration_s=240.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, a=0.3, thr_mdl_fac_param=0.3,
        doublets=False, vertical_steps=False, gyro_feedback_noise=0.0,
    )
    alone = fit_model([excited], bootstrap=0)
    assert "a" not in alone.held, alone.held
    joint = fit_model([excited, hover], bootstrap=0)
    assert "a" not in joint.held, joint.held
    assert abs(joint.values["a"] - 0.3) < 0.08, joint.values["a"]


def test_unresolved_delay_lag_split_reported_when_ridge_is_flat():
    """When the constant-total-lag ridge is flat (high noise / gentle excitation),
    lag_split must be False and tau_d/tau_m must grade none."""
    gentle = _flight(
        seed=11, duration_s=60.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, amplitudes=(0.15, 0.15, 0.10),
        wdot_noise=4.0, fz_noise=2.0, gyro_feedback_noise=0.0,
    )
    fit = fit_model([gentle], bootstrap=40, seed=0)
    assert not fit.lag_split, (fit.values["tau_d"], fit.values["tau_m"], fit.intervals)
    grades = grade_fit(fit)
    assert grades["tau_d"].grade == "none"
    assert grades["tau_m"].grade == "none"


def test_diagnose_motor_lag_reports_cost_map_info_and_loo():
    """diagnose_motor_lag returns 2D (tau_d, tau_m) cost map, per-flight contributions,
    information metrics, per-log delay comparison, and leave-one-out fits."""
    from spectra_flight.engine.analyzers.model.lag_diagnostics import diagnose_motor_lag

    f1 = _flight(
        seed=12, duration_s=70.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, gyro_feedback_noise=0.0,
    )
    f2 = _flight(
        seed=13, duration_s=70.0, rate_hz=250.0, motor_rate_hz=250.0,
        tau_d=0.012, tau_m=0.040, doublets=False, vertical_steps=False,
        gyro_feedback_noise=0.0,
    )
    diag = diagnose_motor_lag(
        [f1, f2],
        tau_d_grid=np.array([0.0, 0.012, 0.030]),
        tau_m_grid=np.array([0.0, 0.020, 0.040]),
    )
    assert diag.cost_map.shape == (3, 3)
    assert np.all(np.isfinite(diag.cost_map))
    assert len(diag.per_flight) == 2
    assert diag.per_flight[0].curvature_sum > diag.per_flight[1].curvature_sum
    assert len(diag.leave_one_out) == 2
    assert math.isfinite(diag.shared_cost)
    assert math.isfinite(diag.per_log_delay_cost)
