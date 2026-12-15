"""Mission 4 tests: parameter observability (sensitivity S, Fisher I, scaled SVD,
correlation matrix, nonlinear profile likelihood), low-R^2 grade C prevention,
ungraded speed-moment export guard, and formatted observability table.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.model.fit import fit_model
from spectra_flight.engine.analyzers.model.grade import grade_fit
from spectra_flight.engine.analyzers.model.samples import model_samples
from spectra_flight.engine.export.physical import physical
from spectra_flight.engine.rotors import rotor_geometry
from tests.engine.test_export_physical import _ident, _model
from tests.synth import model_flight_log


def _flight(seed: int = 1, **overrides):
    log = model_flight_log(seed=seed, **overrides)
    ctx = pipeline.build_context(log)
    return model_samples(ctx), rotor_geometry(log.params, None)


def test_low_r2_rotational_channel_cannot_grade_c():
    """A rotational channel explaining only 6% of the motion (R^2 = 0.06) must grade none,
    not C, even with a narrow interval."""
    pair = _flight(seed=1, duration_s=90.0, gyro_feedback_noise=0.0)
    fit = fit_model([pair], bootstrap=40, seed=0)
    low_r2 = dataclasses.replace(fit, r2={**fit.r2, "x": 0.06})
    grades = grade_fit(low_r2)
    assert grades["eff_x"].grade == "none", grades["eff_x"]
    assert grades["damp_x"].grade == "none", grades["damp_x"]
    assert "0.06" in (grades["eff_x"].reason or "")
    # Channel y (high R^2) is unaffected
    assert grades["eff_y"].grade in ("A", "B")


def test_ungraded_speed_moment_is_excluded_from_physical_export_with_note():
    """A speed_x/speed_y coefficient graded none must not silently inject torque into physical
    export; it must be taken as 0 with an explicit note."""
    ungraded = dataclasses.replace(_ident(-1.5, grade="none"), source="default")
    phys, exported, notes = physical(_model(speed_x=ungraded, speed_y=_ident(2.0, grade="B")))
    assert phys.speed_moment[0] == 0.0
    assert phys.speed_moment[1] == pytest.approx(2.0 * 0.025, rel=1e-5)
    assert any("speed_x" in n.what or "speed_x" in n.text for n in notes), notes


def test_fit_retains_joint_bootstrap_draws():
    """fit_model retains the joint bootstrap draws so downstream observability can compute
    parameter correlations without re-running the bootstrap."""
    pair = _flight(seed=1, duration_s=90.0, gyro_feedback_noise=0.0)
    fit = fit_model([pair], bootstrap=40, seed=0)
    assert "eff_x" in fit.bootstrap_draws and "damp_x" in fit.bootstrap_draws
    assert len(fit.bootstrap_draws["eff_x"]) == 40
    assert np.all(np.isfinite(fit.bootstrap_draws["eff_x"]))


def test_observability_on_excited_flight_computes_fisher_svd_corr_and_profiles():
    """On a well-excited flight, analyze_observability returns Fisher matrix, scaled SVD,
    correlation matrix, nonlinear profile likelihoods, SNR, and per-parameter table."""
    from spectra_flight.engine.analyzers.model.observability import (
        analyze_observability,
        format_observability_table,
    )

    pair = _flight(seed=2, duration_s=120.0, gyro_feedback_noise=0.0)
    fit = fit_model([pair], bootstrap=60, seed=0)
    obs = analyze_observability([pair], fit, mass_kg=1.0, kappa=None)

    n_p = len(obs.parameter_names)
    assert n_p >= 8
    assert obs.fisher_matrix.shape == (n_p, n_p)
    assert np.allclose(obs.fisher_matrix, obs.fisher_matrix.T, atol=1e-6)
    assert obs.correlation_matrix.shape == (n_p, n_p)
    assert np.allclose(np.diag(obs.correlation_matrix), 1.0, atol=1e-6)
    assert len(obs.singular_values) == n_p
    assert math.isfinite(obs.condition_number) and obs.condition_number >= 1.0

    # Profile likelihoods for free nonlinear params
    assert "tau_d" in obs.profiles and "tau_m" in obs.profiles
    assert np.min(obs.profiles["tau_d"].delta_cost) == pytest.approx(0.0, abs=1e-9)

    # Parameter confidence vs model quality separated explicitly
    assert obs.parameters["eff_x"].identifiability == "strong"
    assert obs.parameters["eff_x"].model_quality_r2 is not None
    assert obs.parameters["eff_x"].model_quality_r2 > 0.7
    # Yaw inertia unobservable when kappa is None
    assert obs.parameters["inertia_zz"].identifiability == "unobservable"
    assert "torque" in obs.parameters["inertia_zz"].main_limitation.lower()

    # Formatted table renders cleanly
    table = format_observability_table(obs)
    assert "eff_x" in table and "inertia_zz" in table


def test_observability_flags_weak_lag_split_and_held_a_caveat():
    """On a gentle flight with no vertical steps, observability flags weak delay/lag
    identifiability and notes that thrust_per_kg is conditional on held thrust curve a."""
    from spectra_flight.engine.analyzers.model.observability import analyze_observability

    pair = _flight(
        seed=3, duration_s=60.0, gyro_feedback_noise=0.0,
        vertical_steps=False, wdot_noise=3.5, fz_noise=1.5,
    )
    fit = fit_model([pair], bootstrap=40, seed=0)
    obs = analyze_observability([pair], fit)

    assert "a" in fit.held
    assert obs.parameters["thrust_per_kg"].identifiability in ("moderate", "weak")
    assert "a" in obs.parameters["thrust_per_kg"].main_limitation.lower()
    # Gentle noisy flight has flat/weak lag split or weak damping
    assert any(
        obs.parameters[k].identifiability in ("weak", "unobservable")
        for k in ("tau_d", "tau_m", "damp_x", "damp_y")
    )
    assert len(obs.weak_combinations) >= 1
    assert all(wc.advice for wc in obs.weak_combinations)
