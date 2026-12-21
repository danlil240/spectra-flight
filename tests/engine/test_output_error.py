"""Mission 8 tests: Level-2 nonlinear output-error / multiple-shooting refinement.

Verifies trajectory-level angular-rate integration refinement, robustness to noisy wdot,
optional coupled Euler dynamics, and Bayesian physical prior regularization.
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from spectra_flight.engine.analyzers.model.fit import fit_model
from spectra_flight.engine.analyzers.model.output_error import (
    OutputErrorConfig,
    refine_output_error,
)
from spectra_flight.engine.benchmark import _synth_flight
from tests.engine.test_rigid_body_coupling import _coupled_synth_flight


def test_output_error_refines_perturbed_initial_estimate_under_noisy_wdot():
    """Starting from a perturbed initial fit on a flight with very noisy wdot, Level-2
    multiple-shooting output-error refinement recovers true effectiveness, damping, and lag
    while reducing integrated angular-rate RMSE."""
    s, g, truth = _synth_flight(seed=1, duration_s=80.0, wdot_noise=10.0, tau_d=0.010, tau_m=0.040)
    fit0 = fit_model([(s, g)], bootstrap=0, seed=0)

    # Perturb initial guess deliberately by 15-25% to test nonlinear convergence
    perturbed_vals = dict(fit0.values)
    perturbed_vals["eff_x"] = truth["eff_x"] * 0.80
    perturbed_vals["eff_y"] = truth["eff_y"] * 1.20
    perturbed_vals["damp_x"] = truth["damp_x"] * 0.65
    perturbed_vals["damp_y"] = truth["damp_y"] * 1.35
    perturbed_vals["tau_m"] = truth["tau_m"] + 0.018
    perturbed_vals["lag_total"] = perturbed_vals["tau_d"] + perturbed_vals["tau_m"]
    fit_bad = dataclasses.replace(fit0, values=perturbed_vals)

    res = refine_output_error(
        [(s, g)],
        fit_bad,
        config=OutputErrorConfig(segment_s=3.0, stride_s=3.0, max_segments=20, max_nfev=60),
    )

    assert res.converged
    assert res.cost_after < 0.25 * res.cost_before
    for axis in ("roll", "pitch", "yaw"):
        assert res.refined_rate_rms[axis] < res.initial_rate_rms[axis]
        assert res.refined_norm_error[axis] < 0.10, (axis, res.refined_norm_error)

    assert res.values["eff_x"] == pytest.approx(truth["eff_x"], rel=0.05)
    assert res.values["eff_y"] == pytest.approx(truth["eff_y"], rel=0.05)
    assert res.values["damp_x"] == pytest.approx(truth["damp_x"], rel=0.10)
    assert res.values["damp_y"] == pytest.approx(truth["damp_y"], rel=0.10)
    assert res.values["lag_total"] == pytest.approx(truth["lag_total"], abs=0.005)
    assert all(v > 0.0 and np.isfinite(v) for v in res.param_std.values())


def test_output_error_with_coupled_rigid_body_improves_simultaneous_trajectory():
    """With include_coupling=True, output-error refinement integrates coupled Euler equations
    and reduces multi-second rate prediction error on simultaneously rotating flights."""
    s, g, (cx, cy, cz) = _coupled_synth_flight(
        seed=3, duration_s=60.0, inertia=(0.020, 0.035, 0.050), simultaneous=True, wdot_noise=4.0
    )
    fit0 = fit_model([(s, g)], bootstrap=0, seed=0)

    res = refine_output_error(
        [(s, g)],
        fit0,
        config=OutputErrorConfig(
            segment_s=2.5, stride_s=3.0, max_segments=15, include_coupling=True, max_nfev=50
        ),
    )
    assert res.cost_after < res.cost_before
    assert res.values["coupling_x"] == pytest.approx(cx, abs=0.15)
    assert res.values["coupling_y"] == pytest.approx(cy, abs=0.15)
    assert res.values["coupling_z"] == pytest.approx(cz, abs=0.15)
    assert res.refined_rate_rms["roll"] < res.initial_rate_rms["roll"]
    assert res.refined_rate_rms["pitch"] < res.initial_rate_rms["pitch"]


def test_output_error_prior_regularizes_unexcited_axis():
    """Physical prior (theta_0, P_0) keeps an unexcited parameter anchored near its prior."""
    s, g, truth = _synth_flight(seed=2, duration_s=60.0, quiet=True, wdot_noise=2.0)
    fit0 = fit_model([(s, g)], bootstrap=0, seed=0)
    prior_eff_z = 15.0
    res = refine_output_error(
        [(s, g)],
        fit0,
        priors={"eff_z": (prior_eff_z, 0.5), "damp_z": (0.45, 0.05)},
        config=OutputErrorConfig(segment_s=2.5, stride_s=3.0, max_segments=10, max_nfev=40),
    )
    assert res.values["eff_z"] == pytest.approx(prior_eff_z, abs=1.5)
    assert res.values["damp_z"] == pytest.approx(0.45, abs=0.15)


def test_output_error_decimation_preserves_lag_and_dynamics_at_high_rate():
    """Decimating high-rate (600 Hz) shooting segments to ~100 Hz preserves effectiveness,
    damping, and total motor lag without introducing discretization phase bias."""
    s, g, truth = _synth_flight(
        seed=5, duration_s=80.0, rate_hz=600.0, wdot_noise=8.0, tau_d=0.012, tau_m=0.038
    )
    fit0 = fit_model([(s, g)], bootstrap=0, seed=0)

    perturbed_vals = dict(fit0.values)
    perturbed_vals["eff_x"] = truth["eff_x"] * 0.85
    perturbed_vals["damp_x"] = truth["damp_x"] * 0.60
    perturbed_vals["tau_m"] = truth["tau_m"] + 0.015
    perturbed_vals["lag_total"] = perturbed_vals["tau_d"] + perturbed_vals["tau_m"]
    fit_bad = dataclasses.replace(fit0, values=perturbed_vals)

    res_full = refine_output_error(
        [(s, g)],
        fit_bad,
        config=OutputErrorConfig(
            segment_s=3.0, stride_s=3.0, max_segments=16, max_rate_hz=None, max_nfev=60
        ),
    )
    res_dec = refine_output_error(
        [(s, g)],
        fit_bad,
        config=OutputErrorConfig(
            segment_s=3.0, stride_s=3.0, max_segments=16, max_rate_hz=100.0, max_nfev=60
        ),
    )

    assert res_full.converged and res_dec.converged
    for key in ("eff_x", "eff_y", "damp_x", "damp_y"):
        assert res_dec.values[key] == pytest.approx(res_full.values[key], rel=0.03), key
    assert res_dec.values["lag_total"] == pytest.approx(
        res_full.values["lag_total"], abs=0.0015
    )
    assert res_dec.values["lag_total"] == pytest.approx(truth["lag_total"], abs=0.004)
    assert res_dec.values["damp_x"] == pytest.approx(truth["damp_x"], rel=0.10)
