"""Output-error refinement consistency (review findings D, E and F).

D: a refinement replaces values and trims; the intervals, fit quality, curves and bootstrap
   draws that go with them must follow, and a refinement the solver did not finish is not taken.
E: excitation weights are per axis: a flight that only excites yaw takes part for yaw, and a
   flight gated out of an axis adds nothing to that axis's residuals.
F: the refinement simulates the motors the saved model and validation use (asymmetric lag).
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.model.fit import fit_model, predict
from spectra_flight.engine.analyzers.model.output_error import (
    OutputErrorConfig,
    apply_refinement,
    refine_output_error,
)
from spectra_flight.engine.benchmark import _synth_flight
from tests.engine.test_asymmetric_motor import _asym_synth_flight

_CFG = OutputErrorConfig(segment_s=2.5, stride_s=2.5, max_segments=16, use_fit_priors=True,
                         max_nfev=60)


# --- E ---------------------------------------------------------------------------------------


def test_yaw_only_flight_takes_part_in_yaw_refinement():
    s_rp, g_rp, truth = _synth_flight(seed=4, duration_s=70.0, excite=(True, True, False))
    s_yw, g_yw, _ = _synth_flight(seed=5, duration_s=70.0, excite=(False, False, True))
    flights = [(s_rp, g_rp), (s_yw, g_yw)]
    fit0 = fit_model(flights, bootstrap=0, seed=0)
    # the Level-1 gate: roll/pitch from flight 0 only, yaw from flight 1 only
    assert fit0.flight_weights[0]["yaw"] == 0.0, fit0.flight_weights
    assert fit0.flight_weights[1]["x"] == 0.0 and fit0.flight_weights[1]["y"] == 0.0

    start = dict(fit0.values, damp_z=2.0 * truth["damp_z"])
    res = refine_output_error(flights, dataclasses.replace(fit0, values=start), config=_CFG)

    assert res.segments_per_flight.get(1, 0) > 0, res.segments_per_flight
    assert abs(res.values["damp_z"] - truth["damp_z"]) < 0.25 * truth["damp_z"]


def test_gated_axis_residuals_do_not_drive_that_axis():
    """A flight gated out of yaw (weight 0) adds nothing to yaw: corrupting its measured yaw
    rate leaves the refinement unchanged."""
    s_rp, g_rp, _ = _synth_flight(seed=4, duration_s=70.0, excite=(True, True, False))
    s_yw, g_yw, _ = _synth_flight(seed=5, duration_s=70.0, excite=(False, False, True))
    fit0 = fit_model([(s_rp, g_rp), (s_yw, g_yw)], bootstrap=0, seed=0)
    assert fit0.flight_weights[0]["yaw"] == 0.0

    w_bad = s_rp.w.copy()
    w_bad[:, 2] += 0.4 * np.sin(2.0 * np.pi * 0.9 * s_rp.t)
    s_bad = dataclasses.replace(s_rp, w=w_bad)
    clean = refine_output_error([(s_rp, g_rp), (s_yw, g_yw)], fit0, config=_CFG)
    corrupt = refine_output_error([(s_bad, g_rp), (s_yw, g_yw)], fit0, config=_CFG)

    for key in ("eff_z", "damp_z", "eff_x", "damp_x"):
        assert corrupt.values[key] == pytest.approx(clean.values[key], rel=1e-6), key


# --- F ---------------------------------------------------------------------------------------


def test_refinement_keeps_the_asymmetric_motor_the_model_saves():
    s, g = _asym_synth_flight(seed=3, tau_d=0.010, tau_up=0.020, tau_down=0.080)
    fit0 = fit_model([(s, g)], bootstrap=0, seed=0)
    assert fit0.motor_asymmetric

    res = refine_output_error([(s, g)], fit0, config=_CFG)

    assert res.values["tau_m_up"] == pytest.approx(fit0.tau_m_up)
    assert res.values["tau_m_down"] == pytest.approx(fit0.tau_m_down)
    assert res.values["tau_m"] == pytest.approx(0.5 * (fit0.tau_m_up + fit0.tau_m_down))
    assert "tau_m" not in res.param_std

    refined, _ = apply_refinement(fit0, res, [(s, g)])
    assert refined.tau_m_up == pytest.approx(res.values["tau_m_up"])
    assert refined.tau_m_down == pytest.approx(res.values["tau_m_down"])
    assert refined.values["tau_m"] == pytest.approx(
        0.5 * (refined.tau_m_up + refined.tau_m_down))


# --- D ---------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def refined_pair():
    s, g, truth = _synth_flight(seed=7, duration_s=70.0, wdot_noise=6.0)
    fit0 = fit_model([(s, g)], bootstrap=40, seed=0)
    start = dict(fit0.values, damp_x=0.6 * truth["damp_x"], damp_y=1.5 * truth["damp_y"])
    start_fit = dataclasses.replace(fit0, values=start)
    res = refine_output_error([(s, g)], start_fit, config=_CFG)
    return (s, g), start_fit, res


def test_refined_values_lie_inside_their_intervals(refined_pair):
    flight, fit0, res = refined_pair
    assert res.converged
    refined, warnings = apply_refinement(fit0, res, [flight])
    assert not warnings
    for key in res.param_std:
        lo, hi = refined.intervals[key]
        assert lo <= refined.values[key] <= hi, (key, refined.values[key], (lo, hi))


def test_refinement_far_from_a_biased_level1_keeps_the_coefficient():
    """Level-1 damping biased towards 0 (as closed-loop equation error does on real flights),
    its narrow interval about the biased value: the refinement moves it back by many Level-1
    half-widths. The refined damping must stay determined, its interval must hold the truth,
    and its note must name the Level-1 estimate it replaced (which caps the grade at C)."""
    from spectra_flight.engine.analyzers.model.grade import grade_fit

    s, g, truth = _synth_flight(seed=7, duration_s=70.0, wdot_noise=6.0)
    fit0 = fit_model([(s, g)], bootstrap=40, seed=0)
    values, intervals = dict(fit0.values), dict(fit0.intervals)
    for key in ("damp_x", "damp_y"):
        biased = 0.05 * truth[key]
        shift = biased - fit0.values[key]
        lo, hi = fit0.intervals[key]
        values[key], intervals[key] = biased, (lo + shift, hi + shift)
        assert not lo + shift <= truth[key] <= hi + shift  # the Level-1 interval misses it
    biased_fit = dataclasses.replace(fit0, values=values, intervals=intervals)

    res = refine_output_error([(s, g)], biased_fit, config=_CFG)
    refined, warnings = apply_refinement(biased_fit, res, [(s, g)])
    assert not warnings
    grades = grade_fit(refined)
    for key in ("damp_x", "damp_y"):
        lo, hi = refined.intervals[key]
        assert grades[key].grade == "C", (key, grades[key], (lo, hi))
        assert lo <= truth[key] <= hi, (key, truth[key], (lo, hi))
        assert f"{biased_fit.values[key]:.4g}" in refined.notes[key]


def test_refined_fit_quality_and_curves_follow_the_values(refined_pair):
    (s, g), fit0, res = refined_pair
    refined, _ = apply_refinement(fit0, res, [(s, g)])

    p = predict(s, g, refined.values, trim=list(refined.trims[0]), v_ref=refined.v_ref[0],
                fit_rate_hz=refined.fit_rate_hz)
    for ch in ("x", "y", "yaw"):
        t, meas, pred = refined.curves[ch]
        assert np.allclose(pred, p.predicted[ch])
        # one flight, weight 1: the Level-1 definitions on the refined prediction
        err = p.measured[ch] - p.predicted[ch]
        dev = p.measured[ch] - np.mean(p.measured[ch])
        assert refined.residual_rms[ch] == pytest.approx(math.sqrt(np.mean(err * err)), rel=1e-6)
        assert refined.r2[ch] == pytest.approx(1.0 - np.sum(err * err) / np.sum(dev * dev),
                                               rel=1e-6)
    for key in res.param_std:
        if key in fit0.bootstrap_draws:
            shift = refined.values[key] - fit0.values[key]
            assert np.allclose(refined.bootstrap_draws[key], fit0.bootstrap_draws[key] + shift)


def test_unconverged_or_worse_refinement_is_not_taken(refined_pair):
    flight, fit0, res = refined_pair
    stopped = dataclasses.replace(res, converged=False)
    kept, warnings = apply_refinement(fit0, stopped, [flight])
    assert kept is fit0
    assert any("did not converge" in w for w in warnings)

    worse = dataclasses.replace(res, cost_after=res.cost_before * 1.01)
    kept, warnings = apply_refinement(fit0, worse, [flight])
    assert kept is fit0
    assert any("did not lower" in w for w in warnings)


def test_refinement_that_collapses_rotational_r2_is_not_taken(refined_pair):
    """Over-damping that lowers shooting cost while destroying a valid rotational channel's
    acceleration R² (< 0.15) must be rejected so the Level-1 fit is kept."""
    flight, fit0, res = refined_pair
    assert fit0.r2["y"] >= 0.15
    overdamped = dataclasses.replace(
        res,
        values={**res.values, "damp_y": 20.0},
        cost_after=0.5 * res.cost_before,
        converged=True,
    )
    kept, warnings = apply_refinement(fit0, overdamped, [flight])
    assert kept is fit0
    assert any("degraded rotational" in w for w in warnings)


def test_overdamping_guard_bounds_axis_without_discarding_refinement(refined_pair):
    """Moderate over-damping that stays above the 0.15 floor yet drops a rotational channel's
    acceleration R² by more than MAX_OE_R2_DROP is bisected back on that axis alone, keeping
    the refinement on the other axes."""
    from spectra_flight.engine.analyzers.model.output_error import MAX_OE_R2_DROP

    flight, fit0, res = refined_pair
    assert fit0.r2["y"] >= 0.5
    # Find a damp_y that drops r2["y"] by more than MAX_OE_R2_DROP while staying >= 0.15
    chosen_damp = None
    for cand in (1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0):
        trial = dataclasses.replace(
            res,
            values={**res.values, "damp_y": cand},
            cost_after=0.5 * res.cost_before,
            converged=True,
        )
        # Check raw uncapped R² via a quick copy of apply_refinement behavior
        kept_try, warn_try = apply_refinement(fit0, trial, [flight])
        if any("output-error damping on y bounded" in w for w in warn_try):
            chosen_damp = cand
            kept, warnings = kept_try, warn_try
            break
    assert chosen_damp is not None, "could not trigger moderate over-damping regime"
    assert kept is not fit0
    assert kept.values["damp_y"] < chosen_damp
    assert kept.r2["y"] >= fit0.r2["y"] - MAX_OE_R2_DROP - 1e-4
    # Uninvolved roll axis keeps OE's refined damping
    assert kept.values["damp_x"] == pytest.approx(res.values["damp_x"])
    assert any("output-error damping on y bounded" in w for w in warnings)


@pytest.mark.slow
def test_refined_interval_coverage_is_not_overconfident():
    """Over seeded flights, the refined 90 % intervals hold the truth at least 75 % of the time
    for the rotational damping (the coefficient the refinement moves most)."""
    hits = total = 0
    for seed in range(12):
        s, g, truth = _synth_flight(seed=100 + seed, duration_s=60.0, wdot_noise=6.0)
        fit0 = fit_model([(s, g)], bootstrap=40, seed=seed)
        res = refine_output_error([(s, g)], fit0, config=_CFG)
        refined, warnings = apply_refinement(fit0, res, [(s, g)])
        if warnings:
            continue
        for key in ("damp_x", "damp_y"):
            lo, hi = refined.intervals[key]
            total += 1
            hits += int(lo <= truth[key] <= hi)
    assert total >= 12
    assert hits / total >= 0.75, (hits, total)
    assert math.isfinite(hits / total)
