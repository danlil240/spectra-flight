"""Mission 3 tests: short-flight (60 s) damping bias (<5% median bias), calibrated
uncertainty coverage, and canonical-correlation weak-instrument protection.
"""

from __future__ import annotations

import numpy as np

from spectra_flight.engine import pipeline
from spectra_flight.engine.analyzers.model import fit as fit_module
from spectra_flight.engine.analyzers.model.fit import fit_model
from spectra_flight.engine.analyzers.model.samples import model_samples
from spectra_flight.engine.rotors import rotor_geometry
from tests.synth import MODEL_KNOBS, model_flight_log

TRUE_DAMP = float(MODEL_KNOBS["damping"][0])  # 0.8 1/s


def _make_flight(seed: int, duration_s: float = 60.0, **overrides):
    log = model_flight_log(seed=seed, duration_s=duration_s, **overrides)
    ctx = pipeline.build_context(log)
    return model_samples(ctx), rotor_geometry(log.params, None)


def test_short_60s_flight_median_damping_bias_under_5_percent():
    """On sufficiently excited 60 s closed-loop flights, median damping bias must be <5%
    with calibrated 90% uncertainty coverage."""
    damps = []
    covered = []
    used_iv = []
    for seed in range(1, 9):
        pair = _make_flight(seed=seed, duration_s=60.0)
        fit = fit_model([pair], bootstrap=60, seed=0)
        for ax, ch in (("x", "x"), ("y", "y")):
            v = fit.values[f"damp_{ax}"]
            lo, hi = fit.intervals[f"damp_{ax}"]
            damps.append(v)
            covered.append(lo <= TRUE_DAMP <= hi)
            used_iv.append(fit.method.get(ch) == "instruments")

    med = float(np.median(damps))
    rel_bias = abs(med - TRUE_DAMP) / TRUE_DAMP
    cov = float(np.mean(covered))
    assert all(used_iv), f"expected IV on excited 60s flights, got {used_iv}"
    assert rel_bias < 0.05, f"60s median damping {med:.3f} vs {TRUE_DAMP} ({rel_bias:.1%})"
    assert cov >= 0.75, f"60s 90% CI coverage too low: {cov:.0%}"


def test_short_60s_flight_with_speed_moment_median_damping_bias_under_5_percent():
    """60 s closed-loop flights with strong speed stability also stay within <5% median
    damping bias with calibrated coverage."""
    damps = []
    covered = []
    for seed in range(1, 7):
        pair = _make_flight(seed=seed, duration_s=60.0, speed_moment=(-2.5, 2.5))
        fit = fit_model([pair], bootstrap=60, seed=0)
        for ax in ("x", "y"):
            v = fit.values[f"damp_{ax}"]
            lo, hi = fit.intervals[f"damp_{ax}"]
            damps.append(v)
            covered.append(lo <= TRUE_DAMP <= hi)

    med = float(np.median(damps))
    rel_bias = abs(med - TRUE_DAMP) / TRUE_DAMP
    cov = float(np.mean(covered))
    assert rel_bias < 0.05, f"60s speed-moment median damping {med:.3f} ({rel_bias:.1%})"
    assert cov >= 0.75, f"60s speed-moment 90% CI coverage too low: {cov:.0%}"


def test_weak_canonical_correlation_long_flight_falls_back_to_least_squares(monkeypatch):
    """Even when F >= IV_MIN_F due to huge sample count, a tiny canonical correlation
    rho^2 < IV_MIN_RHO2 must fall back to least squares with a bias note."""
    pair = _make_flight(seed=1, duration_s=90.0)
    p = fit_module._Problem([pair])
    monkeypatch.setattr(
        fit_module._Problem, "first_stage",
        lambda self, x, speed=None: {"x": 85.0, "y": 50.0, "yaw": 500.0},
    )
    monkeypatch.setattr(
        fit_module._Problem, "first_stage_rho2",
        lambda self, x, speed=None: {"x": 0.03, "y": 0.02, "yaw": 0.40},
    )
    setup = fit_module._set_up(p, float(pair[0].thr_mdl_fac))
    assert p.iv == (False, False, True), p.iv
    assert "eff_x" in setup.bias_notes and "eff_y" in setup.bias_notes
    assert "eff_z" not in setup.bias_notes
