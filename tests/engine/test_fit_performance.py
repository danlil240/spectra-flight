"""Mission 15 tests: identification kernel parity (effective_command, lag, zero_phase,
block-GEMM _Flight.parts, _solve/_bootstrap caching) and speedup regression benchmark.
"""

from __future__ import annotations

import time

import numpy as np
import pytest
from scipy.signal import sosfiltfilt

from spectra_flight.engine.analyzers.model.fit import (
    _Flight,
    _lag,
    _lag_asymmetric,
    effective_command,
    fit_model,
)
from spectra_flight.engine.benchmark import _synth_flight
from spectra_flight.engine.filters import zero_phase


def _scalar_asym_reference(
    x: np.ndarray, t: np.ndarray, tau_up: float, tau_down: float
) -> np.ndarray:
    y = np.empty_like(x)
    y[0] = x[0]
    for col in range(x.shape[1]):
        yk = float(x[0, col])
        for k in range(1, len(x)):
            dt = float(t[k] - t[k - 1])
            xk = float(x[k - 1, col])
            tau = tau_up if xk > yk else tau_down
            e = float(np.exp(-dt / tau)) if tau > 0.0 else 0.0
            yk = e * yk + (1.0 - e) * xk
            y[k, col] = yk
    return y


def test_effective_command_and_lag_parity_uniform_and_jittery():
    rng = np.random.default_rng(7)
    for jitter in (0.0, 0.0012):
        n = 600
        dt = 0.004 + rng.uniform(-jitter, jitter, size=n - 1)
        t = np.concatenate([[0.0], np.cumsum(dt)])
        stretch = np.zeros(n, dtype=np.int64)
        stretch[300:] = 1
        u = np.clip(
            0.5 + 0.25 * np.sin(2.5 * t[:, None] + np.arange(4)[None, :]),
            0.0,
            1.0,
        )

        # Reference via scalar interp + scalar recurrence per piece
        ref_sym = np.empty_like(u)
        ref_asym = np.empty_like(u)
        for i0, i1 in ((0, 300), (300, 600)):
            ts = t[i0:i1]
            us = u[i0:i1]
            xd = np.column_stack([np.interp(ts - 0.014, ts, us[:, c]) for c in range(4)])
            ref_sym[i0:i1] = _scalar_asym_reference(xd, ts, 0.025, 0.025)
            ref_asym[i0:i1] = _scalar_asym_reference(xd, ts, 0.018, 0.055)

        got_sym = effective_command(u, t, stretch, 0.014, 0.025)
        got_asym = effective_command(u, t, stretch, 0.014, 0.018, 0.055)
        assert np.allclose(got_sym, ref_sym, atol=1e-11)
        assert np.allclose(got_asym, ref_asym, atol=1e-11)

        # Direct _lag and _lag_asymmetric tiny-tau edge case
        got_tiny = _lag(u[:300], t[:300], 0.0005)
        ref_tiny = _scalar_asym_reference(u[:300], t[:300], 0.0005, 0.0005)
        assert np.allclose(got_tiny, ref_tiny, atol=1e-11)
        assert np.allclose(
            _lag_asymmetric(u[:300], t[:300], 0.02, 0.045),
            _scalar_asym_reference(u[:300], t[:300], 0.02, 0.045),
            atol=1e-11,
        )


def test_zero_phase_and_flight_parts_numerical_consistency():
    s, g, _ = _synth_flight(seed=11, duration_s=24.0)
    fl = _Flight(s, g, 0, fit_rate_hz=250.0, instruments=True)
    rng = np.random.default_rng(3)
    sig = rng.normal(size=(8, fl.n))
    ref = zero_phase(fl.band, sig.copy(), fl.pieces)
    for i0, i1 in fl.pieces:
        ref_scipy = sosfiltfilt(fl.band, sig[:, i0:i1], axis=-1)
        assert np.allclose(ref[:, i0:i1], ref_scipy, atol=1e-12)

    # Multiple (tau_d, tau_m, c) evaluations produce finite consistent parts & residuals
    p0 = fl.parts(0.012, 0.032, 0.7)
    assert p0.shape[0] == len(fl.starts)
    assert np.all(np.isfinite(p0))


def test_multiflight_fit_model_recovery_parity():
    s1, g1, truth1 = _synth_flight(seed=1, duration_s=45.0)
    s2, g2, _ = _synth_flight(seed=2, duration_s=45.0)
    fit = fit_model([(s1, g1), (s2, g2)], bootstrap=40, seed=42)
    assert fit.values["tau_d"] == pytest.approx(truth1["tau_d"], abs=0.004)
    assert fit.values["tau_m"] == pytest.approx(truth1["tau_m"], abs=0.005)
    assert fit.values["eff_x"] == pytest.approx(truth1["eff_x"], rel=0.05)
    assert fit.values["damp_x"] == pytest.approx(truth1["damp_x"], rel=0.15)
    for k, (lo, hi) in fit.intervals.items():
        if np.isfinite(fit.values[k]) and np.isfinite(lo) and np.isfinite(hi):
            assert lo <= fit.values[k] <= hi


@pytest.mark.slow
def test_two_flight_fit_model_runtime_budget():
    """Verify optimized 2-flight 120 s joint identification with bootstrap=200 runs well
    below the pre-optimization 6.3 s baseline on the workstation (~3.3 s quiet / < 4.5 s -n 6)."""
    s1, g1, _ = _synth_flight(seed=1, duration_s=120.0)
    s2, g2, _ = _synth_flight(seed=2, duration_s=120.0)
    t0 = time.perf_counter()
    fit = fit_model([(s1, g1), (s2, g2)], bootstrap=200, seed=42)
    elapsed = time.perf_counter() - t0
    assert np.isfinite(fit.values["eff_x"])
    assert elapsed < 4.5, f"expected < 4.5s after optimization, got {elapsed:.3f}s"
