import functools
import math

import numpy as np
import pytest
from scipy.signal import step as lti_step

from spectra_flight.engine.analyzers.tuning.loops import LOOPS, median_rate
from spectra_flight.engine.analyzers.tuning.step_response import (
    BOOTSTRAP,
    MIN_WINDOWS,
    StepCurve,
    StepFit,
    deconvolve,
    fit_step,
)
from spectra_flight.engine.signals import Signal
from tests.synth import DEFAULTS, quad_hover_log

RATE = LOOPS["rate"]
IN_AIR = [(8.0, 110.0)]


@functools.cache
def _roll(**overrides):
    log = quad_hover_log(**overrides)
    sp = log.signal("vehicle_rates_setpoint.roll")
    meas = log.signal("vehicle_angular_velocity.xyz[0]")
    return sp, meas, median_rate(meas.t)


def _true_rise_time(zeta):
    """10 to 90 % rise time of the generator's second-order system (no delay), from its step
    response on a fine grid."""
    wn = DEFAULTS["natural_freq"]
    t = np.linspace(0.0, 0.5, 50001)
    _, y = lti_step(([wn * wn], [1.0, 2 * zeta * wn, wn * wn]), T=t)
    return float(t[np.argmax(y >= 0.9)] - t[np.argmax(y >= 0.1)])


@pytest.fixture(scope="module")
def default_curve():
    sp, meas, fs = _roll()
    curve = deconvolve(sp, meas, IN_AIR, RATE, fs)
    assert isinstance(curve, StepCurve)
    return curve


@pytest.mark.parametrize(("zeta", "delay"), [(0.6, 0.020), (0.35, 0.020), (0.9, 0.050)])
def test_fit_recovers_the_generator_system(zeta, delay):
    overrides = {} if (zeta, delay) == (0.6, 0.020) else {"damping": zeta, "rate_delay_s": delay}
    sp, meas, fs = _roll(**overrides)
    curve = deconvolve(sp, meas, IN_AIR, RATE, fs)
    assert isinstance(curve, StepCurve), curve
    fit = fit_step(curve, fs)
    assert isinstance(fit, StepFit), fit
    true_overshoot = math.exp(-zeta * math.pi / math.sqrt(1 - zeta * zeta))
    true_rise = _true_rise_time(zeta)
    assert fit.delay_s == pytest.approx(delay, abs=0.003)
    assert fit.overshoot * 100 == pytest.approx(true_overshoot * 100, abs=2.0)
    assert fit.rise_time_s == pytest.approx(true_rise, rel=0.10)
    assert set(fit.std) == {"delay_s", "rise_time_s", "overshoot"}
    assert all(math.isfinite(v) and v >= 0 for v in fit.std.values())


def test_curve_spread_is_reported(default_curve):
    c = default_curve
    assert len(c.std) == len(c.mean) == len(c.t)
    assert np.isfinite(c.std).all() and (c.std > 0).all()
    assert len(c.windows) == len(c.inputs) >= MIN_WINDOWS
    assert c.curves.shape == (BOOTSTRAP, len(c.t))  # one bootstrap resample per row
    assert np.allclose(c.std, c.curves.std(axis=0, ddof=1))
    assert (c.inputs >= RATE.min_input).all()


def test_flat_setpoint_gives_a_reason():
    sp, meas, fs = _roll(flat_setpoint=True)
    out = deconvolve(sp, meas, IN_AIR, RATE, fs)
    assert isinstance(out, str)
    assert "input" in out


def test_slow_logging_gives_a_reason():
    sp, meas, fs = _roll(rate_hz=50)
    curve = deconvolve(sp, meas, IN_AIR, RATE, fs)
    assert isinstance(curve, StepCurve), curve
    out = fit_step(curve, fs)
    assert isinstance(out, str)
    assert "logged too slowly" in out
    assert "50 Hz" in out


def test_windows_never_cross_a_span_gap():
    spans = [(8.0, 50.0), (70.0, 110.0)]
    sp, meas, fs = _roll()
    curve = deconvolve(sp, meas, spans, RATE, fs)
    assert isinstance(curve, StepCurve), curve
    assert len(curve.windows) >= MIN_WINDOWS
    for w0, w1 in curve.windows:
        assert any(t0 <= w0 and w1 <= t1 + 1e-9 for t0, t1 in spans), (w0, w1)


def test_empty_signals_and_unknown_rate_give_reasons():
    sp, meas, fs = _roll()
    empty = Signal("e", np.array([]), np.array([]), "rad/s")
    assert isinstance(deconvolve(empty, meas, IN_AIR, RATE, fs), str)
    assert isinstance(deconvolve(sp, empty, IN_AIR, RATE, fs), str)
    assert isinstance(deconvolve(sp, meas, IN_AIR, RATE, float("nan")), str)
