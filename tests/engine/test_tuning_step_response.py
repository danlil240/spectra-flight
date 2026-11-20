import functools
import math
import warnings

import numpy as np
import pytest
from scipy.signal import step as lti_step

from spectra_flight.engine.analyzers.tuning.loops import LOOPS, median_rate
from spectra_flight.engine.analyzers.tuning.step_response import (
    BOOTSTRAP,
    MIN_SKILL,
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
    assert fit.delay_s == pytest.approx(delay, abs=0.001)
    assert fit.overshoot * 100 == pytest.approx(true_overshoot * 100, abs=2.0)
    assert fit.rise_time_s == pytest.approx(true_rise, rel=0.10)
    assert set(fit.std) == {"delay_s", "rise_time_s", "overshoot"}
    assert all(math.isfinite(v) and v > 0 for v in fit.std.values())
    assert fit.note == ""


def test_curve_spread_is_reported(default_curve):
    c = default_curve
    assert len(c.std) == len(c.mean) == len(c.t)
    assert np.isfinite(c.std).all() and (c.std > 0).all()
    assert len(c.windows) == len(c.inputs) >= MIN_WINDOWS
    assert c.curves.shape == (BOOTSTRAP, len(c.t))  # one bootstrap resample per row
    assert (c.inputs >= RATE.min_input).all()


def test_curve_spread_shrinks_with_more_windows(default_curve):
    sp, meas, fs = _roll()
    short = deconvolve(sp, meas, [(8.0, 50.0)], RATE, fs)
    assert isinstance(short, StepCurve), short
    assert len(short.windows) < len(default_curve.windows)
    assert np.mean(default_curve.std) < np.mean(short.std)


def test_clean_data_is_mostly_explained_by_the_model(default_curve):
    assert default_curve.vaf > 0.95


def test_clean_data_beats_a_model_with_no_response(default_curve):
    assert MIN_SKILL == 0.5
    assert default_curve.skill > 0.9


def test_a_setpoint_that_is_the_measurement_gives_the_skill_reason():
    _, meas, fs = _roll()
    rng = np.random.default_rng(7)
    sp = Signal("sp", meas.t, meas.y + rng.normal(0.0, 0.005, len(meas.t)), "rad/s")
    out = deconvolve(sp, meas, IN_AIR, RATE, fs)
    assert isinstance(out, str)
    assert out.startswith(
        "the measured rate follows its setpoint without measurable dynamics: a model with no "
        "response explains it as well (skill "
    )


def test_a_response_unrelated_to_the_setpoint_gives_the_vaf_reason():
    sp, meas, fs = _roll(rate_noise=1.0)  # noise std 1 rad/s over doublets of ~0.7
    out = deconvolve(sp, meas, IN_AIR, RATE, fs)
    assert isinstance(out, str)
    assert "the measured rate follows its setpoint too loosely" in out
    assert "explains" in out


def test_windows_start_on_measurement_samples(default_curve):
    _, meas, _ = _roll()
    for w0, _w1 in default_curve.windows:
        assert np.min(np.abs(meas.t - w0)) < 1e-9, w0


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
    assert "SDLOG_PROFILE" in out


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


def test_too_few_bootstrap_blocks_give_a_reason():
    # 800 s of quiet flight at 50 Hz with one doublet: over 2000 candidate windows make the
    # blocks 11 windows long, and the handful of windows that see the doublet fill one block.
    fs = 50.0
    t = np.arange(int(800 * fs)) / fs
    x = np.where((t >= 400.0) & (t < 400.5), 0.8, 0.0) - np.where(
        (t >= 400.5) & (t < 401.0), 0.8, 0.0
    )
    y = np.interp(t - 0.02, t, x, left=0.0)
    sp, meas = Signal("sp", t, x, "rad/s"), Signal("m", t, y, "rad/s")
    out = deconvolve(sp, meas, [(0.0, 800.0)], RATE, fs)
    assert isinstance(out, str)
    assert "spread" in out


def test_empty_curve_gives_a_reason():
    empty = np.array([])
    curve = StepCurve(empty, empty, empty, [], empty, np.empty((0, 0)), math.nan, math.nan)
    assert isinstance(fit_step(curve, 250.0), str)


def test_failed_bootstrap_refits_make_the_spread_unknown(default_curve):
    c = default_curve
    rows = np.vstack([np.zeros((20, len(c.t))), np.tile(c.mean, (10, 1))])
    curve = StepCurve(c.t, c.mean, c.std, c.windows, c.inputs, rows, c.vaf, c.skill)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        fit = fit_step(curve, 250.0)
    assert isinstance(fit, StepFit), fit
    assert all(math.isnan(v) for v in fit.std.values())
    assert "20 of 30 bootstrap" in fit.note
