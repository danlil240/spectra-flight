import functools
import hashlib
import math
import re
import warnings

import numpy as np
import pytest
from scipy.signal import step as lti_step

from spectra_flight.engine.analyzers._common import air
from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.tuning.loops import LOOPS, loop_pair, median_rate, split_spans
from spectra_flight.engine.analyzers.tuning.step_response import (
    BOOTSTRAP,
    MIN_SKILL,
    MIN_WINDOWS,
    StepCurve,
    StepFit,
    deconvolve,
    fit_step,
)
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.signals import Signal
from spectra_flight.engine.topic_map import topics_for
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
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
    assert set(fit.std) == {"delay_s", "rise_time_s", "overshoot", "zeta", "wn"}
    assert all(math.isfinite(v) and v > 0 for v in fit.std.values())
    # the spread of the model's own parameters, small on the clean synthetic flight
    assert fit.std["zeta"] < 0.1 * zeta
    assert fit.std["wn"] < 0.1 * fit.wn
    assert fit.note == ""


def test_curve_spread_is_reported(default_curve):
    c = default_curve
    assert len(c.std) == len(c.mean) == len(c.t)
    assert np.isfinite(c.std).all() and (c.std > 0).all()
    assert len(c.windows) == len(c.inputs) >= MIN_WINDOWS
    assert c.curves.shape == (BOOTSTRAP, len(c.t))  # one bootstrap resample per row
    assert (c.inputs >= RATE.min_input).all()


def test_deconvolve_is_unchanged_by_the_shared_pooling(default_curve):
    """Pins the roll curve of the synthetic hover bit for bit, taken before the pooling was
    factored out of deconvolve."""
    c = default_curve
    digest = hashlib.sha1(
        np.concatenate([c.mean, c.std, c.curves.ravel(), [c.vaf, c.skill]]).tobytes()
    ).hexdigest()
    assert digest == "fb56f1db3de4663ce18f9fdb5066e49dae21b6ac"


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
    assert re.search(r"\(skill (0|-?[1-9]\d*) %\)$", out), out  # never "-0 %" or "15%"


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


def test_spans_shorter_than_a_window_blame_the_dropouts_not_the_input():
    # dense logging dropouts (the public FIFO octo logs) leave no span as long as one window:
    # the stick input is never looked at, so it must not be named as the cause
    spans = [(t, t + 0.15) for t in np.arange(8.0, 110.0, 0.2)]
    sp, meas, fs = _roll()
    out = deconvolve(sp, meas, spans, RATE, fs, in_air=IN_AIR)
    assert isinstance(out, str)
    assert "input" not in out
    assert "no in-air span between logging dropouts holds one 1.5 s window" in out
    assert "the longest is 0.15 s" in out


def test_a_short_flight_without_dropouts_does_not_blame_them():
    # one 1.2 s hop in the air: nothing was cut, the flight is simply shorter than a window
    sp, meas, fs = _roll()
    spans = [(20.0, 21.2)]
    for in_air in (spans, None):
        out = deconvolve(sp, meas, spans, RATE, fs, in_air=in_air)
        assert isinstance(out, str)
        assert out == "no unbroken in-air span holds one 1.5 s window (the longest is 1.2 s)"


def _curve(mean, fs=250.0):
    t = np.arange(len(mean)) / fs
    return StepCurve(t, mean, np.zeros(len(t)), [], np.array([]), np.array([mean, mean]),
                     0.9, 0.9)


def test_a_curve_that_moves_the_wrong_way_first_is_refused():
    # the clean public quad's rate curve: down to -0.43 of its final value, then up to 1
    fs = 250.0
    t = np.arange(125) / fs
    mean = 1.0 - np.exp(-np.maximum(t - 0.04, 0.0) / 0.02) - 0.43 * np.exp(-(t / 0.015) ** 2)
    mean[t >= 0.04] = 1.0 - np.exp(-(t[t >= 0.04] - 0.04) / 0.02)
    out = fit_step(_curve(mean, fs), fs, "rate", "ALTCTL")
    assert isinstance(out, str)
    assert out == (
        "the step response first moves the wrong way (to -0.43 of its final value): the rate "
        "setpoint follows the measured attitude in this mode (closed loop), so the step "
        "cannot be separated; fly in Acro or with sharp stick inputs"
    )


NEUTRAL = (
    "the setpoint reacts to the measured motion, or an oscillation masks the response "
    "(closed loop), so the step cannot be separated; fly with sharp stick inputs"
)


@pytest.mark.parametrize(("loop", "mode", "cause"), [
    ("rate", "ALTCTL", "the rate setpoint follows the measured attitude"),
    ("rate", "POSCTL", "the rate setpoint follows the measured attitude"),
    ("rate", "ACRO", None),  # Acro: the stick drives the rate setpoint directly
    ("rate", None, None),  # mode unknown
    ("attitude", "POSCTL", "the attitude setpoint follows the measured velocity or position"),
    ("attitude", "AUTO_MISSION", "the attitude setpoint follows the measured velocity"),
    ("attitude", "ALTCTL", None),  # the sticks drive roll and pitch attitude directly
    ("attitude", "MANUAL", None),
    ("velocity", "ALTCTL", "the velocity setpoint follows the measured position"),
    ("velocity", "MANUAL", None),
    ("position", "AUTO_LOITER", "the position setpoint is regenerated"),
])
def test_the_closed_loop_cause_is_named_only_when_the_mode_implies_it(loop, mode, cause):
    fs = 250.0
    t = np.arange(125) / fs
    mean = np.where(t < 0.04, -0.5 * np.sin(np.pi * t / 0.04), 1.0 - np.exp(-(t - 0.04) / 0.02))
    out = fit_step(_curve(mean, fs), fs, loop, mode)
    assert isinstance(out, str) and "first moves the wrong way (to -0.50" in out
    if cause is None:
        assert out.endswith(NEUTRAL), out
    else:
        assert cause in out and "(closed loop)" in out and NEUTRAL not in out


def test_a_small_dip_before_the_rise_is_not_refused(default_curve):
    assert default_curve.mean[:5].min() > -0.2  # the synthetic loop has no inverse response
    t = np.arange(125) / 250.0
    mean = np.where(t < 0.04, -0.15 * np.sin(np.pi * t / 0.04), 1.0 - np.exp(-(t - 0.04) / 0.02))
    assert isinstance(fit_step(_curve(mean), 250.0, "rate"), StepFit)


def test_a_curve_ending_near_zero_is_not_judged_by_its_wrong_way_move():
    # final value 0.05 of a range of 1.3: the ratio would read -6, a curve with no steady
    # response to compare with; the fit gate refuses it instead
    t = np.arange(125) / 250.0
    mean = -0.3 * np.sin(np.pi * np.minimum(t / 0.1, 1.0)) + np.exp(-((t - 0.25) / 0.05) ** 2)
    mean += 0.05 * (t > 0.4)
    out = fit_step(_curve(mean), 250.0, "rate", "ALTCTL")
    assert isinstance(out, str)
    assert "wrong way" not in out and "does not fit a second-order loop" in out


def test_a_one_sample_crossing_does_not_end_the_search():
    # a noise sample above 10 % at 8 ms, then the curve dips to -0.3 before it rises
    t = np.arange(125) / 250.0
    mean = np.where(t < 0.08, -0.3 * np.sin(np.pi * t / 0.08), 1.0 - np.exp(-(t - 0.08) / 0.02))
    mean[2] = 0.2
    out = fit_step(_curve(mean), 250.0, "rate", "ALTCTL")
    assert isinstance(out, str) and "first moves the wrong way (to -0.30" in out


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


@pytest.mark.reallog
def test_clean_quad_roll_curve_dips_before_it_rises(fifo_clean_path):
    # Why the clean quad's rate steps are refused (plan Amendments): the curve passes both
    # gates, but its first 25 ms swing to about -0.7 (the rate setpoint reacts to the measured
    # motion through the attitude loop), below -0.2 of its final value before it rises.
    names = [*RATE.setpoint, *RATE.measured]
    log = load_ulog(fifo_clean_path, topics_for(names) | SEGMENT_TOPICS | VEHICLE_TOPICS)
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    sp, meas = loop_pair(ctx, RATE, "roll")
    fs = median_rate(meas.t)
    curve = deconvolve(sp, meas, split_spans(air(ctx), log.dropouts), RATE, fs)
    assert isinstance(curve, StepCurve), curve
    assert curve.vaf >= 0.5 and curve.skill >= MIN_SKILL
    assert curve.mean[: int(0.025 * fs)].min() < -0.5
    fit = fit_step(curve, fs, "rate", "ALTCTL")  # the mode flown throughout
    assert isinstance(fit, str), fit
    # -1.09 until stretches without a setpoint sample were cut out (final fix wave): after each
    # dropout the windows now start on the setpoint's first sample, a few milliseconds later
    assert "first moves the wrong way (to -1.08 of its final value)" in fit
    assert "fly in Acro or with sharp stick inputs" in fit
