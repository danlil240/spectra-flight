import dataclasses
import functools
import math
import re
import warnings
from pathlib import Path

import numpy as np
import pytest
from scipy.signal import step as lti_step

from spectra_flight.engine.analyzers._common import air
from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.tuning import step_response
from spectra_flight.engine.analyzers.tuning.loops import (
    LOOPS,
    clean,
    loop_pair,
    median_rate,
    split_spans,
)
from spectra_flight.engine.analyzers.tuning.step_response import (
    BOOTSTRAP,
    MIN_SKILL,
    MIN_WINDOWS,
    StepCurve,
    StepFit,
    deconvolve,
    estimate,
    fit_step,
)
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import Segment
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
    assert set(fit.std) == {"delay_s", "rise_time_s", "overshoot", "zeta", "wn", "gain"}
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
    """Pins the roll curve of the synthetic hover against stored values, to a tolerance.

    It was a sha1 of the bytes, which holds only on the machine that took it: the same code
    gives values 2e-14 apart with one BLAS thread or several. The stored values are from Linux
    with numpy 2.5 and scipy-openblas, where the code before the pooling was factored out of
    deconvolve, the refactor and today's code agree bit for bit."""
    c = default_curve
    values = np.concatenate([c.mean, c.std, c.curves.ravel(), [c.vaf, c.skill]])
    reference = np.load(Path(__file__).parent / "data" / "roll_curve_reference.npy")
    np.testing.assert_allclose(values, reference, rtol=1e-7, atol=1e-9)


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


def test_the_stick_path_words_its_refusals_as_stick_input():
    fs = 50.0
    x = np.sin(np.arange(40) / 3.0)
    for stick in (False, True):
        pool = step_response._Pool(10, 40)
        pool.stick = stick
        pool.add(x, x, x, (0.0, 1.0), 0.7)
        kind = "stick" if stick else "setpoint"
        assert pool.curve(RATE, (fs, x), (fs, x), fs) == (
            f"only 1 windows of {RATE.window_s:g} s have enough {kind} input "
            + (
                f"(the stick's part of the setpoint moving at least {RATE.min_input:g} "
                f"{RATE.unit}); {MIN_WINDOWS} are needed" if stick else
                f"(standard deviation at least {RATE.min_input:g} {RATE.unit}); "
                f"{MIN_WINDOWS} are needed"
            )
        )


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


# --- the stick-separated path (estimate) ---------------------------------------------------

STICK_KEY = ("manual_control_setpoint", 0)


@functools.cache
def _log(**overrides):
    return quad_hover_log(**overrides)


def _without_stick(log):
    """The log with its stick topic removed, as a log without manual_control_setpoint."""
    topics = {k: v for k, v in log.topics.items() if k != STICK_KEY}
    return dataclasses.replace(
        log, topics=topics, logged_topics=[k for k in log.logged_topics if k != STICK_KEY]
    )


def _inputs(log):
    """Roll setpoint, measurement, stick (None without the topic), sample rate and modes, as
    the analyzer resolves them."""
    sp = log.signal("vehicle_rates_setpoint.roll")
    meas = log.signal("vehicle_angular_velocity.xyz[0]")
    stick = log.signal("manual_control_setpoint.roll") if log.has(*STICK_KEY) else None
    return sp, meas, stick, median_rate(meas.t), segment_flight(log).modes


def _air(log):
    return [(s.t0, s.t1) for s in segment_flight(log).in_air]


@functools.cache
def _estimate(**overrides):
    log = _log(**overrides)
    sp, meas, stick, fs, modes = _inputs(log)
    return estimate(sp, meas, stick, _air(log), RATE, fs, modes), fs


# The closed-loop known answers fly 300 s, still in the air at the end: about 2.7 times the
# doublets of the 120 s flight, whose roll alone moved in about ten (Ruling I).
LONG_CLOSED_LOOP = {"closed_loop": True, "rate_disturbance": 0.3, "duration_s": 300.0,
                    "end_in_air": True}


def _truth(zeta, delay):
    overshoot = math.exp(-zeta * math.pi / math.sqrt(1 - zeta * zeta))
    return {"delay_s": delay, "rise_time_s": _true_rise_time(zeta), "overshoot": overshoot}


def _got(fit):
    return {"delay_s": fit.delay_s, "rise_time_s": fit.rise_time_s, "overshoot": fit.overshoot}


def _within_tolerances(got, truth):
    return (
        abs(got["delay_s"] - truth["delay_s"]) <= 0.002
        and abs(got["rise_time_s"] - truth["rise_time_s"]) <= 0.10 * truth["rise_time_s"]
        and abs(got["overshoot"] - truth["overshoot"]) * 100 <= 5.0
    )


def _assert_known_answer(fit, zeta=0.6, delay=0.020):
    """The spec's absolute tolerances against the generator: delay within 2 ms, rise within
    10 %, overshoot within 5 points. The two-spread requirement is statistical and belongs to
    the seed sweep (_within_two_spreads): three 2-sigma checks on one seed fail about 14 % of
    the time even with a well calibrated spread (Ruling K)."""
    got, truth = _got(fit), _truth(zeta, delay)
    assert _within_tolerances(got, truth), (got, truth)


def _within_two_spreads(fit, zeta=0.6, delay=0.020):
    """Per quantity (delay_s, rise_time_s, overshoot): whether the truth lies within two
    bootstrap spreads of the fit, for the seed sweep."""
    got, truth = _got(fit), _truth(zeta, delay)
    return {key: abs(got[key] - truth[key]) <= 2.0 * fit.std[key] for key in got}


def test_todays_estimate_is_biased_in_closed_loop():
    log = _log(**LONG_CLOSED_LOOP)
    sp, meas, _, fs, _ = _inputs(log)
    curve = deconvolve(sp, meas, _air(log), RATE, fs)
    assert isinstance(curve, StepCurve), curve
    fit = fit_step(curve, fs, "rate", "ALTCTL")
    if isinstance(fit, str):
        assert "first moves the wrong way" in fit, fit
    else:
        assert not _within_tolerances(_got(fit), _truth(0.6, 0.020)), _got(fit)


def test_the_stick_separates_the_closed_loop():
    # Absolute tolerances only; "within two spreads" is Task 6's seed sweep (Ruling K).
    curve, fs = _estimate(**LONG_CLOSED_LOOP)
    assert isinstance(curve, StepCurve), curve
    assert curve.path == "stick"
    assert curve.mode == "ALTCTL"
    assert curve.instrument >= step_response.MIN_INSTRUMENT
    fit = fit_step(curve, fs, "rate", curve.mode)
    assert isinstance(fit, StepFit), fit
    _assert_known_answer(fit)


def test_acro_is_todays_estimate():
    sp, meas, stick, fs, modes = _inputs(_log(acro=True))
    assert stick is not None
    curve = estimate(sp, meas, stick, IN_AIR, RATE, fs, modes)
    today = deconvolve(sp, meas, IN_AIR, RATE, fs)
    assert isinstance(curve, StepCurve), curve
    assert isinstance(today, StepCurve), today
    assert curve.path == "acro"
    assert curve.mode == "ACRO"
    assert math.isnan(curve.instrument)
    assert curve.windows == today.windows
    np.testing.assert_allclose(curve.mean, today.mean, rtol=0, atol=1e-12)
    assert curve.vaf == pytest.approx(today.vaf, abs=1e-12)


def test_acro_needs_no_stick_topic():
    with_stick, _ = _estimate(acro=True)
    sp, meas, stick, fs, modes = _inputs(_without_stick(_log(acro=True)))
    assert stick is None
    curve = estimate(sp, meas, stick, IN_AIR, RATE, fs, modes)
    assert isinstance(curve, StepCurve), curve
    assert curve.path == "acro"
    assert curve.windows == with_stick.windows
    assert np.array_equal(curve.mean, with_stick.mean)
    assert np.array_equal(curve.curves, with_stick.curves)


def test_a_flight_with_no_stick_modes_takes_todays_path(default_curve):
    sp, meas, stick, fs, modes = _inputs(_log())
    assert stick is None and {m.name for m in modes} == {"POSCTL", "AUTO_MISSION"}
    curve = estimate(sp, meas, stick, IN_AIR, RATE, fs, modes)
    assert isinstance(curve, StepCurve), curve
    assert curve.path == "setpoint"
    assert curve.windows == default_curve.windows
    for field in ("mean", "std", "curves", "inputs"):
        assert np.array_equal(getattr(curve, field), getattr(default_curve, field)), field
    assert (curve.vaf, curve.skill) == (default_curve.vaf, default_curve.skill)


def test_a_short_altctl_takeoff_leaves_todays_path_on_the_rest():
    sp, meas, stick, fs, _ = _inputs(_log())
    modes = [Segment("mode", "ALTCTL", 5.0, 14.0), Segment("mode", "POSCTL", 14.0, 112.0)]
    curve = estimate(sp, meas, stick, IN_AIR, RATE, fs, modes)
    assert isinstance(curve, StepCurve), curve
    assert curve.path == "setpoint"
    assert len(curve.windows) >= MIN_WINDOWS
    assert all(w0 >= 14.0 for w0, _ in curve.windows), curve.windows[:3]


def test_a_mixed_flight_uses_only_the_stick_windows():
    sp, meas, stick, fs, _ = _inputs(_log(closed_loop=True))
    modes = [Segment("mode", "ALTCTL", 5.0, 60.0), Segment("mode", "POSCTL", 60.0, 112.0)]
    curve = estimate(sp, meas, stick, IN_AIR, RATE, fs, modes)
    assert isinstance(curve, StepCurve), curve
    assert curve.path == "stick"
    assert curve.mode == "ALTCTL"
    assert len(curve.windows) >= MIN_WINDOWS
    assert all(w1 <= 60.0 + 1e-9 for _, w1 in curve.windows), curve.windows[-3:]


def test_altctl_without_a_stick_topic_is_refused():
    sp, meas, stick, fs, modes = _inputs(_without_stick(_log(closed_loop=True)))
    assert stick is None
    out = estimate(sp, meas, stick, IN_AIR, RATE, fs, modes)
    assert isinstance(out, str), out
    assert out.startswith("the log has no stick input (manual_control_setpoint)"), out
    assert out.endswith("in ALTCTL"), out


def test_a_still_stick_is_refused():
    sp, meas, stick, fs, modes = _inputs(_log(closed_loop=True))
    still = Signal(stick.name, stick.t, np.zeros(len(stick.t)), stick.unit)
    out = estimate(sp, meas, still, IN_AIR, RATE, fs, modes)
    assert isinstance(out, str), out
    assert "the stick does not move in ALTCTL" in out, out


def test_a_weak_stick_is_refused(monkeypatch):
    monkeypatch.setattr(step_response, "MIN_INSTRUMENT", 0.99)
    sp, meas, stick, fs, modes = _inputs(_log(closed_loop=True, rate_disturbance=0.3))
    out = estimate(sp, meas, stick, IN_AIR, RATE, fs, modes)
    assert isinstance(out, str), out
    assert re.search(r"the stick explains \d+ % of the rate setpoint, under 99 %", out), out


def test_a_stick_gap_longer_than_the_hold_cuts_the_window():
    sp, meas, stick, fs, modes = _inputs(_log(closed_loop=True))
    t = np.asarray(stick.t)
    keep = (t <= 40.0) | (t >= 41.2)
    gappy = Signal(stick.name, t[keep], np.asarray(stick.y)[keep], stick.unit)
    curve = estimate(sp, meas, gappy, IN_AIR, RATE, fs, modes)
    assert isinstance(curve, StepCurve), curve
    assert curve.path == "stick"
    assert not any(w0 < 41.2 and w1 > 40.5 for w0, w1 in curve.windows)


def test_a_mode_flicker_drops_only_the_windows_it_touches():
    # segment_flight merges a 0.1 s blip into the mode before it (MIN_SEGMENT_S), so the
    # segments the knob's nav_state holds are written out: the estimator must cope with them.
    sp, meas, stick, fs, _ = _inputs(_log(closed_loop=True, mode_flicker=True))
    modes = [
        Segment("mode", "ALTCTL", 5.0, 30.0),
        Segment("mode", "AUTO_LOITER", 30.0, 30.1),
        Segment("mode", "ALTCTL", 30.1, 112.0),
    ]
    curve = estimate(sp, meas, stick, IN_AIR, RATE, fs, modes)
    assert isinstance(curve, StepCurve), curve
    assert curve.path == "stick"
    assert not any(w0 <= 30.1 and w1 >= 30.0 for w0, w1 in curve.windows)


def test_a_pool_mixing_setpoint_and_split_windows_judges_the_setpoint(default_curve):
    # Acro windows (regressor is the setpoint) pool with stick windows (another array): the
    # gates then use the setpoint totals. With a copy of the setpoint as the "other" regressor
    # the curve is today's but for the split windows' intercept (_iv_equations), and VAF and
    # skill are those of its impulse response convolved with the setpoint in every window.
    sp, meas, fs = _roll()
    sp_clean, meas_clean = clean(sp), clean(meas)
    n_resp = int(round(RATE.response_s * fs))
    windows = default_curve.windows
    pool = step_response._Pool(n_resp, len(windows))
    pairs = []
    for k, w in enumerate(windows):
        x, y, spread = step_response._setpoint_window(sp_clean, meas_clean, w, RATE, fs, n_resp)
        pool.add(x.copy() if k % 2 else x, y, x, w, spread)
        pairs.append((x, y))
    curve = pool.curve(RATE, sp_clean, meas_clean, fs)
    assert isinstance(curve, StepCurve), curve
    assert pool.split
    np.testing.assert_allclose(curve.mean, default_curve.mean, rtol=0, atol=1e-3)
    h = np.diff(curve.mean, prepend=0.0)
    residual, identity, rows = 0.0, 0.0, []
    for x, y in pairs:
        y_rows = y[n_resp - 1:]
        r = y_rows - np.convolve(x, h, mode="valid")
        d = y_rows - x[n_resp - 1:]
        residual, identity = residual + r @ r, identity + d @ d
        rows.append(y_rows)
    y_all = np.concatenate(rows)
    total = float(np.sum((y_all - y_all.mean()) ** 2))
    assert curve.vaf == pytest.approx(1.0 - residual / total, rel=1e-9)
    assert curve.skill == pytest.approx(1.0 - residual / identity, rel=1e-9)


def test_the_dropout_reason_leads_the_stick_reasons():
    sp, meas, stick, fs, modes = _inputs(_without_stick(_log(closed_loop=True)))
    spans = split_spans(IN_AIR, [(t, 0.05) for t in np.arange(8.0, 110.0, 0.1)])
    out = estimate(sp, meas, stick, spans, RATE, fs, modes, in_air=IN_AIR)
    assert isinstance(out, str), out
    assert out.startswith("no in-air span between logging dropouts holds"), out


# --- known answers, robustness and the spread's calibration ---------------------------------

AXIS_INDEX = {"roll": 0, "pitch": 1, "yaw": 2}
# (damping, rate_delay_s) of the generator: two damping ratios and three delays, each delay a
# whole number of 250 Hz samples as closed_loop needs
KNOWN_ANSWERS = [(0.6, 0.020), (0.4, 0.020), (0.6, 0.012), (0.8, 0.032)]


@functools.cache
def _closed_loop_fits(seed=1, axes=tuple(AXIS_INDEX), **overrides):
    """{axis: (curve, fit)} of the 300 s closed-loop flight (LONG_CLOSED_LOOP plus
    `overrides`) for each of `axes`; fit is None when estimate refuses. Only the results are
    cached, not the log."""
    log = quad_hover_log(seed=seed, **{**LONG_CLOSED_LOOP, **overrides})
    modes, air_spans = segment_flight(log).modes, _air(log)
    out = {}
    for axis in axes:
        i = AXIS_INDEX[axis]
        meas = log.signal(f"vehicle_angular_velocity.xyz[{i}]")
        fs = median_rate(meas.t)
        curve = estimate(
            log.signal(f"vehicle_rates_setpoint.{axis}"), meas,
            log.signal(f"manual_control_setpoint.{axis}"), air_spans, RATE, fs, modes,
        )
        fit = fit_step(curve, fs, "rate", curve.mode) if isinstance(curve, StepCurve) else None
        out[axis] = (curve, fit)
    return out


def _assert_separated(curve, fit):
    assert isinstance(curve, StepCurve), curve
    assert curve.path == "stick"
    assert curve.mode == "ALTCTL"
    assert curve.instrument >= step_response.MIN_INSTRUMENT
    assert isinstance(fit, StepFit), fit
    assert fit.gain == pytest.approx(1.0, abs=0.1), fit.gain  # a rate loop settles at 1


@pytest.mark.parametrize("axis", list(AXIS_INDEX))
@pytest.mark.parametrize(("zeta", "delay"), KNOWN_ANSWERS)
def test_the_stick_recovers_the_generator(zeta, delay, axis):
    # Absolute tolerances per case; "within two spreads" is the seed sweep's (Ruling K). Yaw's
    # held 1.5 s rate command exercises stage one's level term.
    curve, fit = _closed_loop_fits(damping=zeta, rate_delay_s=delay)[axis]
    _assert_separated(curve, fit)
    _assert_known_answer(fit, zeta, delay)


def test_a_pilot_reacting_to_the_motion_does_not_bias_the_estimate():
    # The stick also corrects the attitude seen 0.25 s ago: the instrument is no longer the
    # pilot's alone, but the disturbance it carries is too old to bias the response.
    curve, fit = _closed_loop_fits(
        1, ("roll",), damping=0.6, rate_delay_s=0.020, pilot_feedback=1.0
    )["roll"]
    _assert_separated(curve, fit)
    _assert_known_answer(fit)


def test_the_spread_covers_the_truth_across_seeds():
    # The bootstrap holds stage one fixed (spec, "The spread"): if that made the spread too
    # small, the truth would fall outside two spreads more often than 1 seed in 8.
    hits = {"delay_s": 0, "rise_time_s": 0, "overshoot": 0}
    for seed in range(1, 9):
        curve, fit = _closed_loop_fits(seed, ("roll",), damping=0.6, rate_delay_s=0.020)["roll"]
        _assert_separated(curve, fit)
        assert all(math.isfinite(v) and v > 0 for v in fit.std.values()), (seed, fit.std)
        for key, within in _within_two_spreads(fit).items():
            hits[key] += within
    assert min(hits.values()) >= 7, hits


def test_quiet_hover_does_not_dilute_the_instrument():
    # The same stick doublets until 117 s, then 180 s of hover with the stick still: the
    # instrument strength is judged on the windows where the stick moves.
    short, _ = _estimate(closed_loop=True, rate_disturbance=0.3, end_in_air=True)
    long, _ = _estimate(closed_loop=True, rate_disturbance=0.3, end_in_air=True,
                        duration_s=300.0, stick_end_s=117.0)
    assert isinstance(short, StepCurve), short
    assert isinstance(long, StepCurve), long
    assert short.instrument >= step_response.MIN_INSTRUMENT
    assert long.instrument >= step_response.MIN_INSTRUMENT
    assert abs(short.instrument - long.instrument) < 0.1, (short.instrument, long.instrument)


def test_stage_one_history_never_crosses_a_span_edge(monkeypatch):
    # Ruling E: a stick window starts STAGE1_S + 1/fs after its span's start (the in-air start,
    # the end of a mode flicker, the end of a stick gap), so stage one's history lies inside it;
    # and no later than the first measurement sample after that.
    sp, meas, stick, fs, _ = _inputs(_log(closed_loop=True, mode_flicker=True))
    t = np.asarray(stick.t)
    keep = (t <= 40.0) | (t >= 41.2)
    gappy = Signal(stick.name, t[keep], np.asarray(stick.y)[keep], stick.unit)
    modes = [
        Segment("mode", "ALTCTL", 5.0, 30.0),
        Segment("mode", "AUTO_LOITER", 30.0, 30.1),
        Segment("mode", "ALTCTL", 30.1, 112.0),
    ]
    seen = []
    stage_one = step_response._stage_one

    def spy(stick_clean, sp_clean, meas_clean, candidates, loop, fs):
        seen.extend(candidates)
        return stage_one(stick_clean, sp_clean, meas_clean, candidates, loop, fs)

    monkeypatch.setattr(step_response, "_stage_one", spy)
    curve = estimate(sp, meas, gappy, IN_AIR, RATE, fs, modes)
    assert isinstance(curve, StepCurve), curve
    assert set(curve.windows) <= set(seen)
    lead = step_response.STAGE1_S + 1.0 / fs
    starts = [w0 for w0, _ in seen]
    for edge in (IN_AIR[0][0], 30.1, float(t[keep][t[keep] >= 41.2][0])):
        assert not any(edge <= w0 < edge + lead - 1e-9 for w0 in starts), edge
        first = min(w0 for w0 in starts if w0 >= edge)
        assert first < edge + lead + 1.0 / fs + 1e-9, (edge, first)


def test_stage_one_rows_hold_the_stick_changes_then_its_level():
    # Row i is the window's sample K = i + m + 1 of the stick grid: the changes s[K] - s[K-1]
    # .. s[K-m+1] - s[K-m], then the level s[K-m] demeaned over the rows.
    m = 3
    s = np.random.default_rng(3).normal(size=11)
    rows = step_response._stage1_rows(s, m)
    n = len(s) - m - 1
    assert rows.shape == (n, m + 1)
    levels = s[1:n + 1]  # s[K - m] of each row
    for i in range(n):
        k = i + m + 1
        np.testing.assert_allclose(
            rows[i, :m], [s[k - j] - s[k - j - 1] for j in range(m)], rtol=0, atol=1e-15
        )
        assert rows[i, m] == pytest.approx(s[k - m] - levels.mean(), abs=1e-15)
