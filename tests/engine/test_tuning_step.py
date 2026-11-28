import dataclasses
import functools
import json
import math
import re

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers import tuning
from spectra_flight.engine.analyzers._common import air
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.tuning import step, tracking
from spectra_flight.engine.analyzers.tuning.loops import (
    LOOPS,
    loop_pair,
    loop_signals,
    median_rate,
    split_spans,
)
from spectra_flight.engine.analyzers.tuning.step_response import (
    MIN_RISE_SAMPLES,
    StepCurve,
    deconvolve,
)
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import Segment
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.topic_map import topics_for
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import VELOCITY_DELAY_S, VELOCITY_ZETA, other_reasons, quad_hover_log

AXES = ("roll", "pitch", "yaw")
NED_AXES = ("north", "east", "down")
RATE = LOOPS["rate"]
FITTED = (
    "rise_time_s", "overshoot", "delay_s", "damping", "natural_freq_rad_s", "step_vaf",
    "step_skill",
)
SPREAD = (
    "rise_time_s_std", "overshoot_std", "delay_s_std", "damping_std", "natural_freq_rad_s_std",
    "step_gain_std",
)


def _ctx(log, segments=None):
    return AnalysisContext(log, detect_vehicle(log), segments or segment_flight(log))


def _run(log, segments=None, analyzer_list=None):
    return run_analyzers(_ctx(log, segments), analyzer_list or [step.ANALYZER])


def _analyze(log, segments=None, analyzer_list=None):
    out, not_applicable = _run(log, segments, analyzer_list)
    assert other_reasons(not_applicable) == []
    return out


LONG = {"duration_s": 300.0, "end_in_air": True}


@functools.cache
def _synth(**overrides):
    return _analyze(quad_hover_log(**overrides))


def _finding(out, axis, loop="rate"):
    return next(f for f in out.findings if f.id == f"tuning.{loop}.{axis}.step")


def _plot(out, axis, loop="rate"):
    return next(p for p in out.plots if p.id == f"tuning.{loop}.{axis}.step")


# --- on the synthetic flight -------------------------------------------------------------------
def test_rate_step_findings_on_the_synthetic_flight():
    out = _synth()
    rate_ids = {f.id for f in out.findings if f.id.startswith("tuning.rate.")}
    assert rate_ids == {f"tuning.rate.{a}.step" for a in AXES}
    for axis in AXES:
        f = _finding(out, axis)
        assert f.job == "tuning"
        assert f.title == f"{axis.capitalize()} rate step response"
        assert f.level == "pass"  # zeta 0.6 overshoots by 9.5 %
        assert f.unit == "%"
        assert f.limit == 30.0 and f.limit_kind == "max"
        assert f.value == pytest.approx(100 * out.measures[f"rate.{axis}.overshoot"])
        assert f.plot == f"tuning.rate.{axis}.step"
        assert f.detail.startswith(f"{axis.capitalize()} rate step response: rise ")
        assert "overshoot" in f.detail and "delay" in f.detail
        assert re.search(
            r"delay [^,]+, settles at \d\.\d\d ± \d\.\d\d of its setpoint "
            r"\(\d+ windows, model explains \d+ % of what the setpoint alone does not\)\.$",
            f.detail,
        )
        for name in FITTED + SPREAD:
            assert f"rate.{axis}.{name}" in out.measures
        assert out.measures[f"rate.{axis}.delay_s"] == pytest.approx(0.020, abs=0.003)
        assert out.measures[f"rate.{axis}.damping"] == pytest.approx(0.6, abs=0.05)
        assert out.measures[f"rate.{axis}.natural_freq_rad_s"] == pytest.approx(40.0, rel=0.1)


def test_the_detail_reads_the_fit_with_its_spread():
    out = _synth()
    m = {k.removeprefix("rate.roll."): v for k, v in out.measures.items()}
    expected = (
        "Roll rate step response: "
        f"rise {step._pm(m['rise_time_s'] * 1000, m['rise_time_s_std'] * 1000, 'ms')}, "
        f"overshoot {step._pm(m['overshoot'] * 100, m['overshoot_std'] * 100, '%')}, "
        f"delay {step._pm(m['delay_s'] * 1000, m['delay_s_std'] * 1000, 'ms')}, "
        f"settles at {m['step_gain']:.2f} ± {m['step_gain_std']:.2f} of its setpoint "
        f"({len(_roll_curve().windows)} windows, "
        f"model explains {math.floor(m['step_skill'] * 100)} % of what the setpoint alone does "
        "not)."
    )
    assert m["step_vaf"] == pytest.approx(_roll_curve().vaf)
    assert m["step_vaf"] > 0.95
    assert m["step_skill"] == pytest.approx(_roll_curve().skill)
    assert m["step_skill"] > 0.9
    assert _finding(out, "roll").detail == expected


@pytest.mark.parametrize(("value", "spread", "text"), [
    (32.4, 3.2, "32 ± 3 ms"),
    (46.54, 0.12, "46.5 ± 0.1 ms"),
    (9.43, 0.01, "9.4 ± <0.1 ms"),
    (14.2, math.nan, "14 ms"),
])
def test_a_value_reads_with_its_spread(value, spread, text):
    assert step._pm(value, spread, "ms") == text


def test_an_unknown_spread_is_explained_in_the_detail():
    fit = step.StepFit(
        1.0, 40.0, 0.6, 0.02, 0.046, 0.094, 0.01,
        {"delay_s": math.nan, "rise_time_s": math.nan, "overshoot": math.nan},
        "spread unknown: 20 of 30 bootstrap refits never reached 90 % of their gain",
    )
    assert step._reading("Roll rate step response", fit, 41, 0.9996) == (
        "Roll rate step response: rise 46 ms, overshoot 9 %, delay 20 ms "
        "(41 windows, model explains 99 % of what the setpoint alone does not); "
        "spread unknown: 20 of 30 bootstrap refits never reached 90 % of their gain."
    )
    # a rate loop adds its steady gain, without a spread when the spread is unknown
    assert step._reading("Roll rate step response", fit, 41, 0.9996, gain=True) == (
        "Roll rate step response: rise 46 ms, overshoot 9 %, delay 20 ms, settles at 1.00 of "
        "its setpoint (41 windows, model explains 99 % of what the setpoint alone does not); "
        "spread unknown: 20 of 30 bootstrap refits never reached 90 % of their gain."
    )


def test_a_rate_reading_gives_the_steady_gain_with_its_spread():
    fit = _gain_fit(1.214, 0.117)
    assert step._reading("Roll rate step response", fit, 39, 0.9, "separated through the stick "
                         "in ALTCTL", gain=True) == (
        "Roll rate step response: rise 46 ± 2 ms, overshoot 9 ± 1 %, delay 20 ± 2 ms, settles "
        "at 1.21 ± 0.12 of its setpoint (39 windows, separated through the stick in ALTCTL, "
        "model explains 90 % of what the setpoint alone does not)."
    )


def _spread_fit(delay, delay_std, rise, rise_std):
    return step.StepFit(
        1.0, 40.0, 0.6, delay, rise, 0.0, 0.01,
        {"delay_s": delay_std, "rise_time_s": rise_std, "overshoot": 0.31},
    )


@pytest.mark.parametrize(("fit", "why"), [
    # the 48 Hz quad's yaw rate step, which published "delay 52 ± 76 ms, overshoot 0 ± 31 %"
    (_spread_fit(0.052, 0.076, 0.194, 0.047), "delay 52 ± 76 ms"),
    (_spread_fit(0.020, 0.002, 0.100, 0.060), "rise 100 ± 60 ms"),
    (_spread_fit(0.010, 0.020, 0.100, 0.060), "rise 100 ± 60 ms, delay 10 ± 20 ms"),
])
def test_a_spread_wider_than_the_value_withholds_the_numbers(fit, why):
    assert step._too_spread(fit, 100.0) == (
        f"the response varies too much between windows to give a number ({why})"
    )


@pytest.mark.parametrize("fit", [
    _spread_fit(0.020, 0.019, 0.100, 0.049),  # under both limits
    _spread_fit(0.020, math.nan, 0.100, math.nan),  # unknown: the detail explains it
])
def test_a_spread_within_the_limits_keeps_the_numbers(fit):
    assert step._too_spread(fit, 100.0) is None


def test_the_delay_spread_is_held_against_one_sample_period_when_the_delay_is_smaller():
    # The vibrating quad's attitude roll: delay 3.0 ± 3.4 ms, rise 184 ± 8 ms, at 250 Hz (4 ms)
    fit = _spread_fit(0.0030, 0.0034, 0.184, 0.008)
    assert step._too_spread(fit, 250.0) is None
    # the same spread at 1 kHz (1 ms) exceeds both the delay and the sample period
    assert step._too_spread(fit, 1000.0) == (
        "the response varies too much between windows to give a number (delay 3 ± 3 ms)"
    )
    # the rise rule is untouched by the floor
    assert "rise" in step._too_spread(_spread_fit(0.0030, 0.0010, 0.100, 0.060), 250.0)


def test_a_withheld_fit_still_plots_its_curve(monkeypatch):
    fit = _spread_fit(0.052, 0.076, 0.194, 0.047)
    monkeypatch.setattr(step, "fit_step", lambda *args, **kwargs: fit)
    out = _analyze(quad_hover_log())
    f = _finding(out, "roll")
    assert f.value is None and f.level == "info"
    assert f.detail == (
        "Roll rate step response not measured: the response varies too much between windows "
        "to give a number (delay 52 ± 76 ms)."
    )
    assert f.plot == "tuning.rate.roll.step"
    lag = _plot(out, "roll").panels[0]
    assert lag.labels == ["mean", "+1 std", "-1 std"]  # the curve, no fitted line
    assert not any(k.startswith("rate.roll.") for k in out.measures)


def _gain_fit(gain, gain_std):
    return step.StepFit(
        gain, 40.0, 0.6, 0.020, 0.046, 0.094, 0.01,
        {"delay_s": 0.002, "rise_time_s": 0.002, "overshoot": 0.01, "zeta": 0.02, "wn": 1.0,
         "gain": gain_std},
    )


def test_a_gain_off_one_is_refused(monkeypatch):
    fit = _gain_fit(1.48, 0.05)
    monkeypatch.setattr(step, "fit_step", lambda *args, **kwargs: fit)
    out = _analyze(quad_hover_log())
    f = _finding(out, "roll")
    assert f.value is None and f.level == "info"
    assert f.detail == (
        "Roll rate step response not measured: the response settles at 1.48 of its setpoint "
        "within 0.5 s, where a rate loop settles at 1: the estimate is biased or the loop has "
        "not settled."
    )
    assert f.plot == "tuning.rate.roll.step"
    assert _plot(out, "roll").panels[0].labels == ["mean", "+1 std", "-1 std"]
    assert not any(k.startswith("rate.roll.") for k in out.measures)


def test_a_gain_within_the_limit_is_kept_whatever_its_spread(monkeypatch):
    fit = _gain_fit(1.2, 0.1)
    monkeypatch.setattr(step, "fit_step", lambda *args, **kwargs: fit)
    f = _finding(_analyze(quad_hover_log()), "roll")
    assert f.value is not None and "not measured" not in f.detail


def test_only_a_unit_gain_loop_is_gated():
    assert step.UNIT_GAIN_LOOPS == frozenset({"rate"})
    assert step._gain_off(_gain_fit(1.0, 0.0), RATE) is None
    assert step._gain_off(_gain_fit(1.2, math.nan), RATE) is None
    assert step._gain_off(_gain_fit(0.7, 0.0), RATE) is not None
    # the spread is not added to the limit: 1.3 is refused even with a spread of 0.1
    assert step._gain_off(_gain_fit(1.3, 0.1), RATE) is not None


def test_a_closed_loop_flight_reads_through_the_stick():
    out = _synth(closed_loop=True, rate_disturbance=0.3, **LONG)
    for axis in ("roll", "pitch"):
        f = _finding(out, axis)
        assert re.search(
            r"settles at \d\.\d\d ± \d\.\d\d of its setpoint "
            r"\(\d+ windows, separated through the stick in ALTCTL, model explains \d+ % of "
            r"what the setpoint alone does not\)\.$",
            f.detail,
        ), f.detail
        assert out.measures[f"rate.{axis}.step_instrument"] >= 0.2
        assert out.measures[f"rate.{axis}.step_gain"] == pytest.approx(1.0, abs=0.1)
        assert f"rate.{axis}.step_gain_std" in out.measures


def test_an_acro_flight_reads_in_acro():
    out = _synth(acro=True, **LONG)
    f = _finding(out, "roll")
    assert re.search(r"\(\d+ windows, in ACRO, model explains", f.detail), f.detail
    assert "rate.roll.step_instrument" not in out.measures


def test_the_stick_path_words_its_wrong_way_reason():
    curve = StepCurve(
        np.arange(4) / 250.0, np.zeros(4), np.zeros(4), [(0.0, 1.0)], np.ones(1),
        np.zeros((1, 4)), 0.9, 0.9, path="stick", mode="ALTCTL",
    )
    t = np.arange(40) / 250.0
    mean = np.where(t < 0.04, -0.43, 1.0)
    curve = dataclasses.replace(curve, t=t, mean=mean, std=0 * t, curves=np.tile(mean, (3, 1)))
    assert step.fit_step(curve, 250.0, "rate", "ALTCTL") == (
        "the step response first moves the wrong way (to -0.43 of its final value): even "
        "separated through the stick, an oscillation or a pilot reacting to the motion masks "
        "the response, so the step cannot be separated; fly with sharp stick inputs"
    )


def test_overshoot_above_30_percent_warns():
    out = _synth(damping=0.3)  # 37 % overshoot
    for axis in AXES:
        f = _finding(out, axis)
        assert f.value > 30.0
        assert f.level == "warning"


def test_delay_follows_the_injected_delay():
    est = {d: _synth(rate_delay_s=d).measures["rate.roll.delay_s"] for d in (0.020, 0.050)}
    assert est[0.050] - est[0.020] == pytest.approx(0.030, abs=0.003)


@functools.cache
def _roll_curve(**overrides):
    log = quad_hover_log(**overrides)
    sp = log.signal("vehicle_rates_setpoint.roll")
    meas = log.signal("vehicle_angular_velocity.xyz[0]")
    spans = split_spans(air(_ctx(log)), log.dropouts)
    curve = deconvolve(sp, meas, spans, RATE, median_rate(meas.t))
    assert isinstance(curve, StepCurve), curve
    return curve


def _window_count(finding):
    return int(re.search(r"\((\d+) windows", finding.detail).group(1))


def test_a_dropout_is_not_crossed():
    log = quad_hover_log(dropout_s=40.0)
    assert log.dropouts == [(40.0, 1.0)]
    curve = _roll_curve(dropout_s=40.0)
    for w0, w1 in curve.windows:
        assert w1 <= 40.0 or w0 >= 41.0
    # Through the analyzer: the windows around the dropout are dropped, so it counts fewer
    # windows than on the same flight without one (this fails if the dropouts were ignored).
    with_dropout = _finding(_synth(dropout_s=40.0), "roll")
    assert _window_count(with_dropout) == len(curve.windows)
    assert _window_count(with_dropout) < _window_count(_finding(_synth(), "roll"))
    window = with_dropout.window
    assert window[1] <= 40.0 or window[0] >= 41.0


def test_the_synthetic_flight_has_no_dropout_by_default():
    assert quad_hover_log().dropouts == []


def test_step_plot_has_a_lag_panel_and_a_time_panel():
    out = _synth()
    plot = _plot(out, "roll")
    assert plot.job == "tuning"
    assert plot.title == "Roll rate step response"
    lag, time = plot.panels
    assert lag.x == "lag"
    assert lag.signals == [
        "derived:rate.roll.step", "derived:rate.roll.step_hi", "derived:rate.roll.step_lo",
        "derived:rate.roll.step_fit",
    ]
    assert len(lag.labels) == len(lag.signals)
    assert time.x == "time"
    assert time.signals == ["vehicle_rates_setpoint.roll", "vehicle_angular_velocity.xyz[0]"]
    curve = _roll_curve()
    best = curve.windows[int(np.argmax(curve.inputs))]
    assert plot.window == best
    assert _finding(out, "roll").window == best

    mean = out.derived["rate.roll.step"]
    hi, lo, fit = (out.derived[f"rate.roll.{k}"] for k in ("step_hi", "step_lo", "step_fit"))
    np.testing.assert_allclose(mean.t, curve.t)  # lag seconds
    assert mean.t[0] == 0.0 and len(mean.t) == round(RATE.response_s * 250)
    np.testing.assert_allclose(mean.y, curve.mean)
    np.testing.assert_allclose(hi.y, curve.mean + curve.std)
    np.testing.assert_allclose(lo.y, curve.mean - curve.std)
    np.testing.assert_allclose(fit.t, curve.t)
    assert np.max(np.abs(fit.y - mean.y)) < 0.1  # the fit follows the curve


def test_flat_setpoint_gives_no_delay_number():
    # the whole tuning job; the synthetic flight logs no rate_ctrl_status (limits' integrators)
    out, na = _run(quad_hover_log(flat_setpoint=True), analyzer_list=tuning.ANALYZERS)
    assert all(
        (r["analyzer"] == "limits" and "integ" in r["reason"])
        or r["analyzer"] == "tecs_tuning"
        for r in other_reasons(na)
    )
    for axis in AXES:
        assert f"rate.{axis}.delay_s" not in out.measures
        f = _finding(out, axis)
        assert f.value is None
        assert f.level == "info"
        assert "input" in f.detail
        assert f.detail.startswith(f"{axis.capitalize()} rate step response not measured: ")
        assert f.plot is None  # no curve, nothing to plot
        assert f.window == (8.0, 110.0)  # the in-air hull
        assert f"rate.{axis}.tracking_error_rms" in out.measures


def test_velocity_step_matches_the_generator():
    out = _synth(velocity_loop=True)
    overshoot = math.exp(-VELOCITY_ZETA * math.pi / math.sqrt(1 - VELOCITY_ZETA**2))  # 4.6 %
    for axis in NED_AXES:
        f = _finding(out, axis, "velocity")
        assert f.value is not None, f.detail
        assert f.title == f"{axis.capitalize()} velocity step response"
        assert f.level == "info"  # velocity overshoot has no limit
        assert f.limit is None and f.limit_kind is None
        assert f.plot == f"tuning.velocity.{axis}.step"
        assert _plot(out, axis, "velocity").panels[1].signals == [
            f"vehicle_local_position_setpoint.v{'xyz'[NED_AXES.index(axis)]}",
            f"vehicle_local_position.v{'xyz'[NED_AXES.index(axis)]}",
        ]
        assert out.measures[f"velocity.{axis}.delay_s"] == pytest.approx(
            VELOCITY_DELAY_S, abs=0.05
        )
        assert out.measures[f"velocity.{axis}.overshoot"] == pytest.approx(overshoot, abs=0.03)
        assert out.measures[f"velocity.{axis}.step_skill"] > 0.9
        assert f"velocity.{axis}.step_vaf" in out.measures  # not differenced


def test_position_step_matches_the_generator():
    # The 10 Hz position setpoint is a sampled trajectory: held, it would lag by half a sample
    # (about 45 ms here); interpolated (Loop.hold_setpoint False) it does not.
    assert LOOPS["position"].hold_setpoint is False
    assert all(LOOPS[name].hold_setpoint for name in ("rate", "attitude", "velocity"))
    out = _synth(velocity_loop=True)
    overshoot = math.exp(-VELOCITY_ZETA * math.pi / math.sqrt(1 - VELOCITY_ZETA**2))
    for axis in NED_AXES:
        f = _finding(out, axis, "position")
        assert f.value is not None, f.detail
        assert f.title == f"{axis.capitalize()} position step response"
        assert f.level == "info" and f.limit is None
        assert out.measures[f"position.{axis}.delay_s"] == pytest.approx(
            VELOCITY_DELAY_S, abs=0.05
        )
        assert out.measures[f"position.{axis}.overshoot"] == pytest.approx(overshoot, abs=0.03)
        assert f"position.{axis}.step_vaf" not in out.measures  # differenced: skill alone


# Finite runs of the north velocity setpoint, NaN elsewhere: each starts 1.25 s after a point
# of the 2.5 s hop grid laid from takeoff (8 s), so a window of the grid never fits in one.
_OFF_GRID_RUNS = [19.25 + 12.5 * k for k in range(6)]


def _north_velocity_runs(length_s, published_only=False):
    """Signals and spans of the velocity_loop flight with its north velocity setpoint finite
    only in _OFF_GRID_RUNS, each length_s long; with published_only, not NaN but not
    published outside them (the topic stops, as in Stabilized)."""
    log = quad_hover_log(velocity_loop=True)
    topics = dict(log.topics)
    data = dict(topics[("vehicle_local_position_setpoint", 0)])
    t = data["timestamp"]
    finite = np.zeros(len(t), bool)
    for a in _OFF_GRID_RUNS:
        finite |= (t >= a) & (t <= a + length_s)
    if published_only:
        data = {k: v[finite] for k, v in data.items()}
    else:
        data["vx"] = np.where(finite, data["vx"], np.nan)
    topics[("vehicle_local_position_setpoint", 0)] = data
    log = dataclasses.replace(log, topics=topics)
    sp, meas = loop_pair(_ctx(log), LOOPS["velocity"], "north")
    return sp, meas, split_spans(air(_ctx(log)), log.dropouts)


def test_windows_are_laid_on_the_finite_setpoint_runs():
    sp, meas, spans = _north_velocity_runs(11.0)
    curve = deconvolve(sp, meas, spans, LOOPS["velocity"], median_rate(meas.t))
    assert isinstance(curve, StepCurve), curve  # the hop grid alone finds no window
    assert len(curve.windows) == len(_OFF_GRID_RUNS)  # one in each run
    for w0, w1 in curve.windows:
        assert any(a <= w0 and w1 <= a + 11.0 for a in _OFF_GRID_RUNS), (w0, w1)


@pytest.mark.parametrize("published_only", [False, True])
def test_a_missing_setpoint_is_named_when_it_costs_every_window(published_only):
    # every run shorter than a window; outside them NaN, or not published at all
    sp, meas, spans = _north_velocity_runs(8.0, published_only)
    reason = deconvolve(sp, meas, spans, LOOPS["velocity"], median_rate(meas.t))
    assert isinstance(reason, str)
    missing = re.fullmatch(
        r"the velocity setpoint is missing for (\d+) s of the air time, leaving only 0 windows "
        r"of 10 s with enough setpoint input \(standard deviation at least 0\.2 m/s\); 5 are "
        r"needed",
        reason,
    )
    assert missing, reason
    # 102 s in the air, about 6 x 8 s of it with a setpoint
    assert int(missing.group(1)) == pytest.approx(102 - 6 * 8, abs=2)


_SILENT = (20.0, 60.0)


@functools.cache
def _silent_setpoint_log():
    """The velocity_loop flight with the local position setpoint not published from 20 to
    60 s, as PX4 does in Stabilized or Acro, while the vehicle drifts 5 m north and east."""
    log = quad_hover_log(velocity_loop=True)
    topics = dict(log.topics)
    sp = topics[("vehicle_local_position_setpoint", 0)]
    keep = ~((sp["timestamp"] > _SILENT[0]) & (sp["timestamp"] < _SILENT[1]))
    topics[("vehicle_local_position_setpoint", 0)] = {k: v[keep] for k, v in sp.items()}
    lp = dict(topics[("vehicle_local_position", 0)])
    t = lp["timestamp"]
    m = (t > _SILENT[0]) & (t < _SILENT[1])
    phase = (t[m] - _SILENT[0]) / (_SILENT[1] - _SILENT[0]) * np.pi
    for c in "xy":
        lp[c] = np.array(lp[c], dtype=np.float64)
        lp[c][m] += 5.0 * np.sin(phase)
        lp[f"v{c}"] = np.array(lp[f"v{c}"], dtype=np.float64)
        lp[f"v{c}"][m] += 5.0 * np.pi / (_SILENT[1] - _SILENT[0]) * np.cos(phase)
    topics[("vehicle_local_position", 0)] = lp
    return dataclasses.replace(log, topics=topics)


def _local_out(log):
    return _analyze(log, analyzer_list=[tracking.ANALYZER, step.ANALYZER])


def test_a_silent_setpoint_is_left_out_of_tracking():
    base = _local_out(quad_hover_log(velocity_loop=True))
    out = _local_out(_silent_setpoint_log())
    for loop in ("velocity", "position"):
        for axis in ("north", "east"):
            fid = f"tuning.{loop}.{axis}.tracking"
            before = next(f for f in base.findings if f.id == fid)
            after = next(f for f in out.findings if f.id == fid)
            # neither held nor interpolated across the silence: the drift does not count
            assert after.value == pytest.approx(before.value, rel=0.3), fid
            err = out.derived[f"{loop}.{axis}.error"]
            inside = (err.t > _SILENT[0] + 1.0) & (err.t < _SILENT[1])
            assert np.isnan(err.y[inside]).all(), fid


def test_a_silent_setpoint_is_named_when_the_step_is_refused():
    out = _local_out(_silent_setpoint_log())
    for loop in ("velocity", "position"):
        for axis in NED_AXES:
            f = _finding(out, axis, loop)
            assert f.value is not None or "setpoint is missing for" in f.detail, f.detail
            if f.value is not None:  # no kept window reaches into the silence
                windows = [w for w in _step_windows(out, loop, axis)]
                assert all(w1 <= _SILENT[0] + 1.0 or w0 >= _SILENT[1] for w0, w1 in windows)


def _step_windows(out, loop, axis):
    log = _silent_setpoint_log()
    ctx = _ctx(log)
    sp, meas = loop_pair(ctx, LOOPS[loop], axis)
    curve = deconvolve(sp, meas, split_spans(air(ctx), log.dropouts), LOOPS[loop],
                       median_rate(meas.t))
    return curve.windows if isinstance(curve, StepCurve) else []


def test_a_coarse_log_keeps_the_curve_and_gives_the_slow_reason():
    out = _synth(rate_hz=50.0)
    for axis in AXES:
        f = _finding(out, axis)
        assert f.value is None and f.level == "info"
        assert "SDLOG_PROFILE" in f.detail
        assert f"rate.{axis}.delay_s" not in out.measures
        plot = _plot(out, axis)  # a curve that does not fit still gets its plot
        assert f.plot == plot.id
        assert plot.panels[0].signals == [
            f"derived:rate.{axis}.step", f"derived:rate.{axis}.step_hi",
            f"derived:rate.{axis}.step_lo",
        ]
        assert f"rate.{axis}.step_fit" not in out.derived


def test_a_response_that_is_mostly_unrelated_noise_gives_no_numbers():
    out = _synth(rate_noise=1.0)  # noise std 1 rad/s over doublets of ~0.7
    for axis in AXES:
        f = _finding(out, axis)
        assert f"rate.{axis}.delay_s" not in out.measures
        assert f.value is None and f.level == "info"
        assert "explains" in f.detail
        assert "logged too slowly" not in f.detail


def test_a_delay_beyond_the_response_window_gives_no_numbers():
    out = _synth(rate_delay_s=0.4)  # the response starts after 0.4 of its 0.5 s
    f = _finding(out, "roll")
    assert f.value is None and f.level == "info"
    assert "does not fit a second-order loop" in f.detail
    assert "rate.roll.delay_s" not in out.measures
    assert f.plot == "tuning.rate.roll.step"


def test_two_flights_are_not_analysed_across_the_gap():
    log = quad_hover_log()
    two = dataclasses.replace(
        segment_flight(log),
        in_air=[Segment("in_air", "in_air", 8.0, 50.0), Segment("in_air", "in_air", 70.0, 110.0)],
    )
    out = _analyze(log, two)
    assert out.measures["rate.roll.delay_s"] == pytest.approx(0.020, abs=0.003)
    sp = log.signal("vehicle_rates_setpoint.roll")
    meas = log.signal("vehicle_angular_velocity.xyz[0]")
    apart = deconvolve(sp, meas, [(8.0, 50.0), (70.0, 110.0)], RATE, median_rate(meas.t))
    assert isinstance(apart, StepCurve), apart
    # every window the analyzer used lies inside one flight: as many as deconvolving the two
    # spans apart gives, fewer than one span over the gap would
    assert _window_count(_finding(out, "roll")) == len(apart.windows)
    assert len(apart.windows) < _window_count(_finding(_synth(), "roll"))
    window = _finding(out, "roll").window
    assert window[1] <= 50.0 or window[0] >= 70.0


def test_values_are_plain_python():
    out = _synth()
    for value in out.measures.values():
        assert type(value) is float and math.isfinite(value)
    for f in out.findings:
        assert type(f.value) is float
        # only the rate loop's overshoot has a limit
        assert type(f.limit) is float if f.id.startswith("tuning.rate.") else f.limit is None
        assert all(type(w) is float for w in f.window)
    json.dumps([dataclasses.asdict(f) for f in out.findings])


# --- not applicable ----------------------------------------------------------------------------
def test_missing_setpoint_topic_is_not_applicable():
    log = quad_hover_log()
    log = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "vehicle_rates_setpoint"}
    )
    out, na = _run(log)
    na = other_reasons(na)
    assert {f.id for f in out.findings} == {f"tuning.attitude.{a}.step" for a in AXES}
    assert len(na) == 3 and all(r["analyzer"] == "step_response" for r in na)
    assert "rate.roll.setpoint" in na[0]["reason"]


def test_a_missing_axis_costs_only_that_axis():
    log = quad_hover_log()
    topics = dict(log.topics)
    topics[("vehicle_rates_setpoint", 0)] = {
        k: v for k, v in topics[("vehicle_rates_setpoint", 0)].items() if k != "yaw"
    }
    out, na = _run(dataclasses.replace(log, topics=topics))
    na = other_reasons(na)
    rate_ids = {f.id for f in out.findings if f.id.startswith("tuning.rate.")}
    assert rate_ids == {"tuning.rate.roll.step", "tuning.rate.pitch.step"}
    assert len(na) == 1 and na[0]["analyzer"] == "step_response"
    assert "yaw" in na[0]["reason"] and "rate.yaw.setpoint" in na[0]["reason"]


def test_no_flight_is_not_applicable():
    out, na = _run(quad_hover_log(never_armed=True))
    assert out.findings == []
    assert "in-air" in na[0]["reason"]


def test_registered_for_multicopters_only():
    assert step.ANALYZER in tuning.ANALYZERS
    assert step.ANALYZER in analyzers.ALL
    assert step.ANALYZER.name == "step_response"
    assert step.ANALYZER.job == "tuning"
    assert step.ANALYZER.vehicle_classes == ("multicopter", "fixed_wing")


# --- real logs ---------------------------------------------------------------------------------
def _real(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    out, na = _run(load_ulog(path, topics))
    assert na == []  # real logs hold every loop's topics: nothing filtered
    return out


def _check_real(out, expected):
    """expected: axis -> text the detail holds when there are no numbers, or
    (rise s, overshoot fraction, delay s, level); 10 % / 3 pp / 3 ms."""
    for axis, want in expected.items():
        f = _finding(out, axis)
        if isinstance(want, str):
            assert f.value is None and f.level == "info"
            assert want in f.detail
            assert f"rate.{axis}.delay_s" not in out.measures
            continue
        rise, overshoot, delay, level = want
        assert out.measures[f"rate.{axis}.rise_time_s"] == pytest.approx(rise, rel=0.10)
        assert out.measures[f"rate.{axis}.overshoot"] == pytest.approx(overshoot, abs=0.03)
        assert out.measures[f"rate.{axis}.delay_s"] == pytest.approx(delay, abs=0.003)
        assert f.level == level
    json.dumps([dataclasses.asdict(f) for f in out.findings])


# Values measured when the analyzer was written (task 6 report, fix round 1). The octo logs
# rates at 286 Hz: roll (the model explains 73 % of the measurement) and pitch (66 %) fitted
# until the inverse-response gate (task 12): their curves sit at -0.05 to -0.3 of their final
# values for about 80 and 140 ms before rising (roll's first sample, +0.12, is a one-sample
# crossing), so both are refused; yaw explains 98 % but does not fit a second-order loop
# (residual 15 %). The quad logs them at 48 Hz: roll and pitch follow
# their setpoints too loosely (40 % and 32 % explained, under the 50 % gate); yaw (76 %) fits
# with spreads so wide (delay 52 ± 76 ms) and a gain of 0.60 that its numbers are withheld.
OCTO_EXPECTED = {
    "roll": "the step response first moves the wrong way (to -0.25 of its final value)",
    "pitch": "the step response first moves the wrong way (to -0.31 of its final value)",
    "yaw": "does not fit a second-order loop",
}
QUAD_EXPECTED = {
    "roll": "the model explains 40 %",
    "pitch": "the model explains 32 %",
    # fitted rise 194 ± 47 ms, overshoot 0 ± 31 %, delay 52 ± 76 ms, gain 0.60: withheld. The
    # spread rule refused it first (ruling); with the gain gate no longer widened by the gain's
    # spread, the gain gate refuses it (0.40 off 1), the same outcome for the same flight.
    "yaw": "the response settles at 0.60 of its setpoint within 0.5 s, where a rate loop "
           "settles at 1: the estimate is biased or the loop has not settled",
}


@pytest.mark.reallog
def test_octo_log_rate_step_response(octo_log_path):
    _check_real(_real(octo_log_path), OCTO_EXPECTED)


@pytest.mark.reallog
def test_quad_log_rate_step_response(quad_log_path):
    _check_real(_real(quad_log_path), QUAD_EXPECTED)


@pytest.mark.reallog
def test_quad_log_at_48_hz_never_reads_a_rise_it_cannot_resolve(quad_log_path):
    # The plan expected "logged too slowly" on every axis; the gate fires only when the fitted
    # rise is under MIN_RISE_SAMPLES samples (Task 6 ruling). Each axis is either refused with a
    # reason or rises over at least 5 samples: roll and pitch are refused by the VAF gate, yaw
    # rises in about 194 ms, 9 samples at 48 Hz.
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    log = load_ulog(quad_log_path, topics)
    out = _analyze(log)
    for axis in AXES:
        fs = median_rate(loop_pair(_ctx(log), RATE, axis)[1].t)
        assert 45.0 < fs < 52.0
        f = _finding(out, axis)
        if f.value is None:
            assert "not measured: " in f.detail and f.level == "info"
            continue
        assert out.measures[f"rate.{axis}.rise_time_s"] >= MIN_RISE_SAMPLES / fs


# Rate steps on the 668 Hz quads, flown in ALTCTL: the rate setpoint is mostly the attitude
# loop's reaction to the measured motion, so each axis takes the stick-separated path (the
# closed-loop rate plan, Task 7). Values measured when that path was written; the plan's
# Amendments hold the per-axis table (instrument strength, windows, VAF, skill, gain).
_THROUGH_THE_STICK = re.compile(r"settles at (\d\.\d\d) ± (\d\.\d\d) of its setpoint "
                                r"\(\d+ windows, separated through the stick in ALTCTL, model "
                                r"explains \d+ % of what the setpoint alone does not\)\.$")
_WRONG_WAY = re.compile(r"first moves the wrong way \(to (-?[\d.]+) of its final value\): even "
                        r"separated through the stick")


def _check_stick(out, expected):
    """expected: axis -> refusal text (as _check_real), or (rise s, overshoot fraction, delay s,
    gain, instrument strength, gain spread): published through the stick, within _check_real's
    tolerances, the gain within 0.05, the strength within 0.05 and the reading's spread within
    0.03."""
    _check_real(out, {
        axis: want if isinstance(want, str) else (*want[:3], "pass")
        for axis, want in expected.items()
    })
    for axis, want in expected.items():
        if isinstance(want, str):
            assert f"rate.{axis}.step_gain" not in out.measures
            continue
        gain, instrument = want[3:5]
        m = _THROUGH_THE_STICK.search(_finding(out, axis).detail)
        assert m, _finding(out, axis).detail
        assert float(m.group(1)) == pytest.approx(gain, abs=0.05)  # the reading shows the gain
        assert float(m.group(2)) == pytest.approx(want[5], abs=0.03)  # and its spread
        assert out.measures[f"rate.{axis}.step_gain"] == pytest.approx(gain, abs=0.05)
        assert out.measures[f"rate.{axis}.step_instrument"] == pytest.approx(instrument, abs=0.05)
        assert _plot(out, axis) is not None


@pytest.mark.reallog
def test_fifo_clean_log_rate_steps_through_the_stick(fifo_clean_path):
    # Roll 39 windows, strength 0.81, VAF 0.83, rise 85 +- 11 ms, overshoot 1 +- 3 %, delay
    # 12 +- 4 ms, gain 1.21 +- 0.12. Pitch 83 windows, strength 0.70, VAF 0.66, rise 121 +- 19
    # ms, overshoot 0 +- 1 %, delay 17 +- 12 ms, gain 0.83 +- 0.13. Today's estimator read both
    # as moving the wrong way first (-1.09, -1.82). Yaw: the stick moves in 4 of 101 windows
    # (std at least 0.02), but its part of the yaw-rate setpoint never reaches 0.05 rad/s, so
    # the reason is the window count, not "the stick does not move" (plan Amendments).
    _check_stick(_real(fifo_clean_path), {
        "roll": (0.085, 0.01, 0.012, 1.21, 0.81, 0.12),
        "pitch": (0.121, 0.0, 0.017, 0.83, 0.70, 0.13),
        "yaw": "not measured: only 0 windows of 1.5 s in ALTCTL have enough stick input",
    })


@pytest.mark.reallog
def test_fifo_vibrating_log_rate_steps_through_the_stick(fifo_vibrating_path):
    # Roll: 11 windows through the stick (strength 0.87, VAF 0.81), a curve that settles at 1.09
    # without a wrong-way move, but that a second-order loop fits only to 11 % of its range.
    # Pitch (the 18 Hz vibration): 33 windows (strength 0.86, VAF 0.75), and the separated curve
    # still dips first. Yaw: the stick moves in 2 of 40 windows.
    out = _real(fifo_vibrating_path)
    _check_stick(out, {
        "roll": "not measured: the step response does not fit a second-order loop (residual 11 %",
        "pitch": "not measured: the step response first moves the wrong way",
        "yaw": "not measured: only 2 windows of 1.5 s in ALTCTL have enough stick input",
    })
    m = _WRONG_WAY.search(_finding(out, "pitch").detail)
    assert m, _finding(out, "pitch").detail
    assert float(m.group(1)) == pytest.approx(-0.63, abs=0.1)
    assert _plot(out, "roll") is not None and _plot(out, "pitch") is not None  # still shown


@pytest.mark.reallog
def test_fifo_unstable_log_rate_steps_through_the_stick(fifo_unstable_path):
    # Roll (37 windows in stage one, strength 0.61) and pitch (strength 0.90): the separated
    # model explains 0 % and 18 % of the measured rate, under the 50 % gate. Yaw: 2 windows.
    _check_stick(_real(fifo_unstable_path), {
        "roll": "not measured: the measured rate follows its setpoint too loosely to estimate a "
                "step response: the model explains 0 %",
        "pitch": "not measured: the measured rate follows its setpoint too loosely to estimate a "
                 "step response: the model explains 18 %",
        "yaw": "not measured: only 2 windows of 1.5 s in ALTCTL have enough stick input",
    })


@pytest.mark.reallog
def test_octo_fifo_logs_have_no_step_window_between_dropouts(
    fifo_octo_path, fifo_octo_quiet_path
):
    # The plan expected kept windows clear of the 12.5 s of dropouts on the first and an input
    # gate on the quiet one; both logs drop data hundreds of times, never more than 0.15 s
    # apart, so no window fits between dropouts and the reason says so, not the stick.
    for path in (fifo_octo_path, fifo_octo_quiet_path):
        out = _real(path)
        assert out.plots == []
        for f in out.findings:
            assert f.value is None and f.level == "info"
            if f.id.startswith(("tuning.rate.", "tuning.attitude.")):
                assert "no in-air span between logging dropouts holds one" in f.detail, f.detail
                assert "input" not in f.detail


@pytest.mark.reallog
def test_octo_fifo_log_whole_tuning_job_completes(fifo_octo_path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    out, na = _run(load_ulog(fifo_octo_path, topics), analyzer_list=tuning.ANALYZERS)
    assert [r for r in na if r["analyzer"] != "tecs_tuning"] == []
    assert not [f for f in out.findings if f.id.startswith("engine.")]  # nothing raised
    jobs = {f.id.split(".")[1] for f in out.findings}
    assert jobs == {"rate", "attitude", "velocity", "position", "oscillation", "limits", "noise"}
    json.dumps([dataclasses.asdict(f) for f in out.findings])


def _local_findings(path):
    """Tracking and step findings of the velocity and position loops, by id; only the topics
    they and the flight segmentation need are loaded."""
    names = [n for loop in ("velocity", "position") for n in (*LOOPS[loop].setpoint,
                                                              *LOOPS[loop].measured)]
    log = load_ulog(path, topics_for(names) | SEGMENT_TOPICS | VEHICLE_TOPICS)
    ctx = _ctx(log)
    spans = split_spans(air(ctx), log.dropouts)
    out = {}
    for name in ("velocity", "position"):
        loop = LOOPS[name]
        for axis in loop.axes:
            got = loop_signals(ctx, loop, axis)
            assert not isinstance(got, str), got  # every log here holds the fields
            out[f"tuning.{name}.{axis}.tracking"] = tracking._axis(loop, axis, *got, spans)[0]
            out[f"tuning.{name}.{axis}.step"] = step._axis(loop, axis, *got[:2], spans)[0]
    return out


def _no_setpoint(loop):
    return f"no {loop} setpoint in flight (likely not controlled in the modes flown)."


@pytest.mark.reallog
def test_octo_log_velocity_steps_are_refused_by_the_skill_gate(octo_log_path):
    # POSCTL: the measured velocity follows its smoothed 10 Hz setpoint as closely as the
    # setpoint itself predicts it (skill 13 to 32 %)
    found = _local_findings(octo_log_path)
    for axis in NED_AXES:
        f = found[f"tuning.velocity.{axis}.step"]
        assert f.value is None and f.level == "info"
        assert "the measured velocity follows its setpoint without measurable dynamics" in (
            f.detail
        )
        assert found[f"tuning.velocity.{axis}.tracking"].value is not None


@pytest.mark.reallog
def test_fifo_clean_log_horizontal_loops_have_no_setpoint_in_flight(fifo_clean_path):
    # ALTCTL: only the vertical axis is controlled, north and east setpoints are NaN
    found = _local_findings(fifo_clean_path)
    for loop in ("velocity", "position"):
        for axis in ("north", "east"):
            for kind in ("tracking", "step"):
                f = found[f"tuning.{loop}.{axis}.{kind}"]
                assert f.value is None and f.level == "info"
                assert f.detail.endswith(_no_setpoint(loop)), f.detail
        assert found[f"tuning.{loop}.down.tracking"].value is not None


@pytest.mark.reallog
def test_fifo_octo_log_position_has_no_setpoint_in_flight(fifo_octo_path):
    # STAB throughout: the setpoint topic holds one NaN sample from before the log starts, so
    # the fields exist (no not-applicable entry) and nothing is controlled in flight
    found = _local_findings(fifo_octo_path)
    for axis in NED_AXES:
        for kind in ("tracking", "step"):
            f = found[f"tuning.position.{axis}.{kind}"]
            assert f.value is None and f.level == "info"
            assert f.detail.endswith(_no_setpoint("position")), f.detail
