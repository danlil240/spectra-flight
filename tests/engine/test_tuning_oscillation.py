import dataclasses
import functools
import json
import math
import re

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers import tuning
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.tuning import oscillation
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import quad_hover_log

AXES = ("roll", "pitch", "yaw")
HULL = (8.0, 110.0)


def _run(log, segments=None):
    ctx = AnalysisContext(log, detect_vehicle(log), segments or segment_flight(log))
    return run_analyzers(ctx, [oscillation.ANALYZER])


def _analyze(log):
    out, not_applicable = _run(log)
    assert not_applicable == []
    return out


@functools.cache
def _synth(**overrides):
    return _analyze(quad_hover_log(**overrides))


def _finding(out, name):
    return next(f for f in out.findings if f.id == f"tuning.oscillation.{name}")


def _plot(out, name):
    return next(p for p in out.plots if p.id == f"tuning.oscillation.{name}")


# --- a roll oscillation ------------------------------------------------------------------------
def test_a_14_hz_roll_oscillation_is_a_warning():
    out = _synth(rate_osc_hz=14.0)
    f = _finding(out, "roll")
    assert f.level == "warning"
    assert f.job == "tuning"
    assert f.unit == "rad/s"
    assert f.value > 0.0
    assert out.measures["oscillation.roll.peak_hz"] == pytest.approx(14.0, abs=1.0)
    assert out.measures["oscillation.roll.peak_rms"] == f.value
    assert "14 Hz" in f.detail
    w0, w1 = f.window
    assert 30.0 <= w0 and w1 <= 40.0
    assert f.signals[0] == "vehicle_angular_velocity.xyz[0]"
    assert f.plot == "tuning.oscillation.roll"
    for axis in ("pitch", "yaw"):
        assert _finding(out, axis).level == "info"


def test_the_oscillation_plot_has_a_psd_panel_and_a_time_panel():
    out = _synth(rate_osc_hz=14.0)
    plot = _plot(out, "roll")
    assert plot.job == "tuning"
    psd_panel, time_panel = plot.panels
    assert psd_panel.x == "frequency"
    assert psd_panel.signals == ["derived:oscillation.roll.psd"]
    assert "dB" in psd_panel.ylabel and "(rad/s)²/Hz" in psd_panel.ylabel
    assert time_panel.x == "time"
    assert time_panel.signals == ["vehicle_angular_velocity.xyz[0]"]
    assert plot.window == _finding(out, "roll").window
    psd = out.derived["oscillation.roll.psd"]
    assert psd.name == "derived:oscillation.roll.psd"
    assert psd.unit == "dB re (rad/s)²/Hz"
    assert psd.t[0] == 0.0 and psd.t[-1] == pytest.approx(125.0, abs=1.0)  # Hz
    assert np.all(np.isfinite(psd.y))
    peak = psd.y[np.argmin(np.abs(psd.t - 14.0))]
    assert peak > np.median(psd.y) + 10.0


def test_the_roll_oscillation_shows_in_the_motors():
    out = _synth(rate_osc_hz=14.0)
    f = _finding(out, "motors")
    assert f.level == "warning"
    assert f.unit == ""
    assert out.measures["oscillation.motors.peak_hz"] == pytest.approx(14.0, abs=1.0)
    assert "motor " in f.detail.lower()
    w0, w1 = f.window
    assert 30.0 <= w0 and w1 <= 40.0
    plot = _plot(out, "motors")
    assert plot.panels[0].x == "frequency"
    assert plot.panels[0].signals == ["derived:oscillation.motors.psd"]
    assert plot.panels[1].signals == [f"actuator_motors.control[{i}]" for i in range(4)]
    assert out.derived["oscillation.motors.psd"].unit == "dB re 1/Hz"


# --- a clean flight ----------------------------------------------------------------------------
def test_the_clean_flight_has_no_oscillation_peak():
    out = _synth()
    for name in (*AXES, "motors"):
        f = _finding(out, name)
        assert f.level == "info", f.detail
        assert f.value == 0.0
        assert "no oscillation peak" in f.detail
        assert f.window == HULL
        assert f.plot == f"tuning.oscillation.{name}"
        assert out.measures[f"oscillation.{name}.peak_rms"] == 0.0
        assert f"oscillation.{name}.peak_hz" not in out.measures


# --- inadequate data ---------------------------------------------------------------------------
def test_a_slow_log_gives_the_too_slow_reason():
    out = _synth(rate_hz=40.0)
    for name in (*AXES, "motors"):
        f = _finding(out, name)
        assert f.value is None and f.level == "info"
        assert "too slow" in f.detail
        assert "40 Hz" in f.detail
        assert "SDLOG_PROFILE" in f.detail and "16" in f.detail
        assert f.window == HULL
        assert f.plot is None
    assert out.plots == []


def test_a_dropout_is_not_crossed():
    log = quad_hover_log(rate_osc_hz=14.0, dropout_s=33.0)
    assert log.dropouts == [(33.0, 1.0)]
    out = _analyze(log)
    f = _finding(out, "roll")
    assert f.level == "warning"
    w0, w1 = f.window
    assert w1 <= 33.0 or w0 >= 34.0


def test_values_are_plain_python():
    out = _synth(rate_osc_hz=14.0)
    for value in out.measures.values():
        assert type(value) is float and math.isfinite(value)
    for f in out.findings:
        assert type(f.value) is float
        assert all(type(w) is float for w in f.window)
    json.dumps([dataclasses.asdict(f) for f in out.findings])


# --- not applicable ----------------------------------------------------------------------------
def test_missing_motors_cost_only_the_motors():
    log = quad_hover_log()
    log = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "actuator_motors"}
    )
    out, na = _run(log)
    assert {f.id for f in out.findings} == {f"tuning.oscillation.{a}" for a in AXES}
    assert len(na) == 1 and na[0]["analyzer"] == "oscillation"
    assert "motors" in na[0]["reason"]


def test_a_missing_axis_costs_only_that_axis():
    log = quad_hover_log()
    topics = dict(log.topics)
    topics[("vehicle_angular_velocity", 0)] = {
        k: v for k, v in topics[("vehicle_angular_velocity", 0)].items() if k != "xyz[2]"
    }
    out, na = _run(dataclasses.replace(log, topics=topics))
    assert "tuning.oscillation.yaw" not in {f.id for f in out.findings}
    assert len(na) == 1 and "rate.yaw.measured" in na[0]["reason"]


def test_nothing_to_look_at_is_not_applicable():
    log = quad_hover_log()
    log = dataclasses.replace(
        log,
        topics={k: v for k, v in log.topics.items()
                if k[0] not in ("actuator_motors", "vehicle_angular_velocity")},
    )
    out, na = _run(log)
    assert out.findings == []
    assert len(na) == 1 and na[0]["analyzer"] == "oscillation"


def test_no_flight_is_not_applicable():
    out, na = _run(quad_hover_log(never_armed=True))
    assert out.findings == []
    assert "in-air" in na[0]["reason"]


def test_registered_for_multicopters_only():
    assert oscillation.ANALYZER in tuning.ANALYZERS
    assert oscillation.ANALYZER in analyzers.ALL
    assert oscillation.ANALYZER.name == "oscillation"
    assert oscillation.ANALYZER.job == "tuning"
    assert oscillation.ANALYZER.vehicle_classes == ("multicopter", "fixed_wing")


# --- public logs -------------------------------------------------------------------------------
def _real(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    return _analyze(load_ulog(path, topics))


@pytest.mark.reallog
def test_clean_quad_has_no_oscillation(fifo_clean_path):
    out = _real(fifo_clean_path)
    for name in (*AXES, "motors"):
        f = _finding(out, name)
        assert f.level == "info" and f.value == 0.0, f.detail
        assert "no oscillation peak between 2 and 267 Hz" in f.detail


@pytest.mark.reallog
def test_vibrating_quad_oscillates_in_pitch(fifo_vibrating_path):
    out = _real(fifo_vibrating_path)
    pitch = _finding(out, "pitch")
    assert pitch.level == "warning"
    assert out.measures["oscillation.pitch.peak_hz"] == pytest.approx(18.0, abs=1.5)
    assert pitch.value == pytest.approx(0.289, rel=0.15)
    assert _finding(out, "motors").level == "warning"


@pytest.mark.reallog
def test_unstable_quad_oscillates_on_every_axis(fifo_unstable_path):
    out = _real(fifo_unstable_path)
    for name, hz in (("roll", 42.0), ("pitch", 40.0), ("yaw", 42.0), ("motors", 42.0)):
        assert _finding(out, name).level == "warning", name
        assert out.measures[f"oscillation.{name}.peak_hz"] == pytest.approx(hz, abs=1.5), name
    assert _finding(out, "roll").value == pytest.approx(1.40, rel=0.15)


@pytest.mark.reallog
def test_octo_fifo_logs_have_no_span_for_a_spectrum(fifo_octo_path, fifo_octo_quiet_path):
    # hundreds of logging dropouts leave no in-air span longer than 0.15 s
    for path in (fifo_octo_path, fifo_octo_quiet_path):
        out = _real(path)
        for name in (*AXES, "motors"):
            f = _finding(out, name)
            assert f.value is None and f.level == "info"
            # the dropouts are named: the air time held a segment before they cut it
            assert re.search(
                r"no in-air span between logging dropouts holds a 1 s spectrum segment \(the "
                r"longest is 0\.(15|096) s\)", f.detail
            ), f.detail


@pytest.mark.reallog
def test_quad_log_at_48_hz_is_too_slow_for_oscillations(quad_log_path):
    out = _real(quad_log_path)
    for axis in AXES:
        f = _finding(out, axis)
        assert f.value is None and f.level == "info"
        assert "logged too slowly (48 Hz)" in f.detail and "SDLOG_PROFILE" in f.detail


@pytest.mark.reallog
def test_octo_log_has_no_oscillation(octo_log_path):
    # 286 Hz octo: the highest local maxima stand about 7 to 8 dB above the floor at 44-45 Hz
    out = _real(octo_log_path)
    for name in (*AXES, "motors"):
        f = _finding(out, name)
        assert f.level == "info" and f.value == 0.0, f.detail
        assert "no oscillation peak between 2 and 108 Hz (logged at 270 Hz)" in f.detail
