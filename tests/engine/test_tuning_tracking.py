import dataclasses
import json

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.tuning import tracking
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import Segment
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import EVENTS, quad_hover_log

AXES = ("roll", "pitch", "yaw")


def _run(log, segments=None):
    ctx = AnalysisContext(log, detect_vehicle(log), segments or segment_flight(log))
    return run_analyzers(ctx, [tracking.ANALYZER])


def _analyze(log, segments=None):
    out, not_applicable = _run(log, segments)
    assert not_applicable == []
    return out


def _finding(out, axis):
    return next(f for f in out.findings if f.id == f"tuning.rate.{axis}.tracking")


def _rate_ids(items):
    return {x.id for x in items if x.id.startswith("tuning.rate.")}


@pytest.fixture(scope="module")
def synth_out():
    return _analyze(quad_hover_log())


# --- error and RMS on the synthetic flight -----------------------------------------------------
def test_rms_error_matches_the_generator_arrays(synth_out):
    log = quad_hover_log()
    rates = log.topics[("vehicle_angular_velocity", 0)]
    sps = log.topics[("vehicle_rates_setpoint", 0)]
    t = rates["timestamp"]
    in_air = (t >= EVENTS["takeoff"]) & (t <= EVENTS["land"])
    for i, axis in enumerate(AXES):
        err = (sps[axis] - rates[f"xyz[{i}]"])[in_air]
        expected = float(np.sqrt(np.mean(err**2)))
        assert synth_out.measures[f"rate.{axis}.tracking_error_rms"] == pytest.approx(
            expected, rel=0.05
        )
        assert _finding(synth_out, axis).value == pytest.approx(expected, rel=0.05)


def test_error_is_saved_as_a_derived_signal(synth_out):
    log = quad_hover_log()
    rates = log.topics[("vehicle_angular_velocity", 0)]
    err = synth_out.derived["rate.roll.error"]
    assert len(err.t) == len(rates["timestamp"])
    assert err.unit == "rad/s"
    i = int(60 * 250)  # in air
    expected = log.topics[("vehicle_rates_setpoint", 0)]["roll"][i] - rates["xyz[0]"][i]
    assert err.y[i] == pytest.approx(expected)
    assert np.isnan(err.y[int(2 * 250)])  # on the ground


# --- findings and plots ------------------------------------------------------------------------
def test_finding_fields_on_the_clean_flight(synth_out):
    finding = _finding(synth_out, "roll")
    assert finding.job == "tuning"
    assert finding.title == "Roll rate tracking"
    assert finding.level == "info"
    assert finding.unit == "rad/s"
    assert finding.plot == "tuning.rate.roll"
    assert finding.signals == [
        "vehicle_rates_setpoint.roll", "vehicle_angular_velocity.xyz[0]",
        "derived:rate.roll.error",
    ]
    assert finding.detail == (
        f"Roll rate follows its setpoint with {finding.value:.2f} rad/s RMS error."
    )
    assert 8.0 <= finding.window[0] and finding.window[1] <= 110.5
    assert finding.window[1] - finding.window[0] == pytest.approx(10.0)


def test_plot_has_setpoint_and_measured_over_the_error(synth_out):
    plot = next(p for p in synth_out.plots if p.id == "tuning.rate.pitch")
    assert plot.job == "tuning"
    assert len(plot.panels) == 2
    assert plot.panels[0].signals == [
        "vehicle_rates_setpoint.pitch", "vehicle_angular_velocity.xyz[1]",
    ]
    assert plot.panels[1].signals == ["derived:rate.pitch.error"]
    assert plot.window == _finding(synth_out, "pitch").window


def test_oscillation_puts_the_worst_window_on_it_and_warns():
    out = _analyze(quad_hover_log(rate_osc_hz=14.0))
    roll = _finding(out, "roll")
    assert roll.level == "warning"
    assert roll.window[0] == pytest.approx(30.0, abs=1.5)
    assert roll.limit_kind == "max"
    assert roll.value > roll.limit >= 0.15
    assert _finding(out, "pitch").level == "info"


def test_values_are_plain_python():
    out = _analyze(quad_hover_log())
    for value in out.measures.values():
        assert type(value) is float
    for f in out.findings:
        assert type(f.value) is float
        assert all(type(w) is float for w in f.window)
    json.dumps([dataclasses.asdict(f) for f in out.findings])


def test_tracking_reports_no_delay(synth_out):
    for axis in AXES:
        assert f"rate.{axis}.delay_s" not in synth_out.measures
        assert "delay" not in _finding(synth_out, axis).detail


def test_the_worst_window_never_straddles_the_gap_between_two_flights():
    log = quad_hover_log()
    two = dataclasses.replace(
        segment_flight(log),
        in_air=[Segment("in_air", "in_air", 8.0, 50.0), Segment("in_air", "in_air", 70.0, 110.0)],
    )
    out = _analyze(log, two)
    window = _finding(out, "roll").window
    assert window[1] <= 50.0 or window[0] >= 70.0  # never straddles the gap


# --- not applicable ----------------------------------------------------------------------------
def test_missing_setpoint_topic_is_not_applicable():
    log = quad_hover_log()
    log = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "vehicle_rates_setpoint"}
    )
    out, na = _run(log)
    assert {f.id for f in out.findings} == {f"tuning.attitude.{a}.tracking" for a in AXES}
    assert len(na) == 3 and all(r["analyzer"] == "loop_tracking" for r in na)
    assert "rate.roll.setpoint" in na[0]["reason"]


def _without_field(log, topic, field_name):
    topics = dict(log.topics)
    topics[(topic, 0)] = {k: v for k, v in topics[(topic, 0)].items() if k != field_name}
    return dataclasses.replace(log, topics=topics)


def test_a_missing_axis_costs_only_that_axis():
    log = _without_field(quad_hover_log(), "vehicle_rates_setpoint", "yaw")
    out, na = _run(log)
    assert _rate_ids(out.findings) == {
        "tuning.rate.roll.tracking", "tuning.rate.pitch.tracking"
    }
    assert _rate_ids(out.plots) == {"tuning.rate.roll", "tuning.rate.pitch"}
    assert {k for k in out.derived if k.startswith("rate.")} == {
        "rate.roll.error", "rate.pitch.error"
    }
    assert len(na) == 1 and na[0]["analyzer"] == "loop_tracking"
    assert "yaw" in na[0]["reason"] and "rate.yaw.setpoint" in na[0]["reason"]


def test_an_axis_without_overlap_in_flight_gives_a_finding_without_a_number():
    log = quad_hover_log()
    topics = dict(log.topics)
    rates = dict(topics[("vehicle_angular_velocity", 0)])
    rates["xyz[2]"] = np.full_like(rates["xyz[2]"], np.nan)
    topics[("vehicle_angular_velocity", 0)] = rates
    out, na = _run(dataclasses.replace(log, topics=topics))
    assert na == []  # the data is there, it is just unusable (Ruling 3)
    yaw = _finding(out, "yaw")
    assert yaw.value is None and yaw.level == "info"
    assert yaw.detail == (
        "Yaw rate tracking not measured: the setpoint and the measurement never overlap in "
        "flight."
    )
    assert yaw.window == (8.0, 110.0)  # the in-air hull
    assert yaw.plot is None
    assert "rate.yaw.tracking_error_rms" not in out.measures
    assert _finding(out, "roll").value is not None


def test_no_flight_is_not_applicable():
    out, na = _run(quad_hover_log(never_armed=True))
    assert out.findings == []
    assert "in-air" in na[0]["reason"]


def test_registered_for_multicopters_only():
    assert tracking.ANALYZER in analyzers.ALL
    assert tracking.ANALYZER.name == "loop_tracking"
    assert tracking.ANALYZER.job == "tuning"
    assert tracking.ANALYZER.vehicle_classes == ("multicopter",)


# --- real logs ---------------------------------------------------------------------------------
def _real(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    return _analyze(load_ulog(path, topics))


def _check_real(out, expected):
    """expected: axis -> (rms rad/s, level, worst window start s); 3 % / 1.5 s."""
    for axis, (rms, level, start) in expected.items():
        assert out.measures[f"rate.{axis}.tracking_error_rms"] == pytest.approx(rms, rel=0.03)
        assert f"rate.{axis}.delay_s" not in out.measures  # the step analyzer's now
        finding = _finding(out, axis)
        assert finding.level == level
        assert finding.window[0] == pytest.approx(start, abs=1.5)
    json.dumps([dataclasses.asdict(f) for f in out.findings])


# Values measured when the analyzer was written (see the task 5 report of the first cut).
QUAD_EXPECTED = {
    "roll": (0.0434, "info", 1236.0),
    "pitch": (0.0382, "info", 7.0),
    "yaw": (0.0388, "info", 1115.0),
}
OCTO_EXPECTED = {
    "roll": (0.0459, "info", 1522.4),
    "pitch": (0.0641, "info", 1522.4),
    "yaw": (0.0868, "info", 679.1),
}


@pytest.mark.reallog
def test_quad_log_rate_tracking(quad_log_path):
    _check_real(_real(quad_log_path), QUAD_EXPECTED)


@pytest.mark.reallog
def test_octo_log_rate_tracking(octo_log_path):
    _check_real(_real(octo_log_path), OCTO_EXPECTED)
