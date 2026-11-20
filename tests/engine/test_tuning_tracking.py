import dataclasses
import json

import numpy as np
import pytest
from scipy.signal import cont2discrete, lfilter

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.tuning import tracking as rate_tracking
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import Segment
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import DEFAULTS, EVENTS, quad_hover_log

AXES = ("roll", "pitch", "yaw")


def _run(log, segments=None):
    ctx = AnalysisContext(log, detect_vehicle(log), segments or segment_flight(log))
    return run_analyzers(ctx, [rate_tracking.ANALYZER])


def _analyze(log, segments=None):
    out, not_applicable = _run(log, segments)
    assert not_applicable == []
    return out


def _finding(out, axis):
    return next(f for f in out.findings if f.id == f"tuning.rate.{axis}.tracking")


def _total_delay_s(pure_delay_s):
    """Delay a cross-correlation sees in the synthetic rate response.

    The response is a second-order system plus a pure delay, so the lag of the correlation peak
    is the pure delay plus the system's own phase lag, not the pure delay alone. This is the lag
    of that peak for one noise-free doublet through the exact system (generator parameters,
    5 kHz grid), found by the definition of the correlation, independent of the analyzer.
    """
    fs = 5000.0
    wn, zeta = DEFAULTS["natural_freq"], DEFAULTS["damping"]
    num, den, _ = cont2discrete(([wn * wn], [1.0, 2 * zeta * wn, wn * wn]), 1 / fs, method="zoh")
    half = int(0.5 * fs)
    x = np.zeros(int(4 * fs))
    x[int(fs):int(fs) + half] = 1.0
    x[int(fs) + half:int(fs) + 2 * half] = -1.0
    x_delayed = np.interp(np.arange(len(x)) / fs - pure_delay_s, np.arange(len(x)) / fs, x, left=0)
    y = lfilter(num.ravel(), den, x_delayed)
    lags = np.arange(int(0.3 * fs))
    c = np.array([np.dot(y[k:], x[:len(x) - k]) for k in lags])
    return float(np.argmax(c)) / fs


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


# --- delay -------------------------------------------------------------------------------------
@pytest.mark.parametrize("pure_delay", [0.020, 0.050])
def test_delay_matches_the_known_total_delay_of_the_synthetic_system(pure_delay):
    out = _analyze(quad_hover_log(rate_delay_s=pure_delay))
    for axis in AXES:
        assert out.measures[f"rate.{axis}.delay_s"] == pytest.approx(
            _total_delay_s(pure_delay), abs=0.003
        )


def test_changing_the_injected_delay_moves_the_estimate_by_the_same_amount():
    est = {
        d: _analyze(quad_hover_log(rate_delay_s=d)).measures["rate.roll.delay_s"]
        for d in (0.020, 0.050)
    }
    assert est[0.050] - est[0.020] == pytest.approx(0.030, abs=0.003)


def test_flat_setpoint_gives_no_delay_number():
    out = _analyze(quad_hover_log(flat_setpoint=True))
    for axis in AXES:
        assert f"rate.{axis}.delay_s" not in out.measures
        assert "setpoint too quiet to measure delay" in _finding(out, axis).detail
        assert f"rate.{axis}.tracking_error_rms" in out.measures


def test_a_delay_beyond_the_search_range_is_not_reported():
    out = _analyze(quad_hover_log(rate_delay_s=0.4))
    assert "rate.roll.delay_s" not in out.measures
    assert "not similar enough" in _finding(out, "roll").detail


def test_a_response_that_is_mostly_unrelated_noise_gives_no_delay():
    out = _analyze(quad_hover_log(rate_noise=1.0))  # noise std 1 rad/s over doublets of ~0.7
    for axis in AXES:
        assert f"rate.{axis}.delay_s" not in out.measures
        assert "setpoint and response not similar enough to measure delay" in (
            _finding(out, axis).detail
        )
        assert f"rate.{axis}.tracking_error_rms" in out.measures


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
    assert "Roll rate follows its setpoint with" in finding.detail
    assert "rad/s RMS error and" in finding.detail
    assert "ms delay" in finding.detail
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


def test_two_flights_are_not_correlated_across_the_gap():
    log = quad_hover_log()
    two = dataclasses.replace(
        segment_flight(log),
        in_air=[Segment("in_air", "in_air", 8.0, 50.0), Segment("in_air", "in_air", 70.0, 110.0)],
    )
    out = _analyze(log, two)
    assert out.measures["rate.roll.delay_s"] == pytest.approx(_total_delay_s(0.020), abs=0.003)
    window = _finding(out, "roll").window
    assert window[1] <= 50.0 or window[0] >= 70.0  # never straddles the gap


# --- not applicable ----------------------------------------------------------------------------
def test_missing_setpoint_topic_is_not_applicable():
    log = quad_hover_log()
    log = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "vehicle_rates_setpoint"}
    )
    out, na = _run(log)
    assert out.findings == []
    assert len(na) == 1 and na[0]["analyzer"] == "rate_tracking"
    assert "rate.roll.setpoint" in na[0]["reason"]


def _without_field(log, topic, field_name):
    topics = dict(log.topics)
    topics[(topic, 0)] = {k: v for k, v in topics[(topic, 0)].items() if k != field_name}
    return dataclasses.replace(log, topics=topics)


def test_a_missing_axis_costs_only_that_axis():
    log = _without_field(quad_hover_log(), "vehicle_rates_setpoint", "yaw")
    out, na = _run(log)
    assert {f.id for f in out.findings} == {
        "tuning.rate.roll.tracking", "tuning.rate.pitch.tracking"
    }
    assert {p.id for p in out.plots} == {"tuning.rate.roll", "tuning.rate.pitch"}
    assert set(out.derived) == {"rate.roll.error", "rate.pitch.error"}
    assert len(na) == 1 and na[0]["analyzer"] == "rate_tracking"
    assert "yaw" in na[0]["reason"] and "rate.yaw.setpoint" in na[0]["reason"]


def test_an_axis_without_overlap_in_flight_costs_only_that_axis():
    log = quad_hover_log()
    topics = dict(log.topics)
    rates = dict(topics[("vehicle_angular_velocity", 0)])
    rates["xyz[2]"] = np.full_like(rates["xyz[2]"], np.nan)
    topics[("vehicle_angular_velocity", 0)] = rates
    out, na = _run(dataclasses.replace(log, topics=topics))
    assert {f.id for f in out.findings} == {
        "tuning.rate.roll.tracking", "tuning.rate.pitch.tracking"
    }
    assert len(na) == 1 and "yaw" in na[0]["reason"]


def test_no_flight_is_not_applicable():
    out, na = _run(quad_hover_log(never_armed=True))
    assert out.findings == []
    assert "in-air" in na[0]["reason"]


def test_registered_for_multicopters_only():
    assert rate_tracking.ANALYZER in analyzers.ALL
    assert rate_tracking.ANALYZER.job == "tuning"
    assert rate_tracking.ANALYZER.vehicle_classes == ("multicopter",)


# --- real logs ---------------------------------------------------------------------------------
def _real(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    return _analyze(load_ulog(path, topics))


def _check_real(out, expected):
    """expected: axis -> (rms rad/s, delay s or None, level, worst window start s); 3% / 4 ms."""
    for axis, (rms, delay, level, start) in expected.items():
        assert out.measures[f"rate.{axis}.tracking_error_rms"] == pytest.approx(rms, rel=0.03)
        if delay is None:
            assert f"rate.{axis}.delay_s" not in out.measures
        else:
            assert out.measures[f"rate.{axis}.delay_s"] == pytest.approx(delay, abs=0.004)
        finding = _finding(out, axis)
        assert finding.level == level
        assert finding.window[0] == pytest.approx(start, abs=1.5)
    json.dumps([dataclasses.asdict(f) for f in out.findings])


# Values measured when the analyzer was written (see the task 5 report). The quad's setpoint
# barely moves in flight (std 0.04 rad/s) so it has no delay; the octo's roll setpoint is under the
# excitation limit, and its pitch and yaw correlations are flat (peak minus median 0.03 and 0.02,
# under the 0.1 gate), so no real log reports a delay.
QUAD_EXPECTED = {
    "roll": (0.0434, None, "info", 1236.0),
    "pitch": (0.0382, None, "info", 7.0),
    "yaw": (0.0388, None, "info", 1115.0),
}
OCTO_EXPECTED = {
    "roll": (0.0459, None, "info", 1522.4),
    "pitch": (0.0641, None, "info", 1522.4),
    "yaw": (0.0868, None, "info", 679.1),
}


@pytest.mark.reallog
def test_quad_log_rate_tracking(quad_log_path):
    _check_real(_real(quad_log_path), QUAD_EXPECTED)


@pytest.mark.reallog
def test_octo_log_rate_tracking(octo_log_path):
    _check_real(_real(octo_log_path), OCTO_EXPECTED)
