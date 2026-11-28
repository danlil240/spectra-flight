import dataclasses
import json
import math

import numpy as np
import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers._common import air
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.tuning import step, tracking
from spectra_flight.engine.analyzers.tuning.loops import LOOPS, loop_pair, median_rate, split_spans
from spectra_flight.engine.analyzers.tuning.step_response import StepCurve, deconvolve
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import Segment
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import EVENTS, other_reasons, quad_hover_log

AXES = ("roll", "pitch", "yaw")
NED_AXES = ("north", "east", "down")


def _run(log, segments=None, analyzer_list=(tracking.ANALYZER,)):
    ctx = AnalysisContext(log, detect_vehicle(log), segments or segment_flight(log))
    return run_analyzers(ctx, list(analyzer_list))


def _analyze(log, segments=None):
    out, not_applicable = _run(log, segments)
    assert other_reasons(not_applicable) == []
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
    assert finding.level == "pass"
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
    assert _finding(out, "pitch").level == "pass"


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


def test_a_zero_length_dropout_gives_no_sliver_window():
    # One huge error sample between two 0 ms dropouts: cut out as a sliver, its RMS beat
    # every 10 s window and the finding pointed at a few milliseconds.
    log = quad_hover_log()
    sps = log.topics[("vehicle_rates_setpoint", 0)]
    i = int(np.searchsorted(sps["timestamp"], 30.0))
    t_i = float(sps["timestamp"][i])
    roll = np.array(sps["roll"], dtype=np.float64)
    roll[i] = 50.0
    topics = dict(log.topics)
    topics[("vehicle_rates_setpoint", 0)] = {**sps, "roll": roll}
    log = dataclasses.replace(
        log, topics=topics, dropouts=[(t_i - 0.001, 0.0), (t_i + 0.001, 0.0)]
    )
    window = _finding(_analyze(log), "roll").window
    assert window[1] - window[0] == pytest.approx(tracking.WINDOW_S)
    assert window[0] <= t_i <= window[1]


def test_a_short_span_between_dropouts_never_takes_the_window():
    t = np.arange(0.0, 30.0, 0.01)
    sq = np.full(len(t), 0.01)
    spans = [(0.0, 20.0), (20.105, 20.13)]
    sq[(t > 20.1) & (t < 20.2)] = 100.0  # the sliver's few samples carry a huge error
    window, _ = tracking._worst_window(t, sq, spans)
    assert window[1] - window[0] == pytest.approx(tracking.WINDOW_S)
    # Every span shorter than the window: the longest is the floor.
    window, _ = tracking._worst_window(t, sq, [(0.0, 5.0), (20.105, 20.13)])
    assert window == (0.0, 5.0)


def test_no_valid_sample_in_the_floored_spans_never_falls_back_to_a_sliver():
    t = np.concatenate([np.arange(0.0, 20.0, 0.01), np.arange(30.0, 39.0, 0.01), [40.0, 40.004]])
    sq = np.full(len(t), 0.01)
    sq[t < 20.0] = np.nan  # the 20 s span (the only one at the floor) holds no valid error
    sq[t >= 40.0] = 100.0  # the sliver carries a large error
    spans = [(0.0, 20.0), (30.0, 39.0), (40.0, 40.004)]
    window, rms = tracking._worst_window(t, sq, spans)
    assert 30.0 <= window[0] and window[1] <= 39.0
    assert rms == pytest.approx(0.1)


def test_the_worst_window_counts_a_sample_on_the_span_end():
    t = np.array([0.0, 5.0, 10.0])
    sq = np.array([np.nan, np.nan, 4.0])  # the only valid sample sits on the span's end
    window, rms = tracking._worst_window(t, sq, [(0.0, 10.0)])
    assert window == (0.0, 10.0)
    assert rms == pytest.approx(2.0)


# --- not applicable ----------------------------------------------------------------------------
def test_missing_setpoint_topic_is_not_applicable():
    log = quad_hover_log()
    log = dataclasses.replace(
        log, topics={k: v for k, v in log.topics.items() if k[0] != "vehicle_rates_setpoint"}
    )
    out, na = _run(log)
    na = other_reasons(na)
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
    na = other_reasons(na)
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
    assert other_reasons(na) == []  # the data is there, it is just unusable (Ruling 3)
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


# --- velocity and position loops ---------------------------------------------------------------
def _with_nan_setpoint(log, fields, t0=-math.inf, t1=math.inf):
    """The log with the local position setpoint's `fields` NaN from t0 to t1."""
    topics = dict(log.topics)
    data = dict(topics[("vehicle_local_position_setpoint", 0)])
    t = data["timestamp"]
    gone = (t >= t0) & (t < t1)
    for name in fields:
        data[name] = np.where(gone, np.nan, data[name])
    topics[("vehicle_local_position_setpoint", 0)] = data
    return dataclasses.replace(log, topics=topics)


def _tracking(out, loop, axis):
    return next(f for f in out.findings if f.id == f"tuning.{loop}.{axis}.tracking")


def test_position_tracking_findings_exist():
    log = quad_hover_log(velocity_loop=True)
    out = _analyze(log)
    meas = log.topics[("vehicle_local_position", 0)]
    sps = log.topics[("vehicle_local_position_setpoint", 0)]
    t = meas["timestamp"]
    in_air = (t >= EVENTS["takeoff"]) & (t <= EVENTS["land"])
    for loop, unit, prefix in (("position", "m", ""), ("velocity", "m/s", "v")):
        for axis, c in zip(NED_AXES, "xyz", strict=True):
            f = _tracking(out, loop, axis)
            assert f.title == f"{axis.capitalize()} {loop} tracking"
            assert f.unit == unit and f.level == "info"
            assert f.limit is None and f.limit_kind is None
            assert f.signals == [
                f"vehicle_local_position_setpoint.{prefix}{c}",
                f"vehicle_local_position.{prefix}{c}", f"derived:{loop}.{axis}.error",
            ]
            assert f.plot == f"tuning.{loop}.{axis}"
            sp_at = np.interp(t, sps["timestamp"], sps[f"{prefix}{c}"])
            expected = float(np.sqrt(np.mean((sp_at - meas[f"{prefix}{c}"])[in_air] ** 2)))
            assert f.value == pytest.approx(expected, rel=0.05)
            assert out.measures[f"{loop}.{axis}.tracking_error_rms"] == f.value
            assert out.derived[f"{loop}.{axis}.error"].unit == unit


NO_SETPOINT = "no velocity setpoint in flight (likely not controlled in the modes flown)"


def test_the_default_log_lacks_exactly_the_local_position_setpoint():
    # without velocity_loop the synthetic log has no vehicle_local_position_setpoint: each loop
    # analyzer lists exactly the 3 axes x 2 loops as not applicable, naming the setpoint
    _, na = _run(quad_hover_log(), analyzer_list=(tracking.ANALYZER, step.ANALYZER))
    expected = sorted(
        f"{loop} {axis}: the log has no {loop}_setpoint.{c}"
        for loop in ("velocity", "position")
        for axis, c in zip(NED_AXES, "xyz", strict=True)
    )
    for name in ("loop_tracking", "step_response"):
        assert sorted(r["reason"] for r in na if r["analyzer"] == name) == expected
    assert other_reasons(na) == []


def test_nan_setpoint_axis_gives_findings_without_numbers():
    # "Not applicable" in the brief's words; by Ruling 3 the data is there (the field is
    # logged, NaN), so the axis gets findings without a number, not a not-applicable entry.
    log = _with_nan_setpoint(quad_hover_log(velocity_loop=True), ["vz"])
    out, na = _run(log, analyzer_list=(tracking.ANALYZER, step.ANALYZER))
    assert na == []
    for fid, title in (
        ("tuning.velocity.down.tracking", "Down velocity tracking"),
        ("tuning.velocity.down.step", "Down velocity step response"),
    ):
        f = next(f for f in out.findings if f.id == fid)
        assert f.value is None and f.level == "info"
        assert f.detail == f"{title} not measured: {NO_SETPOINT}."
        assert f.window == (8.0, 110.0)  # the in-air hull
    assert not any(k.startswith("velocity.down.") for k in out.measures)
    assert _tracking(out, "velocity", "north").value is not None
    assert _tracking(out, "position", "down").value is not None


def test_partial_nan_setpoint_is_excluded():
    fields = ["vx", "vy", "vz", "x", "y", "z"]
    clean_log = quad_hover_log(velocity_loop=True)
    log = _with_nan_setpoint(clean_log, fields, 40.0, 60.0)
    out, na = _run(log, analyzer_list=(tracking.ANALYZER, step.ANALYZER))
    assert na == []
    meas = clean_log.topics[("vehicle_local_position", 0)]
    sps = clean_log.topics[("vehicle_local_position_setpoint", 0)]
    t = meas["timestamp"]
    # the NaN samples run 40.0 .. 59.9 s; interpolated, they spoil (39.9, 60.0)
    kept = (t >= EVENTS["takeoff"]) & (t <= EVENTS["land"]) & ((t <= 39.9) | (t >= 60.0))
    for loop, prefix in (("velocity", "v"), ("position", "")):
        for axis, c in zip(NED_AXES, "xyz", strict=True):
            f = _tracking(out, loop, axis)
            err = np.interp(t, sps["timestamp"], sps[f"{prefix}{c}"]) - meas[f"{prefix}{c}"]
            reference = float(np.sqrt(np.mean(err[kept] ** 2)))  # the clean log, NaN span cut
            assert f.value == pytest.approx(reference, rel=1e-6)
            assert out.measures[f"{loop}.{axis}.tracking_error_rms"] == f.value
    ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
    spans = split_spans(air(ctx), log.dropouts)
    for loop, last_held in (("velocity", 40.0), ("position", 39.9)):
        for axis in NED_AXES:
            sp, m = loop_pair(ctx, LOOPS[loop], axis)
            curve = deconvolve(sp, m, spans, LOOPS[loop], median_rate(m.t))
            assert isinstance(curve, StepCurve), curve
            for w0, w1 in curve.windows:  # no kept window touches the missing setpoint
                assert w1 <= last_held or w0 >= 60.0, (loop, axis, w0, w1)
    for axis in NED_AXES:
        f = next(f for f in out.findings if f.id == f"tuning.velocity.{axis}.step")
        assert f.value is not None, f.detail
        assert f.window[1] <= 40.0 or f.window[0] >= 60.0
        assert out.measures[f"velocity.{axis}.delay_s"] == pytest.approx(0.2, abs=0.05)
    for key, value in out.measures.items():
        assert math.isfinite(value), key
    for f in out.findings:
        assert f.value is None or math.isfinite(f.value), f.id


def test_no_flight_is_not_applicable():
    out, na = _run(quad_hover_log(never_armed=True))
    assert out.findings == []
    assert "in-air" in na[0]["reason"]


def test_registered_for_multicopters_only():
    assert tracking.ANALYZER in analyzers.ALL
    assert tracking.ANALYZER.name == "loop_tracking"
    assert tracking.ANALYZER.job == "tuning"
    assert tracking.ANALYZER.vehicle_classes == ("multicopter", "fixed_wing")


# --- real logs ---------------------------------------------------------------------------------
def _real(path):
    topics = analyzers.required_topics(analyzers.ALL) | SEGMENT_TOPICS | VEHICLE_TOPICS
    out, na = _run(load_ulog(path, topics))
    assert na == []  # real logs hold every loop's topics: nothing filtered
    return out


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
    "roll": (0.0434, "pass", 1236.0),
    "pitch": (0.0382, "pass", 7.0),
    "yaw": (0.0388, "pass", 1115.0),
}
OCTO_EXPECTED = {
    "roll": (0.0459, "pass", 1522.4),
    "pitch": (0.0641, "pass", 1522.4),
    "yaw": (0.0868, "pass", 679.1),
}


@pytest.mark.reallog
def test_quad_log_rate_tracking(quad_log_path):
    _check_real(_real(quad_log_path), QUAD_EXPECTED)


@pytest.mark.reallog
def test_octo_log_rate_tracking(octo_log_path):
    _check_real(_real(octo_log_path), OCTO_EXPECTED)


def _tracking(out, loop, axis):
    return next(f for f in out.findings if f.id == f"tuning.{loop}.{axis}.tracking")


# The five FIFO logs: (loop, axis) -> (RMS error, level), 5 %. Rate warns above 0.15 rad/s.
FIFO_TRACKING = {
    "clean": {
        ("rate", "roll"): (0.1156, "pass"), ("rate", "pitch"): (0.236, "warning"),
        ("rate", "yaw"): (0.1691, "warning"), ("attitude", "roll"): (0.0171, "info"),
        ("attitude", "pitch"): (0.0392, "info"), ("velocity", "down"): (0.2109, "info"),
    },
    "vibrating": {
        ("rate", "roll"): (0.2862, "warning"), ("rate", "pitch"): (0.4785, "warning"),
        ("rate", "yaw"): (0.2025, "warning"), ("attitude", "roll"): (0.0424, "info"),
        ("attitude", "pitch"): (0.0613, "info"),
    },
    "unstable": {
        ("rate", "roll"): (1.575, "warning"), ("rate", "pitch"): (0.2846, "warning"),
        ("rate", "yaw"): (0.7369, "warning"), ("attitude", "roll"): (0.0332, "info"),
    },
    "octo": {
        # rate 0.385, 0.3269, 0.1087 until silent setpoint stretches were left out (final fix
        # wave): the setpoint was interpolated across logging gaps of up to 0.5 s
        ("rate", "roll"): (0.3882, "warning"), ("rate", "pitch"): (0.3300, "warning"),
        ("rate", "yaw"): (0.1091, "pass"), ("attitude", "roll"): (0.0227, "info"),
    },
    "octo_quiet": {
        # rate roll and pitch 0.2452 and 0.2201 until silent setpoint stretches were left out
        ("rate", "roll"): (0.2464, "warning"), ("rate", "pitch"): (0.2231, "warning"),
        ("rate", "yaw"): (0.0869, "pass"), ("attitude", "roll"): (0.0098, "info"),
    },
}
# The shortest evidence window of a tracking finding with a number, per log. Before the final
# fix wave, spans cut at 0 ms dropouts gave sliver windows: 0.5 ms on the unstable quad's rate
# roll and yaw, 12 ms on the clean quad's rate yaw. Now a window is at least min(10 s, the
# longest span) long unless only a shorter span holds the loop's setpoint (position down on the
# vibrating and quiet octo logs).
FIFO_MIN_WINDOW_S = {
    "clean": 10.0, "vibrating": 1.8, "unstable": 6.5, "octo": 0.14, "octo_quiet": 0.06,
}


@pytest.mark.reallog
def test_fifo_logs_loop_tracking(
    fifo_clean_path, fifo_vibrating_path, fifo_unstable_path, fifo_octo_path,
    fifo_octo_quiet_path,
):
    paths = {
        "clean": fifo_clean_path, "vibrating": fifo_vibrating_path,
        "unstable": fifo_unstable_path, "octo": fifo_octo_path,
        "octo_quiet": fifo_octo_quiet_path,
    }
    for name, expected in FIFO_TRACKING.items():
        out = _real(paths[name])
        for (loop, axis), (rms, level) in expected.items():
            f = _tracking(out, loop, axis)
            assert f.value == pytest.approx(rms, rel=0.05), (name, loop, axis)
            assert f.level == level, (name, loop, axis)
        for f in out.findings:
            if f.id.endswith(".tracking") and f.value is not None:
                assert f.window[1] - f.window[0] >= FIFO_MIN_WINDOW_S[name], (name, f.id)
