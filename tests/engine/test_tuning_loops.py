import math
import warnings

import numpy as np
import pytest

from spectra_flight.engine.analyzers._common import air
from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.tuning.loops import (
    LOOPS,
    OPEN_LOOP_MODES,
    STALE_PERIODS,
    STICK_MODES,
    loop_instrument,
    median_rate,
    mode_spans,
    percent,
    setpoint_silences,
    split_spans,
    stick_gaps,
    uniform_pair,
)
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.results import Segment
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.signals import Signal
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle
from tests.synth import quad_hover_log


def test_split_spans_cuts_at_dropouts():
    assert split_spans([(0.0, 10.0)], [(4.0, 1.0)]) == [(0.0, 4.0), (5.0, 10.0)]
    assert split_spans([(0.0, 10.0)], [(20.0, 1.0)]) == [(0.0, 10.0)]


def test_split_spans_ignores_dropouts_under_a_millisecond():
    # ULog dropouts are whole milliseconds; a 0 ms one loses no sample of a loop signal and
    # used to cut sub-millisecond slivers out of the air time.
    assert split_spans([(0.0, 10.0)], [(4.0, 0.0), (4.0005, 0.0)]) == [(0.0, 10.0)]
    assert split_spans([(0.0, 10.0)], [(4.0, 0.001)]) == [(0.0, 4.0), (4.001, 10.0)]
    # callers cutting at their own gaps keep every cut
    assert split_spans([(0.0, 10.0)], [(4.0, 0.0001)], min_s=0.0) == [
        (0.0, 4.0), (4.0001, 10.0),
    ]


def test_split_spans_edge_cases():
    assert split_spans([], [(1.0, 1.0)]) == []
    assert split_spans([(0.0, 10.0)], []) == [(0.0, 10.0)]
    assert split_spans([(0.0, 10.0)], [(-1.0, 2.0)]) == [(1.0, 10.0)]  # covers the start
    assert split_spans([(0.0, 10.0)], [(9.0, 5.0)]) == [(0.0, 9.0)]  # covers the end
    assert split_spans([(0.0, 10.0)], [(-1.0, 20.0)]) == []  # covers it all
    assert split_spans([(0.0, 4.0), (6.0, 10.0)], [(3.0, 4.0)]) == [(0.0, 3.0), (7.0, 10.0)]


def test_setpoint_silences_are_where_the_last_sample_is_stale():
    def check(got, expected):
        np.testing.assert_allclose(np.array(got), np.array(expected))

    t = np.array([0.0, 0.1, 0.2, 5.0, 5.1])  # 10 Hz, silent from 0.2 to 5.0 s
    hold = 0.1 * STALE_PERIODS
    check(setpoint_silences(t, hold=True),
          [(-math.inf, 0.0), (0.2 + hold, 5.0), (5.1 + hold, math.inf)])
    # interpolated, the whole gap is unusable: from the sample before it
    check(setpoint_silences(t, hold=False), [(-math.inf, 0.0), (0.2, 5.0), (5.1, math.inf)])
    # a gap of a few periods (logging jitter) is not a silence
    check(setpoint_silences(np.array([0.0, 0.1, 0.4, 0.5]), hold=True),
          [(-math.inf, 0.0), (0.5 + hold, math.inf)])
    assert setpoint_silences(np.array([1.0]), hold=True) == []


def test_percent_reads_whole_percent_without_minus_zero():
    assert percent(0.4) == "40 %"
    assert percent(0.954) == "95 %"
    assert percent(-0.003) == "0 %"
    assert percent(-0.2) == "-20 %"


def test_uniform_pair_holds_the_setpoint():
    sp = Signal("sp", np.array([0.0, 0.1]), np.array([1.0, 2.0]), "rad/s")
    meas = Signal("m", np.array([0.0, 0.2]), np.array([0.0, 2.0]), "rad/s")
    grid, held, interp = uniform_pair(sp, meas, 0.0, 0.2, 100.0)
    assert np.allclose(held[grid < 0.0999], 1.0)
    assert np.allclose(held[grid >= 0.0999], 2.0)
    assert np.allclose(interp, grid * 10.0)


def test_uniform_pair_tolerates_repeated_timestamps():
    sp = Signal("sp", np.array([0.0, 0.1, 0.2]), np.array([1.0, 2.0, 3.0]), "rad/s")
    meas = Signal("m", np.array([0.0, 0.1, 0.1, 0.2]), np.array([0.0, 1.0, 1.5, 2.0]), "rad/s")
    grid, held, interp = uniform_pair(sp, meas, 0.0, 0.2, 100.0)
    assert np.isfinite(held).all() and np.isfinite(interp).all()
    assert len(grid) == len(held) == len(interp)


def test_median_rate_and_loop_table():
    assert abs(median_rate(np.arange(0, 1, 0.01)) - 100.0) < 1e-6
    rate = LOOPS["rate"]
    assert rate.axes == ("roll", "pitch", "yaw")
    assert rate.setpoint[0] == "rate.roll.setpoint" and rate.measured[2] == "rate.yaw.measured"
    assert (rate.unit, rate.window_s, rate.response_s, rate.min_input) == ("rad/s", 1.5, 0.5, 0.05)


def test_median_rate_without_two_distinct_times_is_nan():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert math.isnan(median_rate(np.array([1.0, 1.0])))
        assert math.isnan(median_rate(np.array([])))


@pytest.mark.reallog
def test_dense_dropouts_leave_only_short_spans(fifo_clean_path, fifo_octo_path):
    # The coax octo drops data about 800 times in 36 s in the air: no span between dropouts
    # reaches 0.2 s. The clean quad's 62 short dropouts leave spans of several seconds.
    longest = {}
    for name, path in (("clean", fifo_clean_path), ("octo", fifo_octo_path)):
        log = load_ulog(path, SEGMENT_TOPICS | VEHICLE_TOPICS)
        ctx = AnalysisContext(log, detect_vehicle(log), segment_flight(log))
        spans = split_spans(air(ctx), log.dropouts)
        longest[name] = max(t1 - t0 for t0, t1 in spans)
    assert longest["octo"] < 0.2
    assert longest["clean"] > 3.0


def _modes(*runs):
    return [Segment("mode", name, t0, t1) for name, t0, t1 in runs]


def test_mode_spans_split_the_air_time_by_class():
    modes = _modes(
        ("ALTCTL", 0, 10), ("POSCTL", 10, 20), ("ACRO", 20, 30), ("MANUAL", 30, 35),
        ("ALTCTL", 35, 40),
    )
    spans = [(2.0, 38.0)]
    assert mode_spans(spans, modes, STICK_MODES) == [(2.0, 10.0), (30.0, 38.0)]
    assert mode_spans(spans, modes, OPEN_LOOP_MODES) == [(20.0, 30.0)]
    assert mode_spans(spans, modes, None) == [(10.0, 20.0)]


def test_mode_spans_without_segments_are_all_other():
    assert mode_spans([(1.0, 5.0)], [], None) == [(1.0, 5.0)]
    assert mode_spans([(1.0, 5.0)], [], STICK_MODES) == []


def test_a_held_stick_is_not_a_gap():
    spans = [(0.0, 10.0)]
    t = np.arange(1.0, 9.0, 0.2)
    t_step = np.concatenate([t[:20], t[20:] + 0.24])  # one 0.44 s step
    got = stick_gaps(t_step, spans)
    assert len(got) == 2
    assert got[0] == pytest.approx((-1.0, t_step[0] + 1.0))
    assert got[1][0] == pytest.approx(t_step[-1] + 0.5)
    t_long = np.concatenate([t[:20], t[20:] + 0.8])  # one 1.0 s step
    got = stick_gaps(t_long, spans)
    assert len(got) == 3
    assert got[1] == pytest.approx((t_long[19] + 0.5, t_long[20] - t_long[19] - 0.5))


def test_the_rate_loop_reads_the_stick():
    def ctx_of(log):
        return AnalysisContext(log, detect_vehicle(log), segment_flight(log))

    got = loop_instrument(ctx_of(quad_hover_log(closed_loop=True)), LOOPS["rate"], "roll")
    assert got is not None and got.name == "manual_control_setpoint.roll"
    assert loop_instrument(ctx_of(quad_hover_log()), LOOPS["rate"], "roll") is None
    assert loop_instrument(ctx_of(quad_hover_log()), LOOPS["attitude"], "roll") is None
