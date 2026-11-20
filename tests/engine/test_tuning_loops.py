import math
import warnings

import numpy as np
import pytest

from spectra_flight.engine.analyzers._common import air
from spectra_flight.engine.analyzers.base import AnalysisContext
from spectra_flight.engine.analyzers.tuning.loops import (
    LOOPS,
    median_rate,
    split_spans,
    uniform_pair,
)
from spectra_flight.engine.reader import load_ulog
from spectra_flight.engine.segments import REQUIRED_TOPICS as SEGMENT_TOPICS
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.signals import Signal
from spectra_flight.engine.vehicle import REQUIRED_TOPICS as VEHICLE_TOPICS
from spectra_flight.engine.vehicle import detect_vehicle


def test_split_spans_cuts_at_dropouts():
    assert split_spans([(0.0, 10.0)], [(4.0, 1.0)]) == [(0.0, 4.0), (5.0, 10.0)]
    assert split_spans([(0.0, 10.0)], [(20.0, 1.0)]) == [(0.0, 10.0)]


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
