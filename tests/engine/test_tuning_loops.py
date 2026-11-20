import math
import warnings

import numpy as np

from spectra_flight.engine.analyzers.tuning.loops import (
    LOOPS,
    median_rate,
    split_spans,
    uniform_pair,
)
from spectra_flight.engine.signals import Signal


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
