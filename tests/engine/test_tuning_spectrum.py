import math

import numpy as np
import pytest

from spectra_flight.engine.analyzers.tuning import spectrum
from spectra_flight.engine.analyzers.tuning.spectrum import (
    find_peaks_db,
    strongest_window,
    welch_in_air,
)
from spectra_flight.engine.signals import Signal

FS = 250.0


def _signal(y, fs=FS, t=None):
    t = np.arange(len(y)) / fs if t is None else t
    return Signal("test.y", t, np.asarray(y, dtype=np.float64), "rad/s")


def _sine(hz, amp, seconds=60.0, noise=0.05, seed=0, fs=FS):
    rng = np.random.default_rng(seed)
    t = np.arange(int(seconds * fs)) / fs
    return t, amp * np.sin(2 * np.pi * hz * t) + rng.normal(0.0, noise, len(t))


def test_constants_are_the_starting_points():
    assert spectrum.PEAK_PROMINENCE_DB == 10.0
    assert spectrum.MIN_PEAK_HZ == 2.0
    assert spectrum.FLOOR_BINS == 15
    assert spectrum.MAX_PEAKS == 3


def test_a_14_hz_sine_gives_one_peak_with_its_rms_amplitude():
    t, y = _sine(14.0, 0.5)
    f, psd = welch_in_air(_signal(y), [(0.0, 60.0)])
    assert f[1] - f[0] == pytest.approx(1.0, rel=0.05)  # segments of about 1 s
    peaks = find_peaks_db(f, psd, FS / 2)
    assert len(peaks) == 1
    hz, rms = peaks[0]
    assert hz == pytest.approx(14.0, abs=1.0)
    assert rms == pytest.approx(0.5 / math.sqrt(2), rel=0.10)
    assert type(hz) is float and type(rms) is float


def test_white_noise_gives_no_peak():
    rng = np.random.default_rng(3)
    y = rng.normal(0.0, 0.1, int(120 * FS))
    f, psd = welch_in_air(_signal(y), [(0.0, 120.0)])
    assert find_peaks_db(f, psd, FS / 2) == []


def test_jittered_timestamps_are_resampled_onto_a_uniform_grid():
    rng = np.random.default_rng(1)
    n = int(60 * FS)
    t = np.sort(np.arange(n) / FS + rng.uniform(-0.3, 0.3, n) / FS)
    y = 0.5 * np.sin(2 * np.pi * 14.0 * t) + rng.normal(0.0, 0.05, n)
    f, psd = welch_in_air(_signal(y, t=t), [(0.0, 60.0)])
    peaks = find_peaks_db(f, psd, FS / 2)
    assert len(peaks) == 1
    assert peaks[0][0] == pytest.approx(14.0, abs=1.0)
    assert peaks[0][1] == pytest.approx(0.5 / math.sqrt(2), rel=0.10)


def test_at_most_three_peaks_strongest_first():
    t = np.arange(int(60 * FS)) / FS
    rng = np.random.default_rng(2)
    y = sum(a * np.sin(2 * np.pi * hz * t) for hz, a in ((10, 0.2), (25, 0.8), (40, 0.4),
                                                          (60, 0.1)))
    y = y + rng.normal(0.0, 0.02, len(t))
    f, psd = welch_in_air(_signal(y), [(0.0, 60.0)])
    peaks = find_peaks_db(f, psd, FS / 2)
    assert [round(hz) for hz, _ in peaks] == [25, 40, 10]


def test_peaks_outside_2_hz_to_80_percent_of_nyquist_are_ignored():
    t = np.arange(int(60 * FS)) / FS
    rng = np.random.default_rng(4)
    # 1 Hz is under MIN_PEAK_HZ; 110 Hz is above 0.8 * 125 Hz
    y = np.sin(2 * np.pi * 1.0 * t) + np.sin(2 * np.pi * 110.0 * t)
    y = y + rng.normal(0.0, 0.02, len(t))
    f, psd = welch_in_air(_signal(y), [(0.0, 60.0)])
    assert find_peaks_db(f, psd, FS / 2) == []


def test_no_span_long_enough_for_one_segment_gives_none():
    _, y = _sine(14.0, 0.5, seconds=10.0)
    assert welch_in_air(_signal(y), [(1.0, 1.5), (3.0, 3.8)]) is None
    assert welch_in_air(_signal(y), []) is None


def test_no_segment_spans_the_gap_between_spans():
    rng = np.random.default_rng(5)
    t = np.arange(int(30 * FS)) / FS
    y = 0.5 * np.sin(2 * np.pi * 14.0 * t) + rng.normal(0.0, 0.05, len(t))
    gap = (t > 10.0) & (t < 20.0)
    y[gap] = 50.0 * np.sin(2 * np.pi * 30.0 * t[gap])  # loud, and only between the spans
    f, psd = welch_in_air(_signal(y), [(0.0, 10.0), (20.0, 30.0)])
    peaks = find_peaks_db(f, psd, FS / 2)
    assert [round(hz) for hz, _ in peaks] == [14]


def test_spans_are_averaged_weighted_by_length():
    rng = np.random.default_rng(6)
    t = np.arange(int(40 * FS)) / FS
    y = rng.normal(0.0, 0.1, len(t))
    y[t >= 30.0] *= 3.0  # 9x the power over the last 10 s
    f, psd = welch_in_air(_signal(y), [(0.0, 30.0), (30.0, 40.0)])
    # variance 0.01 for 30 s and 0.09 for 10 s: weighted mean 0.03 over the 125 Hz band
    assert np.sum(psd) * (f[1] - f[0]) == pytest.approx(0.03, rel=0.1)


def test_strongest_window_finds_the_burst_inside_its_span():
    rng = np.random.default_rng(7)
    t = np.arange(int(100 * FS)) / FS
    y = rng.normal(0.0, 0.05, len(t))
    burst = (t >= 30.0) & (t < 40.0)
    y[burst] += np.sin(2 * np.pi * 14.0 * t[burst])
    w0, w1 = strongest_window(_signal(y), [(5.0, 95.0)], (12.0, 16.0))
    assert w1 - w0 == pytest.approx(5.0)
    assert 29.5 <= w0 and w1 <= 40.5
    assert type(w0) is float and type(w1) is float


def test_strongest_window_stays_inside_one_span():
    rng = np.random.default_rng(8)
    t = np.arange(int(60 * FS)) / FS
    y = rng.normal(0.0, 0.05, len(t))
    burst = (t >= 18.0) & (t < 22.0)  # straddles the gap at 20..21
    y[burst] += np.sin(2 * np.pi * 14.0 * t[burst])
    spans = [(5.0, 20.0), (21.0, 50.0)]
    w0, w1 = strongest_window(_signal(y), spans, (12.0, 16.0))
    assert any(s0 <= w0 and w1 <= s1 for s0, s1 in spans)


def test_a_span_shorter_than_the_window_is_taken_whole():
    _, y = _sine(14.0, 0.5, seconds=20.0)
    assert strongest_window(_signal(y), [(2.0, 5.0)], (12.0, 16.0)) == (2.0, 5.0)
