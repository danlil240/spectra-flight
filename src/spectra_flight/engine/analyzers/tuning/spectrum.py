"""Power spectra of in-air signals, their peaks, and the window where a peak is strongest.

Every spectrum is computed per in-air span on a uniform grid at the signal's median sample rate
(logged signals jitter), so no Welch segment spans a dropout or the gap between two spans.
"""

from __future__ import annotations

import math

import numpy as np
from scipy.ndimage import median_filter
from scipy.signal import butter, sosfiltfilt, welch

from ...signals import Signal
from .._common import Span
from .loops import clean, evidence_spans, median_rate

# Peak detector starting points (Task 12 tunes them on the public logs).
PEAK_PROMINENCE_DB = 10.0  # a peak stands at least this far above the local floor
FLOOR_BINS = 15  # the local floor is the median over this many bins
MIN_PEAK_HZ = 2.0  # below this, stick input and manoeuvres dominate
MAX_PEAK_FRACTION = 0.8  # peaks up to this fraction of f_max (anti-alias roll-off above)
MAX_PEAKS = 3
PEAK_HALF_BINS = 2  # a peak's band is its bin ±2 bins
SEGMENT_S = 1.0  # Welch segment length: about 1 Hz resolution
DB_FLOOR = 1e-12  # PSD floor relative to the largest bin, so the dB values stay finite


def to_db(psd: np.ndarray) -> np.ndarray:
    """10·log10 of the PSD, floored at DB_FLOOR times its largest value (never log of 0)."""
    psd = np.asarray(psd, dtype=np.float64)
    top = float(np.max(psd)) if len(psd) else 0.0
    floor = top * DB_FLOOR if top > 0 else 1e-30
    return 10.0 * np.log10(np.maximum(psd, floor))


def _finite(sig: Signal) -> tuple[np.ndarray, np.ndarray]:
    t, y = clean(sig)
    keep = np.isfinite(y)
    return t[keep], y[keep]


def _on_grid(
    t: np.ndarray, y: np.ndarray, t0: float, t1: float, fs: float
) -> tuple[float, np.ndarray]:
    """The samples inside [t0, t1] linearly interpolated onto start + k/fs, start being the
    first of them, and that start; empty when the span holds fewer than two samples."""
    i0 = int(np.searchsorted(t, t0, side="left"))
    i1 = int(np.searchsorted(t, t1, side="right"))
    if i1 - i0 < 2:
        return t0, np.empty(0)
    ts, ys = t[i0:i1], y[i0:i1]
    n = int(np.floor((ts[-1] - ts[0]) * fs + 1e-9)) + 1
    return float(ts[0]), np.interp(ts[0] + np.arange(n) / fs, ts, ys)


MAX_STEP_PERIODS = 1.5  # a step longer than this many median sample periods is a hole


def unbroken_runs(sig: Signal, spans: list[Span]) -> tuple[list[Span], float]:
    """The spans cut wherever the signal steps more than MAX_STEP_PERIODS of its median sample
    period, as (first, last) sample time of each unbroken run, and the share of the samples
    expected in the spans at the median rate that are missing (0 when none is).

    For a signal with holes that are not in log.dropouts, such as a gyro FIFO whose logger
    skipped messages: spectra on the runs never interpolate across a hole."""
    t, _ = _finite(sig)
    fs = median_rate(t)
    if not math.isfinite(fs):
        return [], 1.0
    limit = MAX_STEP_PERIODS / fs
    runs: list[Span] = []
    have = 0
    expected = 0.0
    for t0, t1 in spans:
        i0 = int(np.searchsorted(t, t0, side="left"))
        i1 = int(np.searchsorted(t, t1, side="right"))
        ts = t[i0:i1]
        have += len(ts)
        expected += (t1 - t0) * fs
        if len(ts) < 2:
            continue
        breaks = np.nonzero(np.diff(ts) > limit)[0]
        starts = np.concatenate([[0], breaks + 1])
        ends = np.concatenate([breaks, [len(ts) - 1]])
        runs.extend((float(ts[a]), float(ts[b])) for a, b in zip(starts, ends, strict=True)
                    if b > a)
    missing = max(0.0, 1.0 - have / expected) if expected > 0 else 0.0
    return runs, missing


def welch_in_air(sig: Signal, spans: list[Span]) -> tuple[np.ndarray, np.ndarray] | None:
    """Frequency (Hz) and one-sided PSD (unit²/Hz), Welch with Hann segments of about
    SEGMENT_S, averaged over the spans weighted by their length. None when no span holds
    one segment."""
    t, y = _finite(sig)
    fs = median_rate(t)
    if not math.isfinite(fs):
        return None
    nperseg = max(int(round(fs * SEGMENT_S)), 4)
    total: np.ndarray | None = None
    f: np.ndarray | None = None
    weight = 0
    for t0, t1 in spans:
        _, grid_y = _on_grid(t, y, t0, t1, fs)
        if len(grid_y) < nperseg:
            continue
        f, psd = welch(grid_y, fs=fs, window="hann", nperseg=nperseg, detrend="constant")
        total = psd * len(grid_y) if total is None else total + psd * len(grid_y)
        weight += len(grid_y)
    if total is None or f is None:
        return None
    return f, total / weight


def find_peaks_db(f: np.ndarray, psd: np.ndarray, f_max: float) -> list[tuple[float, float]]:
    """Up to MAX_PEAKS local maxima standing PEAK_PROMINENCE_DB above the FLOOR_BINS-bin median
    floor, between MIN_PEAK_HZ and MAX_PEAK_FRACTION · f_max, strongest first. Each is
    (frequency Hz, RMS amplitude in the band of ±PEAK_HALF_BINS bins, in the signal's unit)."""
    if len(f) < 3:
        return []
    db = to_db(psd)
    floor = median_filter(db, size=FLOOR_BINS, mode="nearest")
    df = float(f[1] - f[0])
    k = np.arange(1, len(f) - 1)
    is_max = (db[k] > db[k - 1]) & (db[k] >= db[k + 1])
    keep = (
        is_max
        & (db[k] - floor[k] >= PEAK_PROMINENCE_DB)
        & (f[k] >= MIN_PEAK_HZ)
        & (f[k] <= MAX_PEAK_FRACTION * f_max)
    )
    candidates = []
    for i in k[keep]:
        lo, hi = max(i - PEAK_HALF_BINS, 0), min(i + PEAK_HALF_BINS + 1, len(f))
        candidates.append((int(i), math.sqrt(float(np.sum(psd[lo:hi])) * df)))
    candidates.sort(key=lambda c: c[1], reverse=True)
    peaks: list[tuple[int, float]] = []
    for i, rms in candidates:
        if all(abs(i - j) > PEAK_HALF_BINS for j, _ in peaks):  # one lobe, one peak
            peaks.append((i, rms))
        if len(peaks) == MAX_PEAKS:
            break
    return [(float(f[i]), rms) for i, rms in peaks]


def band_rms(
    f: np.ndarray, psd: np.ndarray, lo: float, hi: float, lo_tol: float = 1e-9
) -> float:
    """RMS amplitude (the signal's unit) of a one-sided PSD over the bins from lo to hi Hz,
    both ends included to within float rounding (1e-9 Hz). The noise analyzer passes lo_tol 0,
    as it always has: a bin a rounding error under its 20 Hz edge stays out (see Deferred)."""
    inside = (f >= lo - lo_tol) & (f <= hi + 1e-9)
    return math.sqrt(float(np.sum(psd[inside])) * float(f[1] - f[0]))


def peak_band(f: np.ndarray, hz: float) -> tuple[float, float]:
    """The band a peak's amplitude is measured over: ±PEAK_HALF_BINS bins around it."""
    df = float(f[1] - f[0])
    return hz - PEAK_HALF_BINS * df, hz + PEAK_HALF_BINS * df


def _band_sos(band: tuple[float, float], fs: float) -> np.ndarray:
    nyq = fs / 2.0
    lo, hi = band[0], min(band[1], 0.99 * nyq)
    if lo <= 0.0:
        return butter(2, hi, btype="lowpass", fs=fs, output="sos")
    return butter(2, [lo, hi], btype="bandpass", fs=fs, output="sos")


def strongest_window(
    sig: Signal, spans: list[Span], band: tuple[float, float], length_s: float = 5.0
) -> Span:
    """The length_s window, inside one span, where the signal's power in `band` (Hz) is
    largest. Only spans of at least min(length_s, the longest span) are candidates
    (loops.evidence_spans), and one shorter than the window is a candidate whole. Falls back
    to the hull of the spans when no candidate has enough samples to filter."""
    t, y = _finite(sig)
    fs = median_rate(t)
    best: tuple[Span, float] | None = None
    if math.isfinite(fs) and band[0] < 0.99 * fs / 2.0:
        sos = _band_sos(band, fs)
        min_len = 3 * (2 * len(sos) + 1) + 1  # sosfiltfilt's padding
        n_win = max(int(round(length_s * fs)), 1)
        for t0, t1 in evidence_spans(spans, length_s):
            start, grid_y = _on_grid(t, y, t0, t1, fs)
            if len(grid_y) < min_len:
                continue
            power = sosfiltfilt(sos, grid_y - np.mean(grid_y)) ** 2
            if t1 - t0 <= length_s or len(power) <= n_win:
                candidate = ((float(t0), float(t1)), float(np.mean(power)))
            else:
                csum = np.concatenate([[0.0], np.cumsum(power)])
                means = (csum[n_win:] - csum[:-n_win]) / n_win
                i = int(np.argmax(means))
                w0 = min(max(start + i / fs, t0), t1 - length_s)
                candidate = ((float(w0), float(w0 + length_s)), float(means[i]))
            if best is None or candidate[1] > best[1]:
                best = candidate
    if best is None:
        return float(min(s[0] for s in spans)), float(max(s[1] for s in spans))
    return best[0]
