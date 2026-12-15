"""Zero-phase and causal filter helpers shared by the model fit and the comparison (rows are
signals, time along the last axis)."""

from __future__ import annotations

import numpy as np
from scipy.signal import butter, sosfilt, sosfilt_zi, sosfiltfilt


def lowpass(cutoff_hz: float | None, fs: float) -> np.ndarray | None:
    """A 2nd-order Butterworth low-pass as second-order sections, or None when it does not
    apply (no cutoff, or one at or above the Nyquist frequency, where PX4 leaves it off)."""
    if cutoff_hz is None or not fs > 0.0 or cutoff_hz >= 0.5 * fs:
        return None
    return butter(2, cutoff_hz, fs=fs, output="sos")


def prepare_zero_phase(sos: np.ndarray | None) -> tuple[np.ndarray, int] | None:
    """Precompute ``(sosfilt_zi(sos), padlen)`` once per filter for repeated zero-phase passes."""
    if sos is None:
        return None
    n_sec = int(sos.shape[0])
    z_zeros = int(np.sum(sos[:, 2] == 0.0))
    p_zeros = int(np.sum(sos[:, 5] == 0.0))
    ntaps = 2 * n_sec + 1 - min(z_zeros, p_zeros)
    return sosfilt_zi(sos), 3 * ntaps


def zero_phase_prepared(
    sos: np.ndarray | None,
    prep: tuple[np.ndarray, int] | None,
    x: np.ndarray,
    pieces: list[tuple[int, int]],
    out: np.ndarray | None = None,
    work: np.ndarray | None = None,
) -> np.ndarray:
    """Zero-phase SOS filter equivalent to per-piece ``sosfiltfilt`` without per-call setup."""
    if sos is None or prep is None:
        return x
    zi0, edge = prep
    out_arr = np.empty_like(x) if out is None else out
    rows = int(x.shape[0])
    for i0, i1 in pieces:
        seg = x[:, i0:i1]
        m = i1 - i0
        if m <= edge or edge <= 0:
            out_arr[:, i0:i1] = sosfiltfilt(sos, seg, axis=-1)
            continue
        ext_len = m + 2 * edge
        if work is not None and work.shape[0] >= rows and work.shape[1] >= ext_len:
            ext = work[:rows, :ext_len]
        else:
            ext = np.empty((rows, ext_len), dtype=x.dtype)
        # Odd reflection matching scipy.signal._arraytools.odd_ext bit-for-bit
        ext[:, :edge] = 2.0 * seg[:, :1] - seg[:, edge:0:-1]
        ext[:, edge : edge + m] = seg
        ext[:, edge + m :] = 2.0 * seg[:, -1:] - seg[:, -2 : -edge - 2 : -1]
        zi_f = zi0[:, None, :] * ext[:, 0][None, :, None]
        y1, _ = sosfilt(sos, ext, axis=-1, zi=zi_f)
        rev = y1[:, ::-1]
        zi_b = zi0[:, None, :] * rev[:, 0][None, :, None]
        y2, _ = sosfilt(sos, rev, axis=-1, zi=zi_b)
        out_arr[:, i0:i1] = y2[:, edge : edge + m][:, ::-1]
    return out_arr


def zero_phase(
    sos: np.ndarray | None, x: np.ndarray, pieces: list[tuple[int, int]]
) -> np.ndarray:
    if sos is None:
        return x
    return zero_phase_prepared(sos, prepare_zero_phase(sos), x, pieces)
