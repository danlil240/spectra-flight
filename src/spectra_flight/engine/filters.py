"""Zero-phase and causal filter helpers shared by the model fit and the comparison (rows are
signals, time along the last axis)."""

from __future__ import annotations

import numpy as np
from scipy.signal import butter, sosfiltfilt


def lowpass(cutoff_hz: float | None, fs: float) -> np.ndarray | None:
    """A 2nd-order Butterworth low-pass as second-order sections, or None when it does not
    apply (no cutoff, or one at or above the Nyquist frequency, where PX4 leaves it off)."""
    if cutoff_hz is None or not fs > 0.0 or cutoff_hz >= 0.5 * fs:
        return None
    return butter(2, cutoff_hz, fs=fs, output="sos")


def zero_phase(sos: np.ndarray | None, x: np.ndarray, pieces: list[tuple[int, int]]
               ) -> np.ndarray:
    if sos is None:
        return x
    out = np.empty_like(x)
    for i0, i1 in pieces:
        out[:, i0:i1] = sosfiltfilt(sos, x[:, i0:i1], axis=-1)
    return out
