"""Helpers shared by the commands analyzers: mode classes and step-hold lookups."""

from __future__ import annotations

import numpy as np

from ...signals import Signal
from .._common import Span, labels

# Modes in which the position controller runs, so PX4's MPC_* limits and a position or velocity
# setpoint apply. OFFBOARD is left out: an offboard computer may command attitude or rates
# directly, which those limits do not bound, and the log does not always say which it did.
POSITION_MODES = frozenset({
    "POSCTL", "POSITION_SLOW", "AUTO_MISSION", "AUTO_LOITER", "AUTO_RTL", "AUTO_TAKEOFF",
    "AUTO_VTOL_TAKEOFF", "AUTO_LAND", "AUTO_FOLLOW_TARGET", "AUTO_PRECLAND", "ORBIT",
})
# Modes that hold or command altitude: the vertical speed limits apply.
ALTITUDE_MODES = POSITION_MODES | {"ALTCTL"}
# Modes flown on the sticks' tilt command, limited by MPC_MAN_TILT_MAX.
STICK_TILT_MODES = frozenset({"MANUAL", "STAB", "ALTCTL"})

WINDOW_HALF_S = 5.0  # evidence window: this far either side of the moment a finding is about


def inside(t: np.ndarray, spans: list[Span]) -> np.ndarray:
    """True for the times that lie in one of the spans."""
    return labels(t, spans) >= 0


def around(t: float, duration_s: float) -> Span:
    return (max(0.0, t - WINDOW_HALF_S), min(float(duration_s), t + WINDOW_HALF_S))


def hull(spans: list[Span]) -> Span:
    return (min(t0 for t0, _ in spans), max(t1 for _, t1 in spans))


def held(source: Signal, t: np.ndarray, max_age_s: float) -> np.ndarray:
    """The latest sample of `source` at or before each time in `t` (a setpoint holds until the
    next one); NaN before the first sample and where the latest one is older than `max_age_s`."""
    ts = np.asarray(source.t, dtype=np.float64)
    ys = np.asarray(source.y, dtype=np.float64)
    out = np.full(len(t), np.nan)
    if len(ts) == 0:
        return out
    i = np.searchsorted(ts, t, side="right") - 1
    ok = i >= 0
    idx = np.clip(i, 0, len(ts) - 1)
    ok &= (t - ts[idx]) <= max_age_s
    out[ok] = ys[idx[ok]]
    return out


def seconds(t: np.ndarray, flag: np.ndarray, end: float) -> float:
    """Time for which a step-hold flag sampled at `t` is set; the last sample holds to `end`."""
    if len(t) == 0:
        return 0.0
    dt = np.diff(np.append(t, max(end, float(t[-1]))))
    return float(dt[flag].sum())
