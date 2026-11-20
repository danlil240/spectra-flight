"""The attitude loop's signals from quaternions: angles to compare and the error between them.

PX4 quaternions are [w, x, y, z] (Hamilton), rotating body FRD into NED. Angles are the
3-2-1 (yaw, pitch, roll) Euler angles. The tracking error is the rotation from the measured to
the setpoint attitude as a rotation vector in body axes, so it never wraps at plus or minus
180 degrees; the step response compares angles, with the setpoint yaw put on the measured
yaw's branch so the two are never 2 pi apart.
"""

from __future__ import annotations

import numpy as np

from ... import topic_map
from ...signals import FlightLog, Signal

AXES = ("roll", "pitch", "yaw")
# A setpoint older than this is not held: PX4 publishes the attitude setpoint at tens of Hz in
# every mode that controls attitude, so a longer gap means it was not controlled (Acro, say).
HOLD_MAX_S = 0.5
_EPS = 1e-12


def _unwrap_finite(a: np.ndarray) -> np.ndarray:
    """np.unwrap over the finite samples only, so a NaN does not poison what follows."""
    out = a.copy()
    ok = np.isfinite(out)
    out[ok] = np.unwrap(out[ok])
    return out


def _wrap(a: np.ndarray) -> np.ndarray:
    """Angles into [-pi, pi)."""
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def quat_to_euler(q: np.ndarray) -> np.ndarray:
    """Roll, pitch and yaw (rad), shape (3, n), from quaternions [w, x, y, z], shape (4, n);
    yaw unwrapped."""
    w, x, y, z = np.asarray(q, dtype=np.float64)
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2.0 * (w * y - x * z), -1.0, 1.0))
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.stack([roll, pitch, _unwrap_finite(yaw)])


def attitude_error(q_sp: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Roll, pitch and yaw error (rad), shape (3, n): the rotation q^-1 (x) q_sp from the
    measured to the setpoint attitude as a rotation vector in body axes, the shorter way
    round. For small errors it is the setpoint minus the measured angle on each axis."""
    sw, sx, sy, sz = np.asarray(q_sp, dtype=np.float64)
    w, x, y, z = np.asarray(q, dtype=np.float64)
    x, y, z = -x, -y, -z  # the conjugate, which is the inverse of a unit quaternion
    ew = w * sw - x * sx - y * sy - z * sz
    ev = np.stack([
        w * sx + x * sw + y * sz - z * sy,
        w * sy - x * sz + y * sw + z * sx,
        w * sz + x * sy - y * sx + z * sw,
    ])
    flip = np.where(ew < 0.0, -1.0, 1.0)  # q and -q are one rotation: take the shorter
    ew, ev = ew * flip, ev * flip
    norm = np.sqrt((ev * ev).sum(axis=0))
    with np.errstate(invalid="ignore", divide="ignore"):
        scale = np.where(norm > _EPS, 2.0 * np.arctan2(norm, ew) / norm, 2.0 / ew)
    return ev * scale


def _quaternions(log: FlightLog, prefix: str) -> tuple[np.ndarray, np.ndarray] | str:
    """Time-sorted unique times and the (4, n) quaternion of attitude or attitude_setpoint."""
    names = [f"{prefix}.q{i}" for i in range(4)]
    refs = [topic_map.resolve(log, name) for name in names]
    missing = [n for n, r in zip(names, refs, strict=True) if r is None]
    if missing:
        return f"the log has no {', '.join(missing)}"
    signals = [log.signal(r) for r in refs]
    t = np.asarray(signals[0].t, dtype=np.float64)
    q = np.stack([np.asarray(s.y, dtype=np.float64) for s in signals])
    order = np.argsort(t, kind="stable")
    t, q = t[order], q[:, order]
    keep = np.append(t[1:] != t[:-1], True)  # the last of a repeated time wins
    t, q = t[keep], q[:, keep]
    if len(t) == 0:
        return f"the log has no {prefix} samples"
    return t, q


def _normalised(q: np.ndarray) -> np.ndarray:
    norm = np.sqrt((q * q).sum(axis=0))
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(norm > _EPS, q / norm, np.nan)


def _measured_at(t: np.ndarray, q: np.ndarray, t_ref: np.ndarray) -> np.ndarray:
    """The measured quaternion at t_ref: componentwise linear interpolation after making
    neighbours share a hemisphere, normalised; exact at the sample times, NaN outside them."""
    dots = (q[:, 1:] * q[:, :-1]).sum(axis=0)
    sign = np.concatenate([[1.0], np.cumprod(np.where(dots < 0.0, -1.0, 1.0))])
    q = q * sign
    out = np.stack([np.interp(t_ref, t, c) for c in q])
    out[:, (t_ref < t[0]) | (t_ref > t[-1])] = np.nan
    return _normalised(out)


def _setpoint_at(t: np.ndarray, q: np.ndarray, t_ref: np.ndarray) -> np.ndarray:
    """The setpoint quaternion held (previous sample) at t_ref and normalised; NaN before its
    first sample and where the last one is older than HOLD_MAX_S."""
    idx = np.searchsorted(t, t_ref, side="right") - 1
    held = q[:, np.clip(idx, 0, len(t) - 1)]
    stale = (idx < 0) | (t_ref - t[np.clip(idx, 0, len(t) - 1)] > HOLD_MAX_S)
    held = held.copy()
    held[:, stale] = np.nan
    return _normalised(held)


def attitude_signals(
    log: FlightLog, t_ref: np.ndarray
) -> tuple[list[Signal], list[Signal], list[Signal]] | str:
    """Setpoint angles, measured angles and errors (rad), one Signal per axis each, at t_ref
    (the measured attitude's sample times); a str says what the log lacks.

    The setpoint quaternion is held (previous sample) and normalised. The setpoint yaw sits on
    the measured yaw's branch (unwrapped measured yaw plus the wrapped difference).
    """
    meas = _quaternions(log, "attitude")
    if isinstance(meas, str):
        return meas
    sp = _quaternions(log, "attitude_setpoint")
    if isinstance(sp, str):
        return sp
    t_ref = np.asarray(t_ref, dtype=np.float64)
    q = _measured_at(*meas, t_ref)
    q_sp = _setpoint_at(*sp, t_ref)
    measured = quat_to_euler(q)
    setpoint = quat_to_euler(q_sp)
    setpoint[2] = measured[2] + _wrap(setpoint[2] - measured[2])
    error = attitude_error(q_sp, q)

    def signals(kind: str, rows: np.ndarray) -> list[Signal]:
        return [
            Signal(f"derived:attitude.{axis}.{kind}", t_ref, rows[i], "rad")
            for i, axis in enumerate(AXES)
        ]

    return signals("setpoint", setpoint), signals("measured", measured), signals("error", error)
