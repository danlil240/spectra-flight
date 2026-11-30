"""VTOL coordinate-frame and actuator adapters for hover and cruise passes.

Tailsitter kinematics (PX4 v1.14–v1.16):
PX4 logs tailsitter attitude, attitude setpoint, angular rates, rate setpoints, specific force,
and unallocated torque in the hover (MC) body FRD frame (+x belly/hover-forward, +y right wing,
+z toward tail; thrust along -z). In fixed-wing cruise the wing body FRD frame is rotated by
R_{B_mc, B_fw} = R_y(+pi/2), so:
  - q_fw = q_mc (x) q_y(+pi/2),  q_y(+pi/2) = [sqrt(2)/2, 0, sqrt(2)/2, 0]
  - v_fw = R_y(-pi/2) v_mc = (-v_z, v_y, v_x)

Standard VTOL (quadplane) hover actuators:
Lift motors point vertically (CA_ROTORi_AZ ~ -1) while forward pusher motor(s) point horizontally
(CA_ROTORi_AX ~ +1, AZ ~ 0) and sit at 0.0 during hover. Masking only known forward pushers in
the hover pass prevents false motor-saturation findings without hiding a failed lift motor.
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from ... import topic_map
from ...signals import FlightLog, Signal
from .._common import Span, labels

_INV_SQRT2 = math.sqrt(0.5)
_PUSHER_HOVER_MAX = 0.01
_PUSHER_CRUISE_MIN = 0.10
_N_MOTORS = 12


def quat_mc_to_fw(q: np.ndarray) -> np.ndarray:
    """Rotate Hamilton quaternions [w, x, y, z] (shape (4, n)) from tailsitter MC frame to FW
    wing frame: q_fw = q_mc (x) q_y(+pi/2)."""
    w, x, y, z = np.asarray(q, dtype=np.float64)
    return np.stack([
        _INV_SQRT2 * (w - y),
        _INV_SQRT2 * (x - z),
        _INV_SQRT2 * (y + w),
        _INV_SQRT2 * (z + x),
    ], axis=0)


def vec_mc_to_fw(
    vx: np.ndarray, vy: np.ndarray, vz: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Rotate body-frame 3-vectors from tailsitter MC frame to FW wing frame:
    v_fw = R_y(-pi/2) v_mc = (-v_z, v_y, v_x)."""
    vx_f = np.asarray(vx, dtype=np.float64)
    vy_f = np.asarray(vy, dtype=np.float64)
    vz_f = np.asarray(vz, dtype=np.float64)
    return -vz_f, vy_f, vx_f


def _rotate_quat_topic(
    topics: dict[tuple[str, int], dict[str, np.ndarray]], topic: str, prefix: str
) -> None:
    key = (topic, 0)
    data = topics.get(key)
    if data is None:
        return
    names = [f"{prefix}[{i}]" for i in range(4)]
    if not all(n in data for n in names):
        return
    q = np.stack([np.asarray(data[n], dtype=np.float64) for n in names], axis=0)
    q_fw = quat_mc_to_fw(q)
    updated = dict(data)
    for i, n in enumerate(names):
        updated[n] = q_fw[i]
    topics[key] = updated


def _rotate_vec_topic(
    topics: dict[tuple[str, int], dict[str, np.ndarray]],
    topic: str,
    fields: tuple[str, str, str],
    derived_prefix: str | None = None,
    unit: str = "",
) -> dict[str, tuple[str, Signal]]:
    """Rotate a 3-field body topic in `topics` and optionally return a map from raw ref
    ('<topic>.<field>') to (derived_key, Signal) so cruise plots show the rotated FW series."""
    replacements: dict[str, tuple[str, Signal]] = {}
    key = (topic, 0)
    data = topics.get(key)
    if data is None or "timestamp" not in data or not all(f in data for f in fields):
        return replacements
    t = np.asarray(data["timestamp"], dtype=np.float64)
    fx, fy, fz = vec_mc_to_fw(data[fields[0]], data[fields[1]], data[fields[2]])
    updated = dict(data)
    for f, arr in zip(fields, (fx, fy, fz), strict=True):
        updated[f] = arr
    topics[key] = updated
    if derived_prefix is not None:
        for axis, f, arr in zip(("roll", "pitch", "yaw"), fields, (fx, fy, fz), strict=True):
            raw_ref = f"{topic}.{f}"
            dkey = f"{derived_prefix}.{axis}"
            replacements[raw_ref] = (dkey, Signal(f"derived:{dkey}", t, arr, unit))
    return replacements


def tailsitter_fw_log(log: FlightLog) -> tuple[FlightLog, dict[str, tuple[str, Signal]]]:
    """Return a shallowly cloned FlightLog rotated into the tailsitter fixed-wing frame, plus a
    mapping `raw_ref -> (derived_key, Signal)` for rotated topics referenced directly by plots."""
    topics = dict(log.topics)
    _rotate_quat_topic(topics, "vehicle_attitude", "q")
    _rotate_quat_topic(topics, "vehicle_attitude_setpoint", "q_d")

    replacements: dict[str, tuple[str, Signal]] = {}
    replacements.update(_rotate_vec_topic(
        topics, "vehicle_angular_velocity", ("xyz[0]", "xyz[1]", "xyz[2]"),
        derived_prefix="ts.rate_measured", unit="rad/s",
    ))
    _rotate_vec_topic(
        topics, "vehicle_angular_velocity",
        ("xyz_derivative[0]", "xyz_derivative[1]", "xyz_derivative[2]"),
    )
    replacements.update(_rotate_vec_topic(
        topics, "vehicle_rates_setpoint", ("roll", "pitch", "yaw"),
        derived_prefix="ts.rate_setpoint", unit="rad/s",
    ))
    _rotate_vec_topic(topics, "vehicle_acceleration", ("xyz[0]", "xyz[1]", "xyz[2]"))
    _rotate_vec_topic(
        topics, "sensor_combined",
        ("accelerometer_m_s2[0]", "accelerometer_m_s2[1]", "accelerometer_m_s2[2]"),
    )
    replacements.update(_rotate_vec_topic(
        topics, "control_allocator_status",
        ("unallocated_torque[0]", "unallocated_torque[1]", "unallocated_torque[2]"),
        derived_prefix="ts.unallocated_torque", unit="",
    ))
    return replace(log, topics=topics), replacements


def _pusher_motor_indices(
    log: FlightLog, hover_spans: list[Span], cruise_spans: list[Span]
) -> set[int]:
    """Motor indices belonging to forward-only pusher(s) on a standard VTOL (quadplane)."""
    pushers: set[int] = set()
    params = log.params
    has_geom = False
    for i in range(_N_MOTORS):
        ax = params.get(f"CA_ROTOR{i}_AX")
        az = params.get(f"CA_ROTOR{i}_AZ")
        if ax is not None or az is not None:
            has_geom = True
            ax_v = float(ax) if ax is not None else 0.0
            az_v = float(az) if az is not None else -1.0
            if abs(ax_v) > 0.5 and abs(az_v) < 0.5:
                pushers.add(i)
    if has_geom:
        return pushers

    # Fallback without CA_ROTOR*_AX/AZ: a motor idle (<= 0.01) across interior hover that turns
    # on (> 0.10) in cruise is a pusher, never a failed hover motor. Trim 0.5 s at span edges so
    # a boundary sample right at transition onset does not defeat detection.
    if not hover_spans or not cruise_spans:
        return pushers
    inner_hover = [(a + 0.5, b - 0.5) for a, b in hover_spans if b - a > 1.5] or hover_spans
    for i in range(_N_MOTORS):
        s = topic_map.get(log, f"motors.output{i}")
        if s is None or not s.name.startswith("actuator_motors."):
            continue
        t = np.asarray(s.t, dtype=np.float64)
        y = np.asarray(s.y, dtype=np.float64)
        in_h = (labels(t, inner_hover) >= 0) & np.isfinite(y)
        in_c = (labels(t, cruise_spans) >= 0) & np.isfinite(y)
        if in_h.any() and in_c.any():
            hover_max = float(np.max(y[in_h]))
            cruise_max = float(np.max(y[in_c]))
            if hover_max <= _PUSHER_HOVER_MAX and cruise_max > _PUSHER_CRUISE_MIN:
                pushers.add(i)
    return pushers


def standard_hover_log(
    log: FlightLog, hover_spans: list[Span], cruise_spans: list[Span]
) -> FlightLog:
    """Shallowly cloned FlightLog with forward-only pusher motors masked out for hover analysis."""
    pushers = _pusher_motor_indices(log, hover_spans, cruise_spans)
    if not pushers:
        return log
    topics = dict(log.topics)
    for topic, field_tpl in (
        ("actuator_motors", "control[{i}]"),
        ("actuator_outputs", "output[{i}]"),
    ):
        key = (topic, 0)
        data = topics.get(key)
        if data is None:
            continue
        updated = dict(data)
        changed = False
        for i in pushers:
            fname = field_tpl.format(i=i)
            if fname in updated:
                updated[fname] = np.full(len(updated[fname]), np.nan, dtype=np.float64)
                changed = True
        if changed:
            topics[key] = updated
    return replace(log, topics=topics)
