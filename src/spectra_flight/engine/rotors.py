"""Rotor geometry for the vehicle model: positions and spin directions of the rotors.

Read from PX4's control allocation parameters (CA_ROTOR_COUNT, CA_ROTORn_PX/PY/PZ/KM and the
thrust axis CA_ROTORn_AX/AY/AZ, body FRD). A vehicle file's rotor_positions_m replace the
positions; spin directions always come from the sign of KM.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .vehicle_file import VehicleData

TILTED_ROTOR_DEG = 5.0  # rotors tilted further from body z are out of scope


class GeometryError(ValueError):
    """The rotors cannot be described for the model; the message says why."""


@dataclass(frozen=True, eq=False)
class RotorGeometry:
    x: np.ndarray  # (N,) m, forward
    y: np.ndarray  # (N,) m, right
    spin: np.ndarray  # (N,) +1 / -1, the sign of KM
    source: str  # "log_parameters" | "vehicle_file"

    @property
    def count(self) -> int:
        return len(self.x)


def _tilt_deg(params: dict[str, float], i: int) -> float:
    axis = np.array([
        params.get(f"CA_ROTOR{i}_AX", 0.0),
        params.get(f"CA_ROTOR{i}_AY", 0.0),
        params.get(f"CA_ROTOR{i}_AZ", -1.0),
    ], dtype=np.float64)
    if not np.isfinite(axis).all() or np.linalg.norm(axis) == 0.0:
        raise GeometryError(f"CA_ROTOR{i}_AX/AY/AZ is not a direction")
    cos = float(np.clip(-axis[2] / np.linalg.norm(axis), -1.0, 1.0))
    return math.degrees(math.acos(cos))


def rotor_geometry(params: dict[str, float], data: VehicleData | None) -> RotorGeometry:
    """The rotor positions and spins from the log's parameters and the vehicle file."""
    raw = params.get("CA_ROTOR_COUNT")
    if raw is None or not math.isfinite(raw) or raw < 1 or raw != int(raw):
        raise GeometryError("the log has no usable CA_ROTOR_COUNT (the rotor count)")
    count = int(raw)
    positions = data.rotor_positions_m if data is not None else ()
    if positions and len(positions) != count:
        raise GeometryError(
            f"the vehicle file's rotor_positions_m has {len(positions)} rotors, "
            f"the log's CA_ROTOR_COUNT is {count}"
        )
    for i in range(count):
        tilt = _tilt_deg(params, i)
        if tilt > TILTED_ROTOR_DEG:
            raise GeometryError(
                f"rotor {i} is tilted {tilt:.0f} degrees from body z (CA_ROTOR{i}_AX/AY/AZ); "
                f"the model handles at most {TILTED_ROTOR_DEG:g}"
            )
    spin = np.empty(count)
    for i in range(count):
        km = params.get(f"CA_ROTOR{i}_KM")
        if km is None or not math.isfinite(km) or km == 0.0:
            raise GeometryError(f"CA_ROTOR{i}_KM is missing or 0: the spin direction is unknown")
        spin[i] = math.copysign(1.0, km)
    if positions:
        x = np.array([p[0] for p in positions], dtype=np.float64)
        y = np.array([p[1] for p in positions], dtype=np.float64)
        return RotorGeometry(x, y, spin, "vehicle_file")
    try:
        x = np.array([params[f"CA_ROTOR{i}_PX"] for i in range(count)], dtype=np.float64)
        y = np.array([params[f"CA_ROTOR{i}_PY"] for i in range(count)], dtype=np.float64)
    except KeyError as missing:
        raise GeometryError(f"the log has no {missing.args[0]}") from None
    return RotorGeometry(x, y, spin, "log_parameters")


def _is_horizontal_pusher(params: dict[str, float], i: int) -> bool:
    """True when CA_ROTORi points predominantly forward/backward (|ax| > 0.5, |az| < 0.5)."""
    ax = params.get(f"CA_ROTOR{i}_AX")
    az = params.get(f"CA_ROTOR{i}_AZ")
    if ax is None and az is None:
        return False
    ax_v = float(ax) if ax is not None else 0.0
    az_v = float(az) if az is not None else -1.0
    return math.isfinite(ax_v) and math.isfinite(az_v) and abs(ax_v) > 0.5 and abs(az_v) < 0.5


def hover_rotor_geometry(
    params: dict[str, float], data: VehicleData | None
) -> tuple[RotorGeometry, tuple[int, ...], tuple[int, ...]]:
    """VTOL hover lift-rotor geometry: separates vertical lift rotors from forward pusher(s).

    Returns `(geometry, lift_indices, pusher_indices)` where `lift_indices` are the `CA_ROTORn` /
    `actuator_motors` channel indices matching `geometry` and `pusher_indices` are horizontal
    forward-flight thrusters (empty for tiltrotor and tailsitter VTOLs).
    """
    raw = params.get("CA_ROTOR_COUNT")
    if raw is None or not math.isfinite(raw) or raw < 1 or raw != int(raw):
        raise GeometryError("the log has no usable CA_ROTOR_COUNT (the rotor count)")
    count = int(raw)

    lift_indices: list[int] = []
    pusher_indices: list[int] = []
    for i in range(count):
        if _is_horizontal_pusher(params, i):
            pusher_indices.append(i)
            continue
        tilt = _tilt_deg(params, i)
        if tilt > TILTED_ROTOR_DEG:
            raise GeometryError(
                f"rotor {i} is tilted {tilt:.0f} degrees from body z (CA_ROTOR{i}_AX/AY/AZ); "
                f"the hover model handles at most {TILTED_ROTOR_DEG:g}"
            )
        lift_indices.append(i)

    if not lift_indices:
        raise GeometryError("no vertical lift rotors found in CA_ROTOR* parameters")

    positions = data.rotor_positions_m if data is not None else ()
    if positions and len(positions) != len(lift_indices):
        raise GeometryError(
            f"the vehicle file's rotor_positions_m has {len(positions)} rotors, "
            f"the log has {len(lift_indices)} vertical lift rotors"
        )

    spin = np.empty(len(lift_indices))
    for k, i in enumerate(lift_indices):
        km = params.get(f"CA_ROTOR{i}_KM")
        if km is None or not math.isfinite(km) or km == 0.0:
            raise GeometryError(f"CA_ROTOR{i}_KM is missing or 0: the spin direction is unknown")
        spin[k] = math.copysign(1.0, km)

    if positions:
        x = np.array([p[0] for p in positions], dtype=np.float64)
        y = np.array([p[1] for p in positions], dtype=np.float64)
        geom = RotorGeometry(x, y, spin, "vehicle_file")
    else:
        try:
            x = np.array([params[f"CA_ROTOR{i}_PX"] for i in lift_indices], dtype=np.float64)
            y = np.array([params[f"CA_ROTOR{i}_PY"] for i in lift_indices], dtype=np.float64)
        except KeyError as missing:
            raise GeometryError(f"the log has no {missing.args[0]}") from None
        geom = RotorGeometry(x, y, spin, "log_parameters")

    return geom, tuple(lift_indices), tuple(pusher_indices)
