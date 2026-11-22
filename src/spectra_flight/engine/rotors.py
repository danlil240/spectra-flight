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
