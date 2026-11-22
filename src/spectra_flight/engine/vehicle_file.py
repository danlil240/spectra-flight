"""The vehicle data file: physical data the log does not hold, kept as YAML per vehicle.

```yaml
vehicle: quad_x500
type: multicopter
mass_kg: 2.10
reference_area_m2: {front: 0.045, side: 0.050, top: 0.110}
propulsion:
  rotor_count: 4
  prop_diameter_m: 0.254
  thrust_curve:
    - {throttle: 0.5, thrust_n: 7.4}
  rotor_positions_m: [[0.175, 0.175], [-0.175, -0.175], [0.175, -0.175], [-0.175, 0.175]]
  torque_to_thrust_m: 0.016    # rotor torque per thrust, for the yaw model
inertia_kg_m2: {xx: 0.021, yy: 0.022, zz: 0.040}
wing: {area_m2: 0.42, span_m: 1.80}   # fixed-wing and VTOL only
```

Rotor positions are in PX4's rotor order (CA_ROTORn), body FRD, metres: each entry is [x, y].

Every field is optional. `load_vehicle_file` raises VehicleFileError, whose message names the
file and the key, for anything it cannot use.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields, replace
from pathlib import Path
from typing import Any

import yaml

from .vehicle import VEHICLE_CLASSES

_FILE_KEYS = {
    "vehicle", "type", "mass_kg", "inertia_kg_m2", "reference_area_m2", "propulsion", "wing"
}
_AREA_KEYS = {"front", "side", "top"}
_PROPULSION_KEYS = {
    "rotor_count", "prop_diameter_m", "thrust_curve", "rotor_positions_m", "torque_to_thrust_m",
}
_INERTIA_KEYS = {"xx", "yy", "zz"}
_WING_KEYS = {"area_m2", "span_m"}
_CURVE_KEYS = {"throttle", "thrust_n"}


class VehicleFileError(ValueError):
    """A vehicle file that cannot be used; the message names the file, the key and the reason."""


@dataclass(frozen=True)
class VehicleData:
    vehicle: str = ""
    type: str | None = None
    mass_kg: float | None = None
    mass_source: str | None = None  # "file" | "override"
    area_front_m2: float | None = None
    area_side_m2: float | None = None
    area_top_m2: float | None = None
    rotor_count: int | None = None
    prop_diameter_m: float | None = None
    thrust_curve: tuple[tuple[float, float], ...] = ()  # (throttle, thrust_n), as written
    rotor_positions_m: tuple[tuple[float, float], ...] = ()  # [x, y] per rotor, PX4 order, FRD
    torque_to_thrust_m: float | None = None
    inertia_xx_kg_m2: float | None = None
    inertia_yy_kg_m2: float | None = None
    inertia_zz_kg_m2: float | None = None
    wing_area_m2: float | None = None
    wing_span_m: float | None = None
    source: str = ""  # the file's path; "" when there is none


def _unknown(value: dict, allowed: set[str], where: str) -> None:
    unknown = sorted(str(k) for k in value.keys() - allowed)
    if unknown:
        raise VehicleFileError(
            f"{where}: unknown key {', '.join(unknown)} (known: {', '.join(sorted(allowed))})"
        )


def _mapping(value: Any, where: str, key: str) -> dict:
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise VehicleFileError(f"{where}: {key} must be a mapping, not {value!r}")
    return value


def _positive(value: Any, where: str, key: str, allow_zero: bool = False) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value):
        raise VehicleFileError(f"{where}: {key} must be a number, not {value!r}")
    if value < 0 or (value == 0 and not allow_zero):
        raise VehicleFileError(f"{where}: {key} must be above 0, not {value!r}")
    return float(value)


def _curve(value: Any, where: str) -> tuple[tuple[float, float], ...]:
    if value is None:
        return ()
    if not isinstance(value, list):
        raise VehicleFileError(f"{where}: thrust_curve must be a list, not {value!r}")
    points = []
    for item in value:
        if not isinstance(item, dict):
            raise VehicleFileError(f"{where}: thrust_curve entries are mappings, not {item!r}")
        _unknown(item, _CURVE_KEYS, f"{where}, thrust_curve")
        for key in sorted(_CURVE_KEYS):
            if item.get(key) is None:
                raise VehicleFileError(f"{where}: thrust_curve entry {item!r} needs {key}")
        throttle = _positive(item["throttle"], where, "throttle", allow_zero=True)
        thrust = _positive(item["thrust_n"], where, "thrust_n", allow_zero=True)
        if throttle > 1:
            raise VehicleFileError(f"{where}: throttle must be from 0 to 1, not {throttle:g}")
        points.append((throttle, thrust))
    throttles = [p[0] for p in points]
    if throttles != sorted(set(throttles)):
        raise VehicleFileError(f"{where}: thrust_curve throttle must rise from point to point")
    return tuple(points)


def _positions(value: Any, where: str) -> tuple[tuple[float, float], ...]:
    if value is None:
        return ()
    if not isinstance(value, list):
        raise VehicleFileError(f"{where}: rotor_positions_m must be a list, not {value!r}")
    points = []
    for item in value:
        if not isinstance(item, list) or len(item) != 2:
            raise VehicleFileError(
                f"{where}: rotor_positions_m entries are [x, y] pairs, not {item!r}"
            )
        for coordinate in item:
            if (
                isinstance(coordinate, bool)
                or not isinstance(coordinate, int | float)
                or not math.isfinite(coordinate)
            ):
                raise VehicleFileError(
                    f"{where}: rotor_positions_m entry {item!r} must hold two numbers"
                )
        points.append((float(item[0]), float(item[1])))
    return tuple(points)


def parse_vehicle_file(text: str, source: str) -> VehicleData:
    """Parse a vehicle file's text. Raises VehicleFileError."""
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise VehicleFileError(f"{source}: not valid YAML: {exc}") from exc
    if data is None:
        data = {}
    if not isinstance(data, dict):
        raise VehicleFileError(f"{source}: a vehicle file is a mapping of keys such as mass_kg")
    _unknown(data, _FILE_KEYS, source)
    name = data.get("vehicle", "")
    if not isinstance(name, str | int | float) or isinstance(name, bool):
        raise VehicleFileError(f"{source}: vehicle must be text")
    kind = data.get("type")
    if kind is not None and kind not in VEHICLE_CLASSES:
        raise VehicleFileError(
            f"{source}: type must be one of {', '.join(VEHICLE_CLASSES)}, not {kind!r}"
        )
    mass = _positive(data.get("mass_kg"), source, "mass_kg")
    areas = _mapping(data.get("reference_area_m2"), source, "reference_area_m2")
    _unknown(areas, _AREA_KEYS, f"{source}, reference_area_m2")
    prop = _mapping(data.get("propulsion"), source, "propulsion")
    _unknown(prop, _PROPULSION_KEYS, f"{source}, propulsion")
    inertia = _mapping(data.get("inertia_kg_m2"), source, "inertia_kg_m2")
    _unknown(inertia, _INERTIA_KEYS, f"{source}, inertia_kg_m2")
    wing = _mapping(data.get("wing"), source, "wing")
    _unknown(wing, _WING_KEYS, f"{source}, wing")
    rotors = prop.get("rotor_count")
    if rotors is not None and (
        isinstance(rotors, bool) or not isinstance(rotors, int) or rotors < 1
    ):
        raise VehicleFileError(f"{source}: rotor_count must be a whole number of 1 or more")
    positions = _positions(prop.get("rotor_positions_m"), source)
    if positions and rotors is not None and len(positions) != rotors:
        raise VehicleFileError(
            f"{source}: rotor_positions_m has {len(positions)} positions "
            f"but rotor_count is {rotors}"
        )
    return VehicleData(
        vehicle=str(name).strip(),
        type=kind,
        mass_kg=mass,
        mass_source=None if mass is None else "file",
        area_front_m2=_positive(areas.get("front"), source, "front"),
        area_side_m2=_positive(areas.get("side"), source, "side"),
        area_top_m2=_positive(areas.get("top"), source, "top"),
        rotor_count=rotors,
        prop_diameter_m=_positive(prop.get("prop_diameter_m"), source, "prop_diameter_m"),
        thrust_curve=_curve(prop.get("thrust_curve"), source),
        rotor_positions_m=positions,
        torque_to_thrust_m=_positive(
            prop.get("torque_to_thrust_m"), source, "torque_to_thrust_m"
        ),
        inertia_xx_kg_m2=_positive(inertia.get("xx"), source, "xx"),
        inertia_yy_kg_m2=_positive(inertia.get("yy"), source, "yy"),
        inertia_zz_kg_m2=_positive(inertia.get("zz"), source, "zz"),
        wing_area_m2=_positive(wing.get("area_m2"), source, "area_m2"),
        wing_span_m=_positive(wing.get("span_m"), source, "span_m"),
        source=source,
    )


def load_vehicle_file(path: Path) -> VehicleData:
    """Read a vehicle data file. Raises VehicleFileError (also for a file that cannot be read)."""
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        raise VehicleFileError(f"{path}: cannot read the vehicle file: {exc}") from exc
    return parse_vehicle_file(text, str(path))


def with_mass(data: VehicleData | None, mass_kg: float) -> VehicleData:
    """`data` with the mass replaced for this log (a bare VehicleData when there is none)."""
    if isinstance(mass_kg, bool) or not math.isfinite(mass_kg) or mass_kg <= 0:
        raise VehicleFileError(f"mass_kg must be above 0, not {mass_kg!r}")
    return replace(data or VehicleData(), mass_kg=float(mass_kg), mass_source="override")


def as_results_block(data: VehicleData) -> dict:
    """The `vehicle_file` block of the results file."""
    values: dict[str, Any] = {}
    for f in fields(data):
        if f.name in ("vehicle", "mass_source", "source"):
            continue
        value = getattr(data, f.name)
        if value is None or value == ():
            continue
        values[f.name] = (
            [list(p) for p in value]
            if f.name in ("thrust_curve", "rotor_positions_m")
            else value
        )
    return {
        "file": data.source,
        "vehicle": data.vehicle,
        "mass_kg": data.mass_kg,
        "mass_source": data.mass_source,
        "values": values,
    }
