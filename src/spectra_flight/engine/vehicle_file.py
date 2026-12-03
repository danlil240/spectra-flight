"""The vehicle data file: physical data the log does not hold, kept as YAML per vehicle.

```yaml
vehicle: quad_x500
type: multicopter
mass_kg: 2.10
catalog_files:               # optional extra local component YAML files
  - ./custom_parts.yaml
reference_area_m2: {front: 0.045, side: 0.050, top: 0.110}
propulsion:
  rotor_count: 4
  components:
    motor: holybro_2216_kv920
    esc: holybro_tekko32_f4_45a
    propeller: apc_10x4.5_mr
    battery: tattu_4s_5000mah_25c
  prop_diameter_m: 0.254
  thrust_curve:
    - {throttle: 0.5, thrust_n: 7.4}
  rotor_positions_m: [[0.175, 0.175], [-0.175, -0.175], [0.175, -0.175], [-0.175, 0.175]]
  torque_to_thrust_m: 0.016    # rotor torque per thrust, for the yaw model
inertia_kg_m2: {xx: 0.021, yy: 0.022, zz: 0.040}
wing: {area_m2: 0.42, span_m: 1.80}   # fixed-wing and VTOL only
```

Rotor positions are in PX4's rotor order (CA_ROTORn), body FRD, metres: each entry is [x, y].
Explicit numeric fields always override catalog-derived values; `propulsion.derived_sources`
records catalog provenance for frozen standalone files.

Every field is optional. `load_vehicle_file` raises VehicleFileError, whose message names the
file and the key, for anything it cannot use.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, fields, replace
from pathlib import Path
from typing import Any

import yaml

from .catalog import (
    BatterySpec,
    CatalogError,
    PropulsionSolution,
    PropulsionSpec,
    load_catalog,
    solve_propulsion,
)
from .vehicle import VEHICLE_CLASSES

_FILE_KEYS = {
    "vehicle",
    "type",
    "mass_kg",
    "catalog_files",
    "inertia_kg_m2",
    "reference_area_m2",
    "propulsion",
    "wing",
}
_AREA_KEYS = {"front", "side", "top"}
_PROPULSION_KEYS = {
    "rotor_count",
    "prop_diameter_m",
    "thrust_curve",
    "rotor_positions_m",
    "torque_to_thrust_m",
    "components",
    "pusher",
    "derived_sources",
}
_COMPONENT_KEYS = {
    "motor",
    "esc",
    "propeller",
    "battery",
    "battery_cells",
    "voltage_v",
}
_PUSHER_KEYS = _COMPONENT_KEYS | {"count"}
_DERIVED_SOURCE_FIELDS = {"prop_diameter_m", "thrust_curve", "torque_to_thrust_m"}
_DERIVED_SOURCE_VALUES = {"catalog_bench", "catalog_derived"}
_INERTIA_KEYS = {"xx", "yy", "zz"}
_WING_KEYS = {"area_m2", "span_m"}
_CURVE_KEYS = {"throttle", "thrust_n"}


class VehicleFileError(ValueError):
    """A vehicle file that cannot be used; the message names the file, the key and the reason."""


@dataclass(frozen=True)
class PropulsionComponents:
    motor: str | None = None
    esc: str | None = None
    propeller: str | None = None
    battery: str | None = None
    battery_cells: int | None = None
    voltage_v: float | None = None
    count: int | None = None

    def as_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for k in ("motor", "esc", "propeller", "battery", "battery_cells", "voltage_v", "count"):
            v = getattr(self, k)
            if v is not None:
                out[k] = v
        return out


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
    thrust_curve: tuple[tuple[float, float], ...] = ()  # (throttle, thrust_n), as written/resolved
    rotor_positions_m: tuple[tuple[float, float], ...] = ()  # [x, y] per rotor, PX4 order, FRD
    torque_to_thrust_m: float | None = None
    inertia_xx_kg_m2: float | None = None
    inertia_yy_kg_m2: float | None = None
    inertia_zz_kg_m2: float | None = None
    wing_area_m2: float | None = None
    wing_span_m: float | None = None
    source: str = ""  # the file's path; "" when there is none
    catalog_files: tuple[str, ...] = ()
    components: PropulsionComponents | None = None
    pusher_components: PropulsionComponents | None = None
    derived_sources: dict[str, str] = field(default_factory=dict)
    field_sources: dict[str, str] = field(default_factory=dict)
    propulsion_solution: PropulsionSolution | None = None
    pusher_solution: PropulsionSolution | None = None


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


def _pos_int(value: Any, where: str, key: str) -> int | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, int) or value < 1:
        raise VehicleFileError(f"{where}: {key} must be a whole number of 1 or more")
    return int(value)


def _opt_str(value: Any, where: str, key: str) -> str | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, str) or not value.strip():
        raise VehicleFileError(f"{where}: {key} must be a non-empty string, not {value!r}")
    return value.strip()


def _catalog_files(value: Any, where: str) -> tuple[str, ...]:
    if value is None:
        return ()
    if not isinstance(value, list):
        raise VehicleFileError(f"{where}: catalog_files must be a list of paths, not {value!r}")
    out: list[str] = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, str) or not item.strip():
            raise VehicleFileError(
                f"{where}: catalog_files entries must be non-empty paths, not {item!r}"
            )
        out.append(item.strip())
    return tuple(out)


def _derived_sources(value: Any, where: str) -> dict[str, str]:
    raw = _mapping(value, where, "derived_sources")
    _unknown(raw, _DERIVED_SOURCE_FIELDS, f"{where}, propulsion.derived_sources")
    out: dict[str, str] = {}
    for k, v in raw.items():
        if not isinstance(v, str) or v not in _DERIVED_SOURCE_VALUES:
            raise VehicleFileError(
                f"{where}: propulsion.derived_sources.{k} must be one of "
                f"{', '.join(sorted(_DERIVED_SOURCE_VALUES))}, not {v!r}"
            )
        out[k] = v
    return out


def _components(
    value: Any, where: str, *, allow_count: bool = False
) -> PropulsionComponents | None:
    if value is None:
        return None
    raw = _mapping(value, where, "pusher" if allow_count else "components")
    if not raw:
        return None
    allowed = _PUSHER_KEYS if allow_count else _COMPONENT_KEYS
    label = f"{where}, propulsion.{'pusher' if allow_count else 'components'}"
    _unknown(raw, allowed, label)
    return PropulsionComponents(
        motor=_opt_str(raw.get("motor"), label, "motor"),
        esc=_opt_str(raw.get("esc"), label, "esc"),
        propeller=_opt_str(raw.get("propeller"), label, "propeller"),
        battery=_opt_str(raw.get("battery"), label, "battery"),
        battery_cells=_pos_int(raw.get("battery_cells"), label, "battery_cells"),
        voltage_v=_positive(raw.get("voltage_v"), label, "voltage_v"),
        count=_pos_int(raw.get("count"), label, "count") if allow_count else None,
    )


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


def _validate_and_solve(
    comp: PropulsionComponents,
    catalog,
    *,
    where: str,
    rotor_count: int,
    mass_kg: float | None,
    vehicle_type: str | None = None,
    fallback_battery: str | None = None,
    fallback_cells: int | None = None,
    fallback_voltage: float | None = None,
) -> PropulsionSolution:
    try:
        if comp.motor is not None:
            catalog.require(comp.motor, category="motor")
        if comp.esc is not None:
            catalog.require(comp.esc, category="esc")
        if comp.propeller is not None:
            catalog.require(comp.propeller, category="propeller")
        batt_entry: BatterySpec | None = None
        # Only inherit fallback_battery if this block specifies neither battery nor battery_cells
        batt_id = (
            comp.battery
            if comp.battery is not None
            else (fallback_battery if comp.battery_cells is None else None)
        )
        if batt_id is not None:
            entry = catalog.require(batt_id, category="battery")
            assert isinstance(entry, BatterySpec)
            batt_entry = entry
    except CatalogError as exc:
        raise VehicleFileError(f"{where}: {exc}") from exc

    cells = comp.battery_cells if comp.battery_cells is not None else fallback_cells
    if batt_entry is not None and comp.battery_cells is not None:
        if comp.battery_cells != batt_entry.cells_s:
            raise VehicleFileError(
                f"{where}: battery_cells ({comp.battery_cells}) disagrees with battery "
                f"{batt_entry.id} ({batt_entry.cells_s}S)"
            )
    voltage = comp.voltage_v if comp.voltage_v is not None else fallback_voltage
    try:
        return solve_propulsion(
            catalog,
            PropulsionSpec(
                motor_id=comp.motor,
                esc_id=comp.esc,
                propeller_id=comp.propeller,
                battery_id=batt_id,
                battery_cells=cells,
                voltage_v=voltage,
                rotor_count=rotor_count,
                mass_kg=mass_kg,
                vehicle_type=vehicle_type,
            ),
        )
    except CatalogError as exc:
        raise VehicleFileError(f"{where}: {exc}") from exc


def parse_vehicle_file(
    text: str,
    source: str,
    *,
    base_dir: Path | None = None,
    extra_catalogs: Sequence[Path | str] = (),
) -> VehicleData:
    """Parse a vehicle file's text and resolve any catalog components. Raises VehicleFileError."""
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
    cat_files = _catalog_files(data.get("catalog_files"), source)
    areas = _mapping(data.get("reference_area_m2"), source, "reference_area_m2")
    _unknown(areas, _AREA_KEYS, f"{source}, reference_area_m2")
    prop = _mapping(data.get("propulsion"), source, "propulsion")
    _unknown(prop, _PROPULSION_KEYS, f"{source}, propulsion")
    inertia = _mapping(data.get("inertia_kg_m2"), source, "inertia_kg_m2")
    _unknown(inertia, _INERTIA_KEYS, f"{source}, inertia_kg_m2")
    wing = _mapping(data.get("wing"), source, "wing")
    _unknown(wing, _WING_KEYS, f"{source}, wing")

    rotors = _pos_int(prop.get("rotor_count"), source, "rotor_count")
    positions = _positions(prop.get("rotor_positions_m"), source)
    if positions and rotors is not None and len(positions) != rotors:
        raise VehicleFileError(
            f"{source}: rotor_positions_m has {len(positions)} positions "
            f"but rotor_count is {rotors}"
        )

    explicit_diameter = _positive(prop.get("prop_diameter_m"), source, "prop_diameter_m")
    explicit_curve = _curve(prop.get("thrust_curve"), source)
    explicit_kappa = _positive(prop.get("torque_to_thrust_m"), source, "torque_to_thrust_m")
    derived_sources = _derived_sources(prop.get("derived_sources"), source)
    components = _components(prop.get("components"), source, allow_count=False)
    pusher = _components(prop.get("pusher"), source, allow_count=True)

    prop_sol: PropulsionSolution | None = None
    pusher_sol: PropulsionSolution | None = None
    if components is not None or pusher is not None or cat_files:
        resolved_cat_paths: list[Path] = []
        root_dir = base_dir if base_dir is not None else Path.cwd()
        for rel in cat_files:
            p = Path(rel)
            resolved_cat_paths.append(p if p.is_absolute() else (root_dir / p))
        for extra in extra_catalogs:
            resolved_cat_paths.append(Path(extra))
        try:
            catalog = load_catalog(resolved_cat_paths)
        except CatalogError as exc:
            raise VehicleFileError(f"{source}: {exc}") from exc

        n_rotors = rotors if rotors is not None else (len(positions) if positions else 1)
        if components is not None:
            prop_sol = _validate_and_solve(
                components,
                catalog,
                where=f"{source}, propulsion.components",
                rotor_count=n_rotors,
                mass_kg=mass,
                vehicle_type=kind,
            )
        if pusher is not None:
            pusher_sol = _validate_and_solve(
                pusher,
                catalog,
                where=f"{source}, propulsion.pusher",
                rotor_count=pusher.count or 1,
                mass_kg=None,
                vehicle_type="fixed_wing",
                fallback_battery=components.battery if components else None,
                fallback_cells=components.battery_cells if components else None,
                fallback_voltage=components.voltage_v if components else None,
            )

    # Explicit-wins resolution + honest field_sources provenance
    field_sources: dict[str, str] = {}

    if explicit_diameter is not None:
        final_diameter = explicit_diameter
        field_sources["prop_diameter_m"] = derived_sources.get("prop_diameter_m", "vehicle_file")
    elif prop_sol is not None and prop_sol.prop_diameter_m is not None:
        final_diameter = prop_sol.prop_diameter_m
        field_sources["prop_diameter_m"] = "catalog_derived"
    else:
        final_diameter = None

    if explicit_curve:
        final_curve = explicit_curve
        field_sources["thrust_curve"] = derived_sources.get("thrust_curve", "vehicle_file")
    elif prop_sol is not None and prop_sol.thrust_curve:
        final_curve = prop_sol.thrust_curve
        field_sources["thrust_curve"] = prop_sol.thrust_curve_source or "catalog_derived"
    else:
        final_curve = ()

    if explicit_kappa is not None:
        final_kappa = explicit_kappa
        field_sources["torque_to_thrust_m"] = derived_sources.get(
            "torque_to_thrust_m", "vehicle_file"
        )
    elif prop_sol is not None and prop_sol.torque_to_thrust_m is not None:
        final_kappa = prop_sol.torque_to_thrust_m
        field_sources["torque_to_thrust_m"] = (
            prop_sol.torque_to_thrust_source or "catalog_derived"
        )
    else:
        final_kappa = None

    return VehicleData(
        vehicle=str(name).strip(),
        type=kind,
        mass_kg=mass,
        mass_source=None if mass is None else "file",
        area_front_m2=_positive(areas.get("front"), source, "front"),
        area_side_m2=_positive(areas.get("side"), source, "side"),
        area_top_m2=_positive(areas.get("top"), source, "top"),
        rotor_count=rotors,
        prop_diameter_m=final_diameter,
        thrust_curve=final_curve,
        rotor_positions_m=positions,
        torque_to_thrust_m=final_kappa,
        inertia_xx_kg_m2=_positive(inertia.get("xx"), source, "xx"),
        inertia_yy_kg_m2=_positive(inertia.get("yy"), source, "yy"),
        inertia_zz_kg_m2=_positive(inertia.get("zz"), source, "zz"),
        wing_area_m2=_positive(wing.get("area_m2"), source, "area_m2"),
        wing_span_m=_positive(wing.get("span_m"), source, "span_m"),
        source=source,
        catalog_files=cat_files,
        components=components,
        pusher_components=pusher,
        derived_sources=derived_sources,
        field_sources=field_sources,
        propulsion_solution=prop_sol,
        pusher_solution=pusher_sol,
    )


def load_vehicle_file(
    path: Path, *, extra_catalogs: Sequence[Path | str] = ()
) -> VehicleData:
    """Read a vehicle data file. Raises VehicleFileError (also for a file that cannot be read)."""
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        raise VehicleFileError(f"{path}: cannot read the vehicle file: {exc}") from exc
    return parse_vehicle_file(
        text, str(path), base_dir=path.parent, extra_catalogs=extra_catalogs
    )


def with_mass(data: VehicleData | None, mass_kg: float) -> VehicleData:
    """`data` with the mass replaced for this log (a bare VehicleData when there is none)."""
    if isinstance(mass_kg, bool) or not math.isfinite(mass_kg) or mass_kg <= 0:
        raise VehicleFileError(f"mass_kg must be above 0, not {mass_kg!r}")
    return replace(data or VehicleData(), mass_kg=float(mass_kg), mass_source="override")


def as_results_block(data: VehicleData) -> dict:
    """The `vehicle_file` block of the results file."""
    skip = {
        "vehicle",
        "mass_source",
        "source",
        "catalog_files",
        "components",
        "pusher_components",
        "derived_sources",
        "field_sources",
        "propulsion_solution",
        "pusher_solution",
    }
    values: dict[str, Any] = {}
    for f in fields(data):
        if f.name in skip:
            continue
        value = getattr(data, f.name)
        if value is None or value == ():
            continue
        values[f.name] = (
            [list(p) for p in value]
            if f.name in ("thrust_curve", "rotor_positions_m")
            else value
        )
    out: dict[str, Any] = {
        "file": data.source,
        "vehicle": data.vehicle,
        "mass_kg": data.mass_kg,
        "mass_source": data.mass_source,
        "values": values,
    }
    if data.components is not None:
        out["components"] = data.components.as_dict()
    if data.pusher_components is not None:
        out["pusher_components"] = data.pusher_components.as_dict()
    if data.field_sources:
        out["field_sources"] = dict(data.field_sources)
    warnings: list[str] = []
    if data.propulsion_solution is not None:
        warnings.extend(data.propulsion_solution.warnings)
    if data.pusher_solution is not None:
        warnings.extend(f"[Pusher] {w}" for w in data.pusher_solution.warnings)
    if warnings:
        out["propulsion_warnings"] = warnings
    return out
