"""Propulsion component catalog schema and strict YAML parser.

Every catalog file has the top-level structure:

```yaml
format: spectra-flight-catalog
version: 1
entries:
  - id: tmotor_mn3508_kv580
    category: motor
    ...
```

Missing unpublished optional fields stay `None` (never fabricated). Validation errors raise
`CatalogError` naming the file, entry id, key, and reason.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Any

import yaml

CATALOG_FORMAT = "spectra-flight-catalog"
CATALOG_VERSION = 1

CATEGORIES = ("motor", "esc", "propeller", "battery", "bench_combo")
COEFF_SOURCES = (
    "apc_static",
    "apc_dynamic",
    "uiuc_tunnel",
    "bench_torque",
    "bench_electrical_fit",
    "datasheet",
)
MATERIALS = ("carbon", "nylon", "glass_nylon", "polycarbonate", "wood")
CHEMISTRY_DEFAULTS: dict[str, tuple[float, float]] = {
    "lipo": (3.70, 4.20),
    "lihv": (3.80, 4.35),
    "liion": (3.60, 4.20),
}
INCH_TO_M = 0.0254

_ID_RE = re.compile(r"^[a-z0-9][a-z0-9._-]*$")
_TOP_KEYS = {"format", "version", "entries"}
_COMMON_KEYS = {
    "id",
    "category",
    "brand",
    "model",
    "source_note",
    "source_url",
    "aliases",
    "tags",
}
_MOTOR_KEYS = _COMMON_KEYS | {
    "kv_rpm_v",
    "resistance_ohm",
    "no_load_current_a",
    "no_load_voltage_v",
    "max_current_a",
    "max_continuous_current_a",
    "max_power_w",
    "mass_g",
    "cells_min",
    "cells_max",
    "stator_mm",
    "poles",
    "rotor_inertia_kg_m2",
}
_ESC_KEYS = _COMMON_KEYS | {
    "max_current_a",
    "burst_current_a",
    "cells_min",
    "cells_max",
    "mass_g",
    "resistance_ohm",
    "efficiency",
    "delay_s",
    "protocols",
    "active_braking",
    "telemetry",
}
_PROP_KEYS = _COMMON_KEYS | {
    "diameter_in",
    "pitch_in",
    "blades",
    "ct0",
    "cq0",
    "advance_curve",
    "coeff_source",
    "mass_g",
    "material",
    "folding",
    "max_rpm",
    "max_tip_mach",
}
_BATTERY_KEYS = _COMMON_KEYS | {
    "chemistry",
    "cells_s",
    "capacity_mah",
    "mass_g",
    "c_rating",
    "max_discharge_a",
    "internal_resistance_mohm",
    "nominal_cell_v",
    "full_cell_v",
}
_COMBO_KEYS = _COMMON_KEYS | {
    "motor_id",
    "propeller_id",
    "esc_id",
    "voltage_v",
    "rho_kg_m3",
    "points",
}
_POINT_KEYS = {"throttle", "thrust_n", "current_a", "rpm", "torque_nm", "power_w"}
_ADVANCE_KEYS = {"j", "ct", "cq"}


class CatalogError(ValueError):
    """A catalog file or entry that cannot be used; names the file, entry, and reason."""


@dataclass(frozen=True)
class MotorSpec:
    id: str
    brand: str
    model: str
    kv_rpm_v: float
    max_current_a: float
    mass_g: float
    source_note: str
    category: str = "motor"
    resistance_ohm: float | None = None
    no_load_current_a: float | None = None
    no_load_voltage_v: float = 10.0
    max_continuous_current_a: float | None = None
    max_power_w: float | None = None
    cells_min: int | None = None
    cells_max: int | None = None
    stator_mm: str | None = None
    poles: int | None = None
    rotor_inertia_kg_m2: float | None = None
    source_url: str = ""
    aliases: tuple[str, ...] = ()
    tags: tuple[str, ...] = ()
    origin: str = ""

    @property
    def label(self) -> str:
        return f"{self.brand} {self.model}".strip()


@dataclass(frozen=True)
class EscSpec:
    id: str
    brand: str
    model: str
    max_current_a: float
    cells_min: int
    cells_max: int
    mass_g: float
    source_note: str
    category: str = "esc"
    burst_current_a: float | None = None
    resistance_ohm: float = 0.005
    efficiency: float = 0.95
    delay_s: float | None = None
    protocols: tuple[str, ...] = ()
    active_braking: bool | None = None
    telemetry: bool | None = None
    source_url: str = ""
    aliases: tuple[str, ...] = ()
    tags: tuple[str, ...] = ()
    origin: str = ""

    @property
    def label(self) -> str:
        return f"{self.brand} {self.model}".strip()


@dataclass(frozen=True)
class AdvancePoint:
    """One advance-ratio sample `(J, C_T(J), C_Q(J))` for forward-flight propeller modeling."""

    j: float
    ct: float
    cq: float


@dataclass(frozen=True)
class PropellerSpec:
    id: str
    brand: str
    model: str
    diameter_in: float
    pitch_in: float
    blades: int
    source_note: str
    category: str = "propeller"
    ct0: float | None = None
    cq0: float | None = None
    advance_curve: tuple[AdvancePoint, ...] = ()
    coeff_source: str | None = None
    mass_g: float | None = None
    material: str | None = None
    folding: bool = False
    max_rpm: float | None = None
    max_tip_mach: float = 0.70
    source_url: str = ""
    aliases: tuple[str, ...] = ()
    tags: tuple[str, ...] = ()
    origin: str = ""

    @property
    def diameter_m(self) -> float:
        return self.diameter_in * INCH_TO_M

    @property
    def pitch_m(self) -> float:
        return self.pitch_in * INCH_TO_M

    @property
    def j_zero_thrust(self) -> float:
        """Advance ratio J_0 where thrust C_T(J) crosses zero (from advance_curve or pitch/D)."""
        if len(self.advance_curve) >= 2:
            for p0, p1 in zip(self.advance_curve, self.advance_curve[1:], strict=False):
                if p0.ct > 0.0 and p1.ct <= 0.0 and p1.j > p0.j:
                    frac = p0.ct / (p0.ct - p1.ct)
                    return p0.j + frac * (p1.j - p0.j)
            last = self.advance_curve[-1]
            first = self.advance_curve[0]
            if last.j > first.j and first.ct > last.ct > 0.0:
                slope = (last.ct - first.ct) / (last.j - first.j)
                return first.j - first.ct / slope
        return max(0.2, 1.05 * (self.pitch_in / max(self.diameter_in, 1e-6)))

    @property
    def label(self) -> str:
        return f"{self.brand} {self.model}".strip()


@dataclass(frozen=True)
class BatterySpec:
    id: str
    brand: str
    model: str
    chemistry: str
    cells_s: int
    capacity_mah: float
    mass_g: float
    source_note: str
    category: str = "battery"
    c_rating: float | None = None
    max_discharge_a: float | None = None
    internal_resistance_mohm: float | None = None
    nominal_cell_v: float = 3.70
    full_cell_v: float = 4.20
    source_url: str = ""
    aliases: tuple[str, ...] = ()
    tags: tuple[str, ...] = ()
    origin: str = ""

    @property
    def nominal_voltage_v(self) -> float:
        return self.cells_s * self.nominal_cell_v

    @property
    def full_voltage_v(self) -> float:
        return self.cells_s * self.full_cell_v

    @property
    def effective_max_discharge_a(self) -> float | None:
        if self.max_discharge_a is not None:
            return self.max_discharge_a
        if self.c_rating is not None:
            return self.c_rating * (self.capacity_mah / 1000.0)
        return None

    @property
    def label(self) -> str:
        return f"{self.brand} {self.model}".strip()


@dataclass(frozen=True)
class BenchPoint:
    throttle: float
    thrust_n: float
    current_a: float | None = None
    rpm: float | None = None
    torque_nm: float | None = None
    power_w: float | None = None


@dataclass(frozen=True)
class BenchComboSpec:
    id: str
    motor_id: str
    propeller_id: str
    voltage_v: float
    points: tuple[BenchPoint, ...]
    source_note: str
    category: str = "bench_combo"
    brand: str = ""
    model: str = ""
    esc_id: str | None = None
    rho_kg_m3: float = 1.225
    source_url: str = ""
    aliases: tuple[str, ...] = ()
    tags: tuple[str, ...] = ()
    origin: str = ""

    @property
    def label(self) -> str:
        if self.brand or self.model:
            return f"{self.brand} {self.model}".strip()
        return f"{self.motor_id} + {self.propeller_id} @ {self.voltage_v:g}V"


CatalogEntry = MotorSpec | EscSpec | PropellerSpec | BatterySpec | BenchComboSpec


# --- validation helpers ----------------------------------------------------------------------


def _unknown(data: dict, allowed: set[str], where: str) -> None:
    extra = sorted(str(k) for k in data.keys() - allowed)
    if extra:
        raise CatalogError(
            f"{where}: unknown key {', '.join(extra)} (known: {', '.join(sorted(allowed))})"
        )


def _text(value: Any, where: str, key: str, *, required: bool = False) -> str:
    if value is None:
        if required:
            raise CatalogError(f"{where}: missing required key {key}")
        return ""
    if isinstance(value, bool) or not isinstance(value, str | int | float):
        raise CatalogError(f"{where}: {key} must be text, not {value!r}")
    out = str(value).strip()
    if required and not out:
        raise CatalogError(f"{where}: {key} must not be empty")
    return out


def _float(
    value: Any,
    where: str,
    key: str,
    *,
    required: bool = False,
    allow_zero: bool = False,
    default: float | None = None,
) -> float | None:
    if value is None:
        if required:
            raise CatalogError(f"{where}: missing required key {key}")
        return default
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value):
        raise CatalogError(f"{where}: {key} must be a finite number, not {value!r}")
    v = float(value)
    if v < 0.0 or (v == 0.0 and not allow_zero):
        op = "at least 0" if allow_zero else "above 0"
        raise CatalogError(f"{where}: {key} must be {op}, not {value!r}")
    return v


def _int(
    value: Any,
    where: str,
    key: str,
    *,
    required: bool = False,
    min_value: int = 1,
) -> int | None:
    if value is None:
        if required:
            raise CatalogError(f"{where}: missing required key {key}")
        return None
    if isinstance(value, bool) or not isinstance(value, int):
        raise CatalogError(f"{where}: {key} must be an integer, not {value!r}")
    if value < min_value:
        raise CatalogError(f"{where}: {key} must be at least {min_value}, not {value!r}")
    return int(value)


def _bool(
    value: Any, where: str, key: str, *, default: bool | None = None
) -> bool | None:
    if value is None:
        return default
    if not isinstance(value, bool):
        raise CatalogError(f"{where}: {key} must be a boolean, not {value!r}")
    return value


def _str_list(value: Any, where: str, key: str) -> tuple[str, ...]:
    if value is None:
        return ()
    if not isinstance(value, list):
        raise CatalogError(f"{where}: {key} must be a list of strings, not {value!r}")
    out: list[str] = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, str) or not item.strip():
            raise CatalogError(f"{where}: {key} entries must be non-empty strings, not {item!r}")
        out.append(item.strip())
    return tuple(out)


def _parse_motor(raw: dict, where: str, origin: str) -> MotorSpec:
    _unknown(raw, _MOTOR_KEYS, where)
    cells_min = _int(raw.get("cells_min"), where, "cells_min", min_value=1)
    cells_max = _int(raw.get("cells_max"), where, "cells_max", min_value=1)
    if cells_min is not None and cells_max is not None and cells_max < cells_min:
        raise CatalogError(f"{where}: cells_max ({cells_max}) must be >= cells_min ({cells_min})")
    poles = _int(raw.get("poles"), where, "poles", min_value=2)
    if poles is not None and poles % 2 != 0:
        raise CatalogError(f"{where}: poles must be an even integer, not {poles}")
    stator = raw.get("stator_mm")
    return MotorSpec(
        id=raw["id"],
        brand=_text(raw.get("brand"), where, "brand", required=True),
        model=_text(raw.get("model"), where, "model", required=True),
        kv_rpm_v=_float(raw.get("kv_rpm_v"), where, "kv_rpm_v", required=True),
        resistance_ohm=_float(raw.get("resistance_ohm"), where, "resistance_ohm"),
        no_load_current_a=_float(
            raw.get("no_load_current_a"), where, "no_load_current_a", allow_zero=True
        ),
        no_load_voltage_v=_float(
            raw.get("no_load_voltage_v"), where, "no_load_voltage_v", default=10.0
        ),
        max_current_a=_float(raw.get("max_current_a"), where, "max_current_a", required=True),
        max_continuous_current_a=_float(
            raw.get("max_continuous_current_a"), where, "max_continuous_current_a"
        ),
        max_power_w=_float(raw.get("max_power_w"), where, "max_power_w"),
        mass_g=_float(raw.get("mass_g"), where, "mass_g", required=True),
        cells_min=cells_min,
        cells_max=cells_max,
        stator_mm=None if stator is None else _text(stator, where, "stator_mm", required=True),
        poles=poles,
        rotor_inertia_kg_m2=_float(raw.get("rotor_inertia_kg_m2"), where, "rotor_inertia_kg_m2"),
        source_note=_text(raw.get("source_note"), where, "source_note", required=True),
        source_url=_text(raw.get("source_url"), where, "source_url"),
        aliases=_str_list(raw.get("aliases"), where, "aliases"),
        tags=_str_list(raw.get("tags"), where, "tags"),
        origin=origin,
    )


def _parse_esc(raw: dict, where: str, origin: str) -> EscSpec:
    _unknown(raw, _ESC_KEYS, where)
    max_a = _float(raw.get("max_current_a"), where, "max_current_a", required=True)
    burst_a = _float(raw.get("burst_current_a"), where, "burst_current_a")
    if burst_a is not None and burst_a < max_a:
        raise CatalogError(
            f"{where}: burst_current_a ({burst_a:g}) must be >= max_current_a ({max_a:g})"
        )
    cells_min = _int(raw.get("cells_min"), where, "cells_min", required=True, min_value=1)
    cells_max = _int(raw.get("cells_max"), where, "cells_max", required=True, min_value=1)
    if cells_max < cells_min:
        raise CatalogError(f"{where}: cells_max ({cells_max}) must be >= cells_min ({cells_min})")
    eff = _float(raw.get("efficiency"), where, "efficiency", default=0.95)
    if eff <= 0.5 or eff > 1.0:
        raise CatalogError(f"{where}: efficiency must be in (0.5, 1.0], not {eff:g}")
    return EscSpec(
        id=raw["id"],
        brand=_text(raw.get("brand"), where, "brand", required=True),
        model=_text(raw.get("model"), where, "model", required=True),
        max_current_a=max_a,
        burst_current_a=burst_a,
        cells_min=cells_min,
        cells_max=cells_max,
        mass_g=_float(raw.get("mass_g"), where, "mass_g", required=True),
        resistance_ohm=_float(
            raw.get("resistance_ohm"), where, "resistance_ohm", allow_zero=True, default=0.005
        ),
        efficiency=eff,
        delay_s=_float(raw.get("delay_s"), where, "delay_s", allow_zero=True),
        protocols=_str_list(raw.get("protocols"), where, "protocols"),
        active_braking=_bool(raw.get("active_braking"), where, "active_braking"),
        telemetry=_bool(raw.get("telemetry"), where, "telemetry"),
        source_note=_text(raw.get("source_note"), where, "source_note", required=True),
        source_url=_text(raw.get("source_url"), where, "source_url"),
        aliases=_str_list(raw.get("aliases"), where, "aliases"),
        tags=_str_list(raw.get("tags"), where, "tags"),
        origin=origin,
    )


def _parse_propeller(raw: dict, where: str, origin: str) -> PropellerSpec:
    _unknown(raw, _PROP_KEYS, where)
    ct0 = _float(raw.get("ct0"), where, "ct0")
    cq0 = _float(raw.get("cq0"), where, "cq0")
    coeff_source_raw = raw.get("coeff_source")
    coeff_source = (
        None
        if coeff_source_raw is None
        else _text(coeff_source_raw, where, "coeff_source", required=True)
    )
    if (ct0 is not None or cq0 is not None) and coeff_source is None:
        raise CatalogError(f"{where}: coeff_source is required when ct0 or cq0 is provided")
    if coeff_source is not None and coeff_source not in COEFF_SOURCES:
        raise CatalogError(
            f"{where}: coeff_source must be one of {', '.join(COEFF_SOURCES)}, not {coeff_source!r}"
        )
    material_raw = raw.get("material")
    material = None if material_raw is None else _text(material_raw, where, "material")
    if material is not None and material not in MATERIALS:
        raise CatalogError(
            f"{where}: material must be one of {', '.join(MATERIALS)}, not {material!r}"
        )
    max_tip_mach = _float(raw.get("max_tip_mach"), where, "max_tip_mach", default=0.70)
    if max_tip_mach <= 0.3 or max_tip_mach > 0.95:
        raise CatalogError(f"{where}: max_tip_mach must be in (0.3, 0.95], not {max_tip_mach:g}")
    adv_raw = raw.get("advance_curve")
    advance_curve: list[AdvancePoint] = []
    if adv_raw is not None:
        if not isinstance(adv_raw, list) or len(adv_raw) < 2:
            raise CatalogError(f"{where}: advance_curve must be a list of at least 2 points")
        prev_j = -1.0
        for idx, pt in enumerate(adv_raw):
            pwhere = f"{where}.advance_curve[{idx}]"
            if not isinstance(pt, dict):
                raise CatalogError(f"{pwhere}: must be a mapping of j, ct, cq")
            _unknown(pt, _ADVANCE_KEYS, pwhere)
            j_val = _float(pt.get("j"), pwhere, "j", required=True, allow_zero=True)
            ct_raw = pt.get("ct")
            if (
                isinstance(ct_raw, bool)
                or not isinstance(ct_raw, (int, float))
                or not math.isfinite(float(ct_raw))
            ):
                raise CatalogError(f"{pwhere}: ct must be a finite number, not {ct_raw!r}")
            ct_val = float(ct_raw)
            cq_val = _float(pt.get("cq"), pwhere, "cq", required=True, allow_zero=True)
            if j_val <= prev_j:
                raise CatalogError(
                    f"{pwhere}: advance_curve j values must be strictly ascending "
                    f"({j_val:g} <= {prev_j:g})"
                )
            prev_j = j_val
            advance_curve.append(AdvancePoint(j=j_val, ct=ct_val, cq=cq_val))
    return PropellerSpec(
        id=raw["id"],
        brand=_text(raw.get("brand"), where, "brand", required=True),
        model=_text(raw.get("model"), where, "model", required=True),
        diameter_in=_float(raw.get("diameter_in"), where, "diameter_in", required=True),
        pitch_in=_float(raw.get("pitch_in"), where, "pitch_in", required=True),
        blades=_int(raw.get("blades"), where, "blades", required=True, min_value=2),
        ct0=ct0,
        cq0=cq0,
        advance_curve=tuple(advance_curve),
        coeff_source=coeff_source,
        mass_g=_float(raw.get("mass_g"), where, "mass_g"),
        material=material,
        folding=bool(_bool(raw.get("folding"), where, "folding", default=False)),
        max_rpm=_float(raw.get("max_rpm"), where, "max_rpm"),
        max_tip_mach=max_tip_mach,
        source_note=_text(raw.get("source_note"), where, "source_note", required=True),
        source_url=_text(raw.get("source_url"), where, "source_url"),
        aliases=_str_list(raw.get("aliases"), where, "aliases"),
        tags=_str_list(raw.get("tags"), where, "tags"),
        origin=origin,
    )


def _parse_battery(raw: dict, where: str, origin: str) -> BatterySpec:
    _unknown(raw, _BATTERY_KEYS, where)
    chemistry = _text(raw.get("chemistry"), where, "chemistry", required=True).lower()
    if chemistry not in CHEMISTRY_DEFAULTS:
        raise CatalogError(
            f"{where}: chemistry must be one of {', '.join(CHEMISTRY_DEFAULTS)}, not {chemistry!r}"
        )
    nom_default, full_default = CHEMISTRY_DEFAULTS[chemistry]
    nom_v = _float(raw.get("nominal_cell_v"), where, "nominal_cell_v", default=nom_default)
    full_v = _float(raw.get("full_cell_v"), where, "full_cell_v", default=full_default)
    if full_v < nom_v:
        raise CatalogError(
            f"{where}: full_cell_v ({full_v:g}) must be >= nominal_cell_v ({nom_v:g})"
        )
    return BatterySpec(
        id=raw["id"],
        brand=_text(raw.get("brand"), where, "brand", required=True),
        model=_text(raw.get("model"), where, "model", required=True),
        chemistry=chemistry,
        cells_s=_int(raw.get("cells_s"), where, "cells_s", required=True, min_value=1),
        capacity_mah=_float(raw.get("capacity_mah"), where, "capacity_mah", required=True),
        mass_g=_float(raw.get("mass_g"), where, "mass_g", required=True),
        c_rating=_float(raw.get("c_rating"), where, "c_rating"),
        max_discharge_a=_float(raw.get("max_discharge_a"), where, "max_discharge_a"),
        internal_resistance_mohm=_float(
            raw.get("internal_resistance_mohm"),
            where,
            "internal_resistance_mohm",
            allow_zero=True,
        ),
        nominal_cell_v=nom_v,
        full_cell_v=full_v,
        source_note=_text(raw.get("source_note"), where, "source_note", required=True),
        source_url=_text(raw.get("source_url"), where, "source_url"),
        aliases=_str_list(raw.get("aliases"), where, "aliases"),
        tags=_str_list(raw.get("tags"), where, "tags"),
        origin=origin,
    )


def _parse_combo(raw: dict, where: str, origin: str) -> BenchComboSpec:
    _unknown(raw, _COMBO_KEYS, where)
    pts_raw = raw.get("points")
    if not isinstance(pts_raw, list) or len(pts_raw) < 2:
        raise CatalogError(f"{where}: points must be a list of at least 2 bench points")
    points: list[BenchPoint] = []
    prev_thr: float | None = None
    for idx, item in enumerate(pts_raw):
        pwhere = f"{where}, points[{idx}]"
        if not isinstance(item, dict):
            raise CatalogError(f"{pwhere}: bench point must be a mapping, not {item!r}")
        _unknown(item, _POINT_KEYS, pwhere)
        thr = _float(item.get("throttle"), pwhere, "throttle", required=True, allow_zero=True)
        if thr > 1.0:
            raise CatalogError(f"{pwhere}: throttle must be in [0, 1], not {thr:g}")
        if prev_thr is not None and thr <= prev_thr:
            raise CatalogError(
                f"{pwhere}: throttle ({thr:g}) must strictly rise from point to point"
            )
        prev_thr = thr
        points.append(
            BenchPoint(
                throttle=thr,
                thrust_n=_float(
                    item.get("thrust_n"), pwhere, "thrust_n", required=True, allow_zero=True
                ),
                current_a=_float(item.get("current_a"), pwhere, "current_a", allow_zero=True),
                rpm=_float(item.get("rpm"), pwhere, "rpm", allow_zero=True),
                torque_nm=_float(item.get("torque_nm"), pwhere, "torque_nm", allow_zero=True),
                power_w=_float(item.get("power_w"), pwhere, "power_w", allow_zero=True),
            )
        )
    esc_raw = raw.get("esc_id")
    return BenchComboSpec(
        id=raw["id"],
        brand=_text(raw.get("brand"), where, "brand"),
        model=_text(raw.get("model"), where, "model"),
        motor_id=_text(raw.get("motor_id"), where, "motor_id", required=True),
        propeller_id=_text(raw.get("propeller_id"), where, "propeller_id", required=True),
        esc_id=None if esc_raw is None else _text(esc_raw, where, "esc_id", required=True),
        voltage_v=_float(raw.get("voltage_v"), where, "voltage_v", required=True),
        rho_kg_m3=_float(raw.get("rho_kg_m3"), where, "rho_kg_m3", default=1.225),
        points=tuple(points),
        source_note=_text(raw.get("source_note"), where, "source_note", required=True),
        source_url=_text(raw.get("source_url"), where, "source_url"),
        aliases=_str_list(raw.get("aliases"), where, "aliases"),
        tags=_str_list(raw.get("tags"), where, "tags"),
        origin=origin,
    )


_PARSERS = {
    "motor": _parse_motor,
    "esc": _parse_esc,
    "propeller": _parse_propeller,
    "battery": _parse_battery,
    "bench_combo": _parse_combo,
}


def parse_catalog_file(text: str, source: str) -> list[CatalogEntry]:
    """Parse and strictly validate a catalog YAML document. Raises CatalogError."""
    try:
        doc = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise CatalogError(f"{source}: not valid YAML: {exc}") from exc
    if not isinstance(doc, dict):
        raise CatalogError(f"{source}: catalog file must be a YAML mapping")
    _unknown(doc, _TOP_KEYS, source)
    if doc.get("format") != CATALOG_FORMAT:
        raise CatalogError(
            f"{source}: format must be {CATALOG_FORMAT!r}, not {doc.get('format')!r}"
        )
    ver = doc.get("version")
    if isinstance(ver, bool) or ver != CATALOG_VERSION:
        raise CatalogError(f"{source}: version must be integer {CATALOG_VERSION}, not {ver!r}")
    entries_raw = doc.get("entries")
    if not isinstance(entries_raw, list):
        raise CatalogError(f"{source}: entries must be a list")

    parsed: list[CatalogEntry] = []
    seen_keys: dict[str, str] = {}
    for idx, item in enumerate(entries_raw):
        if not isinstance(item, dict):
            raise CatalogError(f"{source}, entries[{idx}]: entry must be a mapping")
        entry_id = _text(item.get("id"), f"{source}, entries[{idx}]", "id", required=True)
        if not _ID_RE.match(entry_id):
            raise CatalogError(
                f"{source}, entries[{idx}]: id {entry_id!r} must be a lowercase slug "
                "(a-z, 0-9, ., _, -)"
            )
        where = f"{source}, {entry_id}"
        category = _text(item.get("category"), where, "category", required=True)
        if category not in _PARSERS:
            raise CatalogError(
                f"{where}: category must be one of {', '.join(CATEGORIES)}, not {category!r}"
            )
        entry = _PARSERS[category]({**item, "id": entry_id}, where, source)

        # Duplicate check on canonical ID + aliases within the same file
        for key_str in (entry.id, *entry.aliases):
            low = key_str.lower()
            if low in seen_keys:
                raise CatalogError(
                    f"{where}: duplicate id or alias {key_str!r} (already used by {seen_keys[low]})"
                )
            seen_keys[low] = entry.id
        parsed.append(entry)
    return parsed
