"""The model file: a multicopter's reduced-form model fitted from one or more logs, as YAML.

Its own format with its own version (docs/design/2026-11-22-vehicle-model-multicopter.md, "The
model file"); the single source of truth the exporters read. Written in a fixed key order:

```yaml
format: spectra-flight-model
version: 1
vehicle: quad_x500
type: multicopter
engine_version: 0.1.0.dev0
created: '2026-11-22T10:00:00Z'
flights:
- {log: flights/a.ulg, sha256: ..., duration_s: 612.4, mass_kg: 2.1, mass_source: file,
   trim_rad_s2: [0.12, -0.05, 0.01], v_ref: 15.8, w_z_source: ground velocity}
geometry: {source: vehicle_file, rotor_count: 4, rotors: [{x: 0.15, y: 0.15, spin: 1}, ...]}
coefficients:
  thrust_per_kg: {value: 4.96, interval: [4.88, 5.03], unit: m/s^2, grade: A, source: identified}
  inertia_zz: {value: null, unit: kg m^2, grade: none, source: not_determined, note: ...}
not_modelled: [rotor inertia, ...]
excitation: {thrust: 0.42, roll: 9.1, pitch: 8.7, yaw: 3.2}
```

Each coefficient is one flow mapping. Its `interval` is left out when it has none and its
`note` when it is empty. Its `source` says where the value comes from (SOURCES); a
`not_determined` one has `value: null` and a note saying why. `grade` is A, B or C for an
identified value, `none` for one the logs did not determine (also a value held at the
autopilot's or a default), and `n/a` for a value given rather than fitted (measured, the
vehicle file's, --mass-kg).

`write_model_file` checks the model as `read_model_file` does and writes it atomically (a
temporary file replaced into place), so a model that cannot be read back is never written and
no partial file appears. Both raise ModelFileError, whose message names the file and the key.
"""

from __future__ import annotations

import datetime as _dt
import math
import os
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

MODEL_FORMAT = "spectra-flight-model"
MODEL_VERSION = 1

SOURCES = ("identified", "measured", "vehicle_file", "override", "log_parameter", "default",
           "not_determined")
GRADES = ("A", "B", "C", "none", "n/a")

_TOP_KEYS = ("format", "version", "vehicle", "type", "engine_version", "created", "flights",
             "geometry", "coefficients", "not_modelled", "excitation")
_REQUIRED = _TOP_KEYS[:-1]
_COEFFICIENT_KEYS = ("value", "interval", "unit", "grade", "source", "note")


class _Flow(dict):
    """A mapping written on one line (wrapped at the width): {value: 4.96, unit: m/s^2, ...}."""


class _Dumper(yaml.SafeDumper):
    pass


_Dumper.add_representer(_Flow, lambda dumper, data: dumper.represent_mapping(
    "tag:yaml.org,2002:map", data, flow_style=True))


class ModelFileError(ValueError):
    """A model file that cannot be used; the message names the file, the key and the reason."""


@dataclass(frozen=True)
class Coefficient:
    value: float | None
    unit: str
    grade: str  # GRADES
    source: str  # SOURCES
    interval: tuple[float, float] | None = None  # 90 % (the drag job's: none)
    note: str = ""


@dataclass(frozen=True)
class ModelFile:
    vehicle: str
    type: str
    engine_version: str
    created: str  # ISO 8601 UTC, "2026-11-22T10:00:00Z"
    flights: list[dict]
    geometry: dict
    coefficients: dict[str, Coefficient]
    not_modelled: list[str]
    # How well the flights excited each part (grade.excitation): thrust, roll, pitch, yaw
    excitation: dict[str, float | None] = field(default_factory=dict)


# --- to and from the YAML structure ----------------------------------------------------------


def _number(value: Any) -> float | None:
    return None if value is None else float(value)


def _as_dict(model: ModelFile) -> dict:
    coefficients = {}
    for name, c in model.coefficients.items():
        entry: dict[str, Any] = _Flow(value=_number(c.value))
        if c.interval is not None:
            entry["interval"] = [_number(v) for v in c.interval]
        entry.update(unit=c.unit, grade=c.grade, source=c.source)
        if c.note:
            entry["note"] = c.note
        coefficients[name] = entry
    data = {
        "format": MODEL_FORMAT,
        "version": MODEL_VERSION,
        "vehicle": model.vehicle,
        "type": model.type,
        "engine_version": model.engine_version,
        "created": model.created,
        "flights": list(model.flights),
        "geometry": model.geometry,
        "coefficients": coefficients,
        "not_modelled": list(model.not_modelled),
    }
    if model.excitation:
        data["excitation"] = {k: _number(v) for k, v in model.excitation.items()}
    return data


def _is_number(value: Any) -> bool:
    return (not isinstance(value, bool) and isinstance(value, int | float)
            and math.isfinite(value))


def _text(value: Any, where: str, key: str, allow_empty: bool = True) -> str:
    if isinstance(value, _dt.datetime):  # an unquoted time stamp: YAML read it as a time
        if value.tzinfo is None:
            value = value.strftime("%Y-%m-%dT%H:%M:%S")
        else:
            value = value.astimezone(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    if isinstance(value, bool) or not isinstance(value, str | int | float):
        raise ModelFileError(f"{where}: {key} must be text, not {value!r}")
    text = str(value)
    if not allow_empty and not text.strip():
        raise ModelFileError(f"{where}: {key} must not be empty")
    return text


def _coefficient(name: str, raw: Any, where: str) -> Coefficient:
    key = f"coefficients.{name}"
    if not isinstance(raw, dict):
        raise ModelFileError(f"{where}: {key} must be a mapping, not {raw!r}")
    unknown = sorted(str(k) for k in raw.keys() - set(_COEFFICIENT_KEYS))
    if unknown:
        raise ModelFileError(f"{where}: {key}.{unknown[0]} is not a coefficient key "
                             f"(known: {', '.join(_COEFFICIENT_KEYS)})")
    for part in ("value", "unit", "grade", "source"):
        if part not in raw:
            raise ModelFileError(f"{where}: {key}.{part} is missing")
    value = raw["value"]
    if value is not None and not _is_number(value):
        raise ModelFileError(f"{where}: {key}.value must be a number or null, not {value!r}")
    unit = _text(raw["unit"] if raw["unit"] is not None else "", where, f"{key}.unit")
    grade, source = raw["grade"], raw["source"]
    if grade not in GRADES:
        raise ModelFileError(f"{where}: {key}.grade must be one of {', '.join(GRADES)}, "
                             f"not {grade!r}")
    if source not in SOURCES:
        raise ModelFileError(f"{where}: {key}.source must be one of {', '.join(SOURCES)}, "
                             f"not {source!r}")
    interval = raw.get("interval")
    if interval is not None:
        if (not isinstance(interval, list | tuple) or len(interval) != 2
                or not all(_is_number(v) for v in interval) or interval[0] > interval[1]):
            raise ModelFileError(f"{where}: {key}.interval must be [low, high], not {interval!r}")
        interval = (float(interval[0]), float(interval[1]))
    note = _text(raw.get("note") or "", where, f"{key}.note")
    if source == "not_determined":
        if value is not None:
            raise ModelFileError(f"{where}: {key}.value must be null when the source is "
                                 "not_determined")
        if not note.strip():
            raise ModelFileError(f"{where}: {key}.note must say why it is not determined")
    elif value is None:
        raise ModelFileError(f"{where}: {key}.value is null but the source is {source} "
                             "(not_determined says why a value is missing)")
    return Coefficient(None if value is None else float(value), unit, grade, source, interval,
                       note)


def _parse(data: Any, where: str) -> ModelFile:
    if not isinstance(data, dict):
        raise ModelFileError(f"{where}: a model file is a mapping of keys such as format")
    fmt = data.get("format")
    if fmt != MODEL_FORMAT:
        raise ModelFileError(f"{where}: format must be {MODEL_FORMAT}, not {fmt!r}")
    version = data.get("version")
    if isinstance(version, bool) or version != MODEL_VERSION:
        raise ModelFileError(f"{where}: version {version!r} is not one this reader knows "
                             f"(it reads version {MODEL_VERSION})")
    unknown = sorted(str(k) for k in data.keys() - set(_TOP_KEYS))
    if unknown:
        raise ModelFileError(f"{where}: unknown key {', '.join(unknown)} "
                             f"(known: {', '.join(_TOP_KEYS)})")
    for key in _REQUIRED:
        if key not in data:
            raise ModelFileError(f"{where}: {key} is missing")
    flights = data["flights"]
    if not isinstance(flights, list) or not all(isinstance(f, dict) for f in flights):
        raise ModelFileError(f"{where}: flights must be a list of mappings")
    for i, flight in enumerate(flights):
        for key in ("log", "sha256"):
            if key not in flight:
                raise ModelFileError(f"{where}: flights[{i}].{key} is missing")
    if not isinstance(data["geometry"], dict):
        raise ModelFileError(f"{where}: geometry must be a mapping")
    coefficients = data["coefficients"]
    if not isinstance(coefficients, dict):
        raise ModelFileError(f"{where}: coefficients must be a mapping")
    not_modelled = data["not_modelled"]
    if not isinstance(not_modelled, list) or not all(isinstance(s, str) for s in not_modelled):
        raise ModelFileError(f"{where}: not_modelled must be a list of text")
    excitation = data.get("excitation") or {}
    if not isinstance(excitation, dict) or not all(
            v is None or _is_number(v) for v in excitation.values()):
        raise ModelFileError(f"{where}: excitation must map each part to a number or null")
    return ModelFile(
        vehicle=_text(data["vehicle"], where, "vehicle"),
        type=_text(data["type"], where, "type", allow_empty=False),
        engine_version=_text(data["engine_version"], where, "engine_version"),
        created=_text(data["created"], where, "created"),
        flights=flights,
        geometry=data["geometry"],
        coefficients={str(name): _coefficient(str(name), raw, where)
                      for name, raw in coefficients.items()},
        not_modelled=list(not_modelled),
        excitation={str(k): _number(v) for k, v in excitation.items()},
    )


# --- the file --------------------------------------------------------------------------------


FILE_MODE = 0o666  # less the umask, as open() would make it


def _umask() -> int:
    mask = os.umask(0)
    os.umask(mask)
    return mask


def write_model_file(model: ModelFile, path: Path) -> None:
    """Write the model as YAML in the fixed key order, atomically. Raises ModelFileError for a
    model that would not read back, OSError when the file cannot be written."""
    path = Path(path)
    data = _as_dict(model)
    _parse(data, str(path))  # the same checks as reading: never write what cannot be read
    text = yaml.dump(data, Dumper=_Dumper, sort_keys=False, default_flow_style=None,
                     allow_unicode=True, width=100)
    fd, temp = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as stream:
            stream.write(text)
        os.chmod(temp, FILE_MODE & ~_umask())  # mkstemp makes it 0600
        os.replace(temp, path)
    except BaseException:
        Path(temp).unlink(missing_ok=True)
        raise


def read_model_file(path: Path) -> ModelFile:
    """Read a model file. Raises ModelFileError (also for a file that cannot be read)."""
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        raise ModelFileError(f"{path}: cannot read the model file: {exc}") from exc
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise ModelFileError(f"{path}: not valid YAML: {exc}") from exc
    return _parse(data, str(path))
