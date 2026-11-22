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

The version 1 contract, which `read_model_file` holds a file to and `write_model_file` holds a
model to (anything else is a ModelFileError naming the key):

- `format` spectra-flight-model; `version` the integer 1 (not 1.0); `type` multicopter;
  `vehicle`, `engine_version` and `created` text; no other top-level key (`excitation` is
  optional).
- `flights`: at least one mapping; `log` non-empty text (POSIX separators as written) and
  `sha256` 64 hex digits, both required; `duration_s`, `mass_kg`, `v_ref` a number or null,
  `mass_source`, `w_z_source` text or null, `trim_rad_s2` three numbers (each may be null) or
  null; no other key.
- `geometry`: `source` vehicle_file or log_parameters, `rotor_count` an integer of at least 1,
  `rotors` that many mappings of `x` and `y` (finite numbers, metres) and `spin` (the integer 1
  or -1); no other key in either.
- `coefficients`: exactly COEFFICIENTS (the fit's, the thrust in newtons, the mass, the
  inertia, the torque per thrust and the drag job's). Each has `value` (a finite number, or
  null exactly when the source is not_determined, which then has a note), `unit` (text),
  `grade` and `source`, optionally `interval` ([low, high], identified only) and `note` (text).
  The grade goes with the source (GRADES_BY_SOURCE):

  | source | grade |
  |---|---|
  | identified | A, B, C |
  | measured, vehicle_file, override | n/a |
  | log_parameter, default | none (held: the logs did not determine it), n/a |
  | not_determined | none |

- `not_modelled`: a list of text; `excitation`: thrust, roll, pitch, yaw, each a number or
  null.

`write_model_file` checks the model as `read_model_file` does and writes it atomically (a
temporary file replaced into place), so a model that cannot be read back is never written and
no partial file appears. Both raise ModelFileError, whose message names the file and the key.
"""

from __future__ import annotations

import datetime as _dt
import math
import os
import re
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

MODEL_FORMAT = "spectra-flight-model"
MODEL_VERSION = 1

MODEL_TYPE = "multicopter"

SOURCES = ("identified", "measured", "vehicle_file", "override", "log_parameter", "default",
           "not_determined")
GRADES = ("A", "B", "C", "none", "n/a")
# The grades each source allows: fitted values are graded, given ones are not (n/a), and a
# value held at the autopilot's or a default is one the logs did not determine (none)
GRADES_BY_SOURCE = {
    "identified": ("A", "B", "C"),
    "measured": ("n/a",),
    "vehicle_file": ("n/a",),
    "override": ("n/a",),
    "log_parameter": ("none", "n/a"),
    "default": ("none", "n/a"),
    "not_determined": ("none",),
}
# Every coefficient of a version 1 file, no more, no less: the fit's (fit.KEYS), the thrust in
# newtons, the mass, the inertia, the torque per thrust and the drag job's
COEFFICIENTS = (
    "thrust_per_kg", "thrust_max", "a", "c", "tau_d", "tau_m", "lag_total", "eff_x", "eff_y",
    "eff_z", "damp_x", "damp_y", "damp_z", "mu_z", "mass", "inertia_xx", "inertia_yy",
    "inertia_zz", "torque_to_thrust", "bcoef_x", "bcoef_y", "mcoef",
)
GEOMETRY_SOURCES = ("vehicle_file", "log_parameters")
EXCITATION_PARTS = ("thrust", "roll", "pitch", "yaw")

_TOP_KEYS = ("format", "version", "vehicle", "type", "engine_version", "created", "flights",
             "geometry", "coefficients", "not_modelled", "excitation")
_REQUIRED = _TOP_KEYS[:-1]
_COEFFICIENT_KEYS = ("value", "interval", "unit", "grade", "source", "note")
_GEOMETRY_KEYS = ("source", "rotor_count", "rotors")
_ROTOR_KEYS = ("x", "y", "spin")
# a flight's keys: number or null, text or null; log and sha256 are required text
_FLIGHT_NUMBERS = ("duration_s", "mass_kg", "v_ref")
_FLIGHT_TEXTS = ("mass_source", "w_z_source")
_FLIGHT_KEYS = ("log", "sha256", "duration_s", "mass_kg", "mass_source", "trim_rad_s2", "v_ref",
                "w_z_source")
_SHA256 = re.compile(r"[0-9a-f]{64}")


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
    if not isinstance(value, str):
        raise ModelFileError(f"{where}: {key} must be text, not {value!r}")
    if not allow_empty and not value.strip():
        raise ModelFileError(f"{where}: {key} must not be empty")
    return value


def _unknown(raw: dict, known: tuple[str, ...], where: str, key: str) -> None:
    extra = sorted(str(k) for k in raw.keys() - set(known))
    if extra:
        raise ModelFileError(f"{where}: {key}.{extra[0]} is not a known key "
                             f"(known: {', '.join(known)})")


def _flight(i: int, raw: Any, where: str) -> dict:
    key = f"flights[{i}]"
    if not isinstance(raw, dict):
        raise ModelFileError(f"{where}: {key} must be a mapping, not {raw!r}")
    _unknown(raw, _FLIGHT_KEYS, where, key)
    for part in ("log", "sha256"):
        if part not in raw:
            raise ModelFileError(f"{where}: {key}.{part} is missing")
    _text(raw["log"], where, f"{key}.log", allow_empty=False)
    sha = raw["sha256"]
    if not isinstance(sha, str) or not _SHA256.fullmatch(sha):
        raise ModelFileError(f"{where}: {key}.sha256 must be 64 hex digits (lower case), "
                             f"not {sha!r}")
    for part in _FLIGHT_NUMBERS:
        value = raw.get(part)
        if value is not None and not _is_number(value):
            raise ModelFileError(f"{where}: {key}.{part} must be a number or null, "
                                 f"not {value!r}")
    for part in _FLIGHT_TEXTS:
        if raw.get(part) is not None:
            _text(raw[part], where, f"{key}.{part}")
    trim = raw.get("trim_rad_s2")
    if trim is not None and (not isinstance(trim, list) or len(trim) != 3 or not all(
            v is None or _is_number(v) for v in trim)):
        raise ModelFileError(f"{where}: {key}.trim_rad_s2 must be three numbers (or nulls) or "
                             f"null, not {trim!r}")
    return raw


def _geometry(raw: Any, where: str) -> dict:
    if not isinstance(raw, dict):
        raise ModelFileError(f"{where}: geometry must be a mapping, not {raw!r}")
    _unknown(raw, _GEOMETRY_KEYS, where, "geometry")
    for part in _GEOMETRY_KEYS:
        if part not in raw:
            raise ModelFileError(f"{where}: geometry.{part} is missing")
    if raw["source"] not in GEOMETRY_SOURCES:
        raise ModelFileError(f"{where}: geometry.source must be one of "
                             f"{', '.join(GEOMETRY_SOURCES)}, not {raw['source']!r}")
    count = raw["rotor_count"]
    if isinstance(count, bool) or not isinstance(count, int) or count < 1:
        raise ModelFileError(f"{where}: geometry.rotor_count must be an integer of at least 1, "
                             f"not {count!r}")
    rotors = raw["rotors"]
    if not isinstance(rotors, list) or len(rotors) != count:
        raise ModelFileError(f"{where}: geometry.rotors must be a list of rotor_count "
                             f"({count}) rotors")
    for i, rotor in enumerate(rotors):
        key = f"geometry.rotors[{i}]"
        if not isinstance(rotor, dict):
            raise ModelFileError(f"{where}: {key} must be a mapping of x, y and spin")
        _unknown(rotor, _ROTOR_KEYS, where, key)
        for part in ("x", "y"):
            if not _is_number(rotor.get(part)):
                raise ModelFileError(f"{where}: {key}.{part} must be a number (m), "
                                     f"not {rotor.get(part)!r}")
        spin = rotor.get("spin")
        if isinstance(spin, bool) or spin not in (1, -1) or not isinstance(spin, int):
            raise ModelFileError(f"{where}: {key}.spin must be 1 or -1, not {spin!r}")
    return raw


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
    unit = _text(raw["unit"], where, f"{key}.unit")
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
        if source != "identified":
            raise ModelFileError(f"{where}: {key}.interval is only for an identified value, "
                                 f"not one from {source}")
        interval = (float(interval[0]), float(interval[1]))
    note = _text(raw["note"], where, f"{key}.note") if raw.get("note") is not None else ""
    if source == "not_determined":
        if value is not None:
            raise ModelFileError(f"{where}: {key}.value must be null when the source is "
                                 "not_determined")
        if not note.strip():
            raise ModelFileError(f"{where}: {key}.note must say why it is not determined")
    elif value is None:
        raise ModelFileError(f"{where}: {key}.value is null but the source is {source} "
                             "(not_determined says why a value is missing)")
    if grade not in GRADES_BY_SOURCE[source]:
        raise ModelFileError(f"{where}: {key}.grade {grade} does not go with the source "
                             f"{source} (it takes {', '.join(GRADES_BY_SOURCE[source])})")
    return Coefficient(None if value is None else float(value), unit, grade, source, interval,
                       note)


def _parse(data: Any, where: str) -> ModelFile:
    if not isinstance(data, dict):
        raise ModelFileError(f"{where}: a model file is a mapping of keys such as format")
    fmt = data.get("format")
    if fmt != MODEL_FORMAT:
        raise ModelFileError(f"{where}: format must be {MODEL_FORMAT}, not {fmt!r}")
    version = data.get("version")
    if type(version) is not int or version != MODEL_VERSION:  # (1.0 and True are not 1)
        raise ModelFileError(f"{where}: version {version!r} is not one this reader knows "
                             f"(it reads version {MODEL_VERSION}, an integer)")
    unknown = sorted(str(k) for k in data.keys() - set(_TOP_KEYS))
    if unknown:
        raise ModelFileError(f"{where}: unknown key {', '.join(unknown)} "
                             f"(known: {', '.join(_TOP_KEYS)})")
    for key in _REQUIRED:
        if key not in data:
            raise ModelFileError(f"{where}: {key} is missing")
    if data["type"] != MODEL_TYPE:
        raise ModelFileError(f"{where}: type must be {MODEL_TYPE} (version {MODEL_VERSION} "
                             f"models multicopters), not {data['type']!r}")
    flights = data["flights"]
    if not isinstance(flights, list) or not flights:
        raise ModelFileError(f"{where}: flights must be a list of at least one flight")
    flights = [_flight(i, flight, where) for i, flight in enumerate(flights)]
    geometry = _geometry(data["geometry"], where)
    coefficients = data["coefficients"]
    if not isinstance(coefficients, dict):
        raise ModelFileError(f"{where}: coefficients must be a mapping")
    names = [str(name) for name in coefficients]
    for name in COEFFICIENTS:
        if name not in names:
            raise ModelFileError(f"{where}: coefficients.{name} is missing")
    for name in names:
        if name not in COEFFICIENTS:
            raise ModelFileError(f"{where}: coefficients.{name} is not a coefficient of "
                                 f"version {MODEL_VERSION}")
    not_modelled = data["not_modelled"]
    if not isinstance(not_modelled, list) or not all(isinstance(s, str) for s in not_modelled):
        raise ModelFileError(f"{where}: not_modelled must be a list of text")
    excitation = data.get("excitation") or {}
    if not isinstance(excitation, dict):
        raise ModelFileError(f"{where}: excitation must map each part to a number or null")
    for part, value in excitation.items():
        if part not in EXCITATION_PARTS:
            raise ModelFileError(f"{where}: excitation.{part} is not a part "
                                 f"(known: {', '.join(EXCITATION_PARTS)})")
        if value is not None and not _is_number(value):
            raise ModelFileError(f"{where}: excitation.{part} must be a number or null")
    return ModelFile(
        vehicle=_text(data["vehicle"], where, "vehicle"),
        type=data["type"],
        engine_version=_text(data["engine_version"], where, "engine_version"),
        created=_text(data["created"], where, "created"),
        flights=flights,
        geometry=geometry,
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
