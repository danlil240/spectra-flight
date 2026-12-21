"""The model file: a vehicle's reduced-form physical model (multicopter or fixed-wing) fitted from
one or more logs, as YAML.

Its own format with its own version (docs/design/2026-11-22-vehicle-model-multicopter.md and
docs/design/2026-11-28-fixed-wing-model-export.md); the single source of truth the exporters read.
Version 1 supports `type: multicopter`; version 2 on support both `multicopter` (`COEFFICIENTS`)
and `fixed_wing` (`FW_COEFFICIENTS`, wing `geometry`, and `FW_EXCITATION_PARTS`). Written in a
fixed key order:

```yaml
format: spectra-flight-model
version: 3
vehicle: quad_x500
type: multicopter
engine_version: 0.1.0.dev0
created: '2026-11-22T10:00:00Z'
flights:
- {log: flights/a.ulg, sha256: ..., duration_s: 612.4, mass_kg: 2.1, mass_source: file,
   trim_rad_s2: [0.12, -0.05, 0.01], v_ref: 15.8, w_z_source: ground velocity,
   thr_mdl_fac: 0.3, holdout_s: [[60.0, 80.0]], fitted: true}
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
autopilot's or a default, and the part of a `speed_x` or `speed_y` the damping was fitted beside,
as source `default`), and `n/a` for a value given rather than fitted (measured, the
vehicle file's, --mass-kg).

The version 3 contract, which `read_model_file` holds a file to and `write_model_file` holds a
model to (anything else is a ModelFileError naming the key). The reader also takes version 2,
which is the same without the multicopter's speed stability (SINCE_VERSION_3: read as
not_determined; a version 2 file that has it is an error), and version 1, which is version 2
without the flights' `thr_mdl_fac`, `holdout_s` and `fitted` (read as None, [] and True; a
version 1 file that has them is an error). The writer always writes version 3.

- `format` spectra-flight-model; `version` the integer 3, 2 or 1 (not 3.0); `type` multicopter;
  `vehicle`, `engine_version` and `created` text; no other top-level key (`excitation` is
  optional).
- `flights`: at least one mapping; `log` non-empty text (POSIX separators as written) and
  `sha256` 64 hex digits, both required, no two flights of one `sha256`; `duration_s`,
  `mass_kg`, `v_ref` a number or null, `mass_source`, `w_z_source` text or null, `trim_rad_s2`
  three numbers (each may be null) or null; version 2 adds `thr_mdl_fac` (the autopilot's
  THR_MDL_FAC the log was flown with: a number or null) and `holdout_s` (the spans of the log
  held out of the fit, validation's: a list of `[t0, t1]` seconds, each finite with t0 < t1,
  ascending and not overlapping, `[]` for none; written as a flow list, read as a list of
  float tuples) and `fitted` (true, or false for a log held out whole, `--holdout-log`: it gave
  nothing to the fit, the drag coefficients included), all three required, written after
  `w_z_source` in that order; no other key.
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
import hashlib
import math
import os
import re
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

MODEL_FORMAT = "spectra-flight-model"
MODEL_VERSION = 3  # what the writer writes
MODEL_VERSIONS = (1, 2, 3)  # what the reader takes

MODEL_TYPE = "multicopter"
MODEL_TYPES = ("multicopter", "fixed_wing", "vtol")
VTOL_SUBTYPES = ("standard", "tiltrotor", "tailsitter", "unknown")

SOURCES = ("identified", "measured", "vehicle_file", "catalog_bench", "catalog_derived",
           "override", "log_parameter", "default", "not_determined")
GRADES = ("A", "B", "C", "none", "n/a")
# The grades each source allows: fitted values are graded, given ones are not (n/a), and a
# value held at the autopilot's or a default is one the logs did not determine (none)
GRADES_BY_SOURCE = {
    "identified": ("A", "B", "C"),
    "measured": ("n/a",),
    "vehicle_file": ("n/a",),
    "catalog_bench": ("n/a",),
    "catalog_derived": ("n/a",),
    "override": ("n/a",),
    "log_parameter": ("none", "n/a"),
    "default": ("none", "n/a"),
    "not_determined": ("none",),
}
# Every coefficient of a multicopter model file, no more, no less: the fit's (fit.KEYS), the
# thrust in newtons, the mass, the inertia, the torque per thrust and the drag job's
COEFFICIENTS = (
    "thrust_per_kg", "thrust_max", "a", "c", "tau_d", "tau_m", "lag_total", "eff_x", "eff_y",
    "eff_z", "damp_x", "damp_y", "damp_z", "speed_x", "speed_y", "mu_z", "mass", "inertia_xx",
    "inertia_yy", "inertia_zz", "torque_to_thrust", "bcoef_x", "bcoef_y", "mcoef",
)
# Optional multicopter / VTOL coefficients supported in version 3 (omitted when absent)
OPTIONAL_COEFFICIENTS = (
    "tau_m_up", "tau_m_down", "coupling_x", "coupling_y", "coupling_z",
    "speed_x_vx", "speed_y_vy", "yaw_inertia",
)
# Optional fixed-wing / VTOL-cruise coefficients supported in version 3 (omitted when absent)
FW_OPTIONAL_COEFFICIENTS = ("servo_lag",)
# The coefficients an older file does not have (a multicopter's and a VTOL's) -> their unit
SINCE_VERSION_3 = {"speed_x": "rad/s^2/(m/s)", "speed_y": "rad/s^2/(m/s)"}
# Every coefficient of a fixed-wing model file (version 2 on): glide/drag polar, lift curve,
# dynamic-pressure-scaled rotational dynamics, dimensionless aero derivatives, mass & inertia
FW_COEFFICIENTS = (
    "ld_max", "v_bg", "v_ms", "cd0", "induced_k", "oswald_e", "cd_beta",
    "cl_0", "cl_alpha", "cl_q", "cl_de",
    "cy_beta", "cy_p", "cy_r", "cy_dr",
    "roll_ctrl_eff", "roll_damp", "roll_beta", "roll_yaw_rate", "roll_rudder",
    "pitch_ctrl_eff", "pitch_damp", "pitch_alpha",
    "yaw_ctrl_eff", "yaw_damp", "yaw_beta", "yaw_roll_rate", "yaw_aileron",
    "cl_beta", "cl_p", "cl_r", "cl_da", "cl_dr",
    "cm_0", "cm_alpha", "cm_q", "cm_de",
    "cn_beta", "cn_p", "cn_r", "cn_da", "cn_dr",
    "mass", "inertia_xx", "inertia_yy", "inertia_zz",
)
# The extended aerodynamic derivatives added to FW_COEFFICIENTS within version 3 -> their unit.
# A fixed-wing or VTOL file written before them (any version) reads them as not determined.
EXTENDED_AERO = {
    "cd_beta": "1/rad^2", "cl_q": "1/rad", "cl_de": "",
    "cy_beta": "1/rad", "cy_p": "1/rad", "cy_r": "1/rad", "cy_dr": "",
    "roll_beta": "rad/s^2/(Pa*rad)", "roll_yaw_rate": "m/(Pa*s^2)",
    "roll_rudder": "rad/s^2/Pa",
    "yaw_beta": "rad/s^2/(Pa*rad)", "yaw_roll_rate": "m/(Pa*s^2)", "yaw_aileron": "rad/s^2/Pa",
    "cl_beta": "1/rad", "cl_r": "1/rad", "cl_dr": "",
    "cm_0": "",
    "cn_beta": "1/rad", "cn_p": "1/rad", "cn_da": "",
}
_EXTENDED_AERO_NOTE = ("not determined: the model file was written before the extended "
                       "aerodynamic derivatives (an older engine); fit the logs again")
# Every coefficient of a VTOL model file (version 2 on): shared rigid-body (hover FRD frame),
# hover multicopter propulsion/dynamics/drag, and cruise fixed-wing aerodynamics/control
VTOL_COEFFICIENTS = (
    *COEFFICIENTS,
    *(k for k in FW_COEFFICIENTS if k not in COEFFICIENTS),
)
GEOMETRY_SOURCES = ("vehicle_file", "log_parameters")
FW_GEOMETRY_SOURCES = ("vehicle_file", "log_parameters", "none")
EXCITATION_PARTS = ("thrust", "roll", "pitch", "yaw")
FW_EXCITATION_PARTS = ("roll", "pitch", "yaw", "glide")
VTOL_EXCITATION_PARTS = (
    "thrust", "hover_roll", "hover_pitch", "hover_yaw",
    "cruise_roll", "cruise_pitch", "cruise_yaw", "glide",
)

_TOP_KEYS = ("format", "version", "vehicle", "type", "engine_version", "created", "flights",
             "geometry", "coefficients", "not_modelled", "excitation")
_REQUIRED = _TOP_KEYS[:-1]
_COEFFICIENT_KEYS = ("value", "interval", "unit", "grade", "source", "note")
_GEOMETRY_KEYS = ("source", "rotor_count", "rotors")
_FW_GEOMETRY_KEYS = ("source", "wing_area_m2", "wing_span_m", "mean_chord_m", "aspect_ratio",
                     "airspd_trim_m_s")
_FW_GEOMETRY_OPTIONAL = ("pusher_t_max_n", "pusher_v_zero_m_s")
_VTOL_GEOMETRY_KEYS = (
    "source", "vtol_type", "rotor_count", "rotors", "pusher_count", "pusher_indices",
    "wing_area_m2", "wing_span_m", "mean_chord_m", "aspect_ratio", "airspd_trim_m_s",
)
_ROTOR_KEYS = ("x", "y", "spin")
# a flight's keys: number or null, text or null; log and sha256 are required text
_FLIGHT_NUMBERS = ("duration_s", "mass_kg", "v_ref")
_FLIGHT_TEXTS = ("mass_source", "w_z_source")
_FLIGHT_KEYS_V1 = ("log", "sha256", "duration_s", "mass_kg", "mass_source", "trim_rad_s2",
                   "v_ref", "w_z_source")
_FLIGHT_KEYS = (*_FLIGHT_KEYS_V1, "thr_mdl_fac", "holdout_s", "fitted")
_FLIGHT_KEYS_OPTIONAL_V2 = ("fw_v_ref_m_s", "fw_trim_rad_s2", "tau_d_s")
# a fitted flight's own transport delay (written when the fit took one per flight), in the
# fit's bounds for tau_d
_TAU_D_RANGE_S = (0.0, 0.1)
_SHA256 = re.compile(r"[0-9a-f]{64}")


class _Flow(dict):
    """A mapping written on one line (wrapped at the width): {value: 4.96, unit: m/s^2, ...}."""


class _FlowList(list):
    """A list written on one line: [[60.0, 80.0], [140.0, 160.0]]."""


class _Dumper(yaml.SafeDumper):
    pass


_Dumper.add_representer(_Flow, lambda dumper, data: dumper.represent_mapping(
    "tag:yaml.org,2002:map", data, flow_style=True))


_Dumper.add_representer(_FlowList, lambda dumper, data: dumper.represent_sequence(
    "tag:yaml.org,2002:seq", data, flow_style=True))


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
    # Per log (_FLIGHT_KEYS): thr_mdl_fac is a float or None, holdout_s a list of (t0, t1)
    # tuples, fitted a bool (False: held out whole); optional tau_d_s, a fitted flight's own
    # transport delay when the fit took one per flight (the tau_d coefficient is the shared one)
    flights: list[dict]
    geometry: dict
    coefficients: dict[str, Coefficient]
    not_modelled: list[str]
    # How well the flights excited each part (grade.excitation): thrust, roll, pitch, yaw
    excitation: dict[str, float | None] = field(default_factory=dict)

    def flight(self, sha256: str) -> dict | None:
        """The flights entry of the log with this SHA-256, or None."""
        return next((f for f in self.flights if f.get("sha256") == sha256), None)


# --- to and from the YAML structure ----------------------------------------------------------


def _number(value: Any) -> float | None:
    return None if value is None else float(value)


def _flight_as_dict(flight: dict) -> dict:
    """A flights entry in the written key order, the spans as a flow list of [t0, t1]."""
    out = {key: flight[key] for key in _FLIGHT_KEYS_V1 if key in flight}
    out["thr_mdl_fac"] = _number(flight.get("thr_mdl_fac"))
    out["holdout_s"] = _FlowList(_FlowList([_number(t0), _number(t1)])
                                 for t0, t1 in flight.get("holdout_s", ()))
    if "fitted" in flight:  # (required: a flight without it is refused by the read-back)
        out["fitted"] = flight["fitted"]
    out.update({k: v for k, v in flight.items() if k not in out})  # (an unknown key: read refuses)
    return out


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
        "flights": [_flight_as_dict(f) for f in model.flights],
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


def _holdout(raw: Any, where: str, key: str) -> list[tuple[float, float]]:
    """The hold-out spans: [t0, t1] pairs of finite numbers, t0 < t1, ascending, disjoint."""
    if not isinstance(raw, list | tuple):
        raise ModelFileError(f"{where}: {key} must be a list of [t0, t1] spans, not {raw!r}")
    spans: list[tuple[float, float]] = []
    for span in raw:
        if (not isinstance(span, list | tuple) or len(span) != 2
                or not all(_is_number(t) for t in span)):
            raise ModelFileError(f"{where}: {key} must hold [t0, t1] spans of two numbers, "
                                 f"not {span!r}")
        t0, t1 = float(span[0]), float(span[1])
        if not t0 < t1:
            raise ModelFileError(f"{where}: {key} span {span!r} must have t0 < t1")
        if spans and t0 < spans[-1][1]:
            raise ModelFileError(f"{where}: {key} span {span!r} must start at or after the end "
                                 f"of the one before ({spans[-1][1]:g}): ascending, not "
                                 "overlapping")
        spans.append((t0, t1))
    return spans


def _flight(i: int, raw: Any, where: str, version: int) -> dict:
    key = f"flights[{i}]"
    if not isinstance(raw, dict):
        raise ModelFileError(f"{where}: {key} must be a mapping, not {raw!r}")
    allowed_keys = (*_FLIGHT_KEYS, *_FLIGHT_KEYS_OPTIONAL_V2) if version >= 2 else _FLIGHT_KEYS_V1
    _unknown(raw, allowed_keys, where, key)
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
    out = dict(raw)
    if version >= 2:
        for part in ("thr_mdl_fac", "holdout_s", "fitted"):
            if part not in raw:
                raise ModelFileError(f"{where}: {key}.{part} is missing")
        if not isinstance(raw["fitted"], bool):
            raise ModelFileError(f"{where}: {key}.fitted must be true or false, "
                                 f"not {raw['fitted']!r}")
        fac = raw["thr_mdl_fac"]
        if fac is not None and not _is_number(fac):
            raise ModelFileError(f"{where}: {key}.thr_mdl_fac must be a number or null, "
                                 f"not {fac!r}")
        out["thr_mdl_fac"] = None if fac is None else float(fac)
        out["holdout_s"] = _holdout(raw["holdout_s"], where, f"{key}.holdout_s")
        if "tau_d_s" in raw:
            tau_d = raw["tau_d_s"]
            lo, hi = _TAU_D_RANGE_S
            if tau_d is not None and (not _is_number(tau_d) or not lo <= float(tau_d) <= hi):
                raise ModelFileError(f"{where}: {key}.tau_d_s must be a number from {lo:g} to "
                                     f"{hi:g} s or null, not {tau_d!r}")
            out["tau_d_s"] = None if tau_d is None else float(tau_d)
        if "fw_v_ref_m_s" in raw:
            fw_vr = raw["fw_v_ref_m_s"]
            if fw_vr is not None and (not _is_number(fw_vr) or float(fw_vr) <= 0.0):
                raise ModelFileError(f"{where}: {key}.fw_v_ref_m_s must be a positive number or "
                                     f"null, not {fw_vr!r}")
            out["fw_v_ref_m_s"] = None if fw_vr is None else float(fw_vr)
        if "fw_trim_rad_s2" in raw:
            fw_trim = raw["fw_trim_rad_s2"]
            if fw_trim is not None and (
                not isinstance(fw_trim, list) or len(fw_trim) != 3
                or not all(v is None or _is_number(v) for v in fw_trim)
            ):
                raise ModelFileError(
                    f"{where}: {key}.fw_trim_rad_s2 must be three numbers (or nulls) or null, "
                    f"not {fw_trim!r}"
                )
    else:
        out["thr_mdl_fac"], out["holdout_s"], out["fitted"] = None, [], True
    return out


def _geometry(raw: Any, where: str, model_type: str = MODEL_TYPE) -> dict:
    if not isinstance(raw, dict):
        raise ModelFileError(f"{where}: geometry must be a mapping, not {raw!r}")
    if model_type == "fixed_wing":
        return _fw_geometry(raw, where)
    if model_type == "vtol":
        return _vtol_geometry(raw, where)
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


def _fw_geometry(raw: dict, where: str) -> dict:
    _unknown(raw, (*_FW_GEOMETRY_KEYS, *_FW_GEOMETRY_OPTIONAL), where, "geometry")
    for part in _FW_GEOMETRY_KEYS:
        if part not in raw:
            raise ModelFileError(f"{where}: geometry.{part} is missing")
    if raw["source"] not in FW_GEOMETRY_SOURCES:
        raise ModelFileError(f"{where}: geometry.source must be one of "
                             f"{', '.join(FW_GEOMETRY_SOURCES)}, not {raw['source']!r}")
    out: dict[str, Any] = {"source": raw["source"]}
    for part in _FW_GEOMETRY_KEYS[1:]:
        val = raw[part]
        if val is not None:
            if not _is_number(val) or float(val) <= 0.0:
                raise ModelFileError(f"{where}: geometry.{part} must be a positive number or "
                                     f"null, not {val!r}")
            out[part] = float(val)
        else:
            out[part] = None
    for part in _FW_GEOMETRY_OPTIONAL:
        if part in raw and raw[part] is not None:
            val = raw[part]
            if not _is_number(val) or float(val) <= 0.0:
                raise ModelFileError(f"{where}: geometry.{part} must be a positive number or "
                                     f"null, not {val!r}")
            out[part] = float(val)
    return out


def _vtol_geometry(raw: dict, where: str) -> dict:
    _unknown(raw, (*_VTOL_GEOMETRY_KEYS, *_FW_GEOMETRY_OPTIONAL), where, "geometry")
    for part in _VTOL_GEOMETRY_KEYS:
        if part not in raw:
            raise ModelFileError(f"{where}: geometry.{part} is missing")
    if raw["source"] not in FW_GEOMETRY_SOURCES:
        raise ModelFileError(f"{where}: geometry.source must be one of "
                             f"{', '.join(FW_GEOMETRY_SOURCES)}, not {raw['source']!r}")
    vtype = raw["vtol_type"]
    if vtype not in VTOL_SUBTYPES:
        raise ModelFileError(f"{where}: geometry.vtol_type must be one of "
                             f"{', '.join(VTOL_SUBTYPES)}, not {vtype!r}")
    count = raw["rotor_count"]
    if isinstance(count, bool) or not isinstance(count, int) or count < 0:
        raise ModelFileError(f"{where}: geometry.rotor_count must be a non-negative integer, "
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
    pcount = raw["pusher_count"]
    if isinstance(pcount, bool) or not isinstance(pcount, int) or pcount < 0:
        raise ModelFileError(f"{where}: geometry.pusher_count must be a non-negative integer, "
                             f"not {pcount!r}")
    pidx = raw["pusher_indices"]
    if (not isinstance(pidx, list) or len(pidx) != pcount
            or not all(not isinstance(v, bool) and isinstance(v, int) and v >= 0 for v in pidx)):
        raise ModelFileError(f"{where}: geometry.pusher_indices must be {pcount} non-negative "
                             f"integers, not {pidx!r}")
    out: dict[str, Any] = {
        "source": raw["source"],
        "vtol_type": vtype,
        "rotor_count": count,
        "rotors": rotors,
        "pusher_count": pcount,
        "pusher_indices": list(pidx),
    }
    for part in ("wing_area_m2", "wing_span_m", "mean_chord_m", "aspect_ratio", "airspd_trim_m_s"):
        val = raw[part]
        if val is not None:
            if not _is_number(val) or float(val) <= 0.0:
                raise ModelFileError(f"{where}: geometry.{part} must be a positive number or "
                                     f"null, not {val!r}")
            out[part] = float(val)
        else:
            out[part] = None
    for part in _FW_GEOMETRY_OPTIONAL:
        if part in raw and raw[part] is not None:
            val = raw[part]
            if not _is_number(val) or float(val) <= 0.0:
                raise ModelFileError(f"{where}: geometry.{part} must be a positive number or "
                                     f"null, not {val!r}")
            out[part] = float(val)
    return out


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
    if type(version) is not int or version not in MODEL_VERSIONS:  # (2.0 and True are not ints)
        raise ModelFileError(f"{where}: version {version!r} is not one this reader knows "
                             f"(it reads versions {', '.join(map(str, MODEL_VERSIONS))}, "
                             "an integer)")
    unknown = sorted(str(k) for k in data.keys() - set(_TOP_KEYS))
    if unknown:
        raise ModelFileError(f"{where}: unknown key {', '.join(unknown)} "
                             f"(known: {', '.join(_TOP_KEYS)})")
    for key in _REQUIRED:
        if key not in data:
            raise ModelFileError(f"{where}: {key} is missing")
    model_type = data["type"]
    allowed_types = (MODEL_TYPE,) if version == 1 else MODEL_TYPES
    if model_type not in allowed_types:
        raise ModelFileError(f"{where}: type must be one of {', '.join(allowed_types)} "
                             f"(version {version}), not {model_type!r}")
    flights = data["flights"]
    if not isinstance(flights, list) or not flights:
        raise ModelFileError(f"{where}: flights must be a list of at least one flight")
    flights = [_flight(i, flight, where, version) for i, flight in enumerate(flights)]
    first: dict[str, int] = {}
    for i, flight in enumerate(flights):
        j = first.setdefault(flight["sha256"], i)
        if j != i:
            raise ModelFileError(f"{where}: flights[{i}].sha256 is flights[{j}]'s: one log is "
                                 "listed once")
    geometry = _geometry(data["geometry"], where, model_type)
    coefficients = data["coefficients"]
    if not isinstance(coefficients, dict):
        raise ModelFileError(f"{where}: coefficients must be a mapping")
    expected_coeffs = (
        VTOL_COEFFICIENTS if model_type == "vtol"
        else FW_COEFFICIENTS if model_type == "fixed_wing"
        else COEFFICIENTS
    )
    older = {}
    if version < 3:
        older = {name: Coefficient(None, unit, "none", "not_determined", None,
                                   f"not determined: a model file of version {version} does not "
                                   "hold it; fit the logs again")
                 for name, unit in SINCE_VERSION_3.items() if name in expected_coeffs}
        expected_coeffs = tuple(name for name in expected_coeffs if name not in older)
    if model_type in ("fixed_wing", "vtol"):
        # a file of the layout before the extended derivatives: every one of them is absent
        absent = [name for name in EXTENDED_AERO if name not in coefficients]
        if len(absent) == len(EXTENDED_AERO):
            older.update({name: Coefficient(None, EXTENDED_AERO[name], "none", "not_determined",
                                            None, _EXTENDED_AERO_NOTE)
                          for name in absent})
            expected_coeffs = tuple(name for name in expected_coeffs if name not in older)
    if version >= 3:
        if model_type == "multicopter":
            optional_coeffs: tuple[str, ...] = OPTIONAL_COEFFICIENTS
        elif model_type == "fixed_wing":
            optional_coeffs = FW_OPTIONAL_COEFFICIENTS
        elif model_type == "vtol":
            optional_coeffs = (*OPTIONAL_COEFFICIENTS, *FW_OPTIONAL_COEFFICIENTS)
        else:
            optional_coeffs = ()
    else:
        optional_coeffs = ()
    names = [str(name) for name in coefficients]
    for name in expected_coeffs:
        if name not in names:
            raise ModelFileError(f"{where}: coefficients.{name} is missing")
    allowed_coeffs = (*expected_coeffs, *optional_coeffs)
    for name in names:
        if name not in allowed_coeffs:
            raise ModelFileError(f"{where}: coefficients.{name} is not a coefficient of "
                                 f"{model_type} version {version}")
    not_modelled = data["not_modelled"]
    if not isinstance(not_modelled, list) or not all(isinstance(s, str) for s in not_modelled):
        raise ModelFileError(f"{where}: not_modelled must be a list of text")
    excitation = data.get("excitation") or {}
    if not isinstance(excitation, dict):
        raise ModelFileError(f"{where}: excitation must map each part to a number or null")
    allowed_exc = (
        VTOL_EXCITATION_PARTS if model_type == "vtol"
        else FW_EXCITATION_PARTS if model_type == "fixed_wing"
        else EXCITATION_PARTS
    )
    for part, value in excitation.items():
        if part not in allowed_exc:
            raise ModelFileError(f"{where}: excitation.{part} is not a part "
                                 f"(known: {', '.join(allowed_exc)})")
        if value is not None and not _is_number(value):
            raise ModelFileError(f"{where}: excitation.{part} must be a number or null")
    return ModelFile(
        vehicle=_text(data["vehicle"], where, "vehicle"),
        type=data["type"],
        engine_version=_text(data["engine_version"], where, "engine_version"),
        created=_text(data["created"], where, "created"),
        flights=flights,
        geometry=geometry,
        coefficients={**{str(name): _coefficient(str(name), raw, where)
                         for name, raw in coefficients.items()}, **older},
        not_modelled=list(not_modelled),
        excitation={str(k): _number(v) for k, v in excitation.items()},
    )


# --- the file --------------------------------------------------------------------------------


FILE_MODE = 0o666  # less the umask, as open() would make it


def _umask() -> int:
    mask = os.umask(0)
    os.umask(mask)
    return mask


def file_sha256(path: Path) -> str:
    """The SHA-256 of the file's bytes, 64 lower-case hex digits."""
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def write_model_file(model: ModelFile, path: Path) -> None:
    """Write the model as YAML in the fixed key order, atomically. Raises ModelFileError for a
    model that would not read back, OSError when the file cannot be written."""
    path = Path(path)
    data = _as_dict(model)
    _parse(data, str(path))  # the same checks as reading: never write what cannot be read
    text = yaml.dump(data, Dumper=_Dumper, sort_keys=False, default_flow_style=None,
                     allow_unicode=True, width=100)
    write_text_atomic(path, text)


def write_text_atomic(path: Path, text: str) -> None:
    """Write the text (UTF-8, LF line ends) to the file atomically: a temporary file beside it,
    given the usual mode, then renamed over it; on any failure the temporary file is removed and
    the old file is left as it was. Raises OSError when the file cannot be written."""
    path = Path(path)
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
