"""The validation file: a report of one model scored on logs (`spectra-flight validate`), as
JSON, and the scores it holds (docs/design/2026-11-25-validation-export-multicopter.md,
"Validation", "Outputs").

Apart from the scoring (engine/validation.py, which re-exports these names) so that a reader of
the file (the export) imports nothing of the analyzers or the pipeline. Written in a fixed key
order: format, version, model_sha256, created, engine_version, scope, the pooled axes and
regimes, then the logs, each with its log, sha256, scope, scope_note, scored_s and its own axes
and regimes. Every axis score is windows, accel_error, error, bias_pct, grade, note and
in_sample. read_validation raises ValidationError naming the file and the key.
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

from .model_file import write_text_atomic

REGIMES = ("aggressive", "climb_descent", "forward", "hover", "other")
AXES = ("roll", "pitch", "yaw", "thrust", "drag")  # channels x, y, yaw, z, and Task 5's

VALIDATION_FORMAT, VALIDATION_VERSION = "spectra-flight-validation", 1
VALIDATION_MODES = ("conditional", "strict")
SCOPES = ("holdout", "new_flight", "in_sample")
_GRADES = ("A", "B", "C", "none")
_LOG_KEYS = ("log", "sha256", "scope", "scope_note", "scored_s", "axes", "regimes")
_LOG_OPTIONAL_KEYS = ("mode", "wind_source", "wind_ne", "nuisance", "horizons")


class ValidationError(ValueError):
    """A log, or a validation file, that cannot be used; the message names it (and the key)."""


@dataclass(frozen=True)
class AxisScore:
    windows: int
    accel_error: float | None  # level 1 normalised
    # what the grade is taken from (level 2 normalised for roll, pitch, yaw; level 1 for drag;
    # None for thrust)
    error: float | None
    bias_pct: float | None  # thrust only; positive: the model predicts more thrust than flown
    grade: str  # "A" | "B" | "C" | "none"
    note: str  # "", "not excited", "too few windows (n)", "not scored: ..."
    # the score is on data the fit saw: every axis of an in-sample log (or of one that could
    # not be matched to the model's flights), the drag of a flight the drag job fitted
    in_sample: bool = False


@dataclass(frozen=True)
class Report:
    model_sha256: str
    created: str  # ISO 8601 UTC, "2026-11-25T10:00:00Z"
    engine_version: str
    logs: list[dict]  # per log, _LOG_KEYS: its POSIX path, sha256, scope and own scores
    axes: dict[str, AxisScore]  # pooled over the logs' windows
    regimes: dict[str, dict[str, AxisScore]]
    scope: str  # "holdout" when every pooled log is holdout or new_flight, else "in_sample"
    mode: str = "conditional"  # "conditional" | "strict"


def validation_path(model_path: Path) -> Path:
    """Where the validation file of a model file goes: M.yaml -> M.validation.json, beside it."""
    model_path = Path(model_path)
    return model_path.with_name(f"{model_path.stem}.validation.json")


def _finite(value: float | None) -> float | None:
    return None if value is None or not math.isfinite(value) else float(value)


def _axis_dict(s: AxisScore) -> dict:
    return {"windows": int(s.windows), "accel_error": _finite(s.accel_error),
            "error": _finite(s.error), "bias_pct": _finite(s.bias_pct), "grade": s.grade,
            "note": s.note, "in_sample": bool(s.in_sample)}


def _scores_dict(axes: Mapping[str, AxisScore], regimes: Mapping[str, Mapping[str, AxisScore]]
                 ) -> dict:
    return {"axes": {axis: _axis_dict(s) for axis, s in axes.items()},
            "regimes": {r: {axis: _axis_dict(s) for axis, s in v.items()}
                        for r, v in regimes.items()}}


def _log_dict(entry: Mapping) -> dict:
    out = {**{key: entry[key] for key in _LOG_KEYS[:5]},
           **_scores_dict(entry["axes"], entry["regimes"])}
    for key in _LOG_OPTIONAL_KEYS:
        if key in entry:
            out[key] = entry[key]
    return out


def write_validation(report: Report, path: Path) -> None:
    """Write the report as JSON in the fixed key order, atomically. Raises OSError when the
    file cannot be written."""
    path = Path(path)
    data = {"format": VALIDATION_FORMAT, "version": VALIDATION_VERSION,
            "model_sha256": report.model_sha256, "created": report.created,
            "engine_version": report.engine_version, "scope": report.scope,
            "mode": report.mode,
            **_scores_dict(report.axes, report.regimes),
            "logs": [_log_dict(entry) for entry in report.logs]}
    write_text_atomic(path, json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)
                      + "\n")


class _Reader:
    """Typed reads from a validation file's JSON; a ValidationError names the file and key."""

    def __init__(self, path: Path):
        self.path = path

    def fail(self, key: str, text: str) -> ValidationError:
        return ValidationError(f"{self.path}: {key}: {text}")

    def get(self, obj: Mapping, key: str, where: str, kinds: tuple, optional: bool = False):
        name = f"{where}.{key}" if where else key
        if key not in obj:
            raise self.fail(name, "missing")
        value = obj[key]
        if value is None and optional:
            return None
        if isinstance(value, bool) or not isinstance(value, kinds):
            raise self.fail(name, f"{value!r} is not a {' or '.join(k.__name__ for k in kinds)}")
        return value

    def flag(self, obj: Mapping, key: str, where: str) -> bool:
        name = f"{where}.{key}" if where else key
        if key not in obj:
            raise self.fail(name, "missing")
        if not isinstance(obj[key], bool):
            raise self.fail(name, f"{obj[key]!r} is not true or false")
        return obj[key]

    def number(self, obj: Mapping, key: str, where: str) -> float | None:
        value = self.get(obj, key, where, (int, float), optional=True)
        return None if value is None else float(value)

    def choice(self, obj: Mapping, key: str, where: str, allowed: Sequence[str]) -> str:
        value = self.get(obj, key, where, (str,))
        if value not in allowed:
            name = f"{where}.{key}" if where else key
            raise self.fail(name, f"{value!r} is not one of {', '.join(allowed)}")
        return value

    def axis(self, obj: Mapping, where: str) -> AxisScore:
        return AxisScore(windows=self.get(obj, "windows", where, (int,)),
                         accel_error=self.number(obj, "accel_error", where),
                         error=self.number(obj, "error", where),
                         bias_pct=self.number(obj, "bias_pct", where),
                         grade=self.choice(obj, "grade", where, _GRADES),
                         note=self.get(obj, "note", where, (str,)),
                         in_sample=self.flag(obj, "in_sample", where))

    def scores(self, obj: Mapping, where: str) -> tuple[dict, dict]:
        """(axis -> AxisScore, regime -> axis -> AxisScore) from obj's axes and regimes."""
        def block(parent: Mapping, parent_path: str, key: str) -> dict:
            path = f"{parent_path}.{key}" if parent_path else key
            inner = self.get(parent, key, parent_path, (dict,))
            return {axis: self.axis(self.get(inner, axis, path, (dict,)), f"{path}.{axis}")
                    for axis in AXES}

        axes = block(obj, where, "axes")
        regimes_ = self.get(obj, "regimes", where, (dict,))
        regimes_path = f"{where}.regimes" if where else "regimes"
        regimes = {r: block(regimes_, regimes_path, r) for r in REGIMES}
        return axes, regimes


def read_validation(path: Path) -> Report:
    """Read a validation file. Raises ValidationError naming the file and the key (also for a
    file that cannot be read)."""
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, ValueError) as error:
        raise ValidationError(f"{path}: cannot read the validation file: {error}") from error
    if not isinstance(data, dict):
        raise ValidationError(f"{path}: not a validation file (no JSON object)")
    read = _Reader(path)
    kind = data.get("format")
    if kind != VALIDATION_FORMAT:
        raise read.fail("format", f"{kind!r}, not {VALIDATION_FORMAT!r}")
    version = data.get("version")
    if isinstance(version, bool) or version != VALIDATION_VERSION:
        raise read.fail("version", f"{version!r} is not supported (this engine reads version "
                                   f"{VALIDATION_VERSION})")
    axes, regimes = read.scores(data, "")
    logs = []
    for i, entry in enumerate(read.get(data, "logs", "", (list,))):
        where = f"logs[{i}]"
        if not isinstance(entry, dict):
            raise read.fail(where, "not an object")
        own_axes, own_regimes = read.scores(entry, where)
        log_item = {"log": read.get(entry, "log", where, (str,)),
                    "sha256": read.get(entry, "sha256", where, (str,)),
                    "scope": read.choice(entry, "scope", where, SCOPES),
                    "scope_note": read.get(entry, "scope_note", where, (str,)),
                    "scored_s": float(read.get(entry, "scored_s", where, (int, float))),
                    "axes": own_axes, "regimes": own_regimes}
        for opt in _LOG_OPTIONAL_KEYS:
            if opt in entry:
                if opt == "mode":
                    log_item[opt] = read.choice(entry, opt, where, VALIDATION_MODES)
                else:
                    log_item[opt] = entry[opt]
        logs.append(log_item)
    mode = (read.choice(data, "mode", "", VALIDATION_MODES)
            if "mode" in data else "conditional")
    return Report(model_sha256=read.get(data, "model_sha256", "", (str,)),
                  created=read.get(data, "created", "", (str,)),
                  engine_version=read.get(data, "engine_version", "", (str,)),
                  logs=logs, axes=axes, regimes=regimes,
                  scope=read.choice(data, "scope", "", ("holdout", "in_sample")),
                  mode=mode)
