"""Exporting a model file to a simulator (docs/design/2026-11-25-validation-export-multicopter.md,
"Export").

This module holds the dataclasses the exporters share and the error they raise, the registry of
exporters (this package's own and those other packages register under the entry-point group
`spectra_flight.exporters`) and `write_export`, which runs one and writes its files with the
manifest. It imports none of the exporters (`physical`, `curve`, `sih` and `gazebo`): they
import these classes from here, and a built-in target is loaded when it is first called, not
when it is listed.
"""

from __future__ import annotations

import datetime as _dt
import importlib
import json
from collections.abc import Callable
from dataclasses import dataclass
from importlib.metadata import entry_points
from pathlib import Path, PurePosixPath

from spectra_flight import __version__

from ..formatting import sig6
from ..model_file import ModelFile, file_sha256, write_text_atomic
from ..validation_file import ValidationError, read_validation, validation_path

EXPORT_FORMAT, EXPORT_VERSION = "spectra-flight-export", 2
_VERSION_1_FILES = ("vehicle.params",)  # a version 1 manifest lists no files: SIH wrote this one
ENTRY_POINT_GROUP = "spectra_flight.exporters"
_BUILTIN = {"sih": "spectra_flight.engine.export.sih:export",
            "gazebo": "spectra_flight.engine.export.gazebo:export",
            "matlab": "spectra_flight.engine.export.matlab:export"}
_RESERVED = ("manifest.json", "MANIFEST.md")
NOT_VALIDATED = "not validated: no hold-out score for this model"


class ExportError(ValueError):
    """The model cannot be exported; the message names the coefficient (or the reason)."""


@dataclass(frozen=True)
class Exported:
    """One number that went out, and where it came from."""

    name: str
    value: float
    unit: str
    source: str  # the coefficient(s) it came from, e.g. "thrust_per_kg, mass"
    grade: str  # the worst grade among them (A, B, C, none); "n/a" for given values


@dataclass(frozen=True)
class Note:
    """A value that was assumed, or a quality the reader should know of."""

    what: str  # "mass", "per-axis damping", ...
    text: str  # one sentence: what was taken or lost, with its size


@dataclass(frozen=True)
class ExportOptions:
    mass_kg: float | None = None
    thr_mdl_fac: float | None = None  # the vehicle's flown THR_MDL_FAC, when given
    name: str | None = None  # the exported vehicle's name; default the model's
    vtol_model: str = "blended"  # "blended" (scalar blend) or "component" (strip + slipstream)


@dataclass(frozen=True)
class Export:
    target_version: str  # "PX4 v1.15.4 SIH"
    files: dict[str, str]  # relative POSIX path -> text
    values: list[Exported]
    assumed: list[Note]
    dropped: list[Note]


Exporter = Callable[[ModelFile, ExportOptions], Export]


def _lazy(name: str, spec: str) -> Exporter:
    """A built-in exporter that imports its module on the first call ("module:function"). The
    module is spectra-flight's own, so one that fails to load is a bug: RuntimeError (the CLI's
    internal error, exit 3), not ExportError."""
    module, _, attribute = spec.partition(":")

    def call(model: ModelFile, options: ExportOptions) -> Export:
        try:
            function = getattr(importlib.import_module(module), attribute)
        except Exception as error:  # a module that is missing, or that fails as it loads
            raise RuntimeError(f"the built-in exporter {name!r} could not be loaded: "
                               f"{type(error).__name__}: {error}") from error
        return function(model, options)

    return call


def _lazy_point(point) -> Exporter:
    """A plug-in's exporter that loads its entry point on the first call; one that cannot load
    is an ExportError (exit 2: the package installed is what cannot be used)."""

    def call(model: ModelFile, options: ExportOptions) -> Export:
        try:
            function = point.load()
        except Exception as error:
            raise _not_loaded(point.name, error) from error
        return function(model, options)

    return call


def _not_loaded(name: str, error: Exception) -> ExportError:
    return ExportError(f"the exporter {name!r} could not be loaded: "
                       f"{type(error).__name__}: {error}")


def exporters() -> dict[str, Exporter]:
    """The registered exporters by name: this package's own, then those of the entry-point
    group (one of them cannot take a built-in's name). None is imported until it is called."""
    found: dict[str, Exporter] = {name: _lazy(name, spec) for name, spec in _BUILTIN.items()}
    for point in entry_points(group=ENTRY_POINT_GROUP):
        if point.name not in found:
            found[point.name] = _lazy_point(point)
    return found


def _sig(value: float | None) -> float | None:
    """A number at 6 significant figures (None stays None)."""
    if value is None:
        return None
    try:
        return sig6(value)
    except ValueError:
        raise ExportError(
            f"{value} cannot be written to the manifest: not a finite number") from None


def validation_block(model_path: Path, model_sha256: str) -> tuple[dict | None, str | None]:
    """(the validation summary for the manifest, None) when the model's validation file is beside
    it, reads and names this model; else (None, the line that says it is not validated, and why).
    A file that cannot be used never stops an export."""
    path = validation_path(model_path)
    if not path.exists():
        return None, NOT_VALIDATED
    try:
        report = read_validation(path)
    except ValidationError:
        return None, f"{NOT_VALIDATED}: the validation file could not be read"
    if report.model_sha256 != model_sha256:
        return None, f"{NOT_VALIDATED}: the validation file is of another model"
    axes = {axis: {"grade": s.grade, "error": _sig(s.error), "bias_pct": _sig(s.bias_pct),
                   "windows": int(s.windows), "note": s.note, "in_sample": bool(s.in_sample)}
            for axis, s in report.axes.items()}
    return {"scope": report.scope, "axes": axes}, None


def _notes(notes: list[Note]) -> list[dict]:
    return [{"what": n.what, "text": n.text} for n in notes]


def _check_out(out_dir: Path) -> list[str]:
    """The folder must not exist, be empty, or hold a previous export (its manifest.json).
    Returns the files that export wrote, as its manifest lists them."""
    if not out_dir.exists():
        return []
    if not out_dir.is_dir():
        raise ExportError(f"--out {out_dir} is not a folder")
    if not any(out_dir.iterdir()):
        return []
    try:
        previous = json.loads((out_dir / "manifest.json").read_text(encoding="utf-8"))
        ours = isinstance(previous, dict) and previous.get("format") == EXPORT_FORMAT
    except (OSError, ValueError):
        ours = False
    if not ours:
        raise ExportError(f"--out {out_dir} is not empty and holds no earlier export (no "
                          f"manifest.json of format {EXPORT_FORMAT}): choose another folder")
    files = previous.get("files", _VERSION_1_FILES if previous.get("version") == 1 else [])
    return [f for f in files if isinstance(f, str)] if isinstance(files, (list, tuple)) else []


def _remove_stale(out_dir: Path, listed: list[str], written: dict[str, str]) -> None:
    """Delete the files a previous manifest lists that this export did not write (and the
    folders that leaves empty); nothing else in the folder is touched."""
    for name in listed:
        if name in written:
            continue
        try:
            _check_files({name: ""})
        except ExportError:
            continue  # a manifest that names a path outside the folder is not obeyed
        path = out_dir / PurePosixPath(name)
        try:
            path.unlink()
        except OSError:
            continue  # already gone, or not a file
        for folder in path.parents:
            if folder == out_dir:
                break
            try:
                folder.rmdir()  # only an empty folder goes
            except OSError:
                break


def _check_files(files: dict[str, str]) -> None:
    for name in files:
        path = PurePosixPath(name)
        # ":" is refused too: on Windows "C:x" is relative to that drive's current folder
        if (not path.parts or path.is_absolute() or ".." in path.parts or "\\" in name
                or ":" in name or name in _RESERVED):
            raise ExportError(f"the exporter named a file that cannot be written: {name}")


def _md_number(value: float | None) -> str:
    return "-" if value is None else f"{value:.6g}"


def _manifest_md(manifest: dict, validation_line: str | None) -> str:
    """The manifest as headed lists: the same content as manifest.json."""
    lines = ["# Export manifest", "",
             f"- Model: {manifest['model']} (sha256 {manifest['model_sha256']})",
             f"- Target: {manifest['target']} ({manifest['target_version']})",
             f"- Created: {manifest['created']} by spectra-flight {manifest['engine_version']}",
             "", "## Values", ""]
    lines += [f"- {v['name']}: {_md_number(v['value'])} {v['unit']}".rstrip()
              + f" (from {v['source']}; grade {v['grade']})"
              for v in manifest["values"]] or ["- none"]
    for title, key in (("Assumed", "assumed"), ("Dropped", "dropped")):
        lines += ["", f"## {title}", ""]
        lines += [f"- {n['what']}: {n['text']}" for n in manifest[key]] or ["- none"]
    lines += ["", "## Validation", ""]
    validation = manifest["validation"]
    if validation is None:
        lines.append(validation_line or NOT_VALIDATED)
    else:
        lines += [f"Scope: {validation['scope']}", ""]
        for axis, s in validation["axes"].items():
            parts = [f"grade {s['grade']}"]  # a value that is not there is left out
            if s["error"] is not None:
                parts.append(f"error {_md_number(s['error'])}")
            if s["bias_pct"] is not None:
                parts.append(f"bias {_md_number(s['bias_pct'])} %")
            parts.append(f"{s['windows']} windows")
            text = f"- {axis}: {', '.join(parts)}"
            if s["in_sample"]:
                text += ", in-sample"
            if s["note"]:
                text += f" ({s['note']})"
            lines.append(text)
    return "\n".join(lines) + "\n"


def write_export(model: ModelFile, model_path: Path, target: str, options: ExportOptions,
                 out_dir: Path) -> Export:
    """Run the exporter `target` and write its files, `manifest.json` and `MANIFEST.md` to
    out_dir. Raises ExportError (the folder is not an earlier export's, the target is not
    registered, the exporter refuses the model). The files are written only after the exporter
    returned, so an export that fails leaves the folder as it was. The files a previous export
    of the folder listed that this one does not write are removed."""
    model_path, out_dir = Path(model_path), Path(out_dir)
    registered = exporters()
    if target not in registered:
        raise ExportError(f"no exporter named {target!r}; registered: "
                          f"{', '.join(sorted(registered)) or 'none'}")
    previous_files = _check_out(out_dir)
    result = registered[target](model, options)
    _check_files(result.files)
    sha = file_sha256(model_path)
    validation, validation_line = validation_block(model_path, sha)
    manifest = {
        "format": EXPORT_FORMAT, "version": EXPORT_VERSION,
        "created": _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "engine_version": __version__, "model": model_path.name, "model_sha256": sha,
        "target": target, "target_version": result.target_version,
        "values": [{"name": v.name, "value": _sig(v.value), "unit": v.unit, "source": v.source,
                    "grade": v.grade} for v in result.values],
        "assumed": _notes(result.assumed), "dropped": _notes(result.dropped),
        "validation": validation, "files": sorted(result.files),
    }
    manifest_json = json.dumps(manifest, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    manifest_md = _manifest_md(manifest, validation_line)
    out_dir.mkdir(parents=True, exist_ok=True)
    for name, text in result.files.items():
        path = out_dir / PurePosixPath(name)
        path.parent.mkdir(parents=True, exist_ok=True)
        write_text_atomic(path, text)
    write_text_atomic(out_dir / "manifest.json", manifest_json)
    write_text_atomic(out_dir / "MANIFEST.md", manifest_md)
    _remove_stale(out_dir, previous_files, result.files)
    return result
