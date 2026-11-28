"""The results file: the contract between the engine and every front end."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import Any

import numpy as np

from spectra_flight.engine.signals import Signal, parse_ref

SCHEMA_VERSION = 1
LEVELS = ("fail", "warning", "info", "pass")  # display order: failures first
JOBS = ("summary", "tuning", "crash", "commands", "drag", "model", "validation")
# what a panel's x axis is: log time, step lag, Hz, or airspeed in m/s
PANEL_X = ("time", "lag", "frequency", "airspeed")


@dataclass
class Finding:
    id: str  # stable, unique within a file, e.g. "tuning.rate.roll.tracking"
    job: str  # one of JOBS
    level: str  # one of LEVELS
    title: str
    detail: str = ""  # one plain sentence reading the measurement
    value: float | None = None
    unit: str = ""
    limit: float | None = None
    limit_kind: str | None = None  # "max" | "min" | None
    window: tuple[float, float] | None = None
    signals: list[str] = field(default_factory=list)  # signal references
    plot: str | None = None  # id of a PlotSpec
    # Catalogue measures this finding shows -> the factor from the measure's unit to `unit`
    # (100 for a fraction shown in %). A check on one of them sets `level`, `limit` and
    # `limit_kind`; `check` is then the name of the check that decided.
    measures: dict[str, float] = field(default_factory=dict)
    check: str | None = None


@dataclass
class PlotPanel:
    ylabel: str
    signals: list[str]  # signal references
    labels: list[str] = field(default_factory=list)  # same length as signals, or empty
    x: str = "time"  # one of PANEL_X; only "time" panels follow the timeline


@dataclass
class PlotSpec:
    id: str
    job: str
    title: str
    panels: list[PlotPanel]  # stacked, sharing the time axis
    window: tuple[float, float] | None = None


@dataclass
class Segment:
    kind: str  # "armed" | "in_air" | "mode" | "abnormal_end"
    name: str  # mode name for kind "mode", else same as kind
    t0: float
    t1: float


@dataclass
class Results:
    """The contents of a results file (JSON; see write_results).

    `log` holds `path`, `duration_s` and `start_time_utc`.

    `events` are the timeline entries, each a dict with the keys `t` (seconds from log start),
    `kind` ("event" | "mode" | "message") and `text`. A message event also has `level`. A run
    of the same message (same text and level, occurrences less than 60 s apart) is collapsed
    into one event at the first occurrence that also carries `count` (int, at least 2) and
    `t_last` (float, time of the last occurrence); a single message has neither key. These
    two keys are optional additions, so SCHEMA_VERSION stays 1. So are `checks`, `vehicle_file`,
    `proposals`, `proposal_notes`, `model`, `validation` and a finding's `measures` and
    `check`. A new job is not: an older engine's reader rejects a finding of job "model" (as it
    did "drag", and does "validation"), yet
    SCHEMA_VERSION stays 1, because the engine and the app ship together.

    NaN and infinity are written as null, so any float field can read back as None.
    """

    log: dict  # {"path", "duration_s", "start_time_utc"}
    vehicle: dict  # VehicleInfo as a dict
    segments: list[Segment]
    findings: list[Finding]
    plots: list[PlotSpec]
    measures: dict[str, float]  # the measure catalogue values
    summary: dict[str, dict]  # key -> {"label","value","unit"}; value is number or string
    not_applicable: list[dict]  # {"analyzer","reason"}
    events: list[dict] = field(default_factory=list)  # timeline entries, see the class docstring
    # {"file", "vehicle", "results": [{"name","measure","value","outcome","finding"}]}, see
    # engine/checks.py; None in a file written before checks existed.
    checks: dict | None = None
    # {"file", "vehicle", "mass_kg", "mass_source", "values"}, see vehicle_file.py;
    # None when no vehicle file or mass was given (and in a file written before it existed).
    vehicle_file: dict | None = None
    # Proposed autopilot parameters, name -> value ({} when none); None in a file written before
    # proposals existed.
    proposals: dict[str, float] | None = None
    # Sentences about the proposals, in order ([] when none); None in a file written before
    # they existed.
    proposal_notes: list[str] | None = None
    # The vehicle model's coefficients, key -> {"value", "interval", "grade", "source", "unit",
    # "note"} (see analyzers/model); None when the model job did not run (and in a file written
    # before it existed).
    model: dict[str, dict] | None = None
    # One log scored against a model file, {"model_sha256", "scope", "scope_note", "scored_s",
    # "spans", "trim", "trim_source", "axes": {axis: score}, "regimes": {regime: {axis:
    # score}}}, a score being {"windows", "accel_error", "error", "bias_pct", "grade", "note",
    # "in_sample"} (see analyzers/validation); None without a model file (and in a file written
    # before it existed).
    validation: dict | None = None
    # Crash investigation report: {"detected", "severity", "t_onset", "t_event", "window",
    # "triggers", "timeline", "suspects", "model_gap"} (see analyzers/crash); None when the
    # crash analyzer did not run (and in a file written before it existed).
    crash: dict | None = None
    derived_file: str | None = None  # file name beside the JSON
    schema_version: int = SCHEMA_VERSION
    engine_version: str = ""

    def worst_level(self) -> str:
        """The most severe finding level, "pass" when there are no findings."""
        present = {f.level for f in self.findings}
        for level in LEVELS:
            if level in present:
                return level
        return "pass"


def referenced_topics(results: Results) -> set[str]:
    """Names of the log topics that the findings' signals and the plots' panels refer to.

    Derived signals and malformed references are left out.
    """
    refs = [ref for f in results.findings for ref in f.signals]
    refs += [ref for plot in results.plots for panel in plot.panels for ref in panel.signals]
    topics = set()
    for ref in refs:
        try:
            kind, topic, _multi_id, _field = parse_ref(ref)
        except ValueError:
            continue
        if kind == "topic":
            topics.add(topic)
    return topics


def _clean(obj: Any) -> Any:
    """Make a structure JSON-safe: NaN and infinity become None, tuples become lists."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, np.floating):
        return _clean(float(obj))
    if isinstance(obj, np.integer):
        return int(obj)
    if isinstance(obj, dict):
        return {k: _clean(v) for k, v in obj.items()}
    if isinstance(obj, list | tuple):
        return [_clean(v) for v in obj]
    return obj


def _derived_path(json_path: Path) -> Path:
    return json_path.with_name(json_path.stem + ".derived.npz")


# In the .derived.npz: "<name>/y" per signal, "<name>/t" per distinct time vector, "__units__"
# (JSON, name -> unit) and "__time_of__" (JSON, name -> the name whose "/t" it shares; only for
# signals that share one). Many derived signals share their time vector (the attitude angles
# and errors, the step curves of a loop), which stored once each took most of the file. A file
# without "__time_of__" (written before it) holds "<name>/t" for every signal.
_TIME_OF = "__time_of__"


def _time_key(t: np.ndarray) -> tuple:
    return (t.dtype.str, t.shape, hashlib.sha1(np.ascontiguousarray(t).tobytes()).hexdigest())


def write_results(
    results: Results, json_path: str | Path, derived: dict[str, Signal] | None = None
) -> None:
    """Write the results JSON and, when derived signals are given, the .derived.npz beside it
    (a time vector several signals share identically is stored once)."""
    json_path = Path(json_path)
    if derived:
        npz_path = _derived_path(json_path)
        arrays: dict[str, np.ndarray] = {}
        units: dict[str, str] = {}
        time_of: dict[str, str] = {}
        owners: dict[tuple, list[str]] = {}  # time key -> names that stored that vector
        for name, sig in derived.items():
            t = np.asarray(sig.t)
            same = owners.setdefault(_time_key(t), [])
            owner = next((o for o in same if np.array_equal(arrays[f"{o}/t"], t)), None)
            if owner is None:
                arrays[f"{name}/t"] = t
                same.append(name)
            else:
                time_of[name] = owner
            arrays[f"{name}/y"] = np.asarray(sig.y)
            units[name] = sig.unit
        arrays["__units__"] = np.array([json.dumps(units)])
        if time_of:
            arrays[_TIME_OF] = np.array([json.dumps(time_of)])
        np.savez_compressed(npz_path, **arrays)
        results.derived_file = npz_path.name
    data = _clean(asdict(results))
    json_path.write_text(
        json.dumps(data, indent=2, allow_nan=False, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def _window(value: Any) -> tuple[float, float] | None:
    return None if value is None else (value[0], value[1])


def _check(kind: str, value: str, allowed: tuple[str, ...], where: str) -> None:
    if value not in allowed:
        raise ValueError(f"invalid {kind} {value!r} in {where}; expected one of {allowed}")


def _build(cls: type, data: Any) -> Any:
    """`cls(**data)` without the keys `cls` does not know.

    Optional additions keep SCHEMA_VERSION (see Results), so a file from a newer engine of the
    same schema may carry keys this version has never heard of.
    """
    known = {f.name for f in fields(cls)}
    return cls(**{k: v for k, v in data.items() if k in known})


def _build_panel(data: dict, plot_id: str) -> PlotPanel:
    _check("panel x", data.get("x", "time"), PANEL_X, f"plot {plot_id!r}")
    return _build(PlotPanel, data)


def read_results(json_path: str | Path) -> Results:
    """Read a results file.

    Unknown keys are ignored. Raises ValueError for a file that is not JSON, a newer schema,
    invalid job/level values, or a missing or ill-typed entry (the message names the file).
    """
    json_path = Path(json_path)
    data = json.loads(json_path.read_text(encoding="utf-8"))
    try:
        return _parse(data)
    except (TypeError, KeyError, AttributeError) as exc:
        raise ValueError(
            f"malformed results file {json_path}: {type(exc).__name__}: {exc}"
        ) from exc


def _parse(data: dict) -> Results:
    version = data.get("schema_version", 1)
    if version > SCHEMA_VERSION:
        raise ValueError(
            f"results file has schema version {version}, newer than the supported "
            f"version {SCHEMA_VERSION}; update spectra-flight"
        )
    for block in ("model", "validation", "crash"):
        if data.get(block) is not None and not isinstance(data[block], dict):
            raise TypeError(f"{block} must be a mapping, not {type(data[block]).__name__}")
    findings = []
    for f in data["findings"]:
        _check("level", f["level"], LEVELS, f"finding {f['id']!r}")
        _check("job", f["job"], JOBS, f"finding {f['id']!r}")
        findings.append(_build(Finding, {**f, "window": _window(f.get("window"))}))
    plots = []
    for p in data["plots"]:
        _check("job", p["job"], JOBS, f"plot {p['id']!r}")
        plots.append(
            _build(
                PlotSpec,
                {
                    **p,
                    "panels": [_build_panel(panel, p["id"]) for panel in p["panels"]],
                    "window": _window(p.get("window")),
                },
            )
        )
    return _build(
        Results,
        {
            **data,
            "segments": [_build(Segment, s) for s in data["segments"]],
            "findings": findings,
            "plots": plots,
        },
    )


def read_derived(json_path: str | Path) -> dict[str, Signal]:
    """Derived signals keyed by their "derived:<name>" reference; {} when there is none."""
    json_path = Path(json_path)
    data = json.loads(json_path.read_text(encoding="utf-8"))
    file_name = data.get("derived_file")
    if not file_name:
        return {}
    npz_path = json_path.with_name(file_name)
    if not npz_path.exists():
        return {}
    out: dict[str, Signal] = {}
    with np.load(npz_path, allow_pickle=False) as npz:
        units = json.loads(str(npz["__units__"][0]))
        time_of = json.loads(str(npz[_TIME_OF][0])) if _TIME_OF in npz.files else {}
        times: dict[str, np.ndarray] = {}  # one array per stored vector, shared by its users
        for name, unit in units.items():
            ref = f"derived:{name}"
            owner = time_of.get(name, name)
            if owner not in times:
                times[owner] = npz[f"{owner}/t"]
            out[ref] = Signal(ref, times[owner], npz[f"{name}/y"], unit)
    return out
