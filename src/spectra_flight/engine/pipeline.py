"""The pipeline: load a log, detect the vehicle, segment, run analyzers, write results."""

from __future__ import annotations

import re
from collections.abc import Callable, Sequence
from dataclasses import asdict, replace
from pathlib import Path

from spectra_flight import __version__

from . import segments as segments_module
from . import vehicle as vehicle_module
from .analyzers import ALL, WITH_MODEL, required_topics
from .analyzers.base import AnalysisContext, Analyzer, run_analyzers
from .checks import CheckSet
from .model_file import ModelFile, file_sha256
from .reader import load_ulog
from .results import JOBS, LEVELS, Finding, Results, write_results
from .segments import segment_flight
from .signals import FlightLog, Signal
from .vehicle import detect_vehicle
from .vehicle_file import VehicleData, as_results_block

MIN_FIRMWARE = (1, 14)  # PX4 1.14 and later (global constraints)
_VERSION = re.compile(r"v?(\d+)\.(\d+)")

# Share of the progress bar each stage takes: loading dominates on a large log.
_LOAD_END = 0.6
_ANALYZE_END = 0.95


class InputError(ValueError):
    """The log file cannot be used (not a readable ULog); a problem with the input, not a bug."""


def _firmware_finding(firmware: str) -> Finding | None:
    match = _VERSION.match(firmware or "")
    if match is None or (int(match[1]), int(match[2])) >= MIN_FIRMWARE:
        return None
    return Finding(
        id="engine.firmware.unsupported",
        job="summary",
        level="warning",
        title="Firmware version not supported",
        detail=f"This log was recorded with {firmware}; spectra-flight supports PX4 "
        f"{MIN_FIRMWARE[0]}.{MIN_FIRMWARE[1]} and later, so some results may be missing or wrong.",
    )


def _unknown_vehicle_finding() -> Finding:
    return Finding(
        id="engine.vehicle.unknown",
        job="summary",
        level="info",
        title="Vehicle class not recognised",
        detail="The log does not say what kind of vehicle flew, so vehicle-specific "
        "analyses were skipped.",
    )


def _vehicle_file_findings(
    data: VehicleData, vehicle: vehicle_module.VehicleInfo, checks: CheckSet | None
) -> list[Finding]:
    """Warnings for a vehicle file that does not fit the log or the check set."""
    found = []
    known = vehicle.vehicle_class
    if data.type and data.type != "unknown" and known != "unknown" and data.type != known:
        found.append(Finding(
            id="summary.vehicle_file.type",
            job="summary",
            level="warning",
            title="Vehicle file does not match the log",
            detail=f"The vehicle file says {data.type}, the log says {known}; "
            "its mass and areas may belong to another vehicle.",
        ))
    if checks is not None and checks.vehicle and data.vehicle and checks.vehicle != data.vehicle:
        found.append(Finding(
            id="summary.vehicle_file.name",
            job="summary",
            level="warning",
            title="Vehicle file and check file name different vehicles",
            detail=f"The check file is for {checks.vehicle!r}, the vehicle file for "
            f"{data.vehicle!r}.",
        ))
    return found


def build_context(
    log: FlightLog,
    vehicle_data: VehicleData | None = None,
    model: ModelFile | None = None,
    model_sha256: str | None = None,
    log_sha256: str | None = None,
    fit: str = "accurate",
) -> AnalysisContext:
    """The analyzers' context for a loaded log: the vehicle detected, the flight segmented,
    what the vehicle file (and --mass-kg) gave, and the model file to score the log against
    with its and the log's SHA-256. `fit`: how the model job fits (base.FITS)."""
    return AnalysisContext(log, detect_vehicle(log), segment_flight(log),
                           vehicle_data=vehicle_data, model=model, model_sha256=model_sha256,
                           log_sha256=log_sha256, fit=fit)


def _with_model(analyzers: Sequence[Analyzer], model: ModelFile | None) -> Sequence[Analyzer]:
    """With a model file, ALL becomes WITH_MODEL (the validation job appended); any other list
    runs as given."""
    return WITH_MODEL if model is not None and analyzers is ALL else analyzers


def _sha256_on_disk(log: FlightLog) -> str | None:
    """The SHA-256 of the log's file, or None when it has none that can be read."""
    if log.path is None:
        return None
    try:
        return file_sha256(Path(log.path)) if Path(log.path).is_file() else None
    except OSError:
        return None


def analyze_log(
    log: FlightLog,
    analyzers: Sequence[Analyzer] = ALL,
    checks: CheckSet | None = None,
    vehicle_data: VehicleData | None = None,
    model: ModelFile | None = None,
    model_sha256: str | None = None,
    log_sha256: str | None = None,
    fit: str = "accurate",
) -> tuple[Results, dict[str, Signal]]:
    """Run the whole engine on a loaded log; returns the results and the derived signals.
    `checks` set the findings' levels; None runs the built-in ones. `vehicle_data` is what the
    vehicle file gave, for the analyzers that need mass or areas. `model` is a model file to
    score the log against (the validation job, appended when `analyzers` is ALL), with its
    SHA-256 and the log's (None: taken from the log's file when it has one on disk; else the
    score says the log could not be matched to the model's flights). `fit` "fast" makes the
    model job's fit coarser and quicker (base.FITS)."""
    if model is not None and log_sha256 is None:
        log_sha256 = _sha256_on_disk(log)
    ctx = build_context(log, vehicle_data, model, model_sha256, log_sha256, fit)
    vehicle, flight = ctx.vehicle, ctx.segments
    output, not_applicable = run_analyzers(ctx, _with_model(analyzers, model), checks)

    findings = list(output.findings)
    if vehicle_data is not None:
        findings.extend(_vehicle_file_findings(vehicle_data, vehicle, checks))
    extra = _firmware_finding(vehicle.firmware)
    if extra is not None:
        findings.append(extra)
    if vehicle.vehicle_class == "unknown":
        findings.append(_unknown_vehicle_finding())
    findings.sort(key=lambda f: (JOBS.index(f.job), LEVELS.index(f.level), f.id))

    results = Results(
        log={
            "path": log.path.as_posix() if log.path is not None else "",
            "duration_s": log.duration_s,
            "start_time_utc": log.start_time_utc,
        },
        vehicle=asdict(vehicle),
        segments=flight.all(),
        findings=findings,
        plots=output.plots,
        measures=output.measures,
        summary=output.summary,
        not_applicable=not_applicable,
        events=sorted(output.events, key=lambda e: e["t"]),
        checks=output.checks,
        vehicle_file=None if vehicle_data is None else as_results_block(vehicle_data),
        proposals=dict(output.proposals),
        proposal_notes=list(output.proposal_notes),
        model=output.model,
        validation=output.validation,
        crash=output.crash,
        engine_version=__version__,
    )
    return results, output.derived  # keyed by the name after "derived:", as write_results expects


def analyze(
    path: str | Path,
    out_dir: Path | None = None,
    analyzers: Sequence[Analyzer] = ALL,
    progress: Callable[[str, float], None] | None = None,
    checks: CheckSet | None = None,
    vehicle_data: VehicleData | None = None,
    model: ModelFile | None = None,
    model_sha256: str | None = None,
    fit: str = "accurate",
) -> Path:
    """Analyze a ULog file and write `<stem>.results.json` (+ derived file); returns its path.
    `checks` set the findings' levels; None runs the built-in ones; `vehicle_data` is the
    vehicle file's content; `model` a model file to score the log against (the validation job,
    appended when `analyzers` is ALL), with its SHA-256; the log's is taken here. `fit` "fast"
    makes the model job's fit coarser and quicker (base.FITS)."""
    path = Path(path)
    analyzers = _with_model(analyzers, model)

    def report(stage: str, fraction: float) -> None:
        if progress is not None:
            progress(stage, fraction)

    count = max(len(analyzers), 1)
    done = 0

    def tracked(analyzer: Analyzer) -> Analyzer:
        def run(ctx: AnalysisContext):
            nonlocal done
            frac = min(done / count, 1.0)
            report(analyzer.name, _LOAD_END + (_ANALYZE_END - _LOAD_END) * frac)
            done += 1
            return analyzer.run(ctx)

        return replace(analyzer, run=run)

    report("load", 0.0)
    topics = required_topics(analyzers)
    topics |= vehicle_module.REQUIRED_TOPICS | segments_module.REQUIRED_TOPICS
    try:
        log = load_ulog(path, topics)
    except ValueError as exc:
        raise InputError(str(exc)) from exc
    log_sha256 = file_sha256(path) if model is not None else None
    report("segment", _LOAD_END)
    results, derived = analyze_log(log, [tracked(a) for a in analyzers], checks, vehicle_data,
                                   model, model_sha256, log_sha256, fit)
    results.log["path"] = path.as_posix()

    report("write", _ANALYZE_END)
    target = Path(out_dir) if out_dir is not None else path.parent
    json_path = target / f"{path.stem}.results.json"
    write_results(results, json_path, derived)
    return json_path
