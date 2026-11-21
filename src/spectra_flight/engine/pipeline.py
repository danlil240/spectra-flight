"""The pipeline: load a log, detect the vehicle, segment, run analyzers, write results."""

from __future__ import annotations

import re
from collections.abc import Callable, Sequence
from dataclasses import asdict, replace
from pathlib import Path

from spectra_flight import __version__

from . import segments as segments_module
from . import vehicle as vehicle_module
from .analyzers import ALL, required_topics
from .analyzers.base import AnalysisContext, Analyzer, run_analyzers
from .checks import CheckSet
from .reader import load_ulog
from .results import JOBS, LEVELS, Finding, Results, write_results
from .segments import segment_flight
from .signals import FlightLog, Signal
from .vehicle import detect_vehicle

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


def analyze_log(
    log: FlightLog, analyzers: Sequence[Analyzer] = ALL, checks: CheckSet | None = None
) -> tuple[Results, dict[str, Signal]]:
    """Run the whole engine on a loaded log; returns the results and the derived signals.
    `checks` set the findings' levels; None runs the built-in ones."""
    vehicle = detect_vehicle(log)
    flight = segment_flight(log)
    output, not_applicable = run_analyzers(
        AnalysisContext(log, vehicle, flight), analyzers, checks
    )

    findings = list(output.findings)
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
        engine_version=__version__,
    )
    return results, output.derived  # keyed by the name after "derived:", as write_results expects


def analyze(
    path: str | Path,
    out_dir: Path | None = None,
    analyzers: Sequence[Analyzer] = ALL,
    progress: Callable[[str, float], None] | None = None,
    checks: CheckSet | None = None,
) -> Path:
    """Analyze a ULog file and write `<stem>.results.json` (+ derived file); returns its path.
    `checks` set the findings' levels; None runs the built-in ones."""
    path = Path(path)

    def report(stage: str, fraction: float) -> None:
        if progress is not None:
            progress(stage, fraction)

    count = max(len(analyzers), 1)
    done = 0

    def tracked(analyzer: Analyzer) -> Analyzer:
        def run(ctx: AnalysisContext):
            nonlocal done
            report(analyzer.name, _LOAD_END + (_ANALYZE_END - _LOAD_END) * done / count)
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
    report("segment", _LOAD_END)
    results, derived = analyze_log(log, [tracked(a) for a in analyzers], checks)
    results.log["path"] = path.as_posix()

    report("write", _ANALYZE_END)
    target = Path(out_dir) if out_dir is not None else path.parent
    json_path = target / f"{path.stem}.results.json"
    write_results(results, json_path, derived)
    return json_path
