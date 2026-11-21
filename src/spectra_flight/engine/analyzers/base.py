"""How an analyzer plugs in: its context, its output, and the runner that isolates failures."""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from ..results import Finding, PlotSpec
from ..segments import FlightSegments
from ..signals import FlightLog, Signal
from ..vehicle import VehicleInfo

if TYPE_CHECKING:
    from ..checks import CheckSet


@dataclass
class AnalysisContext:
    log: FlightLog
    vehicle: VehicleInfo
    segments: FlightSegments


@dataclass
class AnalyzerOutput:
    findings: list[Finding] = field(default_factory=list)
    plots: list[PlotSpec] = field(default_factory=list)
    measures: dict[str, float] = field(default_factory=dict)
    summary: dict[str, dict] = field(default_factory=dict)
    events: list[dict] = field(default_factory=list)
    derived: dict[str, Signal] = field(default_factory=dict)  # key is the name after "derived:"
    # Reasons a part of the analyzer could not run (one axis, say) while the rest did.
    not_applicable: list[str] = field(default_factory=list)
    # The `checks` block of the results file; set by run_analyzers, not by an analyzer.
    checks: dict | None = None


# What a check's `when` may select for a measure: "flight" nothing (a whole-flight number),
# "mode" stretches of the air time, "sample" also conditions on signal samples, "event" stretches
# of the whole log (counts of things that happen at an instant, on the ground too).
SELECTIONS = ("flight", "mode", "sample", "event")


@dataclass(frozen=True)
class MeasureInfo:
    """One entry of the measure catalogue: a number an analyzer may publish and a check may
    name. `unit` is the unit of the stored value ("fraction" for a share of 1); `selection`
    is what a check's `when` may select (one of SELECTIONS)."""

    name: str
    unit: str
    description: str
    selection: str = "mode"


class NotApplicable(Exception):
    """Raised by an analyzer that cannot run on this log; the message is the reason."""


@dataclass(frozen=True)
class Analyzer:
    name: str
    job: str
    vehicle_classes: tuple[str, ...]  # ("*",) for all
    canonicals: tuple[str, ...]  # canonical signals it may read (drives filtered loading)
    run: Callable[[AnalysisContext], AnalyzerOutput]
    measures: tuple[MeasureInfo, ...] = ()  # every measure `run` may publish (the catalogue)


def _merge(into: AnalyzerOutput, part: AnalyzerOutput) -> None:
    """Add `part` to `into`; a repeated finding id, plot id or measure name raises ValueError."""
    known_findings = {f.id for f in into.findings}
    known_plots = {p.id for p in into.plots}
    for finding in part.findings:
        if finding.id in known_findings:
            raise ValueError(f"duplicate finding id {finding.id!r}")
        known_findings.add(finding.id)
    for plot in part.plots:
        if plot.id in known_plots:
            raise ValueError(f"duplicate plot id {plot.id!r}")
        known_plots.add(plot.id)
    for name in part.measures:
        if name in into.measures:
            raise ValueError(f"duplicate measure {name!r}")
    into.findings.extend(part.findings)
    into.plots.extend(part.plots)
    into.measures.update(part.measures)
    into.summary.update(part.summary)
    into.events.extend(part.events)
    into.derived.update(part.derived)


def run_analyzers(
    ctx: AnalysisContext, analyzers: Sequence[Analyzer], checks: CheckSet | None = None
) -> tuple[AnalyzerOutput, list[dict]]:
    """Run every analyzer that applies to the vehicle class, merge what they produce and apply
    the checks (the built-in ones when `checks` is None), which set the findings' levels.

    Returns the merged output and the not-applicable list ({"analyzer", "reason"}), which also
    holds the reasons in each output's `not_applicable` (parts that could not run). An analyzer
    that raises anything but NotApplicable becomes one warning finding, so it never costs the
    other analyzers' results.
    """
    merged = AnalyzerOutput()
    not_applicable: list[dict] = []
    vehicle_class = ctx.vehicle.vehicle_class
    for analyzer in analyzers:
        if "*" not in analyzer.vehicle_classes and vehicle_class not in analyzer.vehicle_classes:
            not_applicable.append({
                "analyzer": analyzer.name,
                "reason": f"does not apply to a {vehicle_class} vehicle "
                f"(applies to: {', '.join(analyzer.vehicle_classes)})",
            })
            continue
        try:
            part = analyzer.run(ctx)
        except NotApplicable as exc:
            not_applicable.append({"analyzer": analyzer.name, "reason": str(exc)})
            continue
        except Exception as exc:  # one broken analyzer must not cost the rest
            part = AnalyzerOutput(findings=[Finding(
                id=f"engine.{analyzer.name}.error",
                job=analyzer.job,
                level="warning",
                title=f"Analyzer {analyzer.name} failed",
                detail=f"{type(exc).__name__}: {exc}",
            )])
        _merge(merged, part)
        not_applicable.extend({"analyzer": analyzer.name, "reason": r} for r in part.not_applicable)
    from ..checks import apply_checks, default_checks  # checks reads the analyzers' catalogue

    merged.checks = apply_checks(
        default_checks() if checks is None else checks, merged.findings, merged.measures
    )
    return merged, not_applicable
