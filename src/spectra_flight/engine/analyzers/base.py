"""How an analyzer plugs in: its context, its output, and the runner that isolates failures."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING

from ..results import Finding, PlotSpec
from ..segments import FlightSegments
from ..signals import FlightLog, Signal
from ..vehicle import VehicleInfo

if TYPE_CHECKING:
    from ..checks import Check, CheckSet
    from ..model_file import ModelFile
    from ..vehicle_file import VehicleData


# How the multicopter model job fits (`analyze --fit`): every usable sample at the full rate, or
# a coarser fit of the most active part of a long flight, for a quick look.
FITS = ("accurate", "fast")


@dataclass
class AnalysisContext:
    log: FlightLog
    vehicle: VehicleInfo
    segments: FlightSegments
    # The spans a check's `when` selected, while the analyzers rerun for it; None otherwise.
    # `_common.air` returns them, and analyzers that pick their own spans keep to them.
    selection: list[tuple[float, float]] | None = None
    # What the vehicle data file (and --mass-kg) gave; None when neither was given.
    vehicle_data: VehicleData | None = None
    # The model file a validation scores the log against (analyze --model), the SHA-256 of
    # that file and of the log; None when not given.
    model: ModelFile | None = None
    model_sha256: str | None = None
    log_sha256: str | None = None
    fit: str = "accurate"  # one of FITS

    def __post_init__(self) -> None:
        if self.fit not in FITS:
            raise ValueError(f"fit must be one of {', '.join(FITS)}, not {self.fit!r}")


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
    # Autopilot parameter values the analyzer proposes, name -> value (the `proposals` of the
    # results file; the CLI prints them as `param set` lines).
    proposals: dict[str, float] = field(default_factory=dict)
    # Plain sentences about the proposals (where they come from, and each value that is not
    # simply the measured one); the CLI prints them as comment lines above the `param set` ones.
    proposal_notes: list[str] = field(default_factory=list)
    # The `model` block of the results file (coefficient -> its entry); None when no analyzer
    # gives one.
    model: dict[str, dict] | None = None
    # The `validation` block of the results file; None when no analyzer gives one.
    validation: dict | None = None
    # The `crash` block of the results file; None when no analyzer gives one.
    crash: dict | None = None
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
    """Add `part` to `into`; a repeated finding id, plot id, measure name or proposed parameter
    raises ValueError."""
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
    for name in part.proposals:
        if name in into.proposals:
            raise ValueError(f"duplicate proposed parameter {name!r}")
    for name in part.model or {}:
        if name in (into.model or {}):
            raise ValueError(f"duplicate model coefficient {name!r}")
    if part.validation is not None and into.validation is not None:
        raise ValueError("duplicate validation block")
    if part.crash is not None and into.crash is not None:
        raise ValueError("duplicate crash block")
    into.findings.extend(part.findings)
    into.plots.extend(part.plots)
    into.measures.update(part.measures)
    into.summary.update(part.summary)
    into.events.extend(part.events)
    into.derived.update(part.derived)
    into.proposals.update(part.proposals)
    into.proposal_notes.extend(part.proposal_notes)
    if part.model is not None:
        into.model = {**(into.model or {}), **part.model}
    if part.validation is not None:
        into.validation = part.validation
    if part.crash is not None:
        into.crash = part.crash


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
    if vehicle_class == "vtol":
        from .vtol import run_vtol_analyzers

        merged, not_applicable = run_vtol_analyzers(ctx, analyzers)
    else:
        for analyzer in analyzers:
            if (
                "*" not in analyzer.vehicle_classes
                and vehicle_class not in analyzer.vehicle_classes
            ):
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
            not_applicable.extend(
                {"analyzer": analyzer.name, "reason": r} for r in part.not_applicable
            )
    from ..checks import apply_checks, default_checks  # checks reads the analyzers' catalogue

    checks = default_checks(vehicle_class) if checks is None else checks
    merged.checks = apply_checks(checks, merged.findings, merged.measures)
    if any(check.when for check in checks.checks):
        _evaluate_selected(ctx, analyzers, checks, merged)
    return merged, not_applicable


def _why_missing(
    measure: str, owner: str | None, rerun: AnalyzerOutput, not_applicable: list[dict]
) -> str:
    """Why a rerun gave no value for `measure`: the analyzer's own reason, on the finding that
    shows the measure or in its not-applicable list (or its error)."""
    for finding in rerun.findings:
        if finding.value is None and measure in finding.measures and finding.detail:
            return finding.detail.rstrip(".")
    found = [r["reason"] for r in not_applicable if r["analyzer"] == owner]
    found += [f.detail for f in rerun.findings if f.id == f"engine.{owner}.error"]
    return "; ".join(found) if found else "the flight gave no value"


def _evaluate_selected(
    ctx: AnalysisContext, analyzers: Sequence[Analyzer], checks: CheckSet,
    merged: AnalyzerOutput,
) -> None:
    """Evaluate the checks with a `when` after the whole-flight ones: for each distinct
    selection, rerun the analyzers that publish the selected checks' measures on the selected
    spans, and give each check a finding of its own (appended to `merged.findings`) and its
    row in `merged.checks`. The rerun's findings, plots and other measures are discarded, so a
    whole-flight finding is never changed."""
    from .. import check_selection
    from ..checks import CheckSet, selected_check
    from . import catalogue

    known = catalogue()
    groups: dict[tuple, list[Check]] = {}
    for check in checks.checks:
        if check.when:
            groups.setdefault((check.when, known[check.measure][0].selection), []).append(check)
    carrier: dict[str, Finding] = {}
    for finding in merged.findings:
        for name in finding.measures:
            carrier.setdefault(name, finding)
    rows = {row["name"]: row for row in merged.checks["results"]}
    owner = {info.name: a.name for a in analyzers for info in a.measures}
    for a in analyzers:
        for info in a.measures:
            owner.setdefault(f"hover.{info.name}", a.name)
            owner.setdefault(f"cruise.{info.name}", a.name)
    taken = {f.id for f in merged.findings}

    for (when, kind), group in groups.items():
        missing = check_selection.missing_signal(when, ctx)
        spans = [] if missing else check_selection.selection_spans(when, ctx, kind)
        if not spans and not missing:
            missing = check_selection.unset_signal(when, ctx, kind)
        selected_s = sum(t1 - t0 for t0, t1 in spans)
        counted = [c for c in group if spans and selected_s >= c.min_duration_s]
        rerun, not_applicable = AnalyzerOutput(), []
        if counted:
            wanted = {c.measure for c in counted}
            needed = [
                a for a in analyzers
                if any(
                    info.name in wanted
                    or f"hover.{info.name}" in wanted
                    or f"cruise.{info.name}" in wanted
                    for info in a.measures
                )
            ]
            rerun, not_applicable = run_analyzers(
                replace(ctx, selection=spans), needed, checks=CheckSet(())
            )
        for check in group:
            value = None
            if not spans:
                reason = missing or "the flight never matched"
            elif selected_s < check.min_duration_s:
                reason = f"{selected_s:.1f} s selected, {check.min_duration_s:g} s needed"
            else:
                value = rerun.measures.get(check.measure)
                value = float(value) if value is not None and math.isfinite(value) else None
                reason = None if value is not None else _why_missing(
                    check.measure, owner.get(check.measure), rerun, not_applicable)
            finding, row = selected_check(check, spans, value, reason, carrier.get(check.measure))
            # Two names can share a slug, and a whole-flight check on a measure no finding
            # shows takes check.<slug of the measure>: number the later ids _2, _3, ...
            fid, n = finding.id, 2
            while fid in taken:
                fid, n = f"{finding.id}_{n}", n + 1
            finding.id = row["finding"] = fid
            taken.add(fid)
            merged.findings.append(finding)
            rows[check.name].update(row)
