"""VTOL phase-scoped execution and output namespacing.

When `vehicle_class == "vtol"`, whole-flight analyzers run once on the full log while
multicopter analyzers run on the hover spans (`hover.*`) and fixed-wing analyzers run on the
cruise spans (`cruise.*`), with frame/actuator adapters applied cleanly at the context boundary.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import replace

from ...results import Finding, PlotPanel, PlotSpec
from ...segments import _intersect
from ...signals import Signal
from ...vehicle_file import VehicleData
from ..base import (
    AnalysisContext,
    Analyzer,
    AnalyzerOutput,
    MeasureInfo,
    NotApplicable,
    _merge,
)
from .frames import standard_hover_log, tailsitter_fw_log

HOVER_ANALYZERS: frozenset[str] = frozenset({
    "loop_tracking",
    "step_response",
    "oscillation",
    "limits",
    "noise",
    "configured_limits",
    "setpoint_response",
    "drag_fit",
    "power_curve",
    "vertical_drag",
    "vehicle_model",
})

CRUISE_ANALYZERS: frozenset[str] = frozenset({
    "loop_tracking",
    "step_response",
    "oscillation",
    "limits",
    "noise",
    "tecs_tuning",
    "configured_limits",
    "setpoint_response",
    "fixed_wing_drag",
    "fw_vehicle_model",
})


def _phase_finding_id(fid: str, job: str, phase: str) -> str:
    prefix = f"{job}."
    if fid.startswith(prefix):
        return f"{job}.{phase}.{fid[len(prefix):]}"
    return f"{phase}.{fid}"


def _rewrite_ref(
    ref: str,
    phase: str,
    raw_replacements: dict[str, tuple[str, Signal]],
    used_derived: dict[str, Signal],
) -> str:
    if ref.startswith("derived:"):
        return f"derived:{phase}.{ref[len('derived:'):]}"
    if ref in raw_replacements:
        dkey, sig = raw_replacements[ref]
        full_key = f"{phase}.{dkey}"
        full_ref = f"derived:{full_key}"
        if full_key not in used_derived:
            used_derived[full_key] = Signal(full_ref, sig.t, sig.y, sig.unit)
        return full_ref
    return ref


def prefix_output(
    part: AnalyzerOutput,
    phase: str,
    raw_replacements: dict[str, tuple[str, Signal]] | None = None,
) -> AnalyzerOutput:
    """Namespace every finding, plot, derived signal, measure, and not_applicable note with
    `phase` ('hover' or 'cruise')."""
    tag = f"[{phase.capitalize()}]"
    repls = raw_replacements or {}
    extra_derived: dict[str, Signal] = {}

    findings = [
        Finding(
            id=_phase_finding_id(f.id, f.job, phase),
            job=f.job,
            level=f.level,
            title=f"{tag} {f.title}",
            detail=f.detail,
            value=f.value,
            unit=f.unit,
            limit=f.limit,
            limit_kind=f.limit_kind,
            window=f.window,
            signals=[_rewrite_ref(r, phase, repls, extra_derived) for r in f.signals],
            plot=None if f.plot is None else f"{phase}.{f.plot}",
            measures={f"{phase}.{m}": scale for m, scale in f.measures.items()},
            check=f.check,
        )
        for f in part.findings
    ]
    plots = [
        PlotSpec(
            id=f"{phase}.{p.id}",
            job=p.job,
            title=f"{tag} {p.title}",
            panels=[
                PlotPanel(
                    ylabel=panel.ylabel,
                    signals=[
                        _rewrite_ref(r, phase, repls, extra_derived) for r in panel.signals
                    ],
                    labels=list(panel.labels),
                    x=panel.x,
                )
                for panel in p.panels
            ],
            window=p.window,
        )
        for p in part.plots
    ]
    derived = {
        f"{phase}.{k}": Signal(f"derived:{phase}.{k}", s.t, s.y, s.unit)
        for k, s in part.derived.items()
    }
    derived.update(extra_derived)
    measures = {f"{phase}.{m}": v for m, v in part.measures.items()}
    not_app = [f"{tag} {r}" for r in part.not_applicable]

    model_block = (
        {f"{phase}.{k}": v for k, v in part.model.items()}
        if part.model is not None
        else None
    )

    return AnalyzerOutput(
        findings=findings,
        plots=plots,
        measures=measures,
        summary=dict(part.summary),
        events=list(part.events),
        derived=derived,
        not_applicable=not_app,
        proposals=dict(part.proposals),
        proposal_notes=list(part.proposal_notes),
        model=model_block,
        validation=part.validation,
        crash=part.crash,
    )


def _run_one(
    analyzer: Analyzer, ctx: AnalysisContext, merged: AnalyzerOutput, not_applicable: list[dict],
    phase: str | None = None,
    raw_replacements: dict[str, tuple[str, Signal]] | None = None,
) -> None:
    try:
        part = analyzer.run(ctx)
    except NotApplicable as exc:
        reason = f"[{phase.capitalize()}] {exc}" if phase else str(exc)
        not_applicable.append({"analyzer": analyzer.name, "reason": reason})
        return
    except Exception as exc:  # one broken analyzer must not cost the rest
        fid = f"engine.{phase}.{analyzer.name}.error" if phase else f"engine.{analyzer.name}.error"
        title = (
            f"[{phase.capitalize()}] Analyzer {analyzer.name} failed"
            if phase else f"Analyzer {analyzer.name} failed"
        )
        part = AnalyzerOutput(findings=[Finding(
            id=fid,
            job=analyzer.job,
            level="warning",
            title=title,
            detail=f"{type(exc).__name__}: {exc}",
        )])
        _merge(merged, part)
        return
    if phase is not None:
        part = prefix_output(part, phase, raw_replacements)
    _merge(merged, part)
    not_applicable.extend({"analyzer": analyzer.name, "reason": r} for r in part.not_applicable)


def _cruise_vehicle_data(vd: VehicleData | None) -> VehicleData | None:
    """Strip hover lift-rotor thrust_curve so it never leaks into fixed-wing cruise drag."""
    if vd is None or not vd.thrust_curve:
        return vd
    sources = {k: v for k, v in vd.field_sources.items() if k != "thrust_curve"}
    return replace(vd, thrust_curve=(), field_sources=sources)


def run_vtol_analyzers(
    ctx: AnalysisContext, analyzers: Sequence[Analyzer]
) -> tuple[AnalyzerOutput, list[dict]]:
    """Run whole-flight, hover (multicopter), and cruise (fixed-wing) passes on a VTOL log."""
    merged = AnalyzerOutput()
    not_applicable: list[dict] = []

    hover_spans = ctx.segments.phase_spans("hover")
    cruise_spans = ctx.segments.phase_spans("cruise")
    if ctx.selection is not None:
        hover_spans = _intersect(hover_spans, ctx.selection)
        cruise_spans = _intersect(cruise_spans, ctx.selection)

    hover_list = [a for a in analyzers if a.name in HOVER_ANALYZERS]
    cruise_list = [a for a in analyzers if a.name in CRUISE_ANALYZERS]
    vtol_type = ctx.vehicle.vtol_type

    # 1. Whole-flight analyzers that natively support "*" or "vtol".
    for analyzer in analyzers:
        if "*" in analyzer.vehicle_classes or "vtol" in analyzer.vehicle_classes:
            _run_one(analyzer, ctx, merged, not_applicable)
        elif analyzer.name not in HOVER_ANALYZERS and analyzer.name not in CRUISE_ANALYZERS:
            not_applicable.append({
                "analyzer": analyzer.name,
                "reason": "does not apply to a vtol vehicle "
                f"(applies to: {', '.join(analyzer.vehicle_classes)})",
            })

    # 2. Hover pass (multicopter analyzers on hover spans).
    if hover_list:
        if hover_spans:
            hover_log = (
                standard_hover_log(ctx.log, hover_spans, ctx.segments.phase_spans("cruise"))
                if vtol_type == "standard"
                else ctx.log
            )
            ctx_hover = replace(
                ctx,
                log=hover_log,
                vehicle=replace(ctx.vehicle, vehicle_class="multicopter"),
                selection=hover_spans,
            )
            for analyzer in hover_list:
                _run_one(analyzer, ctx_hover, merged, not_applicable, phase="hover")
        elif ctx.selection is None:
            not_applicable.append({
                "analyzer": "vtol_hover",
                "reason": "the flight had no hover (multicopter) phase",
            })

    # 3. Cruise pass (fixed-wing analyzers on cruise spans; tailsitter rotated into FW frame).
    if cruise_list:
        if cruise_spans:
            if vtol_type == "tailsitter":
                cruise_log, repls = tailsitter_fw_log(ctx.log)
            else:
                cruise_log, repls = ctx.log, {}
            ctx_cruise = replace(
                ctx,
                log=cruise_log,
                vehicle=replace(ctx.vehicle, vehicle_class="fixed_wing"),
                selection=cruise_spans,
                vehicle_data=_cruise_vehicle_data(ctx.vehicle_data),
            )
            for analyzer in cruise_list:
                _run_one(
                    analyzer, ctx_cruise, merged, not_applicable,
                    phase="cruise", raw_replacements=repls,
                )
        elif ctx.selection is None:
            not_applicable.append({
                "analyzer": "vtol_cruise",
                "reason": "the flight had no cruise (fixed-wing) phase",
            })

    return merged, not_applicable


def vtol_phase_measures(analyzers: Sequence[Analyzer]) -> list[tuple[MeasureInfo, str]]:
    """Catalogue entries for `hover.<measure>` and `cruise.<measure>` derived from the phase
    analyzers present in `analyzers`."""
    out: list[tuple[MeasureInfo, str]] = []
    seen: set[str] = set()
    for phase, allowed, label in (
        ("hover", HOVER_ANALYZERS, "VTOL hover"),
        ("cruise", CRUISE_ANALYZERS, "VTOL cruise"),
    ):
        for analyzer in analyzers:
            if analyzer.name not in allowed:
                continue
            for info in analyzer.measures:
                name = f"{phase}.{info.name}"
                if name in seen:
                    continue
                seen.add(name)
                out.append((
                    MeasureInfo(
                        name=name,
                        unit=info.unit,
                        description=f"[{label}] {info.description}",
                        selection=info.selection,
                    ),
                    analyzer.job,
                ))
    return out
