"""How well each control loop follows its setpoint in flight: RMS error and the worst window.

One finding per loop and axis (LOOPS). The delay from setpoint to response is the
step-response analyzer's (step.py)."""

from __future__ import annotations

import math

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, labels
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from .loops import (
    LOOPS,
    Loop,
    evidence_spans,
    hull,
    loop_signals,
    no_setpoint_in_flight,
    split_spans,
)

# Loops with an allowed tracking error: max(absolute, relative * setpoint RMS), so a flight
# that commands more is allowed more (task brief: 0.15 rad/s and 25 % for the rate loop). The
# RMS error over it is the measure `<loop>.<axis>.tracking_error_ratio`; the built-in check
# holds it at 1 or below. Other loops publish the RMS error alone.
ALLOWED_ERROR: dict[str, tuple[float, float]] = {"rate": (0.15, 0.25)}
WINDOW_S = 10.0  # evidence window: the 10 s span with the largest RMS error
WINDOW_STEP_S = 1.0
_DECIMALS = {"rad": 3}  # in the detail; other units take 2

CANONICALS = tuple(
    dict.fromkeys(name for loop in LOOPS.values() for name in (*loop.setpoint, *loop.measured))
)


def _air_samples(t: np.ndarray, spans: list[Span]) -> np.ndarray:
    return labels(t, spans) >= 0


def _worst_window(t: np.ndarray, sq: np.ndarray, spans: list[Span]) -> tuple[Span, float]:
    """The WINDOW_S window (stepped by WINDOW_STEP_S, the last one flush with the span's end,
    inside one in-air span) with the largest RMS of the error; `sq` is the squared error, NaN
    outside the air. Only spans of at least min(WINDOW_S, the longest span) are looked at
    (loops.evidence_spans), and a span shorter than the window is taken whole. When none of
    them holds a valid sample, the floor is applied again to the spans that do hold one, so a
    sliver never beats a longer span with data; the caller has checked that one does."""
    csum = np.concatenate([[0.0], np.cumsum(np.nan_to_num(sq))])
    cnt = np.concatenate([[0.0], np.cumsum(np.isfinite(sq))])

    def worst(candidates: list[Span]) -> tuple[Span, float] | None:
        best: tuple[Span, float] | None = None
        for t0, t1 in candidates:
            if t1 - t0 <= WINDOW_S:
                starts = [t0]
                length = t1 - t0
            else:
                starts = [*np.arange(t0, t1 - WINDOW_S, WINDOW_STEP_S), t1 - WINDOW_S]
                length = WINDOW_S
            for start in starts:
                # both ends inclusive, as the in-air labels are
                i0 = int(np.searchsorted(t, start, side="left"))
                i1 = int(np.searchsorted(t, start + length, side="right"))
                n = cnt[i1] - cnt[i0]
                if n == 0:
                    continue
                rms = math.sqrt((csum[i1] - csum[i0]) / n)
                if best is None or rms > best[1]:
                    best = ((float(start), float(start + length)), rms)
        return best

    best = worst(evidence_spans(spans, WINDOW_S))
    if best is None:
        with_data = [
            (t0, t1) for t0, t1 in spans
            if cnt[int(np.searchsorted(t, t1, side="right"))]
            > cnt[int(np.searchsorted(t, t0, side="left"))]
        ]
        best = worst(evidence_spans(with_data, WINDOW_S)) if with_data else None
    if best is None:  # no valid sample at all: the longest span, without a number
        t0, t1 = max(spans, key=lambda s: s[1] - s[0])
        return (float(t0), float(t1)), math.nan
    return best


def _axis(
    loop: Loop, axis: str, sp: Signal, meas: Signal, err: Signal, spans: list[Span]
) -> tuple[Finding, PlotSpec | None, dict[str, float], Signal | None]:
    """The axis's finding, plot, measures and in-air error. When setpoint and measurement
    never overlap in flight (a setpoint logged only on the ground, or never held in the air)
    the data is there but unusable: a finding without a number, on the in-air hull."""
    t = err.t
    inside = _air_samples(t, spans)
    error = np.where(inside, np.asarray(err.y, dtype=np.float64), np.nan)  # NaN on the ground
    valid = np.isfinite(error)
    sp_y = np.asarray(sp.y, dtype=np.float64)[_air_samples(sp.t, spans)]
    sp_y = sp_y[np.isfinite(sp_y)]
    sp_rms = float(np.sqrt(np.mean(sp_y**2))) if len(sp_y) else 0.0
    base = f"{loop.name}.{axis}"
    allow = ALLOWED_ERROR.get(loop.name)
    allowed = None if allow is None else float(max(allow[0], allow[1] * sp_rms))
    # The finding shows the RMS error; a check on the ratio shows as the allowed error.
    shown = {f"{base}.tracking_error_rms": 1.0}
    if allowed is not None:
        shown = {f"{base}.tracking_error_ratio": allowed, **shown}
    name = axis.capitalize()
    unit = loop.unit
    title = f"{name} {loop.name} tracking"
    fid = f"tuning.{loop.name}.{axis}"
    if not valid.any():
        why = no_setpoint_in_flight(loop, sp, spans) or (
            "the setpoint and the measurement never overlap in flight"
        )
        finding = Finding(
            f"{fid}.tracking", "tuning", "info", title, f"{title} not measured: {why}.",
            None, unit, None, None, hull(spans), [sp.name, meas.name], measures=shown,
        )
        return finding, None, {}, None
    sq = error**2
    rms = float(np.sqrt(np.mean(sq[valid])))

    window, _ = _worst_window(t, sq, spans)
    detail = (
        f"{name} {loop.name} follows its setpoint with "
        f"{rms:.{_DECIMALS.get(unit, 2)}f} {unit} RMS error."
    )
    finding = Finding(
        f"{fid}.tracking", "tuning", "info", title, detail, rms, unit, None, None, window,
        [sp.name, meas.name, err.name], fid, measures=shown,
    )
    plot = PlotSpec(
        fid, "tuning", title,
        [
            PlotPanel(f"{name} {loop.name} [{unit}]", [sp.name, meas.name],
                      ["setpoint", "measured"]),
            PlotPanel(f"{name} {loop.name} error [{unit}]", [err.name]),
        ],
        window,
    )
    measures = {f"{base}.tracking_error_rms": rms}
    if allowed is not None:
        measures[f"{base}.tracking_error_ratio"] = rms / allowed
    return finding, plot, measures, Signal(err.name, t, error, unit)


def _derived_key(signal: Signal) -> str | None:
    return signal.name.removeprefix("derived:") if signal.name.startswith("derived:") else None


_FW_LOOPS = ("rate", "attitude")


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """One finding per loop and axis that can be measured; the others are listed as not
    applicable. Raises NotApplicable only when nothing can be measured."""
    reasons: list[str] = []
    found: list[tuple[Loop, str, tuple[Signal, Signal, Signal]]] = []
    loop_names = _FW_LOOPS if ctx.vehicle.vehicle_class == "fixed_wing" else tuple(LOOPS)
    for name in loop_names:
        loop = LOOPS[name]
        for axis in loop.axes:
            got = loop_signals(ctx, loop, axis)
            if isinstance(got, str):
                reasons.append(f"{loop.name} {axis}: {got}")
            else:
                found.append((loop, axis, got))
    if not found:
        raise NotApplicable("; ".join(reasons))
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    out = AnalyzerOutput()
    for loop, axis, (sp, meas, err) in found:
        finding, plot, measures, error = _axis(loop, axis, sp, meas, err, spans)
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
        for signal in (sp, meas):  # derived inputs (attitude angles) are saved so plots find them
            key = _derived_key(signal)
            if key is not None:
                out.derived[key] = signal
        if error is not None:
            out.derived[error.name.removeprefix("derived:")] = error
    out.not_applicable = reasons
    return out


MEASURES = tuple(
    info
    for loop in LOOPS.values()
    for axis in loop.axes
    for info in (
        MeasureInfo(f"{loop.name}.{axis}.tracking_error_rms", loop.unit,
                    f"RMS error of the {axis} {loop.name} against its setpoint, in the air"),
        *(
            [MeasureInfo(f"{loop.name}.{axis}.tracking_error_ratio", "",
                         f"RMS {axis} {loop.name} error over the allowed error (the larger of "
                         f"{ALLOWED_ERROR[loop.name][0]:g} {loop.unit} and "
                         f"{ALLOWED_ERROR[loop.name][1] * 100:g} % of the setpoint's RMS)")]
            if loop.name in ALLOWED_ERROR else []
        ),
    )
)

ANALYZER = Analyzer(
    "loop_tracking", "tuning", ("multicopter", "fixed_wing"), CANONICALS, run, MEASURES
)
