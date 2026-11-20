"""How well each body rate follows its setpoint in flight: RMS error and the worst window.

The delay from setpoint to response is the step-response analyzer's (step.py)."""

from __future__ import annotations

import math

import numpy as np

from ... import topic_map
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, labels
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, NotApplicable
from .loops import split_spans

AXES = ("roll", "pitch", "yaw")
# Warning when the RMS error exceeds max(0.15 rad/s, 25% of the setpoint RMS) (task brief).
WARN_ABS_RAD_S = 0.15
WARN_REL = 0.25
WINDOW_S = 10.0  # evidence window: the 10 s span with the largest RMS error
WINDOW_STEP_S = 1.0

CANONICALS = tuple(f"rate.{axis}.{kind}" for axis in AXES for kind in ("setpoint", "measured"))


def _air_samples(t: np.ndarray, spans: list[Span]) -> np.ndarray:
    return labels(t, spans) >= 0


def _worst_window(t: np.ndarray, sq: np.ndarray, spans: list[Span]) -> tuple[Span, float]:
    """The WINDOW_S window (stepped by WINDOW_STEP_S, inside one in-air span) with the largest
    RMS of the error; `sq` is the squared error, NaN outside the air. A span shorter than the
    window is taken whole."""
    csum = np.concatenate([[0.0], np.cumsum(np.nan_to_num(sq))])
    cnt = np.concatenate([[0.0], np.cumsum(np.isfinite(sq))])
    best: tuple[Span, float] | None = None
    for t0, t1 in spans:
        if t1 - t0 <= WINDOW_S:
            starts = [t0]
            length = t1 - t0
        else:
            starts = list(np.arange(t0, t1 - WINDOW_S + 1e-9, WINDOW_STEP_S))
            length = WINDOW_S
        for start in starts:
            i0, i1 = np.searchsorted(t, [start, start + length], side="left")
            n = cnt[i1] - cnt[i0]
            if n == 0:
                continue
            rms = math.sqrt((csum[i1] - csum[i0]) / n)
            if best is None or rms > best[1]:
                best = ((float(start), float(start + length)), rms)
    assert best is not None
    return best


def _axis(
    axis: str, sp: Signal, meas: Signal, sp_ref: str, meas_ref: str, spans: list[Span]
) -> tuple[Finding, PlotSpec, dict[str, float], Signal]:
    t = meas.t
    y = meas.y.astype(np.float64)
    inside = _air_samples(t, spans)
    error = np.where(inside, sp.at(t) - y, np.nan)  # NaN on the ground and outside the setpoint
    valid = np.isfinite(error)
    if not valid.any():
        raise NotApplicable(f"no {axis} rate setpoint and measurement overlap in flight")
    sq = error**2
    rms = float(np.sqrt(np.mean(sq[valid])))
    sp_air = sp.y.astype(np.float64)[_air_samples(sp.t, spans)]
    sp_rms = float(np.sqrt(np.mean(sp_air**2))) if len(sp_air) else 0.0

    window, _ = _worst_window(t, sq, spans)
    limit = max(WARN_ABS_RAD_S, WARN_REL * sp_rms)
    name = axis.capitalize()
    detail = f"{name} rate follows its setpoint with {rms:.2f} rad/s RMS error."
    fid = f"tuning.rate.{axis}"
    derived_ref = f"derived:rate.{axis}.error"
    finding = Finding(
        f"{fid}.tracking", "tuning", "warning" if rms > limit else "info",
        f"{name} rate tracking", detail, rms, "rad/s", float(limit), "max", window,
        [sp_ref, meas_ref, derived_ref], fid,
    )
    plot = PlotSpec(
        fid, "tuning", f"{name} rate tracking",
        [
            PlotPanel(f"{name} rate [rad/s]", [sp_ref, meas_ref], ["setpoint", "measured"]),
            PlotPanel(f"{name} rate error [rad/s]", [derived_ref]),
        ],
        window,
    )
    measures = {f"rate.{axis}.tracking_error_rms": rms}
    return finding, plot, measures, Signal(derived_ref, t, error, "rad/s")


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """One finding per axis that can be measured; the others are listed as not applicable.

    Raises NotApplicable only when no axis can be measured.
    """
    refs: dict[str, tuple[str, str]] = {}
    reasons: list[str] = []
    for axis in AXES:
        sp_ref = topic_map.resolve(ctx.log, f"rate.{axis}.setpoint")
        meas_ref = topic_map.resolve(ctx.log, f"rate.{axis}.measured")
        if sp_ref is None or meas_ref is None:
            missing = [
                f"rate.{axis}.{kind}"
                for kind, ref in (("setpoint", sp_ref), ("measured", meas_ref))
                if ref is None
            ]
            reasons.append(f"{axis}: the log has no {', '.join(missing)}")
        else:
            refs[axis] = (sp_ref, meas_ref)
    if not refs:
        raise NotApplicable("; ".join(reasons))
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    out = AnalyzerOutput()
    for axis, (sp_ref, meas_ref) in refs.items():
        try:
            finding, plot, measures, derived = _axis(
                axis, ctx.log.signal(sp_ref), ctx.log.signal(meas_ref), sp_ref, meas_ref, spans
            )
        except NotApplicable as exc:
            reasons.append(f"{axis}: {exc}")
            continue
        out.findings.append(finding)
        out.plots.append(plot)
        out.measures.update(measures)
        out.derived[f"rate.{axis}.error"] = derived
    if not out.findings:
        raise NotApplicable("; ".join(reasons))
    out.not_applicable = reasons
    return out


ANALYZER = Analyzer("rate_tracking", "tuning", ("multicopter",), CANONICALS, run)
