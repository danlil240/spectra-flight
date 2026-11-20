"""Each control loop's step response, estimated from ordinary flight, and the model fitted to it.

Per loop and axis: one finding reading rise time, overshoot and delay from the fit (or why
there are no numbers), one plot of the averaged step curve with its spread over lag above the
setpoint and measurement over time, and the fitted values as measures. A curve that exists but
does not fit is still plotted, without the fitted line.
"""

from __future__ import annotations

import math

import numpy as np

from ... import topic_map
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, NotApplicable
from .loops import LOOPS, Loop, median_rate, split_spans
from .step_response import StepCurve, StepFit, deconvolve, fit_step, fitted_step

# Overshoot (%) above which a loop's step response is a warning. Loops not listed have no
# limit and their findings are info (design: rate-loop overshoot above 30 % is a warning).
OVERSHOOT_LIMIT_PCT: dict[str, float] = {"rate": 30.0}

CANONICALS = tuple(
    name for loop in LOOPS.values() for pair in zip(loop.setpoint, loop.measured, strict=True)
    for name in pair
)


def _sample_rate(t: np.ndarray) -> float:
    """median_rate, NaN (not a warning) when there are not two distinct times."""
    dt = np.diff(np.asarray(t, dtype=np.float64))
    return median_rate(t) if (dt > 0).any() else math.nan


def _pm(value: float, spread: float, unit: str) -> str:
    """"32 ± 3 ms"; one decimal when the spread is under one unit ("46.5 ± 0.2 ms", and
    "± <0.1" below that); no ± when the spread is unknown."""
    if not math.isfinite(spread):
        return f"{value:.0f} {unit}"
    if spread >= 1.0:
        return f"{value:.0f} ± {spread:.0f} {unit}"
    pm = f"{spread:.1f}" if spread >= 0.05 else "<0.1"
    return f"{value:.1f} ± {pm} {unit}"


def _reading(title: str, fit: StepFit, n_windows: int, vaf: float) -> str:
    """The fit read out; the share of the measurement the model explains is rounded down, so
    it never claims 100 %."""
    std = fit.std
    text = (
        f"{title}: rise {_pm(fit.rise_time_s * 1000, std['rise_time_s'] * 1000, 'ms')}, "
        f"overshoot {_pm(fit.overshoot * 100, std['overshoot'] * 100, '%')}, "
        f"delay {_pm(fit.delay_s * 1000, std['delay_s'] * 1000, 'ms')} ({n_windows} windows, "
        f"model explains {math.floor(vaf * 100):.0f} %)"
    )
    return text + (f"; {fit.note}." if fit.note else ".")


def _derived(
    loop: Loop, axis: str, curve: StepCurve, fit: StepFit | None
) -> dict[str, Signal]:
    """The step curve, its ±1 std band and the fitted line, each over lag (s) in `t`."""
    base = f"{loop.name}.{axis}"
    out = {
        f"{base}.step": curve.mean,
        f"{base}.step_hi": curve.mean + curve.std,
        f"{base}.step_lo": curve.mean - curve.std,
    }
    if fit is not None:
        out[f"{base}.step_fit"] = fitted_step(fit, curve.t)
    # The response to a unit setpoint step is a ratio of like quantities: no unit.
    return {name: Signal(f"derived:{name}", curve.t, y, "") for name, y in out.items()}


def _axis(
    ctx: AnalysisContext, loop: Loop, axis: str, sp_ref: str, meas_ref: str, spans: list[Span]
) -> tuple[Finding, PlotSpec | None, dict[str, float], dict[str, Signal]]:
    sp, meas = ctx.log.signal(sp_ref), ctx.log.signal(meas_ref)
    fs = _sample_rate(meas.t)
    name = axis.capitalize()
    title = f"{name} {loop.name} step response"
    fid = f"tuning.{loop.name}.{axis}.step"
    limit = OVERSHOOT_LIMIT_PCT.get(loop.name)
    limit_kind = "max" if limit is not None else None

    curve = deconvolve(sp, meas, spans, loop, fs)
    if isinstance(curve, str):
        hull = (float(min(t0 for t0, _ in spans)), float(max(t1 for _, t1 in spans)))
        finding = Finding(
            fid, "tuning", "info", title, f"{title} not measured: {curve}.", None, "%", limit,
            limit_kind, hull, [sp_ref, meas_ref],
        )
        return finding, None, {}, {}

    fit = fit_step(curve, fs)
    fitted = fit if isinstance(fit, StepFit) else None
    derived = _derived(loop, axis, curve, fitted)
    i = int(np.argmax(curve.inputs))  # the window with the most stick input
    window = (float(curve.windows[i][0]), float(curve.windows[i][1]))
    lag_refs = [s.name for s in derived.values()]
    lag_labels = ["mean", "+1 std", "-1 std", "fit"][: len(lag_refs)]
    plot = PlotSpec(
        fid, "tuning", title,
        [
            PlotPanel(f"{name} {loop.name} step response", lag_refs, lag_labels, x="lag"),
            PlotPanel(f"{name} {loop.name} [{loop.unit}]", [sp_ref, meas_ref],
                      ["setpoint", "measured"]),
        ],
        window,
    )
    signals = [sp_ref, meas_ref, lag_refs[0]]
    if fitted is None:
        finding = Finding(
            fid, "tuning", "info", title, f"{title} not measured: {fit}.", None, "%", limit,
            limit_kind, window, signals, fid,
        )
        return finding, plot, {}, derived

    overshoot_pct = float(fitted.overshoot * 100.0)
    level = "warning" if limit is not None and overshoot_pct > limit else "info"
    detail = _reading(title, fitted, len(curve.windows), curve.vaf)
    finding = Finding(
        fid, "tuning", level, title, detail, overshoot_pct, "%", limit, limit_kind, window,
        signals, fid,
    )
    base = f"{loop.name}.{axis}"
    measures = {
        f"{base}.rise_time_s": float(fitted.rise_time_s),
        f"{base}.overshoot": float(fitted.overshoot),  # fraction of the gain
        f"{base}.delay_s": float(fitted.delay_s),
        f"{base}.damping": float(fitted.zeta),
        f"{base}.natural_freq_rad_s": float(fitted.wn),
        f"{base}.step_vaf": float(curve.vaf),  # fraction
    }
    for key, spread in fitted.std.items():
        if math.isfinite(spread):  # unknown spreads are explained in the detail, not stored
            measures[f"{base}.{key}_std"] = float(spread)
    return finding, plot, measures, derived


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """One finding per loop and axis whose signals the log holds; missing ones are listed as
    not applicable. Raises NotApplicable only when nothing can be looked at."""
    refs: list[tuple[Loop, str, str, str]] = []
    reasons: list[str] = []
    for loop in LOOPS.values():
        for axis, sp_name, meas_name in zip(loop.axes, loop.setpoint, loop.measured, strict=True):
            sp_ref = topic_map.resolve(ctx.log, sp_name)
            meas_ref = topic_map.resolve(ctx.log, meas_name)
            missing = [n for n, r in ((sp_name, sp_ref), (meas_name, meas_ref)) if r is None]
            if missing:
                reasons.append(f"{loop.name} {axis}: the log has no {', '.join(missing)}")
            else:
                refs.append((loop, axis, sp_ref, meas_ref))
    if not refs:
        raise NotApplicable("; ".join(reasons))
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    out = AnalyzerOutput()
    for loop, axis, sp_ref, meas_ref in refs:
        finding, plot, measures, derived = _axis(ctx, loop, axis, sp_ref, meas_ref, spans)
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
        out.derived.update(derived)  # keyed by the name after "derived:"
    out.not_applicable = reasons
    return out


ANALYZER = Analyzer("step_response", "tuning", ("multicopter",), CANONICALS, run)
