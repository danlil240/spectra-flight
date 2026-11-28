"""Each control loop's step response, estimated from ordinary flight, and the model fitted to it.

Per loop and axis: one finding reading rise time, overshoot and delay from the fit (or why
there are no numbers), one plot of the averaged step curve with its spread over lag above the
setpoint and measurement over time, and the fitted values as measures. A curve that exists but
does not fit is still plotted, without the fitted line.
"""

from __future__ import annotations

import math

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec, Segment
from ...signals import Signal
from .._common import Span, air
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from .loops import (
    LOOPS,
    Loop,
    hull,
    loop_instrument,
    loop_pair,
    median_rate,
    no_setpoint_in_flight,
    split_spans,
)
from .step_response import StepCurve, StepFit, deconvolve, estimate, fit_step, fitted_step

# A fit whose numbers the kept windows disagree on is withheld (controller ruling): when the
# bootstrap spread of the delay exceeds MAX_DELAY_SPREAD times the delay (or one sample period
# of the measured signal, when that is longer: a delay of a few ms cannot be told from none),
# or that of the rise time MAX_RISE_SPREAD times the rise time. The curve is still plotted.
MAX_DELAY_SPREAD = 1.0
MAX_RISE_SPREAD = 0.5
# A rate loop settles at its setpoint (gain 1). A fit whose gain is further off than this is
# biased (the setpoint still carries the attitude controller's reaction) or has not settled, and
# is withheld. The bootstrap spread is not added: a spread that is wide only because the data
# are few must not widen the gate. Loops whose gain is not 1 by design are not gated.
MAX_GAIN_ERROR = 0.25
UNIT_GAIN_LOOPS = frozenset({"rate"})

CANONICALS = tuple(
    dict.fromkeys(
        name
        for loop in LOOPS.values()
        for name in (*loop.setpoint, *loop.measured, *(loop.instrument or ()))
    )
)


# StepFit.std keys whose measure is named after the fitted value's own measure
_STD_NAMES = {"zeta": "damping", "wn": "natural_freq_rad_s", "gain": "step_gain"}


def _pm(value: float, spread: float, unit: str) -> str:
    """"32 ± 3 ms"; one decimal when the spread is under one unit ("46.5 ± 0.2 ms", and
    "± <0.1" below that); no ± when the spread is unknown."""
    if not math.isfinite(spread):
        return f"{value:.0f} {unit}"
    if spread >= 1.0:
        return f"{value:.0f} ± {spread:.0f} {unit}"
    pm = f"{spread:.1f}" if spread >= 0.05 else "<0.1"
    return f"{value:.1f} ± {pm} {unit}"


def _reading(
    title: str, fit: StepFit, n_windows: int, skill: float, how: str = "", gain: bool = False
) -> str:
    """The fit read out; the model's skill (the share of the error a model with no response
    leaves that it removes) is rounded down, so it never claims 100 %. `how` says what the
    windows were separated by ("separated through the stick in ALTCTL", "in ACRO")."""
    std = fit.std
    windows = f"{n_windows} windows, {how}" if how else f"{n_windows} windows"
    settles = ""
    if gain:
        spread = std.get("gain", math.nan)
        level = f"{fit.gain:.2f} ± {spread:.2f}" if math.isfinite(spread) else f"{fit.gain:.2f}"
        settles = f", settles at {level} of its setpoint"
    text = (
        f"{title}: rise {_pm(fit.rise_time_s * 1000, std['rise_time_s'] * 1000, 'ms')}, "
        f"overshoot {_pm(fit.overshoot * 100, std['overshoot'] * 100, '%')}, "
        f"delay {_pm(fit.delay_s * 1000, std['delay_s'] * 1000, 'ms')}{settles} ({windows}, "
        f"model explains {math.floor(skill * 100):.0f} % of what the setpoint alone does not)"
    )
    return text + (f"; {fit.note}." if fit.note else ".")


def _gain_off(fit: StepFit, loop: Loop) -> str | None:
    """Why a rate loop's fit is withheld when its gain is not 1 within MAX_GAIN_ERROR (the
    spread is not added); None when it is."""
    if abs(fit.gain - 1.0) <= MAX_GAIN_ERROR:
        return None
    return (
        f"the response settles at {fit.gain:.2f} of its setpoint within {loop.response_s:g} s, "
        "where a rate loop settles at 1: the estimate is biased or the loop has not settled"
    )


def _too_spread(fit: StepFit, fs: float) -> str | None:
    """Why the fit's numbers are withheld when the windows disagree on them; None when they
    agree well enough, or when the spread is unknown (the detail says why). The delay's
    spread is held against max(delay, 1 / fs): below one sample period it is not resolved."""
    std = fit.std
    wide = []
    if std["rise_time_s"] > MAX_RISE_SPREAD * fit.rise_time_s:
        wide.append(f"rise {_pm(fit.rise_time_s * 1000, std['rise_time_s'] * 1000, 'ms')}")
    if std["delay_s"] > MAX_DELAY_SPREAD * max(fit.delay_s, 1.0 / fs):
        wide.append(f"delay {_pm(fit.delay_s * 1000, std['delay_s'] * 1000, 'ms')}")
    if not wide:
        return None
    return f"the response varies too much between windows to give a number ({', '.join(wide)})"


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


def _mode(windows: list[Span], modes: list[Segment]) -> str | None:
    """The flight mode the kept windows spend the most time in; None without mode segments."""
    time: dict[str, float] = {}
    for w0, w1 in windows:
        for m in modes:
            overlap = min(w1, m.t1) - max(w0, m.t0)
            if overlap > 0:
                time[m.name] = time.get(m.name, 0.0) + overlap
    return max(time, key=lambda name: time[name]) if time else None


def _axis(
    loop: Loop, axis: str, sp: Signal, meas: Signal, spans: list[Span],
    in_air: list[Span] | None = None, modes: list[Segment] | None = None,
    stick: Signal | None = None,
) -> tuple[Finding, PlotSpec | None, dict[str, float], dict[str, Signal]]:
    sp_ref, meas_ref = sp.name, meas.name
    fs = median_rate(meas.t)
    name = axis.capitalize()
    title = f"{name} {loop.name} step response"
    fid = f"tuning.{loop.name}.{axis}.step"
    base = f"{loop.name}.{axis}"
    shown = {f"{base}.overshoot": 100.0}  # the finding shows the overshoot in %

    curve = no_setpoint_in_flight(loop, sp, spans) or (
        estimate(sp, meas, stick, spans, loop, fs, modes or [], in_air)
        if loop.instrument is not None
        else deconvolve(sp, meas, spans, loop, fs, in_air)
    )
    if isinstance(curve, str):
        finding = Finding(
            fid, "tuning", "info", title, f"{title} not measured: {curve}.", None, "%", None,
            None, hull(spans), [sp_ref, meas_ref], measures=shown,
        )
        return finding, None, {}, {}

    mode = curve.mode if curve.mode is not None else _mode(curve.windows, modes or [])
    fit = fit_step(curve, fs, loop.name, mode)
    if isinstance(fit, StepFit):
        gated = _gain_off(fit, loop) if loop.name in UNIT_GAIN_LOOPS else None
        fit = gated or _too_spread(fit, fs) or fit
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
            fid, "tuning", "info", title, f"{title} not measured: {fit}.", None, "%", None,
            None, window, signals, fid, measures=shown,
        )
        return finding, plot, {}, derived

    overshoot_pct = float(fitted.overshoot * 100.0)
    if curve.path == "stick":
        how = f"separated through the stick in {mode}" if mode else "separated through the stick"
    elif curve.path == "acro":
        how = "in ACRO"
    else:
        how = ""
    detail = _reading(
        title, fitted, len(curve.windows), curve.skill, how, loop.name in UNIT_GAIN_LOOPS
    )
    finding = Finding(
        fid, "tuning", "info", title, detail, overshoot_pct, "%", None, None, window,
        signals, fid, measures=shown,
    )
    measures = {
        f"{base}.rise_time_s": float(fitted.rise_time_s),
        f"{base}.overshoot": float(fitted.overshoot),  # fraction of the gain
        f"{base}.delay_s": float(fitted.delay_s),
        f"{base}.damping": float(fitted.zeta),
        f"{base}.natural_freq_rad_s": float(fitted.wn),
        f"{base}.step_gain": float(fitted.gain),  # the level the response settles at
        f"{base}.step_skill": float(curve.skill),  # fraction
    }
    if curve.path == "stick":
        measures[f"{base}.step_instrument"] = float(curve.instrument)  # fraction
    if math.isfinite(curve.vaf):  # differenced loops are judged by skill alone
        measures[f"{base}.step_vaf"] = float(curve.vaf)  # fraction
    for key, spread in fitted.std.items():
        if math.isfinite(spread):  # unknown spreads are explained in the detail, not stored
            measures[f"{base}.{_STD_NAMES.get(key, key)}_std"] = float(spread)
    return finding, plot, measures, derived


_FW_LOOPS = ("rate", "attitude")


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """One finding per loop and axis whose signals the log holds; missing ones are listed as
    not applicable. Raises NotApplicable only when nothing can be looked at."""
    pairs: list[tuple[Loop, str, Signal, Signal, Signal | None]] = []
    reasons: list[str] = []
    loop_names = _FW_LOOPS if ctx.vehicle.vehicle_class == "fixed_wing" else tuple(LOOPS)
    for name in loop_names:
        loop = LOOPS[name]
        for axis in loop.axes:
            got = loop_pair(ctx, loop, axis)
            if isinstance(got, str):
                reasons.append(f"{loop.name} {axis}: {got}")
            else:
                pairs.append((loop, axis, *got, loop_instrument(ctx, loop, axis)))
    if not pairs:
        raise NotApplicable("; ".join(reasons))
    in_air = air(ctx)
    spans = split_spans(in_air, ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    out = AnalyzerOutput()
    for loop, axis, sp, meas, stick in pairs:
        finding, plot, measures, derived = _axis(
            loop, axis, sp, meas, spans, in_air, ctx.segments.modes, stick
        )
        out.findings.append(finding)
        if plot is not None:
            out.plots.append(plot)
        out.measures.update(measures)
        out.derived.update(derived)  # keyed by the name after "derived:"
        for signal in (sp, meas):  # derived inputs (attitude angles) are saved so plots find them
            if signal.name.startswith("derived:"):
                out.derived[signal.name.removeprefix("derived:")] = signal
    out.not_applicable = reasons
    return out


_STEP_MEASURES = (
    ("rise_time_s", "s", "Rise time of the {axis} {loop} step response"),
    ("overshoot", "fraction",
     "Overshoot of the {axis} {loop} step response, as a share of its gain"),
    ("delay_s", "s", "Delay of the {axis} {loop} step response"),
    ("damping", "", "Damping ratio of the model fitted to the {axis} {loop} step response"),
    ("natural_freq_rad_s", "rad/s",
     "Natural frequency of the model fitted to the {axis} {loop} step response"),
    ("step_gain", "", "Level the {axis} {loop} step response settles at, per unit setpoint"),
)
MEASURES = tuple(
    info
    for loop in LOOPS.values()
    for axis in loop.axes
    for info in (
        *(
            entry
            for name, unit, text in _STEP_MEASURES
            for entry in (
                MeasureInfo(f"{loop.name}.{axis}.{name}", unit,
                            text.format(axis=axis, loop=loop.name)),
                MeasureInfo(f"{loop.name}.{axis}.{name}_std", unit,
                            "Spread between windows of: "
                            + text.format(axis=axis, loop=loop.name)),
            )
        ),
        MeasureInfo(f"{loop.name}.{axis}.step_skill", "fraction",
                    f"How much better the {axis} {loop.name} step model predicts the response "
                    "than the setpoint alone"),
        MeasureInfo(f"{loop.name}.{axis}.step_vaf", "fraction",
                    f"Share of the {axis} {loop.name} response's variance the step model explains"),
        MeasureInfo(f"{loop.name}.{axis}.step_instrument", "fraction",
                    f"Share of the {axis} {loop.name} setpoint the stick explains"),
    )
)

ANALYZER = Analyzer(
    "step_response", "tuning", ("multicopter", "fixed_wing"), CANONICALS, run, MEASURES
)
