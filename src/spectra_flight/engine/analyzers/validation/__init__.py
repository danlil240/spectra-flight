"""The validation job: one log scored against a model file (analyze --model).

One analyzer, model_validation, for multicopters, run only when a model file is given
(analyzers.WITH_MODEL; docs/design/2026-11-25-validation-export-multicopter.md, "Validation",
"Outputs"). It scores the log with engine/validation.py (score_log) and gives:

- findings validation.scope (what was scored) and validation.roll, .pitch, .yaw, .thrust and
  .drag, each info, or a warning when the axis was scored, graded none, and the model's
  coefficient for it (eff_x, eff_y, eff_z, thrust_per_kg; for the drag the best graded of
  mcoef, bcoef_x and bcoef_y it has) is graded A or B: the model does not predict this flight.
  A drag whose air speed never reached the drag job's FLOWN_MS is "not excited": ungraded, no
  warning. An axis not scored has an info finding whose detail is the
  reason, and no measure. Each finding's window is the worst window of the worst graded regime
  (the drag's, which has no windows, the scored spans' extent);
- measures (selection "flight") for what was scored, and validation.in_sample (1 when the
  rotational and thrust scores are on data the fit saw: an in-sample log, or one that could not
  be matched to the model's flights; else 0) whenever the job runs, on the scope finding;
- plots validation.rates (measured against predicted angular acceleration per axis, the rate
  error at each window's end, the scored spans) and validation.thrust (body z specific force,
  the scored spans), when the log has model samples (a score with a prediction);
- the results file's `validation` block: the scope, the spans, the trims and every axis's
  score over all windows and per regime, with the model file's SHA-256.

The scoring module imports modules under analyzers/, whose package imports this one: it is
imported as a module and its names are taken at run time (an import cycle by design).
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np

from ... import validation as scoring
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ..drag import CANONICALS as DRAG_CANONICALS
from ..drag.fixed_wing import CANONICALS as FW_DRAG_CANONICALS
from ..model import CANONICALS as MODEL_CANONICALS
from ..model.fixed_wing import FW_CANONICALS as FW_MODEL_CANONICALS

CANONICALS = tuple(dict.fromkeys((
    *MODEL_CANONICALS, *DRAG_CANONICALS, *FW_MODEL_CANONICALS, *FW_DRAG_CANONICALS,
)))

_AXES = ("roll", "pitch", "yaw", "thrust", "drag")  # the findings' order
_ROTATIONAL = ("roll", "pitch", "yaw")
_CHANNEL = {"roll": "x", "pitch": "y", "yaw": "yaw", "thrust": "z"}  # Prediction's channels
_CHANNEL_UNIT = {"x": "rad/s^2", "y": "rad/s^2", "yaw": "rad/s^2", "z": "m/s^2"}
_COEFFICIENT = {"roll": ("eff_x",), "pitch": ("eff_y",), "yaw": ("eff_z",),
                "thrust": ("thrust_per_kg",), "drag": ("mcoef", "bcoef_x", "bcoef_y")}
_FW_COEFFICIENT = {"roll": ("roll_ctrl_eff",), "pitch": ("pitch_ctrl_eff",),
                   "yaw": ("yaw_ctrl_eff",), "thrust": (), "drag": ("ld_max", "cd0")}
_VTOL_COEFFICIENT = {
    axis: (*_COEFFICIENT[axis], *_FW_COEFFICIENT[axis]) for axis in _AXES
}
_PREDICTS_AT = ("A", "B")  # a coefficient graded so that should predict the flight
_GRADES = ("A", "B", "C", "none")
_UNGRADED = ("not scored", "too few windows", "not excited")
_STEP_S = 1e-6  # the scored signal's step edges, apart in time (signal times strictly increase)
DOES_NOT_PREDICT = "the model does not predict this flight"


# --- what was scored -------------------------------------------------------------------------


def _scored(s) -> bool:
    """Whether the axis was scored (an AxisScore with windows and no "not scored" note)."""
    return s.windows > 0 and not s.note.startswith("not scored")


def _size(axis: str, s) -> float | None:
    """What the axis is graded from: the thrust's bias, every other axis's error."""
    value = s.bias_pct if axis == "thrust" else s.error
    return float(value) if value is not None and math.isfinite(value) else None


def _graded(axis: str, s) -> bool:
    """Whether the axis's grade came from its size: scored, with a size, neither too few
    windows nor not excited."""
    return _scored(s) and _size(axis, s) is not None and not s.note.startswith(_UNGRADED)


def _extent(spans) -> tuple[float, float] | None:
    return (float(min(a for a, _ in spans)), float(max(b for _, b in spans))) if spans else None


def _window_errors(score, axis: str) -> np.ndarray | None:
    """The axis's error per window, the largest the worst: the level 2 RMS rate error for
    roll, pitch and yaw, the size of the integrated body z error for thrust."""
    w = score.windows
    if axis in _ROTATIONAL:
        return w.rate_err.get(axis)
    if axis == "thrust" and len(w.dv_err) and np.isfinite(w.dv_err).any():
        return np.abs(w.dv_err)
    return w.accel_err.get(axis)


def _worst_window(score, axis: str) -> tuple[float, float] | None:
    """The worst window of the worst graded regime (the worst grade, then the largest size);
    of all the windows when no regime is graded."""
    w = score.windows
    errors = _window_errors(score, axis)
    if errors is None or len(errors) == 0 or not np.isfinite(errors).any():
        return None
    graded = [(regime, s[axis]) for regime, s in score.regimes.items() if _graded(axis, s[axis])]
    mask = np.ones(len(errors), dtype=bool)
    if graded:
        regime, _ = max(graded, key=lambda r: (_GRADES.index(r[1].grade),
                                               abs(_size(axis, r[1]))))
        mask = np.asarray(w.regime, dtype=object) == regime
    chosen = np.where(mask & np.isfinite(errors), errors, -np.inf)
    j = int(np.argmax(chosen))
    return float(w.t0[j]), float(w.t1[j])


# --- findings --------------------------------------------------------------------------------


def _number(value: float | None) -> str:
    return "not determined" if value is None else f"{value:.3g}"


def _sentences(parts: list[str]) -> str:
    return " ".join(p[0].upper() + p[1:] + ("" if p.endswith(".") else ".") for p in parts if p)


def _by_regime(score, axis: str) -> str:
    """"by regime: hover A (120 windows), aggressive too few windows (3)", the regimes with
    windows."""
    parts = []
    for regime, scores in score.regimes.items():
        s = scores[axis]
        if s.windows == 0:
            continue
        shown = (f"{s.grade} ({s.windows} windows)" if _graded(axis, s)
                 else s.note.split(";")[0])
        parts.append(f"{regime.replace('_', ' ')} {shown}")
    return "by regime: " + ", ".join(parts) if parts else ""


def _detail(score, axis: str, s) -> str:
    """The finding's detail; a size that is None (a rate reference summing to 0, a mean
    specific force of 0) is "not determined"."""
    if axis == "thrust":
        # never "-0.0"
        bias = "not determined" if s.bias_pct is None else f"{round(s.bias_pct, 1) + 0.0:+.1f} %"
        parts = [f"thrust bias {bias} (positive: the model predicts more thrust than the "
                 f"flight shows) over {s.windows} windows, grade {s.grade}"]
        parts.append(f"body z specific force error {_number(s.accel_error)} (level 1, "
                     "normalised)" if s.accel_error is not None else
                     "the summed command varied too little for a level 1 error")
    elif axis == "drag" and not _graded(axis, s):
        # not excited: no grade of a scored axis, the score's own reason
        parts = [f"drag {s.note}"]
    elif axis == "drag":
        if score.drag_flown == "glide":
            parts = [f"glide sink-rate error {_number(s.error)} (normalised RMS) over "
                     f"{s.windows} glide samples, grade {s.grade}"]
        else:
            body = " and ".join(score.drag_flown) or "x and y"  # the body axes it was scored on
            parts = [f"drag error {_number(s.error)} on body {body} specific force (level 1, "
                     f"normalised) over {s.windows} drag samples, the wind solved with the "
                     f"model's coefficients held, grade {s.grade}"]
    else:
        level_1 = (f", angular acceleration error {_number(s.accel_error)} (level 1)"
                   if s.accel_error is not None else "")
        parts = [f"rate error {_number(s.error)} of the measured rate's motion (level 2, the "
                 f"model integrated over each 1 s window){level_1}, over {s.windows} windows, "
                 f"grade {s.grade}"]
        refs = score.windows.rate_ref.get(axis)
        if refs is not None and len(refs):  # tells a wrong model from an axis that barely moved
            moved = float(np.sqrt(np.mean(refs * refs)))
            parts.append(f"the measured rate moved {moved:.3g} rad/s about each window's start "
                         "(RMS, the level 2 reference)")
    if axis != "drag" or _graded(axis, s):  # (a drag not graded has its note above)
        parts.append(s.note)
    if axis != "drag":
        parts.append(_by_regime(score, axis))
    return _sentences(parts)


def _coefficient(model, axis: str):
    """(name, Coefficient) of the axis's coefficient the model has (a value), the best graded
    of the drag's; None when it has none."""
    mapping = (
        _VTOL_COEFFICIENT if model.type == "vtol"
        else _FW_COEFFICIENT if model.type == "fixed_wing"
        else _COEFFICIENT
    )
    have = [(name, model.coefficients[name]) for name in mapping[axis]
            if name in model.coefficients and model.coefficients[name].value is not None]
    order = (*_GRADES, "n/a")
    return min(have, key=lambda c: order.index(c[1].grade), default=None)


def _finding(ctx: AnalysisContext, score, axis: str, plotted: dict) -> Finding:
    s = score.axes[axis]
    fid, title = f"validation.{axis}", f"{axis.capitalize()} prediction"
    unit = "%" if axis == "thrust" else ""
    if not _scored(s):
        return Finding(fid, "validation", "info", title, s.note, None, unit)
    value = _size(axis, s)
    detail = _detail(score, axis, s)
    level = "info"
    found = _coefficient(ctx.model, axis)
    if (s.grade == "none" and _graded(axis, s) and found is not None
            and found[1].grade in _PREDICTS_AT):
        level = "warning"
        detail += (f" The model's {found[0]} is graded {found[1].grade}, yet this "
                   f"flight's {axis} grades none: {DOES_NOT_PREDICT}.")
    window = _extent(score.spans) if axis == "drag" else _worst_window(score, axis)
    signals, plot = plotted.get(axis, ([], None))
    measure = "validation.thrust_bias_pct" if axis == "thrust" else f"validation.{axis}_error"
    return Finding(fid, "validation", level, title, detail, value, unit, None, None, window,
                   list(signals), plot, measures={measure: 1.0} if value is not None else {})


def _measures(score) -> dict[str, float]:
    found: dict[str, float | None] = {}
    for axis in _ROTATIONAL:
        s = score.axes[axis]
        if _scored(s):
            found[f"validation.{axis}_error"] = s.error
            found[f"validation.{axis}_accel_error"] = s.accel_error
    thrust, drag = score.axes["thrust"], score.axes["drag"]
    if _scored(thrust):
        found["validation.thrust_bias_pct"] = thrust.bias_pct
        found["validation.thrust_error"] = thrust.accel_error
    if _scored(drag):
        found["validation.drag_error"] = drag.error
    found["validation.windows"] = float(len(score.windows.t0)) or None
    found["validation.in_sample"] = 1.0 if score.in_sample else 0.0
    return {name: float(v) for name, v in found.items() if v is not None and math.isfinite(v)}


# --- plots -----------------------------------------------------------------------------------


def _scored_signal(spans) -> Signal:
    """1 inside the scored spans, 0 outside, as steps."""
    joined: list[tuple[float, float]] = []
    for a, b in sorted((float(a), float(b)) for a, b in spans):
        if b <= a:
            continue
        if joined and a - joined[-1][1] <= 2.0 * _STEP_S:  # overlapping or touching: one span
            joined[-1] = (joined[-1][0], max(joined[-1][1], b))
        else:
            joined.append((a, b))
    t = [v for a, b in joined for v in (a - _STEP_S, a, b, b + _STEP_S)]
    y = [v for _ in joined for v in (0.0, 1.0, 1.0, 0.0)]
    return Signal("derived:validation.scored", np.array(t, dtype=np.float64),
                  np.array(y, dtype=np.float64), "")


def _plots(score, window, out: AnalyzerOutput) -> dict[str, tuple[list[str], str]]:
    """The derived signals and the plots of a score with a prediction; returns axis ->
    (its signals, its plot id) for the axes plotted."""
    p = score.prediction
    if p is None:
        return {}
    w = score.windows
    rotational = [axis for axis in _ROTATIONAL
                  if _scored(score.axes[axis]) and _CHANNEL[axis] in p.measured
                  and axis in w.rate_end_err]
    thrust = _scored(score.axes["thrust"]) and "z" in p.measured
    if not rotational and not thrust:
        return {}

    def pair(axis: str) -> list[str]:
        ch = _CHANNEL[axis]
        refs = []
        ok = np.isfinite(p.measured[ch]) & np.isfinite(p.predicted[ch])
        t_ch = p.t[ok] if not ok.all() else p.t
        for kind, source in (("measured", p.measured), ("predicted", p.predicted)):
            ref = f"derived:validation.{ch}.{kind}"
            y_ch = source[ch][ok] if not ok.all() else source[ch]
            out.derived[ref.removeprefix("derived:")] = Signal(ref, t_ch, y_ch,
                                                               _CHANNEL_UNIT[ch])
            refs.append(ref)
        return refs

    scored = _scored_signal(score.spans)
    out.derived["validation.scored"] = scored
    scored_panel = PlotPanel("scored", [scored.name], ["scored"])
    labels = ["measured", "predicted"]
    plotted: dict[str, tuple[list[str], str]] = {}
    if rotational:
        panels, errors = [], []
        for axis in rotational:
            refs = pair(axis)
            panels.append(PlotPanel(f"{axis} angular acceleration [rad/s^2]", refs, labels))
            ref = f"derived:validation.{axis}.rate_error"
            out.derived[ref.removeprefix("derived:")] = Signal(ref, w.t1, w.rate_end_err[axis],
                                                               "rad/s")
            errors.append(ref)
            plotted[axis] = ([*refs, ref], "validation.rates")
        panels.append(PlotPanel("rate error at each window's end [rad/s]", errors,
                                list(rotational)))
        panels.append(scored_panel)
        out.plots.append(PlotSpec("validation.rates", "validation",
                                  "Angular acceleration: model against the flight", panels,
                                  window))
    if thrust:
        refs = pair("thrust")
        out.plots.append(PlotSpec("validation.thrust", "validation",
                                  "Thrust: model against the flight", [
                                      PlotPanel("body z specific force [m/s^2]", refs, labels),
                                      scored_panel], window))
        plotted["thrust"] = (refs, "validation.thrust")
    return plotted


# --- the results block -----------------------------------------------------------------------


def _block(ctx: AnalysisContext, score) -> dict:
    def entry(s) -> dict:
        return dataclasses.asdict(s)

    return {
        "model_sha256": ctx.model_sha256,
        "scope": score.scope,
        "scope_note": score.scope_note,
        "scored_s": float(score.scored_s),
        "spans": [[float(a), float(b)] for a, b in score.spans],
        "trim": [None if v is None else float(v) for v in score.trim],
        "trim_source": score.trim_source,
        "axes": {axis: entry(s) for axis, s in score.axes.items()},
        "regimes": {regime: {axis: entry(s) for axis, s in scores.items()}
                    for regime, scores in score.regimes.items()},
    }


# --- the analyzer ----------------------------------------------------------------------------


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    if ctx.model is None:
        raise NotApplicable("no model file given")
    score = scoring.score_log(ctx, ctx.model, ctx.log_sha256)
    out = AnalyzerOutput()
    extent = _extent(score.spans)
    plotted = _plots(score, extent, out)
    scope_signals = ["derived:validation.scored"] if "validation.scored" in out.derived else []
    out.findings.append(Finding("validation.scope", "validation", "info", "What was scored",
                                score.scope_note, None, "", None, None, extent, scope_signals,
                                measures={"validation.in_sample": 1.0}))
    out.findings.extend(_finding(ctx, score, axis, plotted) for axis in _AXES)
    out.measures.update(_measures(score))
    out.validation = _block(ctx, score)
    return out


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


MEASURES = (
    *(_flight(f"validation.{axis}_error", "",
              f"The model's {axis} rate error over the measured rate's motion, integrated over "
              "1 s windows (level 2, normalised; 0 is perfect)") for axis in _ROTATIONAL),
    *(_flight(f"validation.{axis}_accel_error", "",
              f"The model's {axis} angular acceleration error over the measured's spread "
              "(level 1, normalised)") for axis in _ROTATIONAL),
    _flight("validation.thrust_bias_pct", "%",
            "The model's mean body z specific force from the measured, % of it (positive: the "
            "model predicts more thrust)"),
    _flight("validation.thrust_error", "",
            "The model's body z specific force error over the measured's spread (level 1, "
            "normalised; only when the summed command varied)"),
    _flight("validation.drag_error", "",
            "The model's body x and y specific force error with its drag coefficients held "
            "(level 1, normalised)"),
    _flight("validation.windows", "", "The 1 s windows the model was scored on"),
    _flight("validation.in_sample", "",
            "1 when the rotational and thrust scores are on data the fit saw (an in-sample log, "
            "or one not matched to the model's flights), else 0"),
)

ANALYZER = Analyzer("model_validation", "validation", ("multicopter", "fixed_wing", "vtol"),
                    CANONICALS, run, MEASURES)
