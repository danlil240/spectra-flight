"""The drag job: EKF2's multirotor drag coefficients and the wind, fitted from a flight.

One analyzer, drag_fit, for multicopters. With a grade of A, B or C it gives the fit (graded,
with the wind, airspeed, residual and biases), the body x and y ballistic coefficients (with
CdA and drag in N when the mass is known, and Cd with a reference area) and the momentum drag
coefficient, each with its 95 % interval. With no grade it gives one finding, drag.not_measured:
why, and what to fly. The fit is first run without its bootstrap: when the speed or the residual
already rules a grade out, the intervals are not worth computing.
"""

from __future__ import annotations

import math

import numpy as np

from ... import topic_map
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo
from .fit import RHO_REF, DragFit, _outer_solve, _Problem, fit_drag
from .grade import _PARTS, Grade, grade
from .samples import DragSamples, prepare_samples

WHAT_TO_FLY = ("To measure drag, fly straight legs at several speeds, out and back on two "
               "perpendicular lines, nose first, on a calm day, above 10 m.")
BIAS_BOARD_MS2 = 0.1  # m/s^2, about 0.6 deg of board tilt: a bias above it names SENS_BOARD_*
CURVE_BIN_MS = 0.5  # m/s, the airspeed bins of the drag curves
CURVE_MIN_SAMPLES = 20  # a bin with fewer samples is left out
DRAG_SPEEDS_MS = (5.0, 10.0)  # the drag in N is given at these airspeeds
RHO_SEA_LEVEL = 1.225  # kg/m^3, for the drag in N
G = 9.80665  # m/s^2

CANONICALS = tuple(dict.fromkeys((
    *(f"attitude.q{i}" for i in range(4)),
    *(f"specific_force.{axis}" for axis in "xyz"),
    *(f"velocity.{axis}" for axis in "xyz"),
    "position.z",
    *(f"rate.{axis}.measured" for axis in topic_map.AXES),
    "air.rho",
    "wind.north",
    "wind.east",
)))

_AXES = {"x": ("front", 0, "SENS_BOARD_Y_OFF", "pitch"), "y": ("side", 1, "SENS_BOARD_X_OFF",
                                                                "roll")}


# --- formatting ------------------------------------------------------------------------------


def _num(value: float) -> str:
    """Three significant figures, without an exponent."""
    if not math.isfinite(value):
        return str(value)
    if abs(value) >= 100.0:
        return f"{value:.0f}"
    return f"{value:#.3g}"


def _from_deg(wind_ne: np.ndarray) -> int:
    """The direction the wind comes from, degrees clockwise from north (meteorological)."""
    toward = math.degrees(math.atan2(float(wind_ne[1]), float(wind_ne[0])))
    return round(toward + 180.0) % 360


def _hull(s: DragSamples) -> tuple[float, float]:
    return (s.stretches[0][0], s.stretches[-1][1])


# --- what the analyzer gives -----------------------------------------------------------------


def _not_measured(reason: str, window: tuple[float, float] | None) -> AnalyzerOutput:
    detail = f"Drag not measured: {reason}. {WHAT_TO_FLY}"
    return AnalyzerOutput(findings=[Finding(
        "drag.not_measured", "drag", "info", "Drag not measured", detail, None, "", None, None,
        window, measures={"drag.grade": 1.0},
    )])


def _ruled_out(fit: DragFit, s: DragSamples, g: Grade) -> str | None:
    """The reason of the first part other than the interval that grades none; None when only
    the interval (which the quick fit does not compute) could."""
    for name, letter in g.parts.items():
        if name != "interval" and letter == "none":
            return _PARTS[name](fit, s)[1]
    return None


def _air(fit: DragFit, s: DragSamples) -> np.ndarray:
    """The body x, y air velocity (n, 2) with the fit's wind. Without separation the fit still
    solved a wind for the speed-squared term but does not report it: it is solved again."""
    p = _Problem(s)
    if fit.wind_mode == "autopilot":
        wind = np.asarray(s.autopilot_wind, dtype=np.float64)
    elif fit.wind_ne is not None:
        wind = fit.wind_ne
    else:
        wind = _outer_solve(p)
    return p.air(wind).T


def _constant(fit: DragFit) -> np.ndarray:
    return fit.bias if fit.bias is not None else fit.offset


def _curve(u: np.ndarray, f: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """f averaged in CURVE_BIN_MS bins of u, bins with CURVE_MIN_SAMPLES or more: (centres
    ascending, means)."""
    idx = np.floor(u / CURVE_BIN_MS).astype(np.int64)
    bins, inverse, counts = np.unique(idx, return_inverse=True, return_counts=True)
    means = np.bincount(inverse, weights=f) / counts
    keep = counts >= CURVE_MIN_SAMPLES
    return (bins[keep] + 0.5) * CURVE_BIN_MS, means[keep]


def _fit_finding(fit: DragFit, s: DragSamples, g: Grade) -> str:
    """The drag.fit detail: the grade, the wind, the airspeed, the residual and the biases."""
    if g.letter == "A":
        parts = ["Grade A."]
    elif g.limiting == "wind":  # the wind sentence says why
        parts = [f"Grade {g.letter}, set by the wind."]
    else:
        parts = [f"Grade {g.letter}: {g.reason}."]
    if fit.wind_mode == "not_separated":
        parts.append(f"Wind not separated from sensor bias: the yaw spread was only "
                     f"{fit.yaw_spread:.2f}, so the legs need flying at several headings to "
                     "tell the two apart.")
    else:
        speed = float(math.hypot(*fit.wind_ne))
        where = f"{speed:.1f} m/s from {_from_deg(fit.wind_ne)}°"
        if fit.wind_mode == "autopilot":
            parts.append(f"Wind {where} on average, taken from the autopilot's airspeed fusion.")
        elif fit.wind_changing:
            off = max(math.hypot(w_n - fit.wind_ne[0], w_e - fit.wind_ne[1])
                      for _, _, w_n, w_e in fit.wind_windows)
            parts.append(f"Wind {where} on average, solved with the drag but changing: a "
                         f"stretch differed by {off:.1f} m/s.")
        else:
            parts.append(f"Wind {where}, solved with the drag and steady.")
    p95 = fit.airspeed_p95
    parts.append(f"Airspeed up to {p95[0]:.1f} m/s along body x and {p95[1]:.1f} m/s along "
                 "body y (95th percentile).")
    parts.append(f"Residual {fit.residual_rms:.2f} m/s²: the fit explains "
                 f"{math.floor(max(fit.r2, 0.0) * 100):.0f} % of the body x, y specific force.")
    c = _constant(fit)
    x, y = (f"{round(float(v), 2) + 0.0:+.2f}" for v in c)  # + 0.0: no "-0.00"
    if fit.bias is None:
        parts.append(f"Offsets (accelerometer bias and wind together) x {x}, y {y} m/s².")
    else:
        parts.append(f"Accelerometer bias x {x}, y {y} m/s².")
        # a changing wind leaks into the biases: then they do not point at the board
        for axis, (_, i, param, turn) in _AXES.items():
            if abs(c[i]) > BIAS_BOARD_MS2 and not fit.wind_changing:
                deg = math.degrees(math.asin(min(abs(float(c[i])) / G, 1.0)))
                parts.append(f"The {axis} bias is about {deg:.1f}° of board {turn}: check the "
                             f"board alignment ({param}) or the level calibration.")
    return " ".join(parts)


def _body(
    axis: str, fit: DragFit, ctx: AnalysisContext, out: AnalyzerOutput
) -> tuple[float | None, str]:
    """BCOEF along one body axis and its detail; publishes its measures into `out`."""
    side, i, _, _ = _AXES[axis]
    name = f"BCOEF_{axis.upper()}"
    key = f"k_{axis}"
    if not fit.resolved[key]:
        hi = fit.interval[key][1]
        above = f" (above {_num(1.0 / hi)} kg/m²)" if hi > 0.0 else ""
        return None, (f"{name} not resolved at the speeds flown{above}: the drag along body "
                      f"{axis} that grows with the square of the airspeed is too small to tell "
                      "from none.")
    bcoef = 1.0 / float(fit.k[i])
    lo, hi = fit.interval[key]
    out.measures[f"drag.bcoef_{axis}"] = bcoef
    text = [f"{name} {_num(bcoef)} kg/m² (95 %: {_num(1.0 / hi)} to {_num(1.0 / lo)})"]
    data = ctx.vehicle_data
    mass = data.mass_kg if data is not None else None
    if mass is None:
        text.append("no CdA or Cd without the mass (mass_kg in the vehicle file, or --mass-kg)")
        return bcoef, "; ".join(text) + "."
    cda = mass / bcoef
    out.measures[f"drag.cda_{axis}_m2"] = cda
    drag_n = [0.5 * RHO_SEA_LEVEL * cda * v * v + mass * fit.mcoef * v for v in DRAG_SPEEDS_MS]
    text.append(f"CdA {cda:.3f} m² with {mass:g} kg, so a drag of {drag_n[0]:.2f} N at "
                f"{DRAG_SPEEDS_MS[0]:g} m/s and {drag_n[1]:.2f} N at {DRAG_SPEEDS_MS[1]:g} m/s "
                f"(sea-level air, momentum drag included)")
    area = getattr(data, f"area_{side}_m2")
    if area is None:
        text.append(f"no Cd: the vehicle file gives no reference_area_m2.{side}")
    else:
        cd = cda / area
        out.measures[f"drag.cd_{axis}"] = cd
        text.append(f"Cd {cd:.2f} on reference_area_m2.{side} = {area:g} m²")
    return bcoef, "; ".join(text) + "."


def _momentum(fit: DragFit, s: DragSamples) -> str:
    lo, hi = fit.interval["mcoef"]
    rho = float(np.mean(s.rho))
    if s.rho_source == "logged":
        density = (f"scaled by √(ρ/{RHO_REF:g}) as EKF2 does, with the logged air density "
                   f"(mean {rho:.3f} kg/m³)")
    else:
        density = (f"the air density was not logged, so {rho:g} kg/m³ was assumed and the "
                   f"√(ρ/{RHO_REF:g}) correction is 1")
    return f"MCOEF {_num(fit.mcoef)} 1/s (95 %: {_num(lo)} to {_num(hi)}); {density}."


def _measured(ctx: AnalysisContext, s: DragSamples, fit: DragFit, g: Grade) -> AnalyzerOutput:
    out = AnalyzerOutput()
    window = _hull(s)
    u = _air(fit, s)
    c = _constant(fit)
    derived = {"drag.airspeed": Signal("derived:drag.airspeed", s.t, np.hypot(u[:, 0], u[:, 1]),
                                       "m/s")}
    for axis, (_, i, _, _) in _AXES.items():
        derived[f"drag.f_{axis}.measured"] = Signal(
            f"derived:drag.f_{axis}.measured", s.t, s.f_xy[:, i], "m/s^2")
        derived[f"drag.f_{axis}.predicted"] = Signal(
            f"derived:drag.f_{axis}.predicted", s.t, fit.predicted[:, i], "m/s^2")
    out.derived.update(derived)

    # drag.fit
    fit_refs = [f"derived:drag.f_{axis}.{kind}" for axis in "xy"
                for kind in ("measured", "predicted")]
    out.plots.append(PlotSpec("drag.fit", "drag", "Drag fit", [
        PlotPanel("body x specific force [m/s^2]", fit_refs[:2], ["measured", "fitted"]),
        PlotPanel("body y specific force [m/s^2]", fit_refs[2:], ["measured", "fitted"]),
        PlotPanel("airspeed [m/s]", ["derived:drag.airspeed"], ["airspeed"]),
    ], window))
    out.findings.append(Finding(
        "drag.fit", "drag", "info", "Drag fit", _fit_finding(fit, s, g), float(g.score), "",
        None, None, window, [*fit_refs, "derived:drag.airspeed"], "drag.fit",
        measures={"drag.grade": 1.0},
    ))

    # drag.body.x, drag.body.y
    for axis, (_, i, _, _) in _AXES.items():
        bcoef, detail = _body(axis, fit, ctx, out)
        fid = f"drag.body.{axis}"
        title = f"Body {axis} drag"
        plot = None
        centres, binned = _curve(u[:, i], s.f_xy[:, i] - c[i])
        if len(centres):
            _, fitted = _curve(u[:, i], fit.predicted[:, i] - c[i])
            refs = [f"derived:drag.curve_{axis}.binned", f"derived:drag.curve_{axis}.fitted"]
            for ref, y in zip(refs, (binned, fitted), strict=True):
                out.derived[ref.removeprefix("derived:")] = Signal(ref, centres, y, "m/s^2")
            out.plots.append(PlotSpec(fid, "drag", title, [PlotPanel(
                f"body {axis} drag [m/s^2]", refs, ["measured (binned)", "fitted"],
                x="airspeed")], window))
            plot = fid
        out.findings.append(Finding(
            fid, "drag", "info", title, detail, bcoef, "kg/m²", None, None, window,
            [f"derived:drag.f_{axis}.measured"], plot, measures={f"drag.bcoef_{axis}": 1.0},
        ))

    # drag.momentum
    out.measures["drag.mcoef"] = fit.mcoef
    out.findings.append(Finding(
        "drag.momentum", "drag", "info", "Momentum drag", _momentum(fit, s), fit.mcoef, "1/s",
        None, None, window, [], measures={"drag.mcoef": 1.0},
    ))

    if fit.wind_ne is not None:
        out.measures["drag.wind_speed_ms"] = float(math.hypot(*fit.wind_ne))
    out.measures["drag.airspeed_max_ms"] = float(max(fit.airspeed_p95))
    out.measures["drag.fit_rms_ms2"] = fit.residual_rms
    out.measures["drag.grade"] = float(g.score)
    return out


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    """drag.not_measured when there are no samples or the grade is none; otherwise the fit,
    the body drag along x and y, and the momentum drag. Never NotApplicable: on a multicopter,
    saying why drag was not measured is the answer."""
    s, why = prepare_samples(ctx)
    if s is None:
        return _not_measured(why, None)
    quick = fit_drag(s, bootstrap=0)
    reason = _ruled_out(quick, s, grade(quick, s))
    if reason is not None:
        return _not_measured(reason, _hull(s))
    fit = fit_drag(s)
    g = grade(fit, s)
    if g.letter == "none":
        return _not_measured(g.reason, _hull(s))
    return _measured(ctx, s, fit, g)


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


MEASURES = (
    _flight("drag.bcoef_x", "kg/m^2", "Ballistic coefficient along body x (EKF2_BCOEF_X)"),
    _flight("drag.bcoef_y", "kg/m^2", "Ballistic coefficient along body y (EKF2_BCOEF_Y)"),
    _flight("drag.mcoef", "1/s", "Momentum drag coefficient (EKF2_MCOEF)"),
    _flight("drag.cda_x_m2", "m^2", "Drag area along body x: the mass over BCOEF_X"),
    _flight("drag.cda_y_m2", "m^2", "Drag area along body y: the mass over BCOEF_Y"),
    _flight("drag.cd_x", "", "Drag coefficient along body x, on the front reference area"),
    _flight("drag.cd_y", "", "Drag coefficient along body y, on the side reference area"),
    _flight("drag.wind_speed_ms", "m/s", "Mean wind speed during the drag fit"),
    _flight("drag.airspeed_max_ms", "m/s",
            "Highest airspeed along a body axis in the drag fit (95th percentile)"),
    _flight("drag.fit_rms_ms2", "m/s^2", "RMS residual of the drag fit, per body axis"),
    _flight("drag.grade", "",
            "Grade of the drag fit: 3 = A, 2 = B, 1 = C; absent when there is no grade"),
)

ANALYZER = Analyzer("drag_fit", "drag", ("multicopter",), CANONICALS, run, MEASURES)

ANALYZERS: list[Analyzer] = [ANALYZER]
