"""The drag job: EKF2's multirotor drag coefficients and the wind, fitted from a flight.

One analyzer, drag_fit, for multicopters. With a grade of A, B or C it gives the fit (graded,
with the wind, airspeed, residual and biases), the body x and y ballistic coefficients (with
CdA and drag in N when the mass is known, and Cd with a reference area) and the momentum drag
coefficient, each with its 95 % interval, and drag.ekf2: the EKF2 drag parameters it proposes
(at A or B only, with the grade and a note for each value that is not simply the fit's)
next to the ones the log flew with, a warning when drag fusion was on with values more than a
factor of 2 off. With no grade it gives one finding, drag.not_measured:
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
from . import fixed_wing, power, vertical
from .fit import RHO_REF, DragFit, fit_drag
from .grade import Grade, explained, grade
from .limits import EKF2_LIMITS, FLOWN_MS, beyond_ekf2, body_resolved
from .limits import flown as was_flown
from .samples import DragSamples, prepare_samples
from .tilt import TILT_WARN_PCT, TiltCheck, steady_seconds, tilt_check

WHAT_TO_FLY = ("To measure drag, fly straight legs at several speeds, out and back on two "
               "perpendicular lines, at several headings (or with sideways legs too), so the "
               "air moves along both body axes, on a calm day, above 10 m.")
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
    "air.true_airspeed",
)))

# EKF2_LIMITS (the range PX4 accepts for each proposed parameter) lives in limits.py, beside
# the rule that counts a BCOEF beyond it as not resolved; it is re-exported here.
MISMATCH_FACTOR = 2.0  # a flown value further than this from the proposal (either way) warns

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


def _param(value: float) -> str:
    """A parameter value as `param set` takes it: the shortest float32 text, no exponent, no
    trailing zeros (ULog parameters are float32, so a logged 0.15 reads 0.15)."""
    return np.format_float_positional(np.float32(value), trim="-")


def _listed(items: list[str]) -> str:
    return items[0] if len(items) == 1 else ", ".join(items[:-1]) + " and " + items[-1]


def _from_deg(wind_ne: np.ndarray) -> int:
    """The direction the wind comes from, degrees clockwise from north (meteorological)."""
    toward = math.degrees(math.atan2(float(wind_ne[1]), float(wind_ne[0])))
    return round(toward + 180.0) % 360


def _hull(s: DragSamples) -> tuple[float, float]:
    return (s.stretches[0][0], s.stretches[-1][1])


def _where(wind_ne: np.ndarray) -> str:
    return f"{float(math.hypot(*wind_ne)):.1f} m/s from {_from_deg(wind_ne)}°"


def _autopilot_drag_wind(s: DragSamples) -> np.ndarray | None:
    """The autopilot's mean wind (north, east) when it came from drag fusion, else None."""
    if s.wind_fusion != "drag" or s.autopilot_wind is None:
        return None
    rows = s.autopilot_wind[np.all(np.isfinite(s.autopilot_wind), axis=1)]
    return rows.mean(axis=0) if len(rows) else None


def _above(fit: DragFit, axis: str) -> tuple[float, str]:
    """The lower bound an unresolved BCOEF is shown to be above (inf when there is none), and
    its text, " (above N kg/m²)" or ""."""
    hi = fit.interval[f"k_{axis}"][1]
    if hi > 0.0:
        return 1.0 / hi, f" (above {_num(1.0 / hi)} kg/m²)"
    return math.inf, ""


def _beyond(fit: DragFit, axis: str) -> str:
    """For a BCOEF beyond EKF2's range: " (95 %: L to H kg/m², all above U, the largest
    EKF2_BCOEF_<AXIS>)"."""
    lo, hi = fit.interval[f"k_{axis}"]
    name = f"EKF2_BCOEF_{axis.upper()}"
    return (f" (95 %: {_num(1.0 / hi)} to {_num(1.0 / lo)} kg/m², all above "
            f"{_param(EKF2_LIMITS[name][1])} kg/m², the largest {name})")


def _not_flown(fit: DragFit, axis: str) -> str:
    """For a body axis that was not flown: "body y was not flown (airspeed along it up to
    0.4 m/s, 95th percentile)"."""
    v = float(fit.airspeed_p95["xy".index(axis)])
    return (f"body {axis} was not flown (airspeed along it up to {v:.1f} m/s, 95th percentile, "
            f"under {FLOWN_MS:g} m/s)")


def _unresolved(fit: DragFit, axis: str) -> str:
    """Why the body drag along `axis` counts as not resolved, one sentence without its period."""
    name = f"BCOEF_{axis.upper()}"
    if not was_flown(fit, axis):
        return (f"{name} not measured: {_not_flown(fit, axis)}, so its drag cannot be read; fly "
                f"legs with the air along body {axis} too (sideways, or at several headings)")
    if beyond_ekf2(fit, axis):
        return (f"{name} not resolved for EKF2{_beyond(fit, axis)}: the drag along body {axis} "
                f"that grows with the square of the airspeed is below what EKF2_{name} can "
                "represent")
    _, above = _above(fit, axis)
    return (f"{name} not resolved at the speeds flown{above}: the drag along body {axis} that "
            "grows with the square of the airspeed is too small to tell from none")


# --- what the analyzer gives -----------------------------------------------------------------


def _not_measured(reason: str, window: tuple[float, float] | None) -> AnalyzerOutput:
    """The one finding at grade none, and the grade (0) as the only measure: no drag numbers."""
    detail = f"Drag not measured: {reason}. {WHAT_TO_FLY}"
    return AnalyzerOutput(findings=[Finding(
        "drag.not_measured", "drag", "info", "Drag not measured", detail, None, "", None, None,
        window, measures={"drag.grade": 1.0},
    )], measures={"drag.grade": 0.0})


def _ruled_out(g: Grade) -> str | None:
    """The reason of the first part other than the interval that grades none; None when only
    the interval (which the quick fit does not compute) could."""
    for name, letter in g.parts.items():
        if name != "interval" and letter == "none":
            return g.reasons[name]
    return None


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
        where = _where(fit.wind_ne)
        if fit.wind_mode == "autopilot":
            parts.append(f"Wind {where} on average, taken from the autopilot's airspeed fusion.")
        elif fit.wind_changing:
            off = max(math.hypot(w_n - fit.wind_ne[0], w_e - fit.wind_ne[1])
                      for _, _, w_n, w_e in fit.wind_windows)
            parts.append(f"Wind {where} on average, solved with the drag but changing: a "
                         f"stretch differed by {off:.1f} m/s.")
        else:
            parts.append(f"Wind {where}, solved with the drag and steady.")
    autopilot = _autopilot_drag_wind(s)
    if autopilot is not None:  # its wind rests on the coefficients the log flew with
        parts.append(f"The autopilot's wind, from drag fusion with the coefficients the log "
                     f"flew with: {_where(autopilot)} on average.")
    p95 = fit.airspeed_p95
    parts.append(f"Airspeed up to {p95[0]:.1f} m/s along body x and {p95[1]:.1f} m/s along "
                 "body y (95th percentile).")
    parts.append(f"Residual {fit.residual_rms:.2f} m/s²: the fit explains "
                 f"{explained(fit)} of the body x, y specific force.")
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
    if not body_resolved(fit)[key]:
        return None, _unresolved(fit, axis) + "."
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


def _proposals(fit: DragFit) -> tuple[dict[str, float], list[str]]:
    """The proposed parameters (BCOEF to 3 significant figures, MCOEF to 2, each clamped into
    EKF2_LIMITS; an unresolved BCOEF is its upper limit) and a sentence for each value that is
    not simply the fit's. MCOEF is above 0 at A or B (a 0 has no relative interval and grades
    none), and 2 significant figures keep it so: never the 0.00 that turns momentum drag off."""
    proposals: dict[str, float] = {}
    notes: list[str] = []

    def clamped(name: str, value: float, fitted: float, unit: str) -> float:
        lo, hi = EKF2_LIMITS[name]
        if lo <= value <= hi:
            return value
        end, which = (hi, "upper") if value > hi else (lo, "lower")
        notes.append(f"{name} is held at its {which} limit, {_param(end)}: the fit gives "
                     f"{_num(fitted)} {unit}.")
        return end

    resolved = body_resolved(fit)
    for axis, (_, i, _, _) in _AXES.items():
        name = f"EKF2_BCOEF_{axis.upper()}"
        if resolved[f"k_{axis}"]:
            bcoef = 1.0 / float(fit.k[i])
            proposals[name] = clamped(name, float(f"{bcoef:.3g}"), bcoef, "kg/m²")
        else:
            proposals[name] = EKF2_LIMITS[name][1]
            if not was_flown(fit, axis):
                why = f"was not measured: {_not_flown(fit, axis)}"
            elif beyond_ekf2(fit, axis):
                why = f"is below what it can represent{_beyond(fit, axis)}"
            else:
                why = f"was not resolved at the speeds flown{_above(fit, axis)[1]}"
            notes.append(f"{name} is its upper limit, {_param(proposals[name])}: the body {axis} "
                         f"drag {why}.")
    proposals["EKF2_MCOEF"] = clamped("EKF2_MCOEF", float(f"{fit.mcoef:.2g}"), fit.mcoef, "1/s")
    proposals["EKF2_DRAG_CTRL"] = 1.0
    return proposals, notes


def _ratio_text(name: str, flown: float, proposed: float, model: str) -> str | None:
    """Why `flown` is more than MISMATCH_FACTOR from `proposed`, or None when it is not; 0 turns
    the `model` off in EKF2."""
    if flown <= 0.0:
        if proposed <= 0.0:
            return None
        return (f"{name} (flown 0, which turns the {model} model off, where "
                f"{_param(proposed)} is proposed)")
    if proposed <= 0.0:
        return f"{name} (flown {_param(flown)}, where 0 is proposed)"
    ratio = flown / proposed
    if ratio > MISMATCH_FACTOR:
        return f"{name} (flown {_param(flown)}, {ratio:.1f} times the proposed {_param(proposed)})"
    if ratio < 1.0 / MISMATCH_FACTOR:
        return (f"{name} (flown {_param(flown)}, {1.0 / ratio:.1f} times less than the proposed "
                f"{_param(proposed)})")
    return None


def _mismatches(fit: DragFit, proposals: dict[str, float], flown: dict[str, float]) -> list[str]:
    """The flown parameters more than MISMATCH_FACTOR from the proposal. A flown BCOEF of 0
    claims no body drag, so it matches an unresolved one; any other is compared with the
    bound the flight shows it above (capped at the upper limit, which is the proposal), and
    is off only when under half of it: it claims more body drag than the flight shows. A body
    axis that was not flown shows nothing, so its BCOEF is not compared."""
    found: list[str] = []
    resolved = body_resolved(fit)
    for axis in _AXES:
        name = f"EKF2_BCOEF_{axis.upper()}"
        if name not in flown or not was_flown(fit, axis):
            continue
        value = flown[name]
        if resolved[f"k_{axis}"]:
            text = _ratio_text(name, value, proposals[name], f"body {axis} drag")
            if text is not None:
                found.append(text)
            continue
        above, _ = _above(fit, axis)
        bound = min(above, EKF2_LIMITS[name][1])
        if 0.0 < value < bound / MISMATCH_FACTOR:
            shown = f"above {_num(above)} kg/m²" if math.isfinite(above) else "not resolved"
            found.append(f"{name} (flown {_param(value)}, under half of {_num(bound)} kg/m², "
                         f"where the flight shows the body {axis} BCOEF {shown})")
    if "EKF2_MCOEF" in flown:
        text = _ratio_text("EKF2_MCOEF", flown["EKF2_MCOEF"], proposals["EKF2_MCOEF"],
                           "momentum drag")
        if text is not None:
            found.append(text)
    return found


def _ekf2(
    ctx: AnalysisContext, s: DragSamples, fit: DragFit, g: Grade, out: AnalyzerOutput
) -> Finding:
    """The drag.ekf2 finding (and, at A or B, the proposals into `out`): the proposed values
    next to the ones the log flew with; a warning when drag fusion was on and one is more than
    a factor of 2 off."""
    params = ctx.log.params
    flown = {name: float(params[name]) for name in EKF2_LIMITS if name in params}
    fusion_on = flown.get("EKF2_DRAG_CTRL", 0.0) > 0.0
    log_parts = []
    if flown:
        log_parts.append("The log flew with "
                         + _listed([f"{name} {_param(v)}" for name, v in flown.items()]) + ".")
    missing = [name for name in EKF2_LIMITS if name not in flown]
    if missing:
        log_parts.append(_listed(missing) + (" is" if len(missing) == 1 else " are")
                         + " not in the log.")
    if "EKF2_DRAG_CTRL" in flown:
        log_parts.append("Drag fusion was on, so the autopilot estimated the wind with its drag "
                         "coefficients." if fusion_on else
                         "Drag fusion was off, so the autopilot did not use its drag coefficients.")

    level = "info"
    if g.letter not in ("A", "B"):
        parts = [f"No EKF2 drag parameters proposed: they are proposed only at grade A or B, "
                 f"and this fit is grade {g.letter} ({g.reason}).", *log_parts]
    else:
        proposals, notes = _proposals(fit)
        out.proposals.update(proposals)
        out.proposal_notes.extend([f"From the drag fit, grade {g.letter}.", *notes])
        parts = ["Proposed " + _listed([f"{name} {_param(v)}" for name, v in proposals.items()])
                 + ".", *notes, *log_parts]
        off = _mismatches(fit, proposals, flown)
        if off:
            parts.append(f"More than a factor of {MISMATCH_FACTOR:g} from the proposal: "
                         + "; ".join(off) + ".")
            if fusion_on:
                level = "warning"
                skew = "Such a mismatch skews the wind the autopilot estimates"
                autopilot = _autopilot_drag_wind(s)
                if autopilot is not None and fit.wind_mode == "solved":
                    diff = math.hypot(*(autopilot - fit.wind_ne))
                    skew += (f": its mean wind differed from the solved one by {diff:.1f} "
                             "m/s")
                parts.append(skew + ".")
            else:
                parts.append("That matters once drag fusion is on.")
    return Finding("drag.ekf2", "drag", level, "EKF2 drag parameters", " ".join(parts), None,
                   "", None, None, _hull(s), [])


def _tilt_finding(check: TiltCheck, s: DragSamples) -> Finding:
    """drag.tilt_check: the fit's drag against the attitude's; a warning when they disagree by
    more than TILT_WARN_PCT with an interval that excludes 0."""
    lo, hi = check.interval_pct
    off = (lo > 0.0 or hi < 0.0) and abs(check.agreement_pct) > TILT_WARN_PCT
    detail = (f"The fitted drag is {check.agreement_pct:+.1f} % from the drag the attitude "
              f"shows, gravity's body x, y component, g·sin(tilt) in size (95 %: {lo:+.1f} to "
              f"{hi:+.1f} %), over {steady_seconds(check):.0f} s of steady level flight.")
    if off:
        detail += (" They should agree: the accelerometer scale or the fit is off, and the tilt "
                   "does not use the accelerometer.")
    return Finding("drag.tilt_check", "drag", "warning" if off else "info", "Tilt cross-check",
                   detail, check.agreement_pct, "%", None, None, _hull(s), [])


def _measured(ctx: AnalysisContext, s: DragSamples, fit: DragFit, g: Grade) -> AnalyzerOutput:
    out = AnalyzerOutput()
    window = _hull(s)
    u = fit.air_xy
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

    # drag.ekf2 (no measures: no check sets its level)
    out.findings.append(_ekf2(ctx, s, fit, g, out))

    # drag.tilt_check: absent without enough steady level flight
    check = tilt_check(s, fit)
    if check is not None:
        out.findings.append(_tilt_finding(check, s))

    if fit.wind_ne is not None:
        out.measures["drag.wind_speed_ms"] = float(math.hypot(*fit.wind_ne))
        # the components, for the vehicle model's body z air velocity (spectra-flight model)
        out.measures["drag.wind_north_ms"] = float(fit.wind_ne[0])
        out.measures["drag.wind_east_ms"] = float(fit.wind_ne[1])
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
    reason = _ruled_out(grade(quick, s))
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
    _flight("drag.wind_north_ms", "m/s",
            "Mean wind during the drag fit, north component (toward north)"),
    _flight("drag.wind_east_ms", "m/s",
            "Mean wind during the drag fit, east component (toward east)"),
    _flight("drag.airspeed_max_ms", "m/s",
            "Highest airspeed along a body axis in the drag fit (95th percentile)"),
    _flight("drag.fit_rms_ms2", "m/s^2", "RMS residual of the drag fit, per body axis"),
    _flight("drag.grade", "",
            "Grade of the drag fit: 3 = A, 2 = B, 1 = C, 0 = none"),
)

ANALYZER = Analyzer("drag_fit", "drag", ("multicopter",), CANONICALS, run, MEASURES)

ANALYZERS: list[Analyzer] = [ANALYZER, power.ANALYZER, vertical.ANALYZER, fixed_wing.ANALYZER]
