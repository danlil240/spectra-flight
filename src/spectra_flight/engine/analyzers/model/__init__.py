"""The model job: the multicopter's reduced-form physical model, identified from the log.

One analyzer, vehicle_model, for multicopters (docs/design/2026-11-22-vehicle-model-multicopter.md,
"Outputs"). It fits the model to the log's samples (samples.py, fit.py), grades each coefficient
(grade.py) and gives:

- findings model.thrust (thrust per kg at full command, in newtons with the mass, the thrust
  curve, the voltage exponent and the body z drag), model.motor (delay and lag, or their sum),
  model.roll, model.pitch and model.yaw (control effectiveness, damping, the inertia when it
  follows, the trim, and where the rotor geometry came from), model.hover_check (the model's
  hover ESC command, as the thrust demand it is under the flown THR_MDL_FAC, against PX4's
  hover thrust estimate; a warning over HOVER_WARN_PCT apart, or when the model cannot hover),
  with a measured inertia in the vehicle file, model.inertia_check (a warning over
  INERTIA_WARN_PCT apart) and, when an effectiveness comes out negative clear of 0 (no
  physical vehicle's: the rotor positions, spins or order do not match the motors),
  model.rotor_check (a warning). Every other finding is info. A coefficient graded none says
  why, and what to fly where flying would mend it;
- measures for every determined coefficient (a measure that is not determined is absent);
- plots model.rates (measured and predicted angular acceleration per axis) and model.thrust
  (body z specific force, measured and predicted, and the summed command), from the fit's
  filtered curves of the first (only) flight;
- proposals THR_MDL_FAC (the thrust curve's a) and MPC_THR_HOVER (the hover thrust demand
  under the proposed THR_MDL_FAC, or the flown one when a is held at it), only
  at grade A or B, with notes;
- the results file's `model` block: every coefficient with its value, interval, grade,
  source, unit and note.

Not a multicopter, no actuator_motors, tilted rotors, a rotor count the vehicle file does not
match, or samples the fit cannot use: not applicable, with the reason.

The fit uses every usable sample at the full rate, as `spectra-flight model` does (under a minute
on the slowest public log). With `analyze --fit fast` it runs at FAST_FIT_RATE_HZ and on at most
FAST_MAX_FIT_S of the flight: the windows with the most motor activity (the commands choose,
never the response). The thrust finding says so then.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np

from ... import topic_map
from ...air_velocity import resolve_wind
from ...results import Finding, PlotPanel, PlotSpec
from ...rotors import GeometryError, hover_rotor_geometry, rotor_geometry
from ...signals import Signal
from ...vehicle_file import VehicleData
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from .fit import FIT_RATE_HZ, KEYS, ModelFit, fit_model
from .grade import (
    INERTIA_CURVE_HELD_REASON,
    LAG_SPLIT_REASON,
    NEGATIVE_EFFECTIVENESS,
    CoefficientGrade,
    G,
    excitation,
    grade_fit,
    hover_command,
    inertia,
    thrust_demand,
)
from .samples import MAX_ROTORS, ModelSamples, model_samples

# The fast fit's settings (the fit's cost is its outer search, about linear in the samples
# fitted; the number of resamples barely counts). The record has what it costs in accuracy.
FAST_FIT_RATE_HZ = 100.0  # the floor of the fit's rate (fit.FIT_RATE_HZ is 250)
FAST_MAX_FIT_S = 240.0  # s of samples fitted at most
FAST_WINDOW_S = 20.0  # s, the windows a longer flight is chosen from

HOVER_WARN_PCT = 10.0  # PX4's hover estimate further from the model's hover demand warns
INERTIA_WARN_PCT = 20.0  # an identified inertia further from the measured one warns
THR_MDL_FAC_NOTE = 0.1  # a flown THR_MDL_FAC further from the proposal gets a note
MPC_THR_HOVER_NOTE_PCT = 10.0  # a flown MPC_THR_HOVER further from the proposal (%) gets a note
PROPOSE_AT = ("A", "B")
# The range PX4 accepts for each proposed parameter.
LIMITS = {"THR_MDL_FAC": (0.0, 1.0), "MPC_THR_HOVER": (0.1, 0.8)}

CANONICALS = tuple(dict.fromkeys((
    *(f"motors.output{i}" for i in range(MAX_ROTORS)),
    "esc.count",
    *(f"esc.rpm{i}" for i in range(MAX_ROTORS)),
    *(f"esc.voltage{i}" for i in range(MAX_ROTORS)),
    *(f"esc.current{i}" for i in range(MAX_ROTORS)),
    *(f"esc.temperature{i}" for i in range(MAX_ROTORS)),
    *(f"esc.actuator_function{i}" for i in range(MAX_ROTORS)),
    *(f"esc.timestamp{i}" for i in range(MAX_ROTORS)),
    *(f"rate.{axis}.measured" for axis in topic_map.AXES),
    *(f"rate.{axis}.setpoint" for axis in topic_map.AXES),
    *(f"angular_accel.{axis}" for axis in "xyz"),
    "specific_force.z",
    *(f"attitude.q{i}" for i in range(4)),
    *(f"velocity.{axis}" for axis in "xyz"),
    "position.z",
    "battery.voltage",
    "hover_thrust",
    "hover_thrust.valid",
    "wind.north",
    "wind.east",
    "air.true_airspeed",
)))

UNITS = {
    "thrust_per_kg": "m/s^2", "a": "", "c": "", "tau_d": "s", "tau_m": "s", "lag_total": "s",
    "eff_x": "rad/s^2/m", "eff_y": "rad/s^2/m", "eff_z": "rad/s^2",
    "damp_x": "1/s", "damp_y": "1/s", "damp_z": "1/s",
    "speed_x": "rad/s^2/(m/s)", "speed_y": "rad/s^2/(m/s)", "mu_z": "1/s",
    "thrust_max": "N", "inertia_xx": "kg m^2", "inertia_yy": "kg m^2", "inertia_zz": "kg m^2",
}
_ORDER = ("A", "B", "C", "none")
# name, axis of the coefficients, inertia, the fit's channel
_ROTATIONAL = (("roll", "x", "xx", "x"), ("pitch", "y", "yy", "y"), ("yaw", "z", "zz", "yaw"))
_CHANNEL_UNIT = {"z": "m/s^2", "x": "rad/s^2", "y": "rad/s^2", "yaw": "rad/s^2"}


# --- formatting ------------------------------------------------------------------------------


def _sig(value: float, digits: int = 3) -> str:
    """`digits` significant figures, without an exponent (and never "-0")."""
    if value == 0.0 or not math.isfinite(value):
        return "0" if value == 0.0 else str(value)
    rounded = round(value, digits - 1 - math.floor(math.log10(abs(value))))
    if rounded == 0.0:
        return "0"
    decimals = max(0, digits - 1 - math.floor(math.log10(abs(rounded))))
    return f"{round(rounded, decimals) + 0.0:.{decimals}f}"


def _param(value: float) -> str:
    """A parameter value as `param set` takes it (ULog parameters are float32)."""
    return np.format_float_positional(np.float32(value), trim="-")


def _ok(g: CoefficientGrade) -> bool:
    return g.grade != "none"


def _worst(*grades: str) -> str:
    return max(grades, key=_ORDER.index)


def _reason(fit: ModelFit, grades: dict[str, CoefficientGrade], key: str) -> str | None:
    """The grade's reason, the fit's caveat on the interval and its note on a coefficient
    pinned at a bound, each once; None for none of them."""
    parts = [r for r in (grades[key].reason,) if r]
    for note in (fit.notes.get(key), fit.at_bound.get(key)):
        if note and not any(note in p for p in parts):
            parts.append(note)
    return "; ".join(parts) or None


def _fixed(value: float, decimals: int) -> str:
    text = f"{value:.{decimals}f}"
    return text.lstrip("-") if float(text) == 0.0 else text


def _interval(fit: ModelFit, key: str, scale: float, digits: int) -> str:
    """" (90 %: L to H)", with one decimal more than the value shows (an interval can be
    narrower than the value's last figure); "" without an interval."""
    lo, hi = fit.intervals[key]
    if not (math.isfinite(lo) and math.isfinite(hi)) or lo == hi:
        return ""
    ref = abs(fit.values[key] * scale) or max(abs(lo), abs(hi)) * scale
    decimals = max(0, digits - math.floor(math.log10(ref))) if ref > 0.0 else 2
    return f" (90 %: {_fixed(lo * scale, decimals)} to {_fixed(hi * scale, decimals)})"


def _r2(fit: ModelFit, channel: str, what: str) -> str:
    r2 = fit.r2.get(channel, math.nan)
    return f"R² {r2:.2f} on the {what} (filtered)" if math.isfinite(r2) else ""


def _coefficient(fit: ModelFit, grades: dict[str, CoefficientGrade], key: str, label: str,
                 unit: str = "", scale: float = 1.0, digits: int = 3) -> str:
    """"label V unit (90 %: L to H), grade G[: why]", or "label not determined: why" (with what
    to fly, from the grade) when the coefficient is held, not finite or graded none."""
    g, value = grades[key], fit.values[key]
    why = _reason(fit, grades, key) or "not determined"
    if key in fit.held or not math.isfinite(value) or not _ok(g):
        return f"{label} {why}" if why.startswith("not determined") else (
            f"{label} not determined: {why}")
    text = f"{label} {_sig(value * scale, digits)}{unit}{_interval(fit, key, scale, digits)}, "
    text += f"grade {g.grade}"
    return text + (f": {_reason(fit, grades, key)}" if _reason(fit, grades, key) else "")


def _graded(fit: ModelFit, grades: dict[str, CoefficientGrade], key: str) -> str:
    """"graded G[: why]"."""
    why = _reason(fit, grades, key)
    return f"graded {grades[key].grade}" + (f": {why}" if why else "")


def _sentences(parts: list[str]) -> str:
    return " ".join(p[0].upper() + p[1:] + ("" if p.endswith(".") else ".") for p in parts if p)


# --- the fast fit's samples -------------------------------------------------------------------


def limited(s: ModelSamples, max_s: float | None = None
            ) -> tuple[ModelSamples, float, float]:
    """The samples the fast fit uses, the seconds they hold and the seconds
    of all the samples. All of them when they hold at most `max_s`; otherwise the
    FAST_WINDOW_S windows (cut within each stretch; a stretch's remnant shorter than a
    window joins the window before it) with the most motor activity, the summed variance of
    the commands, as many as fit in `max_s`, in time order (at least one). The selection is
    on the input (the commands), not the response. A window apart from the one before it in
    the stretch starts a new stretch. `max_s` None: FAST_MAX_FIT_S."""
    max_s = FAST_MAX_FIT_S if max_s is None else max_s
    rate = s.rate_hz if s.rate_hz > 0.0 else 1.0
    total = len(s.t) / rate
    if total <= max_s:
        return s, total, total
    starts = np.concatenate([[0], np.flatnonzero(np.diff(s.stretch)) + 1])
    ends = np.append(starts[1:], len(s.t)) - 1
    since = s.t - s.t[starts][s.stretch]
    whole = np.floor((s.t[ends] - s.t[starts]) / FAST_WINDOW_S).astype(np.int64)
    local = np.floor(since / FAST_WINDOW_S).astype(np.int64)
    local = np.minimum(local, np.maximum(whole[s.stretch] - 1, 0))  # the remnant joins
    key = s.stretch.astype(np.int64) * (int(local.max()) + 1) + local
    _, window, counts = np.unique(key, return_inverse=True, return_counts=True)
    score = np.zeros(len(counts))
    for i in range(s.u.shape[1]):
        mean = np.bincount(window, s.u[:, i]) / counts
        score += np.bincount(window, s.u[:, i] ** 2) / counts - mean ** 2
    order = np.argsort(-score, kind="stable")
    seconds = counts[order] / rate
    take = order[: max(1, int(np.searchsorted(np.cumsum(seconds), max_s, side="right")))]
    idx = np.flatnonzero(np.isin(window, take))
    new = np.concatenate([[True], (np.diff(idx) > 1) | (np.diff(s.stretch[idx]) != 0)])
    kept = dataclasses.replace(
        s, t=s.t[idx], u=s.u[idx], w=s.w[idx], wdot=s.wdot[idx], f_z=s.f_z[idx],
        w_z=s.w_z[idx], voltage=None if s.voltage is None else s.voltage[idx],
        w_sp=None if s.w_sp is None else s.w_sp[idx],
        v_xy=None if s.v_xy is None else s.v_xy[idx],
        esc_rpm=None if s.esc_rpm is None else s.esc_rpm[idx],
        esc_voltage=None if s.esc_voltage is None else s.esc_voltage[idx],
        esc_current=None if s.esc_current is None else s.esc_current[idx],
        esc_temperature=None if s.esc_temperature is None else s.esc_temperature[idx],
        stretch=(np.cumsum(new) - 1).astype(np.int64),
    )
    return kept, len(idx) / rate, total


# --- the findings ----------------------------------------------------------------------------


def hover_finding(thrust_per_kg: float, a: float, n_rotors: int, estimate: float | None,
                  window: tuple[float, float] | None, thr_mdl_fac: float = 0.0
                  ) -> tuple[Finding, dict[str, float]]:
    """model.hover_check and its measures: the model's hover ESC command f^-1(g / (N T_max/m))
    as the thrust demand it is under the flown THR_MDL_FAC (actuator_motors' units, which PX4's
    hover thrust estimate is in), against that estimate; a warning over HOVER_WARN_PCT apart,
    or when the model's thrust at full command is under the weight."""
    command = hover_command(thrust_per_kg, a, n_rotors)
    title = "Hover cross-check"
    if not math.isfinite(command) or command > 1.0:
        detail = (f"The model says the vehicle cannot hover: at full command its {n_rotors} "
                  f"rotors give {_sig(n_rotors * thrust_per_kg, 2)} m/s², under g "
                  f"({G:.2f} m/s²). The thrust per kg is too low for this flight: check the "
                  "motor commands and the fit.")
        return Finding("model.hover_check", "model", "warning", title, detail, None, "%", None,
                       None, window, []), {}
    measures = {"model.hover_command": command}
    demand = thrust_demand(command, thr_mdl_fac)
    said = (f"The model hovers at an ESC command of {command:.3f}, a thrust demand of "
            f"{demand:.3f} with the flown THR_MDL_FAC {_param(thr_mdl_fac)}")
    if estimate is None:
        detail = (f"{said}; PX4's hover thrust estimate (hover_thrust_estimate) is not in the "
                  "log, so there is nothing to check it against.")
        return Finding("model.hover_check", "model", "info", title, detail, None, "%", None,
                       None, window, []), measures
    pct = 100.0 * (estimate - demand) / demand
    measures["model.hover_error_pct"] = pct
    warn = abs(pct) > HOVER_WARN_PCT
    detail = (f"{said}; PX4's hover thrust estimate is {estimate:.3f} (the median where it is "
              f"valid), {pct:+.1f} % from it.")
    if warn:
        detail += (f" Over {HOVER_WARN_PCT:g} % apart: the thrust model and PX4's hover estimate "
                   "disagree.")
    return Finding("model.hover_check", "model", "warning" if warn else "info", title, detail,
                   pct, "%", None, None, window, [], measures={"model.hover_error_pct": 1.0}
                   ), measures


def _mass_text(data) -> str:
    where = {"file": "from the vehicle file", "override": "from --mass-kg"}.get(
        data.mass_source or "", "given")
    return f"{data.mass_kg:g} kg {where}"


def _thrust(ctx: AnalysisContext, fit: ModelFit, grades: dict[str, CoefficientGrade],
            n_rotors: int, exc: dict[str, float], fitted_s: float, total_s: float,
            out: AnalyzerOutput) -> tuple[str, float | None]:
    """The model.thrust detail and value; publishes its measures into `out`."""
    data = ctx.vehicle_data
    mass = data.mass_kg if data is not None else None
    t = fit.values["thrust_per_kg"]
    parts = [_coefficient(fit, grades, "thrust_per_kg", "thrust per kg at full command",
                          " m/s² per rotor", digits=2)]
    parts.append(_r2(fit, "z", "body z specific force"))
    value = None
    if _ok(grades["thrust_per_kg"]):
        value = t
        out.measures["model.thrust_per_kg"] = t
        if mass is not None:
            out.measures["model.thrust_max_n"] = t * mass
            parts.append(f"with {_mass_text(data)}, that is {_sig(t * mass, 2)} N per rotor at "
                         f"full command, {_sig(n_rotors * t * mass, 2)} N for the {n_rotors}")
        else:
            parts.append("no newtons without the mass (mass_kg in the vehicle file, or "
                         "--mass-kg)")
    curve = _coefficient(fit, grades, "a", "thrust curve a")
    if "a" not in fit.held and _ok(grades["a"]):
        out.measures["model.thrust_curve_a"] = fit.values["a"]
        curve = curve.replace("thrust curve a", "thrust curve f(u) = (1 − a)·u + a·u² with a", 1)
    parts.append(curve)
    exponent = _coefficient(fit, grades, "c", "voltage exponent c")
    if "c" not in fit.held and _ok(grades["c"]):
        exponent = exponent.replace("voltage exponent c", "voltage factor (V/V_ref)^c with c", 1)
    parts.append(exponent)
    parts.append(_coefficient(fit, grades, "mu_z", "body z drag", " 1/s"))
    if math.isfinite(exc["thrust"]):
        parts.append(f"the summed command spanned {exc['thrust']:.2f} of its range per rotor "
                     "(1st to 99th percentile)")
    if fit.regressor_source == "esc_rpm":
        parts.append(
            "thrust and torque regressors used measured esc_status rotor speed squared (ω²)"
        )
    if ctx.fit == "fast":
        most = (f", on the {fitted_s:.0f} s with the most motor activity of the {total_s:.0f} s "
                "usable" if fitted_s < total_s else "")
        parts.append(f"a fast fit: at {FAST_FIT_RATE_HZ:.0f} Hz or the next rate up{most}; the "
                     "accurate one uses all of it at the full rate")
    return _sentences(parts), value


def _motor(fit: ModelFit, grades: dict[str, CoefficientGrade], out: AnalyzerOutput
           ) -> tuple[str, float | None]:
    """The model.motor detail and value (ms); publishes its measures into `out`."""
    parts = [_coefficient(fit, grades, "lag_total", "motor delay plus lag", " ms", 1000.0)]
    value = None
    if "lag_total" in fit.held or not _ok(grades["lag_total"]):
        return _sentences(parts), None
    value = fit.values["lag_total"] * 1000.0
    out.measures["model.lag_total_s"] = fit.values["lag_total"]
    if fit.lag_split:
        parts.append(_coefficient(fit, grades, "tau_d", "delay", " ms", 1000.0) + "; "
                     + _coefficient(fit, grades, "tau_m", "lag", " ms", 1000.0))
        for key, name in (("tau_d", "model.delay_s"), ("tau_m", "model.motor_tau_s")):
            if _ok(grades[key]):
                out.measures[name] = fit.values[key]
    else:
        parts.append(f"not split into delay and lag: {LAG_SPLIT_REASON}")
    if fit.motor_asymmetric and fit.tau_m_up is not None and fit.tau_m_down is not None:
        out.measures["model.motor_tau_up_s"] = fit.tau_m_up
        out.measures["model.motor_tau_down_s"] = fit.tau_m_down
        parts.append(
            f"asymmetric lag: spin-up {fit.tau_m_up * 1000.0:.1f} ms, "
            f"spin-down {fit.tau_m_down * 1000.0:.1f} ms"
        )
    if fit.esc_motor is not None:
        em = fit.esc_motor
        out.measures["model.esc_rpm_r2"] = em.r2
        out.measures["model.omega_max_rad_s"] = em.omega_max_rad_s
        if fit.regressor_source == "esc_rpm":
            parts.append(
                f"identified directly from esc_status RPM ({em.esc_rate_hz:.0f} Hz, "
                f"u→ω R² {em.r2:.3f}, RMS {em.rms_rpm:.0f} RPM, "
                f"ω_max {em.omega_max_rad_s:.0f} rad/s)"
            )
    if not any(_ok(grades[f"eff_{axis}"]) for axis in "xyz") and fit.regressor_source != "esc_rpm":
        parts.append("the lag comes from the vertical steps only (the thrust channel): roll, "
                     "pitch and yaw were not excited enough to fix it")
    return _sentences(parts), value


def identified_inertia(fit: ModelFit, grades: dict[str, CoefficientGrade], mass: float | None,
                       geometry, kappa: float | None) -> dict[str, tuple[float | None, str]]:
    """grade.inertia, kept only where the thrust per kg and the axis's effectiveness are
    graded A, B or C; an identified one carries the effectiveness's caveat (fit.notes), as it
    follows from it, and says so when the thrust curve it rests on is assumed."""
    out = inertia(fit, mass, geometry, kappa)
    for axis in "xyz":
        value, why = out[axis * 2]
        if value is None:
            continue
        if not _ok(grades["thrust_per_kg"]):
            out[axis * 2] = (None, "thrust per kg is not determined")
        elif not _ok(grades[f"eff_{axis}"]):
            out[axis * 2] = (None, f"eff_{axis} is not determined")
        else:
            caveats = [fit.notes.get(f"eff_{axis}"),
                       INERTIA_CURVE_HELD_REASON if "a" in fit.held else None]
            out[axis * 2] = (value, "; ".join([why, *(c for c in caveats if c)]))
    return out


def _geometry_text(geometry, axis: str) -> str:
    """Where the rotor geometry the axis's torque regressor uses comes from."""
    where = ("the vehicle file (rotor_positions_m)" if geometry.source == "vehicle_file" else
             "the log's allocation parameters (CA_ROTORn_PX/PY)")
    text = f"rotor positions from {where}"
    return text + ", spins from CA_ROTORn_KM" if axis == "z" else text


def _rotor_check(fit: ModelFit, grades: dict[str, CoefficientGrade], geometry, window
                 ) -> Finding | None:
    """model.rotor_check, a warning: an effectiveness that came out negative, clear of 0 (its
    grade says so), which is no physical vehicle's: the rotor geometry the fit was given does
    not match the motors. None when no effectiveness is."""
    wrong = [(name, axis) for name, axis, _, _ in _ROTATIONAL
             if grades[f"eff_{axis}"].reason == NEGATIVE_EFFECTIVENESS[f"eff_{axis}"]]
    if not wrong:
        return None
    parts = [f"the {name} effectiveness came out negative "
             f"({_sig(fit.values[f'eff_{axis}'])}"
             f"{' rad/s² per m' if axis != 'z' else ' rad/s²'}; "
             f"{_geometry_text(geometry, axis)})" for name, axis in wrong]
    detail = (_sentences(parts) + " A negative effectiveness is no physical vehicle's: the "
              "rotor positions, their spins or their order do not match the motors "
              "(actuator_motors' outputs are in PX4's rotor order, CA_ROTORn). Check the "
              "vehicle file's rotor_positions_m and the log's CA_ROTORn_PX/PY/KM; the "
              "effectiveness and the inertia that would follow are not reported.")
    return Finding("model.rotor_check", "model", "warning", "Rotor geometry check", detail,
                   None, "", None, None, window, [])


def measured_inertia(data) -> dict[str, float]:
    if data is None:
        return {}
    found = {axis: getattr(data, f"inertia_{axis}_kg_m2") for axis in ("xx", "yy", "zz")}
    return {axis: float(v) for axis, v in found.items() if v is not None}


def _rotational(name: str, axis: str, ii: str, channel: str, fit: ModelFit,
                grades: dict[str, CoefficientGrade], identified: dict, measured: dict,
                exc: dict[str, float], geometry, out: AnalyzerOutput
                ) -> tuple[str, float | None]:
    unit = " rad/s² per m of rotor arm" if axis != "z" else " rad/s²"
    eff = f"eff_{axis}"
    parts = [_coefficient(fit, grades, eff, f"{name} effectiveness at full command", unit)]
    value = None
    if eff not in fit.held and _ok(grades[eff]):
        value = fit.values[eff]
        out.measures[f"model.{name}_effectiveness"] = value
    parts.append(_coefficient(fit, grades, f"damp_{axis}", "damping", " 1/s"))
    if axis != "z":
        across = {"x": "sideways", "y": "forward"}[axis]
        parts.append(_coefficient(fit, grades, f"speed_{axis}", "speed stability",
                                  f" rad/s² per m/s of {across} speed"))
        if f"speed_{axis}" not in fit.held and _ok(grades[f"speed_{axis}"]):
            out.measures[f"model.{name}_speed_stability"] = fit.values[f"speed_{axis}"]
    parts.append(_r2(fit, channel, f"{name} angular acceleration"))
    parts.append(_geometry_text(geometry, axis))
    if fit.method.get(channel) == "instruments":
        parts.append("fitted by instrumental variables on the rate setpoint, against the bias "
                     "the rate loop's feedback of gyro noise gives least squares (first-stage F "
                     f"{fit.first_stage_f.get(channel, math.nan):.0f})")
    if f"damp_{axis}" not in fit.held and _ok(grades[f"damp_{axis}"]):
        out.measures[f"model.{name}_damping"] = fit.values[f"damp_{axis}"]
    inertia_value, why = identified[ii]
    if inertia_value is not None:
        out.measures[f"model.inertia_{ii}"] = inertia_value
        parts.append(f"so I_{ii} {_sig(inertia_value)} kg m² ({why})")
    else:
        parts.append(f"no inertia I_{ii}: {why}")
    if ii in measured:
        parts.append(f"the vehicle file measures I_{ii} {_sig(measured[ii])} kg m²")
    i = "xyz".index(axis)
    trim = float(fit.trims[0][i]) if fit.trims else math.nan
    if math.isfinite(trim) and _ok(grades[eff]):
        parts.append(f"trim {round(trim, 2) + 0.0:+.2f} rad/s² (centre of gravity, a bent arm)")
    if math.isfinite(exc[name]):
        parts.append(f"excitation {exc[name]:.1f} (the torque term's spread over the residual "
                     "noise)")
    return _sentences(parts), value


def _inertia_check(identified: dict, measured: dict, window) -> Finding | None:
    """model.inertia_check: the identified inertia against the vehicle file's measured one; a
    warning over INERTIA_WARN_PCT apart. None without a measured inertia."""
    if not measured:
        return None
    parts, worst = [], None
    for ii, m in measured.items():
        value, why = identified[ii]
        if value is None:
            parts.append(f"I_{ii} measured {_sig(m)} kg m², not identified ({why})")
            continue
        pct = 100.0 * (value - m) / m
        parts.append(f"I_{ii} identified {_sig(value)} against the measured {_sig(m)} kg m², "
                     f"{pct:+.0f} %")
        if worst is None or abs(pct) > abs(worst):
            worst = pct
    warn = worst is not None and abs(worst) > INERTIA_WARN_PCT
    detail = ("The inertia that follows from the control effectiveness against the vehicle "
              "file's inertia_kg_m2: " + "; ".join(parts) + ".")
    if warn:
        curve = any(INERTIA_CURVE_HELD_REASON in identified[ii][1] for ii in measured)
        detail += (f" Over {INERTIA_WARN_PCT:g} % apart: "
                   f"{'the assumed thrust curve (a is held, not fitted), ' if curve else ''}"
                   "the effectiveness, the rotor positions, torque_to_thrust_m, the mass or the "
                   "measured inertia is off.")
    return Finding("model.inertia_check", "model", "warning" if warn else "info",
                   "Inertia cross-check", detail, worst, "%", None, None, window, [])


# --- proposals -------------------------------------------------------------------------------


def _clamped(name: str, value: float, notes: list[str]) -> float:
    lo, hi = LIMITS[name]
    if lo <= value <= hi:
        return value
    end = hi if value > hi else lo
    notes.append(f"{name} is held at {'its upper' if value > hi else 'its lower'} limit, "
                 f"{_param(end)}: the model gives {value:.2f}.")
    return end


def _proposals(ctx: AnalysisContext, fit: ModelFit, grades: dict[str, CoefficientGrade],
               hover: float | None, out: AnalyzerOutput) -> None:
    """THR_MDL_FAC and MPC_THR_HOVER into `out`, each at grade A or B only, with notes."""
    params = ctx.log.params
    proposals: dict[str, float] = {}
    notes: list[str] = []
    ga, gt = grades["a"], grades["thrust_per_kg"]
    if ga.grade in PROPOSE_AT:
        a = _clamped("THR_MDL_FAC", round(fit.values["a"], 2), notes)
        proposals["THR_MDL_FAC"] = a
        flown = params.get("THR_MDL_FAC")
        if flown is not None and abs(flown - a) > THR_MDL_FAC_NOTE:
            notes.append(f"THR_MDL_FAC: the log flew {_param(flown)}, {abs(flown - a):.2f} from "
                         "the thrust curve the flight shows.")
    else:
        notes.append("THR_MDL_FAC not proposed (only at grade A or B): the thrust curve's a is "
                     f"{_graded(fit, grades, 'a')}.")
    held_a = "a" in fit.held
    if gt.grade not in PROPOSE_AT:
        notes.append("MPC_THR_HOVER not proposed (only at grade A or B): the thrust per kg is "
                     f"{_graded(fit, grades, 'thrust_per_kg')}.")
    elif ga.grade not in PROPOSE_AT and not held_a:
        notes.append("MPC_THR_HOVER not proposed (only at grade A or B): the thrust curve's a "
                     f"is {_graded(fit, grades, 'a')}.")
    elif hover is None:
        notes.append("MPC_THR_HOVER not proposed: the model cannot hover.")
    else:
        # MPC_THR_HOVER is a thrust demand: the hover ESC command through the THR_MDL_FAC it
        # goes with, the proposed one, or the flown one when a is held at it
        fac = proposals.get("THR_MDL_FAC", fit.values["a"])
        value = _clamped("MPC_THR_HOVER", round(thrust_demand(hover, fac), 2), notes)
        proposals["MPC_THR_HOVER"] = value
        which = "the proposed" if "THR_MDL_FAC" in proposals else "the log's"
        notes.append(f"MPC_THR_HOVER is the hover ESC command {hover:.3f} as a thrust demand "
                     f"with {which} THR_MDL_FAC {_param(fac)}.")
        flown = params.get("MPC_THR_HOVER")
        if flown is not None and abs(flown - value) > MPC_THR_HOVER_NOTE_PCT / 100.0 * value:
            notes.append(f"MPC_THR_HOVER: the log flew {_param(flown)}, "
                         f"{100.0 * (flown - value) / value:+.0f} % from the proposed.")
    if proposals:
        graded = {"THR_MDL_FAC": f"a grade {ga.grade}",
                  "MPC_THR_HOVER": f"thrust per kg grade {gt.grade}"}
        notes.insert(0, "From the vehicle model: " + ", ".join(
            f"{name} ({graded[name]})" for name in proposals) + ".")
    out.proposals.update(proposals)
    out.proposal_notes.extend(notes)


# --- the results block -----------------------------------------------------------------------


def _entry(value, interval, grade, source: str, unit: str, note: str | None) -> dict:
    finite = value is not None and math.isfinite(value)
    if interval is not None and not all(math.isfinite(v) for v in interval):
        interval = None
    return {"value": float(value) if finite else None,
            "interval": None if interval is None else [float(interval[0]), float(interval[1])],
            "grade": grade, "source": source, "unit": unit, "note": note}


def coefficient_block(data: VehicleData | None, fit: ModelFit,
                      grades: dict[str, CoefficientGrade], identified: dict, measured: dict
                      ) -> dict[str, dict]:
    """The results file's `model` block (and the model file's coefficients, model.build): every
    coefficient's value, interval, grade, source ("identified", "held", "measured" or
    "not_determined"), unit and note. `data` is the vehicle file's content (one mass for all the
    flights fitted), `identified` and `measured` the inertia (identified_inertia,
    measured_inertia)."""
    block: dict[str, dict] = {}
    keep_unsplit_lag = (
        not fit.lag_split
        and _ok(grades["lag_total"])
        and math.isfinite(fit.values.get("tau_d", math.nan))
        and math.isfinite(fit.values.get("tau_m", math.nan))
        and fit.values["tau_d"] >= 0.0
        and fit.values["tau_m"] > 0.002
    )
    for key in KEYS:
        g, why = grades[key], _reason(fit, grades, key)
        if key in fit.held:
            block[key] = _entry(fit.values[key], None, "none", "held", UNITS[key], why)
        elif key in ("tau_d", "tau_m") and keep_unsplit_lag:
            kept_note = f"kept alongside lag_total: {why}" if why else "kept alongside lag_total"
            block[key] = _entry(fit.values[key], None, "none", "held", UNITS[key], kept_note)
        elif not _ok(g) or not math.isfinite(fit.values[key]):
            block[key] = _entry(None, None, "none", "not_determined", UNITS[key], why)
        else:
            lo, hi = fit.intervals[key]
            block[key] = _entry(fit.values[key], None if lo == hi else (lo, hi), g.grade,
                                "identified", UNITS[key], why)
    mass = data.mass_kg if data is not None else None
    thrust = block["thrust_per_kg"]
    if mass is None or thrust["value"] is None:
        why = "needs the vehicle's mass (--mass-kg or the vehicle file)" if mass is None else (
            "thrust per kg is not determined")
        block["thrust_max"] = _entry(None, None, "none", "not_determined", "N", why)
    else:
        interval = thrust["interval"]
        block["thrust_max"] = _entry(
            thrust["value"] * mass, None if interval is None else [v * mass for v in interval],
            thrust["grade"], "identified", "N", f"with mass {_mass_text(data)}")
    kappa = data.torque_to_thrust_m if data is not None else None
    kappa_source = (
        data.field_sources.get("torque_to_thrust_m", "vehicle_file")
        if data is not None
        else "vehicle_file"
    )
    for axis in "xyz":
        ii = axis * 2
        value, why = identified[ii]
        interval, grade = None, "none"
        if value is not None:
            grade = _worst(grades["thrust_per_kg"].grade, grades[f"eff_{axis}"].grade)
            if axis == "z" and kappa_source == "catalog_bench":
                grade = _worst(grade, "B")
                why = f"{why}; uses catalog bench torque_to_thrust (capped at grade B)"
            elif axis == "z" and kappa_source == "catalog_derived":
                grade = _worst(grade, "C")
                why = (
                    f"{why}; uses catalog-derived torque_to_thrust (capped at grade C; "
                    "measure on a thrust stand for higher confidence)"
                )
            t_lo, t_hi = fit.intervals["thrust_per_kg"]
            e_lo, e_hi = fit.intervals[f"eff_{axis}"]
            k = mass * (kappa if axis == "z" else 1.0)
            if e_lo > 0.0 and t_lo != t_hi:
                interval = (t_lo * k / e_hi, t_hi * k / e_lo)
        if ii in measured:
            m = measured[ii]
            note = (f"identified {_sig(value)} kg m² ({why}), {100.0 * (value - m) / m:+.0f} % "
                    "from the measured") if value is not None else f"not identified: {why}"
            block[f"inertia_{ii}"] = _entry(m, None, None, "measured", "kg m^2", note)
        elif value is None:
            block[f"inertia_{ii}"] = _entry(None, None, "none", "not_determined", "kg m^2", why)
        else:
            block[f"inertia_{ii}"] = _entry(value, interval, grade, "identified", "kg m^2", why)
    return block


# --- the analyzer ----------------------------------------------------------------------------


def _plots(fit: ModelFit, s: ModelSamples, window, out: AnalyzerOutput) -> dict[str, list[str]]:
    """The derived signals and the plots; returns each channel's references."""
    refs: dict[str, list[str]] = {}
    for ch, (t, measured, predicted) in fit.curves.items():
        pair = []
        for kind, y in (("measured", measured), ("predicted", predicted)):
            ref = f"derived:model.{ch}.{kind}"
            out.derived[ref.removeprefix("derived:")] = Signal(ref, t, y, _CHANNEL_UNIT[ch])
            pair.append(ref)
        refs[ch] = pair
    command = "derived:model.command_sum"
    out.derived["model.command_sum"] = Signal(command, s.t, s.u.sum(axis=1), "")
    labels = ["measured", "predicted"]
    if all(ch in refs for ch in ("x", "y", "yaw")):
        out.plots.append(PlotSpec("model.rates", "model", "Angular acceleration: model", [
            PlotPanel(f"{name} angular acceleration [rad/s^2]", refs[ch], labels)
            for name, _, _, ch in _ROTATIONAL], window))
    if "z" in refs:  # fit.curves leaves out a channel whose coefficient is nan
        out.plots.append(PlotSpec("model.thrust", "model", "Thrust: model", [
            PlotPanel("body z specific force [m/s^2]", refs["z"], labels),
            PlotPanel("summed command", [command], ["summed command"]),
        ], window))
        refs["z"] = [*refs["z"], command]
    return refs


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    try:
        if ctx.vehicle.vtol_type is not None:
            geometry = hover_rotor_geometry(ctx.log.params, ctx.vehicle_data)[0]
        else:
            geometry = rotor_geometry(ctx.log.params, ctx.vehicle_data)
    except GeometryError as error:
        raise NotApplicable(str(error)) from error
    wind_est = resolve_wind(ctx, allow_drag_fit=True)
    samples = model_samples(ctx, wind_est.wind_ne)
    if wind_est.wind_series is not None and wind_est.wind_t is not None:
        samples = model_samples(ctx, wind_est.at(samples.t))
    fast = ctx.fit == "fast"
    fit_samples, fitted_s, total_s = limited(samples, None if fast else math.inf)
    try:
        fit = fit_model([(fit_samples, geometry)],
                        fit_rate_hz=FAST_FIT_RATE_HZ if fast else FIT_RATE_HZ)
    except ValueError as error:
        raise NotApplicable(f"the model could not be fitted: {error}") from error
    grades = grade_fit(fit)
    exc = excitation(fit, [(fit_samples, geometry)])
    data = ctx.vehicle_data
    mass = data.mass_kg if data is not None else None
    kappa = data.torque_to_thrust_m if data is not None else None
    identified = identified_inertia(fit, grades, mass, geometry, kappa)
    measured = measured_inertia(data)
    n_rotors = geometry.count
    window = (float(samples.t[0]), float(samples.t[-1]))

    out = AnalyzerOutput()
    refs = _plots(fit, fit_samples, window, out)
    rates_plot = "model.rates" if any(p.id == "model.rates" for p in out.plots) else None

    detail, value = _thrust(ctx, fit, grades, n_rotors, exc, fitted_s, total_s, out)
    if wind_est.wind_ne is not None:
        detail = f"{detail} Air velocity uses {wind_est.source} wind."
    out.findings.append(Finding(
        "model.thrust", "model", "info", "Thrust", detail, value, "m/s²", None, None, window,
        refs.get("z", []), "model.thrust" if "z" in refs else None,
        measures={"model.thrust_per_kg": 1.0} if value is not None else {}))
    detail, value = _motor(fit, grades, out)
    out.findings.append(Finding(
        "model.motor", "model", "info", "Motor response", detail, value, "ms", None, None,
        window, [], measures={"model.lag_total_s": 1000.0} if value is not None else {}))
    for name, axis, ii, ch in _ROTATIONAL:
        detail, value = _rotational(name, axis, ii, ch, fit, grades, identified, measured, exc,
                                    geometry, out)
        unit = "rad/s²/m" if axis != "z" else "rad/s²"
        measure = f"model.{name}_effectiveness"
        out.findings.append(Finding(
            f"model.{name}", "model", "info", f"{name.capitalize()} model", detail, value, unit,
            None, None, window, refs.get(ch, []), rates_plot,
            measures={measure: 1.0} if value is not None else {}))

    hover = None
    if _ok(grades["thrust_per_kg"]):
        finding, measures = hover_finding(fit.values["thrust_per_kg"], fit.values["a"],
                                          n_rotors, samples.hover_thrust, window,
                                          samples.thr_mdl_fac)
        out.measures.update(measures)
        hover = measures.get("model.hover_command")
    else:
        finding = Finding(
            "model.hover_check", "model", "info", "Hover cross-check",
            "No hover cross-check: the thrust per kg is not determined.", None, "%", None, None,
            window, [])
    out.findings.append(finding)
    for check in (_inertia_check(identified, measured, window),
                  _rotor_check(fit, grades, geometry, window)):
        if check is not None:
            out.findings.append(check)

    _proposals(ctx, fit, grades, hover, out)
    out.model = coefficient_block(data, fit, grades, identified, measured)
    return out


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


MEASURES = (
    _flight("model.thrust_per_kg", "m/s^2",
            "One rotor's thrust at full command per kg of the vehicle (T_max/m)"),
    _flight("model.thrust_max_n", "N", "One rotor's thrust at full command (needs the mass)"),
    _flight("model.thrust_curve_a", "", "Thrust curve shape a in f(u) = (1 - a) u + a u^2"),
    _flight("model.lag_total_s", "s", "Motor delay plus lag"),
    _flight("model.motor_tau_s", "s", "Motor lag time constant (when the flight splits it)"),
    _flight("model.motor_tau_up_s", "s", "Motor spin-up time constant (when asymmetric)"),
    _flight("model.motor_tau_down_s", "s", "Motor spin-down time constant (when asymmetric)"),
    _flight("model.delay_s", "s", "Motor command delay (when the flight splits it)"),
    _flight("model.esc_rpm_r2", "", "Direct ESC RPM model R^2 (u -> omega)"),
    _flight(
        "model.omega_max_rad_s", "rad/s",
        "Estimated full-command rotor angular speed at V_ref",
    ),
    _flight("model.roll_effectiveness", "rad/s^2/m", "Roll control effectiveness, T_max/I_xx"),
    _flight("model.pitch_effectiveness", "rad/s^2/m",
            "Pitch control effectiveness, T_max/I_yy"),
    _flight("model.yaw_effectiveness", "rad/s^2",
            "Yaw control effectiveness, T_max kappa/I_zz"),
    _flight("model.roll_damping", "1/s", "Roll rate damping"),
    _flight("model.pitch_damping", "1/s", "Pitch rate damping"),
    _flight("model.yaw_damping", "1/s", "Yaw rate damping"),
    _flight("model.roll_speed_stability", "rad/s^2/(m/s)",
            "Roll acceleration per m/s of sideways air velocity"),
    _flight("model.pitch_speed_stability", "rad/s^2/(m/s)",
            "Pitch acceleration per m/s of forward air velocity"),
    _flight("model.inertia_xx", "kg m^2", "Roll moment of inertia from the effectiveness"),
    _flight("model.inertia_yy", "kg m^2", "Pitch moment of inertia from the effectiveness"),
    _flight("model.inertia_zz", "kg m^2", "Yaw moment of inertia from the effectiveness"),
    _flight("model.hover_command", "fraction",
            "The model's hover ESC command, f^-1(g / (N T_max/m))"),
    _flight("model.hover_error_pct", "%",
            "PX4's hover thrust estimate from the model's hover thrust demand, % of it"),
)

ANALYZER = Analyzer("vehicle_model", "model", ("multicopter",), CANONICALS, run, MEASURES)

from .fixed_wing import ANALYZER as FW_ANALYZER  # noqa: E402

ANALYZERS: list[Analyzer] = [ANALYZER, FW_ANALYZER]
