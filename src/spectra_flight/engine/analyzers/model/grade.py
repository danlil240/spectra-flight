"""Grades for the model's coefficients, what to fly for the parts that are not determined, and
the two checks that need only the fit: the thrust model's hover command and the inertia that
follows from the control effectiveness (docs/design/2026-11-22-vehicle-model-multicopter.md,
"Grade" and "Outputs")."""

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from ...rotors import RotorGeometry
from .fit import KEYS, SPAN_PERCENTILES, SPEED, ModelFit, excitation_signals
from .samples import ModelSamples

G = 9.80665  # m/s^2

# (grade, interval half-width relative to the value, R^2 needed); C requires a minimum R^2 on
# rotational channels (GRADE_C_MIN_R2_ROTATIONAL) so channels explaining <15% of motion cannot
# receive grade C.
_GRADES = (("A", 0.10, 0.8), ("B", 0.25, 0.6), ("C", 0.50, -math.inf))
GRADE_C_MIN_R2_ROTATIONAL = 0.15
# Graded on the interval's absolute half-width instead, against their natural scale of 1: the
# thrust curve's a (on [0, 1]) and the voltage exponent c, which can be near 0, where a width
# relative to the value means nothing (a linear vehicle's a is 0)
ABSOLUTE = ("a", "c")

LAG_SPLIT_REASON = "the flight fixes the total, not the split; sharp doublets would"
THRUST_CURVE_HELD_REASON = (
    "the thrust curve a is held (not fitted); thrust_per_kg depends on the assumed curve"
)
# (thrust_per_kg and eff_* are slopes of the curve at different commands, so its error does not
# cancel in their ratio: 25 % low on the Crazyflie 2.0 with a at 0 for the bench's 0.56)
INERTIA_CURVE_HELD_REASON = (
    "the thrust curve a is held (not fitted): the inertia depends on the assumed curve and can "
    "be 25 % or more off when that is wrong; fly vertical steps to fit it"
)
NO_INTERVALS = "no intervals (bootstrap off)"
NEGATIVE_DAMPING = "negative damping is not physical"
NEGATIVE_DRAG = "a negative body z drag is not physical"
# A negative effectiveness: the torque regressor has the wrong sign, so the geometry the fit
# was given does not describe the motors (it is no physical vehicle's)
NEGATIVE_EFFECTIVENESS = {
    **dict.fromkeys(("eff_x", "eff_y"), (
        "the effectiveness is negative: the rotor positions or their order do not match the "
        "motors (CA_ROTORn_PX/PY, or the vehicle file's rotor_positions_m, in PX4's rotor "
        "order)")),
    "eff_z": ("the effectiveness is negative: the rotor spin directions or their order do not "
              "match the motors (CA_ROTORn_KM)"),
}

WHAT_TO_FLY = {
    "thrust_curve": "climb and descend hard: the summed command must span more of its range",
    "roll": "doublets on each axis in Stabilized or Acro",
    "pitch": "doublets on each axis in Stabilized or Acro",
    "yaw": "doublets on each axis in Stabilized or Acro",
    "lag_split": "short, sharp doublets",
}

_CHANNEL = {
    "thrust_per_kg": "z", "a": "z", "c": "z", "mu_z": "z",
    "eff_x": "x", "damp_x": "x", "eff_y": "y", "damp_y": "y", "eff_z": "yaw", "damp_z": "yaw",
    "speed_x": "x", "speed_y": "y",
}
_FLY = {
    "thrust_per_kg": "thrust_curve", "a": "thrust_curve",
    "eff_x": "roll", "damp_x": "roll", "eff_y": "pitch", "damp_y": "pitch",
    "eff_z": "yaw", "damp_z": "yaw",
}
_ROTATIONAL = ("x", "y", "yaw")


@dataclass(frozen=True)
class CoefficientGrade:
    grade: str  # "A", "B", "C" or "none"
    reason: str | None


def _none(key: str, why: str) -> CoefficientGrade:
    fly = _FLY.get(key)
    return CoefficientGrade("none", f"{why}; {WHAT_TO_FLY[fly]}" if fly else why)


def _r2(fit: ModelFit, key: str) -> float:
    if (
        key in ("tau_d", "tau_m", "lag_total")
        and fit.regressor_source == "esc_rpm"
        and fit.esc_motor is not None
    ):
        return fit.esc_motor.r2
    if key in _CHANNEL:
        return fit.r2.get(_CHANNEL[key], math.nan)
    # the lag: the weakest rotational channel (the thrust balance alone when none was fitted)
    rotational = [fit.r2.get(c, math.nan) for c in _ROTATIONAL]
    rotational = [r for r in rotational if math.isfinite(r)]
    return min(rotational) if rotational else fit.r2.get("z", math.nan)


def _grade_one(fit: ModelFit, key: str) -> CoefficientGrade:
    value = fit.values[key]
    lo, hi = fit.intervals[key]
    if not (math.isfinite(value) and math.isfinite(lo) and math.isfinite(hi)):
        return _none(key, "not determined")
    if key.startswith("damp_") and value < 0.0:
        return _none(key, NEGATIVE_DAMPING)
    if key in NEGATIVE_EFFECTIVENESS and value < 0.0:
        if hi < 0.0:  # clear of 0: the geometry, which what to fly would not mend
            return CoefficientGrade("none", NEGATIVE_EFFECTIVENESS[key])
        return _none(key, f"not distinguishable from 0: its interval ({lo:.3g} to {hi:.3g}) "
                          "holds 0")
    if key == "mu_z" and value < 0.0:
        return _none(key, NEGATIVE_DRAG)
    if key in SPEED and lo <= 0.0 <= hi:  # (no rule on its sign: the rotors may sit below)
        return _none(key, f"not distinguishable from 0: its interval ({lo:.3g} to {hi:.3g}) "
                          "holds 0")
    if key in ABSOLUTE:
        half = (hi - lo) / 2.0
    else:
        half = (hi - lo) / 2.0 / abs(value) if value != 0.0 else math.inf
    r2 = _r2(fit, key)
    # a rotational channel's instruments can leave it worse than its mean: its own coefficients
    # say nothing then (not the shared lag, which the other channels fix too; nor the thrust,
    # which has no offset, so that a hover's level, not its R^2, fixes it)
    if math.isfinite(r2) and _CHANNEL.get(key) in _ROTATIONAL:
        if r2 < 0.0:
            return _none(key, f"R² {r2:.2f}: the fit explains none of the motion")
        if r2 < GRADE_C_MIN_R2_ROTATIONAL:
            return _none(key, f"R² {r2:.2f}: the fit explains too little of the motion "
                              f"(at least {GRADE_C_MIN_R2_ROTATIONAL:.0%} needed)")
    for grade, width, r2_min in _GRADES:
        if half <= width and (r2 >= r2_min if math.isfinite(r2) else grade == "C"):
            note = fit.notes.get(key)
            if note and grade != "C":  # an interval widened to a bound is not better than C
                return CoefficientGrade("C", note)
            return CoefficientGrade(grade, note)
    if half > _GRADES[-1][1]:
        return _none(key, _too_wide(key, value, lo, hi))
    return _none(key, f"R² {r2:.2f} is too low")


def _too_wide(key: str, value: float, lo: float, hi: float) -> str:
    """Why the interval is too wide for grade C, in the terms it is graded in."""
    limit = _GRADES[-1][1]
    if key in ABSOLUTE:
        return f"the interval's half-width {(hi - lo) / 2.0:.2g} is over {limit:g}"
    if value == 0.0:
        return (f"the value is 0, so its interval ({lo:.3g} to {hi:.3g}) has no width relative "
                "to it")
    return f"the interval is {100.0 * (hi - lo) / abs(value):.0f} % of the value wide"


def grade_fit(fit: ModelFit) -> dict[str, CoefficientGrade]:
    """Every coefficient's grade, from its 90 % interval and its channel's R²."""
    if all(hi == lo for lo, hi in fit.intervals.values()):
        return dict.fromkeys(KEYS, CoefficientGrade("none", NO_INTERVALS))
    out: dict[str, CoefficientGrade] = {}
    for key in KEYS:
        if key in fit.held:
            out[key] = CoefficientGrade("none", fit.held[key])
        elif key in ("tau_d", "tau_m"):
            out[key] = (_grade_one(fit, "lag_total") if fit.lag_split
                        else CoefficientGrade("none", LAG_SPLIT_REASON))
        else:
            g = _grade_one(fit, key)
            if key == "thrust_per_kg" and "a" in fit.held and g.grade in ("A", "B", "C"):
                reason = (f"{g.reason}; {THRUST_CURVE_HELD_REASON}"
                          if g.reason else THRUST_CURVE_HELD_REASON)
                g = CoefficientGrade("C", reason)
            out[key] = g
    return out


def hover_command(thrust_per_kg: float, a: float, n_rotors: int) -> float:
    """The motor command at which the thrust balances gravity: f^-1(g / (N thrust_per_kg)) for
    f(u) = (1 - a) u + a u^2."""
    y = G / (n_rotors * thrust_per_kg)
    if abs(a) < 1e-9:
        return y
    disc = (1.0 - a) ** 2 + 4.0 * a * y
    if disc < 0.0:
        return math.nan
    return (-(1.0 - a) + math.sqrt(disc)) / (2.0 * a)


def thrust_demand(command: float, thr_mdl_fac: float) -> float:
    """The thrust demand (actuator_motors' units) PX4 sends as the ESC `command` through
    THR_MDL_FAC: (1 - f) c + f c^2."""
    return (1.0 - thr_mdl_fac) * command + thr_mdl_fac * command * command


def hover_check(fit: ModelFit, samples: ModelSamples, n_rotors: int
                ) -> tuple[float, float] | None:
    """(the model's hover ESC command, how far PX4's hover estimate is from the thrust demand
    that command is under the flown THR_MDL_FAC, in percent of it: PX4 estimates the hover
    thrust in actuator_motors' units); None without the estimate or a determined model."""
    est = samples.hover_thrust
    t, a = fit.values["thrust_per_kg"], fit.values["a"]
    if est is None or not (math.isfinite(t) and math.isfinite(a)) or t <= 0.0:
        return None
    model = hover_command(t, a, n_rotors)
    if not math.isfinite(model) or model <= 0.0:
        return None
    demand = thrust_demand(model, samples.thr_mdl_fac)
    return model, 100.0 * (est - demand) / demand


def inertia(fit: ModelFit, mass_kg: float | None, geometry: RotorGeometry, kappa: float | None
            ) -> dict[str, tuple[float | None, str]]:
    """The moments of inertia that follow from the control effectiveness: I = T_max / eff with
    T_max = thrust_per_kg * mass for xx and yy, T_max kappa / eff_z for zz. Each is the value
    or None, with the reason (how it follows, or why not)."""
    out: dict[str, tuple[float | None, str]] = {}
    t_per_kg = fit.values["thrust_per_kg"]
    positions = ""
    if geometry.source == "log_parameters":
        positions = ("; the rotor positions come from the log's allocation parameters and "
                     "may not be physical")
    for axis in "xyz":
        eff = fit.values[f"eff_{axis}"]
        if mass_kg is None or mass_kg <= 0.0:
            out[axis * 2] = (None, "needs the vehicle's mass (--mass-kg or the vehicle file)")
        elif math.isfinite(eff) and eff < 0.0 and fit.intervals[f"eff_{axis}"][1] < 0.0:
            out[axis * 2] = (None, f"eff_{axis} is negative: "
                             + NEGATIVE_EFFECTIVENESS[f"eff_{axis}"].split(": ", 1)[1])
        elif not (math.isfinite(t_per_kg) and math.isfinite(eff) and eff > 0.0):
            out[axis * 2] = (None, f"eff_{axis} is not determined")
        elif axis == "z" and (kappa is None or kappa <= 0.0):
            out["zz"] = (None, "needs the vehicle file's torque_to_thrust_m")
        elif axis == "z":
            out["zz"] = (t_per_kg * mass_kg * kappa / eff,
                         "thrust_max_n * torque_to_thrust_m / eff_z")
        else:
            out[axis * 2] = (t_per_kg * mass_kg / eff, f"thrust_max_n / eff_{axis}{positions}")
    return out


def excitation(fit: ModelFit, flights: Sequence[tuple[ModelSamples, RotorGeometry]]
               ) -> dict[str, float]:
    """How well the flights excited each part, each flight with its own rotor geometry.
    `thrust`: the span (1st to 99th percentile, fit.SPAN_PERCENTILES, as the fit decides
    whether to fit `a` on it) of the summed command per rotor. `roll`, `pitch`, `yaw`: the
    standard deviation of the axis's torque term (its effectiveness times its filtered torque
    regressor, rad/s^2) over the RMS of the axis's filtered angular-acceleration residual at the
    optimum; the signals of all flights are pooled. nan where not computable."""
    commands, torque = [], []
    rpm_om = (
        fit.esc_motor.omega_max_rad_s
        if fit.regressor_source == "esc_rpm" and fit.esc_motor is not None
        else None
    )
    for s, geometry in flights:
        per_rotor, reg = excitation_signals(
            s, geometry, fit.values, fit.fit_rate_hz, rpm_omega_max=rpm_om
        )
        commands.append(per_rotor)
        if reg is not None:
            torque.append(reg)
    out = {"thrust": math.nan, "roll": math.nan, "pitch": math.nan, "yaw": math.nan}
    command = np.concatenate(commands) if commands else np.zeros(0)
    if len(command):
        lo, hi = np.percentile(command, SPAN_PERCENTILES)
        out["thrust"] = float(hi - lo)
    if torque:
        reg = np.concatenate(torque, axis=1)
        for i, (name, axis, ch) in enumerate((("roll", "x", "x"), ("pitch", "y", "y"),
                                              ("yaw", "z", "yaw"))):
            eff, rms = fit.values[f"eff_{axis}"], fit.residual_rms.get(ch, math.nan)
            if math.isfinite(eff) and math.isfinite(rms) and rms > 0.0:
                out[name] = abs(eff) * float(np.std(reg[i])) / rms
    return out
