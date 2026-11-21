"""How far a drag fit can be trusted: A, B, C or none, the worst of its parts.

The parts, in order: the airspeed flown (along the worse body axis), how the wind was handled,
the width of the intervals, the residual, the density source and the accelerometer source. The
finding names the first part that has the worst letter.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .fit import DragFit
from .limits import FLOWN_MS, body_resolved
from .samples import RHO_DEFAULT, DragSamples

LETTERS = ("none", "C", "B", "A")  # by score
SPEED_MS = (8.0, 5.0, FLOWN_MS)  # airspeed_p95 along each body axis for A, B, C
INTERVAL_REL = (0.15, 0.30, 0.60)  # relative half-width for A, B, C (mcoef and resolved k)
R2 = (0.8, 0.6, 0.3)  # r2 for A, B, C


@dataclass(frozen=True)
class Grade:
    letter: str  # "A" | "B" | "C" | "none"
    score: int  # 3 / 2 / 1 / 0
    limiting: str  # the part that set it
    parts: dict[str, str]  # part -> letter, in table order
    reason: str  # one plain sentence for the finding
    reasons: dict[str, str]  # part -> its own sentence, in table order; reason is limiting's


def _at_least(value: float, thresholds: tuple[float, float, float]) -> str:
    """A, B or C for value >= the first, second or third threshold; none below."""
    for letter, threshold in zip(("A", "B", "C"), thresholds, strict=True):
        if value >= threshold:
            return letter
    return "none"


def _at_most(value: float, thresholds: tuple[float, float, float]) -> str:
    for letter, threshold in zip(("A", "B", "C"), thresholds, strict=True):
        if value <= threshold:
            return letter
    return "none"


def _relative_half_widths(fit: DragFit) -> dict[str, float]:
    """Half the 95 % interval over the value, for mcoef and the resolved k; an unresolved term,
    or one beyond EKF2's range (limits.body_resolved), does not count."""
    values = {"mcoef": fit.mcoef, "k_x": float(fit.k[0]), "k_y": float(fit.k[1])}
    resolved = body_resolved(fit)
    out = {}
    for key, value in values.items():
        if key != "mcoef" and not resolved[key]:
            continue
        lo, hi = fit.interval[key]
        out[key] = (hi - lo) / 2.0 / abs(value) if value != 0.0 else math.inf
        if math.isnan(out[key]):
            out[key] = math.inf
    return out


def explained(fit: DragFit) -> str:
    """The share of the body x, y specific force the fit explains, as every drag text says it:
    R² in whole percent, rounded down, never below 0 ("61 %")."""
    return f"{math.floor(max(fit.r2, 0.0) * 100):.0f} %"


def _part_speed(fit: DragFit, s: DragSamples) -> tuple[str, str]:
    """The worse body axis: each axis's drag is read only from the air that moved along it."""
    p95 = [float(v) for v in fit.airspeed_p95]
    i = min((0, 1), key=lambda j: p95[j])
    axis, v = "xy"[i], p95[i]
    letter = _at_least(v, SPEED_MS)
    if letter == "A":
        return letter, (f"airspeed reached {p95[0]:.1f} m/s along body x and {p95[1]:.1f} m/s "
                        "along body y")
    if letter == "none":
        return letter, (f"body {axis} was not flown: the airspeed along it reached only "
                        f"{v:.1f} m/s")
    return letter, f"airspeed along body {axis} reached only {v:.1f} m/s"


def _part_wind(fit: DragFit, s: DragSamples) -> tuple[str, str]:
    if fit.wind_mode == "not_separated":
        return "C", (f"yaw spread was only {fit.yaw_spread:.2f}, so the wind is not separated "
                     "from sensor bias")
    speed = float(math.hypot(*fit.wind_ne))
    if fit.wind_mode == "autopilot":
        return "A", f"the wind ({speed:.1f} m/s) came from the autopilot's airspeed fusion"
    if fit.wind_changing:
        off = max(math.hypot(w_n - fit.wind_ne[0], w_e - fit.wind_ne[1])
                  for _, _, w_n, w_e in fit.wind_windows)
        return "B", f"the wind was changing: a stretch differed by {off:.1f} m/s from its mean"
    return "A", f"the wind was solved at {speed:.1f} m/s and steady"


def _part_interval(fit: DragFit, s: DragSamples) -> tuple[str, str]:
    widths = _relative_half_widths(fit)
    key = max(widths, key=widths.__getitem__)
    rel = widths[key]
    name = {"mcoef": "MCOEF", "k_x": "BCOEF_X", "k_y": "BCOEF_Y"}[key]
    if not math.isfinite(rel):  # a zero value or an interval with no width to read
        return "none", f"{name} could not be bounded at the speeds flown"
    return _at_most(rel, INTERVAL_REL), f"the widest 95 % interval ({name}) is ±{rel:.0%}"


def _part_residual(fit: DragFit, s: DragSamples) -> tuple[str, str]:
    return _at_least(fit.r2, R2), (f"the fit explains {explained(fit)} of the drag signal "
                                   f"(residual {fit.residual_rms:.2f} m/s²)")


def _part_density(fit: DragFit, s: DragSamples) -> tuple[str, str]:
    if s.rho_source == "logged":
        return "A", "the air density was logged"
    return "B", f"the air density was not logged, so {RHO_DEFAULT:g} kg/m³ was assumed"


def _part_accel(fit: DragFit, s: DragSamples) -> tuple[str, str]:
    if s.accel_source == "vehicle_acceleration":
        return "A", "the specific force is the bias-corrected vehicle_acceleration"
    return "B", f"the specific force came from {s.accel_source}, without bias correction"


_PARTS = {
    "speed": _part_speed,
    "wind": _part_wind,
    "interval": _part_interval,
    "residual": _part_residual,
    "density": _part_density,
    "accel": _part_accel,
}


def grade(fit: DragFit, s: DragSamples) -> Grade:
    """The worst of the parts; the first part (in table order) with that letter is named."""
    found = {name: part(fit, s) for name, part in _PARTS.items()}
    parts = {name: letter for name, (letter, _) in found.items()}
    score = min(LETTERS.index(letter) for letter in parts.values())
    limiting = next(name for name, letter in parts.items() if LETTERS.index(letter) == score)
    return Grade(letter=LETTERS[score], score=score, limiting=limiting, parts=parts,
                 reason=found[limiting][1],
                 reasons={name: text for name, (_, text) in found.items()})
