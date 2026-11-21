"""What EKF2 can hold: the range of each proposed drag parameter, and which fitted body drag
counts as resolved for it.

The fit calls a body coefficient k = 1/BCOEF resolved when its 95 % interval clears 0
(`DragFit.resolved`, a statistical statement). A BCOEF whose whole interval lies above the
largest EKF2_BCOEF the autopilot accepts is real but too small for EKF2 to represent: EKF2 would
be given its upper limit either way. The grade and the findings therefore count such a term as
not resolved, through `body_resolved`, the one place that rule lives.
"""

from __future__ import annotations

from .fit import DragFit

# The range PX4 accepts for each proposed parameter. PX4 v1.15.4 (tag commit 99c40407ffd7),
# src/modules/ekf2/module.yaml: EKF2_DRAG_CTRL (line 1034) type boolean; EKF2_BCOEF_X (line
# 1053) and EKF2_BCOEF_Y (line 1068) min 0.0, max 200.0 kg/m^2; EKF2_MCOEF (line 1083) min 0,
# max 1.0 1/s.
EKF2_LIMITS: dict[str, tuple[float, float]] = {
    "EKF2_BCOEF_X": (0.0, 200.0),
    "EKF2_BCOEF_Y": (0.0, 200.0),
    "EKF2_MCOEF": (0.0, 1.0),
    "EKF2_DRAG_CTRL": (0.0, 1.0),  # boolean: 0 off, 1 on
}


def bcoef_upper(axis: str) -> float:
    """The largest EKF2_BCOEF_X or _Y PX4 accepts, kg/m^2."""
    return EKF2_LIMITS[f"EKF2_BCOEF_{axis.upper()}"][1]


def beyond_ekf2(fit: DragFit, axis: str) -> bool:
    """The body drag along `axis` is statistically resolved, but its whole 95 % BCOEF interval
    lies above the largest EKF2_BCOEF: 1 / k_hi > the upper limit."""
    key = f"k_{axis}"
    hi = fit.interval[key][1]
    return bool(fit.resolved[key]) and hi * bcoef_upper(axis) < 1.0


def body_resolved(fit: DragFit) -> dict[str, bool]:
    """k_x, k_y: resolved as the grade and the findings count it, the fit's statistical
    `resolved` less a BCOEF beyond EKF2's range."""
    return {f"k_{axis}": bool(fit.resolved[f"k_{axis}"]) and not beyond_ekf2(fit, axis)
            for axis in "xy"}
