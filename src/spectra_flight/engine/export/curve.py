"""The thrust curve rule (docs/design/2026-11-25-validation-export-multicopter.md, "Export",
"The thrust curve"): which THR_MDL_FAC the simulation should fly so that its thrust against the
thrust demand is as close as it can be to the vehicle's.

The model's curve is `f_x(u) = (1 - x) u + x u^2`; a target's rotor has its own (SIH's is linear
in the command), and PX4's THR_MDL_FAC sits between the demand and the command. The vehicle's
thrust against demand d is `f_a(f_flown^-1(d))`, the simulation's `rotor_curve(f_s^-1(d))`.
The inverse is written here, as `samples.esc_command` has it: that module sits behind the
analyzers' package, which a reader of the model file does not import.
"""

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np
from scipy.optimize import minimize_scalar

from . import ExportError
from .physical import Physical

DEMANDS = np.arange(1, 21) / 20.0  # d = 0.05, 0.10, ..., 1.00


def _curve(u: np.ndarray, x: float) -> np.ndarray:
    return (1.0 - x) * u + x * u * u


def _inverse(d: np.ndarray, x: float) -> np.ndarray:
    """The c in [0, 1] whose f_x(c) is d: the stable root of 2d / ((1 - x) + sqrt((1 - x)^2 +
    4 x d)); d clipped to [0, 1] first."""
    d = np.clip(np.asarray(d, dtype=np.float64), 0.0, 1.0)
    x = min(max(float(x), 0.0), 1.0) if math.isfinite(x) else 0.0
    if x == 0.0:
        return d
    root = (1.0 - x) + np.sqrt((1.0 - x) ** 2 + 4.0 * x * d)
    return np.where(d > 0.0, 2.0 * d / root, d)


def flown_factor(p: Physical, option: float | None) -> float:
    """The vehicle's THR_MDL_FAC: the option, else the fitted flights' when they agree, else the
    model's own `a` (a vehicle tuned to its own curve). ExportError for an option outside 0 to
    1, PX4's own range."""
    if option is not None:
        if not (math.isfinite(option) and 0.0 <= option <= 1.0):
            raise ExportError(f"--thr-mdl-fac {float(option):g}: THR_MDL_FAC is between 0 and 1")
        return float(option)
    return p.a if p.flown_thr_mdl_fac is None else p.flown_thr_mdl_fac


def sim_thr_mdl_fac(a: float, flown: float, rotor_curve: Callable[[np.ndarray], np.ndarray]
                    ) -> tuple[float, float]:
    """(the simulation's THR_MDL_FAC in [0, 1], the largest difference in thrust against demand
    as a fraction of full thrust) for the vehicle's curve `a` flown under THR_MDL_FAC `flown`.

    The least squares over d = 0.05 ... 1.00. The ends 0 and 1 are tried beside the bounded
    search, which never lands on a bound: a curve the simulation already has comes out as 0.
    """
    want = _curve(_inverse(DEMANDS, flown), a)

    def gap(s: float) -> np.ndarray:
        return np.asarray(rotor_curve(_inverse(DEMANDS, s)), dtype=np.float64) - want

    def cost(s: float) -> float:
        return float(np.sum(gap(s) ** 2))

    found = float(minimize_scalar(cost, bounds=(0.0, 1.0), method="bounded").x)
    best = min((0.0, found, 1.0), key=cost)
    return best, float(np.max(np.abs(gap(best))))
