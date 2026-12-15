"""Shared air-relative velocity and wind resolution for analyze, model, drag, and validate.

Wind sources in priority order:
1. ``explicit``: caller-supplied horizontal wind vector (north, east) in m/s NED.
2. ``autopilot_airspeed``: PX4 EKF2 wind (``wind.north`` / ``wind.east``) when EKF2 fused an
   airspeed sensor (``EKF2_ARSP_THR > 0`` and valid ``air.true_airspeed``). This source is
   independent of the multicopter drag model.
3. ``drag_fit``: horizontal wind solved from the multicopter drag model (optional; disabled in
   strict validation so wind is never refitted on scored data).
4. ``ground_velocity``: zero-wind fallback (air velocity taken as ground velocity).
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from .analyzers.base import AnalysisContext

_DRAG_MIN_R2 = 0.6
_DRAG_MIN_SPEED_MS = 5.0


@dataclass(frozen=True, eq=False)
class WindEstimate:
    """Resolved horizontal wind (NED m/s) with explicit provenance."""

    wind_ne: tuple[float, float] | None  # mean (north, east) m/s, or None for ground velocity
    source: str  # "explicit" | "autopilot_airspeed" | "drag_fit" | "ground_velocity"
    independent: bool  # True when not refitted from the flight's own drag residuals
    wind_t: np.ndarray | None = None  # timestamps (s) for time-varying wind
    wind_series: np.ndarray | None = None  # (n, 2) NED wind (north, east) at wind_t

    def at(self, t: np.ndarray) -> tuple[float, float] | np.ndarray | None:
        """Return wind on timestamps ``t``: (len(t), 2) if time-varying, (w_n, w_e) if constant,
        or None when falling back to ground velocity."""
        if self.wind_series is not None and self.wind_t is not None and len(self.wind_t):
            t_arr = np.asarray(t, dtype=np.float64)
            wn = np.interp(t_arr, self.wind_t, self.wind_series[:, 0])
            we = np.interp(t_arr, self.wind_t, self.wind_series[:, 1])
            return np.column_stack([wn, we])
        return self.wind_ne


def _dcm(q: np.ndarray) -> np.ndarray:
    """(n, 3, 3) rotation matrices R_bn (body FRD -> navigation NED) from unit quaternions
    (n, 4) in (w, x, y, z) order."""
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    out = np.empty((len(q), 3, 3), dtype=np.float64)
    out[:, 0, 0] = 1.0 - 2.0 * (y * y + z * z)
    out[:, 0, 1] = 2.0 * (x * y - w * z)
    out[:, 0, 2] = 2.0 * (x * z + w * y)
    out[:, 1, 0] = 2.0 * (x * y + w * z)
    out[:, 1, 1] = 1.0 - 2.0 * (x * x + z * z)
    out[:, 1, 2] = 2.0 * (y * z - w * x)
    out[:, 2, 0] = 2.0 * (x * z - w * y)
    out[:, 2, 1] = 2.0 * (y * z + w * x)
    out[:, 2, 2] = 1.0 - 2.0 * (x * x + y * y)
    return out


def body_air_velocity(
    v_ned: np.ndarray,
    q_bn: np.ndarray,
    wind_ne: Sequence[float] | np.ndarray | None = None,
) -> np.ndarray:
    """Transform NED ground velocity ``v_ned`` (n, 3) to body FRD air-relative velocity (n, 3)
    using body->NED quaternions ``q_bn`` (n, 4) and optional horizontal NED wind ``wind_ne``
    (either a 2-tuple (w_n, w_e) or an (n, 2) time-varying array)."""
    v = np.array(v_ned, dtype=np.float64, copy=True)
    if wind_ne is not None:
        w = np.asarray(wind_ne, dtype=np.float64)
        if w.ndim == 1:
            if w.shape != (2,):
                raise ValueError(f"constant wind_ne must have shape (2,), got {w.shape}")
            v[:, 0] -= w[0]
            v[:, 1] -= w[1]
        elif w.ndim == 2:
            if w.shape != (len(v), 2):
                raise ValueError(f"time-varying wind_ne must have shape ({len(v)}, 2), "
                                 f"got {w.shape}")
            v[:, 0] -= w[:, 0]
            v[:, 1] -= w[:, 1]
        else:
            raise ValueError(f"wind_ne must be 1D or 2D, got {w.ndim}D")
    q = np.asarray(q_bn, dtype=np.float64)
    norm = np.linalg.norm(q, axis=1, keepdims=True)
    q = q / np.where(norm > 0.0, norm, 1.0)
    r_bn = _dcm(q)
    return np.einsum("nji,nj->ni", r_bn, v)


def _autopilot_airspeed_wind(ctx: AnalysisContext) -> WindEstimate | None:
    """Return autopilot EKF wind when EKF2 fused an airspeed sensor; else None."""
    from .analyzers._common import sig
    from .analyzers.drag.samples import wind_fusion

    airspeed = sig(ctx, "air.true_airspeed")
    has_airspeed = airspeed is not None and bool(np.isfinite(airspeed.y).any())
    if wind_fusion(ctx.log.params, has_airspeed) != "airspeed":
        return None
    wn_sig, we_sig = sig(ctx, "wind.north"), sig(ctx, "wind.east")
    if wn_sig is None or we_sig is None:
        return None
    tn = np.asarray(wn_sig.t, dtype=np.float64)
    yn = np.asarray(wn_sig.y, dtype=np.float64)
    te = np.asarray(we_sig.t, dtype=np.float64)
    ye = np.asarray(we_sig.y, dtype=np.float64)
    ok_n = np.isfinite(yn)
    ok_e = np.isfinite(ye)
    if not (ok_n.any() and ok_e.any()):
        return None
    tn, yn = tn[ok_n], yn[ok_n]
    te, ye = te[ok_e], ye[ok_e]
    ye_on_n = np.interp(tn, te, ye)
    series = np.column_stack([yn, ye_on_n])
    mean_ne = (float(np.mean(yn)), float(np.mean(ye_on_n)))
    return WindEstimate(
        wind_ne=mean_ne,
        source="autopilot_airspeed",
        independent=True,
        wind_t=tn,
        wind_series=series,
    )


def resolve_wind(
    ctx: AnalysisContext,
    *,
    explicit_wind_ne: Sequence[float] | None = None,
    allow_drag_fit: bool = True,
) -> WindEstimate:
    """Resolve horizontal NED wind consistently for any pipeline stage.

    In strict mode (``allow_drag_fit=False``), only caller-supplied wind or autopilot
    airspeed-fused wind is used; otherwise falls back to ground velocity.
    """
    if explicit_wind_ne is not None:
        w = tuple(float(v) for v in explicit_wind_ne)
        if len(w) != 2 or not all(np.isfinite(w)):
            raise ValueError(f"explicit_wind_ne must be 2 finite numbers, got {explicit_wind_ne!r}")
        return WindEstimate(wind_ne=w, source="explicit", independent=True)

    ap = _autopilot_airspeed_wind(ctx)
    if ap is not None:
        return ap

    if allow_drag_fit:
        try:
            from .analyzers.drag.fit import fit_drag
            from .analyzers.drag.samples import prepare_samples

            ds, _ = prepare_samples(ctx)
            if ds is not None:
                fit = fit_drag(ds, bootstrap=0)
                if (fit.wind_ne is not None and fit.wind_mode == "solved"
                        and fit.r2 >= _DRAG_MIN_R2
                        and float(np.max(fit.airspeed_p95)) >= _DRAG_MIN_SPEED_MS):
                    return WindEstimate(
                        wind_ne=(float(fit.wind_ne[0]), float(fit.wind_ne[1])),
                        source="drag_fit",
                        independent=False,
                    )
        except Exception:
            pass

    return WindEstimate(wind_ne=None, source="ground_velocity", independent=True)
