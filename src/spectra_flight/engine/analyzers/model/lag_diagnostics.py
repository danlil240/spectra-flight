"""Motor-lag identifiability and multi-flight diagnostics.

Provides:
- 2D objective map over (tau_d, tau_m) for the joint fit and per channel
- Per-flight objective contribution, channel weights, and local (tau_d, tau_m) curvature
  (information along total lag tau_d + tau_m vs split tau_d - tau_m)
- Comparison of shared (tau_d, tau_m) against shared tau_m with per-log transport delay tau_d_j
- Leave-one-flight-out comparison for multi-flight fits
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from ...rotors import RotorGeometry
from .fit import (
    BOUNDS,
    CHANNELS,
    FIT_RATE_HZ,
    _fit_per_log_delay,
    _outer_fit,
    _Problem,
    _set_up,
    fit_model,
)
from .samples import ModelSamples

DEFAULT_TAU_D_GRID = np.linspace(0.0, 0.08, 17)
DEFAULT_TAU_M_GRID = np.linspace(0.0, 0.08, 17)


@dataclass(frozen=True)
class FlightLagInfo:
    """Single-flight motor dynamics information and contribution to the joint fit."""

    index: int
    duration_s: float
    sample_rate_hz: float
    tau_d_alone_s: float
    tau_m_alone_s: float
    curvature_sum: float  # curvature along (tau_d + tau_m) / sqrt(2)
    curvature_diff: float  # curvature along (tau_d - tau_m) / sqrt(2)
    channel_weights: dict[str, float]
    channel_r2_alone: dict[str, float]


@dataclass(frozen=True)
class LeaveOneOutEntry:
    """Motor lag fit with one flight left out."""

    omitted_index: int
    tau_d_s: float
    tau_m_s: float
    lag_total_s: float
    tau_d_per_flight: list[float] | None


@dataclass(frozen=True)
class MotorLagDiagnostics:
    """Complete multi-flight motor-lag diagnostic summary."""

    tau_d_grid: np.ndarray
    tau_m_grid: np.ndarray
    cost_map: np.ndarray  # shape (len(tau_d_grid), len(tau_m_grid))
    shared_tau_d_s: float
    shared_tau_m_s: float
    shared_cost: float
    per_log_delay_cost: float
    per_log_delay_used: bool
    per_log_tau_d_s: list[float]
    per_log_tau_m_s: float
    per_flight: list[FlightLagInfo]
    leave_one_out: list[LeaveOneOutEntry]


def _local_curvature(p: _Problem, x_opt: np.ndarray, h: float = 0.002) -> tuple[float, float]:
    """Finite-difference curvature along (tau_d + tau_m)/sqrt(2) and (tau_d - tau_m)/sqrt(2)."""
    lo_d, hi_d = BOUNDS["tau_d"]
    lo_m, hi_m = BOUNDS["tau_m"]
    td0 = min(max(float(x_opt[0]), lo_d + h), hi_d - h)
    tm0 = min(max(float(x_opt[1]), lo_m + h), hi_m - h)
    a, c = float(x_opt[2]), float(x_opt[3])

    def fcost(td: float, tm: float) -> float:
        return float(p.cost(p.solve(np.array([td, tm, a, c]))))

    f00 = fcost(td0, tm0)
    fpp = fcost(td0 + h, tm0 + h)
    fpm = fcost(td0 + h, tm0 - h)
    fmp = fcost(td0 - h, tm0 + h)
    fmm = fcost(td0 - h, tm0 - h)
    fdd = (fcost(td0 + h, tm0) - 2.0 * f00 + fcost(td0 - h, tm0)) / (h * h)
    fmm2 = (fcost(td0, tm0 + h) - 2.0 * f00 + fcost(td0, tm0 - h)) / (h * h)
    fdm = (fpp - fpm - fmp + fmm) / (4.0 * h * h)
    curv_sum = 0.5 * (fdd + 2.0 * fdm + fmm2)
    curv_diff = 0.5 * (fdd - 2.0 * fdm + fmm2)
    return float(curv_sum), float(curv_diff)


def diagnose_motor_lag(
    flights: Sequence[tuple[ModelSamples, RotorGeometry]],
    *,
    tau_d_grid: np.ndarray | None = None,
    tau_m_grid: np.ndarray | None = None,
    fit_rate_hz: float = FIT_RATE_HZ,
) -> MotorLagDiagnostics:
    """Compute 2D (tau_d, tau_m) cost map, per-flight information, shared vs per-log delay
    comparison, and leave-one-flight-out fits."""
    if not flights:
        raise ValueError("no flights to diagnose")
    td_grid = DEFAULT_TAU_D_GRID if tau_d_grid is None else np.asarray(tau_d_grid, dtype=np.float64)
    tm_grid = DEFAULT_TAU_M_GRID if tau_m_grid is None else np.asarray(tau_m_grid, dtype=np.float64)
    thr_mdl_fac = float(flights[0][0].thr_mdl_fac)

    p = _Problem(flights, fit_rate_hz)
    setup = _set_up(p, thr_mdl_fac)
    x_shared = _outer_fit(p, setup.x0, setup.free)
    shared_cost = float(p.cost(p.solve(x_shared)))

    # 2D cost map at the shared fit's (a, c)
    cost_map = np.empty((len(td_grid), len(tm_grid)), dtype=np.float64)
    for i, td in enumerate(td_grid):
        for j, tm in enumerate(tm_grid):
            x = np.array([float(td), float(tm), float(x_shared[2]), float(x_shared[3])])
            cost_map[i, j] = float(p.cost(p.solve(x)))

    # Per-log delay comparison
    tds_pl, x_pl, pl_diag = _fit_per_log_delay(p, x_shared, setup.free)
    per_log_used = bool(pl_diag.get("per_log_delay_used", False))
    per_log_delta = float(pl_diag.get("per_log_delay_delta_cost", 0.0))
    per_log_cost = shared_cost - per_log_delta
    per_log_tds = list(
        pl_diag.get("per_log_delay_candidates_s", [float(x_shared[0])] * len(flights))
    )
    per_log_tm = float(pl_diag.get("per_log_motor_tau_candidate_s", float(x_shared[1])))

    # Per-flight single-flight info & curvature
    per_flight: list[FlightLagInfo] = []
    for idx, pair in enumerate(flights):
        pi = _Problem([pair], fit_rate_hz)
        si = _set_up(pi, float(pair[0].thr_mdl_fac))
        xi = _outer_fit(pi, si.x0, si.free)
        sol_i = pi.solve(xi)
        f0 = pi.flights[0]
        dt = float(np.median(np.diff(f0.t))) if f0.n > 1 else math.nan
        dur = f0.n * dt if math.isfinite(dt) else 0.0
        rate = 1.0 / dt if (math.isfinite(dt) and dt > 0.0) else math.nan
        csum, cdiff = _local_curvature(pi, xi) if pi.rotational else (math.nan, math.nan)
        r2_i = {}
        for ch in CHANNELS:
            if f"ssr_{ch}" in sol_i and f"sst_{ch}" in sol_i:
                sst = float(sol_i[f"sst_{ch}"])
                r2_i[ch] = 1.0 - float(sol_i[f"ssr_{ch}"]) / sst if sst > 0.0 else math.nan
            else:
                r2_i[ch] = math.nan
        per_flight.append(FlightLagInfo(
            index=idx,
            duration_s=dur,
            sample_rate_hz=rate,
            tau_d_alone_s=float(xi[0]) if pi.rotational else math.nan,
            tau_m_alone_s=float(xi[1]) if pi.rotational else math.nan,
            curvature_sum=csum,
            curvature_diff=cdiff,
            channel_weights=dict(p.flight_weights[idx]),
            channel_r2_alone=r2_i,
        ))

    # Leave-one-out fits
    loo: list[LeaveOneOutEntry] = []
    if len(flights) >= 2:
        for omit in range(len(flights)):
            sub = [pair for j, pair in enumerate(flights) if j != omit]
            fit_sub = fit_model(sub, bootstrap=0, fit_rate_hz=fit_rate_hz)
            loo.append(LeaveOneOutEntry(
                omitted_index=omit,
                tau_d_s=fit_sub.values["tau_d"],
                tau_m_s=fit_sub.values["tau_m"],
                lag_total_s=fit_sub.values["lag_total"],
                tau_d_per_flight=fit_sub.tau_d_per_flight,
            ))

    return MotorLagDiagnostics(
        tau_d_grid=td_grid,
        tau_m_grid=tm_grid,
        cost_map=cost_map,
        shared_tau_d_s=float(x_shared[0]),
        shared_tau_m_s=float(x_shared[1]),
        shared_cost=shared_cost,
        per_log_delay_cost=per_log_cost,
        per_log_delay_used=per_log_used,
        per_log_tau_d_s=per_log_tds,
        per_log_tau_m_s=per_log_tm,
        per_flight=per_flight,
        leave_one_out=loo,
    )
