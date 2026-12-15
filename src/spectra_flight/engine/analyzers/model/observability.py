"""Parameter observability, sensitivity SVD, Fisher information, correlation matrix,
and nonlinear profile likelihoods for multicopter system identification.

Separates:
- Parameter identifiability & confidence (Fisher information, scaled SVD, parameter correlation,
  bootstrap interval precision, nonlinear profile flatness)
- Model prediction quality (per-channel R^2 and noise-relative excitation SNR)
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
    KEYS,
    _prediction,
    _Problem,
)
from .grade import ABSOLUTE, grade_fit
from .samples import ModelSamples

_PARAM_CHANNEL = {
    "thrust_per_kg": "z",
    "a": "z",
    "c": "z",
    "mu_z": "z",
    "eff_x": "x",
    "damp_x": "x",
    "speed_x": "x",
    "eff_y": "y",
    "damp_y": "y",
    "speed_y": "y",
    "eff_z": "yaw",
    "damp_z": "yaw",
    "tau_d": "x",
    "tau_m": "x",
    "lag_total": "x",
}

_NATURAL_SCALE = {
    "thrust_per_kg": 5.0,
    "mu_z": 0.5,
    "eff_x": 100.0,
    "eff_y": 100.0,
    "eff_z": 2.0,
    "damp_x": 0.5,
    "damp_y": 0.5,
    "damp_z": 0.5,
    "speed_x": 1.0,
    "speed_y": 1.0,
    "tau_d": 0.01,
    "tau_m": 0.02,
    "a": 0.2,
    "c": 0.5,
}

_MANEUVER_ADVICE = {
    frozenset(("tau_d", "tau_m")): "fly short, sharp doublets at high logging rate (>=250 Hz)",
    frozenset(("damp_x", "speed_x")): "fly steady sideways translations plus sharp roll doublets",
    frozenset(("damp_y", "speed_y")): (
        "fly steady forward/back translations plus sharp pitch doublets"
    ),
    frozenset(("thrust_per_kg", "a")): (
        "fly large vertical climb/descent steps spanning >=40% command"
    ),
    frozenset(("thrust_per_kg", "mu_z")): "fly sustained vertical climbs and descents",
    frozenset(("eff_z", "damp_z")): "fly sustained yaw doublets and steady yaw turns",
}

_WEAK_SV_RATIO = 0.05
_FLAT_PROFILE_COST = 0.005


@dataclass(frozen=True)
class ParameterObservability:
    """Observability and confidence summary for a single parameter."""

    name: str
    grade: str  # "A" | "B" | "C" | "none" | "n/a"
    identifiability: str  # "strong" | "moderate" | "weak" | "unobservable"
    model_quality_r2: float | None
    confidence_half_width: float | None  # relative half-width (or absolute for a, c)
    max_correlation: float | None
    most_correlated_with: str | None
    main_limitation: str
    advice: str


@dataclass(frozen=True)
class WeakCombination:
    """A poorly observable linear combination of parameters from the scaled sensitivity SVD."""

    singular_value_ratio: float  # sigma_k / sigma_max
    components: dict[str, float]  # parameter -> right-singular loading
    description: str
    advice: str


@dataclass(frozen=True)
class ProfileLikelihood:
    """1D profiled objective over a nonlinear parameter (tau_d, tau_m, a, or c)."""

    name: str
    grid: np.ndarray
    delta_cost: np.ndarray  # cost(val) - min(cost)
    flat_width: float  # span of grid where delta_cost <= _FLAT_PROFILE_COST


@dataclass(frozen=True, eq=False)
class ObservabilityReport:
    """Complete Fisher, SVD, correlation, and profile-likelihood observability report."""

    parameter_names: list[str]
    fisher_matrix: np.ndarray  # (p, p) dimensionless scaled Fisher information S_tilde' S_tilde
    singular_values: np.ndarray  # (p,) descending scaled singular values
    condition_number: float
    correlation_matrix: np.ndarray  # (p, p) joint parameter correlation matrix
    weak_combinations: list[WeakCombination]
    profiles: dict[str, ProfileLikelihood]
    excitation_snr: dict[str, float]  # channel -> signal_std / residual_rms
    parameters: dict[str, ParameterObservability]


def _stacked_prediction(p: _Problem, values: dict[str, float], trims: list[np.ndarray],
                        thr_mdl_fac: float, sigma: dict[str, float]) -> np.ndarray:
    """Concatenated noise-normalized predicted outputs across active flights and channels."""
    chunks: list[np.ndarray] = []
    for fi, f in enumerate(p.flights):
        vals_f = values
        if p.tau_d_offsets is not None:
            lo_d, hi_d = BOUNDS["tau_d"]
            td_f = min(max(values["tau_d"] + p.tau_d_offsets[fi], lo_d), hi_d)
            vals_f = {**values, "tau_d": td_f}
        pred = _prediction(f, vals_f, trims[fi], thr_mdl_fac)
        for ch in p.channels:
            if ch not in pred.predicted:
                continue
            w_ch = float(p.flight_weights[fi].get(ch, 1.0))
            if w_ch <= 0.0:
                continue
            scale = math.sqrt(w_ch) / max(sigma.get(ch, 1.0), 1e-6)
            chunks.append(pred.predicted[ch] * scale)
    return np.concatenate(chunks) if chunks else np.zeros(0, dtype=np.float64)


def _active_parameter_names(fit) -> list[str]:
    """Ordered list of free physical parameters included in the sensitivity matrix S."""
    candidates = [
        "thrust_per_kg", "mu_z",
        "eff_x", "damp_x", "speed_x",
        "eff_y", "damp_y", "speed_y",
        "eff_z", "damp_z",
        "tau_d", "tau_m", "a", "c",
    ]
    names = []
    for k in candidates:
        if k in fit.held:
            continue
        v = fit.values.get(k, math.nan)
        if not math.isfinite(v):
            continue
        if k in ("speed_x", "speed_y") and v == 0.0:
            continue
        names.append(k)
    return names


def _param_step(name: str, val: float) -> float:
    scale = max(abs(val), _NATURAL_SCALE.get(name, 1.0))
    if name in ("tau_d", "tau_m"):
        return 1e-3  # 1 ms step avoids sub-sample interpolation jitter
    return 1e-3 * scale


def _advice_for_pair(names: list[str]) -> str:
    pair = frozenset(names[:2])
    if pair in _MANEUVER_ADVICE:
        return _MANEUVER_ADVICE[pair]
    if "tau_d" in names or "tau_m" in names:
        return "fly sharp high-frequency doublets on roll and pitch"
    if "a" in names or "c" in names:
        return "fly wide vertical thrust steps across the battery discharge range"
    return "increase independent excitation on the coupled axes"


def _compute_profiles(p: _Problem, fit) -> dict[str, ProfileLikelihood]:
    """Compute 1D profile likelihood curves for free nonlinear parameters."""
    profiles: dict[str, ProfileLikelihood] = {}
    x_opt = np.array([
        fit.values["tau_d"] if math.isfinite(fit.values["tau_d"]) else 0.0,
        fit.values["tau_m"] if math.isfinite(fit.values["tau_m"]) else 0.0,
        fit.values["a"] if math.isfinite(fit.values["a"]) else 0.0,
        fit.values["c"] if math.isfinite(fit.values["c"]) else 0.0,
    ], dtype=np.float64)
    specs = [
        ("tau_d", 0, 0.015, 11),
        ("tau_m", 1, 0.020, 11),
        ("a", 2, 0.25, 11),
        ("c", 3, 0.50, 11),
    ]
    for name, idx, half_span, n_pts in specs:
        if name in fit.held or not math.isfinite(fit.values.get(name, math.nan)):
            continue
        if name in ("tau_d", "tau_m") and not p.rotational:
            continue
        lo_b, hi_b = BOUNDS[name]
        v0 = float(x_opt[idx])
        lo = max(lo_b, v0 - half_span)
        hi = min(hi_b, v0 + half_span)
        grid = np.unique(np.sort(np.append(np.linspace(lo, hi, n_pts), v0)))
        costs = np.empty(len(grid), dtype=np.float64)
        for k, val in enumerate(grid):
            x = x_opt.copy()
            x[idx] = float(val)
            costs[k] = float(p.cost(p.solve(x)))
        min_c = float(np.nanmin(costs))
        delta = np.maximum(0.0, costs - min_c)
        flat = grid[delta <= _FLAT_PROFILE_COST]
        flat_w = float(flat[-1] - flat[0]) if len(flat) >= 2 else 0.0
        profiles[name] = ProfileLikelihood(name=name, grid=grid, delta_cost=delta,
                                           flat_width=flat_w)
    return profiles


def _correlation_from_draws_or_fisher(
    names: list[str], draws: dict[str, np.ndarray], fisher: np.ndarray
) -> np.ndarray:
    """Compute parameter correlation matrix from joint bootstrap draws when available,
    falling back to regularized Fisher inverse."""
    n = len(names)
    if n == 0:
        return np.zeros((0, 0), dtype=np.float64)
    if draws and all(k in draws for k in names):
        mat = np.column_stack([np.asarray(draws[k], dtype=np.float64) for k in names])
        ok = np.all(np.isfinite(mat), axis=1)
        if np.sum(ok) >= max(5, n + 1):
            sub = mat[ok]
            std = np.std(sub, axis=0)
            corr = np.eye(n, dtype=np.float64)
            active = std > 1e-12
            if np.sum(active) >= 2:
                c_sub = np.corrcoef(sub[:, active], rowvar=False)
                idx = np.flatnonzero(active)
                for ii, a_i in enumerate(idx):
                    for jj, a_j in enumerate(idx):
                        corr[a_i, a_j] = float(np.clip(c_sub[ii, jj], -1.0, 1.0))
            return corr
    # Regularized Fisher inverse fallback
    reg = fisher + 1e-9 * np.eye(n)
    cov = np.linalg.pinv(reg)
    d = np.sqrt(np.maximum(np.diag(cov), 1e-18))
    corr = cov / np.outer(d, d)
    corr = np.clip(corr, -1.0, 1.0)
    np.fill_diagonal(corr, 1.0)
    return corr


def analyze_observability(
    flights: Sequence[tuple[ModelSamples, RotorGeometry]],
    fit,
    *,
    mass_kg: float | None = None,
    kappa: float | None = None,
    compute_profiles: bool = True,
    fit_rate_hz: float | None = None,
) -> ObservabilityReport:
    """Compute sensitivity matrix S, Fisher information I = S^T R^-1 S, scaled SVD, joint
    parameter correlations, nonlinear profile likelihoods, noise-relative excitation SNR,
    and per-parameter identifiability table."""
    rate = fit.fit_rate_hz if fit_rate_hz is None else fit_rate_hz
    p = _Problem(flights, rate)
    if fit.tau_d_per_flight is not None and math.isfinite(fit.values["tau_d"]):
        p.tau_d_offsets = [td - fit.values["tau_d"] for td in fit.tau_d_per_flight]
    thr_mdl_fac = float(flights[0][0].thr_mdl_fac)
    names = _active_parameter_names(fit)
    n_p = len(names)
    sigma = {ch: (fit.residual_rms[ch] if math.isfinite(fit.residual_rms.get(ch, math.nan))
                  and fit.residual_rms[ch] > 0.0 else 1.0)
             for ch in CHANNELS}

    # Sensitivity matrix S_tilde = R^(-1/2) (d y_hat / d theta) D_theta
    y0 = _stacked_prediction(p, fit.values, fit.trims, thr_mdl_fac, sigma)
    n_obs = len(y0)
    s_tilde = np.zeros((n_obs, n_p), dtype=np.float64)
    for j, name in enumerate(names):
        v0 = float(fit.values[name])
        step = _param_step(name, v0)
        scale = max(abs(v0), _NATURAL_SCALE.get(name, 1.0))
        lo_b, hi_b = BOUNDS.get(name, (-math.inf, math.inf))
        v_hi = min(v0 + step, hi_b)
        v_lo = max(v0 - step, lo_b)
        if v_hi - v_lo < 1e-12:
            continue
        vals_hi = {**fit.values, name: v_hi}
        vals_lo = {**fit.values, name: v_lo}
        y_hi = _stacked_prediction(p, vals_hi, fit.trims, thr_mdl_fac, sigma)
        y_lo = _stacked_prediction(p, vals_lo, fit.trims, thr_mdl_fac, sigma)
        s_tilde[:, j] = ((y_hi - y_lo) / (v_hi - v_lo)) * scale

    fisher = s_tilde.T @ s_tilde if n_p else np.zeros((0, 0), dtype=np.float64)
    if n_p and n_obs:
        _, svals, vt = np.linalg.svd(s_tilde, full_matrices=False)
        cond = float(svals[0] / svals[-1]) if svals[-1] > 1e-12 else math.inf
    else:
        svals = np.zeros(n_p, dtype=np.float64)
        vt = np.eye(n_p, dtype=np.float64)
        cond = math.inf

    corr = _correlation_from_draws_or_fisher(names, fit.bootstrap_draws, fisher)

    # Weak combinations from right singular vectors
    weak_combos: list[WeakCombination] = []
    if n_p and svals[0] > 0.0:
        for k in range(n_p - 1, -1, -1):
            ratio = float(svals[k] / svals[0])
            if ratio >= _WEAK_SV_RATIO:
                break
            vec = vt[k]
            order = np.argsort(-np.abs(vec))
            top = [names[i] for i in order if abs(vec[i]) >= 0.25][:3]
            if not top:
                top = [names[int(order[0])]]
            comps = {names[i]: round(float(vec[i]), 3) for i in order[:3] if abs(vec[i]) >= 0.15}
            desc = " / ".join(top) + (" trade-off" if len(top) >= 2 else " weakly excited")
            weak_combos.append(WeakCombination(
                singular_value_ratio=ratio,
                components=comps,
                description=desc,
                advice=_advice_for_pair(top),
            ))

    profiles = _compute_profiles(p, fit) if compute_profiles else {}

    # Noise-relative excitation SNR per channel
    excitation_snr: dict[str, float] = {}
    for ch in CHANNELS:
        rms = fit.residual_rms.get(ch, math.nan)
        r2 = fit.r2.get(ch, math.nan)
        if math.isfinite(rms) and rms > 0.0 and math.isfinite(r2):
            r2_clamped = max(0.0, min(r2, 1.0 - 1e-9))
            excitation_snr[ch] = float(math.sqrt(r2_clamped / (1.0 - r2_clamped)))
        else:
            excitation_snr[ch] = math.nan

    # Per-parameter observability table separating parameter confidence vs model quality
    grades = grade_fit(fit)
    name_to_idx = {nm: i for i, nm in enumerate(names)}
    params: dict[str, ParameterObservability] = {}
    for key in KEYS:
        g = grades[key]
        ch = _PARAM_CHANNEL.get(key)
        r2_ch = fit.r2.get(ch, math.nan) if ch else math.nan
        r2_val = None if not math.isfinite(r2_ch) else float(r2_ch)
        v = fit.values.get(key, math.nan)
        lo, hi = fit.intervals.get(key, (math.nan, math.nan))
        if math.isfinite(v) and math.isfinite(lo) and math.isfinite(hi):
            hw = (hi - lo) / 2.0
            rel_hw = hw if key in ABSOLUTE else (hw / abs(v) if v != 0.0 else math.inf)
        else:
            rel_hw = None

        max_corr, partner = None, None
        if key in name_to_idx and n_p >= 2:
            idx = name_to_idx[key]
            row = np.abs(corr[idx]).copy()
            row[idx] = -1.0
            j_best = int(np.argmax(row))
            max_corr = float(corr[idx, j_best])
            partner = names[j_best]

        limitation = ""
        advice = ""
        if key in fit.held:
            ident = "unobservable"
            limitation = fit.held[key]
            advice = _advice_for_pair([key])
        elif key in ("tau_d", "tau_m") and not fit.lag_split:
            ident = "weak"
            limitation = "correlated with delay/lag split (flat constant-sum ridge)"
            advice = _MANEUVER_ADVICE[frozenset(("tau_d", "tau_m"))]
        elif g.grade == "none":
            ident = "weak" if math.isfinite(v) else "unobservable"
            limitation = g.reason or "insufficient excitation"
            advice = _advice_for_pair([key, partner] if partner else [key])
        elif key == "thrust_per_kg" and "a" in fit.held:
            ident = "moderate"
            limitation = "conditional on held thrust curve a"
            advice = _MANEUVER_ADVICE[frozenset(("thrust_per_kg", "a"))]
        elif max_corr is not None and abs(max_corr) >= 0.85:
            ident = "moderate" if g.grade in ("A", "B") else "weak"
            limitation = f"correlated with {partner} (r={max_corr:+.2f})"
            advice = _advice_for_pair([key, partner] if partner else [key])
        elif g.grade == "A":
            ident = "strong"
        elif g.grade == "B":
            ident = "moderate"
            if partner and max_corr is not None and abs(max_corr) >= 0.6:
                limitation = f"moderately correlated with {partner} (r={max_corr:+.2f})"
        else:
            ident = "weak"
            limitation = g.reason or (f"wide interval (±{rel_hw:.0%})" if rel_hw else "")
            advice = _advice_for_pair([key, partner] if partner else [key])

        params[key] = ParameterObservability(
            name=key,
            grade=g.grade,
            identifiability=ident,
            model_quality_r2=r2_val,
            confidence_half_width=rel_hw,
            max_correlation=max_corr,
            most_correlated_with=partner,
            main_limitation=limitation,
            advice=advice,
        )

    # Derived physical inertias (explicitly surface unobservable mass / kappa dependencies)
    for ii, eff_key, needs_kappa in (
        ("inertia_xx", "eff_x", False),
        ("inertia_yy", "eff_y", False),
        ("inertia_zz", "eff_z", True),
    ):
        eff_obs = params[eff_key]
        if mass_kg is None or mass_kg <= 0.0:
            params[ii] = ParameterObservability(
                name=ii, grade="none", identifiability="unobservable",
                model_quality_r2=eff_obs.model_quality_r2, confidence_half_width=None,
                max_correlation=None, most_correlated_with=None,
                main_limitation="unknown vehicle mass",
                advice="supply mass_kg in the vehicle file or --mass-kg",
            )
        elif needs_kappa and (kappa is None or kappa <= 0.0):
            params[ii] = ParameterObservability(
                name=ii, grade="none", identifiability="unobservable",
                model_quality_r2=eff_obs.model_quality_r2, confidence_half_width=None,
                max_correlation=None, most_correlated_with=None,
                main_limitation="unknown torque coefficient (kappa)",
                advice="measure torque_to_thrust_m on a thrust stand or pick a catalog prop",
            )
        else:
            params[ii] = ParameterObservability(
                name=ii, grade=eff_obs.grade, identifiability=eff_obs.identifiability,
                model_quality_r2=eff_obs.model_quality_r2,
                confidence_half_width=eff_obs.confidence_half_width,
                max_correlation=eff_obs.max_correlation,
                most_correlated_with=eff_obs.most_correlated_with,
                main_limitation=eff_obs.main_limitation,
                advice=eff_obs.advice,
            )

    return ObservabilityReport(
        parameter_names=names,
        fisher_matrix=fisher,
        singular_values=svals,
        condition_number=cond,
        correlation_matrix=corr,
        weak_combinations=weak_combos,
        profiles=profiles,
        excitation_snr=excitation_snr,
        parameters=params,
    )


def format_observability_table(report: ObservabilityReport) -> str:
    """Format a compact plain-text observability table (Parameter, Grade, Identifiability,
    Model R^2, Main Limitation)."""
    header = (
        f"{'Parameter':16s} | {'Grade':5s} | {'Identifiability':15s} | {'R^2':6s} | Main limitation"
    )
    lines = [header, "-" * 80]
    for name, item in report.parameters.items():
        r2_s = f"{item.model_quality_r2:6.3f}" if item.model_quality_r2 is not None else "   n/a"
        lim = item.main_limitation or "-"
        lines.append(
            f"{name:16s} | {item.grade:5s} | {item.identifiability:15s} | {r2_s} | {lim}"
        )
    return "\n".join(lines)
