"""Permanent numerical regression benchmark suite for vehicle system identification and validation.

Evaluates models across up to three tiers:
1. Synthetic ground truth (always available, zero external logs required):
   - Standard excited flight + held-out strict/conditional validation
   - Short 60 s multi-seed flights (damping bias and 90% CI empirical coverage)
   - Multi-flight quiet + excited motor lag robustness
   - Multi-flight shared motor lag with distinct per-log transport delays
2. SITL / Gazebo logs (when a SITL log directory is supplied)
3. Real flight logs (public PX4 logs and/or Eschmann 2024 dataset when supplied)

Writes versioned JSON baselines and compares baseline vs candidate runs with regression flags
and Markdown tables suitable for CI summaries and PR comments.
"""

from __future__ import annotations

import datetime as _dt
import json
import math
import re
import subprocess
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from spectra_flight import __version__

from .analyzers.model.build import build_model
from .analyzers.model.fit import fit_model, predict
from .analyzers.model.samples import ModelSamples
from .model_file import write_text_atomic
from .rotors import RotorGeometry
from .validation import Flow, _horizon_errors, score_prediction, validate_logs
from .vehicle_file import load_vehicle_file

BENCHMARK_FORMAT = "spectra-flight-benchmark"
BENCHMARK_VERSION = 1

# Metric comparison metadata: (unit, lower_is_better, default_regression_tolerance)
# For bias metrics (signed), regression checks increase in abs(value).
_METRIC_SPEC: dict[str, tuple[str, str, float]] = {
    "roll_error_strict_pct": ("%", "lower", 3.0),
    "pitch_error_strict_pct": ("%", "lower", 3.0),
    "yaw_error_strict_pct": ("%", "lower", 4.0),
    "roll_error_conditional_pct": ("%", "lower", 3.0),
    "pitch_error_conditional_pct": ("%", "lower", 3.0),
    "yaw_error_conditional_pct": ("%", "lower", 4.0),
    "thrust_bias_pct": ("%", "abs_lower", 1.5),
    "motor_lag_error_ms": ("ms", "abs_lower", 3.0),
    "damping_bias_pct": ("%", "abs_lower", 3.0),
    "ci_coverage_pct": ("%", "higher", 8.0),
    # the cases' own metrics
    "thrust_bias_strict_pct": ("%", "abs_lower", 1.5),
    "thrust_bias_conditional_pct": ("%", "abs_lower", 1.5),
    "thrust_param_bias_pct": ("%", "abs_lower", 1.5),
    "motor_lag_shift_ms": ("ms", "abs_lower", 3.0),
    "shared_tau_m_error_ms": ("ms", "abs_lower", 3.0),
    "r2_z": ("", "higher", 0.02),
    "r2_x": ("", "higher", 0.02),
    "r2_y": ("", "higher", 0.02),
    "r2_yaw": ("", "higher", 0.02),
    # no truth to be nearer to (real and SITL flights): a change either way beyond the tolerance
    "lag_total_ms": ("ms", "stable", 5.0),
    "tau_m_ms": ("ms", "stable", 5.0),
    "recovered_tau_d_spread_ms": ("ms", "stable", 3.0),
    # the run's set-up, not a result
    "target_tau_d_spread_ms": ("ms", "info", 0.0),
    "n_seeds": ("", "info", 0.0),
}
# a metric not listed above: a change either way beyond this is flagged
_DEFAULT_SPEC = ("", "stable", 5.0)
# an axis's error over a prediction horizon (roll_h5s_strict_pct): graded as its axis's error
_HORIZON_ERROR = re.compile(r"(roll|pitch|yaw)_h\d+s_(strict|conditional)_pct")


def _spec(metric: str) -> tuple[str, str, float]:
    """(unit, direction, default tolerance) of a metric."""
    if metric in _METRIC_SPEC:
        return _METRIC_SPEC[metric]
    match = _HORIZON_ERROR.fullmatch(metric)
    if match:
        return _METRIC_SPEC[f"{match[1]}_error_{match[2]}_pct"]
    return _DEFAULT_SPEC


@dataclass(frozen=True)
class BenchmarkCase:
    """Numerical metrics from a single benchmark scenario."""

    name: str
    suite: str
    metrics: dict[str, float | None]
    notes: list[str] = field(default_factory=list)


@dataclass(frozen=True)
class BenchmarkResult:
    """Complete serialized benchmark report."""

    engine_version: str
    created: str
    git_commit: str
    suites: list[str]
    summary: dict[str, float | None]
    cases: list[BenchmarkCase]
    format: str = BENCHMARK_FORMAT
    version: int = BENCHMARK_VERSION


@dataclass(frozen=True)
class MetricComparison:
    """Comparison of one metric between baseline and candidate: a summary metric (case None)
    or one case's."""

    metric: str
    unit: str
    baseline: float | None
    candidate: float | None
    delta: float | None
    regressed: bool
    direction: str  # "lower" | "abs_lower" | "higher" | "stable" | "info"
    case: str | None = None
    # "ok", "regression", "missing" (the candidate ran its suite but has no finite value),
    # "not run" (the candidate did not run its suite), "new" (not in the baseline), "n/a"
    status: str = "ok"


@dataclass(frozen=True)
class BenchmarkComparison:
    """Structured diff between a baseline and candidate BenchmarkResult."""

    baseline_commit: str
    candidate_commit: str
    rows: list[MetricComparison]
    has_regressions: bool
    # the baseline's suites the candidate did not run: their rows are "not run", not passed
    not_run_suites: list[str] = field(default_factory=list)


# --- synthetic ground-truth generator (self-contained, no test imports) --------------------


def _quad_x_geometry(arm: float = 0.25) -> RotorGeometry:
    d = arm / math.sqrt(2.0)
    return RotorGeometry(
        x=np.array([d, -d, d, -d], dtype=np.float64),
        y=np.array([d, -d, -d, d], dtype=np.float64),
        spin=np.array([1.0, 1.0, -1.0, -1.0], dtype=np.float64),
        source="vehicle_file",
    )


def _synth_flight(
    *,
    seed: int = 1,
    duration_s: float = 120.0,
    rate_hz: float = 250.0,
    tau_d: float = 0.012,
    tau_m: float = 0.040,
    a: float = 0.5,
    c: float = 0.8,
    thrust_per_kg: float = 5.0,
    mu_z: float = 0.35,
    eff: tuple[float, float, float] = (110.0, 95.0, 12.0),
    damp: tuple[float, float, float] = (0.8, 0.7, 0.4),
    speed_moment: tuple[float, float] = (0.0, 0.0),
    quiet: bool = False,
    wdot_noise: float = 1.5,
    fz_noise: float = 0.3,
    excite: tuple[bool, bool, bool] = (True, True, True),
) -> tuple[ModelSamples, RotorGeometry, dict[str, float]]:
    """Deterministic closed-loop multicopter synthetic dataset with exact ground truth.
    `excite`: which of roll, pitch and yaw get the rate doublets (the others are held at 0)."""
    rng = np.random.default_rng(seed)
    g = _quad_x_geometry()
    n = int(round(duration_s * rate_hz))
    dt = 1.0 / rate_hz
    t = np.arange(n, dtype=np.float64) * dt

    # Reference rate doublets (roll, pitch, yaw) and vertical velocity / thrust steps
    w_sp = np.zeros((n, 3), dtype=np.float64)
    col_step = np.zeros(n, dtype=np.float64)
    if not quiet:
        k = 0
        t0 = 4.0
        while t0 + 2.0 < duration_s - 4.0:
            axis = k % 3
            amp = 1.6 if axis < 2 else 1.2
            sign = 1.0 if (k // 3) % 2 == 0 else -1.0
            m1 = (t >= t0) & (t < t0 + 0.5)
            m2 = (t >= t0 + 0.5) & (t < t0 + 1.0)
            if excite[axis]:
                w_sp[m1, axis] = sign * amp
                w_sp[m2, axis] = -sign * amp
            t0 += 4.5
            k += 1
        step_t = 6.0
        idx = 0
        while step_t + 3.0 < duration_s - 4.0:
            sign = 1.0 if idx % 2 == 0 else -1.0
            m1 = (t >= step_t) & (t < step_t + 1.2)
            m2 = (t >= step_t + 1.2) & (t < step_t + 2.4)
            col_step[m1] = sign * 0.28
            col_step[m2] = -sign * 0.28
            step_t += 10.0
            idx += 1
    else:
        # Gentle hover drift with tiny excitation
        for axis in range(3):
            w_sp[:, axis] = 0.02 * np.sin(2.0 * math.pi * (0.2 + 0.05 * axis) * t)

    # Battery voltage linear sag from 16.4 V to 14.8 V
    voltage = 16.4 - 1.6 * (t / max(duration_s, 1.0))
    v_ref = float(np.median(voltage))
    v_scale = (voltage / v_ref) ** c

    # Mixing matrix (rows: collective, -y roll, x pitch, spin yaw)
    mix = np.vstack([np.ones(4), -g.y, g.x, g.spin])
    pinv = np.linalg.pinv(mix)
    hover_f = 9.80665 / (4.0 * thrust_per_kg)

    # Closed-loop simulation with exact transport delay tau_d and 1st-order motor lag tau_m
    delay_steps = max(0, int(round(tau_d * rate_hz)))
    e_lag = math.exp(-dt / tau_m) if tau_m > 1e-6 else 0.0
    kp_w = np.array([12.0, 12.0, 6.0])
    eff_arr = np.array(eff, dtype=np.float64)

    u_cmd = np.zeros((n, 4), dtype=np.float64)
    u_lag = np.full(4, hover_f, dtype=np.float64)
    w = np.zeros((n, 3), dtype=np.float64)
    wdot = np.zeros((n, 3), dtype=np.float64)
    f_z = np.zeros(n, dtype=np.float64)
    w_z = np.zeros(n, dtype=np.float64)
    v_xy = np.zeros((n, 2), dtype=np.float64)
    # Slow horizontal air velocity wave
    v_xy[:, 0] = (0.3 if quiet else 2.5) * np.sin(2.0 * math.pi * 0.07 * t)
    v_xy[:, 1] = (0.3 if quiet else 2.2) * np.cos(2.0 * math.pi * 0.05 * t)

    hover_u = (
        (-(1.0 - a) + math.sqrt((1.0 - a) ** 2 + 4.0 * a * hover_f)) / (2.0 * a)
        if a > 1e-6
        else hover_f
    )
    w_cur = np.zeros(3, dtype=np.float64)
    vz_cur = 0.0
    for i in range(n):
        w[i] = w_cur
        w_z[i] = vz_cur
        # Rate + collective thrust doublet with soft vertical velocity damping
        des_alpha = kp_w * (w_sp[i] - w_cur)
        des_f = np.clip(4.0 * (hover_u + col_step[i]) + 0.08 * vz_cur, 0.4, 3.6)
        des_m = des_alpha / eff_arr
        alloc = pinv @ np.array([des_f, des_m[0], des_m[1], des_m[2]])
        u_i = np.clip(alloc, 0.05, 0.98)
        u_cmd[i] = u_i

        # Exact ZOH transport delay + 1st-order motor lag: ub[k] = e ub[k-1] + (1 - e) x[k-1]
        if i == 0:
            u_lag = u_cmd[0].copy()
        else:
            prev_idx = i - 1 - delay_steps
            u_del_prev = u_cmd[prev_idx] if prev_idx >= 0 else u_cmd[0]
            u_lag = e_lag * u_lag + (1.0 - e_lag) * u_del_prev
        f_motor = ((1.0 - a) * u_lag + a * u_lag * u_lag) * v_scale[i]

        # Specific force along body z (negative upward thrust)
        fz_i = -thrust_per_kg * float(np.sum(f_motor)) - mu_z * vz_cur
        f_z[i] = fz_i

        # Rotational acceleration
        tau_roll = float(-g.y @ f_motor)
        tau_pitch = float(g.x @ f_motor)
        tau_yaw = float(g.spin @ f_motor)
        a_x = eff[0] * tau_roll - damp[0] * w_cur[0] + speed_moment[0] * v_xy[i, 1]
        a_y = eff[1] * tau_pitch - damp[1] * w_cur[1] + speed_moment[1] * v_xy[i, 0]
        a_z = eff[2] * tau_yaw - damp[2] * w_cur[2]
        wdot_i = np.array([a_x, a_y, a_z], dtype=np.float64)
        wdot[i] = wdot_i

        w_cur = w_cur + wdot_i * dt
        vz_cur = vz_cur + (fz_i + 9.80665) * dt

    # Measurement noise (not fed back)
    wdot_meas = wdot + rng.normal(0.0, wdot_noise, size=wdot.shape)
    fz_meas = f_z + rng.normal(0.0, fz_noise, size=f_z.shape)

    samples = ModelSamples(
        t=t,
        u=u_cmd,
        w=w,
        wdot=wdot_meas,
        f_z=fz_meas,
        w_z=w_z,
        voltage=voltage,
        stretch=np.zeros(n, dtype=np.int64),
        rate_hz=rate_hz,
        motor_rate_hz=rate_hz,
        dynamic=True,
        dgyro_cutoff_hz=None,
        accel_cutoff_hz=None,
        w_z_source="ground velocity",
        thr_mdl_fac=0.0,
        hover_thrust=hover_f,
        w_sp=w_sp,
        v_xy=v_xy,
    )
    truth = {
        "thrust_per_kg": thrust_per_kg,
        "a": a,
        "c": c,
        "mu_z": mu_z,
        "eff_x": eff[0],
        "eff_y": eff[1],
        "eff_z": eff[2],
        "damp_x": damp[0],
        "damp_y": damp[1],
        "damp_z": damp[2],
        "speed_x": speed_moment[0],
        "speed_y": speed_moment[1],
        "tau_d": tau_d,
        "tau_m": tau_m,
        "lag_total": tau_d + tau_m,
    }
    return samples, g, truth


def _synth_flow(samples: ModelSamples, t: np.ndarray) -> Flow:
    """Build a synthetic Flow object aligned to prediction times `t`."""
    w = np.stack([np.interp(t, samples.t, samples.w[:, i]) for i in range(3)])
    v_xy = samples.v_xy if samples.v_xy is not None else np.zeros((len(samples.t), 2))
    vx = np.interp(t, samples.t, v_xy[:, 0])
    vy = np.interp(t, samples.t, v_xy[:, 1])
    vz = np.interp(t, samples.t, samples.w_z)
    return Flow(
        tilt_deg=np.full(len(t), 8.0, dtype=np.float64),
        rate_rad_s=np.sqrt((w * w).sum(axis=0)),
        speed_h=np.hypot(vx, vy),
        speed_v=vz,
    )


def _score_synthetic_holdout(
    fit_values: Mapping[str, float],
    train_v_ref: float,
    test_samples: ModelSamples,
    geom: RotorGeometry,
) -> dict[str, float | None]:
    """Score a fitted model on a held-out synthetic flight in strict and conditional modes."""
    # Strict mode: zero trim, training v_ref frozen
    p_strict = predict(test_samples, geom, fit_values, trim=(0.0, 0.0, 0.0), v_ref=train_v_ref)
    flow_s = _synth_flow(test_samples, p_strict.t)
    _, axes_s, _ = score_prediction(p_strict, flow_s, fit_values, in_sample=False,
                                    trim=(0.0, 0.0, 0.0))
    horizons_s = _horizon_errors(p_strict, fit_values, (0.0, 0.0, 0.0))

    # Conditional mode: refit constant rotational trim and v_ref on scored flight
    trim_c = [0.0, 0.0, 0.0]
    for i, ch in enumerate(("x", "y", "yaw")):
        if ch in p_strict.measured:
            trim_c[i] = float(np.mean(p_strict.measured[ch] - p_strict.predicted[ch]))
    p_cond = predict(test_samples, geom, fit_values, trim=tuple(trim_c), v_ref=None)
    flow_c = _synth_flow(test_samples, p_cond.t)
    _, axes_c, _ = score_prediction(p_cond, flow_c, fit_values, in_sample=False,
                                    trim=tuple(trim_c))

    out: dict[str, float | None] = {
        "roll_error_strict_pct": (
            None if axes_s["roll"].error is None else 100.0 * axes_s["roll"].error
        ),
        "pitch_error_strict_pct": (
            None if axes_s["pitch"].error is None else 100.0 * axes_s["pitch"].error
        ),
        "yaw_error_strict_pct": (
            None if axes_s["yaw"].error is None else 100.0 * axes_s["yaw"].error
        ),
        "thrust_bias_strict_pct": axes_s["thrust"].bias_pct,
        "roll_error_conditional_pct": (
            None if axes_c["roll"].error is None else 100.0 * axes_c["roll"].error
        ),
        "pitch_error_conditional_pct": (
            None if axes_c["pitch"].error is None else 100.0 * axes_c["pitch"].error
        ),
        "yaw_error_conditional_pct": (
            None if axes_c["yaw"].error is None else 100.0 * axes_c["yaw"].error
        ),
        "thrust_bias_conditional_pct": axes_c["thrust"].bias_pct,
    }
    for axis in ("roll", "pitch", "yaw"):
        for h_s, val in horizons_s.get(axis, {}).items():
            out[f"{axis}_h{int(h_s)}s_strict_pct"] = None if val is None else 100.0 * val
    return out


# --- suite runners -------------------------------------------------------------------------


def run_synthetic_benchmarks(
    *,
    seeds: Sequence[int] = (1, 2, 3, 4, 5),
    bootstrap: int = 40,
) -> tuple[list[BenchmarkCase], dict[str, float | None]]:
    """Run synthetic ground-truth benchmark cases and return (cases, aggregate_summary)."""
    cases: list[BenchmarkCase] = []

    # 1. Standard excited flight + held-out strict & conditional validation
    s_train, g_train, truth = _synth_flight(seed=seeds[0], duration_s=120.0)
    s_test, g_test, _ = _synth_flight(seed=seeds[0] + 100, duration_s=90.0)
    fit_std = fit_model([(s_train, g_train)], bootstrap=bootstrap, seed=0)
    train_v_ref = (
        float(np.median(s_train.voltage)) if s_train.voltage is not None else 15.6
    )
    holdout_metrics = _score_synthetic_holdout(fit_std.values, train_v_ref, s_test, g_test)
    lag_err_ms = 1000.0 * (fit_std.values["lag_total"] - truth["lag_total"])
    thrust_bias_pct = 100.0 * (
        fit_std.values["thrust_per_kg"] - truth["thrust_per_kg"]
    ) / truth["thrust_per_kg"]
    std_damp_errs = [
        100.0 * (fit_std.values[f"damp_{ax}"] - truth[f"damp_{ax}"]) / truth[f"damp_{ax}"]
        for ax in ("x", "y")
    ]
    std_metrics: dict[str, float | None] = {
        **holdout_metrics,
        "thrust_param_bias_pct": thrust_bias_pct,
        "motor_lag_error_ms": lag_err_ms,
        "damping_bias_pct": float(np.median(std_damp_errs)),
        "r2_z": fit_std.r2.get("z"),
        "r2_x": fit_std.r2.get("x"),
        "r2_y": fit_std.r2.get("y"),
        "r2_yaw": fit_std.r2.get("yaw"),
    }
    cases.append(BenchmarkCase("synthetic:standard_excited", "synthetic", std_metrics))

    # 2. Short 60 s excited flights: damping bias + 90% CI empirical coverage
    damp_biases: list[float] = []
    short_lag_errs: list[float] = []
    ci_hits = 0
    ci_total = 0
    ci_keys = ("thrust_per_kg", "eff_x", "eff_y", "eff_z", "damp_x", "damp_y", "lag_total")
    for seed in seeds:
        s60, g60, tr60 = _synth_flight(seed=seed, duration_s=60.0)
        f60 = fit_model([(s60, g60)], bootstrap=bootstrap, seed=seed)
        for ax in ("x", "y"):
            val = f60.values[f"damp_{ax}"]
            if math.isfinite(val):
                damp_biases.append(100.0 * (val - tr60[f"damp_{ax}"]) / tr60[f"damp_{ax}"])
        short_lag_errs.append(1000.0 * (f60.values["lag_total"] - tr60["lag_total"]))
        for k in ci_keys:
            lo, hi = f60.intervals[k]
            if math.isfinite(lo) and math.isfinite(hi):
                ci_total += 1
                if lo <= tr60[k] <= hi:
                    ci_hits += 1
    short_damp_median = float(np.median(damp_biases)) if damp_biases else math.nan
    short_lag_median = float(np.median(short_lag_errs)) if short_lag_errs else math.nan
    ci_cov_pct = 100.0 * ci_hits / ci_total if ci_total > 0 else math.nan
    cases.append(
        BenchmarkCase(
            "synthetic:short_60s",
            "synthetic",
            {
                "damping_bias_pct": short_damp_median,
                "motor_lag_error_ms": short_lag_median,
                "ci_coverage_pct": ci_cov_pct,
                "n_seeds": float(len(seeds)),
            },
        )
    )

    # 3. Multi-flight quiet + excited motor lag protection
    s_q, g_q, _ = _synth_flight(seed=seeds[0] + 50, duration_s=120.0, quiet=True)
    fit_qe = fit_model([(s_train, g_train), (s_q, g_q)], bootstrap=bootstrap, seed=0)
    qe_lag_err_ms = 1000.0 * (fit_qe.values["lag_total"] - truth["lag_total"])
    qe_lag_shift_ms = 1000.0 * (fit_qe.values["lag_total"] - fit_std.values["lag_total"])
    cases.append(
        BenchmarkCase(
            "synthetic:multiflight_quiet_excited",
            "synthetic",
            {
                "motor_lag_error_ms": qe_lag_err_ms,
                "motor_lag_shift_ms": qe_lag_shift_ms,
                "r2_x": fit_qe.r2.get("x"),
                "r2_y": fit_qe.r2.get("y"),
            },
        )
    )

    # 4. Multi-flight distinct transport delays tau_d with shared motor lag tau_m
    s_d1, g_d1, _ = _synth_flight(seed=seeds[0] + 20, duration_s=100.0, tau_d=0.004, tau_m=0.040)
    s_d2, g_d2, _ = _synth_flight(seed=seeds[0] + 21, duration_s=100.0, tau_d=0.024, tau_m=0.040)
    fit_dd = fit_model([(s_d1, g_d1), (s_d2, g_d2)], bootstrap=bootstrap, seed=0)
    tau_m_err_ms = 1000.0 * (fit_dd.values["tau_m"] - 0.040)
    td_spread_ms = (
        1000.0 * (fit_dd.tau_d_per_flight[1] - fit_dd.tau_d_per_flight[0])
        if fit_dd.tau_d_per_flight is not None and len(fit_dd.tau_d_per_flight) == 2
        else 0.0
    )
    cases.append(
        BenchmarkCase(
            "synthetic:multiflight_diff_delay",
            "synthetic",
            {
                "shared_tau_m_error_ms": tau_m_err_ms,
                "recovered_tau_d_spread_ms": td_spread_ms,
                "target_tau_d_spread_ms": 20.0,
            },
        )
    )

    summary: dict[str, float | None] = {
        "roll_error_strict_pct": holdout_metrics["roll_error_strict_pct"],
        "pitch_error_strict_pct": holdout_metrics["pitch_error_strict_pct"],
        "yaw_error_strict_pct": holdout_metrics["yaw_error_strict_pct"],
        "roll_error_conditional_pct": holdout_metrics["roll_error_conditional_pct"],
        "pitch_error_conditional_pct": holdout_metrics["pitch_error_conditional_pct"],
        "yaw_error_conditional_pct": holdout_metrics["yaw_error_conditional_pct"],
        "thrust_bias_pct": holdout_metrics["thrust_bias_strict_pct"],
        "motor_lag_error_ms": lag_err_ms,
        "damping_bias_pct": short_damp_median,
        "ci_coverage_pct": ci_cov_pct,
    }
    return cases, summary


def _first_ulg(directory: Path) -> Path | None:
    if not directory.is_dir():
        return None
    ulgs = sorted(directory.glob("*.ulg"))
    return ulgs[0] if ulgs else None


def _extract_validation_metrics(
    model_path_or_file,
    log_paths: Sequence[Path],
    *,
    vehicle_data=None,
) -> dict[str, float | None]:
    """Validate a ModelFile against `log_paths` in both strict and conditional modes."""
    rep_s = validate_logs(
        model_path_or_file, "benchmark", log_paths, vehicle_data=vehicle_data, mode="strict"
    )
    rep_c = validate_logs(
        model_path_or_file, "benchmark", log_paths, vehicle_data=vehicle_data, mode="conditional"
    )
    out: dict[str, float | None] = {}
    for label, rep in (("strict", rep_s), ("conditional", rep_c)):
        for axis in ("roll", "pitch", "yaw"):
            sc = rep.axes.get(axis)
            out[f"{axis}_error_{label}_pct"] = (
                None if sc is None or sc.error is None else 100.0 * sc.error
            )
        th = rep.axes.get("thrust")
        out[f"thrust_bias_{label}_pct"] = None if th is None else th.bias_pct
    return out


def _default_gz_vehicle_file() -> Path | None:
    """Locate the repository's Gazebo x500 vehicle file when running from a source checkout."""
    root = Path(__file__).resolve().parents[3]
    candidate = root / "examples" / "sitl-gate" / "vehicles" / "gz-x500.yaml"
    return candidate if candidate.is_file() else None


def run_sitl_benchmarks(
    sitl_dir: Path,
    *,
    fw_logs_dir: Path | None = None,
    gz_vehicle_file: Path | None = None,
) -> list[BenchmarkCase]:
    """Run SIH, Gazebo, and optional fixed-wing SITL fit + hold-out validation benchmarks."""
    cases: list[BenchmarkCase] = []
    if sitl_dir.is_dir():
        gz_vpath = gz_vehicle_file if gz_vehicle_file is not None else _default_gz_vehicle_file()
        gz_vdata = (
            load_vehicle_file(gz_vpath)
            if (gz_vpath is not None and gz_vpath.is_file())
            else None
        )
        pairs = [
            ("sitl:sih_stock", sitl_dir / "model-stock", sitl_dir / "stock-1", None, None),
            (
                "sitl:gazebo_x500",
                sitl_dir / "gz-model-2",
                sitl_dir / "gz-stock-1",
                gz_vdata,
                gz_vpath,
            ),
        ]
        for name, train_dir, test_dir, vdata, vpath in pairs:
            train_log = _first_ulg(train_dir)
            test_log = _first_ulg(test_dir)
            if train_log is None or test_log is None:
                continue
            model, _ = build_model([train_log], vdata)
            metrics = _extract_validation_metrics(model, [test_log], vehicle_data=vdata)
            lag = model.coefficients["lag_total"].value
            metrics["lag_total_ms"] = None if lag is None else 1000.0 * float(lag)
            notes = [f"train={train_log.name}", f"test={test_log.name}"]
            if vpath is not None:
                notes.append(f"vehicle={vpath.name}")
            cases.append(BenchmarkCase(name, "sitl", metrics, notes))

    if fw_logs_dir is not None and fw_logs_dir.is_dir():
        fw_log = fw_logs_dir / "standardplane_model.ulg"
        if fw_log.is_file():
            # 56 s in-air flight (3 x 20 s blocks): holdout_every=2 holds out the middle 20 s
            # block while keeping the roll/pitch excitations in train.
            model_fw, _ = build_model([fw_log], None, holdout_every=2)
            metrics_fw = _extract_validation_metrics(model_fw, [fw_log])
            metrics_fw.pop("thrust_bias_strict_pct", None)
            metrics_fw.pop("thrust_bias_conditional_pct", None)
            cases.append(
                BenchmarkCase(
                    "sitl:fw_standardplane",
                    "sitl",
                    metrics_fw,
                    [f"log={fw_log.name}", "holdout_every=2"],
                )
            )
        sih_fw_tr = fw_logs_dir / "sih-fw-train.ulg"
        sih_fw_te = fw_logs_dir / "sih-fw-test.ulg"
        if sih_fw_tr.is_file() and sih_fw_te.is_file():
            model_sih_fw, _ = build_model([sih_fw_tr], None)
            metrics_sih_fw = _extract_validation_metrics(model_sih_fw, [sih_fw_te])
            metrics_sih_fw.pop("thrust_bias_strict_pct", None)
            metrics_sih_fw.pop("thrust_bias_conditional_pct", None)
            cases.append(
                BenchmarkCase(
                    "sitl:fw_sih",
                    "sitl",
                    metrics_sih_fw,
                    [f"train={sih_fw_tr.name}", f"test={sih_fw_te.name}"],
                )
            )
        sih_vt_tr = fw_logs_dir / "sih-vtol-train.ulg"
        sih_vt_te = fw_logs_dir / "sih-vtol-test.ulg"
        if sih_vt_tr.is_file() and sih_vt_te.is_file():
            model_sih_vt, _ = build_model([sih_vt_tr], None)
            metrics_sih_vt = _extract_validation_metrics(model_sih_vt, [sih_vt_te])
            cases.append(
                BenchmarkCase(
                    "sitl:vtol_sih",
                    "sitl",
                    metrics_sih_vt,
                    [f"train={sih_vt_tr.name}", f"test={sih_vt_te.name}"],
                )
            )
    return cases


def run_real_benchmarks(
    *,
    public_logs_dir: Path | None = None,
    eschmann_dir: Path | None = None,
) -> list[BenchmarkCase]:
    """Run real-flight benchmarks on public PX4 logs and/or Eschmann 2024 logs."""
    cases: list[BenchmarkCase] = []

    if eschmann_dir is not None and eschmann_dir.is_dir():
        ulgs = sorted(eschmann_dir.glob("log_*.ulg"))
        vfile = eschmann_dir / "eschmann-large.yaml"
        vdata = load_vehicle_file(vfile) if vfile.is_file() else None
        if len(ulgs) >= 4:
            # All-4 multi-flight fit stability + hold-out on log 65
            model_all, _ = build_model(ulgs[:4], vdata)
            lag_all = model_all.coefficients["lag_total"].value
            tau_m_all = model_all.coefficients["tau_m"].value
            cases.append(
                BenchmarkCase(
                    "real:eschmann_all4",
                    "real",
                    {
                        "lag_total_ms": None if lag_all is None else 1000.0 * float(lag_all),
                        "tau_m_ms": None if tau_m_all is None else 1000.0 * float(tau_m_all),
                    },
                    [f"logs={len(ulgs[:4])}"],
                )
            )
            train_loo = [ulgs[0], ulgs[1], ulgs[3]]  # 63, 64, 66 -> hold out 65
            test_loo = ulgs[2]
            model_loo, _ = build_model(train_loo, vdata)
            loo_metrics = _extract_validation_metrics(model_loo, [test_loo], vehicle_data=vdata)
            cases.append(
                BenchmarkCase(
                    "real:eschmann_holdout_65",
                    "real",
                    loo_metrics,
                    [f"test={test_loo.name}"],
                )
            )

    if public_logs_dir is not None and public_logs_dir.is_dir():
        for prefix in ("0e913883", "fe53b4ce"):
            matches = sorted(public_logs_dir.glob(f"{prefix}*.ulg"))
            if not matches:
                continue
            log_path = matches[0]
            model, _ = build_model([log_path], None, holdout_every=4)
            metrics = _extract_validation_metrics(model, [log_path])
            lag = model.coefficients["lag_total"].value
            metrics["lag_total_ms"] = None if lag is None else 1000.0 * float(lag)
            cases.append(
                BenchmarkCase(
                    f"real:public_{prefix}",
                    "real",
                    metrics,
                    [f"log={log_path.name}", "holdout_every=4"],
                )
            )

    return cases


def _git_commit() -> str:
    try:
        out = subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        return out or "unknown"
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def run_benchmarks(
    *,
    suites: Sequence[str] = ("synthetic",),
    seeds: Sequence[int] = (1, 2, 3, 4, 5),
    bootstrap: int = 40,
    sitl_dir: Path | None = None,
    public_logs_dir: Path | None = None,
    eschmann_dir: Path | None = None,
    fw_logs_dir: Path | None = None,
    gz_vehicle_file: Path | None = None,
) -> BenchmarkResult:
    """Execute requested benchmark suites and return a versioned BenchmarkResult."""
    cases: list[BenchmarkCase] = []
    summary: dict[str, float | None] = {}
    ran_suites: list[str] = []

    if "synthetic" in suites:
        syn_cases, syn_summary = run_synthetic_benchmarks(seeds=seeds, bootstrap=bootstrap)
        cases.extend(syn_cases)
        summary.update(syn_summary)
        ran_suites.append("synthetic")

    if "sitl" in suites and (sitl_dir is not None or fw_logs_dir is not None):
        sitl_cases = run_sitl_benchmarks(
            Path(sitl_dir) if sitl_dir is not None else Path("__none__"),
            fw_logs_dir=None if fw_logs_dir is None else Path(fw_logs_dir),
            gz_vehicle_file=None if gz_vehicle_file is None else Path(gz_vehicle_file),
        )
        if sitl_cases:
            cases.extend(sitl_cases)
            ran_suites.append("sitl")

    if "real" in suites and (public_logs_dir is not None or eschmann_dir is not None):
        real_cases = run_real_benchmarks(
            public_logs_dir=None if public_logs_dir is None else Path(public_logs_dir),
            eschmann_dir=None if eschmann_dir is None else Path(eschmann_dir),
        )
        if real_cases:
            cases.extend(real_cases)
            ran_suites.append("real")

    return BenchmarkResult(
        engine_version=__version__,
        created=_dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        git_commit=_git_commit(),
        suites=ran_suites,
        summary=summary,
        cases=cases,
    )


# --- persistence ---------------------------------------------------------------------------


def write_benchmark(result: BenchmarkResult, path: Path) -> None:
    """Atomically write a BenchmarkResult to JSON."""
    payload = {
        "format": result.format,
        "version": result.version,
        "engine_version": result.engine_version,
        "created": result.created,
        "git_commit": result.git_commit,
        "suites": list(result.suites),
        "summary": {
            k: (None if v is None or not math.isfinite(v) else float(v))
            for k, v in result.summary.items()
        },
        "cases": [
            {
                "name": c.name,
                "suite": c.suite,
                "metrics": {
                    k: (None if v is None or not math.isfinite(v) else float(v))
                    for k, v in c.metrics.items()
                },
                "notes": list(c.notes),
            }
            for c in result.cases
        ],
    }
    write_text_atomic(Path(path), json.dumps(payload, indent=2) + "\n")


def read_benchmark(path: Path) -> BenchmarkResult:
    """Read and validate a BenchmarkResult from JSON."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("format") != BENCHMARK_FORMAT:
        raise ValueError(f"unexpected benchmark format: {data.get('format')!r}")
    if data.get("version") != BENCHMARK_VERSION:
        raise ValueError(f"unsupported benchmark version: {data.get('version')!r}")
    cases = [
        BenchmarkCase(
            name=str(c["name"]),
            suite=str(c["suite"]),
            metrics={str(k): (None if v is None else float(v)) for k, v in c["metrics"].items()},
            notes=[str(n) for n in c.get("notes", [])],
        )
        for c in data.get("cases", [])
    ]
    return BenchmarkResult(
        format=str(data["format"]),
        version=int(data["version"]),
        engine_version=str(data.get("engine_version", "")),
        created=str(data.get("created", "")),
        git_commit=str(data.get("git_commit", "")),
        suites=[str(s) for s in data.get("suites", [])],
        summary={
            str(k): (None if v is None else float(v))
            for k, v in data.get("summary", {}).items()
        },
        cases=cases,
    )


# --- comparison & Markdown rendering -------------------------------------------------------


def compare_benchmarks(
    baseline: BenchmarkResult,
    candidate: BenchmarkResult,
    tolerances: Mapping[str, float] | None = None,
) -> BenchmarkComparison:
    """Compare `candidate` against `baseline`: the summary metrics and every case's metrics.

    A metric regresses when it moves the wrong way past its tolerance (_METRIC_SPEC, or
    `tolerances` by metric name). A metric the baseline has a finite value for is "missing", and
    a regression, when the candidate ran its suite but has no finite value for it (or not the
    case at all). The rows of a suite the candidate did not run are "not run", neither passed
    nor failed, and the comparison lists the suite in not_run_suites. A metric or case only the
    candidate has is "new"."""
    tols = dict(tolerances or {})
    ran = set(candidate.suites)
    rows: list[MetricComparison] = []

    def compare(case: str | None, suite: str, metric: str, b: float | None,
                c: float | None, in_baseline: bool) -> None:
        unit, direction, default_tol = _spec(metric)
        tol = float(tols.get(metric, default_tol))
        b_ok = b is not None and math.isfinite(b)
        c_ok = c is not None and math.isfinite(c)
        if not b_ok:
            status = "new" if c_ok and not in_baseline else "n/a"
            rows.append(MetricComparison(metric, unit, b, c, None, False, direction, case,
                                         status))
            return
        if suite not in ran:
            rows.append(MetricComparison(metric, unit, b, c, None, False, direction, case,
                                         "not run"))
            return
        if not c_ok:
            rows.append(MetricComparison(metric, unit, b, c, None, direction != "info",
                                         direction, case,
                                         "missing" if direction != "info" else "n/a"))
            return
        delta = c - b
        if direction == "lower":
            regressed = delta > tol
        elif direction == "abs_lower":
            regressed = (abs(c) - abs(b)) > tol
        elif direction == "higher":
            regressed = -delta > tol
        elif direction == "stable":
            regressed = abs(delta) > tol
        else:  # "info": the run's set-up
            regressed = False
        rows.append(MetricComparison(metric, unit, b, c, delta, regressed, direction, case,
                                     "regression" if regressed else "ok"))

    for metric in dict.fromkeys([*baseline.summary, *candidate.summary]):
        compare(None, "synthetic", metric, baseline.summary.get(metric),
                candidate.summary.get(metric), metric in baseline.summary)

    base_cases = {c.name: c for c in baseline.cases}
    cand_cases = {c.name: c for c in candidate.cases}
    for name in dict.fromkeys([*base_cases, *cand_cases]):
        b_case, c_case = base_cases.get(name), cand_cases.get(name)
        suite = (b_case or c_case).suite  # type: ignore[union-attr]
        b_metrics = b_case.metrics if b_case is not None else {}
        c_metrics = c_case.metrics if c_case is not None else {}
        for metric in dict.fromkeys([*b_metrics, *c_metrics]):
            compare(name, suite, metric, b_metrics.get(metric), c_metrics.get(metric),
                    metric in b_metrics)

    not_run = sorted(set(baseline.suites) - ran)
    return BenchmarkComparison(
        baseline_commit=baseline.git_commit,
        candidate_commit=candidate.git_commit,
        rows=rows,
        has_regressions=any(r.regressed for r in rows),
        not_run_suites=not_run,
    )


def _fmt_val(v: float | None, unit: str) -> str:
    if v is None or not math.isfinite(v):
        return "n/a"
    return f"{v:.2f} {unit}".strip()


def format_comparison_markdown(cmp: BenchmarkComparison) -> str:
    """Render the comparison as Markdown: the summary table (Metric | Baseline | Candidate |
    Change | Status), then one per case (Case | Metric | ...), and the suites not run."""
    lines = [
        f"## Regression Benchmark Comparison (`{cmp.baseline_commit}` -> `{cmp.candidate_commit}`)",
        "",
    ]
    if cmp.not_run_suites:
        lines += [f"**Not run in the candidate:** {', '.join(cmp.not_run_suites)} (their cases "
                  "are neither passed nor failed).", ""]

    def cells(r: MetricComparison) -> str:
        d_s = "n/a" if r.delta is None else f"{r.delta:+.2f} {r.unit}".strip()
        return (f"{_fmt_val(r.baseline, r.unit)} | {_fmt_val(r.candidate, r.unit)} | {d_s} | "
                f"{r.status.upper() if r.status != 'ok' else 'OK'}")

    lines += ["| Metric | Baseline | Candidate | Change | Status |",
              "| --- | ---: | ---: | ---: | --- |"]
    lines += [f"| `{r.metric}` | {cells(r)} |" for r in cmp.rows if r.case is None]
    case_rows = [r for r in cmp.rows if r.case is not None]
    if case_rows:
        lines += ["", "### Per case", "",
                  "| Case | Metric | Baseline | Candidate | Change | Status |",
                  "| --- | --- | ---: | ---: | ---: | --- |"]
        lines += [f"| `{r.case}` | `{r.metric}` | {cells(r)} |" for r in case_rows]
    return "\n".join(lines) + "\n"


def format_benchmark_markdown(result: BenchmarkResult) -> str:
    """Render a single BenchmarkResult as a concise Markdown report."""
    lines = [
        f"## Benchmark Summary (`{result.git_commit}`, v{result.engine_version})",
        "",
        f"- Created: `{result.created}`",
        f"- Suites: `{', '.join(result.suites)}`",
        "",
        "| Metric | Value |",
        "| --- | ---: |",
    ]
    for metric, val in result.summary.items():
        unit = _METRIC_SPEC.get(metric, ("", "lower", 0.0))[0]
        lines.append(f"| `{metric}` | {_fmt_val(val, unit)} |")

    if result.cases:
        lines.extend(["", "### Case Details", ""])
        for case in result.cases:
            lines.append(f"#### `{case.name}`")
            if case.notes:
                lines.append(f"Notes: {', '.join(case.notes)}")
            lines.append("")
            lines.append("| Metric | Value |")
            lines.append("| --- | ---: |")
            for k, v in case.metrics.items():
                val_s = "n/a" if v is None or not math.isfinite(v) else f"{v:.3f}"
                lines.append(f"| `{k}` | {val_s} |")
            lines.append("")

    return "\n".join(lines) + "\n"
