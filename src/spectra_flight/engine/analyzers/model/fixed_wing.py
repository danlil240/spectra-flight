"""Fixed-wing vehicle model identification: dynamic-pressure-scaled rotational dynamics,
lift curve, drag/glide polar integration, and dimensionless aerodynamic derivatives.

Equations (PX4 body FRD axes p, q, r; normalized control surfaces delta_a, delta_e, delta_r in
[-1, 1]; dynamic pressure qbar = 0.5 * rho * V^2):

    p_dot = qbar * (L_da * delta_a - L_p * (p / V) + tau_p)
    q_dot = qbar * (M_de * delta_e - M_q * (q / V) + M_alpha * alpha + tau_q)
    r_dot = qbar * (N_dr * delta_r - N_r * (r / V) + tau_r)

`tau_{p,q,r}` is per-flight aerodynamic trim (stored at reference dynamic pressure
`0.5 * RHO_SEA_LEVEL * v_ref^2` in `flights[].trim_rad_s2`). `M_alpha` and lift-curve slope
`cl_alpha` use inertial body-frame `alpha = atan2(w_b, u_b)` only when `alpha` is well-excited
and non-collinear; otherwise they are reported honestly as `not_determined`.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace

import numpy as np
from scipy.signal import butter, sosfilt, sosfilt_zi, sosfiltfilt

from ... import topic_map
from ...air_velocity import body_air_velocity, resolve_wind
from ...filters import lowpass as causal_lowpass
from ...model_file import FW_COEFFICIENTS, Coefficient
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from ...vehicle_file import VehicleData
from .._common import Span, air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ..drag import fixed_wing as fw_drag
from ..drag.samples import _quaternion_at, stacked
from ..tuning.loops import split_spans

RHO_SEA_LEVEL = 1.225
G = 9.80665

MIN_AIRSPEED_M_S = 8.0
MAX_SERVO_ABS = 0.98
MIN_STRETCH_S = 1.5
EDGE_TRIM_S = 0.25
FIT_RATE_HZ = 100.0
MIN_RATE_HZ = 20.0
FILTER_CUTOFF_HZ = 8.0
BLOCK_S = 1.0
BOOTSTRAP_DRAWS = 50

# Excitation & conditioning thresholds
MIN_SERVO_STD = 0.025  # minimum control surface RMS excitation to identify an axis
MIN_ALPHA_STD_RAD = math.radians(1.5)
MIN_BETA_STD_RAD = math.radians(1.0)
MIN_RATE_STD = 0.03  # rad/s for cross-rate coupling
MIN_RATE_HAT_STD = 0.0005  # nondimensional rate p_hat/q_hat/r_hat excitation
MAX_ALPHA_ABS_RAD = math.radians(30.0)
MAX_ALPHA_VIF = 15.0  # refuse optional terms if collinear with base regressors
MIN_TERM_SN = 1.25  # |val| / half_width > 1.25 on top of non-zero 90% CI
MIN_SAMPLES_AXIS = 40

# Closed-loop instrumental variables (2SLS on delayed rate setpoints, mirroring multicopter fit.py)
INSTRUMENTS = True  # False forces plain OLS on every axis
IV_DELAYS_S = (0.04, 0.08, 0.12)  # s; shorter than MC (0.10-0.20) for faster FW rate poles
IV_BOOTSTRAP_DRAWS = 200  # block-sum 2SLS bootstrap draws for stable 5th/95th percentiles
IV_MIN_F = 20.0  # Cragg-Donald F (above Stock-Yogo 5% maximal relative bias critical value ~15.7)
IV_MIN_RHO2 = 0.04  # minimum canonical correlation rho^2 (blocks unexcited long flights)
MIN_SETPOINT_STD = 0.03  # rad/s minimum rate setpoint excitation to enable IV
NO_SETPOINTS_NOTE = "closed-loop bias possible: no rate setpoints to use as instruments"

# First-order control-surface servo lag identification (tau_s * d(delta)/dt = delta_cmd - delta)
SERVO_LAG_GRID_S = (0.0, 0.010, 0.020, 0.030, 0.045, 0.060, 0.080)
SERVO_LAG_MIN_GAIN = 0.03  # minimum summed rotational R^2 improvement to adopt tau_servo > 0
SERVO_LAG_MIN_RATE_HZ = 40.0  # minimum sample rate to search servo lag

FW_NOT_MODELLED = (
    "propwash over control surfaces",
    "nonlinear stall and post-stall aerodynamics",
    "servo actuator deadband and rate limits",
    "gyroscopic propeller moments",
    "products of inertia (I_xz)",
    "ground effect",
    "battery voltage sag on propulsion",
)

FW_UNITS: dict[str, str] = {
    "ld_max": "",
    "v_bg": "m/s",
    "v_ms": "m/s",
    "cd0": "",
    "induced_k": "",
    "oswald_e": "",
    "cd_beta": "1/rad^2",
    "cl_0": "",
    "cl_alpha": "1/rad",
    "cl_q": "1/rad",
    "cl_de": "",
    "cy_beta": "1/rad",
    "cy_p": "1/rad",
    "cy_r": "1/rad",
    "cy_dr": "",
    "roll_ctrl_eff": "rad/s^2/Pa",
    "roll_damp": "m/(Pa*s^2)",
    "roll_beta": "rad/s^2/(Pa*rad)",
    "roll_yaw_rate": "m/(Pa*s^2)",
    "roll_rudder": "rad/s^2/Pa",
    "pitch_ctrl_eff": "rad/s^2/Pa",
    "pitch_damp": "m/(Pa*s^2)",
    "pitch_alpha": "rad/s^2/(Pa*rad)",
    "yaw_ctrl_eff": "rad/s^2/Pa",
    "yaw_damp": "m/(Pa*s^2)",
    "yaw_beta": "rad/s^2/(Pa*rad)",
    "yaw_roll_rate": "m/(Pa*s^2)",
    "yaw_aileron": "rad/s^2/Pa",
    "cl_beta": "1/rad",
    "cl_p": "1/rad",
    "cl_r": "1/rad",
    "cl_da": "",
    "cl_dr": "",
    "cm_0": "",
    "cm_alpha": "1/rad",
    "cm_q": "1/rad",
    "cm_de": "",
    "cn_beta": "1/rad",
    "cn_p": "1/rad",
    "cn_r": "1/rad",
    "cn_da": "",
    "cn_dr": "",
    "mass": "kg",
    "inertia_xx": "kg m^2",
    "inertia_yy": "kg m^2",
    "inertia_zz": "kg m^2",
    "servo_lag": "s",
}

FW_CANONICALS = tuple(dict.fromkeys((
    *fw_drag.CANONICALS,
    *(f"servos.output{i}" for i in range(8)),
    *(f"controls.{name}" for name in ("roll", "pitch", "yaw", "throttle")),
    *(f"rate.{axis}.measured" for axis in topic_map.AXES),
    *(f"rate.{axis}.setpoint" for axis in topic_map.AXES),
    *(f"angular_accel.{axis}" for axis in "xyz"),
    "specific_force.x",
    "specific_force.y",
    "specific_force.z",
    "motors.output0",
    "wind.north",
    "wind.east",
    *(f"attitude.q{i}" for i in range(4)),
    *(f"velocity.{axis}" for axis in "xyz"),
    "position.z",
)))

# PX4 CA_SV_CS*_TYPE constants for control-surface mapping
_CS_AILERON_L = 1
_CS_AILERON_R = 2
_CS_ELEVATOR = 3
_CS_RUDDER = 4
_CS_ELEVON_L = 5
_CS_ELEVON_R = 6
_CS_VTAIL_L = 7
_CS_VTAIL_R = 8
_CS_AILERON_SINGLE = 15  # single-channel aileron (e.g. SIH airplane, standard VTOL, Y-harness RC)


@dataclass(frozen=True)
class FWModelSamples:
    """Resampled, contiguous fixed-wing flight samples for rotational & aero identification."""

    t: np.ndarray  # (n,) s
    stretch: np.ndarray  # (n,) int stretch id
    v_tas: np.ndarray  # (n,) m/s
    rho: np.ndarray  # (n,) kg/m^3
    qbar: np.ndarray  # (n,) Pa = 0.5 * rho * V^2
    rates: np.ndarray  # (n, 3) rad/s [p, q, r]
    ang_accel: np.ndarray  # (n, 3) rad/s^2 [pdot, qdot, rdot]
    surfaces: np.ndarray  # (n, 3) normalized [-1, 1] [aileron, elevator, rudder] (NaN if missing)
    alpha: np.ndarray | None  # (n,) rad air-relative atan2(w_a, u_a), or None
    az_b: np.ndarray | None  # (n,) m/s^2 body-z specific force (negative in 1g upright), or None
    rate_hz: float
    v_ref: float  # median TAS [m/s]
    surface_map_note: str
    rho_source: str
    beta: np.ndarray | None = None  # (n,) rad air-relative asin(v_a / V_a), or None
    ax_b: np.ndarray | None = None  # (n,) m/s^2 body-x specific force, or None
    ay_b: np.ndarray | None = None  # (n,) m/s^2 body-y specific force, or None
    throttle: np.ndarray | None = None  # (n,) normalized pusher throttle [0, 1], or None
    wind_source: str = "ground_velocity"
    wind_ne: tuple[float, float] | None = None
    # IMU_DGYRO_CUTOFF [Hz] when ang_accel came from PX4's causally filtered xyz_derivative;
    # None when ang_accel came from np.gradient or the log carries no cutoff parameter.
    dgyro_cutoff_hz: float | None = None
    # Held rate setpoints [p_sp, q_sp, r_sp] rad/s on `t` for closed-loop IV, or None.
    rate_sp: np.ndarray | None = None


@dataclass(frozen=True)
class FWAxisFit:
    axis: str  # "roll" | "pitch" | "yaw"
    ctrl_key: str
    damp_key: str
    alpha_key: str | None
    ctrl_val: float
    ctrl_ci: tuple[float, float] | None
    damp_val: float
    damp_ci: tuple[float, float] | None
    alpha_val: float | None
    alpha_ci: tuple[float, float] | None
    trims_per_pa: list[float]  # one per flight
    r2: float
    n_samples: int
    servo_std: float
    rate_std: float
    alpha_std: float
    alpha_used: bool
    alpha_reason: str
    skip_reason: str
    extra_vals: dict[str, float | None] | None = None
    extra_cis: dict[str, tuple[float, float] | None] | None = None
    extra_reasons: dict[str, str] | None = None
    zero_val: float | None = None
    zero_ci: tuple[float, float] | None = None
    zero_reason: str = ""
    method: str = "ols"  # "instruments" | "ols"
    method_note: str = ""
    first_stage_f: float | None = None
    first_stage_rho2: float | None = None
    r2_iv: float | None = None
    r2_rate: float | None = None


@dataclass(frozen=True)
class FWLiftFit:
    cl_0: float | None
    cl_0_ci: tuple[float, float] | None
    cl_alpha: float | None
    cl_alpha_ci: tuple[float, float] | None
    r2: float
    n_samples: int
    reason: str
    cl_q: float | None = None
    cl_q_ci: tuple[float, float] | None = None
    cl_q_reason: str = ""
    cl_de: float | None = None
    cl_de_ci: tuple[float, float] | None = None
    cl_de_reason: str = ""


@dataclass(frozen=True)
class FWSideFit:
    cy_beta: float | None
    cy_beta_ci: tuple[float, float] | None
    cy_p: float | None
    cy_p_ci: tuple[float, float] | None
    cy_r: float | None
    cy_r_ci: tuple[float, float] | None
    cy_dr: float | None
    cy_dr_ci: tuple[float, float] | None
    r2: float
    n_samples: int
    reason: str
    extra_reasons: dict[str, str] | None = None


@dataclass(frozen=True)
class FWDragBetaFit:
    cd_beta: float | None
    cd_beta_ci: tuple[float, float] | None
    r2: float
    n_samples: int
    reason: str


@dataclass(frozen=True)
class FWModelFit:
    axes: dict[str, FWAxisFit]
    lift: FWLiftFit
    v_refs: list[float]  # per-flight median TAS [m/s]
    trims_rad_s2: list[list[float | None]]  # per-flight [roll, pitch, yaw] at q_ref(v_ref)
    # Filtered curves for the first flight (per channel, matching lengths & timestamps)
    plot_t: dict[str, np.ndarray]
    plot_measured: dict[str, np.ndarray]
    plot_predicted: dict[str, np.ndarray]
    side: FWSideFit | None = None
    drag_beta: FWDragBetaFit | None = None
    wind_source: str = "ground_velocity"
    servo_lag_s: float = 0.0


@dataclass(frozen=True)
class FWPrediction:
    """Filtered fixed-wing angular acceleration prediction and rate-integration inputs."""

    t: np.ndarray
    stretch: np.ndarray
    measured: dict[str, np.ndarray]  # "x", "y", "yaw" -> rad/s^2
    predicted: dict[str, np.ndarray]  # "x", "y", "yaw" -> rad/s^2
    drive: dict[str, np.ndarray]  # "x", "y", "yaw" -> drive without damping (rad/s^2)
    damp_rate: dict[str, np.ndarray]  # "x", "y", "yaw" -> effective time-varying damping (1/s)
    rate: dict[str, np.ndarray]  # "x", "y", "yaw" -> measured rate (rad/s)


@dataclass(frozen=True)
class FWGrade:
    grade: str  # "A" | "B" | "C" | "none"
    note: str


# --- helpers ---------------------------------------------------------------------------------


def _interp_finite(t: np.ndarray, s: Signal) -> np.ndarray:
    ts = np.asarray(s.t, dtype=np.float64)
    ys = np.asarray(s.y, dtype=np.float64)
    ok = np.isfinite(ts) & np.isfinite(ys)
    if np.sum(ok) < 2:
        return np.full(len(t), np.nan)
    ts, ys = ts[ok], ys[ok]
    order = np.argsort(ts, kind="stable")
    ts, ys = ts[order], ys[order]
    keep = np.append(ts[1:] != ts[:-1], True)
    ts, ys = ts[keep], ys[keep]
    out = np.interp(t, ts, ys)
    out[(t < ts[0]) | (t > ts[-1])] = np.nan
    return out


def _held_finite(t: np.ndarray, s: Signal) -> np.ndarray:
    """Zero-order hold of finite sorted samples of `s` onto `t` (clamped at edges)."""
    ts = np.asarray(s.t, dtype=np.float64)
    ys = np.asarray(s.y, dtype=np.float64)
    ok = np.isfinite(ts) & np.isfinite(ys)
    if np.sum(ok) < 2:
        return np.full(len(t), np.nan)
    ts, ys = ts[ok], ys[ok]
    order = np.argsort(ts, kind="stable")
    ts, ys = ts[order], ys[order]
    keep = np.append(ts[1:] != ts[:-1], True)
    ts, ys = ts[keep], ys[keep]
    idx = np.searchsorted(ts, t, side="right") - 1
    return ys[np.maximum(idx, 0)]


def _lowpass(y: np.ndarray, fs: float, cutoff: float = FILTER_CUTOFF_HZ) -> np.ndarray:
    if len(y) < 15 or fs <= 2.5 * cutoff:
        return y.copy()
    sos = butter(2, cutoff / (0.5 * fs), btype="low", output="sos")
    return sosfiltfilt(sos, y, axis=0)


def _extract_surfaces(ctx: AnalysisContext, t: np.ndarray) -> tuple[np.ndarray, str]:
    """Extract normalized [aileron, elevator, rudder] on `t` using CA_SV_CS*_TYPE or slots 0..2."""
    avail: dict[int, np.ndarray] = {}
    for i in range(8):
        s = sig(ctx, f"servos.output{i}")
        if s is not None and len(s.t) >= 2 and np.isfinite(s.y).any():
            avail[i] = _interp_finite(t, s)
    if not avail:
        # Legacy PX4 (v1.11-v1.13) fallback: actuator_controls_0 (roll, pitch, yaw in [-1, 1])
        legacy = [sig(ctx, f"controls.{ax}") for ax in ("roll", "pitch", "yaw")]
        if any(s is not None and len(s.t) >= 2 and np.isfinite(s.y).any() for s in legacy):
            nan_col = np.full(len(t), np.nan)
            cols = [
                _interp_finite(t, s)
                if (s is not None and len(s.t) >= 2 and np.isfinite(s.y).any())
                else nan_col.copy()
                for s in legacy
            ]
            return np.column_stack(cols), "mapped from actuator_controls_0 (legacy PX4)"
        return np.full((len(t), 3), np.nan), "no actuator_servos or actuator_controls_0 channels"

    # Check PX4 control-allocation surface types
    by_type: dict[int, list[int]] = {}
    params = ctx.log.params
    for idx in avail:
        raw = params.get(f"CA_SV_CS{idx}_TYPE")
        if raw is not None:
            try:
                t_val = int(round(float(raw)))
            except (TypeError, ValueError):
                continue
            if t_val > 0:
                by_type.setdefault(t_val, []).append(idx)

    primary_types = {
        _CS_AILERON_L, _CS_AILERON_R, _CS_AILERON_SINGLE, _CS_ELEVATOR, _CS_RUDDER,
        _CS_ELEVON_L, _CS_ELEVON_R, _CS_VTAIL_L, _CS_VTAIL_R,
    }
    nan_col = np.full(len(t), np.nan)
    if any(k in primary_types for k in by_type):
        ail = nan_col.copy()
        ele = nan_col.copy()
        rud = nan_col.copy()
        # Aileron: left/right aileron, single-channel aileron, or elevon differential
        if _CS_AILERON_L in by_type and _CS_AILERON_R in by_type:
            ail = 0.5 * (avail[by_type[_CS_AILERON_L][0]] - avail[by_type[_CS_AILERON_R][0]])
        elif _CS_AILERON_SINGLE in by_type:
            ail = avail[by_type[_CS_AILERON_SINGLE][0]]
        elif _CS_AILERON_L in by_type:
            ail = avail[by_type[_CS_AILERON_L][0]]
        elif _CS_AILERON_R in by_type:
            ail = -avail[by_type[_CS_AILERON_R][0]]
        elif _CS_ELEVON_L in by_type and _CS_ELEVON_R in by_type:
            ail = 0.5 * (avail[by_type[_CS_ELEVON_L][0]] - avail[by_type[_CS_ELEVON_R][0]])
        # Elevator: direct elevator, elevon sum, or V-tail sum
        if _CS_ELEVATOR in by_type:
            ele = avail[by_type[_CS_ELEVATOR][0]]
        elif _CS_ELEVON_L in by_type and _CS_ELEVON_R in by_type:
            ele = 0.5 * (avail[by_type[_CS_ELEVON_L][0]] + avail[by_type[_CS_ELEVON_R][0]])
        elif _CS_VTAIL_L in by_type and _CS_VTAIL_R in by_type:
            ele = 0.5 * (avail[by_type[_CS_VTAIL_L][0]] + avail[by_type[_CS_VTAIL_R][0]])
        # Rudder: direct rudder or V-tail differential
        if _CS_RUDDER in by_type:
            rud = avail[by_type[_CS_RUDDER][0]]
        elif _CS_VTAIL_L in by_type and _CS_VTAIL_R in by_type:
            rud = 0.5 * (avail[by_type[_CS_VTAIL_L][0]] - avail[by_type[_CS_VTAIL_R][0]])
        return np.column_stack([ail, ele, rud]), "mapped from CA_SV_CS*_TYPE"

    ail = avail.get(0, nan_col)
    ele = avail.get(1, nan_col)
    rud = avail.get(2, nan_col)
    return np.column_stack([ail, ele, rud]), "default slots 0=aileron, 1=elevator, 2=rudder"


def fw_model_samples(
    ctx: AnalysisContext,
    *,
    rate_hz: float = FIT_RATE_HZ,
    wind_ne: Sequence[float] | None = None,
) -> FWModelSamples:
    """Extract uniform-grid fixed-wing dynamics samples across valid in-air stretches."""
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")

    tas_s = sig(ctx, "air.true_airspeed")
    ias_s = sig(ctx, "air.indicated_airspeed")
    if tas_s is None and ias_s is None:
        has_topic = any(
            tname in ("airspeed_validated", "airspeed") for tname, _ in ctx.log.logged_topics
        )
        if has_topic:
            raise NotApplicable(
                "airspeed topic (airspeed_validated / airspeed) contains no finite airspeed "
                "readings (pitot disabled or uncalibrated)"
            )
        raise NotApplicable("the log has no airspeed sensor (airspeed_validated or airspeed)")

    rate_sigs = [sig(ctx, f"rate.{ax}.measured") for ax in topic_map.AXES]
    if any(s is None or len(s.t) < 20 for s in rate_sigs):
        raise NotApplicable("the log has no body angular rate measurements")
    assert all(s is not None for s in rate_sigs)

    dt_native = float(np.median(np.diff(rate_sigs[0].t)))  # type: ignore[union-attr]
    if not (dt_native > 0 and math.isfinite(dt_native)):
        raise NotApplicable("body rate timestamps are invalid")
    native_hz = 1.0 / dt_native
    if native_hz < MIN_RATE_HZ:
        raise NotApplicable(f"body rates logged at {native_hz:.1f} Hz (need >= {MIN_RATE_HZ:g} Hz)")
    fs = min(float(rate_hz), native_hz)
    dt = 1.0 / fs

    # Build uniform time grid inside each in-air span
    t_parts: list[np.ndarray] = []
    stretch_parts: list[np.ndarray] = []
    for sid, (a, b) in enumerate(spans):
        if b - a < MIN_STRETCH_S:
            continue
        ts = np.arange(a, b, dt, dtype=np.float64)
        if len(ts) >= 20:
            t_parts.append(ts)
            stretch_parts.append(np.full(len(ts), sid, dtype=np.int64))
    if not t_parts:
        raise NotApplicable("no contiguous in-air stretch is long enough for fixed-wing modeling")
    t = np.concatenate(t_parts)
    stretch = np.concatenate(stretch_parts)

    # Air density and TAS (sanitize timestamps & bounds before interpolation)
    rho_s = sig(ctx, "air.rho")
    if rho_s is not None and len(rho_s.t) >= 1:
        rt = np.asarray(rho_s.t, dtype=np.float64)
        ry = np.asarray(rho_s.y, dtype=np.float64)
        r_ok = np.isfinite(rt) & np.isfinite(ry) & (ry > 0.3) & (ry < 1.8)
        if np.any(r_ok):
            rt_ok, ry_ok = rt[r_ok], ry[r_ok]
            order = np.argsort(rt_ok, kind="stable")
            rho = np.interp(t, rt_ok[order], ry_ok[order])
            rho_source = "logged"
        else:
            rho = np.full(len(t), RHO_SEA_LEVEL)
            rho_source = "isa_default"
    else:
        rho = np.full(len(t), RHO_SEA_LEVEL)
        rho_source = "isa_default"

    if tas_s is not None:
        v_tas = _interp_finite(t, tas_s)
    else:
        assert ias_s is not None
        v_tas = _interp_finite(t, ias_s) * np.sqrt(RHO_SEA_LEVEL / rho)

    rates = np.column_stack([_interp_finite(t, s) for s in rate_sigs])  # type: ignore[arg-type]

    # Angular acceleration: prefer logged xyz_derivative, else numerical gradient of rates
    acc_sigs = [sig(ctx, f"angular_accel.{ax}") for ax in "xyz"]
    dgyro_cutoff_hz: float | None = None
    if all(s is not None and len(s.t) >= 20 for s in acc_sigs):
        ang_accel = np.column_stack([_interp_finite(t, s) for s in acc_sigs])  # type: ignore[arg-type]
        raw_dg = ctx.log.params.get("IMU_DGYRO_CUTOFF")
        if raw_dg is not None and math.isfinite(float(raw_dg)) and float(raw_dg) > 0.0:
            dgyro_cutoff_hz = float(raw_dg)
    else:
        ang_accel = np.full_like(rates, np.nan)
        for sid in np.unique(stretch):
            m = stretch == sid
            if np.sum(m) >= 5 and np.all(np.isfinite(rates[m])):
                ang_accel[m] = np.gradient(rates[m], dt, axis=0)

    surfaces, surf_note = _extract_surfaces(ctx, t)
    if not np.any(np.isfinite(surfaces)):
        raise NotApplicable(
            "the log has no actuator_servos or actuator_controls_0 control surface outputs"
        )

    # Resolve ambient horizontal wind via shared air_velocity module for air-relative alpha & beta
    wind_est = resolve_wind(ctx, explicit_wind_ne=wind_ne, allow_drag_fit=False)
    alpha: np.ndarray | None = None
    beta: np.ndarray | None = None
    att = stacked(ctx, [f"attitude.q{i}" for i in range(4)])
    vel = stacked(ctx, [f"velocity.{ax}" for ax in "xyz"])
    if att is not None and vel is not None and len(att[0]) >= 5 and len(vel[0]) >= 5:
        q_at = _quaternion_at(att[0], att[1], t)
        v_ned = np.column_stack([
            _interp_finite(t, sig(ctx, f"velocity.{ax}"))  # type: ignore[arg-type]
            for ax in "xyz"
        ])
        vb_air = body_air_velocity(v_ned, q_at, wind_est.at(t))
        in_att = (t >= att[0][0]) & (t <= att[0][-1])
        ok_a = in_att & np.isfinite(vb_air[:, 0]) & np.isfinite(vb_air[:, 2]) & (vb_air[:, 0] > 5.0)
        a_arr = np.full(len(t), np.nan)
        a_arr[ok_a] = np.arctan2(vb_air[ok_a, 2], vb_air[ok_a, 0])
        a_arr[np.abs(a_arr) > MAX_ALPHA_ABS_RAD] = np.nan
        if np.sum(np.isfinite(a_arr)) >= MIN_SAMPLES_AXIS:
            alpha = a_arr

        va_vec = np.linalg.norm(vb_air, axis=1)
        ok_b = in_att & np.isfinite(vb_air[:, 1]) & np.isfinite(va_vec) & (va_vec > 5.0)
        b_arr = np.full(len(t), np.nan)
        b_arr[ok_b] = np.arcsin(np.clip(vb_air[ok_b, 1] / va_vec[ok_b], -1.0, 1.0))
        b_arr[np.abs(b_arr) > MAX_ALPHA_ABS_RAD] = np.nan
        if np.sum(np.isfinite(b_arr)) >= MIN_SAMPLES_AXIS:
            beta = b_arr

    def _opt_sig(canon: str) -> np.ndarray | None:
        s = sig(ctx, canon)
        if s is None or len(s.t) < 20:
            return None
        arr = _interp_finite(t, s)
        return arr if np.sum(np.isfinite(arr)) >= MIN_SAMPLES_AXIS else None

    ax_b = _opt_sig("specific_force.x")
    ay_b = _opt_sig("specific_force.y")
    az_b = _opt_sig("specific_force.z")
    throttle = _opt_sig("motors.output0")
    if throttle is None:
        throttle = _opt_sig("controls.throttle")

    # Optional rate setpoints (vehicle_rates_setpoint, held between samples) for closed-loop IV
    sp_sigs = [sig(ctx, f"rate.{ax}.setpoint") for ax in topic_map.AXES]
    rate_sp: np.ndarray | None = None
    if all(s is not None and len(s.t) >= 20 for s in sp_sigs):
        sp_cols = [_held_finite(t, s) for s in sp_sigs]  # type: ignore[arg-type]
        sp_mat = np.column_stack(sp_cols)
        if np.sum(np.all(np.isfinite(sp_mat), axis=1)) >= MIN_SAMPLES_AXIS:
            rate_sp = sp_mat

    # Keep only samples with valid airspeed >= MIN_AIRSPEED_M_S and finite rates/ang_accel
    valid = (
        np.isfinite(v_tas) & (v_tas >= MIN_AIRSPEED_M_S)
        & np.all(np.isfinite(rates), axis=1)
        & np.all(np.isfinite(ang_accel), axis=1)
        & np.any(np.isfinite(surfaces), axis=1)
    )
    if np.sum(valid) < MIN_SAMPLES_AXIS:
        raise NotApplicable("too few flying samples above minimum airspeed with servo & IMU data")

    # Split into clean contiguous valid stretches of length >= MIN_STRETCH_S
    keep_idx: list[np.ndarray] = []
    new_stretch: list[np.ndarray] = []
    next_sid = 0
    for sid in np.unique(stretch):
        idx = np.flatnonzero(stretch == sid)
        v_sub = valid[idx]
        # contiguous True runs inside idx
        padded = np.concatenate([[False], v_sub, [False]])
        starts = np.flatnonzero(padded[1:] & ~padded[:-1])
        ends = np.flatnonzero(~padded[1:] & padded[:-1])
        for s0, s1 in zip(starts, ends, strict=True):
            sub_idx = idx[s0:s1]
            if len(sub_idx) >= 15 and float(t[sub_idx[-1]] - t[sub_idx[0]]) >= MIN_STRETCH_S:
                keep_idx.append(sub_idx)
                new_stretch.append(np.full(len(sub_idx), next_sid, dtype=np.int64))
                next_sid += 1

    if not keep_idx:
        raise NotApplicable("no contiguous valid flying stretch >= 1.5 s with airspeed & servos")

    sel = np.concatenate(keep_idx)
    t_out = t[sel]
    v_out = v_tas[sel]
    rho_out = rho[sel]
    qbar_out = 0.5 * rho_out * (v_out ** 2)
    return FWModelSamples(
        t=t_out,
        stretch=np.concatenate(new_stretch),
        v_tas=v_out,
        rho=rho_out,
        qbar=qbar_out,
        rates=rates[sel],
        ang_accel=ang_accel[sel],
        surfaces=surfaces[sel],
        alpha=None if alpha is None else alpha[sel],
        az_b=None if az_b is None else az_b[sel],
        rate_hz=fs,
        v_ref=float(np.median(v_out)),
        surface_map_note=surf_note,
        rho_source=rho_source,
        beta=None if beta is None else beta[sel],
        ax_b=None if ax_b is None else ax_b[sel],
        ay_b=None if ay_b is None else ay_b[sel],
        throttle=None if throttle is None else throttle[sel],
        wind_source=wind_est.source,
        wind_ne=wind_est.wind_ne,
        dgyro_cutoff_hz=dgyro_cutoff_hz,
        rate_sp=None if rate_sp is None else rate_sp[sel],
    )


def _slice_fw(samples: FWModelSamples, mask: np.ndarray) -> FWModelSamples:
    if not np.any(mask):
        empty = np.zeros(0, dtype=np.float64)
        return FWModelSamples(
            t=empty, stretch=np.zeros(0, dtype=np.int64), v_tas=empty, rho=empty, qbar=empty,
            rates=np.zeros((0, 3)), ang_accel=np.zeros((0, 3)), surfaces=np.zeros((0, 3)),
            alpha=None if samples.alpha is None else empty,
            az_b=None if samples.az_b is None else empty,
            rate_hz=samples.rate_hz, v_ref=samples.v_ref,
            surface_map_note=samples.surface_map_note, rho_source=samples.rho_source,
            beta=None if samples.beta is None else empty,
            ax_b=None if samples.ax_b is None else empty,
            ay_b=None if samples.ay_b is None else empty,
            throttle=None if samples.throttle is None else empty,
            wind_source=samples.wind_source, wind_ne=samples.wind_ne,
            dgyro_cutoff_hz=samples.dgyro_cutoff_hz,
            rate_sp=None if samples.rate_sp is None else np.zeros((0, 3)),
        )
    # Re-index stretches wherever time jumps or original stretch id changes
    idx = np.flatnonzero(mask)
    t = samples.t[idx]
    orig = samples.stretch[idx]
    dt_max = 1.5 / max(samples.rate_hz, 1.0)
    breaks = np.zeros(len(t), dtype=np.int64)
    if len(t) > 1:
        breaks[1:] = ((np.diff(orig) != 0) | (np.diff(t) > dt_max)).astype(np.int64)
    stretch = np.cumsum(breaks)
    v = samples.v_tas[idx]
    return FWModelSamples(
        t=t, stretch=stretch, v_tas=v, rho=samples.rho[idx], qbar=samples.qbar[idx],
        rates=samples.rates[idx], ang_accel=samples.ang_accel[idx],
        surfaces=samples.surfaces[idx],
        alpha=None if samples.alpha is None else samples.alpha[idx],
        az_b=None if samples.az_b is None else samples.az_b[idx],
        rate_hz=samples.rate_hz, v_ref=float(np.median(v)),
        surface_map_note=samples.surface_map_note, rho_source=samples.rho_source,
        beta=None if samples.beta is None else samples.beta[idx],
        ax_b=None if samples.ax_b is None else samples.ax_b[idx],
        ay_b=None if samples.ay_b is None else samples.ay_b[idx],
        throttle=None if samples.throttle is None else samples.throttle[idx],
        wind_source=samples.wind_source, wind_ne=samples.wind_ne,
        dgyro_cutoff_hz=samples.dgyro_cutoff_hz,
        rate_sp=None if samples.rate_sp is None else samples.rate_sp[idx],
    )


def within_fw(samples: FWModelSamples, spans: Sequence[tuple[float, float]]) -> FWModelSamples:
    mask = np.zeros(len(samples.t), dtype=bool)
    for a, b in spans:
        mask |= (samples.t >= a) & (samples.t <= b)
    return _slice_fw(samples, mask)


def without_fw(samples: FWModelSamples, spans: Sequence[tuple[float, float]]) -> FWModelSamples:
    mask = np.ones(len(samples.t), dtype=bool)
    for a, b in spans:
        mask &= ~((samples.t >= a) & (samples.t <= b))
    return _slice_fw(samples, mask)


# --- fitting & prediction --------------------------------------------------------------------


@dataclass(frozen=True)
class _TermCandidate:
    key: str
    col: np.ndarray
    excited: bool
    reason: str


@dataclass(frozen=True)
class _AxisCandSpec:
    key: str
    kind: str  # "alpha" | "beta" | "rate" | "surf"
    src_idx: int | None
    min_std: float


_AXIS_EXTRA_SPECS: dict[str, tuple[_AxisCandSpec, ...]] = {
    "roll": (
        _AxisCandSpec("roll_beta", "beta", None, MIN_BETA_STD_RAD),
        _AxisCandSpec("roll_yaw_rate", "rate", 2, MIN_RATE_STD),
        _AxisCandSpec("roll_rudder", "surf", 2, MIN_SERVO_STD),
    ),
    "pitch": (
        _AxisCandSpec("pitch_alpha", "alpha", None, MIN_ALPHA_STD_RAD),
    ),
    "yaw": (
        _AxisCandSpec("yaw_beta", "beta", None, MIN_BETA_STD_RAD),
        _AxisCandSpec("yaw_roll_rate", "rate", 0, MIN_RATE_STD),
        _AxisCandSpec("yaw_aileron", "surf", 0, MIN_SERVO_STD),
    ),
}


def _cand_raw_col(
    samples: FWModelSamples, spec: _AxisCandSpec
) -> tuple[np.ndarray | None, np.ndarray]:
    """Return raw regressor column (pre-qbar) and finite/non-saturated validity mask."""
    n = len(samples.t)
    if spec.kind == "alpha":
        if samples.alpha is None:
            return None, np.zeros(n, dtype=bool)
        return samples.qbar * samples.alpha, np.isfinite(samples.alpha)
    if spec.kind == "beta":
        if samples.beta is None:
            return None, np.zeros(n, dtype=bool)
        return samples.qbar * samples.beta, np.isfinite(samples.beta)
    if spec.kind == "rate":
        assert spec.src_idx is not None
        r = samples.rates[:, spec.src_idx]
        return samples.qbar * (r / samples.v_tas), np.isfinite(r)
    assert spec.src_idx is not None
    s = samples.surfaces[:, spec.src_idx]
    return samples.qbar * s, np.isfinite(s) & (np.abs(s) < MAX_SERVO_ABS)


def _solve_m(m: np.ndarray, rhs: np.ndarray) -> np.ndarray:
    """Solve `m x = rhs`, falling back to pseudo-inverse when ill-conditioned."""
    try:
        return np.linalg.solve(m, rhs)
    except np.linalg.LinAlgError:
        return np.linalg.pinv(m) @ rhs


def _partial_out(mat: np.ndarray, basis_cols: np.ndarray) -> np.ndarray:
    """Project columns of `mat` orthogonal to the column space of `basis_cols`."""
    if basis_cols.size == 0 or basis_cols.shape[1] == 0:
        return mat
    q, _ = np.linalg.qr(basis_cols, mode="reduced")
    return mat - q @ (q.T @ mat)


def _axis_iv_block(
    ts: np.ndarray,
    qbar: np.ndarray,
    v_tas: np.ndarray,
    sp_col: np.ndarray,
    dgyro_sos: np.ndarray | None,
    rate_hz: float,
    delays: Sequence[float] | None = None,
) -> np.ndarray:
    """Build delayed, qbar/V-scaled, matched-filtered setpoint instruments and derivatives."""
    use_delays = IV_DELAYS_S if delays is None else delays
    cols: list[np.ndarray] = []
    for delay in use_delays:
        sp_d = np.interp(ts - delay, ts, sp_col)
        scaled = qbar * sp_d / v_tas
        if dgyro_sos is not None:
            zi = sosfilt_zi(dgyro_sos) * float(scaled[0])
            scaled, _ = sosfilt(dgyro_sos, scaled, zi=zi)
        sp_f = _lowpass(scaled, rate_hz)
        dsp_f = np.gradient(sp_f, ts)
        cols.extend((sp_f, dsp_f))
    return np.column_stack(cols)


def _filtered_axis_arrays(
    samples: FWModelSamples,
    ax_idx: int,
    extra_specs: Sequence[_AxisCandSpec] = (),
    *,
    include_iv: bool = False,
) -> tuple[
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
    dict[str, np.ndarray],
    np.ndarray | None,
    dict[str, np.ndarray],
] | None:
    """Return filtered (t, y_acc, q_delta, q_rate_v, qbar, extra_cols, z_sp, z_other)."""
    surf = samples.surfaces[:, ax_idx]
    ok = np.isfinite(surf) & (np.abs(surf) < MAX_SERVO_ABS)
    raw_extras: list[tuple[str, np.ndarray]] = []
    for sp in extra_specs:
        col, mask = _cand_raw_col(samples, sp)
        if col is None:
            return None
        ok &= mask
        raw_extras.append((sp.key, col))

    use_iv = include_iv and samples.rate_sp is not None
    if use_iv:
        assert samples.rate_sp is not None
        ok &= np.isfinite(samples.rate_sp[:, ax_idx])
        for sp in extra_specs:
            if sp.kind == "rate" and sp.src_idx is not None:
                ok &= np.isfinite(samples.rate_sp[:, sp.src_idx])

    dgyro_sos = causal_lowpass(samples.dgyro_cutoff_hz, samples.rate_hz)
    t_list, y_list, qd_list, qw_list, q_list = [], [], [], [], []
    ex_lists: dict[str, list[np.ndarray]] = {k: [] for k, _ in raw_extras}
    z_sp_list: list[np.ndarray] = []
    rate_extras = [sp for sp in extra_specs if sp.kind == "rate" and sp.src_idx is not None]
    z_other_lists: dict[str, list[np.ndarray]] = {sp.key: [] for sp in rate_extras}
    for sid in np.unique(samples.stretch):
        m = (samples.stretch == sid) & ok
        idx = np.flatnonzero(m)
        if len(idx) < 20:
            continue
        gaps = np.flatnonzero(np.diff(idx) > 1) + 1
        for sub in np.split(idx, gaps):
            if len(sub) < 20:
                continue
            ts = samples.t[sub]
            if float(ts[-1] - ts[0]) < MIN_STRETCH_S:
                continue
            qbar = samples.qbar[sub]
            v_tas = samples.v_tas[sub]
            y = samples.ang_accel[sub, ax_idx]
            qd = qbar * surf[sub]
            qw = -qbar * (samples.rates[sub, ax_idx] / v_tas)
            reg_cols = [qd, qw, qbar, *(col[sub] for _, col in raw_extras)]
            if dgyro_sos is not None:
                reg_mat = np.column_stack(reg_cols)
                zi = sosfilt_zi(dgyro_sos)[:, :, None] * reg_mat[0][None, None, :]
                reg_mat, _ = sosfilt(dgyro_sos, reg_mat, axis=0, zi=zi)
                cols = [y, *(reg_mat[:, j] for j in range(reg_mat.shape[1]))]
            else:
                cols = [y, *reg_cols]
            mat = _lowpass(np.column_stack(cols), samples.rate_hz)
            keep = (ts >= ts[0] + EDGE_TRIM_S) & (ts <= ts[-1] - EDGE_TRIM_S)
            if np.sum(keep) < 10:
                continue
            t_list.append(ts[keep])
            y_list.append(mat[keep, 0])
            qd_list.append(mat[keep, 1])
            qw_list.append(mat[keep, 2])
            q_list.append(mat[keep, 3])
            for j, (key, _) in enumerate(raw_extras):
                ex_lists[key].append(mat[keep, 4 + j])
            if use_iv:
                assert samples.rate_sp is not None
                z_sp_list.append(
                    _axis_iv_block(ts, qbar, v_tas, samples.rate_sp[sub, ax_idx],
                                   dgyro_sos, samples.rate_hz)[keep]
                )
                for sp in rate_extras:
                    assert sp.src_idx is not None
                    z_other_lists[sp.key].append(
                        _axis_iv_block(ts, qbar, v_tas, samples.rate_sp[sub, sp.src_idx],
                                       dgyro_sos, samples.rate_hz)[keep]
                    )
    if not t_list:
        return None
    return (
        np.concatenate(t_list),
        np.concatenate(y_list),
        np.concatenate(qd_list),
        np.concatenate(qw_list),
        np.concatenate(q_list),
        {k: np.concatenate(v) for k, v in ex_lists.items()},
        np.vstack(z_sp_list) if use_iv else None,
        {k: np.vstack(v) for k, v in z_other_lists.items()} if use_iv else {},
    )


def _alpha_vif(X_alpha: np.ndarray, X_other: np.ndarray) -> float:
    """Variance inflation factor of column `X_alpha` against `X_other`."""
    coef, *_ = np.linalg.lstsq(X_other, X_alpha, rcond=None)
    pred = X_other @ coef
    ss_tot = float(np.sum((X_alpha - np.mean(X_alpha)) ** 2))
    ss_res = float(np.sum((X_alpha - pred) ** 2))
    if ss_tot <= 1e-18:
        return math.inf
    r2 = 1.0 - ss_res / ss_tot
    if r2 >= 1.0 - 1e-9:
        return math.inf
    return 1.0 / (1.0 - r2)


def _block_bootstrap(
    X: np.ndarray, y: np.ndarray, block_keys: np.ndarray, n_params: int
) -> list[tuple[float, float] | None]:
    uniq = np.unique(block_keys)
    if len(uniq) < 6:
        return [None] * n_params
    idx_by_blk = [np.flatnonzero(block_keys == b) for b in uniq]
    rng = np.random.default_rng(0)
    draws = np.full((BOOTSTRAP_DRAWS, n_params), np.nan)
    for k in range(BOOTSTRAP_DRAWS):
        pick = rng.integers(0, len(idx_by_blk), size=len(idx_by_blk))
        sel = np.concatenate([idx_by_blk[i] for i in pick])
        try:
            c, *_ = np.linalg.lstsq(X[sel], y[sel], rcond=None)
        except np.linalg.LinAlgError:
            continue
        draws[k] = c[:n_params]
    out: list[tuple[float, float] | None] = []
    for j in range(n_params):
        col = draws[:, j]
        col = col[np.isfinite(col)]
        if len(col) < 10:
            out.append(None)
        else:
            out.append((float(np.percentile(col, 5.0)), float(np.percentile(col, 95.0))))
    return out


def _fit_gated_regression(
    X_base: np.ndarray,
    y: np.ndarray,
    blocks: np.ndarray,
    candidates: Sequence[_TermCandidate],
    *,
    require_positive: Sequence[str] = (),
    min_sn: float = MIN_TERM_SN,
) -> tuple[
    np.ndarray,
    np.ndarray,
    float,
    list[tuple[float, float] | None],
    list[str],
    dict[str, str],
]:
    """Fit `y ~ X_base + gated_candidates` with excitation, VIF, and backward CI gating."""
    n_base = X_base.shape[1]
    X_cur = X_base
    active: list[_TermCandidate] = []
    reasons: dict[str, str] = {}
    for cand in candidates:
        if not cand.excited:
            reasons[cand.key] = cand.reason
            continue
        vif = _alpha_vif(cand.col, X_cur)
        if vif >= MAX_ALPHA_VIF:
            reasons[cand.key] = (
                f"{cand.key} is collinear with active regressors "
                f"(VIF {vif:.1f} >= {MAX_ALPHA_VIF:g})"
            )
            continue
        active.append(cand)
        X_cur = np.column_stack([X_cur, cand.col])

    req_pos = set(require_positive)
    while True:
        X_cur = np.column_stack([X_base, *(c.col for c in active)]) if active else X_base
        coef, *_ = np.linalg.lstsq(X_cur, y, rcond=None)
        pred = X_cur @ coef
        ss_res = float(np.sum((y - pred) ** 2))
        ss_tot = float(np.sum((y - np.mean(y)) ** 2))
        r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
        cis = _block_bootstrap(X_cur, y, blocks, X_cur.shape[1])
        if not active:
            return coef, pred, r2, cis, [], reasons

        worst_idx: int | None = None
        worst_score = math.inf
        worst_reason = ""
        for j, cand in enumerate(active):
            col_i = n_base + j
            val = float(coef[col_i])
            ci = cis[col_i]
            if cand.key in req_pos and val <= 0.0:
                score = -1.0
                why = f"{cand.key} came out non-positive ({val:.3g})"
            elif ci is None or not (math.isfinite(ci[0]) and math.isfinite(ci[1])):
                score = 0.0
                why = f"{cand.key} has too few independent time blocks for a CI"
            elif ci[0] <= 0.0 <= ci[1]:
                score = 0.25
                why = f"{cand.key} 90% interval [{ci[0]:.3g}, {ci[1]:.3g}] crosses zero"
            else:
                hw = 0.5 * (ci[1] - ci[0])
                sn = abs(val) / max(hw, 1e-12)
                if sn < min_sn:
                    score = sn
                    why = f"{cand.key} signal-to-uncertainty too weak (S/N {sn:.2f} < {min_sn:g})"
                else:
                    continue
            if score < worst_score:
                worst_score = score
                worst_idx = j
                worst_reason = why

        if worst_idx is None:
            return coef, pred, r2, cis, [c.key for c in active], reasons
        dropped = active.pop(worst_idx)
        reasons[dropped.key] = worst_reason


def _check_axis_cand_excitation(
    flights: Sequence[FWModelSamples], spec: _AxisCandSpec
) -> tuple[bool, str]:
    if spec.kind == "alpha":
        if not all(f.alpha is not None for f in flights):
            return False, "requires attitude and velocity (or angle-of-attack sensor)"
        vals = np.concatenate(
            [f.alpha[np.isfinite(f.alpha)] for f in flights if f.alpha is not None]
        )
        std = float(np.std(vals)) if len(vals) >= 10 else 0.0
        if std < spec.min_std:
            return False, (f"angle-of-attack varied too little (std {math.degrees(std):.1f} "
                           f"deg < {math.degrees(spec.min_std):.1f} deg)")
        return True, ""
    if spec.kind == "beta":
        if not all(f.beta is not None for f in flights):
            return False, "requires attitude, velocity, and airspeed for sideslip"
        vals = np.concatenate([f.beta[np.isfinite(f.beta)] for f in flights if f.beta is not None])
        std = float(np.std(vals)) if len(vals) >= 10 else 0.0
        if std < spec.min_std:
            return False, (f"sideslip varied too little (std {math.degrees(std):.1f} "
                           f"deg < {math.degrees(spec.min_std):.1f} deg)")
        return True, ""
    if spec.kind == "rate":
        assert spec.src_idx is not None
        vals = np.concatenate([f.rates[:, spec.src_idx] for f in flights])
        std = float(np.std(vals)) if len(vals) >= 10 else 0.0
        if std < spec.min_std:
            return False, f"cross angular rate excitation too low (std {std:.3f} < {spec.min_std})"
        return True, ""
    assert spec.src_idx is not None
    if not all(np.any(np.isfinite(f.surfaces[:, spec.src_idx])) for f in flights):
        return False, "cross control surface missing in one or more flights"
    vals = np.concatenate([
        f.surfaces[np.isfinite(f.surfaces[:, spec.src_idx]), spec.src_idx] for f in flights
    ])
    std = float(np.std(vals)) if len(vals) >= 10 else 0.0
    if std < spec.min_std:
        return False, f"cross control surface excitation too low (std {std:.3f} < {spec.min_std})"
    return True, ""


def _two_stage_solve(
    zz: np.ndarray, zx: np.ndarray, zy: np.ndarray
) -> tuple[np.ndarray, float]:
    """2SLS normal-equation solve returning `(coef, residual_projected_ss)`."""
    solved = _solve_m(zz, np.column_stack([zx, zy]))
    p_x = solved[:, :-1]
    p_y = solved[:, -1]
    gram = zx.T @ p_x
    rhs = zx.T @ p_y
    beta = _solve_m(gram, rhs)
    q_res = float(zy @ p_y - rhs @ beta)
    return beta, max(0.0, q_res)


def _first_stage_stats(
    x_endog: np.ndarray,
    z_inst: np.ndarray,
    x_exog: np.ndarray,
    n_eff: float,
) -> tuple[float, float]:
    """Cragg-Donald `(F, rho^2)` of `x_endog` on `z_inst` after partialling out `x_exog`."""
    xp = _partial_out(x_endog, x_exog)
    zp = _partial_out(z_inst, x_exog)
    k = zp.shape[1]
    if k <= 0 or xp.shape[1] <= 0 or n_eff <= k + 1.0:
        return 0.0, 0.0
    sxx = xp.T @ xp
    zz = zp.T @ zp
    zx = zp.T @ xp
    try:
        px = zx.T @ _solve_m(zz, zx)
        eigs = np.linalg.eigvals(_solve_m(sxx, px)).real
        rho2 = float(np.min(eigs))
    except np.linalg.LinAlgError:
        return 0.0, 0.0
    if not math.isfinite(rho2):
        return 0.0, 0.0
    rho2 = min(max(rho2, 0.0), 1.0 - 1e-12)
    f_stat = (n_eff - k - 1.0) / k * rho2 / (1.0 - rho2)
    return float(f_stat), float(rho2)


def _block_bootstrap_iv(
    X: np.ndarray,
    Z: np.ndarray,
    y: np.ndarray,
    block_keys: np.ndarray,
    n_params: int,
) -> list[tuple[float, float] | None]:
    """Fast block-sum 2SLS bootstrap returning 90% percentile intervals."""
    uniq = np.unique(block_keys)
    n_blk = len(uniq)
    if n_blk < 6:
        return [None] * n_params
    p = X.shape[1]
    k = Z.shape[1]
    zz_blk = np.empty((n_blk, k, k), dtype=np.float64)
    zx_blk = np.empty((n_blk, k, p), dtype=np.float64)
    zy_blk = np.empty((n_blk, k), dtype=np.float64)
    for bi, bk in enumerate(uniq):
        m = block_keys == bk
        zb = Z[m]
        zz_blk[bi] = zb.T @ zb
        zx_blk[bi] = zb.T @ X[m]
        zy_blk[bi] = zb.T @ y[m]
    rng = np.random.default_rng(0)
    draws = np.full((IV_BOOTSTRAP_DRAWS, n_params), np.nan)
    for d_i in range(IV_BOOTSTRAP_DRAWS):
        counts = np.bincount(rng.integers(0, n_blk, size=n_blk), minlength=n_blk).astype(
            np.float64
        )
        zz = np.tensordot(counts, zz_blk, axes=1)
        zx = np.tensordot(counts, zx_blk, axes=1)
        zy = np.tensordot(counts, zy_blk, axes=1)
        try:
            c, _ = _two_stage_solve(zz, zx, zy)
        except np.linalg.LinAlgError:
            continue
        if np.all(np.isfinite(c[:n_params])):
            draws[d_i] = c[:n_params]
    out: list[tuple[float, float] | None] = []
    for j in range(n_params):
        col = draws[:, j]
        col = col[np.isfinite(col)]
        if len(col) < 10:
            out.append(None)
        else:
            out.append((float(np.percentile(col, 5.0)), float(np.percentile(col, 95.0))))
    return out


def _fit_gated_regression_iv(
    X_base: np.ndarray,
    Z_sp: np.ndarray,
    X_trim: np.ndarray,
    y: np.ndarray,
    blocks: np.ndarray,
    candidates: Sequence[_TermCandidate],
    cand_instruments: Mapping[str, np.ndarray],
    *,
    min_sn: float = MIN_TERM_SN,
) -> tuple[
    np.ndarray,
    np.ndarray,
    float,
    float,
    list[tuple[float, float] | None],
    list[str],
    dict[str, str],
]:
    """2SLS version of `_fit_gated_regression`: `cand_instruments` maps endogenous extras to their
    excluded instruments; absent keys are treated as exogenous (their own instruments)."""
    n_base = X_base.shape[1]
    X_cur = X_base
    active: list[_TermCandidate] = []
    reasons: dict[str, str] = {}
    for cand in candidates:
        if not cand.excited:
            reasons[cand.key] = cand.reason
            continue
        vif = _alpha_vif(cand.col, X_cur)
        if vif >= MAX_ALPHA_VIF:
            reasons[cand.key] = (
                f"{cand.key} is collinear with active regressors "
                f"(VIF {vif:.1f} >= {MAX_ALPHA_VIF:g})"
            )
            continue
        active.append(cand)
        X_cur = np.column_stack([X_cur, cand.col])

    while True:
        X_cur = np.column_stack([X_base, *(c.col for c in active)]) if active else X_base
        z_cols = [Z_sp, X_trim]
        for c in active:
            if c.key in cand_instruments:
                z_cols.append(cand_instruments[c.key])
            else:
                z_cols.append(c.col[:, None])
        Z_cur = np.column_stack(z_cols)
        coef, _ = _two_stage_solve(Z_cur.T @ Z_cur, Z_cur.T @ X_cur, Z_cur.T @ y)
        pred = X_cur @ coef
        ss_res = float(np.sum((y - pred) ** 2))
        ss_tot = float(np.sum((y - np.mean(y)) ** 2))
        r2_acc = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
        # Projected-instrument R^2 with per-flight trims partialled out
        exog_cols = [c.col[:, None] for c in active if c.key not in cand_instruments]
        other_z_cols = [cand_instruments[c.key] for c in active if c.key in cand_instruments]
        z_non_trim = np.column_stack([Z_sp, *other_z_cols, *exog_cols])
        zp = _partial_out(z_non_trim, X_trim)
        yp = _partial_out(y[:, None], X_trim)[:, 0]
        res_p = _partial_out((y - pred)[:, None], X_trim)[:, 0]
        zz_p = zp.T @ zp
        zy_p = zp.T @ yp
        zr_p = zp.T @ res_p
        q_tot = float(zy_p @ _solve_m(zz_p, zy_p))
        q_res = float(zr_p @ _solve_m(zz_p, zr_p))
        r2_iv = 1.0 - q_res / q_tot if q_tot > 1e-12 else 0.0

        cis = _block_bootstrap_iv(X_cur, Z_cur, y, blocks, X_cur.shape[1])
        if not active:
            return coef, pred, r2_acc, r2_iv, cis, [], reasons

        worst_idx: int | None = None
        worst_score = math.inf
        worst_reason = ""
        for j, cand in enumerate(active):
            col_i = n_base + j
            val = float(coef[col_i])
            ci = cis[col_i]
            if ci is None or not (math.isfinite(ci[0]) and math.isfinite(ci[1])):
                score = 0.0
                why = f"{cand.key} has too few independent time blocks for a CI"
            elif ci[0] <= 0.0 <= ci[1]:
                score = 0.25
                why = f"{cand.key} 90% interval [{ci[0]:.3g}, {ci[1]:.3g}] crosses zero"
            else:
                hw = 0.5 * (ci[1] - ci[0])
                sn = abs(val) / max(hw, 1e-12)
                if sn < min_sn:
                    score = sn
                    why = f"{cand.key} signal-to-uncertainty too weak (S/N {sn:.2f} < {min_sn:g})"
                else:
                    continue
            if score < worst_score:
                worst_score = score
                worst_idx = j
                worst_reason = why

        if worst_idx is None:
            return coef, pred, r2_acc, r2_iv, cis, [c.key for c in active], reasons
        dropped = active.pop(worst_idx)
        reasons[dropped.key] = worst_reason


def _axis_rate_r2(
    flights: Sequence[FWModelSamples],
    valid_parts: Sequence[tuple[int, tuple]],
    axis: str,
    ax_idx: int,
    ctrl_key: str,
    damp_key: str,
    ctrl_val: float,
    damp_val: float,
    trims_full: Sequence[float],
    kept_keys: Sequence[str],
    coef: np.ndarray,
    n_base: int,
) -> float | None:
    """1 s exact-exponential rate-integration R^2 = 1 - ||w - w_hat||^2 / ||w - w0||^2."""
    ch = {"roll": "x", "pitch": "y", "yaw": "yaw"}[axis]
    vals: dict[str, float | None] = {ctrl_key: float(ctrl_val), damp_key: float(damp_val)}
    for j, key in enumerate(kept_keys):
        vals[key] = float(coef[n_base + j])
    err2 = 0.0
    ref2 = 0.0
    for fi, _ in valid_parts:
        f = flights[fi]
        if len(f.t) < 20 or not math.isfinite(trims_full[fi]):
            continue
        q_ref = 0.5 * RHO_SEA_LEVEL * (f.v_ref ** 2)
        tr_rad: list[float | None] = [0.0, 0.0, 0.0]
        tr_rad[ax_idx] = float(trims_full[fi]) * q_ref
        try:
            pred = predict_fw(f, vals, v_ref=f.v_ref, trim_rad_s2=tr_rad)
        except ValueError:
            continue
        if ch not in pred.rate:
            continue
        t, st = pred.t, pred.stretch
        drv, dmp, rat = pred.drive[ch], pred.damp_rate[ch], pred.rate[ch]
        for sid in np.unique(st):
            idx = np.flatnonzero(st == sid)
            if len(idx) < 10:
                continue
            dt_s = float(np.median(np.diff(t[idx]))) if len(idx) > 1 else 0.01
            win = max(5, int(round(1.0 / dt_s)))
            for j in range(0, len(idx) - win, win):
                sl = idx[j:j + win]
                wc = float(rat[sl[0]])
                w_sim = np.empty(win, dtype=np.float64)
                for k_i in range(win):
                    w_sim[k_i] = wc
                    d = float(dmp[sl[k_i]])
                    u = float(drv[sl[k_i]])
                    if d > 1e-6:
                        e = math.exp(-d * dt_s)
                        wc = wc * e + (u / d) * (1.0 - e)
                    else:
                        wc = wc + u * dt_s
                err2 += float(np.sum((rat[sl] - w_sim) ** 2))
                ref2 += float(np.sum((rat[sl] - rat[sl[0]]) ** 2))
    if ref2 <= 1e-12:
        return None
    return 1.0 - err2 / ref2


def _lag_surfaces(samples: FWModelSamples, tau_s: float) -> FWModelSamples:
    """Apply an exact first-order servo lag `tau_s` [s] to `samples.surfaces` per stretch."""
    if tau_s <= 1e-6 or len(samples.t) == 0:
        return samples
    surf = samples.surfaces.copy()
    dt = 1.0 / max(float(samples.rate_hz), 1.0)
    alpha = math.exp(-dt / float(tau_s))
    one_m = 1.0 - alpha
    for sid in np.unique(samples.stretch):
        idx = np.flatnonzero(samples.stretch == sid)
        if len(idx) < 2:
            continue
        for c in range(surf.shape[1]):
            col = surf[idx, c]
            if not np.any(np.isfinite(col)):
                continue
            y = col.copy()
            for k in range(1, len(y)):
                prev_y = y[k - 1]
                prev_u = col[k - 1]
                if math.isfinite(prev_y) and math.isfinite(prev_u):
                    y[k] = alpha * prev_y + one_m * prev_u
                elif math.isfinite(col[k]):
                    y[k] = col[k]
            surf[idx, c] = y
    return replace(samples, surfaces=surf)


def _fit_axis(
    flights: Sequence[FWModelSamples],
    axis: str,
    ax_idx: int,
    ctrl_key: str,
    damp_key: str,
    alpha_key: str | None = None,
    *,
    fast: bool = False,
) -> tuple[FWAxisFit, tuple[np.ndarray, np.ndarray, np.ndarray] | None]:
    """Fit one rotational axis jointly across `flights` with closed-loop IV and gated terms."""
    extra_specs = _AXIS_EXTRA_SPECS.get(axis, ())
    spec_by_key = {sp.key: sp for sp in extra_specs}

    # Check raw servo/rate/alpha excitation across flights
    surf_vals = np.concatenate([
        f.surfaces[np.isfinite(f.surfaces[:, ax_idx]), ax_idx] for f in flights
    ]) if any(np.any(np.isfinite(f.surfaces[:, ax_idx])) for f in flights) else np.zeros(0)
    servo_std = float(np.std(surf_vals)) if len(surf_vals) >= 10 else 0.0
    rate_std = float(np.std(np.concatenate([f.rates[:, ax_idx] for f in flights])))
    alpha_vals = (
        np.concatenate([f.alpha[np.isfinite(f.alpha)] for f in flights if f.alpha is not None])
        if any(f.alpha is not None for f in flights) else np.zeros(0)
    )
    alpha_std = float(np.std(alpha_vals)) if len(alpha_vals) >= 10 else 0.0

    cand_exc = {sp.key: _check_axis_cand_excitation(flights, sp) for sp in extra_specs}
    extra_reasons: dict[str, str] = {k: r for k, (ok, r) in cand_exc.items() if not ok}
    alpha_reason = extra_reasons.get(alpha_key, "") if alpha_key else ""

    if servo_std < MIN_SERVO_STD:
        empty_fit = FWAxisFit(
            axis, ctrl_key, damp_key, alpha_key, math.nan, None, math.nan, None,
            None, None, [math.nan] * len(flights), 0.0, 0, servo_std, rate_std, alpha_std,
            False, alpha_reason or f"insufficient {axis} excitation",
            f"control surface excitation too low (std {servo_std:.3f} < {MIN_SERVO_STD})",
            extra_vals={sp.key: None for sp in extra_specs if sp.key != alpha_key},
            extra_cis={sp.key: None for sp in extra_specs if sp.key != alpha_key},
            extra_reasons=extra_reasons,
        )
        return empty_fit, None

    # Determine whether rate-setpoint IV is eligible across all flights
    can_try_iv = False
    iv_fallback_note = ""
    if INSTRUMENTS:
        if all(f.rate_sp is not None for f in flights):
            sp_vals = np.concatenate([
                f.rate_sp[np.isfinite(f.rate_sp[:, ax_idx]), ax_idx]
                for f in flights if f.rate_sp is not None
            ])
            sp_std = float(np.std(sp_vals)) if len(sp_vals) >= 10 else 0.0
            if sp_std >= MIN_SETPOINT_STD:
                can_try_iv = True
            else:
                iv_fallback_note = (
                    f"rate setpoint excitation too low for IV (std {sp_std:.3f} < "
                    f"{MIN_SETPOINT_STD}); OLS used"
                )
        else:
            iv_fallback_note = NO_SETPOINTS_NOTE

    def _run_with_specs(active_specs: Sequence[_AxisCandSpec], *, use_iv: bool):
        per_f = [(fi, _filtered_axis_arrays(f, ax_idx, active_specs, include_iv=use_iv))
                 for fi, f in enumerate(flights)]
        valid_parts = [(fi, p) for fi, p in per_f if p is not None]
        if not valid_parts:
            return None
        n_total = sum(len(p[0]) for _, p in valid_parts)
        if n_total < MIN_SAMPLES_AXIS:
            return None

        y_all = np.concatenate([p[1] for _, p in valid_parts])
        qd_all = np.concatenate([p[2] for _, p in valid_parts])
        qw_all = np.concatenate([p[3] for _, p in valid_parts])
        trim_cols = np.zeros((n_total, len(valid_parts)), dtype=np.float64)
        blk_parts = []
        offset = 0
        for col_i, (fi, p) in enumerate(valid_parts):
            m = len(p[0])
            trim_cols[offset:offset + m, col_i] = p[4]
            blk_parts.append(fi * 1_000_000 + np.floor(p[0] / BLOCK_S).astype(np.int64))
            offset += m
        blocks = np.concatenate(blk_parts)
        X_base = np.column_stack([qd_all, qw_all, trim_cols])
        cands = [
            _TermCandidate(sp.key, np.concatenate([p[5][sp.key] for _, p in valid_parts]), True, "")
            for sp in active_specs
        ]

        method = "ols"
        method_note = iv_fallback_note
        f_stat: float | None = None
        rho2_val: float | None = None
        r2_iv: float | None = None
        if use_iv:
            z_sp_all = np.vstack([p[6] for _, p in valid_parts if p[6] is not None])
            if len(z_sp_all) == n_total:
                cand_inst = {
                    sp.key: np.vstack([p[7][sp.key] for _, p in valid_parts])
                    for sp in active_specs
                    if sp.kind == "rate" and sp.key in valid_parts[0][1][7]
                }
                # Effective independent sample count at the fit low-pass bandwidth
                n_eff = sum(
                    2.0 * FILTER_CUTOFF_HZ * (len(p[0]) / flights[fi].rate_hz)
                    for fi, p in valid_parts
                )
                # Check first-stage strength on endogenous regressors after partialling out
                # per-flight trims and exogenous extra terms.
                exog_cols = [c.col[:, None] for c in cands if c.key not in cand_inst]
                x_exog = np.column_stack([trim_cols, *exog_cols]) if exog_cols else trim_cols
                f_base, rho2_base = _first_stage_stats(
                    np.column_stack([qd_all, qw_all]), z_sp_all, x_exog, n_eff
                )
                if f_base >= IV_MIN_F and rho2_base >= IV_MIN_RHO2:
                    # Also verify cross-rate endogenous terms do not collapse joint F
                    if cand_inst:
                        endog_cols = [qd_all, qw_all, *(c.col for c in cands if c.key in cand_inst)]
                        z_joint = np.column_stack([z_sp_all, *cand_inst.values()])
                        f_j, rho2_j = _first_stage_stats(
                            np.column_stack(endog_cols), z_joint, x_exog, n_eff
                        )
                        if f_j < IV_MIN_F or rho2_j < IV_MIN_RHO2:
                            # Signal caller to drop cross-rate endogenous extras and retry IV
                            return (
                                "drop_endog", list(cand_inst.keys()), f_j, rho2_j,
                            )
                        f_stat, rho2_val = f_j, rho2_j
                    else:
                        f_stat, rho2_val = f_base, rho2_base
                    if fast:
                        X_cur = (
                            np.column_stack([X_base, *(c.col for c in cands)])
                            if cands else X_base
                        )
                        z_cols = [z_sp_all, trim_cols]
                        for c in cands:
                            if c.key in cand_inst:
                                z_cols.append(cand_inst[c.key])
                            else:
                                z_cols.append(c.col[:, None])
                        Z_cur = np.column_stack(z_cols)
                        coef, _ = _two_stage_solve(
                            Z_cur.T @ Z_cur, Z_cur.T @ X_cur, Z_cur.T @ y_all
                        )
                        pred = X_cur @ coef
                        ss_tot = float(np.sum((y_all - np.mean(y_all)) ** 2))
                        ss_res = float(np.sum((y_all - pred) ** 2))
                        r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
                        other_z = [cand_inst[c.key] for c in cands if c.key in cand_inst]
                        z_nt = np.column_stack([z_sp_all, *other_z, *exog_cols])
                        zp = _partial_out(z_nt, trim_cols)
                        yp = _partial_out(y_all[:, None], trim_cols)[:, 0]
                        rp = _partial_out((y_all - pred)[:, None], trim_cols)[:, 0]
                        zz_p = zp.T @ zp
                        zy_p = zp.T @ yp
                        zr_p = zp.T @ rp
                        q_tot = float(zy_p @ _solve_m(zz_p, zy_p))
                        q_res = float(zr_p @ _solve_m(zz_p, zr_p))
                        r2_iv = 1.0 - q_res / q_tot if q_tot > 1e-12 else 0.0
                        cis = [None] * X_cur.shape[1]
                        kept_keys = [c.key for c in cands]
                        gate_reasons = {}
                    else:
                        (
                            coef, pred, r2, r2_iv, cis, kept_keys, gate_reasons,
                        ) = _fit_gated_regression_iv(
                            X_base, z_sp_all, trim_cols, y_all, blocks, cands, cand_inst
                        )
                    method = "instruments"
                    method_note = ""
                else:
                    checks: list[str] = []
                    if f_base < IV_MIN_F:
                        checks.append(f"F={f_base:.1f} < {IV_MIN_F:g}")
                    else:
                        checks.append(f"F={f_base:.1f}")
                    if rho2_base < IV_MIN_RHO2:
                        checks.append(f"rho²={rho2_base:.3f} < {IV_MIN_RHO2:g}")
                    else:
                        checks.append(f"rho²={rho2_base:.3f}")
                    method_note = (
                        f"weak rate-setpoint instruments ({', '.join(checks)}); OLS used"
                    )
                    f_stat, rho2_val = f_base, rho2_base
                    if fast:
                        X_cur = (
                            np.column_stack([X_base, *(c.col for c in cands)])
                            if cands else X_base
                        )
                        coef, _, _, _ = np.linalg.lstsq(X_cur, y_all, rcond=None)
                        pred = X_cur @ coef
                        ss_tot = float(np.sum((y_all - np.mean(y_all)) ** 2))
                        ss_res = float(np.sum((y_all - pred) ** 2))
                        r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
                        cis = [None] * X_cur.shape[1]
                        kept_keys = [c.key for c in cands]
                        gate_reasons = {}
                    else:
                        coef, pred, r2, cis, kept_keys, gate_reasons = _fit_gated_regression(
                            X_base, y_all, blocks, cands
                        )
            else:
                if fast:
                    X_cur = (
                        np.column_stack([X_base, *(c.col for c in cands)])
                        if cands else X_base
                    )
                    coef, _, _, _ = np.linalg.lstsq(X_cur, y_all, rcond=None)
                    pred = X_cur @ coef
                    ss_tot = float(np.sum((y_all - np.mean(y_all)) ** 2))
                    ss_res = float(np.sum((y_all - pred) ** 2))
                    r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
                    cis = [None] * X_cur.shape[1]
                    kept_keys = [c.key for c in cands]
                    gate_reasons = {}
                else:
                    coef, pred, r2, cis, kept_keys, gate_reasons = _fit_gated_regression(
                        X_base, y_all, blocks, cands
                    )
        else:
            if fast:
                X_cur = (
                    np.column_stack([X_base, *(c.col for c in cands)])
                    if cands else X_base
                )
                coef, _, _, _ = np.linalg.lstsq(X_cur, y_all, rcond=None)
                pred = X_cur @ coef
                ss_tot = float(np.sum((y_all - np.mean(y_all)) ** 2))
                r2 = 1.0 - float(np.sum((y_all - pred) ** 2)) / ss_tot if ss_tot > 1e-12 else 0.0
                cis = [None] * X_cur.shape[1]
                kept_keys = [c.key for c in cands]
                gate_reasons = {}
            else:
                coef, pred, r2, cis, kept_keys, gate_reasons = _fit_gated_regression(
                    X_base, y_all, blocks, cands
                )

        trims_full = [math.nan] * len(flights)
        for col_i, (fi, _) in enumerate(valid_parts):
            trims_full[fi] = float(coef[2 + col_i])
        m0 = len(valid_parts[0][1][0])
        plot_tuple = (
            (valid_parts[0][1][0], y_all[:m0], pred[:m0]) if valid_parts[0][0] == 0 else None
        )
        return (
            coef, r2, cis, kept_keys, gate_reasons, n_total, valid_parts,
            trims_full, plot_tuple, method, method_note, f_stat, rho2_val, r2_iv,
        )

    def _run_iv_or_ols(active_specs: Sequence[_AxisCandSpec]):
        if not can_try_iv:
            return _run_with_specs(active_specs, use_iv=False)
        out = _run_with_specs(active_specs, use_iv=True)
        if isinstance(out, tuple) and len(out) == 4 and out[0] == "drop_endog":
            _, drop_keys, f_j, rho2_j = out
            for dk in drop_keys:
                extra_reasons[dk] = (
                    f"{dk} weakened IV first-stage strength (F={f_j:.1f}, rho²={rho2_j:.3f})"
                )
            trimmed = [sp for sp in active_specs if sp.key not in drop_keys]
            out = _run_with_specs(trimmed, use_iv=True)
            if isinstance(out, tuple) and len(out) == 4 and out[0] == "drop_endog":
                return _run_with_specs(trimmed, use_iv=False)
        return out

    feasible_specs = (
        [sp for sp in extra_specs if (not fast or sp.key == alpha_key) and cand_exc[sp.key][0]]
    )
    res = _run_iv_or_ols(feasible_specs) if feasible_specs else None
    if feasible_specs and res is None:
        for sp in feasible_specs:
            extra_reasons.setdefault(sp.key, "too few valid samples with extended signals")
        feasible_specs = []
        res = _run_iv_or_ols(())
    elif res is not None:
        _, _, _, kept_keys, gate_reasons, *_ = res
        extra_reasons.update(gate_reasons)
        # Re-extract with only kept candidates so dropped candidates never shrink sample count
        if set(kept_keys) != {sp.key for sp in feasible_specs}:
            kept_specs = [spec_by_key[k] for k in kept_keys]
            res2 = _run_iv_or_ols(kept_specs)
            if res2 is not None:
                res = res2
                feasible_specs = kept_specs
    else:
        res = _run_iv_or_ols(())

    if res is None:
        empty_fit = FWAxisFit(
            axis, ctrl_key, damp_key, alpha_key, math.nan, None, math.nan, None,
            None, None, [math.nan] * len(flights), 0.0, 0, servo_std, rate_std, alpha_std,
            False, alpha_reason, "too few valid non-saturated samples on this axis",
            extra_vals={sp.key: None for sp in extra_specs if sp.key != alpha_key},
            extra_cis={sp.key: None for sp in extra_specs if sp.key != alpha_key},
            extra_reasons=extra_reasons,
        )
        return empty_fit, None

    (
        coef, r2, cis, kept_keys, gate_reasons, n_total, valid_parts, trims, plot_tuple,
        method, method_note, f_stat, rho2_val, r2_iv,
    ) = res
    extra_reasons.update(gate_reasons)
    n_base = 2 + len(valid_parts)
    ctrl_val = float(coef[0])
    damp_val = float(coef[1])

    extra_vals: dict[str, float | None] = {
        sp.key: None for sp in extra_specs if sp.key != alpha_key
    }
    extra_cis: dict[str, tuple[float, float] | None] = {
        sp.key: None for sp in extra_specs if sp.key != alpha_key
    }
    alpha_val: float | None = None
    alpha_ci: tuple[float, float] | None = None
    use_alpha = False
    for j, key in enumerate(kept_keys):
        col_i = n_base + j
        if key == alpha_key:
            use_alpha = True
            alpha_val = float(coef[col_i])
            alpha_ci = cis[col_i]
        else:
            extra_vals[key] = float(coef[col_i])
            extra_cis[key] = cis[col_i]

    if alpha_key and not use_alpha:
        alpha_reason = extra_reasons.get(alpha_key, alpha_reason)

    # Zero-alpha pitch intercept (for Cm0) when M_alpha is identified
    zero_val: float | None = None
    zero_ci: tuple[float, float] | None = None
    zero_reason = ""
    if axis == "pitch":
        if not use_alpha:
            zero_reason = alpha_reason or "requires identified pitch_alpha to separate Cm0"
        elif len(valid_parts) == 1:
            zero_val = float(coef[2])
            zero_ci = cis[2]
        else:
            tr_vals = [float(coef[2 + c]) for c in range(len(valid_parts))]
            mean_tr = float(np.mean(tr_vals))
            if float(np.std(tr_vals)) <= 0.25 * max(abs(mean_tr), 1e-4):
                zero_val = mean_tr
                c0 = cis[2]
                zero_ci = c0
            else:
                zero_reason = "pitch trim varied across flights"

    r2_rate: float | None = None
    if method == "instruments":
        r2_rate = _axis_rate_r2(
            flights, valid_parts, axis, ax_idx, ctrl_key, damp_key,
            ctrl_val, damp_val, trims, kept_keys, coef, n_base,
        )

    return FWAxisFit(
        axis=axis, ctrl_key=ctrl_key, damp_key=damp_key, alpha_key=alpha_key,
        ctrl_val=ctrl_val, ctrl_ci=cis[0], damp_val=damp_val, damp_ci=cis[1],
        alpha_val=alpha_val, alpha_ci=alpha_ci, trims_per_pa=trims,
        r2=r2, n_samples=n_total, servo_std=servo_std, rate_std=rate_std,
        alpha_std=alpha_std, alpha_used=use_alpha, alpha_reason=alpha_reason, skip_reason="",
        extra_vals=extra_vals, extra_cis=extra_cis, extra_reasons=extra_reasons,
        zero_val=zero_val, zero_ci=zero_ci, zero_reason=zero_reason,
        method=method, method_note=method_note,
        first_stage_f=f_stat, first_stage_rho2=rho2_val,
        r2_iv=r2_iv, r2_rate=r2_rate,
    ), plot_tuple


def _fit_lift(flights: Sequence[FWModelSamples], data: VehicleData | None) -> FWLiftFit:
    if data is None or data.mass_kg is None or data.mass_kg <= 0:
        return FWLiftFit(None, None, None, None, 0.0, 0,
                         "needs mass_kg in the vehicle file (or --mass-kg)")
    if data.wing_area_m2 is None or data.wing_area_m2 <= 0:
        return FWLiftFit(None, None, None, None, 0.0, 0,
                         "needs wing.area_m2 in the vehicle file")
    usable = [(fi, f) for fi, f in enumerate(flights)
              if f.alpha is not None and f.az_b is not None]
    if not usable:
        return FWLiftFit(None, None, None, None, 0.0, 0,
                         "needs attitude, velocity, and body-z specific force")

    cl_parts, a_parts, qh_parts, de_parts, blk_parts = [], [], [], [], []
    mass, area = float(data.mass_kg), float(data.wing_area_m2)
    span = float(data.wing_span_m) if (data.wing_span_m and data.wing_span_m > 0) else None
    chord = (area / span) if span else None
    for fi, f in usable:
        assert f.alpha is not None and f.az_b is not None
        ok = np.isfinite(f.alpha) & np.isfinite(f.az_b) & (f.qbar > 20.0) & (f.az_b < -2.0)
        if np.sum(ok) < 20:
            continue
        cl = -mass * f.az_b[ok] / (f.qbar[ok] * area)
        good = np.isfinite(cl) & (cl > -0.5) & (cl < 2.5)
        if np.sum(good) < 20:
            continue
        cl_parts.append(cl[good])
        a_parts.append(f.alpha[ok][good])
        if chord is not None:
            qh_parts.append((f.rates[ok, 1] * chord / (2.0 * f.v_tas[ok]))[good])
        de_parts.append(f.surfaces[ok, 1][good])
        blk_parts.append(fi * 1_000_000 + np.floor(f.t[ok][good] / BLOCK_S).astype(np.int64))
    if not cl_parts:
        return FWLiftFit(None, None, None, None, 0.0, 0,
                         "too few valid samples for lift-curve fit")

    cl_all = np.concatenate(cl_parts)
    a_all = np.concatenate(a_parts)
    blocks = np.concatenate(blk_parts)
    a_std = float(np.std(a_all))
    if a_std < MIN_ALPHA_STD_RAD:
        return FWLiftFit(None, None, None, None, 0.0, len(cl_all),
                         f"angle-of-attack varied too little (std {math.degrees(a_std):.1f} deg)")

    X_base = np.column_stack([np.ones_like(a_all), a_all])
    cands: list[_TermCandidate] = []
    if chord is not None and qh_parts:
        qh_all = np.concatenate(qh_parts)
        qh_std = float(np.std(qh_all))
        cands.append(_TermCandidate(
            "cl_q", qh_all,
            bool(np.all(np.isfinite(qh_all))) and qh_std >= MIN_RATE_HAT_STD,
            f"pitch rate q_hat varied too little (std {qh_std:.4g} < {MIN_RATE_HAT_STD:g})",
        ))
    else:
        cands.append(_TermCandidate(
            "cl_q", np.zeros_like(a_all), False, "needs wing.span_m in vehicle.yaml for q_hat",
        ))
    de_all = np.concatenate(de_parts)
    de_ok = bool(np.all(np.isfinite(de_all) & (np.abs(de_all) < MAX_SERVO_ABS)))
    de_std = float(np.std(de_all[np.isfinite(de_all)])) if np.any(np.isfinite(de_all)) else 0.0
    cands.append(_TermCandidate(
        "cl_de", de_all, de_ok and de_std >= MIN_SERVO_STD,
        f"elevator excitation too low (std {de_std:.3f} < {MIN_SERVO_STD})",
    ))

    coef, _, r2, cis, kept, reasons = _fit_gated_regression(X_base, cl_all, blocks, cands)
    cl_0, cl_alpha = float(coef[0]), float(coef[1])
    if cl_alpha <= 0.5:
        return FWLiftFit(None, None, None, None, r2, len(cl_all),
                         f"non-physical lift slope ({cl_alpha:.2f} 1/rad; wind or low excitation)")

    cl_q = float(coef[2 + kept.index("cl_q")]) if "cl_q" in kept else None
    cl_q_ci = cis[2 + kept.index("cl_q")] if "cl_q" in kept else None
    cl_de = float(coef[2 + kept.index("cl_de")]) if "cl_de" in kept else None
    cl_de_ci = cis[2 + kept.index("cl_de")] if "cl_de" in kept else None
    return FWLiftFit(
        cl_0, cis[0], cl_alpha, cis[1], r2, len(cl_all), "",
        cl_q=cl_q, cl_q_ci=cl_q_ci, cl_q_reason=reasons.get("cl_q", ""),
        cl_de=cl_de, cl_de_ci=cl_de_ci, cl_de_reason=reasons.get("cl_de", ""),
    )


def _fit_sideforce(flights: Sequence[FWModelSamples], data: VehicleData | None) -> FWSideFit:
    if data is None or data.mass_kg is None or data.mass_kg <= 0:
        return FWSideFit(None, None, None, None, None, None, None, None, 0.0, 0,
                         "needs mass_kg in the vehicle file (or --mass-kg)")
    if data.wing_area_m2 is None or data.wing_area_m2 <= 0:
        return FWSideFit(None, None, None, None, None, None, None, None, 0.0, 0,
                         "needs wing.area_m2 in the vehicle file")
    usable = [(fi, f) for fi, f in enumerate(flights)
              if f.beta is not None and f.ay_b is not None]
    if not usable:
        return FWSideFit(None, None, None, None, None, None, None, None, 0.0, 0,
                         "needs attitude, velocity, airspeed, and body-y specific force")

    cy_parts, b_parts, ph_parts, rh_parts, dr_parts, blk_parts = [], [], [], [], [], []
    mass, area = float(data.mass_kg), float(data.wing_area_m2)
    span = float(data.wing_span_m) if (data.wing_span_m and data.wing_span_m > 0) else None
    for fi, f in usable:
        assert f.beta is not None and f.ay_b is not None
        ok = np.isfinite(f.beta) & np.isfinite(f.ay_b) & (f.qbar > 20.0)
        if np.sum(ok) < 20:
            continue
        cy = mass * f.ay_b[ok] / (f.qbar[ok] * area)
        good = np.isfinite(cy) & (np.abs(cy) < 2.5)
        if np.sum(good) < 20:
            continue
        cy_parts.append(cy[good])
        b_parts.append(f.beta[ok][good])
        if span is not None:
            ph_parts.append((f.rates[ok, 0] * span / (2.0 * f.v_tas[ok]))[good])
            rh_parts.append((f.rates[ok, 2] * span / (2.0 * f.v_tas[ok]))[good])
        dr_parts.append(f.surfaces[ok, 2][good])
        blk_parts.append(fi * 1_000_000 + np.floor(f.t[ok][good] / BLOCK_S).astype(np.int64))
    if not cy_parts:
        return FWSideFit(None, None, None, None, None, None, None, None, 0.0, 0,
                         "too few valid samples for side-force fit")

    cy_all = np.concatenate(cy_parts)
    b_all = np.concatenate(b_parts)
    blocks = np.concatenate(blk_parts)
    b_std = float(np.std(b_all))
    if b_std < MIN_BETA_STD_RAD:
        return FWSideFit(None, None, None, None, None, None, None, None, 0.0, len(cy_all),
                         f"sideslip varied too little (std {math.degrees(b_std):.1f} deg)")
    if float(np.std(cy_all)) < 0.01:
        return FWSideFit(None, None, None, None, None, None, None, None, 0.0, len(cy_all),
                         "lateral specific force excitation too small")

    X_base = np.column_stack([np.ones_like(b_all), b_all])
    cands: list[_TermCandidate] = []
    if span is not None and ph_parts and rh_parts:
        ph_all = np.concatenate(ph_parts)
        rh_all = np.concatenate(rh_parts)
        ph_std = float(np.std(ph_all))
        rh_std = float(np.std(rh_all))
        cands.append(_TermCandidate(
            "cy_p", ph_all,
            bool(np.all(np.isfinite(ph_all))) and ph_std >= MIN_RATE_HAT_STD,
            f"roll rate p_hat varied too little (std {ph_std:.4g})",
        ))
        cands.append(_TermCandidate(
            "cy_r", rh_all,
            bool(np.all(np.isfinite(rh_all))) and rh_std >= MIN_RATE_HAT_STD,
            f"yaw rate r_hat varied too little (std {rh_std:.4g})",
        ))
    else:
        for key in ("cy_p", "cy_r"):
            cands.append(_TermCandidate(
                key, np.zeros_like(b_all), False, "needs wing.span_m in vehicle.yaml",
            ))
    dr_all = np.concatenate(dr_parts)
    dr_ok = bool(np.all(np.isfinite(dr_all) & (np.abs(dr_all) < MAX_SERVO_ABS)))
    dr_std = float(np.std(dr_all[np.isfinite(dr_all)])) if np.any(np.isfinite(dr_all)) else 0.0
    cands.append(_TermCandidate(
        "cy_dr", dr_all, dr_ok and dr_std >= MIN_SERVO_STD,
        f"rudder excitation too low (std {dr_std:.3f} < {MIN_SERVO_STD})",
    ))

    coef, _, r2, cis, kept, reasons = _fit_gated_regression(X_base, cy_all, blocks, cands)
    cy_beta = float(coef[1])
    cy_beta_ci = cis[1]

    def _opt(key: str) -> tuple[float | None, tuple[float, float] | None]:
        if key not in kept:
            return None, None
        idx = 2 + kept.index(key)
        return float(coef[idx]), cis[idx]

    cy_p, cy_p_ci = _opt("cy_p")
    cy_r, cy_r_ci = _opt("cy_r")
    cy_dr, cy_dr_ci = _opt("cy_dr")
    return FWSideFit(
        cy_beta, cy_beta_ci, cy_p, cy_p_ci, cy_r, cy_r_ci, cy_dr, cy_dr_ci,
        r2, len(cy_all), "", extra_reasons=reasons,
    )


def _fit_cd_beta(flights: Sequence[FWModelSamples], data: VehicleData | None) -> FWDragBetaFit:
    if data is None or data.mass_kg is None or data.mass_kg <= 0:
        return FWDragBetaFit(None, None, 0.0, 0,
                             "needs mass_kg in the vehicle file (or --mass-kg)")
    if data.wing_area_m2 is None or data.wing_area_m2 <= 0:
        return FWDragBetaFit(None, None, 0.0, 0,
                             "needs wing.area_m2 in the vehicle file")
    usable = [
        (fi, f) for fi, f in enumerate(flights)
        if f.alpha is not None and f.beta is not None
        and f.ax_b is not None and f.az_b is not None and f.throttle is not None
    ]
    if not usable:
        return FWDragBetaFit(
            None, None, 0.0, 0,
            "needs unpowered glides with air-relative alpha/beta and specific_force.x/z",
        )

    cd_parts, cl2_parts, b2_parts, blk_parts = [], [], [], []
    mass, area = float(data.mass_kg), float(data.wing_area_m2)
    for fi, f in usable:
        assert f.alpha is not None and f.beta is not None
        assert f.ax_b is not None and f.az_b is not None and f.throttle is not None
        ok = (
            np.isfinite(f.alpha) & np.isfinite(f.beta)
            & np.isfinite(f.ax_b) & np.isfinite(f.az_b)
            & np.isfinite(f.throttle) & (f.throttle <= 0.05) & (f.qbar > 20.0)
        )
        if np.sum(ok) < 20:
            continue
        ca = np.cos(f.alpha[ok])
        sa = np.sin(f.alpha[ok])
        drag = -mass * (f.ax_b[ok] * ca + f.az_b[ok] * sa)
        lift = mass * (f.ax_b[ok] * sa - f.az_b[ok] * ca)
        cd = drag / (f.qbar[ok] * area)
        cl = lift / (f.qbar[ok] * area)
        good = (
            np.isfinite(cd) & np.isfinite(cl)
            & (cd > -0.02) & (cd < 1.5) & (cl > -0.5) & (cl < 2.5)
        )
        if np.sum(good) < 20:
            continue
        cd_parts.append(cd[good])
        cl2_parts.append(cl[good] ** 2)
        b2_parts.append(f.beta[ok][good] ** 2)
        blk_parts.append(fi * 1_000_000 + np.floor(f.t[ok][good] / BLOCK_S).astype(np.int64))
    if not cd_parts:
        return FWDragBetaFit(None, None, 0.0, 0, "no unpowered glide samples with sideslip")

    cd_all = np.concatenate(cd_parts)
    cl2_all = np.concatenate(cl2_parts)
    b2_all = np.concatenate(b2_parts)
    blocks = np.concatenate(blk_parts)
    if float(np.std(b2_all)) < (MIN_BETA_STD_RAD ** 2):
        return FWDragBetaFit(None, None, 0.0, len(cd_all),
                             "sideslip in unpowered glides varied too little for cd_beta")

    X_base = np.column_stack([np.ones_like(cl2_all), cl2_all])
    cands = [_TermCandidate("cd_beta", b2_all, True, "")]
    coef, _, r2, cis, kept, reasons = _fit_gated_regression(
        X_base, cd_all, blocks, cands, require_positive=("cd_beta",),
    )
    if "cd_beta" not in kept:
        return FWDragBetaFit(None, None, r2, len(cd_all),
                             reasons.get("cd_beta", "cd_beta not statistically significant"))
    return FWDragBetaFit(float(coef[2]), cis[2], r2, len(cd_all), "")


def _identify_servo_lag(flights: Sequence[FWModelSamples]) -> float:
    """Identify first-order control-surface servo lag `tau_s` [s] jointly across rotational axes.

    Returns 0.0 unless a positive lag meaningfully improves the rotational fit without regressing
    already well-explained axes (protecting zero-lag simulators and low-rate logs).
    """
    if not any(f.rate_hz >= SERVO_LAG_MIN_RATE_HZ for f in flights):
        return 0.0
    specs = (
        ("roll", 0, "roll_ctrl_eff", "roll_damp", None),
        ("pitch", 1, "pitch_ctrl_eff", "pitch_damp", "pitch_alpha"),
        ("yaw", 2, "yaw_ctrl_eff", "yaw_damp", None),
    )

    def _eval_tau(tau_s: float) -> tuple[float, dict[str, float]]:
        lagged = [_lag_surfaces(f, tau_s) for f in flights] if tau_s > 1e-6 else flights
        ax_scores: dict[str, float] = {}
        total = 0.0
        for name, idx, ck, dk, ak in specs:
            af, _ = _fit_axis(lagged, name, idx, ck, dk, ak, fast=True)
            if af.skip_reason or not math.isfinite(af.damp_val) or af.damp_val <= 0.0:
                ax_scores[name] = 0.0
                continue
            sc = _axis_grade_r2(af)
            if not math.isfinite(sc):
                sc = 0.0
            sc_clip = min(max(sc, -0.5), 1.0)
            ax_scores[name] = sc_clip
            total += sc_clip
        return total, ax_scores

    scores_map: dict[float, tuple[float, dict[str, float]]] = {}
    for tau_s in SERVO_LAG_GRID_S:
        scores_map[tau_s] = _eval_tau(tau_s)

    base_total, base_axes = scores_map[0.0]
    best_tau = max(scores_map, key=lambda t: scores_map[t][0])

    # Local +-5 ms refinement around the winning grid point
    if best_tau > 0.0:
        for delta in (-0.005, 0.005):
            cand = round(best_tau + delta, 4)
            if 0.0 < cand <= 0.10 and cand not in scores_map:
                scores_map[cand] = _eval_tau(cand)
        best_tau = max(scores_map, key=lambda t: scores_map[t][0])

    if best_tau <= 0.0:
        return 0.0
    best_total, best_axes = scores_map[best_tau]
    if best_total - base_total < SERVO_LAG_MIN_GAIN:
        return 0.0
    if max(best_axes.values(), default=0.0) < 0.25:
        return 0.0
    for ax, sc0 in base_axes.items():
        if sc0 >= 0.40 and best_axes.get(ax, 0.0) < sc0 - 0.05:
            return 0.0
    return float(best_tau)


def fit_fw_model(
    flights: Sequence[FWModelSamples],
    data: VehicleData | None = None,
    *,
    fit_servo_lag: bool = True,
) -> FWModelFit:
    """Fit fixed-wing 6-component aero derivatives jointly across `flights`."""
    if not flights:
        raise ValueError("no fixed-wing flights to fit")
    servo_lag_s = _identify_servo_lag(flights) if fit_servo_lag else 0.0
    fit_flights = (
        [_lag_surfaces(f, servo_lag_s) for f in flights] if servo_lag_s > 1e-6 else flights
    )
    specs = (
        ("roll", 0, "roll_ctrl_eff", "roll_damp", None),
        ("pitch", 1, "pitch_ctrl_eff", "pitch_damp", "pitch_alpha"),
        ("yaw", 2, "yaw_ctrl_eff", "yaw_damp", None),
    )
    axes: dict[str, FWAxisFit] = {}
    plot_t: dict[str, np.ndarray] = {}
    plot_meas: dict[str, np.ndarray] = {}
    plot_pred: dict[str, np.ndarray] = {}
    ch_map = {"roll": "x", "pitch": "y", "yaw": "yaw"}
    for name, idx, ck, dk, ak in specs:
        af, plot_tuple = _fit_axis(fit_flights, name, idx, ck, dk, ak)
        axes[name] = af
        if plot_tuple is not None:
            pt, pm, pp = plot_tuple
            ch = ch_map[name]
            plot_t[ch] = pt
            plot_meas[ch] = pm
            plot_pred[ch] = pp

    v_refs = [float(f.v_ref) for f in fit_flights]
    trims_rad_s2: list[list[float | None]] = []
    for fi, v_ref in enumerate(v_refs):
        q_ref = 0.5 * RHO_SEA_LEVEL * (v_ref ** 2)
        row: list[float | None] = []
        for name in ("roll", "pitch", "yaw"):
            tp = axes[name].trims_per_pa[fi]
            row.append(float(tp * q_ref) if math.isfinite(tp) else None)
        trims_rad_s2.append(row)

    lift = _fit_lift(fit_flights, data)
    side = _fit_sideforce(fit_flights, data)
    drag_beta = _fit_cd_beta(fit_flights, data)
    return FWModelFit(
        axes=axes, lift=lift, v_refs=v_refs, trims_rad_s2=trims_rad_s2,
        plot_t=plot_t, plot_measured=plot_meas, plot_predicted=plot_pred,
        side=side, drag_beta=drag_beta, wind_source=fit_flights[0].wind_source,
        servo_lag_s=servo_lag_s,
    )


def _grade_term(
    value: float | None,
    ci: tuple[float, float] | None,
    r2: float,
    *,
    require_positive: bool = False,
    label: str = "",
) -> FWGrade:
    if value is None or not math.isfinite(value):
        return FWGrade("none", f"{label} could not be estimated")
    if require_positive and value <= 0.0:
        return FWGrade("none", f"{label} came out non-positive ({value:.3g}): not physical damping")
    if ci is None or not (math.isfinite(ci[0]) and math.isfinite(ci[1])):
        return FWGrade("none", f"{label} has too few independent time blocks for a CI")
    if ci[0] <= 0.0 <= ci[1]:
        return FWGrade("none", f"{label} 90% interval [{ci[0]:.3g}, {ci[1]:.3g}] crosses zero")
    rel_hw = 0.5 * (ci[1] - ci[0]) / max(abs(value), 1e-12)
    if rel_hw <= 0.10 and r2 >= 0.70:
        return FWGrade("A", "")
    if rel_hw <= 0.25 and r2 >= 0.45:
        return FWGrade("B", "")
    if rel_hw <= 0.50 and r2 >= 0.20:
        return FWGrade("C", "")
    return FWGrade("none", f"{label} uncertainty too wide (±{100 * rel_hw:.0f}%, R²={r2:.2f})")


def _axis_grade_r2(af: FWAxisFit) -> float:
    """Goodness-of-fit R^2 for grading: for 2SLS IV axes use min(R^2_iv, R^2_rate) because
    gyro noise times unbiased high damping can drive raw acceleration R^2 negative."""
    if af.method == "instruments":
        parts = [v for v in (af.r2_iv, af.r2_rate) if v is not None and math.isfinite(v)]
        if parts:
            return min(parts)
    return af.r2


def grade_fw_fit(fit: FWModelFit) -> dict[str, FWGrade]:
    out: dict[str, FWGrade] = {}
    for name, af in fit.axes.items():
        extra_specs = _AXIS_EXTRA_SPECS.get(name, ())
        if af.skip_reason:
            out[af.ctrl_key] = FWGrade("none", f"{af.skip_reason}; fly {name} doublets in cruise")
            out[af.damp_key] = FWGrade("none", f"{af.skip_reason}; fly {name} doublets in cruise")
            if af.alpha_key:
                out[af.alpha_key] = FWGrade("none", af.alpha_reason or af.skip_reason)
            for sp in extra_specs:
                if sp.key != af.alpha_key:
                    out[sp.key] = FWGrade("none", af.skip_reason)
            if name == "pitch":
                out["cm_0"] = FWGrade("none", af.skip_reason)
            continue
        grade_r2 = _axis_grade_r2(af)
        out[af.ctrl_key] = _grade_term(af.ctrl_val, af.ctrl_ci, grade_r2, label=af.ctrl_key)
        out[af.damp_key] = _grade_term(
            af.damp_val, af.damp_ci, grade_r2, require_positive=True, label=af.damp_key
        )
        if af.alpha_key:
            if af.alpha_used:
                out[af.alpha_key] = _grade_term(
                    af.alpha_val, af.alpha_ci, grade_r2, label=af.alpha_key
                )
            else:
                out[af.alpha_key] = FWGrade(
                    "none",
                    af.alpha_reason or "needs angle-of-attack excitation across speeds",
                )
        extra_vals = af.extra_vals or {}
        extra_cis = af.extra_cis or {}
        extra_reasons = af.extra_reasons or {}
        for sp in extra_specs:
            if sp.key == af.alpha_key:
                continue
            val = extra_vals.get(sp.key)
            if val is not None:
                out[sp.key] = _grade_term(val, extra_cis.get(sp.key), grade_r2, label=sp.key)
            else:
                out[sp.key] = FWGrade("none", extra_reasons.get(sp.key) or "not determined")
        if name == "pitch":
            if af.zero_val is not None:
                out["cm_0"] = _grade_term(af.zero_val, af.zero_ci, grade_r2, label="cm_0")
            else:
                out["cm_0"] = FWGrade("none", af.zero_reason or "not determined")

    lf = fit.lift
    if lf.cl_alpha is not None and lf.cl_0 is not None:
        out["cl_alpha"] = _grade_term(lf.cl_alpha, lf.cl_alpha_ci, lf.r2,
                                      require_positive=True, label="cl_alpha")
        out["cl_0"] = _grade_term(lf.cl_0, lf.cl_0_ci, lf.r2, label="cl_0")
    else:
        reason = lf.reason or "not determined"
        out["cl_alpha"] = FWGrade("none", reason)
        out["cl_0"] = FWGrade("none", reason)
    out["cl_q"] = (
        _grade_term(lf.cl_q, lf.cl_q_ci, lf.r2, label="cl_q")
        if lf.cl_q is not None
        else FWGrade("none", lf.cl_q_reason or lf.reason or "not determined")
    )
    out["cl_de"] = (
        _grade_term(lf.cl_de, lf.cl_de_ci, lf.r2, label="cl_de")
        if lf.cl_de is not None
        else FWGrade("none", lf.cl_de_reason or lf.reason or "not determined")
    )

    sf = fit.side
    if sf is None:
        for key in ("cy_beta", "cy_p", "cy_r", "cy_dr"):
            out[key] = FWGrade("none", "not fitted")
    else:
        sf_reasons = sf.extra_reasons or {}
        if sf.cy_beta is not None:
            out["cy_beta"] = _grade_term(sf.cy_beta, sf.cy_beta_ci, sf.r2, label="cy_beta")
        else:
            out["cy_beta"] = FWGrade("none", sf.reason or "not determined")
        for key, val, ci in (
            ("cy_p", sf.cy_p, sf.cy_p_ci),
            ("cy_r", sf.cy_r, sf.cy_r_ci),
            ("cy_dr", sf.cy_dr, sf.cy_dr_ci),
        ):
            out[key] = (
                _grade_term(val, ci, sf.r2, label=key)
                if val is not None
                else FWGrade("none", sf_reasons.get(key) or sf.reason or "not determined")
            )

    db = fit.drag_beta
    if db is not None and db.cd_beta is not None:
        out["cd_beta"] = _grade_term(
            db.cd_beta, db.cd_beta_ci, db.r2, require_positive=True, label="cd_beta"
        )
    else:
        out["cd_beta"] = FWGrade("none", (db.reason if db is not None else "") or "not determined")
    return out


def fw_excitation(fit: FWModelFit, glide_v_spread: float | None = None) -> dict[str, float | None]:
    return {
        "roll": round(fit.axes["roll"].servo_std, 4) if fit.axes["roll"].servo_std > 0 else 0.0,
        "pitch": round(fit.axes["pitch"].servo_std, 4) if fit.axes["pitch"].servo_std > 0 else 0.0,
        "yaw": round(fit.axes["yaw"].servo_std, 4) if fit.axes["yaw"].servo_std > 0 else 0.0,
        "glide": None if glide_v_spread is None else round(float(glide_v_spread), 3),
    }


def predict_fw(
    samples: FWModelSamples,
    values: Mapping[str, float | None],
    *,
    v_ref: float | None = None,
    trim_rad_s2: Sequence[float | None] = (None, None, None),
) -> FWPrediction:
    """Predict filtered fixed-wing angular acceleration and Level-2 rate integration inputs."""
    if len(samples.t) == 0:
        raise ValueError("no fixed-wing samples to predict")

    raw_lag = values.get("servo_lag")
    if raw_lag is not None and math.isfinite(float(raw_lag)) and float(raw_lag) > 1e-6:
        samples = _lag_surfaces(samples, float(raw_lag))

    v_ref_used = float(v_ref) if (v_ref is not None and v_ref > 0) else float(samples.v_ref)
    q_ref = 0.5 * RHO_SEA_LEVEL * (v_ref_used ** 2)

    axis_specs = (
        ("x", "roll", 0, "roll_ctrl_eff", "roll_damp"),
        ("y", "pitch", 1, "pitch_ctrl_eff", "pitch_damp"),
        ("yaw", "yaw", 2, "yaw_ctrl_eff", "yaw_damp"),
    )

    # Filter the full sample array stretch-by-stretch so all channels share one time grid `t`
    t_parts, st_parts = [], []
    meas_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}
    pred_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}
    drv_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}
    dmp_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}
    rat_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}

    def _finite_val(key: str) -> float | None:
        v = values.get(key)
        return float(v) if (v is not None and math.isfinite(float(v))) else None

    active_channels: set[str] = set()
    for ch, _ax_name, ax_i, ck, _ in axis_specs:
        if _finite_val(ck) is None:
            continue
        if not np.any(np.isfinite(samples.surfaces[:, ax_i])):
            continue
        active_channels.add(ch)

    if not active_channels:
        raise ValueError("the model has no rotational control effectiveness")

    for sid in np.unique(samples.stretch):
        idx_s = np.flatnonzero(samples.stretch == sid)
        if len(idx_s) < 20:
            continue
        # Keep only sub-runs where all active channels' required signals are finite
        valid_run = np.ones(len(idx_s), dtype=bool)
        for ch, ax_name, ax_i, _, _ in axis_specs:
            if ch not in active_channels:
                continue
            valid_run &= np.isfinite(samples.surfaces[idx_s, ax_i])
            for sp in _AXIS_EXTRA_SPECS.get(ax_name, ()):
                if _finite_val(sp.key) is None:
                    continue
                if sp.kind == "alpha" and samples.alpha is not None:
                    valid_run &= np.isfinite(samples.alpha[idx_s])
                elif sp.kind == "beta" and samples.beta is not None:
                    valid_run &= np.isfinite(samples.beta[idx_s])
                elif sp.kind == "surf" and sp.src_idx is not None:
                    if np.any(np.isfinite(samples.surfaces[idx_s, sp.src_idx])):
                        valid_run &= np.isfinite(samples.surfaces[idx_s, sp.src_idx])
        padded = np.concatenate([[False], valid_run, [False]])
        r_starts = np.flatnonzero(padded[1:] & ~padded[:-1])
        r_ends = np.flatnonzero(~padded[1:] & padded[:-1])
        for r0, r1 in zip(r_starts, r_ends, strict=True):
            sub_idx = idx_s[r0:r1]
            if len(sub_idx) < 20:
                continue
            ts = samples.t[sub_idx]
            if float(ts[-1] - ts[0]) < MIN_STRETCH_S:
                continue
            qbar = samples.qbar[sub_idx]
            v = samples.v_tas[sub_idx]
            keep = (ts >= ts[0] + EDGE_TRIM_S) & (ts <= ts[-1] - EDGE_TRIM_S)
            if np.sum(keep) < 10:
                continue

            sub_sid = sid * 1000 + r0
            t_parts.append(ts[keep])
            st_parts.append(np.full(int(np.sum(keep)), sub_sid, dtype=np.int64))

            for ch, ax_name, ax_i, ck, dk in axis_specs:
                if ch not in active_channels:
                    continue
                ctrl_c = float(values[ck])  # type: ignore[arg-type]
                dv_raw = _finite_val(dk)
                damp_c = 0.0 if dv_raw is None else dv_raw
                tr = trim_rad_s2[ax_i]
                tau_pa = (
                    float(tr) / q_ref
                    if (tr is not None and math.isfinite(float(tr)))
                    else 0.0
                )

                surf = samples.surfaces[sub_idx, ax_i]
                rate = samples.rates[sub_idx, ax_i]
                acc_m = samples.ang_accel[sub_idx, ax_i]

                drive_raw = qbar * (ctrl_c * surf + tau_pa)
                for sp in _AXIS_EXTRA_SPECS.get(ax_name, ()):
                    coeff = _finite_val(sp.key)
                    if coeff is None or coeff == 0.0:
                        continue
                    if sp.kind == "alpha" and samples.alpha is not None:
                        drive_raw = drive_raw + qbar * coeff * samples.alpha[sub_idx]
                    elif sp.kind == "beta" and samples.beta is not None:
                        drive_raw = drive_raw + qbar * coeff * samples.beta[sub_idx]
                    elif sp.kind == "rate" and sp.src_idx is not None:
                        drive_raw = (
                            drive_raw + qbar * coeff * (samples.rates[sub_idx, sp.src_idx] / v)
                        )
                    elif sp.kind == "surf" and sp.src_idx is not None:
                        cs = samples.surfaces[sub_idx, sp.src_idx]
                        if np.all(np.isfinite(cs)):
                            drive_raw = drive_raw + qbar * coeff * cs

                damp_rate_raw = np.maximum(0.0, qbar * damp_c / v)
                acc_p_raw = drive_raw - damp_rate_raw * rate
                dgyro_sos_p = causal_lowpass(samples.dgyro_cutoff_hz, samples.rate_hz)
                if dgyro_sos_p is not None and len(acc_p_raw) >= 5:
                    zi_p = sosfilt_zi(dgyro_sos_p) * float(acc_p_raw[0])
                    acc_p_matched, _ = sosfilt(dgyro_sos_p, acc_p_raw, zi=zi_p)
                else:
                    acc_p_matched = acc_p_raw

                mat = _lowpass(
                    np.column_stack([acc_m, acc_p_matched, drive_raw, damp_rate_raw, rate]),
                    samples.rate_hz,
                )
                meas_parts[ch].append(mat[keep, 0])
                pred_parts[ch].append(mat[keep, 1])
                drv_parts[ch].append(mat[keep, 2])
                dmp_parts[ch].append(np.maximum(0.0, mat[keep, 3]))
                rat_parts[ch].append(mat[keep, 4])

    if not t_parts:
        raise ValueError("no valid contiguous stretch for fixed-wing prediction")

    return FWPrediction(
        t=np.concatenate(t_parts),
        stretch=np.concatenate(st_parts),
        measured={ch: np.concatenate(v) for ch, v in meas_parts.items() if v},
        predicted={ch: np.concatenate(v) for ch, v in pred_parts.items() if v},
        drive={ch: np.concatenate(v) for ch, v in drv_parts.items() if v},
        damp_rate={ch: np.concatenate(v) for ch, v in dmp_parts.items() if v},
        rate={ch: np.concatenate(v) for ch, v in rat_parts.items() if v},
    )


# --- geometry & coefficients -----------------------------------------------------------------


def fw_geometry_dict(params: Mapping[str, float], data: VehicleData | None) -> dict:
    area = data.wing_area_m2 if (data is not None and data.wing_area_m2) else None
    span = data.wing_span_m if (data is not None and data.wing_span_m) else None
    chord = (area / span) if (area and span) else None
    ar = ((span ** 2) / area) if (area and span) else None
    trim_v = params.get("FW_AIRSPD_TRIM")
    airspd = (
        float(trim_v)
        if (trim_v is not None and math.isfinite(float(trim_v)) and float(trim_v) > 0)
        else None
    )
    if area is not None or span is not None:
        source = "vehicle_file"
    elif airspd is not None:
        source = "log_parameters"
    else:
        source = "none"
    return {
        "source": source,
        "wing_area_m2": None if area is None else round(float(area), 6),
        "wing_span_m": None if span is None else round(float(span), 6),
        "mean_chord_m": None if chord is None else round(float(chord), 6),
        "aspect_ratio": None if ar is None else round(float(ar), 6),
        "airspd_trim_m_s": None if airspd is None else round(float(airspd), 4),
    }


def _not_det(key: str, note: str) -> Coefficient:
    return Coefficient(None, FW_UNITS[key], "none", "not_determined", None, note)


def fw_coefficients(
    fit: FWModelFit,
    grades: Mapping[str, FWGrade],
    data: VehicleData | None,
    drag_measures: Mapping[str, float],
    drag_grade: str,
    drag_reason: str,
    *,
    inertia_override: tuple[
        Coefficient | None, Coefficient | None, Coefficient | None
    ] | None = None,
) -> dict[str, Coefficient]:
    """Assemble the complete ordered `FW_COEFFICIENTS` dict for a fixed-wing ModelFile.

    When `inertia_override` (in the fixed-wing body FRD frame: `(I_xx, I_yy, I_zz)`) is supplied
    — e.g. from VTOL hover identification with tailsitter axis mapping applied — it fills any
    axis not measured in `vehicle.yaml` so dimensionless aerodynamic derivatives can be derived.
    """
    co: dict[str, Coefficient] = {}

    # 1. Drag & glide polar
    drag_keys = (
        ("ld_max", "drag.fw.glide_ratio_max"),
        ("v_bg", "drag.fw.best_glide_airspeed_m_s"),
        ("v_ms", "drag.fw.min_sink_airspeed_m_s"),
        ("cd0", "drag.fw.cd0"),
        ("induced_k", "drag.fw.induced_k"),
        ("oswald_e", "drag.fw.oswald_e"),
    )
    for key, m_name in drag_keys:
        val = drag_measures.get(m_name)
        if val is not None and math.isfinite(val) and drag_grade in ("A", "B", "C"):
            co[key] = Coefficient(
                float(val), FW_UNITS[key], drag_grade, "identified", None,
                f"from fixed-wing glide polar (grade {drag_grade})",
            )
        else:
            no_mass_area = data is None or not data.mass_kg or not data.wing_area_m2
            if key in ("cd0", "induced_k") and no_mass_area:
                note = "needs mass_kg and wing.area_m2 in vehicle.yaml (plus unpowered glides)"
            elif key == "oswald_e" and (no_mass_area or not data.wing_span_m):  # type: ignore[union-attr]
                note = "needs mass_kg, wing.area_m2, and wing.span_m in vehicle.yaml"
            else:
                note = drag_reason or "unpowered glide polar not determined"
            co[key] = _not_det(key, note)

    # 1b. Sideslip drag cd_beta
    db = fit.drag_beta
    gdb = grades["cd_beta"]
    if gdb.grade in ("A", "B", "C") and db is not None and db.cd_beta is not None:
        co["cd_beta"] = Coefficient(
            float(db.cd_beta), FW_UNITS["cd_beta"], gdb.grade, "identified", db.cd_beta_ci,
            "from unpowered glide drag vs air-relative beta^2",
        )
    else:
        co["cd_beta"] = _not_det(
            "cd_beta", gdb.note or (db.reason if db else "") or "not determined"
        )

    # 2. Lift curve (cl_0, cl_alpha, cl_q, cl_de)
    lf = fit.lift
    for key, val, ci, extra_note in (
        ("cl_0", lf.cl_0, lf.cl_0_ci, ""),
        ("cl_alpha", lf.cl_alpha, lf.cl_alpha_ci, ""),
        ("cl_q", lf.cl_q, lf.cl_q_ci, lf.cl_q_reason),
        ("cl_de", lf.cl_de, lf.cl_de_ci, lf.cl_de_reason),
    ):
        g = grades[key]
        if g.grade in ("A", "B", "C") and val is not None:
            co[key] = Coefficient(float(val), FW_UNITS[key], g.grade, "identified", ci,
                                  "from body-z specific force vs air-relative alpha")
        else:
            co[key] = _not_det(key, g.note or extra_note or lf.reason or "not determined")

    # 2b. Side-force derivatives (cy_beta, cy_p, cy_r, cy_dr)
    sf = fit.side
    for key, val, ci in (
        ("cy_beta", None if sf is None else sf.cy_beta, None if sf is None else sf.cy_beta_ci),
        ("cy_p", None if sf is None else sf.cy_p, None if sf is None else sf.cy_p_ci),
        ("cy_r", None if sf is None else sf.cy_r, None if sf is None else sf.cy_r_ci),
        ("cy_dr", None if sf is None else sf.cy_dr, None if sf is None else sf.cy_dr_ci),
    ):
        g = grades[key]
        if g.grade in ("A", "B", "C") and val is not None:
            co[key] = Coefficient(float(val), FW_UNITS[key], g.grade, "identified", ci,
                                  "from body-y specific force vs air-relative beta")
        else:
            sf_note = (
                (sf.extra_reasons or {}).get(key, "") if sf is not None else ""
            ) or (sf.reason if sf is not None else "")
            co[key] = _not_det(key, g.note or sf_note or "not determined")

    # 3. Dynamic-pressure-scaled rotational derivatives (base + lateral/directional cross terms)
    for name in ("roll", "pitch", "yaw"):
        af = fit.axes[name]
        for key, val, ci in (
            (af.ctrl_key, af.ctrl_val, af.ctrl_ci),
            (af.damp_key, af.damp_val, af.damp_ci),
        ):
            g = grades[key]
            if g.grade in ("A", "B", "C") and math.isfinite(val):
                iv_note = (
                    f"fitted by instrumental variables (F={af.first_stage_f:.1f})"
                    if af.method == "instruments" and af.first_stage_f is not None
                    else af.method_note
                )
                co[key] = Coefficient(float(val), FW_UNITS[key], g.grade, "identified", ci, iv_note)
            else:
                co[key] = _not_det(key, g.note or "not determined")
        if af.alpha_key:
            g = grades[af.alpha_key]
            if g.grade in ("A", "B", "C") and af.alpha_val is not None:
                co[af.alpha_key] = Coefficient(
                    float(af.alpha_val), FW_UNITS[af.alpha_key], g.grade, "identified",
                    af.alpha_ci, "using air-relative alpha = atan2(w_a, u_a)",
                )
            else:
                co[af.alpha_key] = _not_det(
                    af.alpha_key, g.note or af.alpha_reason or "not determined"
                )
        extra_vals = af.extra_vals or {}
        extra_cis = af.extra_cis or {}
        extra_reasons = af.extra_reasons or {}
        for sp in _AXIS_EXTRA_SPECS.get(name, ()):
            if sp.key == af.alpha_key:
                continue
            g = grades[sp.key]
            ev = extra_vals.get(sp.key)
            if g.grade in ("A", "B", "C") and ev is not None:
                co[sp.key] = Coefficient(
                    float(ev), FW_UNITS[sp.key], g.grade, "identified",
                    extra_cis.get(sp.key), "using air-relative velocity",
                )
            else:
                co[sp.key] = _not_det(
                    sp.key, g.note or extra_reasons.get(sp.key) or "not determined"
                )

    # 4. Mass and inertia (from vehicle.yaml / --mass-kg)
    if data is not None and data.mass_kg is not None and data.mass_kg > 0:
        src = "override" if data.mass_source == "override" else "vehicle_file"
        note = "from --mass-kg" if src == "override" else "from vehicle.yaml"
        co["mass"] = Coefficient(float(data.mass_kg), "kg", "n/a", src, None, note)
    else:
        co["mass"] = _not_det("mass", "needs mass_kg in vehicle.yaml or --mass-kg")

    inert = (
        (data.inertia_xx_kg_m2, data.inertia_yy_kg_m2, data.inertia_zz_kg_m2)
        if data is not None
        else (None, None, None)
    )
    for idx, key in enumerate(("inertia_xx", "inertia_yy", "inertia_zz")):
        if inert[idx] is not None and inert[idx] > 0:
            co[key] = Coefficient(float(inert[idx]), "kg m^2", "n/a", "measured", None,
                                  "from vehicle.yaml inertia_kg_m2")
        elif (
            inertia_override is not None
            and inertia_override[idx] is not None
            and inertia_override[idx].value is not None
            and inertia_override[idx].value > 0
        ):
            co[key] = inertia_override[idx]  # type: ignore[assignment]
        else:
            co[key] = _not_det(key, "needs inertia_kg_m2 in vehicle.yaml")

    # 5. Dimensionless rotational aerodynamic derivatives (needs S, b, and inertia)
    area = data.wing_area_m2 if (data is not None and data.wing_area_m2) else None
    span = data.wing_span_m if (data is not None and data.wing_span_m) else None
    chord = (area / span) if (area and span) else None
    grade_rank = {"A": 0, "B": 1, "C": 2, "none": 3}

    def derive_dimless(
        key: str, base_key: str, inertia_key: str, scale_fn, extra_need: str
    ) -> None:
        base = co[base_key]
        ix = co[inertia_key]
        if base.value is None:
            co[key] = _not_det(key, f"{base_key} is not determined ({base.note})")
            return
        if ix.value is None or area is None or span is None:
            co[key] = _not_det(key, f"needs {extra_need} in vehicle.yaml")
            return
        val = float(scale_fn(base.value, ix.value, area, span, chord))
        ci = None
        if base.interval is not None:
            a_ci = float(scale_fn(base.interval[0], ix.value, area, span, chord))
            b_ci = float(scale_fn(base.interval[1], ix.value, area, span, chord))
            ci = (min(a_ci, b_ci), max(a_ci, b_ci))
        grade = base.grade
        if ix.grade in grade_rank and grade in grade_rank:
            grade = max((grade, ix.grade), key=lambda g: grade_rank[g])
        co[key] = Coefficient(val, FW_UNITS[key], grade, "identified", ci,
                              f"from {base_key}, {inertia_key}, and wing geometry")

    need_geom = "inertia_kg_m2, wing.area_m2, and wing.span_m"
    derive_dimless("cl_da", "roll_ctrl_eff", "inertia_xx",
                   lambda v, ixx, s, b, _c: v * ixx / (s * b), need_geom)
    derive_dimless("cl_p", "roll_damp", "inertia_xx",
                   lambda v, ixx, s, b, _c: -2.0 * v * ixx / (s * b * b), need_geom)
    derive_dimless("cl_beta", "roll_beta", "inertia_xx",
                   lambda v, ixx, s, b, _c: v * ixx / (s * b), need_geom)
    derive_dimless("cl_r", "roll_yaw_rate", "inertia_xx",
                   lambda v, ixx, s, b, _c: 2.0 * v * ixx / (s * b * b), need_geom)
    derive_dimless("cl_dr", "roll_rudder", "inertia_xx",
                   lambda v, ixx, s, b, _c: v * ixx / (s * b), need_geom)

    derive_dimless("cm_de", "pitch_ctrl_eff", "inertia_yy",
                   lambda v, iyy, s, _b, c: v * iyy / (s * c), need_geom)
    derive_dimless("cm_q", "pitch_damp", "inertia_yy",
                   lambda v, iyy, s, _b, c: -2.0 * v * iyy / (s * c * c), need_geom)
    derive_dimless("cm_alpha", "pitch_alpha", "inertia_yy",
                   lambda v, iyy, s, _b, c: v * iyy / (s * c), need_geom)

    # cm_0 from pitch zero-alpha trim when pitch_alpha is identified
    p_af = fit.axes["pitch"]
    g_cm0 = grades["cm_0"]
    iyy_c = co["inertia_yy"]
    if g_cm0.grade in ("A", "B", "C") and p_af.zero_val is not None:
        if iyy_c.value is None or area is None or span is None or chord is None:
            co["cm_0"] = _not_det("cm_0", f"needs {need_geom} in vehicle.yaml")
        else:
            scale = float(iyy_c.value) / (area * chord)
            val = float(p_af.zero_val) * scale
            ci = None
            if p_af.zero_ci is not None:
                a_ci = float(p_af.zero_ci[0]) * scale
                b_ci = float(p_af.zero_ci[1]) * scale
                ci = (min(a_ci, b_ci), max(a_ci, b_ci))
            g_out = g_cm0.grade
            if iyy_c.grade in grade_rank and g_out in grade_rank:
                g_out = max((g_out, iyy_c.grade), key=lambda gr: grade_rank[gr])
            co["cm_0"] = Coefficient(
                val, FW_UNITS["cm_0"], g_out, "identified", ci,
                "from zero-alpha pitch intercept, inertia_yy, and wing geometry",
            )
    else:
        co["cm_0"] = _not_det("cm_0", g_cm0.note or p_af.zero_reason or "not determined")

    derive_dimless("cn_dr", "yaw_ctrl_eff", "inertia_zz",
                   lambda v, izz, s, b, _c: v * izz / (s * b), need_geom)
    derive_dimless("cn_r", "yaw_damp", "inertia_zz",
                   lambda v, izz, s, b, _c: -2.0 * v * izz / (s * b * b), need_geom)
    derive_dimless("cn_beta", "yaw_beta", "inertia_zz",
                   lambda v, izz, s, b, _c: v * izz / (s * b), need_geom)
    derive_dimless("cn_p", "yaw_roll_rate", "inertia_zz",
                   lambda v, izz, s, b, _c: 2.0 * v * izz / (s * b * b), need_geom)
    derive_dimless("cn_da", "yaw_aileron", "inertia_zz",
                   lambda v, izz, s, b, _c: v * izz / (s * b), need_geom)

    out = {k: co[k] for k in FW_COEFFICIENTS}
    if fit.servo_lag_s > 1e-6:
        rot_grades = [
            co[k].grade for k in ("roll_ctrl_eff", "pitch_ctrl_eff", "yaw_ctrl_eff")
            if co[k].grade in ("A", "B", "C")
        ]
        if rot_grades:
            best_g = min(rot_grades, key=lambda g: ("A", "B", "C").index(g))
            out["servo_lag"] = Coefficient(
                float(fit.servo_lag_s), FW_UNITS["servo_lag"], best_g, "identified", None,
                "first-order control-surface actuator lag",
            )
    return out


def fw_results_block(co: Mapping[str, Coefficient]) -> dict[str, dict]:
    """Convert `FW_COEFFICIENTS` to the results.json `model` block format."""
    block: dict[str, dict] = {}
    for key, c in co.items():
        block[key] = {
            "value": c.value,
            "interval": None if c.interval is None else [c.interval[0], c.interval[1]],
            "unit": c.unit,
            "grade": None if c.grade == "n/a" else c.grade,
            "source": c.source,
            "note": c.note or None,
        }
    return block


# --- single-log analyzer ---------------------------------------------------------------------


def _drag_from_ctx(ctx: AnalysisContext) -> tuple[dict[str, float], str, str]:
    try:
        out = fw_drag.run(ctx)
    except Exception as exc:
        return {}, "none", f"fixed-wing drag polar failed: {exc}"
    score = out.measures.get("drag.fw.grade", 0.0)
    letters = ("none", "C", "B", "A")
    idx = int(round(score))
    letter = letters[idx] if 0 <= idx < len(letters) else "none"
    reason = ""
    if letter == "none":
        nf = next((f.detail for f in out.findings if f.id == "drag.fw.not_measured"), "")
        reason = nf or "unpowered glide polar not determined"
    return dict(out.measures), letter, reason


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    samples = fw_model_samples(ctx)
    fit = fit_fw_model([samples], ctx.vehicle_data)
    grades = grade_fw_fit(fit)
    drag_m, drag_g, drag_r = _drag_from_ctx(ctx)
    co = fw_coefficients(fit, grades, ctx.vehicle_data, drag_m, drag_g, drag_r)
    window: Span = (float(samples.t[0]), float(samples.t[-1]))

    out = AnalyzerOutput()
    panels = []
    refs: dict[str, list[str]] = {}
    for ch, title in (("x", "Roll acceleration [rad/s^2]"),
                      ("y", "Pitch acceleration [rad/s^2]"),
                      ("yaw", "Yaw acceleration [rad/s^2]")):
        if ch in fit.plot_measured and ch in fit.plot_t and len(fit.plot_measured[ch]) > 0:
            t_arr = fit.plot_t[ch]
            mk_key = f"model.fw.{ch}.measured"
            pk_key = f"model.fw.{ch}.predicted"
            mk_ref = f"derived:{mk_key}"
            pk_ref = f"derived:{pk_key}"
            out.derived[mk_key] = Signal(mk_ref, t_arr, fit.plot_measured[ch], "rad/s^2")
            out.derived[pk_key] = Signal(pk_ref, t_arr, fit.plot_predicted[ch], "rad/s^2")
            panels.append(PlotPanel(title, [mk_ref, pk_ref], ["measured", "predicted"]))
            refs[ch] = [mk_ref, pk_ref]
    plot_id = "model.fw.rates" if panels else None
    if panels:
        out.plots.append(PlotSpec(plot_id, "model", "Fixed-wing rotational model", panels, window))

    ch_map = {"roll": "x", "pitch": "y", "yaw": "yaw"}
    for name in ("roll", "pitch", "yaw"):
        af = fit.axes[name]
        c_eff = co[af.ctrl_key]
        c_dmp = co[af.damp_key]
        parts = []
        if c_eff.value is not None:
            parts.append(
                f"control effectiveness {c_eff.value:.4g} {c_eff.unit} (grade {c_eff.grade})"
            )
            out.measures[f"model.fw.{af.ctrl_key}"] = c_eff.value
        else:
            parts.append(f"control effectiveness not determined ({c_eff.note})")
        if c_dmp.value is not None:
            parts.append(f"rate damping {c_dmp.value:.4g} {c_dmp.unit} (grade {c_dmp.grade})")
            out.measures[f"model.fw.{af.damp_key}"] = c_dmp.value
        if af.alpha_key:
            c_a = co[af.alpha_key]
            if c_a.value is not None:
                parts.append(
                    f"pitch stability M_alpha {c_a.value:.4g} {c_a.unit} (grade {c_a.grade})"
                )
                out.measures["model.fw.pitch_alpha"] = c_a.value
        if af.method == "instruments" and af.first_stage_f is not None:
            r2_bits = f"R²_iv = {af.r2_iv:.2f}" if af.r2_iv is not None else f"R² = {af.r2:.2f}"
            if af.r2_rate is not None:
                r2_bits += f", R²_rate = {af.r2_rate:.2f}"
            parts.append(
                f"{r2_bits} (IV F={af.first_stage_f:.1f}; {samples.surface_map_note}; "
                f"wind: {samples.wind_source})"
            )
        else:
            note_tail = f"; {af.method_note}" if af.method_note else ""
            parts.append(
                f"R² = {af.r2:.2f} ({samples.surface_map_note}; wind: {samples.wind_source}"
                f"{note_tail})"
            )
        out.findings.append(Finding(
            f"model.fw.{name}", "model", "info", f"Fixed-wing {name} model",
            "; ".join(parts) + ".", c_eff.value, FW_UNITS[af.ctrl_key],
            None, None, window, refs.get(ch_map[name], []), plot_id,
            measures={f"model.fw.{af.ctrl_key}": 1.0} if c_eff.value is not None else {},
        ))

    for key in (
        "cy_beta", "cl_beta", "cn_beta", "cd_beta", "cl_q", "cl_de", "cm_0",
        "roll_yaw_rate", "roll_rudder", "yaw_roll_rate", "yaw_aileron",
    ):
        c_ext = co[key]
        if c_ext.value is not None:
            out.measures[f"model.fw.{key}"] = c_ext.value

    # Glide / drag polar summary in model findings
    ld = co["ld_max"]
    cd0 = co["cd0"]
    if ld.value is not None:
        detail = f"(L/D)_max = {ld.value:.2f}, V_bg = {co['v_bg'].value:.1f} m/s (grade {ld.grade})"
        if cd0.value is not None and co["induced_k"].value is not None:
            detail += f"; C_D0 = {cd0.value:.4f}, k = {co['induced_k'].value:.4f}"
        if co["cd_beta"].value is not None:
            detail += f", C_D_beta = {co['cd_beta'].value:.4f}"
        out.measures["model.fw.ld_max"] = ld.value
    else:
        detail = f"Glide polar not determined ({ld.note})."
    out.findings.append(Finding(
        "model.fw.drag_polar", "model", "info", "Fixed-wing drag polar model",
        detail, ld.value, "", None, None, window, [],
        measures={"model.fw.ld_max": 1.0} if ld.value is not None else {},
    ))

    out.model = fw_results_block(co)
    return out


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


FW_MEASURES = (
    _flight("model.fw.roll_ctrl_eff", "rad/s^2/Pa",
            "Fixed-wing roll control effectiveness L_da = S*b*C_lda / I_xx"),
    _flight("model.fw.roll_damp", "m/(Pa*s^2)",
            "Fixed-wing roll rate damping L_p = -S*b^2*C_lp / (2*I_xx)"),
    _flight("model.fw.pitch_ctrl_eff", "rad/s^2/Pa",
            "Fixed-wing pitch control effectiveness M_de = S*c*C_mde / I_yy"),
    _flight("model.fw.pitch_damp", "m/(Pa*s^2)",
            "Fixed-wing pitch rate damping M_q = -S*c^2*C_mq / (2*I_yy)"),
    _flight("model.fw.pitch_alpha", "rad/s^2/(Pa*rad)",
            "Fixed-wing static pitch stability M_alpha = S*c*C_malpha / I_yy"),
    _flight("model.fw.yaw_ctrl_eff", "rad/s^2/Pa",
            "Fixed-wing yaw control effectiveness N_dr = S*b*C_ndr / I_zz"),
    _flight("model.fw.yaw_damp", "m/(Pa*s^2)",
            "Fixed-wing yaw rate damping N_r = -S*b^2*C_nr / (2*I_zz)"),
    _flight("model.fw.ld_max", "", "Fixed-wing maximum lift-to-drag ratio in the model"),
    _flight("model.fw.cy_beta", "1/rad", "Fixed-wing side-force sideslip derivative C_Y_beta"),
    _flight("model.fw.cl_beta", "1/rad", "Fixed-wing dihedral effect C_l_beta"),
    _flight("model.fw.cn_beta", "1/rad", "Fixed-wing directional stability C_n_beta"),
    _flight("model.fw.cd_beta", "1/rad^2", "Fixed-wing sideslip drag factor C_D_beta"),
    _flight("model.fw.cl_q", "1/rad", "Fixed-wing pitch-rate lift derivative C_L_q"),
    _flight("model.fw.cl_de", "", "Fixed-wing elevator lift derivative C_L_de"),
    _flight("model.fw.cm_0", "", "Fixed-wing zero-alpha pitching moment C_m0"),
)

ANALYZER = Analyzer("fw_vehicle_model", "model", ("fixed_wing",), FW_CANONICALS, run, FW_MEASURES)
