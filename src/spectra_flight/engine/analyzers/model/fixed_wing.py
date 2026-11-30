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
from dataclasses import dataclass

import numpy as np
from scipy.signal import butter, sosfiltfilt

from ... import topic_map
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
MAX_ALPHA_ABS_RAD = math.radians(30.0)
MAX_ALPHA_VIF = 15.0  # refuse M_alpha if collinear with elevator / pitch rate
MIN_SAMPLES_AXIS = 40

FW_NOT_MODELLED = (
    "propwash over control surfaces",
    "nonlinear stall and post-stall aerodynamics",
    "sideslip and lateral cross-coupling (C_l_beta, C_n_beta, C_Y_beta)",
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
    "cl_0": "",
    "cl_alpha": "1/rad",
    "roll_ctrl_eff": "rad/s^2/Pa",
    "roll_damp": "m/(Pa*s^2)",
    "pitch_ctrl_eff": "rad/s^2/Pa",
    "pitch_damp": "m/(Pa*s^2)",
    "pitch_alpha": "rad/s^2/(Pa*rad)",
    "yaw_ctrl_eff": "rad/s^2/Pa",
    "yaw_damp": "m/(Pa*s^2)",
    "cl_da": "",
    "cl_p": "1/rad",
    "cm_de": "",
    "cm_q": "1/rad",
    "cm_alpha": "1/rad",
    "cn_dr": "",
    "cn_r": "1/rad",
    "mass": "kg",
    "inertia_xx": "kg m^2",
    "inertia_yy": "kg m^2",
    "inertia_zz": "kg m^2",
}

FW_CANONICALS = tuple(dict.fromkeys((
    *fw_drag.CANONICALS,
    *(f"servos.output{i}" for i in range(8)),
    *(f"rate.{axis}.measured" for axis in topic_map.AXES),
    *(f"angular_accel.{axis}" for axis in "xyz"),
    "specific_force.z",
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


@dataclass(frozen=True)
class FWModelSamples:
    """Resampled, contiguous fixed-wing flight samples for rotational & lift identification."""

    t: np.ndarray  # (n,) s
    stretch: np.ndarray  # (n,) int stretch id
    v_tas: np.ndarray  # (n,) m/s
    rho: np.ndarray  # (n,) kg/m^3
    qbar: np.ndarray  # (n,) Pa = 0.5 * rho * V^2
    rates: np.ndarray  # (n, 3) rad/s [p, q, r]
    ang_accel: np.ndarray  # (n, 3) rad/s^2 [pdot, qdot, rdot]
    surfaces: np.ndarray  # (n, 3) normalized [-1, 1] [aileron, elevator, rudder] (NaN if missing)
    alpha: np.ndarray | None  # (n,) rad inertial body-frame atan2(w_b, u_b), or None
    az_b: np.ndarray | None  # (n,) m/s^2 body-z specific force (negative in 1g upright), or None
    rate_hz: float
    v_ref: float  # median TAS [m/s]
    surface_map_note: str
    rho_source: str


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


@dataclass(frozen=True)
class FWLiftFit:
    cl_0: float | None
    cl_0_ci: tuple[float, float] | None
    cl_alpha: float | None
    cl_alpha_ci: tuple[float, float] | None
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


def _lowpass(y: np.ndarray, fs: float, cutoff: float = FILTER_CUTOFF_HZ) -> np.ndarray:
    if len(y) < 15 or fs <= 2.5 * cutoff:
        return y.copy()
    sos = butter(2, cutoff / (0.5 * fs), btype="low", output="sos")
    return sosfiltfilt(sos, y, axis=0)


def _quat_body_velocity(q: np.ndarray, v_ned: np.ndarray) -> np.ndarray:
    """Rotate NED velocity (n, 3) into body FRD using unit quaternion q (n, 4) [w, x, y, z]."""
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    # R_nb columns are body axes in NED; v_b = R_nb^T @ v_ned
    r00 = 1.0 - 2.0 * (y * y + z * z)
    r01 = 2.0 * (x * y - w * z)
    r02 = 2.0 * (x * z + w * y)
    r10 = 2.0 * (x * y + w * z)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r12 = 2.0 * (y * z - w * x)
    r20 = 2.0 * (x * z - w * y)
    r21 = 2.0 * (y * z + w * x)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    vn, ve, vd = v_ned[:, 0], v_ned[:, 1], v_ned[:, 2]
    ub = r00 * vn + r10 * ve + r20 * vd
    vb = r01 * vn + r11 * ve + r21 * vd
    wb = r02 * vn + r12 * ve + r22 * vd
    return np.column_stack([ub, vb, wb])


def _extract_surfaces(ctx: AnalysisContext, t: np.ndarray) -> tuple[np.ndarray, str]:
    """Extract normalized [aileron, elevator, rudder] on `t` using CA_SV_CS*_TYPE or slots 0..2."""
    avail: dict[int, np.ndarray] = {}
    for i in range(8):
        s = sig(ctx, f"servos.output{i}")
        if s is not None and len(s.t) >= 2 and np.isfinite(s.y).any():
            avail[i] = _interp_finite(t, s)
    if not avail:
        return np.full((len(t), 3), np.nan), "no actuator_servos channels"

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
        _CS_AILERON_L, _CS_AILERON_R, _CS_ELEVATOR, _CS_RUDDER,
        _CS_ELEVON_L, _CS_ELEVON_R, _CS_VTAIL_L, _CS_VTAIL_R,
    }
    nan_col = np.full(len(t), np.nan)
    if any(k in primary_types for k in by_type):
        ail = nan_col.copy()
        ele = nan_col.copy()
        rud = nan_col.copy()
        # Aileron: left/right aileron or elevon differential
        if _CS_AILERON_L in by_type and _CS_AILERON_R in by_type:
            ail = 0.5 * (avail[by_type[_CS_AILERON_L][0]] - avail[by_type[_CS_AILERON_R][0]])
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


def fw_model_samples(ctx: AnalysisContext, *, rate_hz: float = FIT_RATE_HZ) -> FWModelSamples:
    """Extract uniform-grid fixed-wing dynamics samples across valid in-air stretches."""
    spans = split_spans(air(ctx), ctx.log.dropouts)
    if not spans:
        raise NotApplicable("the log has no in-air time")

    tas_s = sig(ctx, "air.true_airspeed")
    ias_s = sig(ctx, "air.indicated_airspeed")
    if tas_s is None and ias_s is None:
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
    if all(s is not None and len(s.t) >= 20 for s in acc_sigs):
        ang_accel = np.column_stack([_interp_finite(t, s) for s in acc_sigs])  # type: ignore[arg-type]
    else:
        ang_accel = np.full_like(rates, np.nan)
        for sid in np.unique(stretch):
            m = stretch == sid
            if np.sum(m) >= 5 and np.all(np.isfinite(rates[m])):
                ang_accel[m] = np.gradient(rates[m], dt, axis=0)

    surfaces, surf_note = _extract_surfaces(ctx, t)
    if not np.any(np.isfinite(surfaces)):
        raise NotApplicable("the log has no actuator_servos control surface outputs")

    # Optional body-frame alpha = atan2(w_b, u_b) and specific_force.z
    alpha: np.ndarray | None = None
    att = stacked(ctx, [f"attitude.q{i}" for i in range(4)])
    vel = stacked(ctx, [f"velocity.{ax}" for ax in "xyz"])
    if att is not None and vel is not None and len(att[0]) >= 5 and len(vel[0]) >= 5:
        q_at = _quaternion_at(att[0], att[1], t)
        v_ned = np.column_stack([
            _interp_finite(t, sig(ctx, f"velocity.{ax}"))  # type: ignore[arg-type]
            for ax in "xyz"
        ])
        vb = _quat_body_velocity(q_at, v_ned)
        in_att = (t >= att[0][0]) & (t <= att[0][-1])
        ok_a = in_att & np.isfinite(vb[:, 0]) & np.isfinite(vb[:, 2]) & (vb[:, 0] > 5.0)
        a_arr = np.full(len(t), np.nan)
        a_arr[ok_a] = np.arctan2(vb[ok_a, 2], vb[ok_a, 0])
        a_arr[np.abs(a_arr) > MAX_ALPHA_ABS_RAD] = np.nan
        if np.sum(np.isfinite(a_arr)) >= MIN_SAMPLES_AXIS:
            alpha = a_arr

    az_s = sig(ctx, "specific_force.z")
    az_b: np.ndarray | None = None
    if az_s is not None and len(az_s.t) >= 20:
        az_arr = _interp_finite(t, az_s)
        if np.sum(np.isfinite(az_arr)) >= MIN_SAMPLES_AXIS:
            az_b = az_arr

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


def _filtered_axis_arrays(
    samples: FWModelSamples, ax_idx: int, use_alpha: bool
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray | None] | None:
    """Return filtered (t, y_acc, q_delta, q_rate_v, qbar, q_alpha) over non-saturated stretches."""
    surf = samples.surfaces[:, ax_idx]
    ok = np.isfinite(surf) & (np.abs(surf) < MAX_SERVO_ABS)
    if use_alpha:
        if samples.alpha is None:
            return None
        ok &= np.isfinite(samples.alpha)

    t_list, y_list, qd_list, qw_list, q_list, qa_list = [], [], [], [], [], []
    for sid in np.unique(samples.stretch):
        m = (samples.stretch == sid) & ok
        idx = np.flatnonzero(m)
        if len(idx) < 20:
            continue
        # Ensure contiguous sub-runs inside stretch
        gaps = np.flatnonzero(np.diff(idx) > 1) + 1
        splits = np.split(idx, gaps)
        for sub in splits:
            if len(sub) < 20:
                continue
            ts = samples.t[sub]
            if float(ts[-1] - ts[0]) < MIN_STRETCH_S:
                continue
            qbar = samples.qbar[sub]
            y = samples.ang_accel[sub, ax_idx]
            qd = qbar * surf[sub]
            qw = -qbar * (samples.rates[sub, ax_idx] / samples.v_tas[sub])
            cols = [y, qd, qw, qbar]
            if use_alpha and samples.alpha is not None:
                cols.append(qbar * samples.alpha[sub])
            mat = _lowpass(np.column_stack(cols), samples.rate_hz)
            keep = (ts >= ts[0] + EDGE_TRIM_S) & (ts <= ts[-1] - EDGE_TRIM_S)
            if np.sum(keep) < 10:
                continue
            t_list.append(ts[keep])
            y_list.append(mat[keep, 0])
            qd_list.append(mat[keep, 1])
            qw_list.append(mat[keep, 2])
            q_list.append(mat[keep, 3])
            if use_alpha:
                qa_list.append(mat[keep, 4])
    if not t_list:
        return None
    return (
        np.concatenate(t_list),
        np.concatenate(y_list),
        np.concatenate(qd_list),
        np.concatenate(qw_list),
        np.concatenate(q_list),
        np.concatenate(qa_list) if use_alpha else None,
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


def _fit_axis(
    flights: Sequence[FWModelSamples],
    axis: str,
    ax_idx: int,
    ctrl_key: str,
    damp_key: str,
    alpha_key: str | None = None,
) -> tuple[FWAxisFit, tuple[np.ndarray, np.ndarray, np.ndarray] | None]:
    """Fit one rotational axis jointly across `flights` with per-flight qbar trim columns."""
    want_alpha = alpha_key is not None and all(f.alpha is not None for f in flights)
    alpha_reason = ""
    if alpha_key is not None and not want_alpha:
        alpha_reason = "requires attitude and velocity (or angle-of-attack sensor)"

    def run_pass(use_alpha: bool):
        per_f = [(fi, _filtered_axis_arrays(f, ax_idx, use_alpha))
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
        q_all = np.concatenate([p[4] for _, p in valid_parts])
        qa_all = (
            np.concatenate([p[5] for _, p in valid_parts])  # type: ignore[misc]
            if use_alpha else None
        )

        # Per-flight qbar trim columns (only for flights with valid stretches on this axis)
        trim_cols = np.zeros((n_total, len(valid_parts)), dtype=np.float64)
        blk_parts = []
        offset = 0
        for col_i, (fi, p) in enumerate(valid_parts):
            m = len(p[0])
            trim_cols[offset:offset + m, col_i] = p[4]
            blk_parts.append(fi * 1_000_000 + np.floor(p[0] / BLOCK_S).astype(np.int64))
            offset += m
        blocks = np.concatenate(blk_parts)

        if use_alpha and qa_all is not None:
            X = np.column_stack([qd_all, qw_all, qa_all, trim_cols])
            n_phys = 3
        else:
            X = np.column_stack([qd_all, qw_all, trim_cols])
            n_phys = 2

        coef, *_ = np.linalg.lstsq(X, y_all, rcond=None)
        pred = X @ coef
        ss_res = float(np.sum((y_all - pred) ** 2))
        ss_tot = float(np.sum((y_all - np.mean(y_all)) ** 2))
        r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
        cis = _block_bootstrap(X, y_all, blocks, n_phys)
        # Map fitted trims back to original flight indices (NaN for skipped flights)
        trims_full = [math.nan] * len(flights)
        for col_i, (fi, _) in enumerate(valid_parts):
            trims_full[fi] = float(coef[n_phys + col_i])
        # First valid flight's curves for plotting (preferring flight 0 when present)
        m0 = len(valid_parts[0][1][0])
        plot_tuple = (
            (valid_parts[0][1][0], y_all[:m0], pred[:m0]) if valid_parts[0][0] == 0 else None
        )
        return (
            coef, r2, cis, n_total, qd_all, qw_all, q_all, qa_all,
            trim_cols, trims_full, plot_tuple,
        )

    # Check raw servo/rate/alpha excitation across flights
    surf_vals = np.concatenate([
        f.surfaces[np.isfinite(f.surfaces[:, ax_idx]), ax_idx] for f in flights
    ]) if any(np.any(np.isfinite(f.surfaces[:, ax_idx])) for f in flights) else np.zeros(0)
    servo_std = float(np.std(surf_vals)) if len(surf_vals) >= 10 else 0.0
    rate_std = float(np.std(np.concatenate([f.rates[:, ax_idx] for f in flights])))
    alpha_vals = (
        np.concatenate([f.alpha[np.isfinite(f.alpha)] for f in flights if f.alpha is not None])
        if want_alpha else np.zeros(0)
    )
    alpha_std = float(np.std(alpha_vals)) if len(alpha_vals) >= 10 else 0.0

    if servo_std < MIN_SERVO_STD:
        empty_fit = FWAxisFit(
            axis, ctrl_key, damp_key, alpha_key, math.nan, None, math.nan, None,
            None, None, [math.nan] * len(flights), 0.0, 0, servo_std, rate_std, alpha_std,
            False, alpha_reason or f"insufficient {axis} excitation",
            f"control surface excitation too low (std {servo_std:.3f} < {MIN_SERVO_STD})",
        )
        return empty_fit, None

    # Decide whether to include M_alpha
    use_alpha = False
    if want_alpha:
        if alpha_std < MIN_ALPHA_STD_RAD:
            alpha_reason = (f"angle-of-attack varied too little (std {math.degrees(alpha_std):.1f} "
                            f"deg < {math.degrees(MIN_ALPHA_STD_RAD):.1f} deg)")
        else:
            res_a = run_pass(True)
            if res_a is not None:
                _, _, _, _, qd_a, qw_a, _, qa_a, trim_a, _, _ = res_a
                assert qa_a is not None
                vif = _alpha_vif(qa_a, np.column_stack([qd_a, qw_a, trim_a]))
                if vif < MAX_ALPHA_VIF:
                    use_alpha = True
                    res = res_a
                else:
                    alpha_reason = (f"angle-of-attack is collinear with elevator/rate "
                                    f"(VIF {vif:.1f} >= {MAX_ALPHA_VIF:g})")
            else:
                alpha_reason = "too few valid samples with angle-of-attack"

    if not use_alpha:
        res = run_pass(False)

    if res is None:
        empty_fit = FWAxisFit(
            axis, ctrl_key, damp_key, alpha_key, math.nan, None, math.nan, None,
            None, None, [math.nan] * len(flights), 0.0, 0, servo_std, rate_std, alpha_std,
            False, alpha_reason, "too few valid non-saturated samples on this axis",
        )
        return empty_fit, None

    coef, r2, cis, n_total, *_rest, trims, plot_tuple = res
    ctrl_val = float(coef[0])
    damp_val = float(coef[1])
    if use_alpha:
        alpha_val: float | None = float(coef[2])
        alpha_ci = cis[2]
    else:
        alpha_val = None
        alpha_ci = None

    return FWAxisFit(
        axis=axis, ctrl_key=ctrl_key, damp_key=damp_key, alpha_key=alpha_key,
        ctrl_val=ctrl_val, ctrl_ci=cis[0], damp_val=damp_val, damp_ci=cis[1],
        alpha_val=alpha_val, alpha_ci=alpha_ci, trims_per_pa=trims,
        r2=r2, n_samples=n_total, servo_std=servo_std, rate_std=rate_std,
        alpha_std=alpha_std, alpha_used=use_alpha, alpha_reason=alpha_reason, skip_reason="",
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

    cl_parts, a_parts, blk_parts = [], [], []
    mass, area = float(data.mass_kg), float(data.wing_area_m2)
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

    X = np.column_stack([np.ones_like(a_all), a_all])
    coef, *_ = np.linalg.lstsq(X, cl_all, rcond=None)
    pred = X @ coef
    ss_res = float(np.sum((cl_all - pred) ** 2))
    ss_tot = float(np.sum((cl_all - np.mean(cl_all)) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
    cis = _block_bootstrap(X, cl_all, blocks, 2)
    cl_0, cl_alpha = float(coef[0]), float(coef[1])
    if cl_alpha <= 0.5:
        return FWLiftFit(None, None, None, None, r2, len(cl_all),
                         f"non-physical lift slope ({cl_alpha:.2f} 1/rad; wind or low excitation)")
    return FWLiftFit(cl_0, cis[0], cl_alpha, cis[1], r2, len(cl_all), "")


def fit_fw_model(flights: Sequence[FWModelSamples], data: VehicleData | None = None) -> FWModelFit:
    """Fit fixed-wing rotational dynamics and (optionally) lift curve jointly across `flights`."""
    if not flights:
        raise ValueError("no fixed-wing flights to fit")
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
        af, plot_tuple = _fit_axis(flights, name, idx, ck, dk, ak)
        axes[name] = af
        if plot_tuple is not None:
            pt, pm, pp = plot_tuple
            ch = ch_map[name]
            plot_t[ch] = pt
            plot_meas[ch] = pm
            plot_pred[ch] = pp

    v_refs = [float(f.v_ref) for f in flights]
    trims_rad_s2: list[list[float | None]] = []
    for fi, v_ref in enumerate(v_refs):
        q_ref = 0.5 * RHO_SEA_LEVEL * (v_ref ** 2)
        row: list[float | None] = []
        for name in ("roll", "pitch", "yaw"):
            tp = axes[name].trims_per_pa[fi]
            row.append(float(tp * q_ref) if math.isfinite(tp) else None)
        trims_rad_s2.append(row)

    lift = _fit_lift(flights, data)
    return FWModelFit(
        axes=axes, lift=lift, v_refs=v_refs, trims_rad_s2=trims_rad_s2,
        plot_t=plot_t, plot_measured=plot_meas, plot_predicted=plot_pred,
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


def grade_fw_fit(fit: FWModelFit) -> dict[str, FWGrade]:
    out: dict[str, FWGrade] = {}
    for name, af in fit.axes.items():
        if af.skip_reason:
            out[af.ctrl_key] = FWGrade("none", f"{af.skip_reason}; fly {name} doublets in cruise")
            out[af.damp_key] = FWGrade("none", f"{af.skip_reason}; fly {name} doublets in cruise")
            if af.alpha_key:
                out[af.alpha_key] = FWGrade("none", af.alpha_reason or af.skip_reason)
            continue
        out[af.ctrl_key] = _grade_term(af.ctrl_val, af.ctrl_ci, af.r2, label=af.ctrl_key)
        out[af.damp_key] = _grade_term(
            af.damp_val, af.damp_ci, af.r2, require_positive=True, label=af.damp_key
        )
        if af.alpha_key:
            if af.alpha_used:
                out[af.alpha_key] = _grade_term(
                    af.alpha_val, af.alpha_ci, af.r2, label=af.alpha_key
                )
            else:
                out[af.alpha_key] = FWGrade(
                    "none",
                    af.alpha_reason or "needs angle-of-attack excitation across speeds",
                )
    lf = fit.lift
    if lf.cl_alpha is not None and lf.cl_0 is not None:
        out["cl_alpha"] = _grade_term(lf.cl_alpha, lf.cl_alpha_ci, lf.r2,
                                      require_positive=True, label="cl_alpha")
        out["cl_0"] = _grade_term(lf.cl_0, lf.cl_0_ci, lf.r2, label="cl_0")
    else:
        reason = lf.reason or "not determined"
        out["cl_alpha"] = FWGrade("none", reason)
        out["cl_0"] = FWGrade("none", reason)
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

    v_ref_used = float(v_ref) if (v_ref is not None and v_ref > 0) else float(samples.v_ref)
    q_ref = 0.5 * RHO_SEA_LEVEL * (v_ref_used ** 2)

    axis_specs = (
        ("x", 0, "roll_ctrl_eff", "roll_damp", None),
        ("y", 1, "pitch_ctrl_eff", "pitch_damp", "pitch_alpha"),
        ("yaw", 2, "yaw_ctrl_eff", "yaw_damp", None),
    )

    # Filter the full sample array stretch-by-stretch so all channels share one time grid `t`
    t_parts, st_parts = [], []
    meas_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}
    pred_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}
    drv_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}
    dmp_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}
    rat_parts: dict[str, list[np.ndarray]] = {ch: [] for ch, *_ in axis_specs}

    active_channels: set[str] = set()
    for ch, ax_i, ck, _, ak in axis_specs:
        cv = values.get(ck)
        if cv is None or not math.isfinite(float(cv)):
            continue
        if not np.any(np.isfinite(samples.surfaces[:, ax_i])):
            continue
        if ak:
            av = values.get(ak)
            if av is not None and math.isfinite(float(av)) and samples.alpha is None:
                # Model has M_alpha, log lacks alpha: still predict pitch without alpha term
                pass
        active_channels.add(ch)

    if not active_channels:
        raise ValueError("the model has no rotational control effectiveness")

    for sid in np.unique(samples.stretch):
        idx_s = np.flatnonzero(samples.stretch == sid)
        if len(idx_s) < 20:
            continue
        # Keep only sub-runs where all active channels' required signals are finite
        valid_run = np.ones(len(idx_s), dtype=bool)
        for ch, ax_i, _, _, ak in axis_specs:
            if ch not in active_channels:
                continue
            valid_run &= np.isfinite(samples.surfaces[idx_s, ax_i])
            if ak:
                av = values.get(ak)
                if av is not None and math.isfinite(float(av)) and samples.alpha is not None:
                    valid_run &= np.isfinite(samples.alpha[idx_s])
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

            for ch, ax_i, ck, dk, ak in axis_specs:
                if ch not in active_channels:
                    continue
                ctrl_c = float(values[ck])  # type: ignore[arg-type]
                dv_raw = values.get(dk)
                damp_c = (
                    float(dv_raw)
                    if (dv_raw is not None and math.isfinite(float(dv_raw)))
                    else 0.0
                )
                av_raw = values.get(ak) if ak else None
                has_alpha = (
                    av_raw is not None
                    and math.isfinite(float(av_raw))
                    and samples.alpha is not None
                )
                alpha_c = float(av_raw) if has_alpha else 0.0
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
                if alpha_c != 0.0 and samples.alpha is not None:
                    drive_raw = drive_raw + qbar * alpha_c * samples.alpha[sub_idx]
                damp_rate_raw = np.maximum(0.0, qbar * damp_c / v)
                acc_p_raw = drive_raw - damp_rate_raw * rate

                mat = _lowpass(
                    np.column_stack([acc_m, acc_p_raw, drive_raw, damp_rate_raw, rate]),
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

    # 2. Lift curve
    lf = fit.lift
    for key, val, ci in (("cl_0", lf.cl_0, lf.cl_0_ci), ("cl_alpha", lf.cl_alpha, lf.cl_alpha_ci)):
        g = grades[key]
        if g.grade in ("A", "B", "C") and val is not None:
            co[key] = Coefficient(float(val), FW_UNITS[key], g.grade, "identified", ci,
                                  "from body-z specific force vs inertial body-frame alpha")
        else:
            co[key] = _not_det(key, g.note or lf.reason or "not determined")

    # 3. Dynamic-pressure-scaled rotational derivatives
    for name in ("roll", "pitch", "yaw"):
        af = fit.axes[name]
        for key, val, ci in (
            (af.ctrl_key, af.ctrl_val, af.ctrl_ci),
            (af.damp_key, af.damp_val, af.damp_ci),
        ):
            g = grades[key]
            if g.grade in ("A", "B", "C") and math.isfinite(val):
                co[key] = Coefficient(float(val), FW_UNITS[key], g.grade, "identified", ci)
            else:
                co[key] = _not_det(key, g.note or "not determined")
        if af.alpha_key:
            g = grades[af.alpha_key]
            if g.grade in ("A", "B", "C") and af.alpha_val is not None:
                co[af.alpha_key] = Coefficient(
                    float(af.alpha_val), FW_UNITS[af.alpha_key], g.grade, "identified",
                    af.alpha_ci, "using inertial body-frame alpha = atan2(w_b, u_b)",
                )
            else:
                co[af.alpha_key] = _not_det(
                    af.alpha_key, g.note or af.alpha_reason or "not determined"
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

    derive_dimless("cl_da", "roll_ctrl_eff", "inertia_xx",
                   lambda v, ixx, s, b, _c: v * ixx / (s * b),
                   "inertia_kg_m2, wing.area_m2, and wing.span_m")
    derive_dimless("cl_p", "roll_damp", "inertia_xx",
                   lambda v, ixx, s, b, _c: -2.0 * v * ixx / (s * b * b),
                   "inertia_kg_m2, wing.area_m2, and wing.span_m")
    derive_dimless("cm_de", "pitch_ctrl_eff", "inertia_yy",
                   lambda v, iyy, s, _b, c: v * iyy / (s * c),
                   "inertia_kg_m2, wing.area_m2, and wing.span_m")
    derive_dimless("cm_q", "pitch_damp", "inertia_yy",
                   lambda v, iyy, s, _b, c: -2.0 * v * iyy / (s * c * c),
                   "inertia_kg_m2, wing.area_m2, and wing.span_m")
    derive_dimless("cm_alpha", "pitch_alpha", "inertia_yy",
                   lambda v, iyy, s, _b, c: v * iyy / (s * c),
                   "inertia_kg_m2, wing.area_m2, and wing.span_m")
    derive_dimless("cn_dr", "yaw_ctrl_eff", "inertia_zz",
                   lambda v, izz, s, b, _c: v * izz / (s * b),
                   "inertia_kg_m2, wing.area_m2, and wing.span_m")
    derive_dimless("cn_r", "yaw_damp", "inertia_zz",
                   lambda v, izz, s, b, _c: -2.0 * v * izz / (s * b * b),
                   "inertia_kg_m2, wing.area_m2, and wing.span_m")

    return {k: co[k] for k in FW_COEFFICIENTS}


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
        parts.append(f"R² = {af.r2:.2f} ({samples.surface_map_note})")
        out.findings.append(Finding(
            f"model.fw.{name}", "model", "info", f"Fixed-wing {name} model",
            "; ".join(parts) + ".", c_eff.value, FW_UNITS[af.ctrl_key],
            None, None, window, refs.get(ch_map[name], []), plot_id,
            measures={f"model.fw.{af.ctrl_key}": 1.0} if c_eff.value is not None else {},
        ))

    # Glide / drag polar summary in model findings
    ld = co["ld_max"]
    cd0 = co["cd0"]
    if ld.value is not None:
        detail = f"(L/D)_max = {ld.value:.2f}, V_bg = {co['v_bg'].value:.1f} m/s (grade {ld.grade})"
        if cd0.value is not None and co["induced_k"].value is not None:
            detail += f"; C_D0 = {cd0.value:.4f}, k = {co['induced_k'].value:.4f}"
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
)

ANALYZER = Analyzer("fw_vehicle_model", "model", ("fixed_wing",), FW_CANONICALS, run, FW_MEASURES)
