"""Model-vs-flight crash residual and per-rotor failure counterfactuals (`--model`).

Unlike identification (`model/samples.py:model_samples`), crash samples intentionally keep
saturated motors, span ends, and low altitude so the failure itself is never trimmed out,
while reusing `esc_command`, `rotor_geometry`, and `fit.predict()` without duplicating physics.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field

import numpy as np

from ... import topic_map
from ...rotors import GeometryError, RotorGeometry, rotor_geometry
from ...signals import Signal, parse_ref
from .._common import air, sig
from ..base import AnalysisContext
from ..drag.samples import _dcm, _quaternion_at, stacked
from ..model.fit import KEYS, Prediction, predict
from ..model.samples import (
    MAX_ROTORS,
    MIN_DYNAMIC_RATE_HZ,
    ModelSamples,
    _cutoff,
    _finite,
    _gap_s,
    _gaps,
    _rate_hz,
    esc_command,
)

PRE_BASE_S = 10.0  # baseline window length before onset
PRE_GUARD_S = 0.5  # stay this far before onset for clean baseline RMS & trim
POST_WIN_S = 1.5  # evaluate counterfactuals over [t_onset, min(t_event + POST_WIN_S, end)]

# Honesty guard: refuse counterfactual attribution if the intact model fails on pre-onset flight.
_MAX_BASE_ROT_RMS = 8.0  # rad/s^2
_MAX_BASE_Z_RMS = 3.5  # m/s^2
_FLOOR_ROT = 0.5  # rad/s^2 normalization floor so near-zero sim noise doesn't inflate ratios
_FLOOR_Z = 0.5  # m/s^2

# Counterfactual thresholds
_MIN_DIVERGENCE_RATIO = 2.0  # post/pre normalized residual ratio required to test counterfactuals
_MIN_REDUCTION = 0.50  # removing a rotor must cut post-onset residual energy by >= 50 %
_SEPARATION_MARGIN = 0.15  # best rotor must beat runner-up by >= 15 percentage points

# Model-divergence onset trigger thresholds (for flights with no other crash trigger)
_DIV_RATIO = 4.0
_DIV_MIN_ROT = 5.0  # rad/s^2
_DIV_MIN_Z = 4.0  # m/s^2
_DIV_SUSTAIN_S = 0.3
_DIV_SETTLE_S = 0.6  # ignore zero-phase filter & motor-lag startup/tail transient per stretch
_DIV_MIN_ALT_M = 1.0  # exclude takeoff/touchdown ground contact from standalone model_divergence

_AXES = ("roll", "pitch", "yaw")
_CHANNELS = ("x", "y", "yaw", "z")
_CH_UNIT = {"x": "rad/s^2", "y": "rad/s^2", "yaw": "rad/s^2", "z": "m/s^2"}


@dataclass(frozen=True)
class ModelGap:
    checked: bool
    baseline_ok: bool
    residual_ratio: float | None = None
    best_rotor: int | None = None  # 1-based rotor number when uniquely identified
    candidate_rotors: tuple[int, ...] = ()  # 1-based rotor numbers within separation margin
    fault_factor: float | None = None  # 0.0 (complete loss) or 0.5 (partial)
    t_fail: float | None = None
    residual_reduction: float | None = None  # fraction in [0, 1]
    note: str = ""
    derived: dict[str, Signal] = field(default_factory=dict)


def _model_values(ctx: AnalysisContext) -> dict[str, float]:
    """Extract KEYS from `ctx.model` with validation-consistent defaults for missing minor terms."""
    assert ctx.model is not None
    out: dict[str, float] = {}
    for key in KEYS:
        entry = ctx.model.coefficients.get(key)
        val = None if entry is None else entry.value
        out[key] = float(val) if val is not None and math.isfinite(val) else math.nan
    for key in ("damp_x", "damp_y", "damp_z", "mu_z"):
        if not math.isfinite(out[key]):
            out[key] = 0.0
    if not (math.isfinite(out["tau_d"]) and math.isfinite(out["tau_m"])):
        lag = out["lag_total"]
        out["tau_d"], out["tau_m"] = 0.0, (lag if math.isfinite(lag) else 0.0)
    return out


def crash_samples(
    ctx: AnalysisContext, t0: float, t1: float
) -> tuple[ModelSamples, RotorGeometry] | None:
    """Build unfiltered `ModelSamples` across `[t0, t1]` (intersected with in-air spans),
    preserving saturated motors, low altitude, and span ends."""
    log = ctx.log
    try:
        geometry = rotor_geometry(log.params, ctx.vehicle_data)
    except GeometryError:
        if ctx.model is None or not isinstance(ctx.model.geometry, dict):
            return None
        raw = ctx.model.geometry
        rotors = raw.get("rotors", ())
        if not rotors:
            return None
        geometry = RotorGeometry(
            x=np.array([float(r["x"]) for r in rotors], dtype=np.float64),
            y=np.array([float(r["y"]) for r in rotors], dtype=np.float64),
            spin=np.array([float(r["spin"]) for r in rotors], dtype=np.float64),
            source=str(raw.get("source", "model_file")),
        )
    else:
        # Reject upfront if the supplied model is for a different rotor count.
        if ctx.model is not None and isinstance(ctx.model.geometry, dict):
            m_rotors = ctx.model.geometry.get("rotors", ())
            if m_rotors and len(m_rotors) != geometry.count:
                return None
    n_rotors = geometry.count
    if n_rotors > MAX_ROTORS:
        return None

    ref = topic_map.resolve(log, "motors.output0")
    if ref is None or parse_ref(ref)[1] != "actuator_motors":
        return None
    motors = [topic_map.get(log, f"motors.output{i}") for i in range(n_rotors)]
    if any(m is None for m in motors):
        return None
    tm = np.asarray(motors[0].t, dtype=np.float64)
    if len(tm) < 2:
        return None
    thr_mdl_fac = float(log.params.get("THR_MDL_FAC", 0.0))
    um = esc_command(
        np.stack([np.asarray(m.y, dtype=np.float64) for m in motors], axis=1), thr_mdl_fac
    )

    rate_stack = stacked(
        ctx, [f"rate.{a}.measured" for a in _AXES] + [f"angular_accel.{a}" for a in "xyz"]
    )
    force_s = sig(ctx, "specific_force.z")
    if rate_stack is None or force_s is None:
        return None
    t_av, values = rate_stack
    tf, yf = _finite(force_s)
    if len(tf) == 0:
        return None

    spans = air(ctx)
    if not spans:
        return None
    in_win = np.zeros(len(t_av), dtype=bool)
    span_id = np.full(len(t_av), -1)
    for k, (a, b) in enumerate(spans):
        lo, hi = max(a, t0), min(b, t1)
        if hi > lo:
            m = (t_av >= lo) & (t_av <= hi)
            in_win |= m
            span_id[m] = k

    u = np.stack([np.interp(t_av, tm, um[:, i]) for i in range(n_rotors)], axis=1)
    keep = in_win & (t_av >= tm[0]) & (t_av <= tm[-1]) & np.isfinite(u).all(axis=1)
    for a, b in _gaps(tm):
        keep &= ~((t_av > a) & (t_av < b))
    if np.sum(keep) < 20:
        return None

    index = np.flatnonzero(keep)
    t = t_av[index]
    span_kept = span_id[index]
    new = np.concatenate([[True], (np.diff(index) > 1) | (np.diff(t) > _gap_s(t_av))
                          | (span_kept[1:] != span_kept[:-1])])
    stretch = np.cumsum(new) - 1
    f_z = np.interp(t, tf, yf)

    # Body air velocity (fall back to 0 if attitude/velocity missing during crash)
    v_body = np.zeros((len(t), 3))
    att = stacked(ctx, [f"attitude.q{i}" for i in range(4)])
    vel = stacked(ctx, [f"velocity.{a}" for a in "xyz"])
    if att is not None and vel is not None:
        v = np.stack([np.interp(t, vel[0], vel[1][:, i]) for i in range(3)], axis=1)
        q = _quaternion_at(att[0], att[1], t)
        dcm = _dcm(q)
        v_body = np.einsum("nji,nj->ni", dcm, v)

    voltage = None
    batt = sig(ctx, "battery.voltage")
    if batt is not None:
        tb, yb = _finite(batt)
        if len(tb) > 1:
            voltage = np.interp(t, tb, yb)

    rate_hz = _rate_hz(t_av)
    motor_rate_hz = _rate_hz(tm)
    samples = ModelSamples(
        t=t, u=u[index], w=values[index, :3], wdot=values[index, 3:6], f_z=f_z,
        w_z=v_body[:, 2], v_xy=v_body[:, :2],
        voltage=voltage, stretch=stretch, rate_hz=rate_hz, motor_rate_hz=motor_rate_hz,
        dynamic=(rate_hz >= MIN_DYNAMIC_RATE_HZ and motor_rate_hz >= MIN_DYNAMIC_RATE_HZ),
        dgyro_cutoff_hz=_cutoff(log.params, "IMU_DGYRO_CUTOFF"),
        accel_cutoff_hz=_cutoff(log.params, "IMU_ACCEL_CUTOFF"),
        w_z_source="ground velocity", thr_mdl_fac=thr_mdl_fac, hover_thrust=None, w_sp=None,
    )
    return samples, geometry


def _channel_rms(pred: Prediction, mask: np.ndarray) -> dict[str, float]:
    out: dict[str, float] = {}
    for ch in _CHANNELS:
        if ch in pred.measured and ch in pred.predicted:
            diff = pred.measured[ch][mask] - pred.predicted[ch][mask]
            ok = np.isfinite(diff)
            if np.any(ok):
                out[ch] = float(np.sqrt(np.mean(diff[ok] ** 2)))
    return out


def _norm_energy(pred: Prediction, mask: np.ndarray, scale: dict[str, float]) -> float:
    total = 0.0
    count = 0
    for ch, s in scale.items():
        if ch in pred.measured and ch in pred.predicted:
            diff = pred.measured[ch][mask] - pred.predicted[ch][mask]
            ok = np.isfinite(diff)
            if np.any(ok):
                total += float(np.mean((diff[ok] / s) ** 2))
                count += 1
    return total if count > 0 else math.nan


def detect_model_divergence(ctx: AnalysisContext) -> tuple[float, str] | None:
    """Scan an in-air flight with `ctx.model` to detect a sudden sustained model divergence."""
    if ctx.model is None or ctx.vehicle.vehicle_class != "multicopter":
        return None
    spans = air(ctx)
    if not spans:
        return None
    built = crash_samples(ctx, spans[0][0], spans[-1][1])
    if built is None:
        return None
    samples, geom = built
    if len(samples.t) < 60 or samples.t[-1] - samples.t[0] < 4.0:
        return None
    values = _model_values(ctx)
    try:
        p0 = predict(samples, geom, values)
    except ValueError:
        return None
    if len(p0.t) < 60:
        return None

    # Ignore filter/lag startup & tail transients at the edges of every contiguous stretch, and
    # exclude takeoff/touchdown ground contact (< _DIV_MIN_ALT_M) where skid normal forces and
    # ground effect naturally violate the free-air rigid-body model.
    interior = np.zeros(len(p0.t), dtype=bool)
    for sid in np.unique(p0.stretch):
        idx = np.flatnonzero(p0.stretch == sid)
        if len(idx) == 0:
            continue
        t_a, t_b = p0.t[idx[0]] + _DIV_SETTLE_S, p0.t[idx[-1]] - _DIV_SETTLE_S
        interior[idx] = (p0.t[idx] >= t_a) & (p0.t[idx] <= t_b)
    pos_z = sig(ctx, "position.z")
    if pos_z is not None:
        tz, yz = _finite(pos_z)
        if len(tz) >= 2:
            takeoff = ctx.segments.in_air[0].t0 if ctx.segments.in_air else spans[0][0]
            z0 = float(np.interp(takeoff, tz, yz))
            zp = np.interp(p0.t, tz, yz)
            # Use height above takeoff when the log climbs from ground; fall back to -z for
            # synthetic constant-altitude logs where z never starts at ground level.
            alt = -(zp - z0) if (abs(z0) < 2.0 or float(np.ptp(yz)) > 1.0) else -zp
            interior &= alt >= _DIV_MIN_ALT_M
    if np.sum(interior) < 20:
        return None

    # Estimate trim and baseline RMS from the early interior window (first 2..10 s, capped at
    # 20 % of interior flight duration). Using the early flight avoids whole-flight median
    # corruption when an early crash leaves a long crashed tail.
    t_int0 = float(p0.t[interior][0])
    t_int1 = float(p0.t[interior][-1])
    base_dur = min(10.0, max(2.0, 0.20 * (t_int1 - t_int0)))
    base_end = t_int0 + base_dur
    base_mask = interior & (p0.t <= base_end)
    if np.sum(base_mask) < 20:
        int_idx = np.flatnonzero(interior)
        base_mask = np.zeros(len(p0.t), dtype=bool)
        base_mask[int_idx[:max(20, len(int_idx) // 5)]] = True
        base_end = float(p0.t[base_mask][-1])

    trim = np.zeros(3)
    for i, ch in enumerate(("x", "y", "yaw")):
        if ch in p0.measured and ch in p0.predicted:
            trim[i] = float(np.nanmedian(p0.measured[ch][base_mask] - p0.predicted[ch][base_mask]))
    try:
        pred = predict(samples, geom, values, trim=trim)
    except ValueError:
        return None

    # Rolling 0.3 s RMS divergence check on interior samples
    dt = float(np.median(np.diff(pred.t)))
    win_n = max(5, int(round(_DIV_SUSTAIN_S / max(dt, 1e-4))))
    if len(pred.t) <= win_n + 5:
        return None
    roll_ok = np.convolve(interior.astype(np.int32), np.ones(win_n, dtype=np.int32), mode="valid")
    roll_interior = roll_ok == win_n
    if not np.any(roll_interior):
        return None
    roll_base = roll_interior & (pred.t[:len(roll_interior)] <= base_end)

    kernel = np.ones(win_n) / win_n
    roll_by_ch: dict[str, np.ndarray] = {}
    base_rms: dict[str, float] = {}
    for ch in _CHANNELS:
        if ch not in pred.measured or ch not in pred.predicted:
            continue
        sq = (pred.measured[ch] - pred.predicted[ch]) ** 2
        sq = np.where(np.isfinite(sq), sq, 0.0)
        roll = np.sqrt(np.convolve(sq, kernel, mode="valid"))
        roll_by_ch[ch] = roll
        base_rms[ch] = (
            float(np.median(roll[roll_base])) if np.any(roll_base)
            else float(np.percentile(roll[roll_interior], 25))
        )
    if not base_rms:
        return None
    # Check honesty guard on robust baseline
    for ch in ("x", "y", "yaw"):
        if ch in base_rms and base_rms[ch] > _MAX_BASE_ROT_RMS:
            return None
    if "z" in base_rms and base_rms["z"] > _MAX_BASE_Z_RMS:
        return None

    earliest: tuple[float, str] | None = None
    for ch, b_rms in base_rms.items():
        floor = _FLOOR_Z if ch == "z" else _FLOOR_ROT
        abs_min = _DIV_MIN_Z if ch == "z" else _DIV_MIN_ROT
        thresh = max(_DIV_RATIO * max(b_rms, floor), abs_min)
        roll = roll_by_ch[ch]
        hits = np.flatnonzero(roll_interior & (roll > thresh))
        if len(hits):
            t_hit = float(pred.t[hits[0]])
            peak = float(np.max(roll[hits]))
            msg = (f"Model residual on {ch} jumped to {peak:.1f} {_CH_UNIT[ch]} "
                   f"(baseline {b_rms:.2f} {_CH_UNIT[ch]})")
            if earliest is None or t_hit < earliest[0]:
                earliest = (t_hit, msg)
    return earliest


def analyze_model_gap(ctx: AnalysisContext, t_onset: float, t_event: float) -> ModelGap:
    """Run intact model prediction and per-rotor failure counterfactuals across onset."""
    if ctx.model is None or ctx.vehicle.vehicle_class != "multicopter":
        return ModelGap(checked=False, baseline_ok=False, note="no model file supplied")

    spans = air(ctx)
    if not spans:
        return ModelGap(checked=False, baseline_ok=False, note="no in-air flight spans")

    t_lo = max(spans[0][0], t_onset - PRE_BASE_S - 2.0)
    t_hi = min(spans[-1][1], max(t_event, t_onset) + POST_WIN_S + 0.5)
    built = crash_samples(ctx, t_lo, t_hi)
    if built is None:
        return ModelGap(checked=True, baseline_ok=False,
                        note="insufficient motor/IMU samples for model residual check")
    samples, geom = built
    values = _model_values(ctx)
    try:
        p0 = predict(samples, geom, values)
    except ValueError as exc:
        return ModelGap(checked=True, baseline_ok=False, note=f"model prediction failed: {exc}")

    pre_mask = (p0.t >= t_onset - PRE_BASE_S) & (p0.t <= t_onset - PRE_GUARD_S)
    post_mask = (p0.t >= t_onset) & (p0.t <= max(t_event, t_onset) + POST_WIN_S)
    if np.sum(pre_mask) < 20 or np.sum(post_mask) < 10:
        return ModelGap(checked=True, baseline_ok=False,
                        note="too few pre-onset or post-onset samples for model residual check")

    # Estimate per-flight rotational trims on the clean pre-onset baseline
    trim = np.zeros(3)
    for i, ch in enumerate(("x", "y", "yaw")):
        if ch in p0.measured and ch in p0.predicted:
            trim[i] = float(np.nanmedian(p0.measured[ch][pre_mask] - p0.predicted[ch][pre_mask]))
    intact = predict(samples, geom, values, trim=trim)

    base_rms = _channel_rms(intact, pre_mask)
    if not base_rms:
        return ModelGap(checked=True, baseline_ok=False,
                        note="model has no matching channels for this flight")
    bad_axes = [
        f"{ch} ({r:.1f})" for ch, r in base_rms.items()
        if (ch == "z" and r > _MAX_BASE_Z_RMS) or (ch != "z" and r > _MAX_BASE_ROT_RMS)
    ]
    if bad_axes:
        return ModelGap(
            checked=True, baseline_ok=False,
            note="Inconclusive: the supplied model does not match the pre-incident flight "
            f"(baseline RMS: {', '.join(bad_axes)}).",
        )

    scale = {ch: max(r, _FLOOR_Z if ch == "z" else _FLOOR_ROT) for ch, r in base_rms.items()}
    e_intact = _norm_energy(intact, post_mask, scale)
    if not math.isfinite(e_intact) or e_intact <= 0.0:
        return ModelGap(checked=True, baseline_ok=True, residual_ratio=0.0,
                        note="No post-onset model residual observed.")
    ratio = math.sqrt(e_intact / len(scale))

    derived: dict[str, Signal] = {}
    for ch in scale:
        derived[f"crash.model.{ch}.measured"] = Signal(
            f"derived:crash.model.{ch}.measured", intact.t, intact.measured[ch], _CH_UNIT[ch]
        )
        derived[f"crash.model.{ch}.intact"] = Signal(
            f"derived:crash.model.{ch}.intact", intact.t, intact.predicted[ch], _CH_UNIT[ch]
        )

    if ratio < _MIN_DIVERGENCE_RATIO:
        return ModelGap(
            checked=True, baseline_ok=True, residual_ratio=ratio,
            note=f"Intact model stayed consistent across onset (ratio {ratio:.2f}x).",
            derived=derived,
        )

    # Search per-rotor counterfactuals (complete 0.0 and partial 0.5 thrust loss)
    grid_t = np.arange(max(samples.t[0] + 0.5, t_onset - 0.4),
                       min(samples.t[-1] - 0.1, t_onset + 0.45), 0.1)
    if len(grid_t) == 0:
        grid_t = np.array([t_onset])

    best_per_rotor: list[tuple[float, int, float, float, Prediction]] = []
    for k in range(geom.count):
        best_k: tuple[float, float, float, Prediction] | None = None
        for alpha in (0.0, 0.5):
            for t_fail in grid_t:
                u_cf = samples.u.copy()
                u_cf[samples.t >= t_fail, k] *= alpha
                s_cf = dataclasses.replace(samples, u=u_cf)
                cf_pred = predict(s_cf, geom, values, trim=trim)
                e_cf = _norm_energy(cf_pred, post_mask, scale)
                if math.isfinite(e_cf) and (best_k is None or e_cf < best_k[0]):
                    best_k = (e_cf, alpha, float(t_fail), cf_pred)
        if best_k is not None:
            e_cf, alpha, t_fail, cf_pred = best_k
            red = 1.0 - e_cf / e_intact
            best_per_rotor.append((red, k + 1, alpha, t_fail, cf_pred))

    if not best_per_rotor:
        return ModelGap(
            checked=True, baseline_ok=True, residual_ratio=ratio,
            note=f"Model residual jumped {ratio:.1f}x at onset; no counterfactual improved it.",
            derived=derived,
        )

    best_per_rotor.sort(key=lambda item: item[0], reverse=True)
    top_red, top_rotor, top_alpha, top_t, top_pred = best_per_rotor[0]
    if top_red < _MIN_REDUCTION:
        return ModelGap(
            checked=True, baseline_ok=True, residual_ratio=ratio,
            residual_reduction=max(0.0, top_red),
            note=f"Model residual jumped {ratio:.1f}x at onset, but no single-rotor loss explains "
            f"it (best rotor {top_rotor} cut residual by only {max(0.0, top_red):.0%}).",
            derived=derived,
        )

    for ch in scale:
        if ch in top_pred.predicted:
            derived[f"crash.model.{ch}.counterfactual"] = Signal(
                f"derived:crash.model.{ch}.counterfactual", top_pred.t, top_pred.predicted[ch],
                _CH_UNIT[ch],
            )

    candidates = tuple(
        r for red, r, _, _, _ in best_per_rotor if top_red - red < _SEPARATION_MARGIN
    )
    loss_desc = "total thrust loss" if top_alpha == 0.0 else f"{int((1.0 - top_alpha) * 100)}% loss"
    if len(candidates) == 1:
        return ModelGap(
            checked=True, baseline_ok=True, residual_ratio=ratio,
            best_rotor=top_rotor, candidate_rotors=candidates, fault_factor=top_alpha,
            t_fail=top_t, residual_reduction=top_red,
            note=f"Model counterfactual: {loss_desc} on rotor {top_rotor} at t = {top_t:.1f} s "
            f"cuts post-onset residual by {top_red:.0%} (intact residual jumped {ratio:.1f}x).",
            derived=derived,
        )
    rot_list = ", ".join(str(r) for r in candidates)
    return ModelGap(
        checked=True, baseline_ok=True, residual_ratio=ratio,
        best_rotor=None, candidate_rotors=candidates, fault_factor=top_alpha,
        t_fail=top_t, residual_reduction=top_red,
        note=f"Model counterfactual: {loss_desc} on rotors {rot_list} similarly cuts post-onset "
        f"residual by up to {top_red:.0%} (ambiguous between those rotors; intact jumped "
        f"{ratio:.1f}x).",
        derived=derived,
    )
