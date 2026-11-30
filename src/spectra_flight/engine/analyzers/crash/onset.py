"""Two-stage crash onset detection: hard incident triggers plus physical onset backtracking."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ... import topic_map
from ...segments import END_TOLERANCE_S
from ...signals import Signal
from .._common import Span, air, labels, sig
from ..base import AnalysisContext
from ..summary.flight import _calibrated_airspeed
from ..tuning.attitude import HOLD_MAX_S, attitude_error, quat_to_euler

LOOKBACK_S = 5.0  # walk back up to this far before t_event to find physical divergence
PRE_WINDOW_S = 10.0  # default plot window before t_onset
POST_WINDOW_S = 3.0  # default plot window after t_event

_FAILURE_CRASH_MASK = 0b11 | 128  # FAILURE_ROLL (1) | FAILURE_PITCH (2) | FAILURE_MOTOR (128)
_NAV_TERMINATION = 13  # VehicleStatus.NAVIGATION_STATE_TERMINATION
# PX4 VehicleStatus ARM_DISARM_REASON: KILL_SWITCH=8 (v1.15/16) or 9 (v1.13/14), LOCKDOWN=10.
# (4 is COMMAND_EXTERNAL — never treat MAVLink disarm as a kill switch.)
_DISARM_KILL_REASONS = (8, 9, 10)
_SWITCH_ON = 1  # ManualControlSwitches.SWITCH_POS_ON (0=NONE, 1=ON, 2=OFF/3=OFF)
_MANUAL_MODES = {"MANUAL", "ACRO"}

_IMPACT_ACCEL_M_S2 = 45.0  # ~4.6 g peak specific force
_IMPACT_END_PROXIMITY_S = 2.5
_FREEFALL_MIN_S = 0.2
_FREEFALL_SUSTAINED_S = 1.5  # long continuous freefall triggers even mid-flight
_FREEFALL_END_PROXIMITY_S = 3.0  # shorter freefall triggers if near flight end / disarm
_KILL_DISARM_DEFAULT_S = 5.0  # PX4 COM_KILL_DISARM default delay from kill-engaged to disarm
_KILL_TOUCHDOWN_PAD_S = 0.5
_ATT_ERR_CRASH_DEG = 35.0
_ATT_ERR_ONSET_DEG = 20.0
_TILT_CRASH_DEG = 80.0
_RATE_ERR_CRASH_RAD_S = 3.0
_RATE_ERR_ONSET_RAD_S = 1.5
_UNALLOC_ONSET = 0.15
_MOTOR_PIN_HI = 0.95
_MOTOR_PIN_LO = 0.02


@dataclass(frozen=True)
class Trigger:
    """One hard incident trigger observed in the log."""

    kind: str  # attitude_failure | freefall_or_impact | loss_of_control | in_air_termination
    #          | model_divergence | log_ends_in_air | failsafe
    severity: str  # "crash" | "incident"
    t: float
    detail: str


@dataclass(frozen=True)
class Onset:
    """Detected incident: severity, earliest physical onset, earliest trigger, and window."""

    severity: str  # "crash" | "incident"
    t_onset: float
    t_event: float
    window: tuple[float, float]
    triggers: tuple[Trigger, ...]
    backtracked_from: str | None = None


def sustained_start(t: np.ndarray, mask: np.ndarray, min_dur_s: float) -> float | None:
    """Start time of the earliest contiguous run where `mask` holds for at least `min_dur_s`."""
    if len(t) == 0 or not np.any(mask):
        return None
    m = np.asarray(mask, dtype=bool)
    padded = np.concatenate([[False], m, [False]])
    diff = np.diff(padded.astype(np.int8))
    starts = np.flatnonzero(diff == 1)
    ends = np.flatnonzero(diff == -1) - 1
    for i0, i1 in zip(starts, ends, strict=True):
        # Step-hold: a run lasts through the sample after i1 if one exists.
        t_end = float(t[min(i1 + 1, len(t) - 1)])
        if t_end - float(t[i0]) >= min_dur_s - 1e-9:
            return float(t[i0])
    return None


def _in_air_mask(t: np.ndarray, spans: list[Span]) -> np.ndarray:
    return labels(t, spans) >= 0


def _span_for(t: float, spans: list[Span]) -> Span | None:
    for a, b in spans:
        if a - 0.5 <= t <= b + 0.5:
            return (a, b)
    return spans[-1] if spans else None


def _mode_at(ctx: AnalysisContext, t: np.ndarray) -> np.ndarray:
    """Mode name string per sample of `t` ("" outside armed/mode segments)."""
    out = np.full(len(t), "", dtype=object)
    for seg in ctx.segments.modes:
        out[(t >= seg.t0) & (t <= seg.t1)] = seg.name
    return out


def _interp_held(src: Signal, t: np.ndarray, max_gap_s: float = HOLD_MAX_S) -> np.ndarray:
    """Previous-sample hold of `src` onto `t`, NaN where older than `max_gap_s` or before start."""
    if len(src.t) == 0 or len(t) == 0:
        return np.full(len(t), np.nan)
    idx = np.searchsorted(src.t, t, side="right") - 1
    valid = idx >= 0
    clipped = np.clip(idx, 0, len(src.t) - 1)
    age = t - src.t[clipped]
    valid &= age <= max_gap_s
    y = src.y.astype(np.float64)[clipped]
    return np.where(valid & np.isfinite(y), y, np.nan)


def _attitude_error_deg(
    ctx: AnalysisContext, spans: list[Span]
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """(t, err_deg, tilt_deg) on vehicle_attitude times; err_deg is NaN without setpoint."""
    qs = [sig(ctx, f"attitude.q{i}") for i in range(4)]
    if any(q is None for q in qs):
        return None
    t = qs[0].t
    if len(t) == 0:
        return None
    q = np.stack([s.y.astype(np.float64) for s in qs])
    is_ts = ctx.vehicle.vtol_type == "tailsitter" and bool(ctx.segments.phases)
    ts_cruise = (
        labels(t, ctx.segments.phase_spans("cruise")) >= 0
        if is_ts else np.zeros(len(t), dtype=bool)
    )
    ts_trans = (
        labels(t, ctx.segments.phase_spans("transition_to_fw", "transition_to_mc")) >= 0
        if is_ts else np.zeros(len(t), dtype=bool)
    )
    if is_ts and np.any(ts_cruise):
        from ..vtol.frames import quat_mc_to_fw

        q = q.copy()
        q[:, ts_cruise] = quat_mc_to_fw(q[:, ts_cruise])
    euler = quat_to_euler(q)
    tilt_deg = np.degrees(np.hypot(euler[0], euler[1]))
    if is_ts and np.any(ts_trans):
        tilt_deg = np.where(ts_trans, np.nan, tilt_deg)

    q_sps = [sig(ctx, f"attitude_setpoint.q{i}") for i in range(4)]
    if any(s is None for s in q_sps):
        return t, np.full(len(t), np.nan), tilt_deg
    q_sp_interp = np.stack([_interp_held(s, t) for s in q_sps])
    sp_ok = np.all(np.isfinite(q_sp_interp), axis=0)
    if is_ts and np.any(ts_cruise & sp_ok):
        from ..vtol.frames import quat_mc_to_fw

        q_sp_interp = q_sp_interp.copy()
        m = ts_cruise & sp_ok
        q_sp_interp[:, m] = quat_mc_to_fw(q_sp_interp[:, m])
    err_deg = np.full(len(t), np.nan)
    if np.any(sp_ok):
        e = attitude_error(q_sp_interp[:, sp_ok], q[:, sp_ok])
        err_deg[sp_ok] = np.degrees(np.hypot(e[0], e[1]))
    return t, err_deg, tilt_deg


def _rate_error_norm(ctx: AnalysisContext) -> tuple[np.ndarray, np.ndarray] | None:
    """(t, max(|roll_err|, |pitch_err|)) in rad/s on angular velocity times."""
    wr = sig(ctx, "rate.roll.measured")
    wp = sig(ctx, "rate.pitch.measured")
    sr = sig(ctx, "rate.roll.setpoint")
    sp = sig(ctx, "rate.pitch.setpoint")
    if wr is None or wp is None or sr is None or sp is None or len(wr.t) == 0:
        return None
    t = wr.t
    er = np.abs(wr.y.astype(np.float64) - _interp_held(sr, t))
    ep = np.abs(wp.y.astype(np.float64) - _interp_held(sp, t))
    return t, np.fmax(er, ep)


def _check_attitude_failure(ctx: AnalysisContext, spans: list[Span]) -> Trigger | None:
    fd = sig(ctx, "status.failure_detector")
    hits: list[tuple[float, str]] = []
    if fd is not None:
        bits = fd.y.astype(np.int64)
        mask = ((bits & _FAILURE_CRASH_MASK) != 0) & _in_air_mask(fd.t, spans)
        t0 = sustained_start(fd.t, mask, 0.2)
        if t0 is not None:
            i = int(np.searchsorted(fd.t, t0))
            b = int(bits[min(i, len(bits) - 1)])
            names = [n for bit, n in ((1, "roll"), (2, "pitch"), (128, "motor")) if b & bit]
            hits.append((t0, f"Failure detector tripped ({', '.join(names) or f'mask {b}'})"))
    for cname, label in (
        ("failsafe.fd_critical", "Critical failure detector flag"),
        ("failsafe.fd_motor", "Motor failure detector flag"),
        ("failure_detector.motor", "Motor failure detector active"),
    ):
        s = sig(ctx, cname)
        if s is not None:
            mask = (s.y.astype(np.int64) > 0) & _in_air_mask(s.t, spans)
            t0 = sustained_start(s.t, mask, 0.2)
            if t0 is not None:
                hits.append((t0, label))
    if not hits:
        return None
    t_first, detail = min(hits, key=lambda h: h[0])
    return Trigger("attitude_failure", "crash", t_first, detail)


def _check_freefall_or_impact(ctx: AnalysisContext, spans: list[Span]) -> Trigger | None:
    hits: list[tuple[float, str]] = []
    ff = sig(ctx, "land.freefall")
    if ff is not None and len(ff.t) > 0:
        in_air = _in_air_mask(ff.t, spans)
        ff_on = (ff.y.astype(np.int64) > 0) & in_air
        # Long continuous freefall (at least 2 samples spanning >= 1.5 s) always triggers.
        t_long = sustained_start(ff.t, ff_on, _FREEFALL_SUSTAINED_S)
        if t_long is not None and int(np.sum(ff_on & (ff.t >= t_long))) >= 2:
            hits.append((t_long, "Sustained freefall detected in flight"))
        else:
            # Brief freefall triggers only near the end of an in-air span (avoids false
            # alarms on aggressive collective-drop steps like gz-model-step that recover).
            near_end = np.zeros(len(ff.t), dtype=bool)
            for _, b in spans:
                near_end |= (ff.t >= b - _FREEFALL_END_PROXIMITY_S) & (ff.t <= b + 0.5)
            t0 = sustained_start(ff.t, ff_on & near_end, _FREEFALL_MIN_S)
            if t0 is not None:
                hits.append((t0, "Freefall detected before flight end"))

    acc = [sig(ctx, f"specific_force.{ax}") for ax in "xyz"]
    if all(a is not None for a in acc) and len(acc[0].t) > 0:
        t = acc[0].t
        mag = np.sqrt(sum(a.y.astype(np.float64) ** 2 for a in acc))
        in_air = _in_air_mask(t, spans)
        # Only count an impact spike near the end of an in-air span (or disarm/EOF).
        near_end = np.zeros(len(t), dtype=bool)
        for _, b in spans:
            near_end |= (t >= b - _IMPACT_END_PROXIMITY_S) & (t <= b + 0.5)
        spike = (mag > _IMPACT_ACCEL_M_S2) & (in_air | near_end) & near_end
        if np.any(spike):
            i = int(np.flatnonzero(spike)[0])
            peak = float(np.nanmax(mag[spike]))
            hits.append((float(t[i]), f"Impact acceleration spike ({peak:.1f} m/s^2)"))
    if not hits:
        return None
    t_first, detail = min(hits, key=lambda h: h[0])
    return Trigger("freefall_or_impact", "crash", t_first, detail)


def _check_in_air_termination(ctx: AnalysisContext, spans: list[Span]) -> Trigger | None:
    hits: list[tuple[float, str]] = []
    end = float(ctx.log.duration_s)
    # Pilots routinely flip the kill switch to disarm on touchdown; PX4 then waits
    # COM_KILL_DISARM (default 5 s) before disarming, keeping in_air open until disarm. Only
    # treat kill-switch / lockdown as an in-air crash trigger when the flight ends in air
    # (never disarmed/landed cleanly) or kill fires earlier than COM_KILL_DISARM + 0.5 s
    # before a normal span end.
    kill_margin = (
        max(0.0, float(ctx.log.params.get("COM_KILL_DISARM", _KILL_DISARM_DEFAULT_S)))
        + _KILL_TOUCHDOWN_PAD_S
    )
    kill_spans: list[Span] = []
    for a, b in spans:
        if b >= end - END_TOLERANCE_S:
            kill_spans.append((a, b + 0.5))
        elif b - kill_margin > a:
            kill_spans.append((a, b - kill_margin))

    near_air = [(a, b + 0.5) for a, b in spans]
    nav = sig(ctx, "status.nav_state")
    if nav is not None:
        mask = (nav.y.astype(np.int64) == _NAV_TERMINATION) & _in_air_mask(nav.t, near_air)
        t0 = sustained_start(nav.t, mask, 0.0)
        if t0 is not None:
            hits.append((t0, "Flight termination mode entered in air"))

    if kill_spans:
        lock = sig(ctx, "armed.manual_lockdown")
        if lock is not None:
            mask = (lock.y.astype(np.int64) > 0) & _in_air_mask(lock.t, kill_spans)
            t0 = sustained_start(lock.t, mask, 0.0)
            if t0 is not None:
                hits.append((t0, "Manual lockdown / kill engaged in air"))

        ks = sig(ctx, "switches.kill_switch")
        if ks is not None:
            mask = (ks.y.astype(np.int64) == _SWITCH_ON) & _in_air_mask(ks.t, kill_spans)
            t0 = sustained_start(ks.t, mask, 0.0)
            if t0 is not None:
                hits.append((t0, "Kill switch engaged in air"))

        dr = sig(ctx, "status.disarming_reason")
        if dr is not None and len(dr.t) >= 2:
            vals = dr.y.astype(np.int64)
            # Only react to a NEW transition into a kill/lockdown disarm reason (PX4 keeps
            # latest_disarming_reason latched across subsequent armed flights).
            is_kill = np.isin(vals, _DISARM_KILL_REASONS)
            changed = np.concatenate([[False], is_kill[1:] & (vals[1:] != vals[:-1])])
            mask = changed & _in_air_mask(dr.t, kill_spans)
            t0 = sustained_start(dr.t, mask, 0.0)
            if t0 is not None:
                hits.append((t0, "Disarmed by kill switch / lockdown in air"))

        for msg in ctx.log.messages:
            low = msg.text.lower()
            if any(k in low for k in ("kill-switch", "kill switch", "flight termination")):
                if any(a <= msg.t <= b for a, b in kill_spans):
                    hits.append((float(msg.t), f"Autopilot message: {msg.text}"))
    if not hits:
        return None
    t_first, detail = min(hits, key=lambda h: h[0])
    return Trigger("in_air_termination", "crash", t_first, detail)


def _check_loss_of_control(ctx: AnalysisContext, spans: list[Span]) -> Trigger | None:
    hits: list[tuple[float, str]] = []
    att = _attitude_error_deg(ctx, spans)
    if att is not None:
        t, err_deg, tilt_deg = att
        in_air = _in_air_mask(t, spans)
        modes = _mode_at(ctx, t)
        non_manual = np.array([m not in _MANUAL_MODES for m in modes], dtype=bool)
        err_mask = in_air & non_manual & np.isfinite(err_deg) & (err_deg > _ATT_ERR_CRASH_DEG)
        t0 = sustained_start(t, err_mask, 0.5)
        if t0 is not None:
            peak = float(np.nanmax(err_deg[err_mask]))
            hits.append((
                t0, f"Sustained attitude error ({peak:.0f} deg > {_ATT_ERR_CRASH_DEG:g} deg)"
            ))
        tilt_mask = in_air & non_manual & np.isfinite(tilt_deg) & (tilt_deg > _TILT_CRASH_DEG)
        t1 = sustained_start(t, tilt_mask, 0.25)
        if t1 is not None:
            peak_tilt = float(np.nanmax(tilt_deg[tilt_mask]))
            hits.append((t1, f"Extreme tilt ({peak_tilt:.0f} deg) in controlled mode"))

    rate_err = _rate_error_norm(ctx)
    if rate_err is not None:
        t_r, err_r = rate_err
        in_air_r = _in_air_mask(t_r, spans)
        r_mask = in_air_r & np.isfinite(err_r) & (err_r > _RATE_ERR_CRASH_RAD_S)
        t2 = sustained_start(t_r, r_mask, 0.5)
        if t2 is not None:
            peak_r = float(np.nanmax(err_r[r_mask]))
            hits.append((t2, f"Sustained rate tracking loss ({peak_r:.1f} rad/s)"))
    if not hits:
        return None
    t_first, detail = min(hits, key=lambda h: h[0])
    return Trigger("loss_of_control", "crash", t_first, detail)


def _check_log_ends_in_air(ctx: AnalysisContext, spans: list[Span]) -> Trigger | None:
    if not spans:
        return None
    end = float(ctx.log.duration_s)
    if spans[-1][1] >= end - END_TOLERANCE_S:
        return Trigger(
            "log_ends_in_air", "crash", float(spans[-1][1]),
            f"Log ends while airborne at t = {spans[-1][1]:.1f} s",
        )
    return None


def _check_failsafe(ctx: AnalysisContext, spans: list[Span]) -> Trigger | None:
    hits: list[tuple[float, str]] = []
    fs = sig(ctx, "status.failsafe")
    if fs is not None and len(fs.t) >= 2:
        y = fs.y.astype(np.int64)
        in_air = _in_air_mask(fs.t, spans)
        rising = np.flatnonzero((np.diff(y) > 0) & in_air[1:]) + 1
        if len(rising) > 0:
            t0 = float(fs.t[rising[0]])
            hits.append((t0, f"Failsafe activated in flight at t = {t0:.1f} s"))
        else:
            t0 = sustained_start(fs.t, (y > 0) & in_air, 0.2)
            if t0 is not None:
                hits.append((t0, f"Failsafe active in flight at t = {t0:.1f} s"))

    vtol_fail = sig(ctx, "vtol.fw_system_failure")
    if vtol_fail is not None and len(vtol_fail.t) >= 2:
        y = vtol_fail.y.astype(np.int64)
        in_air = _in_air_mask(vtol_fail.t, spans)
        rising = np.flatnonzero((np.diff(y) > 0) & in_air[1:]) + 1
        if len(rising) > 0:
            t0 = float(vtol_fail.t[rising[0]])
            hits.append((t0, f"VTOL fixed-wing / transition failure flag at t = {t0:.1f} s"))
        else:
            t0 = sustained_start(vtol_fail.t, (y > 0) & in_air, 0.2)
            if t0 is not None:
                hits.append((t0, f"VTOL fixed-wing / transition failure active at t = {t0:.1f} s"))

    if not hits:
        return None
    t_first, detail = min(hits, key=lambda h: h[0])
    return Trigger("failsafe", "incident", t_first, detail)


def _backtrack_onset(ctx: AnalysisContext, t_event: float, spans: list[Span]
                     ) -> tuple[float, str | None]:
    """Walk back up to LOOKBACK_S before `t_event` within its in-air span for the earliest
    sustained physical departure (saturation, rate/attitude error, or battery cliff)."""
    span = _span_for(t_event, spans)
    t_lo = max(span[0] if span else 0.0, t_event - LOOKBACK_S)
    if t_event <= t_lo + 0.05:
        return t_event, None

    # Include a small tail past t_event when measuring sustained duration so a departure that
    # starts just before t_event and continues across it is not clipped below its min duration.
    t_hi = t_event + 0.5
    candidates: list[tuple[float, str]] = []

    # 1. Sustained motor pin + unallocated torque (normalized actuator_motors only, never PWM)
    ut_sigs = [sig(ctx, f"allocator.unallocated_torque{i}") for i in range(3)]
    n_cap = int(ctx.log.params.get("CA_ROTOR_COUNT", 12))
    n_cap = max(1, min(12, n_cap))
    motor_sigs = [
        s for i in range(n_cap)
        if (s := sig(ctx, f"motors.output{i}")) is not None
        and s.name.startswith("actuator_motors.")
    ]
    if all(s is not None for s in ut_sigs) and motor_sigs:
        t_u = ut_sigs[0].t
        win = (t_u >= t_lo) & (t_u <= t_hi)
        if np.any(win):
            tw = t_u[win]
            ut_mag = np.sqrt(sum(s.y.astype(np.float64)[win] ** 2 for s in ut_sigs))
            m_vals = np.stack([_interp_held(m, tw, max_gap_s=0.5) for m in motor_sigs], axis=1)
            pinned = np.any((m_vals >= _MOTOR_PIN_HI) | (m_vals <= _MOTOR_PIN_LO), axis=1)
            t0 = sustained_start(tw, (ut_mag > _UNALLOC_ONSET) & pinned, 0.15)
            if t0 is not None and t0 < t_event:
                candidates.append((t0, "motor saturation and unallocated torque"))

    # 2. Sustained rate tracking divergence
    rate_err = _rate_error_norm(ctx)
    if rate_err is not None:
        t_r, err_r = rate_err
        win = (t_r >= t_lo) & (t_r <= t_hi)
        if np.any(win):
            t0 = sustained_start(t_r[win], err_r[win] > _RATE_ERR_ONSET_RAD_S, 0.25)
            if t0 is not None and t0 < t_event:
                candidates.append((t0, "rate tracking divergence"))

    # 3. Sustained attitude error divergence (non-manual modes)
    att = _attitude_error_deg(ctx, spans)
    if att is not None:
        t_a, err_deg, _ = att
        win = (t_a >= t_lo) & (t_a <= t_hi)
        if np.any(win):
            modes = _mode_at(ctx, t_a[win])
            non_manual = np.array([m not in _MANUAL_MODES for m in modes], dtype=bool)
            mask = non_manual & np.isfinite(err_deg[win]) & (err_deg[win] > _ATT_ERR_ONSET_DEG)
            t0 = sustained_start(t_a[win], mask, 0.25)
            if t0 is not None and t0 < t_event:
                candidates.append((t0, "attitude divergence"))

    # 4. Steep battery drop (> 15 % below pre-window cruise median)
    batt = sig(ctx, "battery.voltage")
    if batt is not None and len(batt.t) > 5:
        base_mask = _in_air_mask(batt.t, spans) & (batt.t < t_lo) & np.isfinite(batt.y)
        win = (batt.t >= t_lo) & (batt.t <= t_hi) & np.isfinite(batt.y)
        if np.sum(base_mask) >= 5 and np.any(win):
            v_base = float(np.median(batt.y[base_mask]))
            if v_base > 1.0:
                t0 = sustained_start(batt.t[win], batt.y[win] < 0.85 * v_base, 0.2)
                if t0 is not None and t0 < t_event:
                    candidates.append((t0, "battery voltage sag"))

    # 5. Fixed-wing / VTOL-cruise stall or airspeed loss before failure detector or tumble
    if ctx.vehicle.vehicle_class in ("fixed_wing", "vtol"):
        as_sig = _calibrated_airspeed(ctx)
        if as_sig is not None and len(as_sig.t) > 2:
            v_stall = float(ctx.log.params.get("FW_AIRSPD_STALL", 0.0))
            v_min = float(ctx.log.params.get("FW_AIRSPD_MIN", 0.0))
            thr = v_stall if v_stall > 0 else (0.90 * v_min if v_min > 0 else 8.0)
            win = (as_sig.t >= t_lo) & (as_sig.t <= t_hi) & np.isfinite(as_sig.y)
            if ctx.vehicle.vehicle_class == "vtol":
                cruise = ctx.segments.phase_spans("cruise")
                win &= (labels(as_sig.t, cruise) >= 0) if cruise else False
            if np.any(win):
                t0 = sustained_start(as_sig.t[win], as_sig.y[win] < thr, 0.25)
                if t0 is not None and t0 < t_event:
                    candidates.append((t0, "airspeed loss / stall"))

    if not candidates:
        return t_event, None
    t_first, why = min(candidates, key=lambda c: c[0])
    if t_first < t_event - 0.05:
        return t_first, why
    return t_event, None


def detect_onset(
    ctx: AnalysisContext,
    model_divergence_t: float | None = None,
    model_divergence_detail: str = "",
) -> Onset | None:
    """Detect whether this flight had a crash or in-flight incident, returning `Onset` or None."""
    spans = air(ctx)
    if not spans:
        return None

    triggers: list[Trigger] = []
    for check in (
        _check_attitude_failure,
        _check_freefall_or_impact,
        _check_in_air_termination,
        _check_loss_of_control,
        _check_log_ends_in_air,
        _check_failsafe,
    ):
        tr = check(ctx, spans)
        if tr is not None:
            triggers.append(tr)
    if model_divergence_t is not None and math.isfinite(model_divergence_t):
        triggers.append(Trigger(
            "model_divergence", "crash", float(model_divergence_t),
            model_divergence_detail or "Measured dynamics diverged sharply from the vehicle model",
        ))
    if not triggers:
        return None

    triggers.sort(key=lambda tr: tr.t)
    crash_triggers = [tr for tr in triggers if tr.severity == "crash"]
    severity = "crash" if crash_triggers else "incident"
    primary = crash_triggers[0] if crash_triggers else triggers[0]
    t_event = primary.t

    t_onset, why = _backtrack_onset(ctx, t_event, spans)
    if model_divergence_t is not None and model_divergence_t < t_onset - 0.05:
        t_onset, why = float(model_divergence_t), "model residual divergence"

    end = float(ctx.log.duration_s)
    window = (max(0.0, t_onset - PRE_WINDOW_S), min(end, max(t_event, t_onset) + POST_WINDOW_S))
    return Onset(
        severity=severity,
        t_onset=float(t_onset),
        t_event=float(t_event),
        window=window,
        triggers=tuple(triggers),
        backtracked_from=why,
    )


def nav_mode_at(ctx: AnalysisContext, t: float) -> str:
    """Flight mode active at timestamp `t`, or "" if unknown."""
    nav = sig(ctx, "status.nav_state")
    if nav is not None and len(nav.t) > 0:
        idx = int(np.searchsorted(nav.t, t, side="right")) - 1
        if idx >= 0:
            return topic_map.nav_state_name(int(nav.y[idx]))
    for seg in ctx.segments.modes:
        if seg.t0 <= t <= seg.t1:
            return seg.name
    return ""
