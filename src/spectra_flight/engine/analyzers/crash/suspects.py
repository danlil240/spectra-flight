"""Nine crash suspects with temporal causality checks, evidence plots, and transparent ranking."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ... import topic_map
from ...results import PlotPanel, PlotSpec
from ...signals import Signal
from .._common import air, labels, sig
from ..base import AnalysisContext
from ..summary.flight import _calibrated_airspeed
from .model_gap import ModelGap
from .onset import Onset, _interp_held, nav_mode_at, sustained_start

PRE_SEARCH_S = 15.0
POST_SEARCH_S = 3.0
BEFORE_MARGIN_S = 0.15
AFTER_MARGIN_S = 0.35

_GPS_MODES = {
    "POSCTL", "AUTO_MISSION", "AUTO_LOITER", "AUTO_RTL",
    "AUTO_TAKEOFF", "AUTO_LAND", "AUTO_PRECLAND", "ORBIT", "OFFBOARD",
}
_MANUAL_STICK_MODES = {"MANUAL", "ACRO", "STAB"}
_FAILSAFE_MODES = {"AUTO_RTL", "AUTO_LAND", "DESCEND", "TERMINATION"}
_SWITCH_ON = 1
_DISARM_KILL_REASONS = (8, 9, 10)  # PX4 KILL_SWITCH (8/9) or LOCKDOWN (10); never 4 (external cmd)
_TIER_ORDER = {"strong": 0, "possible": 1, "secondary": 2, "ruled_out": 3, "not_checked": 4}
_TIMING_ORDER = {"before_onset": 0, "at_onset": 1, "after_onset": 2, "none": 3}


@dataclass(frozen=True)
class Suspect:
    key: str
    title: str
    status: str  # "strong" | "possible" | "secondary" | "ruled_out" | "not_checked"
    score: float  # internal 0..100 deterministic ranking score (never displayed as %)
    first_t: float | None
    timing: str  # "before_onset" | "at_onset" | "after_onset" | "none"
    summary: str
    signals: tuple[str, ...]
    plot_id: str | None
    metrics: dict[str, float | str | list[int] | None]


def _win(ctx: AnalysisContext, onset: Onset, end: float) -> tuple[float, float]:
    """Search window clipped to the incident's in-air span start so pre-takeoff ground samples
    never pollute suspect timing."""
    span_t0 = 0.0
    for a, b in air(ctx):
        if a - 0.5 <= onset.t_onset <= b + 0.5:
            span_t0 = a
            break
    return (max(span_t0, onset.t_onset - PRE_SEARCH_S),
            min(end, max(onset.t_event, onset.t_onset) + POST_SEARCH_S))


def _norm_motors(ctx: AnalysisContext) -> list[Signal]:
    """Normalized [0..1] actuator_motors outputs only (never PWM actuator_outputs)."""
    n_cap = int(ctx.log.params.get("CA_ROTOR_COUNT", 12))
    n_cap = max(1, min(12, n_cap))
    return [
        s for i in range(n_cap)
        if (s := sig(ctx, f"motors.output{i}")) is not None
        and s.name.startswith("actuator_motors.")
    ]


def _plot_win(onset: Onset, end: float) -> tuple[float, float]:
    return (max(0.0, onset.t_onset - 5.0), min(end, max(onset.t_event, onset.t_onset) + 2.0))


def _slice(s: Signal, t0: float, t1: float) -> tuple[np.ndarray, np.ndarray]:
    m = (s.t >= t0) & (s.t <= t1) & np.isfinite(s.y.astype(np.float64))
    return s.t[m], s.y.astype(np.float64)[m]


def _first_true(t: np.ndarray, mask: np.ndarray) -> float | None:
    idx = np.flatnonzero(mask)
    return float(t[idx[0]]) if len(idx) else None


def _finalize(
    key: str,
    title: str,
    status: str,
    score: float,
    first_t: float | None,
    summary: str,
    signals: list[str],
    plot_id: str | None,
    metrics: dict[str, float | str | list[int] | None],
    onset: Onset,
) -> Suspect:
    """Apply temporal causality downgrade: anything starting > 0.35 s after onset is secondary."""
    if first_t is None or status in ("ruled_out", "not_checked"):
        return Suspect(key, title, status, score, first_t, "none", summary,
                       tuple(dict.fromkeys(signals)), plot_id, metrics)
    dt = first_t - onset.t_onset
    if dt <= -BEFORE_MARGIN_S:
        timing = "before_onset"
    elif dt <= AFTER_MARGIN_S:
        timing = "at_onset"
    else:
        timing = "after_onset"
        if status in ("strong", "possible"):
            status = "secondary"
            score = min(score, 40.0)
            summary = f"Observed +{dt:.2f} s after onset (likely consequence): {summary}"
    return Suspect(key, title, status, score, float(first_t), timing, summary,
                   tuple(dict.fromkeys(signals)), plot_id, metrics)


def _motor_banging_oscillation(ctx: AnalysisContext, t0: float, t1: float) -> bool:
    """True when >= 2 normalized motors repeatedly reverse between high (>= 0.9) and low
    (<= 0.1) while motors are powered in flight — excluding post-crash disarm/termination
    cuts where all motors drop to 0."""
    motors = _norm_motors(ctx)
    if len(motors) < 2:
        return False
    t_ref = motors[0].t
    win = (t_ref >= t0) & (t_ref <= t1)
    if np.sum(win) < 6:
        return False
    tw = t_ref[win]
    mat = np.stack([_interp_held(m, tw, 0.5) for m in motors], axis=1)
    # Exclude post-disarm / termination samples where all motors are cut to ~0.
    powered = np.any(mat > 0.05, axis=1)
    if np.sum(powered) < 6:
        return False
    mat = mat[powered]
    banging = 0
    for j in range(mat.shape[1]):
        y = mat[:, j]
        # Track state transitions between high (>= 0.90) and low (<= 0.10): require >= 2 reversals.
        ext = np.where(y >= 0.90, 1, np.where(y <= 0.10, -1, 0))
        nz = ext[ext != 0]
        if len(nz) >= 3 and int(np.sum(nz[1:] != nz[:-1])) >= 2:
            banging += 1
    return banging >= 2


# --- 1. Motor / ESC / propulsion failure ----------------------------------------------------


def _eval_motor_failure(
    ctx: AnalysisContext, onset: Onset, model_gap: ModelGap | None
) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = "motor_failure", "Motor / ESC / propulsion failure", "crash.motor_failure"
    if ctx.vehicle.vehicle_class not in ("multicopter", "vtol"):
        return _finalize(key, title, "not_checked", 0.0, None,
                         "Applies to multicopter and VTOL logs.", [], None, {}, onset), None

    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    motors = _norm_motors(ctx)
    uts = [sig(ctx, f"allocator.unallocated_torque{i}") for i in range(3)]
    fd_motor = sig(ctx, "failure_detector.motor") or sig(ctx, "failsafe.fd_motor")
    fd_mask = sig(ctx, "failure_detector.motor_mask")
    ca_mask = sig(ctx, "allocator.handled_motor_failure_mask")
    fd_prop = (
        sig(ctx, "failure_detector.imbalanced_prop") or sig(ctx, "failsafe.fd_imbalanced_prop")
    )
    rates = [s for ax in ("roll", "pitch", "yaw") if (s := sig(ctx, f"rate.{ax}.measured"))]

    if (not motors and fd_motor is None and fd_mask is None
            and not (model_gap and model_gap.checked)):
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No motor outputs or motor failure flags were logged.", [], None, {},
                         onset), None

    # Build plot
    panels: list[PlotPanel] = []
    if motors:
        panels.append(PlotPanel("Motor command", [m.name for m in motors],
                                [f"M{i + 1}" for i in range(len(motors))]))
    if all(u is not None for u in uts):
        panels.append(PlotPanel("Unallocated torque", [u.name for u in uts],
                                ["roll", "pitch", "yaw"]))
    if model_gap and model_gap.derived:
        for ch, lbl in (("x", "Roll ang accel [rad/s^2]"), ("z", "Body-z force [m/s^2]")):
            refs = [
                f"derived:crash.model.{ch}.{k}"
                for k in ("measured", "intact", "counterfactual")
                if f"crash.model.{ch}.{k}" in model_gap.derived
            ]
            if refs:
                panels.append(PlotPanel(lbl, refs, [r.rsplit(".", 1)[-1] for r in refs]))
    elif rates:
        panels.append(PlotPanel("Body rates [rad/s]", [r.name for r in rates],
                                ["roll", "pitch", "yaw"][:len(rates)]))
    plot = PlotSpec(plot_id, "crash", "Propulsion & motor failure evidence", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    strong_times: list[float] = []
    possible_times: list[float] = []
    status = "ruled_out"
    score = 0.0

    # A. Physical model counterfactual
    if model_gap and model_gap.checked and model_gap.baseline_ok and model_gap.residual_reduction:
        if model_gap.residual_reduction >= 0.50:
            evidence.append(model_gap.note)
            metrics["residual_reduction"] = round(model_gap.residual_reduction, 3)
            if model_gap.best_rotor is not None:
                metrics["counterfactual_rotor"] = model_gap.best_rotor
                score = max(score, 95.0)
            else:
                metrics["candidate_rotors"] = list(model_gap.candidate_rotors)
                score = max(score, 85.0)
            status = "strong"
            if model_gap.t_fail is not None:
                strong_times.append(model_gap.t_fail)

    # B. PX4 motor failure flags / masks
    for flag_sig, label in ((fd_motor, "PX4 motor failure detector tripped"),
                            (fd_mask, "motor_failure_mask set"),
                            (ca_mask, "allocator handled motor failure")):
        if flag_sig is None:
            continue
        tf, yf = _slice(flag_sig, t0, t1)
        t_hit = _first_true(tf, yf > 0)
        if t_hit is not None:
            evidence.append(f"{label} at t = {t_hit:.1f} s.")
            strong_times.append(t_hit)
            status, score = "strong", max(score, 92.0)

    # C. Asymmetric motor pin + unallocated torque (excluding symmetric oscillation banging)
    osc_banging = _motor_banging_oscillation(ctx, max(t0, onset.t_onset - 2.0), t1)
    pinned_motors: list[int] = []
    t_pin_first: float | None = None
    t_spread_first: float | None = None
    if len(motors) >= 2:
        t_ref = motors[0].t
        m_win = (t_ref >= max(t0, onset.t_onset - 3.0)) & (t_ref <= t1)
        if np.any(m_win):
            tw = t_ref[m_win]
            mat = np.stack([_interp_held(m, tw, 0.5) for m in motors], axis=1)
            for idx in range(len(motors)):
                t_p = sustained_start(tw, mat[:, idx] >= 0.95, 0.2)
                if t_p is not None:
                    pinned_motors.append(idx + 1)
                    if t_pin_first is None or t_p < t_pin_first:
                        t_pin_first = t_p
            spread = np.nanmax(mat, axis=1) - np.nanmin(mat, axis=1)
            max_spread = float(np.nanmax(spread)) if np.any(np.isfinite(spread)) else 0.0
            t_spread_first = _first_true(tw, np.isfinite(spread) & (spread > 0.45))
            metrics["max_motor_spread"] = round(max_spread, 3)

    max_ut = 0.0
    t_ut: float | None = None
    t_ut_mod: float | None = None
    if all(u is not None for u in uts):
        tu = uts[0].t
        u_win = (tu >= max(t0, onset.t_onset - 3.0)) & (tu <= t1)
        if np.any(u_win):
            ut_mag = np.sqrt(sum(u.y.astype(np.float64)[u_win] ** 2 for u in uts))
            max_ut = float(np.nanmax(ut_mag))
            t_ut = sustained_start(tu[u_win], ut_mag > 0.25, 0.15)
            t_ut_mod = _first_true(tu[u_win], ut_mag > 0.15)
            metrics["max_unallocated_torque"] = round(max_ut, 3)

    if pinned_motors and max_ut > 0.25 and not osc_banging:
        metrics["pinned_motors"] = pinned_motors
        t_e = min(t for t in (t_pin_first, t_ut) if t is not None)
        strong_times.append(t_e)
        evidence.append(
            f"Motor(s) {', '.join(str(m) for m in pinned_motors)} pinned >= 0.95 with "
            f"unallocated torque up to {max_ut:.2f} starting at t = {t_e:.1f} s."
        )
        status, score = "strong", max(score, 84.0)
    elif (pinned_motors or metrics.get("max_motor_spread", 0.0) > 0.45) and max_ut > 0.15:
        if not osc_banging and status != "strong":
            cand_t = [t for t in (t_pin_first, t_spread_first, t_ut_mod) if t is not None]
            t_e = min(cand_t) if cand_t else onset.t_onset
            possible_times.append(t_e)
            evidence.append(
                f"Asymmetric motor spread ({metrics.get('max_motor_spread', 0.0):.2f}) with "
                f"unallocated torque ({max_ut:.2f}) near t = {t_e:.1f} s."
            )
            status, score = "possible", max(score, 55.0)

    if fd_prop is not None:
        tf, yf = _slice(fd_prop, t0, t1)
        t_hit = _first_true(tf, yf > 0)
        if t_hit is not None:
            evidence.append(f"Imbalanced prop detector tripped at t = {t_hit:.1f} s.")
            possible_times.append(t_hit)
            if status == "ruled_out":
                status, score = "possible", max(score, 58.0)

    if status == "ruled_out":
        hint = (
            "" if (model_gap and model_gap.checked)
            else " Pass --model for a per-rotor physical counterfactual check."
        )
        summary = f"No sustained asymmetric motor saturation or motor failure flag.{hint}"
        first_t = None
    else:
        summary = " ".join(evidence)
        pick = strong_times if status == "strong" and strong_times else possible_times
        first_t = min(pick) if pick else onset.t_onset
    return _finalize(key, title, status, score, first_t, summary, signals,
                     plot_id if plot else None, metrics, onset), plot


# --- 2. Battery sag / power loss ------------------------------------------------------------


def _eval_battery_sag(ctx: AnalysisContext, onset: Onset) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = "battery_sag", "Battery sag / power loss", "crash.battery_sag"
    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    volt = sig(ctx, "battery.voltage")
    curr = sig(ctx, "battery.current")
    rem = sig(ctx, "battery.remaining")
    warn = sig(ctx, "battery.warning")
    fs_warn = sig(ctx, "failsafe.battery_warning")
    fs_unh = sig(ctx, "failsafe.battery_unhealthy")
    fd_bat = sig(ctx, "failure_detector.battery")

    if all(s is None for s in (volt, warn, fs_warn, fs_unh, fd_bat)):
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No battery topics were logged.", [], None, {}, onset), None

    panels: list[PlotPanel] = []
    if volt is not None:
        panels.append(PlotPanel("Voltage [V]", [volt.name], ["voltage"]))
    if curr is not None:
        panels.append(PlotPanel("Current [A]", [curr.name], ["current"]))
    if rem is not None:
        panels.append(PlotPanel("Remaining", [rem.name], ["remaining"]))
    plot = PlotSpec(plot_id, "crash", "Battery health & voltage sag", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    strong_times: list[float] = []
    possible_times: list[float] = []
    status, score = "ruled_out", 0.0

    for flag_s, lvl, lbl in (
        (fd_bat, "strong", "Battery failure detector tripped"),
        (fs_unh, "strong", "Battery unhealthy flag raised"),
    ):
        if flag_s is not None:
            tf, yf = _slice(flag_s, t0, t1)
            th = _first_true(tf, yf > 0)
            if th is not None:
                evidence.append(f"{lbl} at t = {th:.1f} s.")
                strong_times.append(th)
                status, score = lvl, max(score, 88.0)

    if warn is not None:
        tw, yw = _slice(warn, t0, t1)
        th_crit = _first_true(tw, yw >= 2)
        th_low = _first_true(tw, yw >= 1)
        if th_crit is not None:
            evidence.append(f"Battery warning reached critical (>= 2) at t = {th_crit:.1f} s.")
            strong_times.append(th_crit)
            status, score = "strong", max(score, 86.0)
        elif th_low is not None and status == "ruled_out":
            evidence.append(f"Battery low warning active at t = {th_low:.1f} s.")
            possible_times.append(th_low)
            status, score = "possible", max(score, 54.0)
    elif fs_warn is not None:
        tf, yf = _slice(fs_warn, t0, t1)
        th = _first_true(tf, yf > 0)
        if th is not None and status == "ruled_out":
            evidence.append(f"Failsafe battery warning active at t = {th:.1f} s.")
            possible_times.append(th)
            status, score = "possible", max(score, 54.0)

    if volt is not None:
        spans = air(ctx)
        tv_all, yv_all = volt.t, volt.y.astype(np.float64)
        base_m = (labels(tv_all, spans) >= 0) & (tv_all < onset.t_onset - 4.0) & np.isfinite(yv_all)
        if np.sum(base_m) < 5:
            base_m = (labels(tv_all, spans) >= 0) & (tv_all < onset.t_onset) & np.isfinite(yv_all)
        tv, yv = _slice(volt, t0, t1)
        if np.sum(base_m) >= 3 and len(yv) >= 3:
            v_base = float(np.median(yv_all[base_m]))
            v_min = float(np.min(yv))
            t_min = float(tv[int(np.argmin(yv))])
            drop_pct = 100.0 * (v_base - v_min) / max(v_base, 1e-6)
            metrics["v_base"] = round(v_base, 2)
            metrics["v_min"] = round(v_min, 2)
            metrics["drop_pct"] = round(drop_pct, 1)

            n_cells = ctx.log.params.get("BAT1_N_CELLS", 0.0)
            # PX4 BAT1_V_EMPTY is per-cell empty voltage (V); BAT1_CRIT_THR is a fraction.
            empty_v = ctx.log.params.get("BAT1_V_EMPTY", 0.0) * n_cells if n_cells > 0 else 0.0
            if drop_pct >= 20.0 or (empty_v > 1.0 and v_min < empty_v):
                t_drop = _first_true(tv, yv <= (empty_v if empty_v > 1.0 and v_min < empty_v
                                                else 0.85 * v_base))
                t_e = t_drop if t_drop is not None else t_min
                strong_times.append(t_e)
                evidence.append(
                    f"Voltage sagged from {v_base:.2f} V to {v_min:.2f} V (-{drop_pct:.0f}%) "
                    f"starting at t = {t_e:.1f} s."
                )
                status, score = "strong", max(score, 86.0)
            elif drop_pct >= 12.0 and status == "ruled_out":
                t_drop = _first_true(tv, yv <= 0.90 * v_base) or t_min
                possible_times.append(t_drop)
                evidence.append(
                    f"Voltage sagged from {v_base:.2f} V to {v_min:.2f} V (-{drop_pct:.0f}%) "
                    f"near t = {t_drop:.1f} s."
                )
                status, score = "possible", max(score, 52.0)

    if status == "ruled_out":
        v_note = (f" (min {metrics['v_min']} V vs {metrics['v_base']} V baseline)"
                  if "v_min" in metrics else "")
        summary = f"Battery voltage and warnings stayed nominal{v_note}."
        first_t = None
    else:
        summary = " ".join(evidence)
        pick = strong_times if status == "strong" and strong_times else possible_times
        first_t = min(pick) if pick else onset.t_onset
    return _finalize(key, title, status, score, first_t, summary, signals,
                     plot_id if plot else None, metrics, onset), plot


# --- 3. Estimator divergence / reset --------------------------------------------------------


def _eval_estimator_divergence(
    ctx: AnalysisContext, onset: Onset
) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = "estimator_divergence", "Estimator divergence / reset", "crash.estimator"
    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    ratios = {n: sig(ctx, f"estimator.{n}_test_ratio") for n in ("vel", "pos", "hgt")}
    faults = sig(ctx, "estimator.filter_fault_flags")
    invalids = [
        (sig(ctx, c), lbl) for c, lbl in (
            ("failsafe.attitude_invalid", "attitude invalid"),
            ("failsafe.angular_velocity_invalid", "angular velocity invalid"),
            ("failsafe.local_velocity_invalid", "local velocity invalid"),
            ("failsafe.local_position_invalid", "local position invalid"),
        )
    ]
    resets = {n: sig(ctx, f"estimator.{n}_reset_counter")
              for n in ("xy", "z", "vxy", "heading", "quat")}
    dr = sig(ctx, "estimator.cs_inertial_dead_reckoning")
    rejects = [sig(ctx, f"estimator.reject_{r}") for r in ("hor_vel", "ver_vel", "hor_pos")]

    present = (any(ratios.values()) or faults is not None or any(s for s, _ in invalids)
               or any(resets.values()) or dr is not None)
    if not present:
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No estimator status, reset, or validity signals were logged.",
                         [], None, {}, onset), None

    panels: list[PlotPanel] = []
    r_sigs = [(n, s) for n, s in ratios.items() if s is not None]
    if r_sigs:
        panels.append(PlotPanel("Innovation test ratio", [s.name for _, s in r_sigs],
                                [n for n, _ in r_sigs]))
    rst_sigs = [(n, s) for n, s in resets.items() if s is not None]
    if rst_sigs:
        panels.append(PlotPanel("Reset counters", [s.name for _, s in rst_sigs],
                                [n for n, _ in rst_sigs]))
    plot = PlotSpec(plot_id, "crash", "Estimator innovations & resets", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    strong_times: list[float] = []
    possible_times: list[float] = []
    status, score = "ruled_out", 0.0

    if faults is not None:
        tf, yf = _slice(faults, t0, t1)
        th = _first_true(tf, yf > 0)
        if th is not None:
            evidence.append(f"EKF filter_fault_flags non-zero at t = {th:.1f} s.")
            strong_times.append(th)
            status, score = "strong", max(score, 88.0)

    for s_inv, lbl in invalids:
        if s_inv is None:
            continue
        tf, yf = _slice(s_inv, t0, t1)
        th = _first_true(tf, yf > 0)
        if th is not None:
            evidence.append(f"Failsafe reported {lbl} at t = {th:.1f} s.")
            strong_times.append(th)
            status, score = "strong", max(score, 85.0)

    max_ratio = 0.0
    t_ratio_hi: float | None = None
    t_ratio_mod: float | None = None
    for name, s in r_sigs:
        tr, yr = _slice(s, t0, t1)
        if len(yr):
            pk = float(np.max(yr))
            metrics[f"{name}_test_ratio_max"] = round(pk, 2)
            max_ratio = max(max_ratio, pk)
            th2 = _first_true(tr, yr > 2.0)
            th1 = _first_true(tr, yr > 1.0)
            if th2 is not None and (t_ratio_hi is None or th2 < t_ratio_hi):
                t_ratio_hi = th2
            if th1 is not None and (t_ratio_mod is None or th1 < t_ratio_mod):
                t_ratio_mod = th1

    reset_hits: list[tuple[float, str]] = []
    for name, s in rst_sigs:
        if len(s.t) >= 2:
            step = np.diff(s.y.astype(np.int64)) % 256
            for i in np.flatnonzero(step > 0) + 1:
                if t0 <= s.t[i] <= t1:
                    reset_hits.append((float(s.t[i]), name))

    if max_ratio > 2.0 and reset_hits:
        t_e = min([t_ratio_hi, *(t for t, _ in reset_hits)])
        strong_times.append(t_e)
        evidence.append(
            f"EKF innovation test ratio peaked at {max_ratio:.1f} with mid-air "
            f"{', '.join(sorted({n for _, n in reset_hits}))} reset(s) around t = {t_e:.1f} s."
        )
        status, score = "strong", max(score, 85.0)
    elif max_ratio > 2.5 and t_ratio_hi is not None:
        strong_times.append(t_ratio_hi)
        evidence.append(
            f"EKF innovation test ratio spiked to {max_ratio:.1f} at t = {t_ratio_hi:.1f} s."
        )
        status, score = "strong", max(score, 80.0)
    elif max_ratio > 1.0 or reset_hits:
        t_e = min([t for t in [t_ratio_mod, *(t for t, _ in reset_hits)] if t is not None])
        possible_times.append(t_e)
        parts = []
        if max_ratio > 1.0:
            parts.append(f"test ratio peaked at {max_ratio:.1f}")
        if reset_hits:
            parts.append(f"reset(s): {', '.join(sorted({n for _, n in reset_hits}))}")
        evidence.append(f"EKF {', '.join(parts)} at t = {t_e:.1f} s.")
        if status == "ruled_out":
            status, score = "possible", max(score, 55.0)

    if dr is not None:
        tf, yf = _slice(dr, t0, t1)
        th = _first_true(tf, yf > 0)
        if th is not None:
            evidence.append(f"EKF entered inertial dead reckoning at t = {th:.1f} s.")
            possible_times.append(th)
            if status == "ruled_out":
                status, score = "possible", max(score, 55.0)

    for rej in rejects:
        if rej is None:
            continue
        tf, yf = _slice(rej, t0, t1)
        th = _first_true(tf, yf > 0)
        if th is not None and status == "ruled_out":
            evidence.append(f"EKF rejected aiding measurement at t = {th:.1f} s.")
            possible_times.append(th)
            status, score = "possible", max(score, 50.0)
            break

    if status == "ruled_out":
        summary = "Estimator innovation test ratios, resets, and validity flags stayed clean."
        first_t = None
    else:
        summary = " ".join(evidence)
        pick = strong_times if status == "strong" and strong_times else possible_times
        first_t = min(pick) if pick else onset.t_onset
    return _finalize(key, title, status, score, first_t, summary, signals,
                     plot_id if plot else None, metrics, onset), plot


# --- 4. GPS / magnetometer trouble ----------------------------------------------------------


def _eval_gps_mag(ctx: AnalysisContext, onset: Onset) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = "gps_mag", "GPS / magnetometer trouble", "crash.gps_mag"
    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    fix = sig(ctx, "gps.fix_type")
    sats = sig(ctx, "gps.satellites")
    eph = sig(ctx, "gps.eph")
    jam = sig(ctx, "gps.jamming_state")
    spoof = sig(ctx, "gps.spoofing_state")
    gps_stop = sig(ctx, "estimator.gps_data_stopped")
    gps_to = sig(ctx, "estimator.gps_fusion_timeout")
    mag_r = sig(ctx, "estimator.mag_test_ratio")
    mag_fault = sig(ctx, "estimator.cs_mag_fault")
    mag_dist = sig(ctx, "estimator.cs_mag_field_disturbed")
    mag_stop = sig(ctx, "estimator.stopping_mag_use")
    yaw_em = sig(ctx, "estimator.emergency_yaw_reset")
    mag_xyz = [sig(ctx, f"mag.{a}") for a in "xyz"]

    has_any = any(s is not None for s in (
        fix, sats, eph, jam, spoof, gps_stop, gps_to, mag_r, mag_fault, mag_dist,
        mag_stop, yaw_em, *mag_xyz,
    ))
    if not has_any:
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No GPS or magnetometer signals were logged.", [], None, {}, onset), None

    panels: list[PlotPanel] = []
    if fix is not None or sats is not None:
        g_refs = [s.name for s in (fix, sats) if s is not None]
        g_lbls = [n for n, s in (("fix_type", fix), ("satellites", sats)) if s is not None]
        panels.append(PlotPanel("GPS fix / sats", g_refs, g_lbls))
    if eph is not None:
        panels.append(PlotPanel("GPS eph [m]", [eph.name], ["eph"]))
    if mag_r is not None:
        panels.append(PlotPanel("Mag / hdg test ratio", [mag_r.name], ["mag_test_ratio"]))
    elif all(m is not None for m in mag_xyz):
        panels.append(PlotPanel("Magnetometer [G]", [m.name for m in mag_xyz], ["x", "y", "z"]))
    plot = PlotSpec(plot_id, "crash", "GPS & magnetometer health", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    severe_times: list[float] = []
    mild_times: list[float] = []
    gps_severe, mag_severe, mild = False, False, False

    for fs, lbl in ((gps_stop, "EKF GPS data stopped"), (gps_to, "EKF GPS fusion timeout")):
        if fs is not None:
            tf, yf = _slice(fs, t0, t1)
            th = _first_true(tf, yf > 0)
            if th is not None:
                evidence.append(f"{lbl} at t = {th:.1f} s.")
                severe_times.append(th)
                gps_severe = True

    if fix is not None:
        tf, yf = _slice(fix, t0, t1)
        th = _first_true(tf, yf < 3)
        if th is not None:
            metrics["gps_min_fix"] = float(np.min(yf))
            evidence.append(f"GPS fix dropped below 3D (min {int(np.min(yf))}) at t = {th:.1f} s.")
            severe_times.append(th)
            gps_severe = True

    if eph is not None:
        tf, yf = _slice(eph, t0, t1)
        ok = yf > 0
        if np.any(ok):
            mx = float(np.max(yf[ok]))
            metrics["gps_max_eph_m"] = round(mx, 2)
            th5 = _first_true(tf[ok], yf[ok] > 5.0)
            th3 = _first_true(tf[ok], yf[ok] > 3.0)
            if th5 is not None:
                evidence.append(f"GPS eph spiked to {mx:.1f} m at t = {th5:.1f} s.")
                severe_times.append(th5)
                gps_severe = True
            elif th3 is not None:
                evidence.append(f"GPS eph rose to {mx:.1f} m at t = {th3:.1f} s.")
                mild_times.append(th3)
                mild = True

    if sats is not None:
        tf, yf = _slice(sats, t0, t1)
        th = _first_true(tf, yf < 6)
        if th is not None:
            metrics["gps_min_sats"] = float(np.min(yf))
            evidence.append(f"GPS satellites dropped to {int(np.min(yf))} at t = {th:.1f} s.")
            mild_times.append(th)
            mild = True

    for js, lbl in ((jam, "GPS jamming"), (spoof, "GPS spoofing")):
        if js is not None:
            tf, yf = _slice(js, t0, t1)
            th = _first_true(tf, yf >= 2)
            if th is not None:
                evidence.append(f"{lbl} indicator reached {int(np.max(yf))} at t = {th:.1f} s.")
                severe_times.append(th)
                gps_severe = True

    for ms, lbl in (
        (mag_fault, "EKF magnetometer fault"),
        (mag_stop, "EKF stopped magnetometer fusion"),
        (yaw_em, "EKF emergency yaw reset"),
    ):
        if ms is not None:
            tf, yf = _slice(ms, t0, t1)
            th = _first_true(tf, yf > 0)
            if th is not None:
                evidence.append(f"{lbl} at t = {th:.1f} s.")
                severe_times.append(th)
                mag_severe = True

    if mag_r is not None:
        tf, yf = _slice(mag_r, t0, t1)
        if len(yf):
            pk = float(np.max(yf))
            metrics["mag_test_ratio_max"] = round(pk, 2)
            th2 = _first_true(tf, yf > 2.0)
            th1 = _first_true(tf, yf > 1.0)
            if th2 is not None:
                evidence.append(
                    f"Magnetometer/heading test ratio peaked at {pk:.1f} at t = {th2:.1f} s."
                )
                severe_times.append(th2)
                mag_severe = True
            elif th1 is not None:
                evidence.append(
                    f"Magnetometer/heading test ratio rose to {pk:.1f} at t = {th1:.1f} s."
                )
                mild_times.append(th1)
                mild = True

    if mag_dist is not None:
        tf, yf = _slice(mag_dist, t0, t1)
        th = _first_true(tf, yf > 0)
        if th is not None:
            evidence.append(f"EKF flagged magnetic field disturbance at t = {th:.1f} s.")
            mild_times.append(th)
            mild = True

    if all(m is not None for m in mag_xyz):
        tm = mag_xyz[0].t
        norm = np.sqrt(sum(m.y.astype(np.float64) ** 2 for m in mag_xyz))
        spans = air(ctx)
        base_m = (labels(tm, spans) >= 0) & (tm < onset.t_onset - 4.0) & np.isfinite(norm)
        win_m = (tm >= t0) & (tm <= t1) & np.isfinite(norm)
        if np.sum(base_m) >= 5 and np.any(win_m):
            b0 = float(np.median(norm[base_m]))
            if b0 > 0.05:
                rel = np.abs(norm[win_m] - b0) / b0
                th = _first_true(tm[win_m], rel > 0.30)
                if th is not None:
                    evidence.append(
                        f"Magnetic field norm jumped {100.0 * float(np.max(rel)):.0f}% "
                        f"from baseline at t = {th:.1f} s."
                    )
                    severe_times.append(th)
                    mag_severe = True

    if not evidence:
        return _finalize(key, title, "ruled_out", 0.0, None,
                         "GPS quality and magnetometer health stayed nominal.",
                         signals, plot_id if plot else None, metrics, onset), plot

    pick = severe_times if severe_times else mild_times
    first_t = min(pick) if pick else onset.t_onset
    mode = nav_mode_at(ctx, first_t)
    metrics["mode_at_anomaly"] = mode or None
    if mag_severe or (gps_severe and mode in _GPS_MODES):
        status, score = "strong", 84.0 if mode in _GPS_MODES else 81.0
    elif gps_severe or mild:
        status, score = "possible", 54.0
    else:
        status, score = "ruled_out", 0.0
    if mode:
        evidence.append(f"(Mode at anomaly: {mode}.)")
    return _finalize(key, title, status, score, first_t, " ".join(evidence), signals,
                     plot_id if plot else None, metrics, onset), plot


# --- 5. Vibration / IMU clipping or failover ------------------------------------------------


def _eval_vibration_imu(ctx: AnalysisContext, onset: Onset) -> tuple[Suspect, PlotSpec | None]:
    key, title = "vibration_imu", "Excessive vibration / IMU clipping"
    plot_id = "crash.vibration_imu"
    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    vib_refs = topic_map.resolve_all(ctx.log, "imu.accel_vibration_metric")
    clip_refs = [
        r for i in range(3) for r in topic_map.resolve_all(ctx.log, f"imu.accel_clipping{i}")
    ]
    gclip_refs = [
        r for i in range(3) for r in topic_map.resolve_all(ctx.log, f"imu.gyro_clipping{i}")
    ]
    fs_clip = sig(ctx, "estimator.fs_bad_acc_clipping")
    failover = sig(ctx, "estimator.instance_changed_count")
    incons = sig(ctx, "imu.accel_inconsistency0")

    if not vib_refs and not clip_refs and not gclip_refs and fs_clip is None and failover is None:
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No IMU vibration, clipping, or consistency signals were logged.",
                         [], None, {}, onset), None

    panels: list[PlotPanel] = []
    if vib_refs:
        panels.append(PlotPanel("Accel vibration [m/s^2]", vib_refs,
                                [f"IMU{i}" for i in range(len(vib_refs))]))
    if clip_refs:
        c3 = clip_refs[:3]
        panels.append(PlotPanel("Accel clipping", c3, ["x", "y", "z"][:len(c3)]))
    plot = PlotSpec(plot_id, "crash", "IMU vibration & clipping", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    strong_times: list[float] = []
    possible_times: list[float] = []
    status, score = "ruled_out", 0.0

    max_vib = 0.0
    t_vib60: float | None = None
    t_vib30: float | None = None
    for ref in vib_refs:
        s = ctx.log.signal(ref)
        tv, yv = _slice(s, t0, t1)
        if len(yv):
            pk = float(np.max(yv))
            max_vib = max(max_vib, pk)
            h60 = _first_true(tv, yv > 60.0)
            h30 = _first_true(tv, yv > 30.0)
            if h60 is not None and (t_vib60 is None or h60 < t_vib60):
                t_vib60 = h60
            if h30 is not None and (t_vib30 is None or h30 < t_vib30):
                t_vib30 = h30
    if vib_refs:
        metrics["max_vibration_m_s2"] = round(max_vib, 1)

    clip_inc = 0
    t_clip: float | None = None
    for ref in (*clip_refs, *gclip_refs):
        s = ctx.log.signal(ref)
        if len(s.t) >= 2:
            step = np.diff(s.y.astype(np.int64))
            hit = (step > 0) & (s.t[1:] >= t0) & (s.t[1:] <= t1)
            if np.any(hit):
                clip_inc += int(step[hit].sum())
                th = float(s.t[1:][hit][0])
                if t_clip is None or th < t_clip:
                    t_clip = th
    metrics["clip_count_in_window"] = float(clip_inc)

    if t_vib60 is not None:
        evidence.append(
            f"Accelerometer vibration exceeded 60 m/s^2 (peak {max_vib:.1f}) "
            f"at t = {t_vib60:.1f} s."
        )
        strong_times.append(t_vib60)
        status, score = "strong", max(score, 83.0)
    elif t_vib30 is not None:
        evidence.append(f"Elevated vibration ({max_vib:.1f} m/s^2) at t = {t_vib30:.1f} s.")
        possible_times.append(t_vib30)
        status, score = "possible", max(score, 52.0)

    if clip_inc > 0 and t_clip is not None:
        evidence.append(f"IMU clipped {clip_inc} times starting at t = {t_clip:.1f} s.")
        t_fs_clip: float | None = None
        if fs_clip is not None:
            tfc, yfc = _slice(fs_clip, t0, t1)
            t_fs_clip = _first_true(tfc, yfc > 0)
        # Only upgrade clipping to strong if elevated vibration or fs_clip occurred around t_clip
        if t_fs_clip is not None or (t_vib30 is not None and t_vib30 <= t_clip + 1.0):
            strong_times.append(max(t_clip, t_fs_clip or t_vib30 or t_clip))
            status, score = "strong", max(score, 82.0)
        elif status == "ruled_out":
            possible_times.append(t_clip)
            status, score = "possible", max(score, 50.0)

    if failover is not None and len(failover.t) >= 2:
        step = np.diff(failover.y.astype(np.int64))
        hit = (step > 0) & (failover.t[1:] >= t0) & (failover.t[1:] <= t1)
        if np.any(hit):
            th = float(failover.t[1:][hit][0])
            evidence.append(f"EKF switched primary IMU instance at t = {th:.1f} s.")
            strong_times.append(th)
            status, score = "strong", max(score, 82.0)

    if incons is not None:
        ti, yi = _slice(incons, t0, t1)
        th = _first_true(ti, yi > 5.0)
        if th is not None:
            evidence.append(
                f"IMU accelerometer inconsistency peaked at {float(np.max(yi)):.1f} m/s^2 "
                f"at t = {th:.1f} s."
            )
            strong_times.append(th)
            status, score = "strong", max(score, 80.0)

    if status == "ruled_out":
        summary = f"IMU vibration stayed below 30 m/s^2 (peak {max_vib:.1f}) with no clipping."
        first_t = None
    else:
        summary = " ".join(evidence)
        pick = strong_times if status == "strong" and strong_times else possible_times
        first_t = min(pick) if pick else onset.t_onset
    return _finalize(key, title, status, score, first_t, summary, signals,
                     plot_id if plot else None, metrics, onset), plot


# --- 6. RC / GCS link loss ------------------------------------------------------------------


def _eval_link_loss(ctx: AnalysisContext, onset: Onset) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = "link_loss", "RC / GCS link loss", "crash.link_loss"
    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    rc = sig(ctx, "rc.signal_lost")
    gcs = sig(ctx, "link.gcs_lost")
    nav = sig(ctx, "status.nav_state")
    if rc is None and gcs is None:
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No RC or GCS link status signals were logged.", [], None, {}, onset), None

    panels: list[PlotPanel] = []
    l_refs = [s.name for s in (rc, gcs) if s is not None]
    l_lbls = [n for n, s in (("RC lost", rc), ("GCS lost", gcs)) if s is not None]
    panels.append(PlotPanel("Link lost (1 = lost)", l_refs, l_lbls))
    if nav is not None:
        panels.append(PlotPanel("Nav state", [nav.name], ["nav_state"]))
    plot = PlotSpec(plot_id, "crash", "RC & GCS link status", panels, _plot_win(onset, end))
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    times: list[float] = []
    for s, lbl in ((rc, "RC link lost"), (gcs, "GCS / data link lost")):
        if s is None:
            continue
        ts, ys = _slice(s, t0, t1)
        th = _first_true(ts, ys > 0)
        if th is not None:
            evidence.append(f"{lbl} at t = {th:.1f} s.")
            times.append(th)

    if not evidence:
        return _finalize(key, title, "ruled_out", 0.0, None,
                         "RC and GCS links stayed connected through the incident window.",
                         signals, plot_id, {}, onset), plot

    first_t = min(times)
    # Check whether a failsafe or failsafe mode switch accompanied the link loss
    has_fs = any(tr.kind == "failsafe" for tr in onset.triggers)
    if nav is not None and not has_fs:
        tn, yn = _slice(nav, first_t, t1)
        has_fs = any(topic_map.nav_state_name(int(v)) in _FAILSAFE_MODES for v in yn)
    if has_fs:
        status, score = "strong", 82.0
    else:
        status, score = "possible", 48.0
    return _finalize(key, title, status, score, first_t, " ".join(evidence), signals,
                     plot_id, {"failsafe_followed": float(has_fs)}, onset), plot


# --- 7. Pilot input / kill-switch / disarm in air -------------------------------------------


def _eval_pilot_input(ctx: AnalysisContext, onset: Onset) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = "pilot_input", "Pilot input / kill-switch", "crash.pilot_input"
    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    ks = sig(ctx, "switches.kill_switch")
    lock = sig(ctx, "armed.manual_lockdown")
    dr = sig(ctx, "status.disarming_reason")
    sticks = {a: sig(ctx, f"stick.{a}") for a in ("roll", "pitch", "yaw", "throttle")}
    kill_words = ("kill-switch", "kill switch", "flight termination")
    kill_msgs = [
        m for m in ctx.log.messages
        if t0 <= m.t <= t1 and any(w in m.text.lower() for w in kill_words)
    ]

    if ks is None and lock is None and dr is None and not any(sticks.values()) and not kill_msgs:
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No manual control stick or kill-switch signals were logged.",
                         [], None, {}, onset), None

    panels: list[PlotPanel] = []
    s_present = [(a, s) for a, s in sticks.items() if s is not None]
    if s_present:
        panels.append(PlotPanel("Manual sticks", [s.name for _, s in s_present],
                                [a for a, _ in s_present]))
    sw_refs = [s.name for s in (ks, lock) if s is not None]
    sw_lbls = [n for n, s in (("kill_switch", ks), ("manual_lockdown", lock)) if s is not None]
    if sw_refs:
        panels.append(PlotPanel("Kill / lockdown", sw_refs, sw_lbls))
    plot = PlotSpec(plot_id, "crash", "Pilot stick & kill-switch input", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    strong_times: list[float] = []
    possible_times: list[float] = []
    status, score = "ruled_out", 0.0

    if ks is not None:
        ts, ys = _slice(ks, t0, t1)
        th = _first_true(ts, ys == _SWITCH_ON)
        if th is not None:
            evidence.append(f"Kill switch switched ON in air at t = {th:.1f} s.")
            strong_times.append(th)
            status, score = "strong", max(score, 93.0)
    if lock is not None:
        ts, ys = _slice(lock, t0, t1)
        th = _first_true(ts, ys > 0)
        if th is not None:
            evidence.append(f"Manual lockdown engaged at t = {th:.1f} s.")
            strong_times.append(th)
            status, score = "strong", max(score, 93.0)
    if dr is not None and len(dr.t) >= 2:
        vals = dr.y.astype(np.int64)
        is_kill = np.isin(vals, _DISARM_KILL_REASONS)
        changed = np.concatenate([[False], is_kill[1:] & (vals[1:] != vals[:-1])])
        in_w = (dr.t >= t0) & (dr.t <= t1)
        th = _first_true(dr.t, changed & in_w)
        if th is not None:
            evidence.append(f"Disarming reason transitioned to kill/lockdown at t = {th:.1f} s.")
            strong_times.append(th)
            status, score = "strong", max(score, 92.0)
    if kill_msgs:
        m0 = min(kill_msgs, key=lambda m: m.t)
        evidence.append(f"Autopilot logged '{m0.text}' at t = {m0.t:.1f} s.")
        strong_times.append(float(m0.t))
        status, score = "strong", max(score, 92.0)

    # Stick deflections near onset ([t_onset - 3, t_onset + 0.5])
    st_lo, st_hi = max(t0, onset.t_onset - 3.0), min(t1, onset.t_onset + 0.5)
    mode = nav_mode_at(ctx, onset.t_onset)
    for ax in ("roll", "pitch"):
        s = sticks[ax]
        if s is None:
            continue
        ts, ys = _slice(s, st_lo, st_hi)
        if len(ys):
            pk = float(np.max(np.abs(ys)))
            metrics[f"stick_{ax}_max"] = round(pk, 2)
            th_hi = sustained_start(ts, np.abs(ys) > 0.85, 0.25)
            th_mod = sustained_start(ts, np.abs(ys) > 0.70, 0.25)
            if th_hi is not None and mode in _MANUAL_STICK_MODES:
                evidence.append(
                    f"Extreme manual {ax} stick ({pk:.2f}) in {mode} at t = {th_hi:.1f} s."
                )
                strong_times.append(th_hi)
                status, score = "strong", max(score, 82.0)
            elif th_mod is not None and status == "ruled_out":
                evidence.append(f"Large {ax} stick input ({pk:.2f}) at t = {th_mod:.1f} s.")
                possible_times.append(th_mod)
                status, score = "possible", max(score, 48.0)

    thr = sticks["throttle"]
    if thr is not None and mode in _MANUAL_STICK_MODES:
        all_thr = thr.y.astype(np.float64)
        all_thr = all_thr[np.isfinite(all_thr)]
        # PX4 v1.14+ ManualControlSetpoint.throttle is [-1, 1] (-1 = 0 %, 0 = 50 %);
        # older logs or synthetic [0, 1] stay >= 0.
        cut_thresh = -0.90 if (len(all_thr) and float(np.min(all_thr)) < -0.05) else 0.05
        ts, ys = _slice(thr, st_lo, st_hi)
        th_cut = sustained_start(ts, ys < cut_thresh, 0.5)
        if th_cut is not None:
            evidence.append(f"Throttle cut below 5% in {mode} at t = {th_cut:.1f} s.")
            strong_times.append(th_cut)
            status, score = "strong", max(score, 82.0)

    if status == "ruled_out":
        summary = "No kill-switch activation or extreme manual stick input near onset."
        first_t = None
    else:
        summary = " ".join(evidence)
        pick = strong_times if status == "strong" and strong_times else possible_times
        first_t = min(pick) if pick else onset.t_onset
    return _finalize(key, title, status, score, first_t, summary, signals,
                     plot_id if plot else None, metrics, onset), plot


# --- 8. Offboard setpoint jump or stream loss -----------------------------------------------


def _eval_offboard_command(ctx: AnalysisContext, onset: Onset) -> tuple[Suspect, PlotSpec | None]:
    key, title = "offboard_command", "Offboard command jump / stream loss"
    plot_id = "crash.offboard"
    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    nav = sig(ctx, "status.nav_state")
    ob_lost = sig(ctx, "failsafe.offboard_lost")
    hb = sig(ctx, "offboard.heartbeat")
    t_pos = [sig(ctx, f"trajectory_setpoint.{a}") for a in "xyz"]
    t_vel = [sig(ctx, f"trajectory_setpoint.v{a}") for a in "xyz"]
    r_sps = [sig(ctx, f"rate.{a}.setpoint") for a in ("roll", "pitch", "yaw")]

    if nav is None and ob_lost is None and hb is None:
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No flight mode or offboard control signals were logged.",
                         [], None, {}, onset), None

    # Build exact OFFBOARD mode spans overlapping [t_onset - 5, t_event + 1] so offboard checks
    # NEVER fire on pre-OFFBOARD or post-OFFBOARD samples (where PX4 keeps offboard_lost = 1).
    ob_spans = [
        (max(seg.t0, t0), min(seg.t1, t1))
        for seg in ctx.segments.in_mode("OFFBOARD")
        if seg.t1 >= onset.t_onset - 5.0 and seg.t0 <= onset.t_event + 1.0
        and min(seg.t1, t1) > max(seg.t0, t0)
    ]
    if not ob_spans:
        return _finalize(key, title, "ruled_out", 0.0, None,
                         "Vehicle was not in OFFBOARD mode near onset.", [], None, {}, onset), None

    panels: list[PlotPanel] = []
    if any(t_vel):
        vs = [s for s in t_vel if s is not None]
        panels.append(PlotPanel("Trajectory vel sp [m/s]", [s.name for s in vs],
                                ["vx", "vy", "vz"][:len(vs)]))
    if any(t_pos):
        ps = [s for s in t_pos if s is not None]
        panels.append(PlotPanel("Trajectory pos sp [m]", [s.name for s in ps],
                                ["x", "y", "z"][:len(ps)]))
    if hb is not None:
        panels.append(PlotPanel("Offboard heartbeat", [hb.name], ["heartbeat"]))
    plot = PlotSpec(plot_id, "crash", "Offboard setpoint stream", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    strong_times: list[float] = []
    possible_times: list[float] = []
    status, score = "ruled_out", 0.0

    # Restrict ob_lost strictly to timestamps inside OFFBOARD spans (plus a 0.2 s exit margin
    # so PX4's own OFFBOARD->failsafe exit sample caused by offboard loss is still captured).
    ob_loss_spans = [(a, min(end, b + 0.2)) for a, b in ob_spans]
    if ob_lost is not None:
        ts, ys = _slice(ob_lost, t0, t1)
        in_ob = labels(ts, ob_loss_spans) >= 0
        th = _first_true(ts, in_ob & (ys > 0))
        if th is not None:
            evidence.append(f"Offboard control signal lost at t = {th:.1f} s.")
            strong_times.append(th)
            status, score = "strong", max(score, 86.0)

    if hb is not None:
        max_gap = 0.0
        for a, b in ob_spans:
            thb, _ = _slice(hb, max(a, onset.t_onset - 5.0), b)
            if len(thb) >= 2:
                gaps = np.diff(thb)
                mx = float(np.max(gaps))
                max_gap = max(max_gap, mx)
                if mx > 0.5:
                    i = int(np.flatnonzero(gaps > 0.5)[0])
                    tg = float(thb[i])
                    evidence.append(
                        f"Offboard heartbeat gap of {mx:.2f} s starting at t = {tg:.1f} s."
                    )
                    strong_times.append(tg)
                    status, score = "strong", max(score, 85.0)
                elif mx > 0.25 and status == "ruled_out":
                    i = int(np.flatnonzero(gaps > 0.25)[0])
                    tg = float(thb[i])
                    evidence.append(f"Offboard stream jitter ({mx:.2f} s gap) at t = {tg:.1f} s.")
                    possible_times.append(tg)
                    status, score = "possible", max(score, 52.0)
        if max_gap > 0.0:
            metrics["max_offboard_gap_s"] = round(max_gap, 3)

    # Check setpoint jumps strictly inside each OFFBOARD span (trimming 0.2 s at mode entry)
    j_lo, j_hi = max(t0, onset.t_onset - 3.0), min(t1, onset.t_onset + 0.5)
    for sigs, thresh_hi, thresh_mod, unit, lbl in (
        (t_pos, 5.0, 2.0, "m", "position setpoint"),
        (t_vel, 5.0, 2.5, "m/s", "velocity setpoint"),
        (r_sps, 3.0, 1.8, "rad/s", "rate setpoint"),
    ):
        for s in sigs:
            if s is None:
                continue
            found_jump = False
            for a, b in ob_spans:
                lo_s, hi_s = max(a + 0.2, j_lo), min(b, j_hi)
                if hi_s <= lo_s:
                    continue
                ts, ys = _slice(s, lo_s, hi_s)
                if len(ys) < 2:
                    continue
                dy = np.abs(np.diff(ys))
                pk = float(np.max(dy))
                if pk > thresh_hi:
                    tg = float(ts[int(np.flatnonzero(dy > thresh_hi)[0]) + 1])
                    evidence.append(
                        f"Abrupt offboard {lbl} jump ({pk:.1f} {unit}) at t = {tg:.1f} s."
                    )
                    strong_times.append(tg)
                    status, score = "strong", max(score, 84.0)
                    found_jump = True
                    break
                if pk > thresh_mod and status == "ruled_out":
                    tg = float(ts[int(np.flatnonzero(dy > thresh_mod)[0]) + 1])
                    evidence.append(f"Offboard {lbl} step ({pk:.1f} {unit}) at t = {tg:.1f} s.")
                    possible_times.append(tg)
                    status, score = "possible", max(score, 52.0)
                    found_jump = True
                    break
            if found_jump:
                break

    if status == "ruled_out":
        return _finalize(key, title, "ruled_out", 0.0, None,
                         "Offboard stream stayed steady with no setpoint jumps.",
                         signals, plot_id if plot else None, metrics, onset), plot
    pick = strong_times if status == "strong" and strong_times else possible_times
    return _finalize(key, title, status, score, min(pick) if pick else onset.t_onset,
                     " ".join(evidence), signals, plot_id if plot else None, metrics, onset), plot


# --- 9. Control saturation / tuning instability (oscillation) -------------------------------


def _eval_control_instability(
    ctx: AnalysisContext, onset: Onset
) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = (
        "control_instability", "Control oscillation / tuning instability", "crash.instability"
    )
    if ctx.vehicle.vehicle_class not in ("multicopter", "vtol"):
        return _finalize(key, title, "not_checked", 0.0, None,
                         "Applies to multicopter and VTOL logs.", [], None, {}, onset), None

    end = float(ctx.log.duration_s)
    t0 = max(0.0, onset.t_onset - 4.0)
    t1 = min(end, max(onset.t_event, onset.t_onset) + 1.5)
    pairs = [
        (ax, sig(ctx, f"rate.{ax}.measured"), sig(ctx, f"rate.{ax}.setpoint"))
        for ax in ("roll", "pitch")
    ]
    valid_pairs = [(ax, m, sp) for ax, m, sp in pairs if m is not None and sp is not None]
    if not valid_pairs:
        return _finalize(
            key, title, "not_checked", 0.0, None,
            "No rate and rate setpoint signals were logged.", [], None, {}, onset,
        ), None

    motors = _norm_motors(ctx)
    panels = [
        PlotPanel(f"{ax} rate [rad/s]", [m.name, sp.name], ["measured", "setpoint"])
        for ax, m, sp in valid_pairs
    ]
    if motors:
        panels.append(PlotPanel("Motor command", [m.name for m in motors],
                                [f"M{i + 1}" for i in range(len(motors))]))
    plot = PlotSpec(plot_id, "crash", "Rate oscillation & control instability", panels,
                    _plot_win(onset, end))
    signals = [s for p in panels for s in p.signals]

    best_cross = 0
    best_p2p = 0.0
    best_ax = ""
    t_osc: float | None = None
    for ax, m, sp in valid_pairs:
        tm, ym = _slice(m, t0, t1)
        if len(tm) < 10:
            continue
        err = ym - _interp_held(sp, tm, 0.5)
        ok = np.isfinite(err)
        if np.sum(ok) < 10:
            continue
        te, ye = tm[ok], err[ok]
        # Count significant sign reversals (peaks >= 0.4 rad/s alternating in sign)
        sig_mask = np.abs(ye) >= 0.4
        if np.sum(sig_mask) >= 4:
            te_sig = te[sig_mask]
            signs = np.sign(ye[sig_mask])
            reversals = np.flatnonzero(signs[1:] != signs[:-1])
            n_cross = len(reversals)
            p2p = float(np.max(ye) - np.min(ye))
            if (n_cross, p2p) > (best_cross, best_p2p):
                best_cross, best_p2p, best_ax = n_cross, p2p, ax
                if n_cross >= 3:
                    t_osc = float(te_sig[reversals[0]])

    banging = _motor_banging_oscillation(ctx, t0, t1)
    metrics: dict[str, float | str | list[int] | None] = {
        "oscillation_reversals": float(best_cross),
        "rate_error_p2p_rad_s": round(best_p2p, 2),
        "opposing_motors_banging": float(banging),
    }
    if best_cross >= 4 and best_p2p > 2.0 and banging:
        summary = (
            f"Sign-reversing {best_ax} rate oscillation ({best_cross} reversals, "
            f"{best_p2p:.1f} rad/s peak-to-peak) with opposing motors banging 0..1 "
            f"starting at t = {t_osc:.1f} s."
        )
        return _finalize(key, title, "strong", 88.0, t_osc, summary, signals, plot_id,
                         metrics, onset), plot
    if best_cross >= 3 and best_p2p > 1.2:
        summary = (
            f"Sustained {best_ax} rate oscillation ({best_cross} reversals, "
            f"{best_p2p:.1f} rad/s peak-to-peak) near t = {t_osc:.1f} s."
        )
        return _finalize(key, title, "possible", 54.0, t_osc, summary, signals, plot_id,
                         metrics, onset), plot
    return _finalize(key, title, "ruled_out", 0.0, None,
                     "No growing sign-reversing rate oscillation detected before onset.",
                     signals, plot_id, metrics, onset), plot


# --- 10. Fixed-wing stall / airspeed loss or pitot fault ------------------------------------


def _eval_stall_airspeed(
    ctx: AnalysisContext, onset: Onset
) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = (
        "stall_airspeed", "Stall / airspeed loss or pitot fault", "crash.stall_airspeed"
    )
    if ctx.vehicle.vehicle_class not in ("fixed_wing", "vtol"):
        return _finalize(key, title, "not_checked", 0.0, None,
                         "Applies to fixed-wing and VTOL cruise logs.", [], None, {}, onset), None

    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    vtol_cruise_spans: list[tuple[float, float]] | None = None
    if ctx.vehicle.vehicle_class == "vtol":
        cruise = ctx.segments.phase_spans("cruise")
        overlap = [(max(a, t0), min(b, t1)) for a, b in cruise if min(b, t1) > max(a, t0)]
        if not overlap:
            return _finalize(
                key, title, "ruled_out", 0.0, None,
                "Incident did not occur in fixed-wing cruise; "
                "aerodynamic stall check applies to cruise.",
                [], None, {}, onset,
            ), None
        vtol_cruise_spans = overlap
    # Use raw logged signal name for plot reference, while comparing CAS/IAS to FW_AIRSPD_* (CAS).
    raw_as = (
        sig(ctx, "air.calibrated_airspeed")
        or sig(ctx, "air.indicated_airspeed")
        or sig(ctx, "air.true_airspeed")
    )
    airspeed = _calibrated_airspeed(ctx)
    as_src = sig(ctx, "air.airspeed_source")
    vx, vy = sig(ctx, "velocity.x"), sig(ctx, "velocity.y")
    vz = sig(ctx, "velocity.z")
    if airspeed is None and as_src is None:
        return _finalize(key, title, "not_checked", 0.0, None,
                         "No airspeed sensor signals were logged.", [], None, {}, onset), None

    panels: list[PlotPanel] = []
    if raw_as is not None:
        panels.append(PlotPanel("Airspeed [m/s]", [raw_as.name], ["airspeed"]))
    if vz is not None:
        panels.append(PlotPanel("Down velocity [m/s]", [vz.name], ["vz"]))
    if as_src is not None:
        panels.append(PlotPanel("Airspeed source", [as_src.name], ["source"]))
    plot = PlotSpec(plot_id, "crash", "Airspeed & stall evidence", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    v_stall = float(ctx.log.params.get("FW_AIRSPD_STALL", 0.0))
    v_min = float(ctx.log.params.get("FW_AIRSPD_MIN", 0.0))
    stall_thr = v_stall if v_stall > 0 else (0.90 * v_min if v_min > 0 else 8.0)

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    strong_times: list[float] = []
    possible_times: list[float] = []
    status, score = "ruled_out", 0.0

    # A. Pitot / airspeed source dropped to invalid (<= 0) in flight (np.isfinite guarded)
    pitot_fault = False
    if as_src is not None and len(as_src.t) >= 2:
        ts_raw = np.asarray(as_src.t, dtype=np.float64)
        ys_raw = np.asarray(as_src.y, dtype=np.float64)
        fin = np.isfinite(ts_raw) & np.isfinite(ys_raw)
        if np.sum(fin) >= 2:
            ts_f = ts_raw[fin]
            vals = ys_raw[fin].astype(np.int64)
            bad = vals <= 0
            dropped = np.concatenate([[False], bad[1:] & (~bad[:-1])])
            in_w = (ts_f >= t0) & (ts_f <= t1)
            if vtol_cruise_spans is not None:
                in_w &= labels(ts_f, vtol_cruise_spans) >= 0
            th = _first_true(ts_f, dropped & in_w)
            if th is not None:
                evidence.append(f"Airspeed sensor source went invalid at t = {th:.1f} s.")
                strong_times.append(th)
                status, score = "strong", max(score, 92.0)
                pitot_fault = True

    # B. Airspeed dropout while groundspeed stays high (pitot blockage / icing) or stall
    if airspeed is not None:
        ta, ya = _slice(airspeed, t0, t1)
        if vtol_cruise_spans is not None and len(ta):
            keep_c = labels(ta, vtol_cruise_spans) >= 0
            ta, ya = ta[keep_c], ya[keep_c]
        if len(ya) >= 3:
            v_lo = float(np.min(ya))
            metrics["min_airspeed_m_s"] = round(v_lo, 2)
            metrics["stall_threshold_m_s"] = round(stall_thr, 2)

            th_pitot: float | None = None
            if vx is not None and vy is not None and len(vx.t) >= 2 and len(vy.t) >= 2:
                vx_ok = np.isfinite(vx.t) & np.isfinite(vx.y)
                vy_ok = np.isfinite(vy.t) & np.isfinite(vy.y)
                if np.sum(vx_ok) >= 2 and np.sum(vy_ok) >= 2:
                    tvx, yvx = vx.t[vx_ok], vx.y.astype(np.float64)[vx_ok]
                    tvy, yvy = vy.t[vy_ok], vy.y.astype(np.float64)[vy_ok]
                    in_v = (
                        (ta >= max(tvx[0], tvy[0]))
                        & (ta <= min(tvx[-1], tvy[-1]))
                    )
                    gs = np.hypot(np.interp(ta, tvx, yvx), np.interp(ta, tvy, yvy))
                    th_pitot = sustained_start(ta, in_v & (ya < 2.0) & (gs >= 8.0), 0.2)
                    if th_pitot is not None:
                        evidence.append(
                            f"Airspeed collapsed below 2 m/s while groundspeed stayed >= 8 m/s "
                            f"at t = {th_pitot:.1f} s (pitot failure / blockage)."
                        )
                        strong_times.append(th_pitot)
                        status, score = "strong", max(score, 91.0)
                        pitot_fault = True

            if not pitot_fault:
                th_stall = sustained_start(ta, ya < stall_thr, 0.25)
                if th_stall is not None:
                    evidence.append(
                        f"Airspeed fell below stall threshold {stall_thr:.1f} m/s "
                        f"(min {v_lo:.1f} m/s) at t = {th_stall:.1f} s."
                    )
                    strong_times.append(th_stall)
                    status, score = "strong", max(score, 89.0)
                elif v_min > 0:
                    th_low = sustained_start(ta, ya < v_min, 0.4)
                    if th_low is not None and status == "ruled_out":
                        evidence.append(
                            f"Airspeed dropped below FW_AIRSPD_MIN ({v_min:.1f} m/s, "
                            f"min {v_lo:.1f} m/s) at t = {th_low:.1f} s."
                        )
                        possible_times.append(th_low)
                        status, score = "possible", max(score, 58.0)

    if status == "ruled_out":
        summary = f"Airspeed stayed above {stall_thr:.1f} m/s with no pitot sensor fault."
        first_t = None
    else:
        summary = " ".join(evidence)
        pick = strong_times if status == "strong" and strong_times else possible_times
        first_t = min(pick) if pick else onset.t_onset
    return _finalize(key, title, status, score, first_t, summary, signals,
                     plot_id if plot else None, metrics, onset), plot


# --- 11. VTOL transition failure / premature handoff ----------------------------------------


def _eval_vtol_transition_failure(
    ctx: AnalysisContext, onset: Onset
) -> tuple[Suspect, PlotSpec | None]:
    key, title, plot_id = (
        "vtol_transition_failure", "VTOL transition failure / premature handoff",
        "crash.vtol_transition",
    )
    if ctx.vehicle.vehicle_class != "vtol":
        return _finalize(key, title, "not_checked", 0.0, None,
                         "Applies to VTOL logs.", [], None, {}, onset), None

    phases = ctx.segments.phases
    vtol_st = sig(ctx, "vtol.state")
    fw_fail = sig(ctx, "vtol.fw_system_failure")
    if not phases and vtol_st is None and fw_fail is None:
        return _finalize(
            key, title, "not_checked", 0.0, None,
            "No VTOL state or transition signals were logged.", [], None, {}, onset,
        ), None

    end = float(ctx.log.duration_s)
    t0, t1 = _win(ctx, onset, end)
    raw_as = (
        sig(ctx, "air.calibrated_airspeed")
        or sig(ctx, "air.indicated_airspeed")
        or sig(ctx, "air.true_airspeed")
    )
    airspeed = _calibrated_airspeed(ctx)
    pos_z = sig(ctx, "position.z")
    tilt = sig(ctx, "tiltrotor.tilt")

    panels: list[PlotPanel] = []
    if vtol_st is not None:
        panels.append(PlotPanel("VTOL state", [vtol_st.name], ["state"]))
    if raw_as is not None:
        panels.append(PlotPanel("Airspeed [m/s]", [raw_as.name], ["airspeed"]))
    if pos_z is not None:
        panels.append(PlotPanel("NED z [m]", [pos_z.name], ["z"]))
    if tilt is not None:
        panels.append(PlotPanel("Nacelle tilt", [tilt.name], ["tilt"]))
    plot = PlotSpec(plot_id, "crash", "VTOL transition evidence", panels,
                    _plot_win(onset, end)) if panels else None
    signals = [s for p in panels for s in p.signals]

    evidence: list[str] = []
    metrics: dict[str, float | str | list[int] | None] = {}
    strong_times: list[float] = []
    possible_times: list[float] = []
    status, score = "ruled_out", 0.0

    # A. PX4 VTOL fixed-wing / transition system failure flag
    if fw_fail is not None and len(fw_fail.t) >= 1:
        tf, yf = _slice(fw_fail, t0, t1)
        th = _first_true(tf, yf > 0)
        if th is not None:
            evidence.append(f"VTOL fixed-wing / transition failure flag raised at t = {th:.1f} s.")
            strong_times.append(th)
            status, score = "strong", max(score, 94.0)

    # B. Active or recently completed transition overlapping onset
    v_trans = float(ctx.log.params.get("VT_ARSP_TRANS", 0.0))
    if not (v_trans > 0):
        v_trans = float(ctx.log.params.get("FW_AIRSPD_MIN", 0.0))

    for i, seg in enumerate(phases):
        if seg.name not in ("transition_to_fw", "transition_to_mc"):
            continue
        nxt = phases[i + 1] if i + 1 < len(phases) else None
        in_or_near = (seg.t0 - 1.0 <= onset.t_onset <= seg.t1 + 3.0) or (
            seg.t1 >= t0 and seg.t0 <= t1
        )
        if not in_or_near:
            continue

        # Aborted front transition (returned directly to hover)
        if (
            seg.name == "transition_to_fw"
            and nxt is not None
            and nxt.name == "hover"
            and (nxt.t0 - seg.t1) <= 1.0
        ):
            evidence.append(
                f"Forward transition ({seg.t0:.1f}–{seg.t1:.1f} s) aborted back to hover."
            )
            strong_times.append(float(seg.t0))
            status, score = "strong", max(score, 90.0)

        # Low airspeed at forward transition handoff
        if seg.name == "transition_to_fw" and airspeed is not None and v_trans > 0:
            ta, ya = _slice(airspeed, max(seg.t0, seg.t1 - 0.5), min(end, seg.t1 + 2.0))
            if len(ya):
                v_lo = float(np.min(ya))
                metrics["transition_handoff_min_airspeed_m_s"] = round(v_lo, 2)
                if v_lo < 0.90 * v_trans:
                    evidence.append(
                        f"Forward transition handoff airspeed dropped to {v_lo:.1f} m/s "
                        f"(below 90 % of {v_trans:g} m/s)."
                    )
                    strong_times.append(float(ta[int(np.argmin(ya))]))
                    status, score = "strong", max(score, 89.0)

        # Large altitude loss during transition
        if pos_z is not None:
            tz, yz = _slice(pos_z, seg.t0, seg.t1)
            if len(yz) >= 2:
                loss = float(np.max(yz) - yz[0])  # NED z increases downward
                if loss >= 10.0:
                    metrics["transition_alt_loss_m"] = round(loss, 1)
                    evidence.append(
                        f"Vehicle lost {loss:.1f} m altitude during {seg.name} "
                        f"({seg.t0:.1f}–{seg.t1:.1f} s)."
                    )
                    strong_times.append(float(seg.t0))
                    status, score = "strong", max(score, 87.0)

        if seg.t0 <= onset.t_onset <= seg.t1 + 3.0 and status == "ruled_out":
            evidence.append(
                f"Incident onset occurred during/just after {seg.name} "
                f"({seg.t0:.1f}–{seg.t1:.1f} s)."
            )
            possible_times.append(float(seg.t0))
            status, score = "possible", max(score, 68.0)

    if status == "ruled_out":
        summary = "No VTOL transition failure or premature handoff near onset."
        first_t = None
    else:
        summary = " ".join(evidence)
        pick = strong_times if status == "strong" and strong_times else possible_times
        first_t = min(pick) if pick else onset.t_onset
    return _finalize(key, title, status, score, first_t, summary, signals,
                     plot_id if plot else None, metrics, onset), plot


# --- Orchestrator & ranking -----------------------------------------------------------------


def evaluate_suspects(
    ctx: AnalysisContext,
    onset: Onset,
    model_gap: ModelGap | None = None,
) -> tuple[list[Suspect], dict[str, PlotSpec]]:
    """Evaluate all crash suspects, apply temporal causality, and return ranked list + plots."""
    raw: list[tuple[Suspect, PlotSpec | None]] = [
        _eval_motor_failure(ctx, onset, model_gap),
        _eval_battery_sag(ctx, onset),
        _eval_estimator_divergence(ctx, onset),
        _eval_gps_mag(ctx, onset),
        _eval_vibration_imu(ctx, onset),
        _eval_link_loss(ctx, onset),
        _eval_pilot_input(ctx, onset),
        _eval_offboard_command(ctx, onset),
        _eval_control_instability(ctx, onset),
    ]
    if ctx.vehicle.vehicle_class in ("fixed_wing", "vtol"):
        raw.append(_eval_stall_airspeed(ctx, onset))
    if ctx.vehicle.vehicle_class == "vtol":
        raw.append(_eval_vtol_transition_failure(ctx, onset))
    suspects = [s for s, _ in raw]
    plots = {p.id: p for _, p in raw if p is not None}

    suspects.sort(key=lambda s: (
        _TIER_ORDER[s.status],
        _TIMING_ORDER[s.timing],
        -s.score,
        s.first_t if s.first_t is not None else math.inf,
        s.key,
    ))
    return suspects, plots
