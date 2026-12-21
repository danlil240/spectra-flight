"""Health findings: vibration, clipping, estimator resets, GPS, links, dropouts, battery."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from ... import topic_map
from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal, parse_ref
from .._common import Span as _Span
from .._common import labels as _labels
from .._common import sig as _sig
from ..base import AnalysisContext
from .flight import _hull, _min_voltage, _within

# --- thresholds ------------------------------------------------------------------------------
# The limits on vibration, clipping, GPS quality, link loss and dropouts are checks
# (engine/checks_default.yaml), not constants here: this module measures and describes.
WINDOW_HALF_S = 5.0  # evidence window: this far either side of the moment a finding is about
MAX_LISTED_PARAMS = 20  # task brief
# Estimator resets are routine near a takeoff or a landing (EKF2 yaw alignment, height-source
# switching: both real logs show them within about 10 s of one). A horizontal position or
# velocity reset in the air further than this from every takeoff and landing is not routine and
# raises the finding to a warning.
RESET_ROUTINE_S = 30.0

_RESET_COUNTERS = {
    "xy": "estimator.xy_reset_counter",
    "z": "estimator.z_reset_counter",
    "vxy": "estimator.vxy_reset_counter",
    "vz": "estimator.vz_reset_counter",
    "heading": "estimator.heading_reset_counter",
    "quat": "estimator.quat_reset_counter",
}
_CLIP_AXES = ("imu.accel_clipping0", "imu.accel_clipping1", "imu.accel_clipping2")


@dataclass
class _Check:
    findings: list[Finding]
    plots: list[PlotSpec] = field(default_factory=list)
    measures: dict[str, float] = field(default_factory=dict)


def _around(ctx: AnalysisContext, t: float) -> _Span:
    return (max(0.0, t - WINDOW_HALF_S), min(float(ctx.log.duration_s), t + WINDOW_HALF_S))


def _plot(fid: str, title: str, ylabel: str, signals: list[str], window: _Span) -> PlotSpec:
    return PlotSpec(f"{fid}.plot", "summary", title, [PlotPanel(ylabel, signals)], window)


def _first_hit(sig: Signal, hit: np.ndarray) -> float | None:
    """Time of the sample ending the first interval where `hit` holds."""
    return float(sig.t[1:][hit][0]) if hit.any() else None



# --- health findings -------------------------------------------------------------------------
def _vibration(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    refs = topic_map.resolve_all(ctx.log, "imu.accel_vibration_metric")
    best: tuple[float, float] | None = None  # (value, time), worst over the IMU instances
    for ref in refs:
        sig = ctx.log.signal(ref)
        y = sig.y.astype(np.float64)
        ok = (_labels(sig.t, air) >= 0) & np.isfinite(y)
        if ok.any():
            i = np.flatnonzero(ok)[np.argmax(y[ok])]
            if best is None or y[i] > best[0]:
                best = (float(y[i]), float(sig.t[i]))
    if best is None:
        return None
    value, t = best
    window = _around(ctx, t)
    fid = "summary.vibration"
    return _Check(
        [Finding(
            fid, "summary", "info", "Vibration level",
            f"Peak accelerometer vibration was {value:.1f} m/s^2 at {t:.1f} s.",
            value, "m/s^2", None, None, window, refs, f"{fid}.plot",
            measures={"summary.vibration_max_m_s2": 1.0},
        )],
        [_plot(fid, "Accelerometer vibration", "Vibration [m/s^2]", refs, window)],
        {"summary.vibration_max_m_s2": value},
    )


def _clipping(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    # IMU instance -> (reference, clips in flight, time of the first one) per axis counter.
    per_imu: dict[int, list[tuple[str, int, float | None]]] = {}
    for canonical in _CLIP_AXES:
        for ref in topic_map.resolve_all(ctx.log, canonical):
            sig = ctx.log.signal(ref)
            step = np.diff(sig.y.astype(np.int64))  # cumulative counter: a rise is new clips
            hit = (step > 0) & _within(_labels(sig.t, air))
            per_imu.setdefault(parse_ref(ref)[2], []).append(
                (ref, int(step[hit].sum()), _first_hit(sig, hit))
            )
    if not per_imu:
        return None
    worst = max(per_imu, key=lambda k: (sum(c for _, c, _ in per_imu[k]), -k))
    count = sum(c for _, c, _ in per_imu[worst])
    firsts = [f for rows in per_imu.values() for _, _, f in rows if f is not None]
    first = min(firsts) if firsts else None
    window = _around(ctx, first) if first is not None else _hull(ctx)
    refs = [ref for ref, _, _ in per_imu[worst]]
    fid = "summary.accel_clipping"
    detail = (
        f"The accelerometer clipped {count} times in flight, first at {first:.1f} s."
        if count and first is not None else "The accelerometer never clipped in flight."
    )
    return _Check(
        [Finding(
            fid, "summary", "info", "Accelerometer clipping", detail,
            float(count), "count", None, None, window, refs, f"{fid}.plot",
            measures={"summary.accel_clip_count": 1.0},
        )],
        [_plot(fid, "Accelerometer clipping counter", "Clip count", refs, window)],
        {"summary.accel_clip_count": float(count)},
    )


def _resets(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    # kind -> (reference, times of the resets that happened in flight)
    found: dict[str, tuple[str, list[float]]] = {}
    for kind, canonical in _RESET_COUNTERS.items():
        sig = _sig(ctx, canonical)
        if sig is None:
            continue
        step = np.diff(sig.y.astype(np.int64)) % 256  # the counters are uint8 and wrap
        hit = (step > 0) & _within(_labels(sig.t, air))
        found[kind] = (sig.name, [float(t) for t in sig.t[1:][hit]])
    if not found:
        return None
    end = float(ctx.log.duration_s)
    # takeoffs, and landings (a span that runs to the log's end did not land)
    anchors = [t0 for t0, _ in air] + [t1 for _, t1 in air if t1 < end - 1e-6]
    odd = sorted(
        t for kind in ("xy", "vxy") if kind in found for t in found[kind][1]
        if all(abs(t - a) > RESET_ROUTINE_S for a in anchors)
    )
    every = sorted(t for _, times in found.values() for t in times)
    count = len(every)
    focus = odd[0] if odd else (every[0] if every else None)
    window = _around(ctx, focus) if focus is not None else _hull(ctx)
    refs = [ref for ref, _ in found.values()]
    parts = ", ".join(f"{len(times)} {kind}" for kind, (_, times) in found.items())
    detail = f"Estimator resets in flight: {parts}."
    if odd:
        detail += (
            f" A horizontal reset at {odd[0]:.1f} s is more than {RESET_ROUTINE_S:g} s from "
            "every takeoff and landing."
        )
    elif count:
        detail += " None is a horizontal reset away from a takeoff or landing."
    fid = "summary.estimator_resets"
    return _Check(
        [Finding(
            fid, "summary", "warning" if odd else "info", "Estimator resets", detail,
            float(count), "count", None, None, window, refs, f"{fid}.plot",
        )],
        [_plot(fid, "Estimator reset counters", "Reset counter", refs, window)],
    )


def _gps(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    findings: list[Finding] = []
    plots: list[PlotSpec] = []
    measures: dict[str, float] = {}
    for canonical, key, title, unit, worst_is_min, measure in (
        ("gps.fix_type", "fix_type", "GPS fix type", "", True, "summary.gps_min_fix_type"),
        ("gps.satellites", "satellites", "GPS satellites", "satellites", True,
         "summary.gps_min_satellites"),
        ("gps.eph", "eph", "GPS horizontal accuracy", "m", False, "summary.gps_max_eph_m"),
    ):
        sig = _sig(ctx, canonical)
        if sig is None:
            continue
        y = sig.y.astype(np.float64)
        ok = (_labels(sig.t, air) >= 0) & np.isfinite(y)
        if key == "eph":
            ok &= y > 0  # an eph of 0 is "not reported" (RTK receivers), not perfect accuracy
        if not ok.any():
            continue
        i = np.flatnonzero(ok)[np.argmin(y[ok]) if worst_is_min else np.argmax(y[ok])]
        value, t = float(y[i]), float(sig.t[i])
        fid = f"summary.gps.{key}"
        window = _around(ctx, t)
        findings.append(Finding(
            fid, "summary", "info", title,
            f"The {'lowest' if worst_is_min else 'highest'} value in flight was "
            f"{value:g}{' ' + unit if unit else ''} at {t:.1f} s.",
            value, unit, None, None, window, [sig.name], f"{fid}.plot",
            measures={measure: 1.0},
        ))
        measures[measure] = value
        plots.append(_plot(fid, title, f"{title} [{unit}]" if unit else title, [sig.name], window))
    return _Check(findings, plots, measures) if findings else None


def _lost_check(
    ctx: AnalysisContext, air: list[_Span], canonical: str, fid: str, title: str, what: str,
    measure: str,
) -> _Check | None:
    sig = _sig(ctx, canonical)
    if sig is None:
        return None
    hit = (sig.y.astype(np.float64)[:-1] > 0) & _within(_labels(sig.t, air))
    lost = float(np.diff(sig.t)[hit].sum())  # step-hold: a sample holds until the next one
    first = float(sig.t[:-1][hit][0]) if hit.any() else None
    window = _around(ctx, first) if first is not None else _hull(ctx)
    return _Check(
        [Finding(
            fid, "summary", "info", title,
            f"{what} was lost for {lost:.1f} s in flight, first at {first:.1f} s."
            if first is not None else f"{what} was never lost in flight.",
            lost, "s", None, None, window, [sig.name], f"{fid}.plot",
            measures={measure: 1.0},
        )],
        [_plot(fid, title, f"{title} (1 = lost)", [sig.name], window)],
        {measure: lost},
    )


def _rc_loss(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    return _lost_check(
        ctx, air, "rc.signal_lost", "summary.rc_loss", "RC link loss", "The RC link",
        "summary.rc_lost_s",
    )


def _data_link_loss(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    return _lost_check(
        ctx, air, "link.gcs_lost", "summary.data_link_loss", "Data-link loss",
        "The ground station link", "summary.data_link_lost_s",
    )


def _dropouts(ctx: AnalysisContext, air: list[_Span]) -> _Check:
    drops = ctx.log.dropouts
    total = float(sum(d for _, d in drops))
    window = _around(ctx, float(drops[0][0])) if drops else _hull(ctx)
    return _Check(
        [Finding(
            "summary.dropouts", "summary", "info", "Dropped log samples",
            f"{len(drops)} logging dropouts lost {total:.2f} s in total." if drops
            else "The log has no dropped samples.",
            total, "s", None, None, window,
            measures={"summary.dropout_total_s": 1.0},
        )],
        measures={"summary.dropout_total_s": total},
    )


def _battery_low(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    low = _min_voltage(ctx, air)
    if low is None:
        return None
    window = _around(ctx, low.t)
    fid = "summary.battery_min_voltage"
    pack = f" (battery instance {low.instance} of {low.n_packs})" if low.n_packs > 1 else ""
    where = "in flight" if low.under_load else "in the log"
    return _Check(
        [Finding(
            fid, "summary", "info", low.label,
            f"The battery sagged to {low.volts:.2f} V{pack} at {low.t:.1f} s, the lowest {where}.",
            low.volts, "V", None, None, window, [low.ref], f"{fid}.plot",
        )],
        [_plot(fid, "Battery voltage", "Voltage [V]", [low.ref], window)],
    )


def _changed_params(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    log = ctx.log
    if not log.default_params:
        return None
    changed = [
        name for name, default in log.default_params.items()
        if name in log.params
        and not math.isclose(log.params[name], default, rel_tol=1e-6, abs_tol=1e-9)
    ]
    # Calibration ids and offsets differ on every vehicle; list the tuning parameters first.
    changed.sort(key=lambda n: (n.startswith("CAL_"), n))
    shown = ", ".join(changed[:MAX_LISTED_PARAMS])
    if len(changed) > MAX_LISTED_PARAMS:
        shown += f" and {len(changed) - MAX_LISTED_PARAMS} more"
    return _Check([Finding(
        "summary.params_changed", "summary", "info" if changed else "pass",
        "Parameters changed from default",
        f"{len(changed)} parameters differ from their defaults: {shown}." if changed
        else "No parameter differs from its default.",
        float(len(changed)), "params",
    )])


def _abnormal_end(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    end = ctx.segments.abnormal_end
    if end is None:
        return None
    title, what = {
        "attitude_failure": ("Attitude failure", "The failure detector tripped on roll or pitch"),
        "log_ends_in_air": ("Log ends in the air", "The log ends with the vehicle still flying"),
    }.get(end.name, (end.name, end.name))
    return _Check([Finding(
        "summary.abnormal_end", "summary", "info", title,
        f"{what}; the window is the last {end.t1 - end.t0:.0f} s up to t = {end.t1:.1f} s.",
        window=(end.t0, end.t1), plot="summary.overview",
    )])


def _esc_health(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    """ESC telemetry dropouts, hardware failures, and RPM-tracking health check.

    Optional: returns None when ``esc_status`` is absent or no ESC spun in flight, so logs
    without ESC telemetry do not report it as a missing check.
    """
    if not air:
        return None
    from ..model.esc_motor import identify_motor_from_log
    from ..model.samples import MAX_ROTORS, _rate_hz, esc_channel_series, esc_slot_map

    log = ctx.log
    slot_map = esc_slot_map(log)
    if not slot_map:
        return None
    slots = sorted(set(slot_map.values()))
    motor_for_slot = {slot: m for m, slot in slot_map.items()}

    # Trim 0.5 s from takeoff/landing edges of spans > 2 s to ignore normal spin-up/spin-down
    trimmed = [(t0 + 0.5, t1 - 0.5) if (t1 - t0) > 2.0 else (t0, t1) for t0, t1 in air]

    rpm_sigs: dict[int, Signal] = {}
    spun_in_air = False
    for s in slots:
        sig = topic_map.get(log, f"esc.rpm{s}")
        if sig is None or len(sig.t) < 2:
            continue
        rpm_sigs[s] = sig
        y = np.asarray(sig.y, dtype=np.float64)
        in_air = _labels(sig.t, air) >= 0
        if in_air.any() and np.isfinite(y[in_air]).any() and float(np.nanmax(y[in_air])) > 100.0:
            spun_in_air = True
    if not spun_in_air:
        return None

    has_norm_motors = (
        (ref0 := topic_map.resolve(log, "motors.output0")) is not None
        and parse_ref(ref0)[1] == "actuator_motors"
    )
    online_sig = topic_map.get(log, "esc.online_flags")
    online_arr = (
        np.asarray(online_sig.y, dtype=np.int64)
        if online_sig is not None and len(online_sig.y) >= 2
        else None
    )

    per_slot_drop_s: dict[int, float] = {}
    first_drop_t: float | None = None
    failure_slots: list[int] = []
    err_increments: dict[int, int] = {}
    max_temp_c: float | None = None
    max_curr_a: float | None = None
    min_volt_v: float | None = None
    refs: list[str] = []

    for s in sorted(rpm_sigs):
        sig = rpm_sigs[s]
        refs.append(sig.name)
        t_raw = np.asarray(sig.t, dtype=np.float64)
        rpm_raw = np.asarray(sig.y, dtype=np.float64)
        drop_s = 0.0

        # 1. Telemetry freshness gaps inside trimmed flight
        fresh = esc_channel_series(log, "esc.rpm", s)
        if fresh is not None:
            tu, _, _ = fresh
            in_t = _labels(tu, trimmed) >= 0
            tu_air = tu[in_t]
            if len(tu_air) >= 2:
                med_dt = float(np.median(np.diff(tu_air)))
                gap_thr = max(0.5, 5.0 * med_dt)
                dt_u = np.diff(tu)
                within_trim = _within(_labels(tu, trimmed))
                big = (dt_u > gap_thr) & within_trim
                if big.any():
                    drop_s += float(dt_u[big].sum())
                    t_hit = float(tu[:-1][big][0])
                    if first_drop_t is None or t_hit < first_drop_t:
                        first_drop_t = t_hit

        # 2. Online flag drop in flight
        if online_arr is not None and len(online_arr) == len(t_raw):
            offline = ((online_arr[:-1] >> s) & 1) == 0
            hit_off = offline & _within(_labels(t_raw, trimmed))
            if hit_off.any():
                drop_s += float(np.diff(t_raw)[hit_off].sum())
                t_hit = float(t_raw[:-1][hit_off][0])
                if first_drop_t is None or t_hit < first_drop_t:
                    first_drop_t = t_hit

        # 3. Zero/negative RPM while actively commanded (> 15%) in flight
        m_idx = motor_for_slot.get(s)
        if has_norm_motors and m_idx is not None:
            msig = topic_map.get(log, f"motors.output{m_idx}")
            if msig is not None and len(msig.t) >= 2:
                cmd = np.interp(
                    t_raw, np.asarray(msig.t, dtype=np.float64),
                    np.asarray(msig.y, dtype=np.float64),
                    left=np.nan, right=np.nan,
                )
                zero_cmd = (
                    np.isfinite(cmd[:-1])
                    & (cmd[:-1] > 0.15)
                    & (~np.isfinite(rpm_raw[:-1]) | (rpm_raw[:-1] <= 0.0))
                    & _within(_labels(t_raw, trimmed))
                )
                if zero_cmd.any():
                    drop_s += float(np.diff(t_raw)[zero_cmd].sum())
                    t_hit = float(t_raw[:-1][zero_cmd][0])
                    if first_drop_t is None or t_hit < first_drop_t:
                        first_drop_t = t_hit

        per_slot_drop_s[s] = drop_s

        # Hardware failure bitmask and error counter increments in flight
        fail_sig = topic_map.get(log, f"esc.failures{s}")
        if fail_sig is not None and len(fail_sig.t) == len(t_raw):
            f_arr = np.asarray(fail_sig.y, dtype=np.int64)
            if (f_arr[_labels(t_raw, air) >= 0] != 0).any():
                failure_slots.append(s)
        err_sig = topic_map.get(log, f"esc.error_count{s}")
        if err_sig is not None and len(err_sig.t) == len(t_raw):
            e_arr = np.asarray(err_sig.y, dtype=np.int64)
            de = np.diff(e_arr)
            inc = (de > 0) & _within(_labels(t_raw, air))
            if inc.any():
                err_increments[s] = int(de[inc].sum())

        # Optional ESC temperature / current / voltage peaks in flight
        in_air_mask = _labels(t_raw, air) >= 0
        for prefix, kind in (("esc.temperature", "temp"), ("esc.current", "curr"),
                             ("esc.voltage", "volt")):
            esig = topic_map.get(log, f"{prefix}{s}")
            if esig is None or len(esig.t) != len(t_raw):
                continue
            vals = np.asarray(esig.y, dtype=np.float64)[in_air_mask]
            fin = vals[np.isfinite(vals) & (vals > 0.0)]
            if len(fin) == 0:
                continue
            if kind == "temp":
                pk = float(np.max(fin))
                max_temp_c = pk if max_temp_c is None else max(max_temp_c, pk)
            elif kind == "curr":
                pk = float(np.max(fin))
                max_curr_a = pk if max_curr_a is None else max(max_curr_a, pk)
            elif kind == "volt":
                lo = float(np.min(fin))
                min_volt_v = lo if min_volt_v is None else min(min_volt_v, lo)

    worst_slot = max(per_slot_drop_s, key=lambda s: (per_slot_drop_s[s], -s))
    worst_drop_s = float(per_slot_drop_s[worst_slot])
    window = _around(ctx, first_drop_t) if first_drop_t is not None else _hull(ctx)

    fid_drop = "summary.esc_dropouts"
    n_escs = len(rpm_sigs)
    sample_hz = _rate_hz(np.asarray(rpm_sigs[worst_slot].t, dtype=np.float64))
    parts: list[str] = []
    if worst_drop_s > 0.0 and first_drop_t is not None:
        affected = [f"ESC {s}" for s, d in sorted(per_slot_drop_s.items()) if d > 0.0]
        parts.append(
            f"ESC telemetry or RPM dropouts lasted up to {worst_drop_s:.2f} s in flight "
            f"(worst: ESC {worst_slot}, affected: {', '.join(affected)}, first at "
            f"{first_drop_t:.1f} s)."
        )
    else:
        parts.append(
            f"All {n_escs} ESCs reported continuous RPM in flight ({sample_hz:.0f} Hz topic rate) "
            "with no telemetry dropouts."
        )
    if failure_slots:
        parts.append(f"Hardware failure flags set on ESC {', '.join(map(str, failure_slots))}.")
    if err_increments:
        err_txt = ", ".join(f"ESC {s} (+{c})" for s, c in sorted(err_increments.items()))
        parts.append(f"ESC error counters incremented in flight: {err_txt}.")
    telem: list[str] = []
    if max_temp_c is not None:
        telem.append(f"peak temperature {max_temp_c:.1f} °C")
    if max_curr_a is not None:
        telem.append(f"peak phase/bus current {max_curr_a:.1f} A")
    if min_volt_v is not None:
        telem.append(f"min ESC voltage {min_volt_v:.2f} V")
    if telem:
        parts.append("ESC telemetry: " + ", ".join(telem) + ".")

    level_drop = "warning" if failure_slots else "info"
    findings: list[Finding] = [
        Finding(
            fid_drop, "summary", level_drop, "ESC telemetry dropouts", " ".join(parts),
            worst_drop_s, "s", None, None, window, refs[:MAX_ROTORS], f"{fid_drop}.plot",
            measures={"summary.esc_dropout_s": 1.0},
        )
    ]
    plots: list[PlotSpec] = [
        _plot(fid_drop, "ESC rotor speed", "Rotor speed [RPM]", refs[:MAX_ROTORS], window)
    ]
    measures: dict[str, float] = {"summary.esc_dropout_s": worst_drop_s}

    # Check 2: ESC RPM-tracking against commanded motor output
    if has_norm_motors:
        em = identify_motor_from_log(ctx, bootstrap=0)
        if em is not None and any(math.isfinite(e) for e in em.per_motor_error_pct):
            finite_errs = [
                (idx, err) for idx, err in enumerate(em.per_motor_error_pct)
                if math.isfinite(err)
            ]
            worst_m, worst_err_pct = max(finite_errs, key=lambda kv: kv[1])
            worst_rms_rpm = em.per_motor_rms_rpm[worst_m]
            fid_trk = "summary.esc_rpm_tracking"
            lag_txt = (
                f"delay {em.tau_d * 1000.0:.1f} ms, spin-up {em.tau_m_up * 1000.0:.1f} ms / "
                f"spin-down {em.tau_m_down * 1000.0:.1f} ms"
                if em.asymmetric
                else f"delay {em.tau_d * 1000.0:.1f} ms, lag {em.tau_m * 1000.0:.1f} ms"
            )
            detail_trk = (
                f"Worst ESC RPM tracking error was {worst_err_pct:.1f} % of median flying RPM "
                f"(motor {worst_m}: {worst_rms_rpm:.0f} RPM RMS; fleet R² {em.r2:.3f}, "
                f"{lag_txt})."
            )
            hull = _hull(ctx)
            findings.append(
                Finding(
                    fid_trk, "summary", "info", "ESC RPM tracking", detail_trk,
                    float(worst_err_pct), "%", None, None, hull, refs[:MAX_ROTORS],
                    f"{fid_drop}.plot",
                    measures={"summary.esc_rpm_tracking_error_pct": 1.0},
                )
            )
            measures["summary.esc_rpm_tracking_error_pct"] = float(worst_err_pct)

    return _Check(findings, plots, measures)


# (what is missing when the check returns None, the check, whether it needs a flight)
_CHECKS: list[tuple[str, Callable[[AnalysisContext, list[_Span]], _Check | None], bool]] = [
    ("accelerometer vibration", _vibration, True),
    ("accelerometer clipping", _clipping, True),
    ("estimator reset counters", _resets, True),
    ("GPS quality", _gps, True),
    ("RC link", _rc_loss, True),
    ("data link", _data_link_loss, True),
    ("logging dropouts", _dropouts, False),
    ("battery voltage", _battery_low, False),
]
