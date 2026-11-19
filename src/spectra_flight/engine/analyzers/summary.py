"""The flight summary job: headline numbers, health findings and the timeline events."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from .. import topic_map
from ..results import Finding, PlotPanel, PlotSpec
from ..signals import Signal, parse_ref
from ._common import Span as _Span
from ._common import air as _air
from ._common import labels as _labels
from ._common import sig as _sig
from .base import AnalysisContext, Analyzer, AnalyzerOutput

# --- thresholds ------------------------------------------------------------------------------
# vehicle_imu_status.accel_vibration_metric is in m/s^2 (real logs: 0.1-9 on a quad, up to 32 on
# an octo). Limits are PX4's log-analysis guidance for this metric: under 30 is acceptable,
# 30-60 is worth a look, above 60 harms the estimator.
VIBRATION_WARN_M_S2 = 30.0
VIBRATION_FAIL_M_S2 = 60.0
# Logging dropouts: more than half a second lost in total makes rate analysis unreliable
# (task brief).
DROPOUT_WARN_S = 0.5
# GPS: PX4 EKF2 defaults for accepting a GPS fix (EKF2_REQ_FIX = 3 (3D fix), EKF2_REQ_NSATS = 6,
# EKF2_REQ_EPH = 3.0 m). A flight below them was flying on a fix the estimator would refuse.
GPS_MIN_FIX_TYPE = 3
GPS_MIN_SATELLITES = 6
GPS_MAX_EPH_M = 3.0
# Loss of RC or of the ground station in the air: any loss is reported (limit 0 s; task brief).
LINK_LOSS_LIMIT_S = 0.0
BATTERY_MIN_VALID_V = 1.0  # readings at or below this are "no battery", not a voltage
WINDOW_HALF_S = 5.0  # evidence window: this far either side of the moment a finding is about
MAX_LISTED_PARAMS = 20  # task brief
# Estimator resets are routine near a takeoff or a landing (EKF2 yaw alignment, height-source
# switching: both real logs show them within about 10 s of one). A horizontal position or
# velocity reset in the air further than this from every takeoff and landing is not routine and
# raises the finding to a warning.
RESET_ROUTINE_S = 30.0
# Repeated identical messages closer together than this are one timeline event with a count.
MESSAGE_MERGE_GAP_S = 60.0

_BAD_MESSAGE_LEVELS = ("warning", "error", "critical", "alert", "emergency")
_RESET_COUNTERS = {
    "xy": "estimator.xy_reset_counter",
    "z": "estimator.z_reset_counter",
    "vxy": "estimator.vxy_reset_counter",
    "vz": "estimator.vz_reset_counter",
    "heading": "estimator.heading_reset_counter",
    "quat": "estimator.quat_reset_counter",
}
_CLIP_AXES = ("imu.accel_clipping0", "imu.accel_clipping1", "imu.accel_clipping2")

CANONICALS = (
    "velocity.x", "velocity.y", "position.z",
    "attitude.q0", "attitude.q1", "attitude.q2", "attitude.q3",
    "battery.voltage", "battery.remaining", "battery.discharged_mah",
    "imu.accel_vibration_metric", *_CLIP_AXES,
    "gps.fix_type", "gps.satellites", "gps.eph",
    "rc.signal_lost", "link.gcs_lost", "status.failsafe", *_RESET_COUNTERS.values(),
)


@dataclass
class _Check:
    findings: list[Finding]
    plots: list[PlotSpec] = field(default_factory=list)
    measures: dict[str, float] = field(default_factory=dict)


# --- helpers ---------------------------------------------------------------------------------
def _within(labels: np.ndarray) -> np.ndarray:
    """For each sample interval (i, i+1): True when both ends lie in the same span."""
    return (labels[:-1] >= 0) & (labels[:-1] == labels[1:])


def _hull(ctx: AnalysisContext) -> _Span:
    """First takeoff to last landing; the whole log when there was no flight."""
    air = _air(ctx)
    return (air[0][0], air[-1][1]) if air else (0.0, float(ctx.log.duration_s))


def _around(ctx: AnalysisContext, t: float) -> _Span:
    return (max(0.0, t - WINDOW_HALF_S), min(float(ctx.log.duration_s), t + WINDOW_HALF_S))


def _plot(fid: str, title: str, ylabel: str, signals: list[str], window: _Span) -> PlotSpec:
    return PlotSpec(f"{fid}.plot", "summary", title, [PlotPanel(ylabel, signals)], window)


def _level(value: float, warn: float, fail: float | None = None) -> str:
    if fail is not None and value > fail:
        return "fail"
    return "warning" if value > warn else "pass"


def _first_hit(sig: Signal, hit: np.ndarray) -> float | None:
    """Time of the sample ending the first interval where `hit` holds."""
    return float(sig.t[1:][hit][0]) if hit.any() else None


# --- headline numbers ------------------------------------------------------------------------
def _entry(label: str, value: float | str, unit: str = "") -> dict:
    return {"label": label, "value": value, "unit": unit}


def _horizontal_speed(ctx: AnalysisContext) -> Signal | None:
    vx, vy = _sig(ctx, "velocity.x"), _sig(ctx, "velocity.y")
    if vx is None or vy is None:
        return None
    speed = np.hypot(vx.y.astype(np.float64), vy.y.astype(np.float64))
    return Signal("derived:horizontal_speed", vx.t, speed, "m/s")


def _altitude(ctx: AnalysisContext) -> Signal | None:
    """Height above the takeoff point from the local-position down axis (NED z)."""
    z = _sig(ctx, "position.z")
    if z is None:
        return None
    y = z.y.astype(np.float64)
    start = ctx.segments.takeoff_t if ctx.segments.takeoff_t is not None else float(z.t[0])
    ref = float(z.at(np.array([start]))[0])
    if not math.isfinite(ref):
        ref = float(y[np.isfinite(y)][0])
    return Signal("derived:altitude_above_takeoff", z.t, ref - y, "m")


def _tilt(ctx: AnalysisContext) -> Signal | None:
    """Angle between the body z axis and vertical, from the attitude quaternion."""
    sigs = [_sig(ctx, f"attitude.q{i}") for i in range(4)]
    if any(s is None for s in sigs):
        return None
    q0, q1, q2, q3 = (s.y.astype(np.float64) for s in sigs if s is not None)
    # The (3,3) element of the rotation matrix, normalised, is cos(tilt).
    cos_tilt = (q0**2 - q1**2 - q2**2 + q3**2) / (q0**2 + q1**2 + q2**2 + q3**2)
    tilt = np.degrees(np.arccos(np.clip(cos_tilt, -1.0, 1.0)))
    return Signal("derived:tilt", sigs[0].t, tilt, "deg")  # type: ignore[union-attr]


def _max_in_air(sig: Signal | None, air: list[_Span]) -> float | None:
    if sig is None:
        return None
    y = sig.y[_labels(sig.t, air) >= 0]
    y = y[np.isfinite(y)]
    return float(y.max()) if len(y) else None


def _distance_m(speed: Signal | None, air: list[_Span]) -> float | None:
    """Horizontal speed integrated over the in-air spans (trapezoid rule)."""
    if speed is None:
        return None
    mean = 0.5 * (speed.y[:-1] + speed.y[1:])
    inside = _within(_labels(speed.t, air)) & np.isfinite(mean)
    return float(np.sum((mean * np.diff(speed.t))[inside]))


def _drawn(sig: Signal | None, air: list[_Span], scale: float) -> float | None:
    """Sum over the in-air spans of the change in `sig` times `scale`, never negative per span.

    Per span, so a pack swap between flights (the counter restarting) costs nothing. Each span
    is clamped to the signal's own sample span: a log that ends in the air has no battery sample
    at the end of the last span. None when no span could be evaluated (never 0 for "unknown").
    """
    if sig is None or len(sig.t) == 0:
        return None
    first, last = float(sig.t[0]), float(sig.t[-1])
    total, evaluated = 0.0, False
    for t0, t1 in air:
        c0, c1 = min(max(t0, first), last), min(max(t1, first), last)
        if c1 <= c0:
            continue  # the span lies outside the signal
        start, end = sig.at(np.array([c0, c1]))
        if math.isfinite(start) and math.isfinite(end) and min(start, end) >= 0:
            total += max(0.0, float(end - start) * scale)
            evaluated = True
    return total if evaluated else None


@dataclass
class _Pack:
    """One battery_status instance that carries data."""

    instance: int
    voltage: Signal
    charge: Signal | None  # discharged_mah
    remaining: Signal | None


def _packs(ctx: AnalysisContext) -> list[_Pack]:
    """The battery instances in the log, in instance order.

    Instances with no finite data are left out by resolve_all; so are instances whose voltage
    never exceeds BATTERY_MIN_VALID_V (no battery connected). The real logs (a quad with one
    pack, an octo with four) report connected = 1 throughout, so the voltage is the test.
    """
    log = ctx.log

    def by_instance(canonical: str) -> dict[int, Signal]:
        return {parse_ref(r)[2]: log.signal(r) for r in topic_map.resolve_all(log, canonical)}

    charge, remaining = by_instance("battery.discharged_mah"), by_instance("battery.remaining")
    packs = []
    for instance, voltage in by_instance("battery.voltage").items():
        y = voltage.y.astype(np.float64)
        if (np.isfinite(y) & (y > BATTERY_MIN_VALID_V)).any():
            packs.append(_Pack(instance, voltage, charge.get(instance), remaining.get(instance)))
    return packs


@dataclass
class _Lowest:
    volts: float
    t: float
    ref: str
    instance: int
    n_packs: int
    under_load: bool  # taken over the in-air spans (else the whole log)

    @property
    def label(self) -> str:
        suffix = " under load" if self.under_load else ""
        return f"Minimum battery voltage{suffix}"


def _min_voltage(ctx: AnalysisContext, air: list[_Span]) -> _Lowest | None:
    """The lowest battery reading over every pack: in the air, or over the whole log if never."""
    packs = _packs(ctx)
    if not packs:
        return None
    best: tuple[float, float, _Pack] | None = None
    for pack in packs:
        y = pack.voltage.y.astype(np.float64)
        valid = np.isfinite(y) & (y > BATTERY_MIN_VALID_V)
        if air:
            valid &= _labels(pack.voltage.t, air) >= 0
        if not valid.any():
            continue
        i = np.flatnonzero(valid)[np.argmin(y[valid])]
        if best is None or y[i] < best[0]:
            best = (float(y[i]), float(pack.voltage.t[i]), pack)
    if best is None:
        return None
    volts, t, pack = best
    return _Lowest(volts, t, pack.voltage.name, pack.instance, len(packs), bool(air))


def _summary_entries(
    ctx: AnalysisContext, missing: list[str]
) -> tuple[dict, dict[str, float], dict[str, Signal]]:
    """(summary entries, measures, derived signals) for the headline numbers."""
    air = _air(ctx)
    flight_time = float(sum(t1 - t0 for t0, t1 in air))
    vehicle = ctx.vehicle
    entries = {
        "vehicle_class": _entry("Vehicle class", vehicle.vehicle_class),
        "firmware": _entry("Firmware", vehicle.firmware or "unknown"),
        "hardware": _entry("Hardware", vehicle.hardware or "unknown"),
        "duration": _entry("Log duration", float(ctx.log.duration_s), "s"),
        "flight_time": _entry("Flight time (in air)", flight_time, "s"),
    }
    if vehicle.airframe_id is not None:
        entries["airframe_id"] = _entry("Airframe id", int(vehicle.airframe_id))
    measures = {"summary.flight_time_s": flight_time}
    derived: dict[str, Signal] = {}

    speed, altitude, tilt = _horizontal_speed(ctx), _altitude(ctx), _tilt(ctx)
    for key, label, unit, measure, value in (
        ("distance", "Distance flown", "m", "summary.distance_m", _distance_m(speed, air)),
        ("max_speed", "Max horizontal speed", "m/s", "summary.max_speed_m_s",
         _max_in_air(speed, air)),
        ("max_altitude", "Max altitude above takeoff", "m", "summary.max_altitude_m",
         _max_in_air(altitude, air)),
        ("max_tilt", "Max tilt", "deg", "summary.max_tilt_deg", _max_in_air(tilt, air)),
    ):
        if value is None:
            missing.append(label.lower())
            continue
        entries[key] = _entry(label, value, unit)
        measures[measure] = value
    if speed is not None:
        derived["horizontal_speed"] = speed
    if altitude is not None:
        derived["altitude_above_takeoff"] = altitude

    packs = _packs(ctx)
    used = [_drawn(p.charge, air, 1.0) for p in packs]
    used = [v for v in used if v is not None]
    if used:  # the packs are drawn on together: the vehicle's charge is the sum over them
        entries["battery_used_mah"] = _entry("Battery used (charge)", sum(used), "mAh")
    # remaining is a 0..1 fraction; the percentage is that of the pack that fell furthest
    fell = [_drawn(p.remaining, air, -100.0) for p in packs]
    fell = [v for v in fell if v is not None]
    if fell:
        entries["battery_used_pct"] = _entry("Battery used (capacity)", max(fell), "%")
    low = _min_voltage(ctx, air)
    if low is not None:
        entries["battery_min_v"] = _entry(low.label, low.volts, "V")
        measures["summary.battery_min_v"] = low.volts
    return entries, measures, derived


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
    level = _level(value, VIBRATION_WARN_M_S2, VIBRATION_FAIL_M_S2)
    limit = VIBRATION_FAIL_M_S2 if level == "fail" else VIBRATION_WARN_M_S2
    window = _around(ctx, t)
    fid = "summary.vibration"
    return _Check(
        [Finding(
            fid, "summary", level, "Vibration level",
            f"Peak accelerometer vibration was {value:.1f} m/s^2 at {t:.1f} s "
            f"(warning above {VIBRATION_WARN_M_S2:g}, fail above {VIBRATION_FAIL_M_S2:g}).",
            value, "m/s^2", limit, "max", window, refs, f"{fid}.plot",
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
            fid, "summary", "warning" if count > 0 else "pass", "Accelerometer clipping", detail,
            float(count), "count", 0.0, "max", window, refs, f"{fid}.plot",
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
    for canonical, key, title, unit, worst_is_min, limit in (
        ("gps.fix_type", "fix_type", "GPS fix type", "", True, GPS_MIN_FIX_TYPE),
        ("gps.satellites", "satellites", "GPS satellites", "satellites", True, GPS_MIN_SATELLITES),
        ("gps.eph", "eph", "GPS horizontal accuracy", "m", False, GPS_MAX_EPH_M),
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
        bad = value < limit if worst_is_min else value > limit
        fid = f"summary.gps.{key}"
        window = _around(ctx, t)
        findings.append(Finding(
            fid, "summary", "warning" if bad else "pass", title,
            f"The {'lowest' if worst_is_min else 'highest'} value in flight was "
            f"{value:g}{' ' + unit if unit else ''} at {t:.1f} s (limit {limit:g}).",
            value, unit, float(limit), "min" if worst_is_min else "max", window, [sig.name],
            f"{fid}.plot",
        ))
        plots.append(_plot(fid, title, f"{title} [{unit}]" if unit else title, [sig.name], window))
    return _Check(findings, plots) if findings else None


def _lost_check(
    ctx: AnalysisContext, air: list[_Span], canonical: str, fid: str, title: str, what: str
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
            fid, "summary", "warning" if lost > LINK_LOSS_LIMIT_S else "pass", title,
            f"{what} was lost for {lost:.1f} s in flight, first at {first:.1f} s."
            if first is not None else f"{what} was never lost in flight.",
            lost, "s", LINK_LOSS_LIMIT_S, "max", window, [sig.name], f"{fid}.plot",
        )],
        [_plot(fid, title, f"{title} (1 = lost)", [sig.name], window)],
    )


def _rc_loss(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    return _lost_check(ctx, air, "rc.signal_lost", "summary.rc_loss", "RC link loss", "The RC link")


def _data_link_loss(ctx: AnalysisContext, air: list[_Span]) -> _Check | None:
    return _lost_check(
        ctx, air, "link.gcs_lost", "summary.data_link_loss", "Data-link loss",
        "The ground station link",
    )


def _dropouts(ctx: AnalysisContext, air: list[_Span]) -> _Check:
    drops = ctx.log.dropouts
    total = float(sum(d for _, d in drops))
    window = _around(ctx, float(drops[0][0])) if drops else _hull(ctx)
    return _Check(
        [Finding(
            "summary.dropouts", "summary", "warning" if total > DROPOUT_WARN_S else "pass",
            "Dropped log samples",
            f"{len(drops)} logging dropouts lost {total:.2f} s in total." if drops
            else "The log has no dropped samples.",
            total, "s", DROPOUT_WARN_S, "max", window,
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



# --- timeline --------------------------------------------------------------------------------
def _events(ctx: AnalysisContext) -> list[dict]:
    seg, end = ctx.segments, float(ctx.log.duration_s)

    def event(t: float, kind: str, text: str, **extra: str) -> dict:
        return {"t": float(t), "kind": kind, "text": text, **extra}

    out: list[dict] = []
    for s in seg.armed:
        out.append(event(s.t0, "event", "Armed"))
        if s.t1 < end - 1e-6:  # a span that runs to the log's end never disarmed
            out.append(event(s.t1, "event", "Disarmed"))
    for s in seg.in_air:
        out.append(event(s.t0, "event", "Takeoff"))
        if s.t1 < end - 1e-6:
            out.append(event(s.t1, "event", "Landing"))
    out.extend(event(m.t0, "mode", m.name) for m in seg.modes)
    failsafe = _sig(ctx, "status.failsafe")
    if failsafe is not None:
        armed = [(s.t0, s.t1) for s in seg.armed]
        rising = np.flatnonzero(np.diff(failsafe.y.astype(np.int64)) > 0) + 1
        out.extend(
            event(failsafe.t[i], "event", "Failsafe activated")
            for i in rising if _labels(failsafe.t[i:i + 1], armed)[0] >= 0
        )
    out.extend(_message_events(ctx))
    return sorted(out, key=lambda e: e["t"])


def _message_events(ctx: AnalysisContext) -> list[dict]:
    """Warning-or-worse log messages as events; runs of the same message become one event.

    A run is consecutive occurrences of one (text, level) pair less than MESSAGE_MERGE_GAP_S
    apart (other messages in between do not break it). The event sits at the first occurrence
    and a run of two or more carries `count` and `t_last`; a single message carries neither.
    """
    runs: list[dict] = []
    open_run: dict[tuple[str, str], dict] = {}
    for m in sorted(ctx.log.messages, key=lambda m: m.t):
        if m.level not in _BAD_MESSAGE_LEVELS:
            continue
        run = open_run.get((m.text, m.level))
        if run is not None and m.t - run["t_last"] < MESSAGE_MERGE_GAP_S:
            run["count"] += 1
            run["t_last"] = float(m.t)
        else:
            run = {"t": float(m.t), "kind": "message", "text": m.text, "level": m.level,
                   "count": 1, "t_last": float(m.t)}
            open_run[(m.text, m.level)] = run
            runs.append(run)
    for run in runs:
        if run["count"] == 1:
            del run["count"], run["t_last"]
    return runs


# --- the analyzer ----------------------------------------------------------------------------
def _overview(ctx: AnalysisContext, derived: dict[str, Signal]) -> PlotSpec | None:
    panels = [
        PlotPanel(ylabel, [f"derived:{key}"])
        for key, ylabel in (
            ("altitude_above_takeoff", "Altitude above takeoff [m]"),
            ("horizontal_speed", "Horizontal speed [m/s]"),
        )
        if key in derived
    ]
    battery = _sig(ctx, "battery.voltage")
    if battery is not None:
        panels.append(PlotPanel("Battery voltage [V]", [battery.name]))
    if not panels:
        return None
    return PlotSpec("summary.overview", "summary", "Flight overview", panels, _hull(ctx))


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    out = AnalyzerOutput()
    missing: list[str] = []
    air = _air(ctx)
    entries, out.measures, out.derived = _summary_entries(ctx, missing)
    for label, check, needs_flight in _CHECKS:
        if needs_flight and not air:
            missing.append(f"{label} (no flight in the log)")
            continue
        result = check(ctx, air)
        if result is None:
            missing.append(label)
            continue
        out.findings.extend(result.findings)
        out.plots.extend(result.plots)
        out.measures.update(result.measures)
    for optional in (_changed_params, _abnormal_end):  # nothing to report is not a missing check
        result = optional(ctx, air)
        if result is not None:
            out.findings.extend(result.findings)
    overview = _overview(ctx, out.derived)
    if overview is not None:
        out.plots.append(overview)
    else:
        for finding in out.findings:
            if finding.plot == "summary.overview":
                finding.plot = None
    if missing:
        entries["not_checked"] = _entry("Not checked (data missing)", "; ".join(missing))
    out.summary = entries
    out.events = _events(ctx)
    return out


ANALYZER = Analyzer("summary", "summary", ("*",), CANONICALS, run)
