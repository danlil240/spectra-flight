"""Headline numbers: flight time, distance, speed, altitude, tilt and battery use."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ... import topic_map
from ...results import PlotPanel, PlotSpec
from ...signals import Signal, parse_ref
from .._common import Span as _Span
from .._common import air as _air
from .._common import labels as _labels
from .._common import sig as _sig
from ..base import AnalysisContext

BATTERY_MIN_VALID_V = 1.0  # readings at or below this are "no battery", not a voltage


# --- helpers ---------------------------------------------------------------------------------
def _within(labels: np.ndarray) -> np.ndarray:
    """For each sample interval (i, i+1): True when both ends lie in the same span."""
    return (labels[:-1] >= 0) & (labels[:-1] == labels[1:])


def _hull(ctx: AnalysisContext) -> _Span:
    """First takeoff to last landing; the whole log when there was no flight."""
    air = _air(ctx)
    return (air[0][0], air[-1][1]) if air else (0.0, float(ctx.log.duration_s))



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
    """Angle between the body z axis and vertical, from the attitude quaternion.

    For a tailsitter VTOL, cruise samples are rotated into the wing FRD frame (+90 deg pitch)
    so level fixed-wing flight reads ~0 deg instead of 90 deg, and transition pitch-over spans
    are excluded from the tilt metric (NaN).
    """
    sigs = [_sig(ctx, f"attitude.q{i}") for i in range(4)]
    if any(s is None for s in sigs):
        return None
    t = sigs[0].t  # type: ignore[union-attr]
    q = np.stack([s.y.astype(np.float64) for s in sigs if s is not None], axis=0)
    if ctx.vehicle.vtol_type == "tailsitter" and ctx.segments.phases:
        from ..vtol.frames import quat_mc_to_fw

        cruise = _labels(t, ctx.segments.phase_spans("cruise")) >= 0
        if np.any(cruise):
            q = q.copy()
            q[:, cruise] = quat_mc_to_fw(q[:, cruise])
        trans = _labels(t, ctx.segments.phase_spans("transition_to_fw", "transition_to_mc")) >= 0
        if np.any(trans):
            q = q.copy()
            q[:, trans] = np.nan
    q0, q1, q2, q3 = q
    # The (3,3) element of the rotation matrix, normalised, is cos(tilt).
    denom = q0**2 + q1**2 + q2**2 + q3**2
    with np.errstate(invalid="ignore", divide="ignore"):
        cos_tilt = (q0**2 - q1**2 - q2**2 + q3**2) / denom
    tilt = np.degrees(np.arccos(np.clip(cos_tilt, -1.0, 1.0)))
    return Signal("derived:tilt", t, tilt, "deg")


def _max_in_air(sig: Signal | None, air: list[_Span]) -> float | None:
    if sig is None:
        return None
    y = sig.y[_labels(sig.t, air) >= 0]
    y = y[np.isfinite(y)]
    return float(y.max()) if len(y) else None


def _min_in_air(sig: Signal | None, air: list[_Span], trim_s: float = 0.0) -> float | None:
    if sig is None:
        return None
    spans = [(a + trim_s, b - trim_s) for a, b in air if b - a > 2.0 * trim_s] or air
    y = sig.y[_labels(sig.t, spans) >= 0]
    y = y[np.isfinite(y) & (y > 0.0)]
    return float(y.min()) if len(y) else None


RHO_SEA_LEVEL = 1.225


def _calibrated_airspeed(ctx: AnalysisContext) -> Signal | None:
    """Calibrated/indicated airspeed (m/s) for comparing against PX4 FW_AIRSPD_* (CAS) limits.

    Prefers calibrated_airspeed -> indicated_airspeed -> true_airspeed * sqrt(rho / rho0)
    (falling back to raw true_airspeed only when air.rho is absent).
    """
    s = _sig(ctx, "air.calibrated_airspeed") or _sig(ctx, "air.indicated_airspeed")
    if s is not None:
        y = s.y.astype(np.float64)
        if (np.isfinite(y) & (y > 0.5)).any():
            return Signal("derived:airspeed", s.t, y, "m/s")
    tas = _sig(ctx, "air.true_airspeed")
    if tas is None:
        return None
    y = tas.y.astype(np.float64)
    if not (np.isfinite(y) & (y > 0.5)).any():
        return None
    rho_s = _sig(ctx, "air.rho")
    if rho_s is not None and len(rho_s.t) >= 1:
        ok = np.isfinite(rho_s.y) & (rho_s.y > 0.3) & (rho_s.y < 1.8)
        if np.any(ok):
            rho = np.interp(tas.t, rho_s.t[ok], rho_s.y.astype(np.float64)[ok])
            y = y * np.sqrt(rho / RHO_SEA_LEVEL)
    return Signal("derived:airspeed", tas.t, y, "m/s")


def _airspeed(ctx: AnalysisContext) -> Signal | None:
    return _calibrated_airspeed(ctx)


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
    if ctx.segments.inferred:
        entries["flight_source"] = _entry(
            "Flight detected from", "motor commands and height, approximate: the log has no "
            "arming or land detector data")
    if vehicle.airframe_id is not None:
        entries["airframe_id"] = _entry("Airframe id", int(vehicle.airframe_id))
    measures = {"summary.flight_time_s": flight_time}
    if vehicle.vehicle_class == "vtol" and vehicle.vtol_type:
        entries["vtol_type"] = _entry("VTOL type", vehicle.vtol_type)
    if ctx.segments.phases:
        hover_s = float(sum(b - a for a, b in ctx.segments.phase_spans("hover")))
        trans_s = float(sum(
            b - a for a, b in ctx.segments.phase_spans("transition_to_fw", "transition_to_mc")
        ))
        cruise_s = float(sum(b - a for a, b in ctx.segments.phase_spans("cruise")))
        n_front = len(ctx.segments.in_phase("transition_to_fw"))
        n_back = len(ctx.segments.in_phase("transition_to_mc"))
        entries["vtol_hover_time"] = _entry("Hover time", hover_s, "s")
        entries["vtol_transition_time"] = _entry("Transition time", trans_s, "s")
        entries["vtol_cruise_time"] = _entry("Cruise time", cruise_s, "s")
        entries["vtol_transitions"] = _entry("Transitions", f"{n_front} forward, {n_back} back")
        measures["summary.vtol_hover_time_s"] = hover_s
        measures["summary.vtol_transition_time_s"] = trans_s
        measures["summary.vtol_cruise_time_s"] = cruise_s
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

    airspeed = (
        _calibrated_airspeed(ctx) if vehicle.vehicle_class in ("fixed_wing", "vtol") else None
    )
    if airspeed is not None and air:
        derived["airspeed"] = airspeed
        max_as = _max_in_air(airspeed, air)
        if vehicle.vehicle_class == "vtol":
            cruise_spans = ctx.segments.phase_spans("cruise")
            min_as = (
                _min_in_air(airspeed, cruise_spans, trim_s=2.0) if cruise_spans else None
            )
        else:
            min_as = _min_in_air(airspeed, air, trim_s=5.0)
        if max_as is not None:
            entries["max_airspeed"] = _entry("Max airspeed", max_as, "m/s")
            measures["summary.max_airspeed_m_s"] = max_as
        if min_as is not None:
            entries["min_airspeed"] = _entry("Min cruise airspeed", min_as, "m/s")
            measures["summary.min_airspeed_m_s"] = min_as
            stall = ctx.log.params.get("FW_AIRSPD_STALL")
            ref_v = (
                float(stall) if stall is not None and stall > 0
                else float(ctx.log.params.get("FW_AIRSPD_MIN", 0.0))
            )
            if ref_v > 0:
                margin = min_as / ref_v
                label = (
                    "Min stall margin" if stall is not None and stall > 0
                    else "Min airspeed ratio"
                )
                entries["min_stall_margin"] = _entry(label, margin, "x")
                measures["summary.min_stall_margin_ratio"] = margin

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


# --- the overview plot ------------------------------------------------------------
def _overview(ctx: AnalysisContext, derived: dict[str, Signal]) -> PlotSpec | None:
    panels = [
        PlotPanel(ylabel, [f"derived:{key}"])
        for key, ylabel in (
            ("altitude_above_takeoff", "Altitude above takeoff [m]"),
            ("horizontal_speed", "Horizontal speed [m/s]"),
            ("airspeed", "Airspeed [m/s]"),
        )
        if key in derived
    ]
    battery = _sig(ctx, "battery.voltage")
    if battery is not None:
        panels.append(PlotPanel("Battery voltage [V]", [battery.name]))
    if not panels:
        return None
    return PlotSpec("summary.overview", "summary", "Flight overview", panels, _hull(ctx))
