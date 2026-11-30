"""Limits respected: speed, tilt, climb and descent rate and horizontal acceleration against
the limits configured in the vehicle's own parameters.

Each measure is a ratio: the largest value in the air over the parameter that limits it, in the
modes where that parameter applies. 1 is exactly at the limit. A controller limits what it asks
for, not what the vehicle does, so a little over 1 is tracking error; well over 1 means the
limit is not holding. Acro and Offboard are left out: no MPC limit bounds an attitude or rate
commanded directly.
"""

from __future__ import annotations

import math

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ..summary.flight import _calibrated_airspeed, _horizontal_speed, _tilt
from ..tuning.attitude import quat_to_euler
from ..tuning.loops import mode_spans
from ._shared import ALTITUDE_MODES, POSITION_MODES, STICK_TILT_MODES, around, inside

ACCEL_SMOOTH_S = 0.5  # the acceleration estimate is averaged over this before it is compared
FW_CONTROLLED_MODES = POSITION_MODES | {"ALTCTL", "STAB"}
# Exclude takeoff roll and landing flare modes when checking FW_AIRSPD_MIN.
FW_CRUISE_MODES = FW_CONTROLLED_MODES - {
    "AUTO_TAKEOFF", "AUTO_VTOL_TAKEOFF", "AUTO_LAND", "AUTO_PRECLAND",
}
FW_AIRSPD_TRIM_S = 5.0  # ignore takeoff/landing ground roll when checking FW_AIRSPD_MIN

CANONICALS = (
    "velocity.x", "velocity.y", "velocity.z", "acceleration.x", "acceleration.y",
    "air.calibrated_airspeed", "air.indicated_airspeed", "air.true_airspeed", "air.rho",
    *(f"attitude.q{i}" for i in range(4)),
)


def _smoothed(t: np.ndarray, y: np.ndarray, width_s: float) -> np.ndarray:
    if len(t) < 3:
        return y
    dt = float(np.median(np.diff(t)))
    n = max(1, int(round(width_s / dt))) if dt > 0 else 1
    if n == 1:
        return y
    filled = np.where(np.isfinite(y), y, 0.0)
    return np.convolve(filled, np.ones(n) / n, mode="same")


def _worst(
    ctx: AnalysisContext, key: str, title: str, signal: Signal | None, missing: str,
    limits: list[tuple[str, frozenset[str]]], spans: list[Span], what: str,
):
    """The finding for one limit. `limits` pairs a parameter with the modes it applies in; the
    ratio is taken sample by sample against the limit of the mode flown then."""
    if signal is None:
        return f"{title.lower()}: the log has no {missing}"
    t = np.asarray(signal.t, dtype=np.float64)
    y = np.asarray(signal.y, dtype=np.float64)
    limit = np.full(len(t), np.nan)
    used: list[str] = []
    absent: list[str] = []
    for param, modes in limits:
        value = ctx.log.params.get(param)
        if value is None or not value > 0:
            absent.append(param)
            continue
        mask = inside(t, mode_spans(spans, ctx.segments.modes, modes))
        if mask.any():
            limit[mask] = float(value)
            used.append(param)
    ratio = y / limit
    valid = np.isfinite(ratio)
    if not valid.any():
        if absent and not used:
            return f"{title.lower()}: the log has no parameter {' or '.join(absent)}"
        return f"{title.lower()}: no air time in a mode that limits it"
    i = int(np.flatnonzero(valid)[np.argmax(ratio[valid])])
    worst, at, lim = float(ratio[i]), float(t[i]), float(limit[i])
    param = next(p for p, _ in limits if ctx.log.params.get(p) == lim)
    measure = f"commands.limits.{key}_ratio"
    detail = (
        f"{what.capitalize()} reached {y[i]:.1f} {signal.unit} at {at:.1f} s, "
        f"{worst * 100:.0f} % of the {lim:g} {signal.unit} that {param} allows."
    )
    window = around(at, ctx.log.duration_s)
    fid = f"commands.limits.{key}"
    finding = Finding(
        fid, "commands", "info", title, detail, float(y[i]), signal.unit, None, None, window,
        [signal.name], fid, measures={measure: lim},
    )
    plot = PlotSpec(fid, "commands", title,
                    [PlotPanel(f"{what.capitalize()} [{signal.unit}]", [signal.name])], window)
    return finding, plot, {measure: worst}, signal


def _euler_deg(ctx: AnalysisContext) -> tuple[Signal, Signal] | None:
    """(|roll_deg|, pitch_deg) derived signals on vehicle_attitude timestamps."""
    qs = [sig(ctx, f"attitude.q{i}") for i in range(4)]
    if any(q is None for q in qs):
        return None
    t = qs[0].t
    q = np.stack([s.y.astype(np.float64) for s in qs])
    euler = quat_to_euler(q)
    roll = Signal("derived:commands.fw_roll_deg", t, np.degrees(np.abs(euler[0])), "deg")
    pitch = Signal("derived:commands.fw_pitch_deg", t, np.degrees(euler[1]), "deg")
    return roll, pitch


def _fw_pitch_limit(ctx: AnalysisContext, pitch: Signal | None, spans: list[Span]):
    if pitch is None:
        return "fixed-wing pitch limit: the log has no attitude.q0..3"
    p_max = ctx.log.params.get("FW_P_LIM_MAX")
    p_min = ctx.log.params.get("FW_P_LIM_MIN")
    hi = float(p_max) if p_max is not None and math.isfinite(p_max) and p_max > 0 else None
    lo = float(-p_min) if p_min is not None and math.isfinite(p_min) and p_min < 0 else None
    if hi is None and lo is None:
        return "fixed-wing pitch limit: the log has no parameter FW_P_LIM_MAX or FW_P_LIM_MIN"
    t = np.asarray(pitch.t, dtype=np.float64)
    y = np.asarray(pitch.y, dtype=np.float64)
    mask = inside(t, mode_spans(spans, ctx.segments.modes, FW_CONTROLLED_MODES)) & np.isfinite(y)
    if not mask.any():
        return "fixed-wing pitch limit: no air time in a controlled mode"
    ratio = np.full(len(t), np.nan)
    pos_r = np.where(y >= 0, y / hi, 0.0) if hi is not None else np.zeros(len(t))
    neg_r = np.where(y < 0, (-y) / lo, 0.0) if lo is not None else np.zeros(len(t))
    ratio[mask] = np.maximum(pos_r[mask], neg_r[mask])
    i = int(np.flatnonzero(mask)[np.argmax(ratio[mask])])
    worst, at, val = float(ratio[i]), float(t[i]), float(y[i])
    lim = hi if val >= 0 and hi is not None else (lo or hi or 1.0)
    param = "FW_P_LIM_MAX" if val >= 0 and hi is not None else "FW_P_LIM_MIN"
    measure = "commands.limits.fw_pitch_ratio"
    detail = (
        f"Pitch reached {val:+.1f} deg at {at:.1f} s, {worst * 100:.0f} % of the "
        f"{lim:g} deg that {param} allows."
    )
    window = around(at, ctx.log.duration_s)
    fid = "commands.limits.fw_pitch"
    finding = Finding(
        fid, "commands", "info", "Pitch against its limit", detail, abs(val), "deg",
        None, None, window, [pitch.name], fid, measures={measure: lim},
    )
    plot = PlotSpec(fid, "commands", "Pitch against its limit",
                    [PlotPanel("Pitch [deg]", [pitch.name])], window)
    return finding, plot, {measure: worst}, pitch


def _fw_airspeed_min(ctx: AnalysisContext, airspeed: Signal | None, spans: list[Span]):
    if airspeed is None:
        return "minimum airspeed: the log has no airspeed"
    v_min = ctx.log.params.get("FW_AIRSPD_MIN")
    if v_min is None or not v_min > 0:
        return "minimum airspeed: the log has no parameter FW_AIRSPD_MIN"
    trimmed = [
        (a + FW_AIRSPD_TRIM_S, b - FW_AIRSPD_TRIM_S)
        for a, b in spans if b - a > 2.0 * FW_AIRSPD_TRIM_S
    ] or spans
    t = np.asarray(airspeed.t, dtype=np.float64)
    y = np.asarray(airspeed.y, dtype=np.float64)
    mask = (
        inside(t, mode_spans(trimmed, ctx.segments.modes, FW_CRUISE_MODES))
        & np.isfinite(y) & (y > 0.5)
    )
    if not mask.any():
        return "minimum airspeed: no cruise air time in a controlled mode"
    lim = float(v_min)
    i = int(np.flatnonzero(mask)[np.argmin(y[mask])])
    val, at = float(y[i]), float(t[i])
    ratio = val / lim
    measure = "commands.limits.fw_airspeed_min_ratio"
    detail = (
        f"Cruise airspeed dipped to {val:.1f} m/s at {at:.1f} s, "
        f"{ratio * 100:.0f} % of FW_AIRSPD_MIN ({lim:g} m/s)."
    )
    window = around(at, ctx.log.duration_s)
    fid = "commands.limits.fw_airspeed_min"
    finding = Finding(
        fid, "commands", "info", "Airspeed above minimum", detail, val, "m/s",
        None, None, window, [airspeed.name], fid, measures={measure: lim},
    )
    plot = PlotSpec(fid, "commands", "Airspeed above minimum",
                    [PlotPanel("Airspeed [m/s]", [airspeed.name])], window)
    return finding, plot, {measure: ratio}, airspeed


def _run_fixed_wing(ctx: AnalysisContext, spans: list[Span]) -> AnalyzerOutput:
    vz = sig(ctx, "velocity.z")
    climb = descent = None
    if vz is not None:
        down = np.asarray(vz.y, dtype=np.float64)
        climb = Signal("derived:commands.climb_rate", vz.t, -down, "m/s")
        descent = Signal("derived:commands.descent_rate", vz.t, down, "m/s")
    euler = _euler_deg(ctx)
    roll = euler[0] if euler is not None else None
    pitch = euler[1] if euler is not None else None
    airspeed = _calibrated_airspeed(ctx)

    items = (
        ("fw_roll", "Roll angle against its limit", roll, "attitude.q0..3",
         [("FW_R_LIM", FW_CONTROLLED_MODES)], "bank angle"),
        ("fw_airspeed_max", "Airspeed against its limit", airspeed, "air.true_airspeed",
         [("FW_AIRSPD_MAX", FW_CONTROLLED_MODES)], "airspeed"),
        ("fw_climb", "Climb rate against its limit", climb, "velocity.z",
         [("FW_T_CLMB_MAX", FW_CONTROLLED_MODES)], "climb rate"),
        ("fw_sink", "Sink rate against its limit", descent, "velocity.z",
         [("FW_T_SINK_MAX", FW_CONTROLLED_MODES)], "sink rate"),
    )
    out = AnalyzerOutput()
    results = [
        *(_worst(ctx, key, title, signal, missing, limits, spans, what)
          for key, title, signal, missing, limits, what in items),
        _fw_pitch_limit(ctx, pitch, spans),
        _fw_airspeed_min(ctx, airspeed, spans),
    ]
    for got in results:
        if isinstance(got, str):
            out.not_applicable.append(got)
            continue
        finding, plot, measures, shown = got
        out.findings.append(finding)
        out.plots.append(plot)
        out.measures.update(measures)
        if shown.name.startswith("derived:"):
            out.derived[shown.name.removeprefix("derived:")] = shown
    if not out.findings:
        raise NotApplicable("; ".join(out.not_applicable))
    return out


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    spans = air(ctx)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    if ctx.vehicle.vehicle_class == "fixed_wing":
        return _run_fixed_wing(ctx, spans)
    vz = sig(ctx, "velocity.z")
    climb = descent = None
    if vz is not None:
        down = np.asarray(vz.y, dtype=np.float64)  # NED: positive is down
        climb = Signal("derived:commands.climb_rate", vz.t, -down, "m/s")
        descent = Signal("derived:commands.descent_rate", vz.t, down, "m/s")
    ax, ay = sig(ctx, "acceleration.x"), sig(ctx, "acceleration.y")
    accel = None
    if ax is not None and ay is not None:
        t = np.asarray(ax.t, dtype=np.float64)
        norm = np.hypot(
            _smoothed(t, np.asarray(ax.y, dtype=np.float64), ACCEL_SMOOTH_S),
            _smoothed(t, np.asarray(ay.y, dtype=np.float64), ACCEL_SMOOTH_S),
        )
        accel = Signal("derived:commands.horizontal_acceleration", t, norm, "m/s^2")

    items = (
        ("speed", "Speed against its limit", _horizontal_speed(ctx), "velocity.x or velocity.y",
         [("MPC_XY_VEL_MAX", POSITION_MODES)], "horizontal speed"),
        ("tilt", "Tilt against its limit", _tilt(ctx), "attitude.q0..3",
         [("MPC_TILTMAX_AIR", POSITION_MODES), ("MPC_MAN_TILT_MAX", STICK_TILT_MODES)], "tilt"),
        ("climb", "Climb rate against its limit", climb, "velocity.z",
         [("MPC_Z_VEL_MAX_UP", ALTITUDE_MODES)], "climb rate"),
        ("descent", "Descent rate against its limit", descent, "velocity.z",
         [("MPC_Z_VEL_MAX_DN", ALTITUDE_MODES)], "descent rate"),
        ("acceleration", "Horizontal acceleration against its limit", accel,
         "acceleration.x or acceleration.y", [("MPC_ACC_HOR_MAX", POSITION_MODES)],
         f"horizontal acceleration (averaged over {ACCEL_SMOOTH_S:g} s)"),
    )
    out = AnalyzerOutput()
    for key, title, signal, missing, limits, what in items:
        got = _worst(ctx, key, title, signal, missing, limits, spans, what)
        if isinstance(got, str):
            out.not_applicable.append(got)
            continue
        finding, plot, measures, shown = got
        out.findings.append(finding)
        out.plots.append(plot)
        out.measures.update(measures)
        if shown.name.startswith("derived:"):
            out.derived[shown.name.removeprefix("derived:")] = shown
    if not out.findings:
        raise NotApplicable("; ".join(out.not_applicable))
    return out


MEASURES = tuple(
    MeasureInfo(f"commands.limits.{key}_ratio", "", text)
    for key, text in (
        ("speed", "Largest horizontal speed over MPC_XY_VEL_MAX, in position-controlled modes"),
        ("tilt", "Largest tilt over the tilt limit of the mode flown (MPC_TILTMAX_AIR, or "
                 "MPC_MAN_TILT_MAX on the sticks)"),
        ("climb", "Largest climb rate over MPC_Z_VEL_MAX_UP, in altitude-controlled modes"),
        ("descent", "Largest descent rate over MPC_Z_VEL_MAX_DN, in altitude-controlled modes"),
        ("acceleration", "Largest horizontal acceleration over MPC_ACC_HOR_MAX, in "
                         "position-controlled modes"),
        ("fw_roll", "Largest fixed-wing bank angle over FW_R_LIM, in controlled modes"),
        ("fw_pitch", "Largest fixed-wing pitch angle over FW_P_LIM_MAX / FW_P_LIM_MIN"),
        ("fw_airspeed_max", "Largest airspeed over FW_AIRSPD_MAX, in controlled modes"),
        ("fw_airspeed_min", "Lowest cruise airspeed over FW_AIRSPD_MIN, in controlled modes"),
        ("fw_climb", "Largest fixed-wing climb rate over FW_T_CLMB_MAX, in controlled modes"),
        ("fw_sink", "Largest fixed-wing sink rate over FW_T_SINK_MAX, in controlled modes"),
    )
)

ANALYZER = Analyzer(
    "configured_limits", "commands", ("multicopter", "fixed_wing"), CANONICALS, run, MEASURES
)
