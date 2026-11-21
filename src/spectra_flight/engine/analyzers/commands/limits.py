"""Limits respected: speed, tilt, climb and descent rate and horizontal acceleration against
the limits configured in the vehicle's own parameters.

Each measure is a ratio: the largest value in the air over the parameter that limits it, in the
modes where that parameter applies. 1 is exactly at the limit. A controller limits what it asks
for, not what the vehicle does, so a little over 1 is tracking error; well over 1 means the
limit is not holding. Acro and Offboard are left out: no MPC limit bounds an attitude or rate
commanded directly.
"""

from __future__ import annotations

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ..summary.flight import _horizontal_speed, _tilt
from ..tuning.loops import mode_spans
from ._shared import ALTITUDE_MODES, POSITION_MODES, STICK_TILT_MODES, around, inside

ACCEL_SMOOTH_S = 0.5  # the acceleration estimate is averaged over this before it is compared

CANONICALS = (
    "velocity.x", "velocity.y", "velocity.z", "acceleration.x", "acceleration.y",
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


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    spans = air(ctx)
    if not spans:
        raise NotApplicable("the log has no in-air time")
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
    )
)

ANALYZER = Analyzer("configured_limits", "commands", ("multicopter",), CANONICALS, run, MEASURES)
