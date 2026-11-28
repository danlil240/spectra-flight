"""Setpoints against response at the position level: how far the vehicle was from the position,
altitude and velocity the controller was asked to hold.

The tuning job gives the RMS error per axis and loop. This one gives what a check on a command
wants: the horizontal error as one distance, the worst moment as well as the RMS, and the RMS
in each flight mode. Only samples with a setpoint count; PX4 leaves the setpoint NaN on an axis
it does not control.
"""

from __future__ import annotations

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import Span, air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ._shared import around, held, inside

# A setpoint older than this is not held any more (the topic stops in modes without a position
# controller); the public logs publish it at 10 Hz or faster.
SETPOINT_MAX_AGE_S = 0.5
MIN_TIME_S = 2.0  # less time than this with a setpoint is not worth a number
MAX_MODES_LISTED = 4

CANONICALS = (
    *(f"position.{a}" for a in "xyz"),
    *(f"velocity.{a}" for a in "xyz"),
    *(f"position_setpoint.{a}" for a in "xyz"),
    *(f"velocity_setpoint.{a}" for a in "xyz"),
    # Not read here: the demand that the `when` names speed_setpoint and climb_setpoint read
    # (check_selection.SAMPLE_SIGNALS), so a filtered load keeps it for this analyzer's
    # sample measures.
    *(f"trajectory_setpoint.v{a}" for a in "xyz"),
    "tecs.altitude_sp", "tecs.altitude_filtered",
    "tecs.airspeed_sp", "tecs.airspeed_filtered",
)

# key, title, unit, measured canonicals, setpoint canonicals, what the detail calls it
_ITEMS = (
    ("position.horizontal", "Horizontal position error", "m",
     ("position.x", "position.y"), ("position_setpoint.x", "position_setpoint.y"),
     "from its position setpoint, horizontally"),
    ("altitude", "Altitude error", "m",
     ("position.z",), ("position_setpoint.z",), "from its altitude setpoint"),
    ("velocity.horizontal", "Horizontal velocity error", "m/s",
     ("velocity.x", "velocity.y"), ("velocity_setpoint.x", "velocity_setpoint.y"),
     "from its horizontal velocity setpoint"),
    ("velocity.vertical", "Vertical velocity error", "m/s",
     ("velocity.z",), ("velocity_setpoint.z",), "from its vertical velocity setpoint"),
)

_FW_ITEMS = (
    ("altitude", "Altitude error", "m",
     ("tecs.altitude_filtered",), ("tecs.altitude_sp",), "from its TECS altitude setpoint"),
    ("airspeed", "Airspeed error", "m/s",
     ("tecs.airspeed_filtered",), ("tecs.airspeed_sp",), "from its TECS airspeed setpoint"),
)


def _names(key: str, unit: str) -> tuple[str, str]:
    suffix = unit.replace("/", "_")
    return f"commands.{key}_error_rms_{suffix}", f"commands.{key}_error_max_{suffix}"


def _per_mode(t: np.ndarray, error: np.ndarray, ctx: AnalysisContext, unit: str) -> str:
    dt = np.gradient(t) if len(t) > 1 else np.ones(len(t))
    rows: list[tuple[float, str, float]] = []
    for name in dict.fromkeys(m.name for m in ctx.segments.modes):
        mask = inside(t, [(m.t0, m.t1) for m in ctx.segments.in_mode(name)]) & np.isfinite(error)
        time = float(dt[mask].sum())
        if time >= MIN_TIME_S:
            rows.append((time, name, float(np.sqrt(np.mean(error[mask] ** 2)))))
    rows.sort(reverse=True)
    return ", ".join(f"{name} {rms:.2f} {unit}" for _, name, rms in rows[:MAX_MODES_LISTED])


def _item(ctx: AnalysisContext, spans: list[Span], item: tuple):
    key, title, unit, measured, setpoints, what = item
    meas = [sig(ctx, name) for name in measured]
    sps = [sig(ctx, name) for name in setpoints]
    if any(s is None for s in meas):
        return f"{title.lower()}: the log has no {' or '.join(measured)}"
    if any(s is None for s in sps):
        return f"{title.lower()}: the log has no {' or '.join(setpoints)}"
    t = np.asarray(meas[0].t, dtype=np.float64)
    parts = [
        np.asarray(m.y, dtype=np.float64) - held(sp, t, SETPOINT_MAX_AGE_S)
        for m, sp in zip(meas, sps, strict=True)
    ]
    error = np.hypot(*parts) if len(parts) == 2 else np.abs(parts[0])
    error = np.where(inside(t, spans), error, np.nan)
    valid = np.isfinite(error)
    dt = np.gradient(t) if len(t) > 1 else np.ones(len(t))
    time = float(dt[valid].sum())
    if time < MIN_TIME_S:
        return f"{title.lower()}: under {MIN_TIME_S:g} s in the air with that setpoint"
    rms = float(np.sqrt(np.mean(error[valid] ** 2)))
    i = int(np.nanargmax(error))
    worst, at = float(error[i]), float(t[i])
    rms_name, max_name = _names(key, unit)
    by_mode = _per_mode(t, error, ctx, unit)
    detail = (
        f"The vehicle was {rms:.2f} {unit} RMS {what}, {worst:.2f} {unit} at worst (at "
        f"{at:.1f} s), over the {time:.0f} s in the air with that setpoint"
        + (f". By mode: {by_mode}" if by_mode else "")
        + "."
    )
    window = around(at, ctx.log.duration_s)
    fid = f"commands.{key}"
    ref = f"derived:{fid}_error"
    refs = [s.name for s in (*sps, *meas)]
    labels = [f"{'setpoint' if k < len(sps) else 'measured'} {name.rsplit('.', 1)[-1]}"
              for k, name in enumerate((*setpoints, *measured))]
    finding = Finding(
        fid, "commands", "info", title, detail, rms, unit, None, None, window, [*refs, ref],
        fid, measures={rms_name: 1.0},
    )
    plot = PlotSpec(
        fid, "commands", title,
        [PlotPanel(f"{title} [{unit}]", [ref]), PlotPanel(f"[{unit}]", refs, labels)], window,
    )
    return finding, plot, {rms_name: rms, max_name: worst}, Signal(ref, t, error, unit)


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    spans = air(ctx)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    out = AnalyzerOutput()
    items = _FW_ITEMS if ctx.vehicle.vehicle_class == "fixed_wing" else _ITEMS
    for item in items:
        got = _item(ctx, spans, item)
        if isinstance(got, str):
            out.not_applicable.append(got)
            continue
        finding, plot, measures, error = got
        out.findings.append(finding)
        out.plots.append(plot)
        out.measures.update(measures)
        out.derived[error.name.removeprefix("derived:")] = error
    if not out.findings:
        raise NotApplicable("; ".join(out.not_applicable))
    return out


_ALL_MEASURE_ITEMS = (
    *_ITEMS,
    ("airspeed", "Airspeed error", "m/s",
     ("tecs.airspeed_filtered",), ("tecs.airspeed_sp",), "from its TECS airspeed setpoint"),
)

MEASURES = tuple(
    info
    for key, title, unit, _, _, what in _ALL_MEASURE_ITEMS
    for info in (
        MeasureInfo(_names(key, unit)[0], unit,
                    f"RMS distance of the vehicle {what}, in the air", "sample"),
        MeasureInfo(_names(key, unit)[1], unit,
                    f"Largest distance of the vehicle {what}, in the air", "sample"),
    )
)

ANALYZER = Analyzer(
    "setpoint_response", "commands", ("multicopter", "fixed_wing"), CANONICALS, run, MEASURES
)
