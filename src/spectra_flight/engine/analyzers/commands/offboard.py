"""Offboard control: how steadily the external setpoints arrived, and how far they jumped.

PX4 needs offboard setpoints at more than 2 Hz and leaves the mode when they stop for
COM_OF_LOSS_T. The log holds what the logger kept of the stream, which may be fewer samples
than were sent, so the rate here is a lower bound; a gap in the log longer than the logger's
own interval is a gap in the stream.
"""

from __future__ import annotations

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...signals import Signal
from .._common import selected, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ._shared import around, inside

MODE = "OFFBOARD"
CANONICALS = (
    "offboard.heartbeat",
    *(f"trajectory_setpoint.{a}" for a in "xyz"),
)


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    spans = selected(ctx, [(m.t0, m.t1) for m in ctx.segments.in_mode(MODE)])
    if not spans:
        where = "" if ctx.selection is None else " in the selected time"
        raise NotApplicable(f"the vehicle was never in Offboard mode{where}")
    stream = sig(ctx, "offboard.heartbeat") or sig(ctx, "trajectory_setpoint.x")
    position = [sig(ctx, f"trajectory_setpoint.{a}") for a in "xyz"]
    if stream is None:
        raise NotApplicable(
            "the log has no offboard_control_mode and no trajectory_setpoint to time the "
            "offboard stream by"
        )
    total = float(sum(b - a for a, b in spans))
    t = np.asarray(stream.t, dtype=np.float64)
    intervals: list[tuple[float, float]] = []  # (time of the sample that ended it, interval)
    for a, b in spans:
        ts = t[(t >= a) & (t <= b)]
        # the wait for the first setpoint after entering, then between setpoints, then until
        # the mode was left
        edges = np.concatenate([[a], ts, [b]])
        intervals += list(zip(edges[1:], np.diff(edges), strict=True))
    n = int(inside(t, spans).sum())
    if n < 2:
        raise NotApplicable(
            f"the log holds {n} offboard setpoints in the {total:.1f} s in Offboard mode"
        )
    at, gap = max(intervals, key=lambda r: r[1])
    between = np.concatenate([np.diff(t[(t >= a) & (t <= b)]) for a, b in spans])
    rate = float(1.0 / np.median(between)) if len(between) else float("nan")
    measures = {
        "commands.offboard.time_s": total,
        "commands.offboard.max_gap_s": float(gap),
        "commands.offboard.rate_hz": rate,
    }
    detail = (
        f"Offboard for {total:.1f} s: setpoints in the log at {rate:.1f} Hz, the longest gap "
        f"{gap:.2f} s ending at {at:.1f} s"
    )
    refs = [stream.name]
    panels = []
    if all(p is not None for p in position):
        tp = np.asarray(position[0].t, dtype=np.float64)
        xyz = np.stack([np.asarray(p.y, dtype=np.float64) for p in position])
        step = np.linalg.norm(np.diff(xyz, axis=1), axis=0)
        both = inside(tp[1:], spans) & inside(tp[:-1], spans) & np.isfinite(step)
        if both.any():
            k = int(np.flatnonzero(both)[np.argmax(step[both])])
            measures["commands.offboard.setpoint_step_max_m"] = float(step[k])
            detail += (
                f"; the position setpoint moved at most {step[k]:.2f} m between two logged "
                f"samples (at {tp[k + 1]:.1f} s)"
            )
        refs += [p.name for p in position]
        panels.append(PlotPanel("Position setpoint [m]", [p.name for p in position],
                                ["north", "east", "down"]))
    detail += ". The logger may keep fewer setpoints than were sent, so the rate is a lower bound."
    fid = "commands.offboard"
    ref = f"derived:{fid}.interval"
    times = np.array([r[0] for r in intervals])
    order = np.argsort(times, kind="stable")
    interval = Signal(ref, times[order], np.array([r[1] for r in intervals])[order], "s")
    window = around(at, ctx.log.duration_s)
    finding = Finding(
        fid, "commands", "info", "Offboard setpoint stream", detail, float(gap), "s", None, None,
        window, [*refs, ref], fid, measures={"commands.offboard.max_gap_s": 1.0},
    )
    plot = PlotSpec(
        fid, "commands", "Offboard setpoint stream",
        [PlotPanel("Time since the previous setpoint [s]", [ref]), *panels], window,
    )
    return AnalyzerOutput(
        findings=[finding], plots=[plot], measures=measures,
        derived={ref.removeprefix("derived:"): interval},
    )


MEASURES = (
    MeasureInfo("commands.offboard.time_s", "s", "Time in Offboard mode"),
    MeasureInfo("commands.offboard.max_gap_s", "s",
                "Longest time without an offboard setpoint in the log, in Offboard mode"),
    MeasureInfo("commands.offboard.rate_hz", "Hz",
                "Rate of the offboard setpoints in the log (a lower bound on the rate sent)"),
    MeasureInfo("commands.offboard.setpoint_step_max_m", "m",
                "Largest move of the offboard position setpoint between two logged samples"),
)

ANALYZER = Analyzer("offboard_stream", "commands", ("*",), CANONICALS, run, MEASURES)
