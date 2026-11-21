"""Requested mode against actual mode: the time in the air the vehicle was not in the mode the
user or the mission asked for.

PX4 logs both: `nav_state_user_intention` is what was asked for, `nav_state` what is flown.
They differ while a failsafe holds the vehicle (hold, return, land, descend), or when a
requested mode was refused.
"""

from __future__ import annotations

import numpy as np

from ...results import Finding, PlotPanel, PlotSpec
from ...topic_map import nav_state_name
from .._common import air, sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo, NotApplicable
from ._shared import around, inside

MAX_LISTED = 5
CANONICALS = ("status.nav_state", "status.nav_state_user_intention")


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    actual, asked = sig(ctx, "status.nav_state"), sig(ctx, "status.nav_state_user_intention")
    if actual is None:
        raise NotApplicable("the log has no status.nav_state")
    if asked is None:
        raise NotApplicable(
            "the log does not record the requested mode (status.nav_state_user_intention, "
            "PX4 1.14 and later)"
        )
    spans = air(ctx)
    if not spans:
        raise NotApplicable("the log has no in-air time")
    t = np.asarray(actual.t, dtype=np.float64)
    flown, wanted = actual.y.astype(np.int64), asked.y.astype(np.int64)
    differs = (flown != wanted) & inside(t, spans)
    end = float(ctx.log.duration_s)
    stops = np.append(t[1:], max(end, float(t[-1])))  # each sample holds until the next

    # Episodes: runs of consecutive differing samples, each clipped to the air span it is in.
    episodes: list[tuple[float, float, int, list[int]]] = []  # start, stop, asked, flown modes
    i, n = 0, len(t)
    while i < n:
        if not differs[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and differs[j + 1] and wanted[j + 1] == wanted[i]:
            j += 1
        span_end = next(t1 for t0, t1 in spans if t0 <= t[i] <= t1)
        modes = list(dict.fromkeys(int(m) for m in flown[i : j + 1]))
        episodes.append((float(t[i]), float(min(stops[j], span_end)), int(wanted[i]), modes))
        i = j + 1

    total = float(sum(b - a for a, b, _, _ in episodes))
    measures = {
        "commands.mode_mismatch_s": total,
        "commands.mode_mismatch_count": float(len(episodes)),
    }
    if episodes:
        listed = "; ".join(
            f"at {a:.1f} s for {b - a:.1f} s {nav_state_name(want)} was requested and "
            f"{' then '.join(nav_state_name(m) for m in modes)} flown"
            for a, b, want, modes in episodes[:MAX_LISTED]
        )
        more = f"; and {len(episodes) - MAX_LISTED} more" if len(episodes) > MAX_LISTED else ""
        detail = (
            f"The vehicle was not in the requested mode for {total:.1f} s of the air time, in "
            f"{len(episodes)} stretches: {listed}{more}. A failsafe or a refused mode change "
            "does this."
        )
        window = around(episodes[0][0], end)
    else:
        detail = "The vehicle flew the requested mode for the whole air time."
        window = (spans[0][0], spans[-1][1])
    fid = "commands.mode"
    finding = Finding(
        fid, "commands", "info", "Requested mode against actual mode", detail, total, "s",
        None, None, window, [asked.name, actual.name], fid,
        measures={"commands.mode_mismatch_s": 1.0},
    )
    plot = PlotSpec(
        fid, "commands", "Requested and actual mode",
        [PlotPanel("nav_state", [asked.name, actual.name], ["requested", "actual"])], window,
    )
    return AnalyzerOutput(findings=[finding], plots=[plot], measures=measures)


MEASURES = (
    MeasureInfo("commands.mode_mismatch_s", "s",
                "Air time the vehicle was not in the requested mode"),
    MeasureInfo("commands.mode_mismatch_count", "stretches",
                "Stretches of the air time the vehicle was not in the requested mode"),
)

ANALYZER = Analyzer("requested_mode", "commands", ("*",), CANONICALS, run, MEASURES)
