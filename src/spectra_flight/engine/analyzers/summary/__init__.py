"""The flight summary job: headline numbers, health findings and the timeline events."""

from __future__ import annotations

from .._common import air as _air
from ..base import AnalysisContext, Analyzer, AnalyzerOutput
from .events import MESSAGE_MERGE_GAP_S, _events
from .flight import BATTERY_MIN_VALID_V, _entry, _overview, _summary_entries
from .health import (
    _CHECKS,
    _CLIP_AXES,
    _RESET_COUNTERS,
    DROPOUT_WARN_S,
    GPS_MAX_EPH_M,
    GPS_MIN_FIX_TYPE,
    GPS_MIN_SATELLITES,
    LINK_LOSS_LIMIT_S,
    MAX_LISTED_PARAMS,
    RESET_ROUTINE_S,
    VIBRATION_FAIL_M_S2,
    VIBRATION_WARN_M_S2,
    WINDOW_HALF_S,
    _abnormal_end,
    _changed_params,
)

__all__ = [
    "ANALYZER",
    "BATTERY_MIN_VALID_V",
    "CANONICALS",
    "DROPOUT_WARN_S",
    "GPS_MAX_EPH_M",
    "GPS_MIN_FIX_TYPE",
    "GPS_MIN_SATELLITES",
    "LINK_LOSS_LIMIT_S",
    "MAX_LISTED_PARAMS",
    "MESSAGE_MERGE_GAP_S",
    "RESET_ROUTINE_S",
    "VIBRATION_FAIL_M_S2",
    "VIBRATION_WARN_M_S2",
    "WINDOW_HALF_S",
    "run",
]

CANONICALS = (
    "velocity.x", "velocity.y", "position.z",
    "attitude.q0", "attitude.q1", "attitude.q2", "attitude.q3",
    "battery.voltage", "battery.remaining", "battery.discharged_mah",
    "imu.accel_vibration_metric", *_CLIP_AXES,
    "gps.fix_type", "gps.satellites", "gps.eph",
    "rc.signal_lost", "link.gcs_lost", "status.failsafe", *_RESET_COUNTERS.values(),
)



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
