"""The flight summary job: headline numbers, health findings and the timeline events."""

from __future__ import annotations

from dataclasses import replace

from .._common import air as _air
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo
from .events import MESSAGE_MERGE_GAP_S, _events
from .flight import BATTERY_MIN_VALID_V, _entry, _overview, _summary_entries
from .health import (
    _CHECKS,
    _CLIP_AXES,
    _RESET_COUNTERS,
    MAX_LISTED_PARAMS,
    RESET_ROUTINE_S,
    WINDOW_HALF_S,
    _abnormal_end,
    _changed_params,
    _esc_health,
)

__all__ = [
    "ANALYZER",
    "BATTERY_MIN_VALID_V",
    "CANONICALS",
    "MAX_LISTED_PARAMS",
    "MESSAGE_MERGE_GAP_S",
    "RESET_ROUTINE_S",
    "WINDOW_HALF_S",
    "run",
]

CANONICALS = (
    "velocity.x", "velocity.y", "position.z",
    "air.calibrated_airspeed", "air.indicated_airspeed", "air.true_airspeed", "air.rho",
    "attitude.q0", "attitude.q1", "attitude.q2", "attitude.q3",
    "battery.voltage", "battery.remaining", "battery.discharged_mah",
    "imu.accel_vibration_metric", *_CLIP_AXES,
    "gps.fix_type", "gps.satellites", "gps.eph",
    "rc.signal_lost", "link.gcs_lost", "status.failsafe", *_RESET_COUNTERS.values(),
    *(f"motors.output{i}" for i in range(12)),
    "esc.count", "esc.online_flags", "esc.armed_flags",
    *(f"esc.rpm{i}" for i in range(12)),
    *(f"esc.voltage{i}" for i in range(12)),
    *(f"esc.current{i}" for i in range(12)),
    *(f"esc.temperature{i}" for i in range(12)),
    *(f"esc.error_count{i}" for i in range(12)),
    *(f"esc.failures{i}" for i in range(12)),
    *(f"esc.actuator_function{i}" for i in range(12)),
    *(f"esc.timestamp{i}" for i in range(12)),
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
    for optional in (_changed_params, _abnormal_end, _esc_health):
        result = optional(ctx, air)
        if result is not None:
            out.findings.extend(result.findings)
            out.plots.extend(result.plots)
            out.measures.update(result.measures)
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


MEASURES = tuple(
    replace(info, selection="flight")  # a whole-flight number: no `when`
    for info in (
        MeasureInfo("summary.flight_time_s", "s", "Time in the air"),
        MeasureInfo("summary.distance_m", "m", "Horizontal distance flown"),
        MeasureInfo("summary.max_speed_m_s", "m/s", "Highest horizontal speed in the air"),
        MeasureInfo("summary.max_airspeed_m_s", "m/s", "Highest airspeed in the air"),
        MeasureInfo("summary.min_airspeed_m_s", "m/s", "Lowest cruise airspeed in the air"),
        MeasureInfo("summary.min_stall_margin_ratio", "",
                    "Lowest cruise airspeed over FW_AIRSPD_STALL (or FW_AIRSPD_MIN)"),
        MeasureInfo("summary.max_altitude_m", "m", "Highest altitude above takeoff"),
        MeasureInfo("summary.max_tilt_deg", "deg", "Largest tilt in the air"),
        MeasureInfo("summary.battery_min_v", "V", "Lowest battery voltage"),
        MeasureInfo("summary.vibration_max_m_s2", "m/s^2",
                    "Peak accelerometer vibration in the air"),
        MeasureInfo("summary.accel_clip_count", "count", "Accelerometer clips in the air"),
        MeasureInfo("summary.gps_min_fix_type", "", "Lowest GPS fix type in the air"),
        MeasureInfo("summary.gps_min_satellites", "satellites", "Fewest GPS satellites in the air"),
        MeasureInfo("summary.gps_max_eph_m", "m", "Worst GPS horizontal accuracy in the air"),
        MeasureInfo("summary.rc_lost_s", "s", "Time without the RC link in the air"),
        MeasureInfo("summary.data_link_lost_s", "s",
                    "Time without the ground station link in the air"),
        MeasureInfo("summary.dropout_total_s", "s", "Time lost to logging dropouts"),
        MeasureInfo("summary.esc_dropout_s", "s",
                    "Worst-ESC telemetry or zero-RPM-while-commanded dropout time in the air"),
        MeasureInfo("summary.esc_rpm_tracking_error_pct", "%",
                    "Worst-ESC RPM tracking RMS error as % of median flying RPM"),
        MeasureInfo("summary.vtol_hover_time_s", "s", "VTOL time spent in hover (multicopter)"),
        MeasureInfo("summary.vtol_transition_time_s", "s", "VTOL time spent in transitions"),
        MeasureInfo("summary.vtol_cruise_time_s", "s", "VTOL time spent in cruise (fixed-wing)"),
    )
)

ANALYZER = Analyzer("summary", "summary", ("*",), CANONICALS, run, MEASURES)
