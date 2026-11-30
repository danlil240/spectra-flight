"""The crash investigation job: onset detection, pre-incident timeline, 9 evidence-backed
suspects with temporal causality, and optional physical model counterfactuals (`--model`)."""

from __future__ import annotations

from ...results import Finding, PlotPanel, PlotSpec
from .._common import sig
from ..base import AnalysisContext, Analyzer, AnalyzerOutput, MeasureInfo
from .model_gap import ModelGap, analyze_model_gap, detect_model_divergence
from .onset import Onset, detect_onset
from .suspects import Suspect, evaluate_suspects
from .timeline import TimelineEntry, build_timeline

CANONICALS: tuple[str, ...] = (
    "status.nav_state",
    "status.arming_state",
    "status.failsafe",
    "status.failure_detector",
    "status.disarming_reason",
    "land.landed",
    "land.freefall",
    "armed.manual_lockdown",
    "switches.kill_switch",
    "failure_detector.motor",
    "failure_detector.motor_mask",
    "failure_detector.imbalanced_prop",
    "failure_detector.battery",
    "failsafe.battery_warning",
    "failsafe.battery_unhealthy",
    "failsafe.attitude_invalid",
    "failsafe.angular_velocity_invalid",
    "failsafe.local_position_invalid",
    "failsafe.local_velocity_invalid",
    "failsafe.offboard_lost",
    "failsafe.fd_critical",
    "failsafe.fd_motor",
    "failsafe.fd_imbalanced_prop",
    *(f"rate.{ax}.{kind}" for ax in ("roll", "pitch", "yaw") for kind in ("measured", "setpoint")),
    *(f"angular_accel.{ax}" for ax in "xyz"),
    *(f"attitude.q{i}" for i in range(4)),
    *(f"attitude_setpoint.q{i}" for i in range(4)),
    *(f"specific_force.{ax}" for ax in "xyz"),
    *(f"velocity.{ax}" for ax in "xyz"),
    "position.z",
    *(f"motors.output{i}" for i in range(12)),
    *(f"allocator.unallocated_torque{i}" for i in range(3)),
    "allocator.handled_motor_failure_mask",
    *(f"allocator.actuator_saturation{i}" for i in range(12)),
    "battery.voltage",
    "battery.current",
    "battery.remaining",
    "battery.warning",
    "battery.faults",
    "estimator.vel_test_ratio",
    "estimator.pos_test_ratio",
    "estimator.hgt_test_ratio",
    "estimator.mag_test_ratio",
    "estimator.filter_fault_flags",
    *(f"estimator.{n}_reset_counter" for n in ("xy", "z", "vxy", "vz", "heading", "quat")),
    "estimator.cs_mag_field_disturbed",
    "estimator.cs_mag_fault",
    "estimator.cs_inertial_dead_reckoning",
    "estimator.fs_bad_acc_clipping",
    "estimator.reject_hor_vel",
    "estimator.reject_ver_vel",
    "estimator.reject_hor_pos",
    "estimator.reject_yaw",
    "estimator.gps_data_stopped",
    "estimator.gps_fusion_timeout",
    "estimator.stopping_mag_use",
    "estimator.emergency_yaw_reset",
    "estimator.instance_changed_count",
    "gps.fix_type",
    "gps.satellites",
    "gps.eph",
    "gps.jamming_state",
    "gps.spoofing_state",
    *(f"mag.{ax}" for ax in "xyz"),
    "imu.accel_vibration_metric",
    *(f"imu.accel_clipping{i}" for i in range(3)),
    *(f"imu.gyro_clipping{i}" for i in range(3)),
    "imu.accel_inconsistency0",
    "rc.signal_lost",
    "link.gcs_lost",
    *(f"stick.{ax}" for ax in ("roll", "pitch", "yaw", "throttle")),
    "offboard.heartbeat",
    *(f"trajectory_setpoint.{ax}" for ax in ("x", "y", "z", "vx", "vy", "vz")),
    "command_ack.id",
    "command_ack.result",
    "air.calibrated_airspeed",
    "air.indicated_airspeed",
    "air.true_airspeed",
    "air.rho",
    "air.airspeed_source",
    "vtol.state",
    "vtol.fw_system_failure",
    "tiltrotor.tilt",
)

_TIER_LEVEL = {"strong": "fail", "possible": "warning", "secondary": "info"}
_TIER_TAG = {"strong": "strong evidence", "possible": "possible", "secondary": "after onset"}


def _overview_plot(ctx: AnalysisContext, onset: Onset) -> PlotSpec | None:
    panels: list[PlotPanel] = []
    rates = [s for ax in ("roll", "pitch", "yaw") if (s := sig(ctx, f"rate.{ax}.measured"))]
    if rates:
        panels.append(PlotPanel("Body rates [rad/s]", [r.name for r in rates],
                                ["roll", "pitch", "yaw"][:len(rates)]))
    motors = [s for i in range(12) if (s := sig(ctx, f"motors.output{i}")) is not None]
    if motors:
        panels.append(PlotPanel("Motor command", [m.name for m in motors],
                                [f"M{i + 1}" for i in range(len(motors))]))
    fz = sig(ctx, "specific_force.z")
    if fz is not None:
        panels.append(PlotPanel("Body-z accel [m/s^2]", [fz.name], ["f_z"]))
    volt = sig(ctx, "battery.voltage")
    if volt is not None:
        panels.append(PlotPanel("Battery [V]", [volt.name], ["voltage"]))
    if not panels:
        return None
    return PlotSpec("crash.overview", "crash", "Incident overview", panels, onset.window)


def _serialize_suspect(s: Suspect, rank: int) -> dict:
    return {
        "key": s.key,
        "title": s.title,
        "status": s.status,
        "rank": rank,
        "first_t": s.first_t,
        "timing": s.timing,
        "summary": s.summary,
        "plot": s.plot_id,
        "metrics": dict(s.metrics),
    }


def _serialize_model_gap(gap: ModelGap | None) -> dict | None:
    if gap is None or not gap.checked:
        return None
    return {
        "checked": gap.checked,
        "baseline_ok": gap.baseline_ok,
        "residual_ratio": gap.residual_ratio,
        "best_rotor": gap.best_rotor,
        "candidate_rotors": list(gap.candidate_rotors),
        "fault_factor": gap.fault_factor,
        "t_fail": gap.t_fail,
        "residual_reduction": gap.residual_reduction,
        "note": gap.note,
    }


def _timeline_summary(entries: list[TimelineEntry]) -> str:
    if not entries:
        return "No notable events were logged in the pre-incident window."
    shown = entries[:8]
    lines = [f"t={e.t:.1f} s ({e.dt_onset:+.1f} s): {e.text}" for e in shown]
    extra = f" (+{len(entries) - len(shown)} more)" if len(entries) > len(shown) else ""
    return "; ".join(lines) + extra + "."


def run(ctx: AnalysisContext) -> AnalyzerOutput:
    out = AnalyzerOutput()
    div = detect_model_divergence(ctx) if ctx.model is not None else None
    onset = detect_onset(ctx, *(div if div is not None else (None, "")))

    if onset is None:
        out.findings.append(Finding(
            id="crash.status",
            job="crash",
            level="pass",
            title="No crash or loss of control detected",
            detail="No attitude failure, freefall, loss of control, in-air termination, "
                   "failsafe, or abnormal flight end was detected.",
            value=0.0,
            unit="",
            measures={"crash.incident": 1.0},
        ))
        out.measures["crash.incident"] = 0.0
        out.crash = {
            "detected": False,
            "severity": "none",
            "t_onset": None,
            "t_event": None,
            "window": None,
            "triggers": [],
            "timeline": [],
            "suspects": [],
            "model_gap": None,
        }
        return out

    model_gap = (
        analyze_model_gap(ctx, onset.t_onset, onset.t_event) if ctx.model is not None else None
    )
    if model_gap and model_gap.derived:
        out.derived.update(model_gap.derived)

    timeline = build_timeline(ctx, onset)
    suspects, suspect_plots = evaluate_suspects(ctx, onset, model_gap)

    overview = _overview_plot(ctx, onset)
    if overview is not None:
        out.plots.append(overview)
    used_plots = {s.plot_id for s in suspects if s.status in _TIER_LEVEL and s.plot_id}
    for pid, spec in suspect_plots.items():
        if pid in used_plots:
            out.plots.append(spec)

    incident_code = 2.0 if onset.severity == "crash" else 1.0
    out.measures["crash.incident"] = incident_code
    out.measures["crash.onset_s"] = float(onset.t_onset)
    active_count = sum(1 for s in suspects if s.status in ("strong", "possible"))
    out.measures["crash.suspect_count"] = float(active_count)
    if model_gap and model_gap.baseline_ok and model_gap.residual_ratio is not None:
        out.measures["crash.model_residual_ratio"] = float(model_gap.residual_ratio)

    # 1. Onset finding
    trig_text = "; ".join(f"{tr.detail} (t = {tr.t:.1f} s)" for tr in onset.triggers)
    bt_text = (
        f" Earliest physical departure traced back to t = {onset.t_onset:.1f} s "
        f"({onset.backtracked_from})."
        if onset.backtracked_from else ""
    )
    onset_title = (
        "Crash / loss of control detected" if onset.severity == "crash"
        else "In-flight incident (failsafe) detected"
    )
    out.findings.append(Finding(
        id="crash.onset",
        job="crash",
        level="fail" if onset.severity == "crash" else "warning",
        title=onset_title,
        detail=f"Triggers: {trig_text}.{bt_text}",
        value=float(onset.t_onset),
        unit="s",
        window=onset.window,
        signals=[s for p in overview.panels for s in p.signals] if overview else [],
        plot=overview.id if overview else None,
        measures={"crash.onset_s": 1.0},
    ))

    # 2. Individual findings for supported / possible / secondary suspects
    end = float(ctx.log.duration_s)
    for s in suspects:
        if s.status not in _TIER_LEVEL:
            continue
        level = _TIER_LEVEL[s.status]
        if onset.severity == "incident" and level == "fail":
            level = "warning"
        anchor = s.first_t if s.first_t is not None else onset.t_onset
        win = (max(0.0, anchor - 5.0), min(end, max(onset.t_event, anchor) + 2.0))
        out.findings.append(Finding(
            id=f"crash.suspect.{s.key}",
            job="crash",
            level=level,
            title=f"{s.title} ({_TIER_TAG[s.status]})",
            detail=s.summary,
            value=s.first_t,
            unit="s" if s.first_t is not None else "",
            window=win,
            signals=list(s.signals),
            plot=s.plot_id,
        ))

    # 3. Timeline summary finding
    out.findings.append(Finding(
        id="crash.timeline",
        job="crash",
        level="info",
        title="Pre-incident timeline",
        detail=_timeline_summary(timeline),
        window=onset.window,
        plot=overview.id if overview else None,
    ))

    # 4. Ruled-out & not-checked summary finding
    ruled = [s.title for s in suspects if s.status == "ruled_out"]
    unchecked = [
        f"{s.title} ({s.summary.rstrip('.')})" for s in suspects if s.status == "not_checked"
    ]
    parts = []
    if ruled:
        parts.append(f"Ruled out: {', '.join(ruled)}.")
    if unchecked:
        parts.append(f"Not checked (missing topics): {'; '.join(unchecked)}.")
    if parts:
        out.findings.append(Finding(
            id="crash.ruled_out",
            job="crash",
            level="info",
            title="Suspects ruled out or not checked",
            detail=" ".join(parts),
            window=onset.window,
            plot=overview.id if overview else None,
        ))

    # Timeline dock events
    out.events.append({
        "t": float(onset.t_onset),
        "kind": "event",
        "text": f"Incident onset{f' ({onset.backtracked_from})' if onset.backtracked_from else ''}",
    })
    if abs(onset.t_event - onset.t_onset) > 0.05:
        out.events.append({
            "t": float(onset.t_event),
            "kind": "event",
            "text": f"Incident trigger ({onset.triggers[0].kind})",
        })

    out.crash = {
        "detected": True,
        "severity": onset.severity,
        "t_onset": float(onset.t_onset),
        "t_event": float(onset.t_event),
        "window": [float(onset.window[0]), float(onset.window[1])],
        "backtracked_from": onset.backtracked_from,
        "triggers": [
            {"kind": tr.kind, "severity": tr.severity, "t": float(tr.t), "detail": tr.detail}
            for tr in onset.triggers
        ],
        "timeline": [
            {"t": float(e.t), "dt_onset": float(e.dt_onset), "category": e.category, "text": e.text}
            for e in timeline
        ],
        "suspects": [_serialize_suspect(s, rank) for rank, s in enumerate(suspects, start=1)],
        "model_gap": _serialize_model_gap(model_gap),
    }
    return out


def _flight(name: str, unit: str, description: str) -> MeasureInfo:
    return MeasureInfo(name, unit, description, selection="flight")


MEASURES: tuple[MeasureInfo, ...] = (
    _flight("crash.incident", "",
            "Incident level: 0 none, 1 failsafe/incident, 2 crash or loss of control"),
    _flight("crash.onset_s", "s", "Earliest physical onset time of a detected crash or incident"),
    _flight("crash.suspect_count", "count",
            "Number of strong or possible candidate causes for a detected incident"),
    _flight("crash.model_residual_ratio", "",
            "Post-onset over pre-onset intact vehicle-model residual ratio (with --model)"),
)

ANALYZER = Analyzer("crash_investigation", "crash", ("*",), CANONICALS, run, MEASURES)
