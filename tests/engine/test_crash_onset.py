"""Unit tests for crash onset detection (two-stage trigger + backtrack) and timeline."""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from spectra_flight.engine.analyzers.crash.onset import detect_onset
from spectra_flight.engine.analyzers.crash.timeline import build_timeline
from spectra_flight.engine.pipeline import build_context
from spectra_flight.engine.signals import LogMessage
from tests.synth import quad_hover_log


def _with_topic(log, topic: str, data: dict, multi_id: int = 0):
    merged = {**log.topics.get((topic, multi_id), {}), **data}
    return dataclasses.replace(log, topics={**log.topics, (topic, multi_id): merged})


def test_clean_flight_has_no_onset():
    ctx = build_context(quad_hover_log())
    assert detect_onset(ctx) is None


def test_attitude_failure_triggers_crash():
    ctx = build_context(quad_hover_log(failure_roll_s=70.0))
    onset = detect_onset(ctx)
    assert onset is not None
    assert onset.severity == "crash"
    assert onset.t_event == pytest.approx(70.0, abs=0.2)
    assert any(tr.kind == "attitude_failure" for tr in onset.triggers)


def test_onset_backtracks_to_earlier_saturation_and_rate_divergence():
    """When motor saturation and rate divergence begin 1.8 s before PX4's failure detector
    trips, t_onset must walk back to the earlier physical departure."""
    log = quad_hover_log(failure_roll_s=70.0)
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    c0 = log.topics[("actuator_motors", 0)]["control[0]"].copy()
    c0[t_m >= 68.2] = 1.0
    log = _with_topic(log, "actuator_motors", {"control[0]": c0})

    t_ca = log.topics[("control_allocator_status", 0)]["timestamp"]
    ut0 = log.topics[("control_allocator_status", 0)]["unallocated_torque[0]"].copy()
    ut0[t_ca >= 68.2] = 0.45
    log = _with_topic(log, "control_allocator_status", {"unallocated_torque[0]": ut0})

    t_w = log.topics[("vehicle_angular_velocity", 0)]["timestamp"]
    wx = log.topics[("vehicle_angular_velocity", 0)]["xyz[0]"].copy()
    wx[t_w >= 68.5] = 2.0  # rate diverges before attitude_failure trips at 70.0 s
    log = _with_topic(log, "vehicle_angular_velocity", {"xyz[0]": wx})

    onset = detect_onset(build_context(log))
    assert onset is not None
    assert onset.severity == "crash"
    assert onset.t_onset == pytest.approx(68.2, abs=0.2)
    assert onset.t_event == pytest.approx(70.0, abs=0.2)
    assert onset.backtracked_from == "motor saturation and unallocated torque"


def test_log_ends_in_air_triggers_crash():
    ctx = build_context(quad_hover_log(end_in_air=True))
    onset = detect_onset(ctx)
    assert onset is not None
    assert onset.severity == "crash"
    assert any(tr.kind == "log_ends_in_air" for tr in onset.triggers)


def test_freefall_and_impact_spike_trigger_crash():
    log = quad_hover_log()
    t_l = log.topics[("vehicle_land_detected", 0)]["timestamp"]
    # Sustained continuous freefall (> 1.5 s) mid-flight triggers crash
    freefall = ((t_l >= 55.0) & (t_l <= 56.8)).astype(np.int8)
    log = _with_topic(log, "vehicle_land_detected", {"freefall": freefall})
    onset = detect_onset(build_context(log))
    assert onset is not None
    assert onset.severity == "crash"
    assert any(tr.kind == "freefall_or_impact" for tr in onset.triggers)
    assert onset.t_event == pytest.approx(55.0, abs=0.2)

    # Impact acceleration spike right before log ends in air
    log2 = quad_hover_log(end_in_air=True)
    t_a = np.linspace(0.0, log2.duration_s, 1201)
    az = np.full_like(t_a, -9.81)
    az[t_a >= log2.duration_s - 0.5] = -60.0
    log2 = _with_topic(log2, "vehicle_acceleration", {
        "timestamp": t_a, "xyz[0]": np.zeros_like(t_a),
        "xyz[1]": np.zeros_like(t_a), "xyz[2]": az,
    })
    onset2 = detect_onset(build_context(log2))
    assert onset2 is not None
    assert any(tr.kind == "freefall_or_impact" for tr in onset2.triggers)


def test_in_air_kill_switch_triggers_crash():
    log = quad_hover_log(end_in_air=True)
    t_sw = np.linspace(0.0, log.duration_s, 241)
    kill = (t_sw >= 60.0).astype(np.int8)
    log = _with_topic(log, "manual_control_switches", {"timestamp": t_sw, "kill_switch": kill})
    onset = detect_onset(build_context(log))
    assert onset is not None
    assert onset.severity == "crash"
    assert any(tr.kind == "in_air_termination" for tr in onset.triggers)
    assert onset.t_event == pytest.approx(60.0, abs=0.6)


def test_sustained_loss_of_control_triggers_crash_without_fd_bit():
    log = quad_hover_log()
    t_att = log.topics[("vehicle_attitude", 0)]["timestamp"]
    # Flip vehicle 90 deg in roll from 50.0 to 52.0 s while setpoint stays level
    q0 = log.topics[("vehicle_attitude", 0)]["q[0]"].copy()
    q1 = log.topics[("vehicle_attitude", 0)]["q[1]"].copy()
    mask = (t_att >= 50.0) & (t_att <= 52.0)
    q0[mask] = np.cos(np.pi / 4.0)
    q1[mask] = np.sin(np.pi / 4.0)
    log = _with_topic(log, "vehicle_attitude", {"q[0]": q0, "q[1]": q1})
    onset = detect_onset(build_context(log))
    assert onset is not None
    assert onset.severity == "crash"
    assert any(tr.kind == "loss_of_control" for tr in onset.triggers)
    assert onset.t_onset == pytest.approx(50.0, abs=0.3)


def test_benign_failsafe_that_lands_cleanly_is_incident_not_crash():
    log = quad_hover_log()
    t_s = log.topics[("vehicle_status", 0)]["timestamp"]
    fs = ((t_s >= 50.0) & (t_s < 60.0)).astype(np.int8)
    log = _with_topic(log, "vehicle_status", {"failsafe": fs})
    onset = detect_onset(build_context(log))
    assert onset is not None
    assert onset.severity == "incident"
    assert [tr.kind for tr in onset.triggers] == ["failsafe"]
    assert onset.t_event == pytest.approx(50.0, abs=0.2)


def test_model_divergence_triggers_crash():
    ctx = build_context(quad_hover_log())
    onset = detect_onset(ctx, model_divergence_t=62.5, model_divergence_detail="residual jumped 8x")
    assert onset is not None
    assert onset.severity == "crash"
    assert any(tr.kind == "model_divergence" for tr in onset.triggers)
    assert onset.t_onset == pytest.approx(62.5, abs=0.1)


def test_timeline_collects_pre_onset_events_in_order():
    log = quad_hover_log(failure_roll_s=70.0)
    t_s = log.topics[("vehicle_status", 0)]["timestamp"]
    fs = (t_s >= 68.5).astype(np.int8)
    log = _with_topic(log, "vehicle_status", {"failsafe": fs})
    log = _with_topic(log, "failsafe_flags", {
        "timestamp": t_s,
        "battery_warning": (t_s >= 66.0).astype(np.int8),
        "fd_critical_failure": (t_s >= 70.0).astype(np.int8),
    })
    log = dataclasses.replace(log, messages=[
        *log.messages,
        LogMessage(67.0, "warning", "Battery critical"),
        LogMessage(69.8, "critical", "Attitude failure detected"),
    ])
    ctx = build_context(log)
    onset = detect_onset(ctx)
    assert onset is not None
    entries = build_timeline(ctx, onset)
    assert entries
    assert [e.t for e in entries] == sorted(e.t for e in entries)
    texts = " | ".join(e.text for e in entries)
    assert "Battery critical" in texts
    assert "Failsafe activated" in texts
    assert "Incident onset" in texts
    for e in entries:
        assert e.dt_onset == pytest.approx(e.t - onset.t_onset, abs=1e-6)


def test_disarming_reason_command_external_and_stale_latched_kill_do_not_trigger():
    # Reason 4 is COMMAND_EXTERNAL in PX4 (never a kill switch).
    log_ext = quad_hover_log()
    t_s = log_ext.topics[("vehicle_status", 0)]["timestamp"]
    dr_ext = np.where(t_s >= 50.0, 4, 0).astype(np.uint8)
    log_ext = _with_topic(log_ext, "vehicle_status", {"latest_disarming_reason": dr_ext})
    assert detect_onset(build_context(log_ext)) is None

    # Stale latched KILL_SWITCH=8 from before takeoff must NOT trigger in_air_termination.
    log_stale = quad_hover_log()
    t_s2 = log_stale.topics[("vehicle_status", 0)]["timestamp"]
    dr_stale = np.full(len(t_s2), 8, dtype=np.uint8)
    log_stale = _with_topic(log_stale, "vehicle_status", {"latest_disarming_reason": dr_stale})
    assert detect_onset(build_context(log_stale)) is None

    # A NEW transition into KILL_SWITCH=8 in air DOES trigger in_air_termination.
    log_kill = quad_hover_log(end_in_air=True)
    t_s3 = log_kill.topics[("vehicle_status", 0)]["timestamp"]
    dr_kill = np.where(t_s3 >= 60.0, 8, 0).astype(np.uint8)
    log_kill = _with_topic(log_kill, "vehicle_status", {"latest_disarming_reason": dr_kill})
    onset = detect_onset(build_context(log_kill))
    assert onset is not None
    assert any(tr.kind == "in_air_termination" for tr in onset.triggers)
    assert onset.t_event == pytest.approx(60.0, abs=0.5)


def test_backtrack_ignores_pwm_actuator_outputs():
    """PWM actuator_outputs (1000..2000 us) must never be compared against normalized [0..1]
    motor pin thresholds during onset backtracking."""
    log = quad_hover_log(failure_roll_s=70.0)
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    topics = {k: v for k, v in log.topics.items() if k[0] != "actuator_motors"}
    topics[("actuator_outputs", 0)] = {
        "timestamp": t_m,
        **{f"output[{i}]": np.full(len(t_m), 1500.0) for i in range(4)},
    }
    log = dataclasses.replace(log, topics=topics, logged_topics=frozenset(k[0] for k in topics))
    t_ca = log.topics[("control_allocator_status", 0)]["timestamp"]
    ut0 = log.topics[("control_allocator_status", 0)]["unallocated_torque[0]"].copy()
    ut0[t_ca >= 68.2] = 0.5
    log = _with_topic(log, "control_allocator_status", {"unallocated_torque[0]": ut0})

    onset = detect_onset(build_context(log))
    assert onset is not None
    assert onset.backtracked_from != "motor saturation and unallocated torque"
    assert onset.t_onset == pytest.approx(70.0, abs=0.2)
