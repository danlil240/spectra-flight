"""Unit tests for all 9 crash suspects, temporal causality, and transparent ranking."""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from spectra_flight.engine.analyzers.crash.model_gap import (
    analyze_model_gap,
    detect_model_divergence,
)
from spectra_flight.engine.analyzers.crash.onset import detect_onset
from spectra_flight.engine.analyzers.crash.suspects import evaluate_suspects
from spectra_flight.engine.pipeline import build_context
from spectra_flight.engine.signals import LogMessage
from tests.engine.test_crash_model_gap import (
    _make_model_file,
    _quad_geom,
    _synth_motor_fault_log,
)
from tests.synth import quad_hover_log


def _with_topic(log, topic: str, data: dict, multi_id: int = 0):
    merged = {**log.topics.get((topic, multi_id), {}), **data}
    return dataclasses.replace(log, topics={**log.topics, (topic, multi_id): merged})


def _top_suspect(log, model=None):
    ctx = build_context(log, model=model)
    div = detect_model_divergence(ctx) if model is not None else None
    onset = detect_onset(ctx, *(div if div is not None else (None, "")))
    assert onset is not None
    gap = analyze_model_gap(ctx, onset.t_onset, onset.t_event) if model is not None else None
    suspects, plots = evaluate_suspects(ctx, onset, gap)
    return onset, suspects, plots


def test_motor_failure_with_model_ranks_first():
    geom = _quad_geom()
    model = _make_model_file(geom)
    log = _synth_motor_fault_log(geom, fault_rotor_0based=1, fault_factor=0.0, t_fail=25.0)
    _, suspects, plots = _top_suspect(log, model=model)
    assert suspects[0].key == "motor_failure"
    assert suspects[0].status == "strong"
    assert suspects[0].metrics.get("counterfactual_rotor") == 2
    assert "crash.motor_failure" in plots


def test_motor_failure_without_model_ranks_first_from_pin_and_unallocated_torque():
    log = quad_hover_log(failure_roll_s=70.0)
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    c0 = log.topics[("actuator_motors", 0)]["control[0]"].copy()
    c0[t_m >= 68.5] = 1.0
    log = _with_topic(log, "actuator_motors", {"control[0]": c0})
    t_ca = log.topics[("control_allocator_status", 0)]["timestamp"]
    ut0 = log.topics[("control_allocator_status", 0)]["unallocated_torque[0]"].copy()
    ut0[t_ca >= 68.5] = 0.5
    log = _with_topic(log, "control_allocator_status", {"unallocated_torque[0]": ut0})

    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "motor_failure"
    assert suspects[0].status == "strong"
    assert suspects[0].metrics.get("pinned_motors") == [1]


def test_battery_sag_ranks_first():
    log = quad_hover_log(end_in_air=True)
    t_b = log.topics[("battery_status", 0)]["timestamp"]
    v = log.topics[("battery_status", 0)]["voltage_v"].copy()
    v[t_b >= log.duration_s - 4.0] = v[0] * 0.72
    log = _with_topic(log, "battery_status", {
        "voltage_v": v, "warning": np.where(t_b >= log.duration_s - 3.0, 2, 0).astype(np.uint8),
    })
    _, suspects, plots = _top_suspect(log)
    assert suspects[0].key == "battery_sag"
    assert suspects[0].status == "strong"
    assert "crash.battery_sag" in plots


def test_estimator_divergence_ranks_first():
    log = quad_hover_log(failure_roll_s=70.0)
    t_s = log.topics[("vehicle_status", 0)]["timestamp"]
    log = _with_topic(log, "estimator_status", {
        "timestamp": t_s,
        "vel_test_ratio": np.where(t_s >= 68.5, 4.5, 0.2),
        "pos_test_ratio": np.where(t_s >= 68.5, 3.2, 0.2),
        "hgt_test_ratio": np.full(len(t_s), 0.1),
        "filter_fault_flags": np.where(t_s >= 69.0, 1, 0).astype(np.uint32),
    })
    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "estimator_divergence"
    assert suspects[0].status == "strong"


def test_gps_mag_failure_in_posctl_ranks_first():
    log = quad_hover_log(failure_roll_s=45.0)  # POSCTL from 8 to 60 s
    t_g = log.topics[("vehicle_gps_position", 0)]["timestamp"]
    fix = np.where(t_g >= 43.0, 1, 3).astype(np.uint8)
    eph = np.where(t_g >= 43.0, 12.0, 0.8)
    log = _with_topic(log, "vehicle_gps_position", {"fix_type": fix, "eph": eph})
    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "gps_mag"
    assert suspects[0].status == "strong"


def test_vibration_imu_ranks_first():
    log = quad_hover_log(failure_roll_s=70.0)
    t_i = log.topics[("vehicle_imu_status", 0)]["timestamp"]
    vib = np.where(t_i >= 68.0, 75.0, 5.0)
    clip = np.where(t_i >= 68.2, 20, 0).astype(np.uint32)
    log = _with_topic(log, "vehicle_imu_status", {
        "accel_vibration_metric": vib, "accel_clipping[0]": clip,
    })
    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "vibration_imu"
    assert suspects[0].status == "strong"


def test_link_loss_triggers_failsafe_and_ranks_first():
    log = quad_hover_log()
    t_s = log.topics[("vehicle_status", 0)]["timestamp"]
    t_rc = log.topics[("input_rc", 0)]["timestamp"]
    log = _with_topic(log, "input_rc", {"rc_lost": (t_rc >= 49.0).astype(np.uint8)})
    log = _with_topic(log, "vehicle_status", {"failsafe": (t_s >= 50.0).astype(np.uint8)})
    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "link_loss"
    assert suspects[0].status == "strong"


def test_pilot_kill_switch_ranks_first():
    log = quad_hover_log(end_in_air=True)
    log = dataclasses.replace(log, messages=[
        *log.messages,
        LogMessage(log.duration_s - 0.1, "info", "[commander] Disarmed by kill-switch"),
    ])
    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "pilot_input"
    assert suspects[0].status == "strong"


def test_offboard_command_loss_ranks_first():
    log = quad_hover_log(commands=True, failure_roll_s=50.0)
    t_s = log.topics[("vehicle_status", 0)]["timestamp"]
    nav = log.topics[("vehicle_status", 0)]["nav_state"].copy()
    nav[(t_s >= 40.0) & (t_s <= 55.0)] = 14  # OFFBOARD
    log = _with_topic(log, "vehicle_status", {"nav_state": nav})
    log = _with_topic(log, "failsafe_flags", {
        "timestamp": t_s,
        "offboard_control_signal_lost": (t_s >= 49.0).astype(np.int8),
    })
    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "offboard_command"
    assert suspects[0].status == "strong"


def test_oscillation_instability_outranks_motor_failure():
    """Review Focus 4: growing sign-reversing rate oscillation with opposing motors banging
    0..1 must rank control_instability ahead of motor_failure."""
    log = quad_hover_log(failure_roll_s=70.0)
    t_w = log.topics[("vehicle_angular_velocity", 0)]["timestamp"]
    wx = log.topics[("vehicle_angular_velocity", 0)]["xyz[0]"].copy()
    osc_mask = (t_w >= 67.5) & (t_w <= 70.5)
    wx[osc_mask] = 2.5 * np.sin(2.0 * np.pi * 4.0 * (t_w[osc_mask] - 67.5))
    log = _with_topic(log, "vehicle_angular_velocity", {"xyz[0]": wx})

    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    m_mask = (t_m >= 67.5) & (t_m <= 70.5)
    bang = np.where(np.sin(2.0 * np.pi * 4.0 * (t_m[m_mask] - 67.5)) >= 0, 1.0, 0.0)
    c0 = log.topics[("actuator_motors", 0)]["control[0]"].copy()
    c1 = log.topics[("actuator_motors", 0)]["control[1]"].copy()
    c0[m_mask] = bang
    c1[m_mask] = 1.0 - bang
    log = _with_topic(log, "actuator_motors", {"control[0]": c0, "control[1]": c1})

    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "control_instability"
    assert suspects[0].status == "strong"
    by_key = {s.key: s for s in suspects}
    assert by_key["motor_failure"].status != "strong"


def test_post_onset_consequences_are_downgraded_to_secondary():
    """Review Focus 1: motor failure at 68.0 s -> GPS loss & vibration spike 1.2 s later must
    be downgraded to secondary (after_onset) and never outrank motor_failure."""
    log = quad_hover_log(failure_roll_s=70.0)
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    c0 = log.topics[("actuator_motors", 0)]["control[0]"].copy()
    c0[t_m >= 68.0] = 1.0
    log = _with_topic(log, "actuator_motors", {"control[0]": c0})
    t_ca = log.topics[("control_allocator_status", 0)]["timestamp"]
    ut0 = log.topics[("control_allocator_status", 0)]["unallocated_torque[0]"].copy()
    ut0[t_ca >= 68.0] = 0.5
    log = _with_topic(log, "control_allocator_status", {"unallocated_torque[0]": ut0})

    # Post-crash consequences starting at 69.2 s (+1.2 s after onset)
    t_i = log.topics[("vehicle_imu_status", 0)]["timestamp"]
    log = _with_topic(log, "vehicle_imu_status", {
        "accel_vibration_metric": np.where(t_i >= 69.2, 85.0, 4.0),
    })
    t_g = log.topics[("vehicle_gps_position", 0)]["timestamp"]
    log = _with_topic(log, "vehicle_gps_position", {
        "fix_type": np.where(t_g >= 69.2, 0, 3).astype(np.uint8),
    })

    onset, suspects, _ = _top_suspect(log)
    assert onset.t_onset == pytest.approx(68.0, abs=0.2)
    assert suspects[0].key == "motor_failure"
    assert suspects[0].status == "strong"
    by_key = {s.key: s for s in suspects}
    assert by_key["vibration_imu"].status == "secondary"
    assert by_key["vibration_imu"].timing == "after_onset"
    assert "after onset" in by_key["vibration_imu"].summary.lower()
    assert by_key["gps_mag"].status == "secondary"


def test_missing_topics_report_not_checked_never_ruled_out():
    log = quad_hover_log(failure_roll_s=70.0)
    topics = {
        k: v for k, v in log.topics.items()
        if k[0] not in ("battery_status", "vehicle_gps_position", "input_rc", "failsafe_flags")
    }
    topics[("vehicle_status", 0)] = {
        k: v for k, v in topics[("vehicle_status", 0)].items()
        if k not in ("gcs_connection_lost", "data_link_lost")
    }
    stripped = dataclasses.replace(log, topics=topics)
    _, suspects, _ = _top_suspect(stripped)
    by_key = {s.key: s for s in suspects}
    assert by_key["battery_sag"].status == "not_checked"
    assert by_key["gps_mag"].status == "not_checked"
    assert by_key["link_loss"].status == "not_checked"


def test_pre_offboard_signal_lost_does_not_falsely_blame_offboard():
    """PX4 keeps offboard_control_signal_lost == 1 outside OFFBOARD; that must never trigger
    offboard_command when the crash actually happens cleanly inside OFFBOARD."""
    log = quad_hover_log(commands=True, failure_roll_s=50.0)
    t_s = log.topics[("vehicle_status", 0)]["timestamp"]
    nav = log.topics[("vehicle_status", 0)]["nav_state"].copy()
    nav[(t_s >= 40.0) & (t_s <= 55.0)] = 14  # OFFBOARD
    log = _with_topic(log, "vehicle_status", {"nav_state": nav})
    # offboard_control_signal_lost is 1 before entering OFFBOARD, 0 throughout OFFBOARD
    log = _with_topic(log, "failsafe_flags", {
        "timestamp": t_s,
        "offboard_control_signal_lost": (t_s < 39.5).astype(np.int8),
    })
    # Actual cause: motor failure at 48.5 s inside OFFBOARD
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    c0 = log.topics[("actuator_motors", 0)]["control[0]"].copy()
    c0[t_m >= 48.5] = 1.0
    log = _with_topic(log, "actuator_motors", {"control[0]": c0})
    t_ca = log.topics[("control_allocator_status", 0)]["timestamp"]
    ut0 = log.topics[("control_allocator_status", 0)]["unallocated_torque[0]"].copy()
    ut0[t_ca >= 48.5] = 0.5
    log = _with_topic(log, "control_allocator_status", {"unallocated_torque[0]": ut0})

    _, suspects, _ = _top_suspect(log)
    by_key = {s.key: s for s in suspects}
    assert by_key["offboard_command"].status == "ruled_out"
    assert suspects[0].key == "motor_failure"
    assert suspects[0].status == "strong"


def test_signed_px4_v114_throttle_hover_does_not_trigger_throttle_cut():
    """PX4 v1.14+ ManualControlSetpoint.throttle is [-1, 1] (-1 = 0%, 0 = 50%). Hovering around
    -0.1 in STAB must NOT trigger 'Throttle cut below 5%', while -0.95 MUST."""
    log = quad_hover_log(failure_roll_s=70.0)
    t_s = log.topics[("vehicle_status", 0)]["timestamp"]
    # STAB mode (nav_state = 15) across the incident
    nav = np.full(len(t_s), 15, dtype=np.uint8)
    log = _with_topic(log, "vehicle_status", {"nav_state": nav})
    t_sp = np.linspace(0.0, log.duration_s, 1201)
    # Signed throttle: -0.95 on ground before takeoff, -0.10 at hover
    thr_hover = np.where(t_sp < 3.0, -0.95, -0.10)
    log_hover = _with_topic(log, "manual_control_setpoint", {
        "timestamp": t_sp,
        "roll": np.zeros_like(t_sp),
        "pitch": np.zeros_like(t_sp),
        "yaw": np.zeros_like(t_sp),
        "throttle": thr_hover,
    })
    _, suspects_hover, _ = _top_suspect(log_hover)
    by_key_hover = {s.key: s for s in suspects_hover}
    assert by_key_hover["pilot_input"].status == "ruled_out"

    # Now drop throttle to -0.95 for 1 s right before onset
    thr_cut = np.where((t_sp < 3.0) | (t_sp >= 68.5), -0.95, -0.10)
    log_cut = _with_topic(log, "manual_control_setpoint", {
        "timestamp": t_sp,
        "roll": np.zeros_like(t_sp),
        "pitch": np.zeros_like(t_sp),
        "yaw": np.zeros_like(t_sp),
        "throttle": thr_cut,
    })
    _, suspects_cut, _ = _top_suspect(log_cut)
    by_key_cut = {s.key: s for s in suspects_cut}
    assert by_key_cut["pilot_input"].status == "strong"
    assert "throttle cut" in by_key_cut["pilot_input"].summary.lower()


def test_post_crash_termination_zero_motors_does_not_fake_oscillation_banging():
    """A motor failure followed by PX4 disarm/termination (all motors -> 0) must not trip
    _motor_banging_oscillation and hide motor_failure."""
    log = quad_hover_log(failure_roll_s=70.0)
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    motors = {
        f"control[{i}]": log.topics[("actuator_motors", 0)][f"control[{i}]"].copy()
        for i in range(4)
    }
    # Rotor 1 & 2 pin high briefly at 68.5 s, then PX4 terminates all motors to 0 at 70.2 s
    motors["control[0]"][t_m >= 68.5] = 1.0
    motors["control[1]"][t_m >= 68.7] = 0.96
    for i in range(4):
        motors[f"control[{i}]"][t_m >= 70.2] = 0.0
    log = _with_topic(log, "actuator_motors", motors)
    t_ca = log.topics[("control_allocator_status", 0)]["timestamp"]
    ut0 = log.topics[("control_allocator_status", 0)]["unallocated_torque[0]"].copy()
    ut0[(t_ca >= 68.5) & (t_ca < 70.2)] = 0.5
    log = _with_topic(log, "control_allocator_status", {"unallocated_torque[0]": ut0})

    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "motor_failure"
    assert suspects[0].status == "strong"
    by_key = {s.key: s for s in suspects}
    assert by_key["control_instability"].metrics.get("opposing_motors_banging") == 0.0


def test_post_onset_possible_motor_spread_downgrades_to_secondary():
    """A 'possible' motor spread + moderate unallocated torque occurring > 0.35 s after onset
    must record its actual timestamp and downgrade to secondary (not borrow onset.t_onset)."""
    log = quad_hover_log(failure_roll_s=60.0)
    # Spread 0.55 (no motor >= 0.95) and unallocated_torque 0.20 at t = 61.5 s (+1.5 s after onset)
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    c0 = log.topics[("actuator_motors", 0)]["control[0]"].copy()
    c1 = log.topics[("actuator_motors", 0)]["control[1]"].copy()
    c0[t_m >= 61.5] = 0.85
    c1[t_m >= 61.5] = 0.25
    log = _with_topic(log, "actuator_motors", {"control[0]": c0, "control[1]": c1})
    t_ca = log.topics[("control_allocator_status", 0)]["timestamp"]
    ut0 = log.topics[("control_allocator_status", 0)]["unallocated_torque[0]"].copy()
    ut0[t_ca >= 61.5] = 0.20
    log = _with_topic(log, "control_allocator_status", {"unallocated_torque[0]": ut0})

    _, suspects, _ = _top_suspect(log)
    by_key = {s.key: s for s in suspects}
    assert by_key["motor_failure"].status == "secondary"
    assert by_key["motor_failure"].timing == "after_onset"
    assert by_key["motor_failure"].first_t == pytest.approx(61.5, abs=0.2)


def test_mild_pre_onset_note_cannot_shield_post_onset_strong_consequence():
    """A mild pre-onset satellite dip (sats < 6 at t_onset - 4 s) must NOT prevent a post-onset
    severe GPS loss (fix_type = 0 at t_onset + 1.2 s) from being downgraded to secondary."""
    log = quad_hover_log(failure_roll_s=70.0)
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    c0 = log.topics[("actuator_motors", 0)]["control[0]"].copy()
    c0[t_m >= 68.0] = 1.0
    log = _with_topic(log, "actuator_motors", {"control[0]": c0})
    t_ca = log.topics[("control_allocator_status", 0)]["timestamp"]
    ut0 = log.topics[("control_allocator_status", 0)]["unallocated_torque[0]"].copy()
    ut0[t_ca >= 68.0] = 0.5
    log = _with_topic(log, "control_allocator_status", {"unallocated_torque[0]": ut0})

    t_g = log.topics[("vehicle_gps_position", 0)]["timestamp"]
    sats = np.where((t_g >= 64.0) & (t_g < 65.0), 5, 12).astype(np.uint8)
    fix = np.where(t_g >= 69.2, 0, 3).astype(np.uint8)
    log = _with_topic(log, "vehicle_gps_position", {"satellites_used": sats, "fix_type": fix})

    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "motor_failure"
    by_key = {s.key: s for s in suspects}
    assert by_key["gps_mag"].status == "secondary"
    assert by_key["gps_mag"].timing == "after_onset"


def test_battery_sag_uses_bat1_v_empty_times_n_cells():
    """BAT1_V_EMPTY * BAT1_N_CELLS (not fraction BAT1_CRIT_THR) defines the voltage floor."""
    log = quad_hover_log(end_in_air=True)
    log = dataclasses.replace(log, params={
        **log.params, "BAT1_N_CELLS": 4.0, "BAT1_V_EMPTY": 3.5, "BAT1_CRIT_THR": 0.07,
    })
    t_b = log.topics[("battery_status", 0)]["timestamp"]
    # Cruise 15.2 V, sags to 13.8 V (-9.2% relative, below 12%/20% thresholds, but < 4*3.5=14.0 V)
    v = np.where(t_b >= log.duration_s - 3.0, 13.8, 15.2)
    log = _with_topic(log, "battery_status", {"voltage_v": v})
    _, suspects, _ = _top_suspect(log)
    assert suspects[0].key == "battery_sag"
    assert suspects[0].status == "strong"


def test_pwm_actuator_outputs_ignored_by_motor_failure_suspect():
    log = quad_hover_log(failure_roll_s=70.0)
    t_m = log.topics[("actuator_motors", 0)]["timestamp"]
    topics = {k: v for k, v in log.topics.items() if k[0] != "actuator_motors"}
    topics[("actuator_outputs", 0)] = {
        "timestamp": t_m,
        **{f"output[{i}]": np.full(len(t_m), 1500.0) for i in range(4)},
    }
    stripped = dataclasses.replace(
        log, topics=topics, logged_topics=frozenset(k[0] for k in topics),
    )
    _, suspects, _ = _top_suspect(stripped)
    by_key = {s.key: s for s in suspects}
    assert by_key["motor_failure"].status == "not_checked"


def test_fixed_wing_marks_multicopter_suspects_not_checked():
    log = quad_hover_log(failure_roll_s=70.0)
    t_s = log.topics[("vehicle_status", 0)]["timestamp"]
    # PX4 vehicle_type == 2 is fixed-wing
    log = _with_topic(log, "vehicle_status", {"vehicle_type": np.full(len(t_s), 2, dtype=np.uint8)})
    _, suspects, _ = _top_suspect(log)
    by_key = {s.key: s for s in suspects}
    assert by_key["motor_failure"].status == "not_checked"
    assert by_key["control_instability"].status == "not_checked"
