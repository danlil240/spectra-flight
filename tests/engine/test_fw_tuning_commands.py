"""Tests for fixed-wing summary, tuning (shared loops + TECS + servos), and commands."""

from __future__ import annotations

import pytest

from spectra_flight.engine.analyzers import ALL
from spectra_flight.engine.pipeline import analyze_log
from tests.synth_fw import fixed_wing_flight_log


def test_fixed_wing_summary_reports_airspeed_and_stall_margin():
    log = fixed_wing_flight_log()
    results, derived = analyze_log(log, ALL)
    assert results.vehicle["vehicle_class"] == "fixed_wing"
    assert results.summary["max_airspeed"]["value"] == pytest.approx(24.0, abs=1.0)
    assert results.summary["min_airspeed"]["value"] == pytest.approx(13.0, abs=1.0)
    # FW_AIRSPD_STALL = 10.0, min cruise airspeed ~13.0 -> margin ~1.3x
    assert results.measures["summary.min_stall_margin_ratio"] == pytest.approx(1.3, abs=0.15)
    assert "airspeed" in derived
    overview = next(p for p in results.plots if p.id == "summary.overview")
    assert any("airspeed" in s for panel in overview.panels for s in panel.signals)


def test_fixed_wing_tuning_runs_rate_attitude_tecs_and_servo_limits():
    log = fixed_wing_flight_log()
    results, _ = analyze_log(log, ALL)

    # Rate & attitude tracking run; multicopter NED velocity/position loops are skipped.
    assert "rate.roll.tracking_error_rms" in results.measures
    assert "attitude.pitch.tracking_error_rms" in results.measures
    assert "velocity.north.tracking_error_rms" not in results.measures
    assert "position.north.tracking_error_rms" not in results.measures

    # TECS tracking & integrators run and pass default checks on a healthy flight.
    assert results.measures["tecs.airspeed.tracking_error_rms"] < 1.0
    assert results.measures["tecs.altitude.tracking_error_rms"] < 1.5
    assert "tecs.height_rate.tracking_error_rms" in results.measures
    assert results.measures["tecs.throttle_integ.near_limit_fraction"] == 0.0
    assert results.measures["tecs.pitch_integ.near_limit_fraction"] == 0.0

    # Control surfaces & FW_*_IMAX integrators run instead of multicopter motor limits.
    assert results.measures["limits.servos.at_limit_fraction"] == 0.0
    assert "limits.motors.at_limit_fraction" not in results.measures
    assert results.measures["limits.integrator.roll.near_limit_fraction"] == 0.0
    assert "oscillation.servos.peak_rms" in results.measures


def test_fixed_wing_servo_saturation_and_roll_limit_breach_warn():
    log = fixed_wing_flight_log(servo_sat_s=15.0, roll_exceed_deg=60.0)
    results, _ = analyze_log(log, ALL)
    by_id = {f.id: f for f in results.findings}

    # 15 s of elevator saturation out of ~111 s in-air (~13.5% > 5% default check)
    assert results.measures["limits.servos.at_limit_fraction"] > 0.10
    assert by_id["tuning.limits.servos"].level == "warning"

    # 60 deg roll against FW_R_LIM = 45 deg -> ratio 1.33 > 1.1 default check
    assert results.measures["commands.limits.fw_roll_ratio"] == pytest.approx(60.0 / 45.0, abs=0.05)
    assert by_id["commands.limits.fw_roll"].level == "warning"


def test_fixed_wing_commands_limits_and_tecs_setpoint_response():
    log = fixed_wing_flight_log(tecs_airspeed_err=0.5, tecs_alt_err=1.0)
    results, _ = analyze_log(log, ALL)

    assert "commands.limits.fw_roll_ratio" in results.measures
    assert "commands.limits.fw_pitch_ratio" in results.measures
    assert "commands.limits.fw_airspeed_max_ratio" in results.measures
    assert "commands.limits.fw_airspeed_min_ratio" in results.measures
    assert "commands.limits.fw_climb_ratio" in results.measures
    assert "commands.limits.fw_sink_ratio" in results.measures
    assert "commands.limits.speed_ratio" not in results.measures

    assert results.measures["commands.airspeed_error_rms_m_s"] == pytest.approx(0.35, abs=0.25)
    assert results.measures["commands.altitude_error_rms_m"] == pytest.approx(0.70, abs=0.35)
    assert results.worst_level() in ("pass", "info")


def test_px4_v115_tecs_without_altitude_filtered_uses_global_position_alt():
    """PX4 v1.15/v1.16 removed tecs_status.altitude_filtered; altitude tracking must resolve
    cleanly via vehicle_global_position.alt (AMSL)."""
    log = fixed_wing_flight_log(v115_tecs=True, tecs_alt_err=1.2)
    assert "altitude_filtered" not in log.topics[("tecs_status", 0)]
    results, _ = analyze_log(log, ALL)
    assert results.measures["tecs.altitude.tracking_error_rms"] == pytest.approx(0.85, abs=0.35)
    assert results.measures["commands.altitude_error_rms_m"] == pytest.approx(0.85, abs=0.35)


def test_high_altitude_cas_comparison_avoids_false_overspeed_on_tas():
    """FW_AIRSPD_MAX is CAS (28 m/s). At high altitude (rho = 0.85 kg/m^3), TAS = 29.5 m/s
    corresponds to CAS = 24.6 m/s (< 28 m/s) and must NOT trigger an overspeed warning."""
    log = fixed_wing_flight_log(rho=0.85, glide_speeds=(15.0, 19.0, 24.0, 29.5))
    results, _ = analyze_log(log, ALL)
    by_id = {f.id: f for f in results.findings}
    assert results.measures["commands.limits.fw_airspeed_max_ratio"] < 0.95
    assert by_id["commands.limits.fw_airspeed_max"].level == "pass"


def test_vehicle_class_default_checks_keep_multicopter_and_fixed_wing_separate():
    from spectra_flight.engine.checks import default_checks

    mc = {c.measure for c in default_checks("multicopter").checks}
    fw = {c.measure for c in default_checks("fixed_wing").checks}
    assert "limits.motors.at_limit_fraction" in mc
    assert "limits.servos.at_limit_fraction" not in mc
    assert "limits.servos.at_limit_fraction" in fw
    assert "limits.motors.at_limit_fraction" not in fw
    assert "tecs.altitude.tracking_error_rms" in fw
