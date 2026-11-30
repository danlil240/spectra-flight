"""End-to-end VTOL analysis tests across standard (quadplane), tiltrotor, and tailsitter."""

from __future__ import annotations

import math

import pytest

from spectra_flight.cli import format_results
from spectra_flight.engine.analyzers import catalogue
from spectra_flight.engine.checks import default_checks, parse_checks
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import read_derived, read_results, write_results
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth_vtol import vtol_flight_log


def _vehicle_data() -> VehicleData:
    return VehicleData(
        vehicle="synth_vtol",
        type="vtol",
        mass_kg=3.0,
        mass_source="file",
        wing_area_m2=0.50,
        wing_span_m=2.00,
    )


@pytest.mark.parametrize("vtol_type", ["standard", "tiltrotor", "tailsitter"])
def test_full_vtol_pipeline_all_three_types(vtol_type, tmp_path):
    log = vtol_flight_log(
        vtol_type=vtol_type,
        mass_kg=3.0,
        wing_area_m2=0.50,
        wing_span_m=2.00,
        cd0=0.032,
        oswald_e=0.78,
        bcoef_x=25.0,
        bcoef_y=20.0,
        mcoef=0.18,
    )
    results, derived = analyze_log(log, vehicle_data=_vehicle_data())

    # 1. Summary: subtype, phase durations, cruise-scoped stall margin, tailsitter-safe tilt
    assert results.vehicle["vehicle_class"] == "vtol"
    assert results.vehicle["vtol_type"] == vtol_type
    assert results.summary["vtol_type"]["value"] == vtol_type
    assert results.measures["summary.vtol_hover_time_s"] == pytest.approx(62.0, abs=1.0)
    assert results.measures["summary.vtol_transition_time_s"] == pytest.approx(12.0, abs=1.0)
    assert results.measures["summary.vtol_cruise_time_s"] == pytest.approx(66.0, abs=1.0)
    assert results.measures["summary.min_airspeed_m_s"] > 12.0  # cruise only, never hover 0 m/s
    assert results.measures["summary.min_stall_margin_ratio"] > 1.2
    # Tailsitter cruise must NOT read 90 deg tilt
    assert results.measures["summary.max_tilt_deg"] < 35.0
    event_texts = [e["text"] for e in results.events]
    assert any("Transition to FW" in txt for txt in event_texts)
    assert any("Cruise" in txt for txt in event_texts)
    assert any("Transition to MC" in txt for txt in event_texts)

    # 2. Hover (MC) tuning & commands
    assert "hover.rate.roll.tracking_error_rms" in results.measures
    assert "hover.rate.pitch.tracking_error_rms" in results.measures
    assert "hover.attitude.roll.tracking_error_rms" in results.measures
    assert "hover.position.north.tracking_error_rms" in results.measures
    assert "hover.limits.motors.at_limit_fraction" in results.measures
    # Idle pusher motor on standard VTOL must NOT falsely saturate hover motors
    assert results.measures["hover.limits.motors.at_limit_fraction"] < 0.02
    assert "hover.commands.limits.speed_ratio" in results.measures
    assert "hover.commands.position.horizontal_error_rms_m" in results.measures

    # 3. Cruise (FW) tuning, TECS & commands
    assert "cruise.rate.roll.tracking_error_rms" in results.measures
    assert "cruise.rate.pitch.tracking_error_rms" in results.measures
    assert "cruise.attitude.roll.tracking_error_rms" in results.measures
    assert results.measures["cruise.rate.roll.tracking_error_rms"] < 0.15
    assert "cruise.tecs.airspeed.tracking_error_rms" in results.measures
    assert "cruise.tecs.altitude.tracking_error_rms" in results.measures
    assert "cruise.limits.servos.at_limit_fraction" in results.measures
    assert "cruise.commands.limits.fw_roll_ratio" in results.measures
    assert results.measures["cruise.commands.limits.fw_roll_ratio"] < 0.5  # <= 15 deg vs 50 deg
    assert results.measures["cruise.commands.limits.fw_airspeed_min_ratio"] > 1.0
    assert "cruise.commands.airspeed_error_rms_m_s" in results.measures
    # Velocity/position MC loops must NOT run in cruise
    assert "cruise.position.north.tracking_error_rms" not in results.measures

    # 4. Hover MC drag & Cruise FW glide polar recovery
    assert results.measures.get("hover.drag.grade", 0.0) >= 1.0
    assert results.measures["hover.drag.mcoef"] == pytest.approx(0.18, rel=0.35)
    assert results.measures["cruise.drag.fw.grade"] >= 2.0
    ar = (2.0 ** 2) / 0.50
    k_true = 1.0 / (math.pi * 0.78 * ar)
    ld_true = 1.0 / (2.0 * math.sqrt(0.032 * k_true))
    assert results.measures["cruise.drag.fw.glide_ratio_max"] == pytest.approx(ld_true, rel=0.10)
    assert results.measures["cruise.drag.fw.cd0"] == pytest.approx(0.032, rel=0.15)
    assert results.measures["cruise.drag.fw.oswald_e"] == pytest.approx(0.78, rel=0.15)

    # 5. Transition quality
    assert results.measures["vtol.transition.front_count"] == 1.0
    assert results.measures["vtol.transition.back_count"] == 1.0
    assert results.measures["vtol.transition.aborted_count"] == 0.0
    assert results.measures["vtol.transition.front_max_duration_s"] == pytest.approx(6.0, abs=0.4)
    assert results.measures["vtol.transition.back_max_duration_s"] == pytest.approx(6.0, abs=0.4)
    assert results.measures["vtol.transition.front_end_airspeed_ratio"] == pytest.approx(
        18.0 / 14.0, abs=0.15
    )
    assert results.measures["vtol.transition.front_max_alt_loss_m"] == pytest.approx(1.5, abs=0.8)
    assert results.measures["vtol.transition.back_max_alt_excursion_m"] == pytest.approx(
        2.0, abs=0.8
    )
    assert results.measures["vtol.transition.max_roll_deg"] < 15.0

    # Tiltrotor logs nacelle tilt progress
    if vtol_type == "tiltrotor":
        front_f = next(f for f in results.findings if f.id == "tuning.transition.front")
        assert "nacelle tilt" in front_f.detail

    # Tailsitter cruise plots reference rotated derived signals, never raw hover-frame gyro
    if vtol_type == "tailsitter":
        cruise_rate_plot = next(p for p in results.plots if p.id == "cruise.tuning.rate.roll")
        assert any(r.startswith("derived:cruise.ts.") for r in cruise_rate_plot.panels[0].signals)

    # 6. Every published measure is in the catalogue & results round-trip cleanly
    known = catalogue()
    missing = set(results.measures) - set(known)
    assert missing == set()
    out_json = tmp_path / f"{vtol_type}.results.json"
    write_results(results, out_json, derived)
    reloaded = read_results(out_json)
    reloaded_derived = read_derived(out_json)
    assert len(reloaded.findings) == len(results.findings)
    assert len(reloaded_derived) == len(derived)
    # CLI formatter handles VTOL hover/cruise drag grades cleanly
    lines = format_results(reloaded, out_json)
    assert any("VTOL type" in line for line in lines)


def test_vtol_aborted_transition_and_low_handoff_airspeed_checks():
    log_ab = vtol_flight_log(vtol_type="standard", aborted_transition=True)
    res_ab, _ = analyze_log(log_ab)
    assert res_ab.measures["vtol.transition.aborted_count"] == 1.0
    ab_finding = next(f for f in res_ab.findings if f.id == "tuning.transition.aborted")
    assert ab_finding.level == "warning"

    log_lo = vtol_flight_log(
        vtol_type="tiltrotor", low_handoff_airspeed=True, front_alt_loss_m=12.5
    )
    res_lo, _ = analyze_log(log_lo)
    assert res_lo.measures["vtol.transition.front_end_airspeed_ratio"] < 0.80
    assert res_lo.measures["vtol.transition.front_max_alt_loss_m"] > 10.0
    as_f = next(f for f in res_lo.findings if f.id == "tuning.transition.airspeed")
    alt_f = next(f for f in res_lo.findings if f.id == "tuning.transition.front_alt_loss")
    assert as_f.level == "warning"
    assert alt_f.level == "warning"


def test_hover_only_vtol_reports_no_cruise_cleanly():
    log = vtol_flight_log(vtol_type="standard", hover_only=True)
    results, _ = analyze_log(log)
    assert "hover.rate.roll.tracking_error_rms" in results.measures
    assert "cruise.rate.roll.tracking_error_rms" not in results.measures
    assert results.measures["vtol.transition.front_count"] == 0.0
    assert any(n["analyzer"] == "vtol_cruise" for n in results.not_applicable)


def test_vtol_default_checks_and_selected_phase_check():
    vtol_checks = default_checks("vtol")
    measures = {c.measure for c in vtol_checks.checks}
    assert "hover.rate.roll.tracking_error_ratio" in measures
    assert "cruise.rate.roll.tracking_error_ratio" in measures
    assert "cruise.tecs.airspeed.tracking_error_rms" in measures
    assert "vtol.transition.aborted_count" in measures

    # Custom check using `when: phase == ...` on a whole-flight selectable measure & a hover measure
    text = """
defaults: replace
checks:
  - name: Mode match in cruise
    measure: commands.mode_mismatch_s
    when: phase == cruise
    max: 0
  - name: Hover roll rate in POSCTL
    measure: hover.rate.roll.tracking_error_rms
    when: mode == POSCTL
    max: 0.5
"""
    custom, _ = parse_checks(text, "test.yaml")
    results, _ = analyze_log(vtol_flight_log(vtol_type="standard"), checks=custom)
    rows = {r["name"]: r for r in results.checks["results"]}
    assert rows["Mode match in cruise"]["outcome"] == "pass"
    assert rows["Mode match in cruise"]["selected_s"] == pytest.approx(66.0, abs=1.0)
    assert rows["Hover roll rate in POSCTL"]["outcome"] == "pass"
