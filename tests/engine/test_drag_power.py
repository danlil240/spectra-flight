"""Tests for the multicopter power curve analyzer (drag.power)."""

from __future__ import annotations

import pytest

from spectra_flight.engine import analyzers
from spectra_flight.engine.analyzers import drag
from spectra_flight.engine.analyzers.base import AnalysisContext, run_analyzers
from spectra_flight.engine.analyzers.drag import power
from spectra_flight.engine.segments import segment_flight
from spectra_flight.engine.vehicle import detect_vehicle
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth import power_curve_log, quad_hover_log


def _run(log, vehicle_data=None):
    ctx = AnalysisContext(
        log, detect_vehicle(log), segment_flight(log), vehicle_data=vehicle_data
    )
    return run_analyzers(ctx, [power.ANALYZER])


def test_registered_and_measures_in_catalogue():
    assert power.ANALYZER in drag.ANALYZERS
    assert power.ANALYZER in analyzers.ALL
    known = analyzers.catalogue()
    for info in power.MEASURES:
        assert info.name in known
        assert known[info.name][1] == "drag"
        assert known[info.name][0].selection == "flight"
        # VTOL hover namespace registered automatically
        assert f"hover.{info.name}" in known


def test_recovers_known_power_curve_and_key_speeds():
    p0, pi, c3, vh = 90.0, 130.0, 0.08, 6.0
    v_be_true, v_br_true = power.key_speeds(p0, pi, c3, vh, 14.0)
    assert v_be_true is not None and v_br_true is not None
    p_be_true = float(power.eval_power(v_be_true, p0, pi, c3, vh))
    e_br_true = float(power.eval_power(v_br_true, p0, pi, c3, vh)) / (3.6 * v_br_true)

    log = power_curve_log(p0_w=p0, pi_w=pi, c3=c3, vh_ms=vh, power_noise_w=2.0)
    out, na = _run(log)
    assert na == []
    assert len(out.findings) == 1
    f = out.findings[0]
    assert f.id == "drag.power_curve"
    assert f.job == "drag"
    assert f.level == "info"
    assert f.unit == "W"
    assert f.plot == "drag.power_curve"
    assert "Grade A" in f.detail
    assert "solved" in f.detail

    assert out.measures["drag.power_hover_w"] == pytest.approx(p0 + pi, rel=0.05)
    assert out.measures["drag.speed_best_endurance_ms"] == pytest.approx(v_be_true, abs=0.7)
    assert out.measures["drag.power_best_endurance_w"] == pytest.approx(p_be_true, rel=0.05)
    assert out.measures["drag.speed_best_range_ms"] == pytest.approx(v_br_true, abs=0.9)
    assert out.measures["drag.energy_best_range_wh_km"] == pytest.approx(e_br_true, rel=0.05)

    # Check plot structure (airspeed x-axis, power & specific energy panels)
    assert len(out.plots) == 1
    spec = out.plots[0]
    assert spec.id == "drag.power_curve"
    assert len(spec.panels) == 2
    assert all(p.x == "airspeed" for p in spec.panels)
    assert "drag.power.binned" in out.derived and "drag.power.fitted" in out.derived
    assert "drag.energy_per_km.binned" in out.derived


def test_disk_loading_vh_from_vehicle_data():
    vd = VehicleData(mass_kg=2.1, rotor_count=4, prop_diameter_m=0.254)
    log = power_curve_log(p0_w=85.0, pi_w=135.0, c3=0.09, vh_ms=6.4, power_noise_w=2.0)
    out, na = _run(log, vehicle_data=vd)
    assert na == []
    f = out.findings[0]
    assert "disk-loading v_h" in f.detail
    assert out.measures["drag.power_hover_w"] == pytest.approx(220.0, rel=0.08)


def test_multi_pack_power_sums_all_packs():
    log = power_curve_log(p0_w=100.0, pi_w=160.0, c3=0.10, vh_ms=6.5, n_packs=2, power_noise_w=2.0)
    out, na = _run(log)
    assert na == []
    assert "2 battery packs" in out.findings[0].detail
    assert out.measures["drag.power_hover_w"] == pytest.approx(260.0, rel=0.06)


def test_slow_1hz_battery_logging_works():
    log = power_curve_log(p0_w=90.0, pi_w=130.0, c3=0.08, vh_ms=6.0, batt_rate_hz=1.0)
    out, na = _run(log)
    assert na == []
    assert out.measures["drag.power_hover_w"] == pytest.approx(220.0, rel=0.08)


def test_ground_speed_fallback_caps_grade_at_c():
    # Nose-first flight has body y unflown so drag_fit cannot solve wind cleanly -> ground speed
    log = power_curve_log(
        p0_w=90.0, pi_w=130.0, c3=0.08, vh_ms=6.0, nose_first=True, wind_ne=(0.0, 0.0)
    )
    out, na = _run(log)
    assert na == []
    f = out.findings[0]
    assert "Grade C" in f.detail
    assert "ground speed" in f.detail
    assert out.measures["drag.power_hover_w"] == pytest.approx(220.0, rel=0.08)


def test_unresolved_best_range_not_extrapolated():
    # Very small parasitic drag c3 so best-range speed lies far above the speeds flown
    log = power_curve_log(
        p0_w=120.0, pi_w=100.0, c3=0.002, vh_ms=6.0, speeds=(0.5, 2.0, 4.0, 5.5), wind_ne=(0.0, 0.0)
    )
    out, na = _run(log)
    assert na == []
    assert "drag.speed_best_range_ms" not in out.measures
    assert "above the speeds flown" in out.findings[0].detail


def test_sih_negative_current_is_not_applicable():
    log = power_curve_log(current_override=-1.0)
    out, na = _run(log)
    assert out.findings == []
    assert len(na) == 1
    assert "battery current" in na[0]["reason"]


def test_hover_only_flight_is_not_applicable():
    log = quad_hover_log()
    out, na = _run(log)
    assert out.findings == []
    assert len(na) == 1
