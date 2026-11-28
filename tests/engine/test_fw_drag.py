"""Unit tests for fixed-wing glide polar & aerodynamic drag identification."""

from __future__ import annotations

import math

import pytest

from spectra_flight.engine.analyzers import drag
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.vehicle_file import VehicleData
from tests.synth_fw import RHO_SEA_LEVEL, G, fixed_wing_flight_log


def _true_polar(mass_kg: float, area: float, span: float, cd0: float, e: float):
    ar = (span ** 2) / area
    k = 1.0 / (math.pi * e * ar)
    w = mass_kg * G
    a = (RHO_SEA_LEVEL * area * cd0) / (2.0 * w)
    b = (2.0 * k * w) / (RHO_SEA_LEVEL * area)
    ld_max = 1.0 / (2.0 * math.sqrt(a * b))
    v_bg = (b / a) ** 0.25
    v_ms = (b / (3.0 * a)) ** 0.25
    sink_min = 4.0 * ((a * (b ** 3) / 27.0) ** 0.25)
    return ld_max, v_bg, v_ms, sink_min, k


def test_glide_polar_recovers_exact_ld_and_speeds_without_vehicle_file():
    log = fixed_wing_flight_log(
        mass_kg=2.0, wing_area_m2=0.40, wing_span_m=1.80, cd0=0.030, oswald_e=0.80,
    )
    ld_true, vbg_true, vms_true, smin_true, _ = _true_polar(2.0, 0.40, 1.80, 0.030, 0.80)

    results, derived = analyze_log(log, drag.ANALYZERS)
    assert results.measures["drag.fw.grade"] == 3.0  # Grade A
    assert results.measures["drag.fw.glide_ratio_max"] == pytest.approx(ld_true, rel=0.03)
    assert results.measures["drag.fw.best_glide_airspeed_m_s"] == pytest.approx(vbg_true, rel=0.03)
    assert results.measures["drag.fw.min_sink_airspeed_m_s"] == pytest.approx(vms_true, rel=0.03)
    assert results.measures["drag.fw.min_sink_rate_m_s"] == pytest.approx(smin_true, rel=0.03)
    assert "drag.fw.cd0" not in results.measures
    assert "drag.fw.sink_fit" in derived
    assert any(p.id == "drag.fw.polar" for p in results.plots)

    aero_f = next(f for f in results.findings if f.id == "drag.fw.aero")
    assert "mass_kg" in aero_f.detail and "wing.area_m2" in aero_f.detail


def test_glide_polar_with_vehicle_file_recovers_exact_cd0_k_and_oswald_e():
    log = fixed_wing_flight_log(
        mass_kg=2.5, wing_area_m2=0.45, wing_span_m=2.0, cd0=0.025, oswald_e=0.78, rho=1.10,
    )
    _, _, _, _, k_true = _true_polar(2.5, 0.45, 2.0, 0.025, 0.78)
    vd = VehicleData(
        vehicle="skywalker", type="fixed_wing", mass_kg=2.5, mass_source="file",
        wing_area_m2=0.45, wing_span_m=2.0,
    )
    results, _ = analyze_log(log, drag.ANALYZERS, vehicle_data=vd)
    assert results.measures["drag.fw.grade"] == 3.0
    assert results.measures["drag.fw.cd0"] == pytest.approx(0.025, rel=0.05)
    assert results.measures["drag.fw.induced_k"] == pytest.approx(k_true, rel=0.05)
    assert results.measures["drag.fw.oswald_e"] == pytest.approx(0.78, rel=0.05)


def test_accelerating_glide_energy_rate_correction_recovers_polar():
    """Glides whose airspeed ramps during each leg must still recover the exact polar via
    total-energy sink rate -(hdot + V*Vdot/g)."""
    log = fixed_wing_flight_log(
        mass_kg=2.0, wing_area_m2=0.40, wing_span_m=1.80, cd0=0.030, oswald_e=0.80,
        accelerating_glide=True,
    )
    ld_true, vbg_true, _, _, k_true = _true_polar(2.0, 0.40, 1.80, 0.030, 0.80)
    vd = VehicleData(
        vehicle="glider", type="fixed_wing", mass_kg=2.0, mass_source="file",
        wing_area_m2=0.40, wing_span_m=1.80,
    )
    results, _ = analyze_log(log, drag.ANALYZERS, vehicle_data=vd)
    assert results.measures["drag.fw.grade"] >= 2.0
    assert results.measures["drag.fw.glide_ratio_max"] == pytest.approx(ld_true, rel=0.05)
    assert results.measures["drag.fw.best_glide_airspeed_m_s"] == pytest.approx(vbg_true, rel=0.05)
    assert results.measures["drag.fw.cd0"] == pytest.approx(0.030, rel=0.08)
    assert results.measures["drag.fw.induced_k"] == pytest.approx(k_true, rel=0.08)


def test_missing_airspeed_or_no_glides_refuses_cleanly():
    no_as = fixed_wing_flight_log(include_airspeed=False)
    r1, _ = analyze_log(no_as, drag.ANALYZERS)
    assert r1.measures["drag.fw.grade"] == 0.0
    assert any(f.id == "drag.fw.not_measured" for f in r1.findings)

    no_glides = fixed_wing_flight_log(include_glides=False)
    r2, _ = analyze_log(no_glides, drag.ANALYZERS)
    assert r2.measures["drag.fw.grade"] == 0.0
    assert any(f.id == "drag.fw.not_measured" for f in r2.findings)


def test_pure_glider_without_motor_topic_and_dropout_during_glide():
    """A pure unpowered glider (no actuator_motors topic) and a powered plane with a logging
    dropout inside one glide leg must both recover the polar cleanly without crashing."""
    ld_true, _, _, _, _ = _true_polar(2.0, 0.40, 1.80, 0.030, 0.80)

    # 1. Powered plane with a 2 s logging dropout inside glide leg 1
    log_drop = fixed_wing_flight_log(
        mass_kg=2.0, wing_area_m2=0.40, wing_span_m=1.80, cd0=0.030, oswald_e=0.80,
        dropouts=((50.0, 2.0),),
    )
    r_drop, _ = analyze_log(log_drop, drag.ANALYZERS)
    assert r_drop.measures["drag.fw.grade"] >= 2.0
    assert r_drop.measures["drag.fw.glide_ratio_max"] == pytest.approx(ld_true, rel=0.04)

    # 2. Pure unpowered glider (no actuator_motors topic at all; bank > 20 deg during the
    #    1.5 s transition turns between straight glide legs)
    log_pure = fixed_wing_flight_log(
        mass_kg=2.0, wing_area_m2=0.40, wing_span_m=1.80, cd0=0.030, oswald_e=0.80,
        include_motors=False,
    )
    assert ("actuator_motors", 0) not in log_pure.topics
    t10 = log_pure.topics[("vehicle_land_detected", 0)]["timestamp"]
    log_pure.topics[("vehicle_land_detected", 0)]["landed"] = (
        (t10 < 45.0) | (t10 >= 89.5)
    ).astype("uint8")
    # Bank 30 deg during the 1.5 s transitions between the four 10 s straight glide legs
    t_att = log_pure.topics[("vehicle_attitude", 0)]["timestamp"]
    turning = ((t_att >= 55.0) & (t_att < 56.5)) | ((t_att >= 66.5) & (t_att < 68.0)) | (
        (t_att >= 78.0) & (t_att < 79.5)
    )
    q0 = log_pure.topics[("vehicle_attitude", 0)]["q[0]"].copy()
    q1 = log_pure.topics[("vehicle_attitude", 0)]["q[1]"].copy()
    q0[turning] = math.cos(math.radians(30.0) / 2.0)
    q1[turning] = math.sin(math.radians(30.0) / 2.0)
    log_pure.topics[("vehicle_attitude", 0)]["q[0]"] = q0
    log_pure.topics[("vehicle_attitude", 0)]["q[1]"] = q1
    r_pure, _ = analyze_log(log_pure, drag.ANALYZERS)
    assert r_pure.measures["drag.fw.grade"] == 3.0
    assert r_pure.measures["drag.fw.glide_ratio_max"] == pytest.approx(ld_true, rel=0.04)

    # 3. Empty airspeed inside in-air span must never raise ValueError
    empty_as = fixed_wing_flight_log()
    empty_as.topics[("airspeed_validated", 0)]["timestamp"] = (
        empty_as.topics[("airspeed_validated", 0)]["timestamp"][:10]
    )
    for k in ("true_airspeed_m_s", "indicated_airspeed_m_s", "calibrated_airspeed_m_s",
              "airspeed_source"):
        empty_as.topics[("airspeed_validated", 0)][k] = (
            empty_as.topics[("airspeed_validated", 0)][k][:10]
        )
    r_empty, _ = analyze_log(empty_as, drag.ANALYZERS)
    assert r_empty.measures["drag.fw.grade"] == 0.0
