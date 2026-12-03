"""Tests for the two-tier propulsion physics solver, compatibility checks, and mass rollup."""

from __future__ import annotations

import math

import pytest

from spectra_flight.engine.catalog.loader import Catalog, load_catalog
from spectra_flight.engine.catalog.schema import parse_catalog_file
from spectra_flight.engine.catalog.solver import (
    PropulsionSpec,
    solve_propulsion,
)


def test_tier2_quadratic_equilibrium_exact_and_battery_sag():
    cat = load_catalog(include_user=False, include_env=False)
    sol_no_batt = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="tmotor_mn3508_kv580",
            esc_id="holybro_tekko32_f4_45a",
            propeller_id="apc_15x5.5_mr",
            voltage_v=22.2,
            rotor_count=4,
            mass_kg=3.0,
            physics_only=True,
        ),
    )
    assert sol_no_batt.tier == "catalog_derived"
    assert sol_no_batt.thrust_curve_source == "catalog_derived"
    assert sol_no_batt.torque_to_thrust_source == "catalog_derived"
    prop = cat.require("apc_15x5.5_mr", category="propeller")
    assert sol_no_batt.prop_diameter_m == pytest.approx(prop.diameter_m)
    assert sol_no_batt.torque_to_thrust_m == pytest.approx((prop.cq0 / prop.ct0) * prop.diameter_m)
    assert len(sol_no_batt.thrust_curve) >= 5
    assert sol_no_batt.thrust_curve[0] == (0.0, 0.0)
    assert sol_no_batt.twr is not None and sol_no_batt.twr > 2.0
    assert sol_no_batt.hover_throttle is not None and 0.25 < sol_no_batt.hover_throttle < 0.7

    # Exact torque equilibrium at full throttle u = 1.0
    m = cat.require("tmotor_mn3508_kv580", category="motor")
    esc = cat.require("holybro_tekko32_f4_45a", category="esc")
    ke = 60.0 / (2.0 * math.pi * m.kv_rpm_v)
    r_tot = m.resistance_ohm + esc.resistance_ohm
    pt_max = sol_no_batt.points[-1]
    assert pt_max.rpm is not None and pt_max.torque_nm is not None
    omega = pt_max.rpm * 2.0 * math.pi / 60.0
    tau_m = ke * ((22.2 - ke * omega) / r_tot - m.no_load_current_a)
    assert pt_max.torque_nm == pytest.approx(tau_m, rel=1e-4)

    # With a real battery pack (non-zero internal resistance), full-throttle thrust drops slightly
    sol_with_batt = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="tmotor_mn3508_kv580",
            esc_id="holybro_tekko32_f4_45a",
            propeller_id="apc_15x5.5_mr",
            battery_id="tattu_6s_5000mah_25c",
            rotor_count=4,
            mass_kg=3.0,
            physics_only=True,
        ),
    )
    assert sol_with_batt.max_thrust_per_rotor_n < sol_no_batt.max_thrust_per_rotor_n
    # Mass rollup: 4 * (82 + 7.2 + 32) + 735 = 1219.8 g = 1.2198 kg
    assert sol_with_batt.propulsion_mass_kg == pytest.approx(
        (4 * (82.0 + 7.2 + 32.0) + 735.0) / 1000.0, rel=1e-4
    )


def test_tier1_bench_combo_preferred_voltage_and_density_scaled():
    cat = load_catalog(include_user=False, include_env=False)
    sol_exact = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="tmotor_mn4014_kv330",
            propeller_id="tmotor_p16x5.4_cf",
            battery_cells=6,
            rotor_count=4,
        ),
    )
    assert sol_exact.tier == "catalog_bench"
    assert sol_exact.thrust_curve_source == "catalog_bench"
    assert sol_exact.combo_id == "combo_tmotor_mn4014_kv330_p16x5.4_6s"
    assert sol_exact.max_thrust_per_rotor_n == pytest.approx(23.44, rel=1e-3)
    # Bench combo has no torque column, so kappa falls back to propeller C_Q0/C_T0
    assert sol_exact.torque_to_thrust_source == "catalog_derived"

    # Slightly higher voltage (e.g. 24.0 V, ~8% above 22.2 V) scales thrust by (V/V_ref)^2
    sol_scaled = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="tmotor_mn4014_kv330",
            propeller_id="tmotor_p16x5.4_cf",
            voltage_v=24.0,
            rotor_count=4,
            rho_kg_m3=1.0,
        ),
    )
    assert sol_scaled.tier == "catalog_bench"
    expected_max = 23.44 * (24.0 / 22.2) ** 2 * (1.0 / 1.225)
    assert sol_scaled.max_thrust_per_rotor_n == pytest.approx(expected_max, rel=1e-3)
    assert any("scaled" in n.lower() for n in sol_scaled.notes)


def test_tier1_bench_combo_with_torque_column_yields_catalog_bench_kappa():
    entries = parse_catalog_file(
        """
format: spectra-flight-catalog
version: 1
entries:
  - id: m1
    category: motor
    brand: B
    model: M1
    kv_rpm_v: 500
    max_current_a: 30
    mass_g: 80
    source_note: Test
  - id: p1
    category: propeller
    brand: B
    model: 12x4.5
    diameter_in: 12
    pitch_in: 4.5
    blades: 2
    source_note: Test
  - id: c1
    category: bench_combo
    motor_id: m1
    propeller_id: p1
    voltage_v: 22.2
    source_note: Torque bench
    points:
      - {throttle: 0.5, thrust_n: 5.0, torque_nm: 0.10}
      - {throttle: 0.8, thrust_n: 10.0, torque_nm: 0.21}
      - {throttle: 1.0, thrust_n: 15.0, torque_nm: 0.30}
""",
        "torque.yaml",
    )
    cat = Catalog([entries])
    sol = solve_propulsion(cat, PropulsionSpec(motor_id="m1", propeller_id="p1", voltage_v=22.2))
    assert sol.torque_to_thrust_source == "catalog_bench"
    assert sol.torque_to_thrust_m == pytest.approx(0.020, rel=1e-3)


def test_partial_spec_graceful_degradation():
    # Motor missing R_m/I_0 paired with a prop that has no matching bench combo
    cat = load_catalog(include_user=False, include_env=False)
    sol = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="holybro_2216_kv920",
            propeller_id="apc_12x4.5_mr",
            battery_cells=4,
            rotor_count=4,
        ),
    )
    assert sol.tier == "partial"
    assert sol.thrust_curve == ()
    assert sol.thrust_curve_source is None
    assert sol.prop_diameter_m == pytest.approx(12.0 * 0.0254)
    assert sol.torque_to_thrust_m is not None
    assert sol.torque_to_thrust_source == "catalog_derived"
    assert any("resistance" in w.lower() or "no_load" in w.lower() for w in sol.warnings)

    # Propeller-only resolution (no motor)
    sol_prop_only = solve_propulsion(cat, PropulsionSpec(propeller_id="apc_10x4.5_mr"))
    assert sol_prop_only.tier == "partial"
    assert sol_prop_only.thrust_curve == ()
    assert sol_prop_only.prop_diameter_m == pytest.approx(0.254)
    assert sol_prop_only.torque_to_thrust_m is not None


def test_compatibility_warnings_overcurrent_cells_tip_mach_battery_and_twr():
    cat = load_catalog(include_user=False, include_env=False)
    # 1. High-R Li-Ion pack: triggers cell limits, ESC current, battery discharge, and low TWR
    sol_sag = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="emax_eco2_2207_kv2400",
            esc_id="holybro_blheli_s_20a",
            propeller_id="apc_10x4.5_mr",
            battery_id="molicel_p42a_6s1p_4200mah",
            rotor_count=4,
            mass_kg=25.0,
            physics_only=True,
        ),
    )
    joined_sag = " | ".join(sol_sag.warnings).lower()
    assert "cell" in joined_sag
    assert "esc" in joined_sag and "current" in joined_sag
    assert "battery" in joined_sag and "discharge" in joined_sag
    assert "twr" in joined_sag or "thrust-to-weight" in joined_sag

    # 2. Low-R high-voltage setup: triggers motor over-current and tip Mach / max RPM
    sol_fast = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="emax_eco2_2207_kv2400",
            esc_id="holybro_tekko32_f4_45a",
            propeller_id="apc_8x4.5_mr",
            voltage_v=22.2,
            rotor_count=1,
            physics_only=True,
        ),
    )
    joined_fast = " | ".join(sol_fast.warnings).lower()
    assert "motor" in joined_fast and "current" in joined_fast
    assert "tip" in joined_fast or "mach" in joined_fast or "rpm" in joined_fast


def test_solver_validates_positive_inputs_and_skips_hover_twr_for_fixed_wing():
    from spectra_flight.engine.catalog.schema import CatalogError

    cat = load_catalog(include_user=False, include_env=False)
    with pytest.raises(CatalogError, match="rho"):
        solve_propulsion(
            cat,
            PropulsionSpec(
                motor_id="tmotor_at2820_kv1050",
                propeller_id="apc_11x7_e",
                voltage_v=14.8,
                rho_kg_m3=0.0,
            ),
        )
    sol_fw = solve_propulsion(
        cat,
        PropulsionSpec(
            motor_id="tmotor_at2820_kv1050",
            propeller_id="apc_11x7_e",
            battery_cells=4,
            rotor_count=1,
            mass_kg=5.0,
            vehicle_type="fixed_wing",
        ),
    )
    joined = " | ".join(sol_fw.warnings).lower()
    assert "twr" not in joined and "hover throttle" not in joined
