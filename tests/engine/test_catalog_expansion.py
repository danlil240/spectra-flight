"""Mission 14 tests: expanded propulsion catalog coverage and end-to-end validation via
solve_propulsion and assemble_preflight_model across multicopter, fixed-wing, and VTOL setups.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from spectra_flight.engine.catalog import (
    BatterySpec,
    BenchComboSpec,
    EscSpec,
    MotorSpec,
    PropellerSpec,
    PropulsionSpec,
    clear_catalog_cache,
    load_catalog,
    solve_propulsion,
)
from spectra_flight.engine.dynamics import MulticopterDynamics, dynamics_from_model, simulate
from spectra_flight.engine.preflight import assemble_preflight_model
from spectra_flight.engine.vehicle_file import load_vehicle_file


def test_expanded_catalog_brand_coverage_and_counts():
    clear_catalog_cache()
    cat = load_catalog(include_user=False, include_env=False)

    assert len(cat.list(category="motor")) >= 38
    assert len(cat.list(category="esc")) >= 20
    assert len(cat.list(category="propeller")) >= 32
    assert len(cat.list(category="battery")) >= 17
    assert len(cat.list(category="bench_combo")) >= 21

    motor_brands = {m.brand for m in cat.list(category="motor")}
    for required in ("T-Motor", "Hobbywing", "SunnySky", "Cobra", "Holybro"):
        assert required in motor_brands

    prop_brands = {p.brand for p in cat.list(category="propeller")}
    for required in ("APC", "T-Motor", "Gemfan"):
        assert required in prop_brands

    batt_brands = {b.brand for b in cat.list(category="battery")}
    for required in ("Tattu", "GNB", "Molicel", "Samsung"):
        assert required in batt_brands

    chemistries = {b.chemistry for b in cat.list(category="battery")}
    assert {"lipo", "lihv", "liion"} <= chemistries


def test_every_catalog_entry_resolves_and_solves_physically():
    clear_catalog_cache()
    cat = load_catalog(include_user=False, include_env=False)

    # Every motor with complete electrical specs must solve cleanly with matched prop & battery
    fw_props = [p for p in cat.list(category="propeller") if "fixed_wing" in p.tags and p.ct0]
    mc_props = [p for p in cat.list(category="propeller") if "multicopter" in p.tags and p.ct0]
    escs = [e for e in cat.list(category="esc") if isinstance(e, EscSpec)]
    batts = [b for b in cat.list(category="battery") if isinstance(b, BatterySpec)]

    for m in cat.list(category="motor"):
        assert isinstance(m, MotorSpec)
        if m.resistance_ohm is None or m.no_load_current_a is None:
            continue
        cells = m.cells_max or m.cells_min or 4
        cells = min(max(cells, 3), 12)
        target_d = 11.0 if m.kv_rpm_v >= 900 else (15.0 if m.kv_rpm_v >= 350 else 22.0)
        pool = fw_props if ("fixed_wing" in m.tags and "multicopter" not in m.tags) else mc_props
        prop = min(pool, key=lambda p: abs(p.diameter_in - target_d))
        esc = min(
            [e for e in escs if e.cells_min <= cells <= e.cells_max],
            key=lambda e: abs(e.max_current_a - m.max_current_a * 1.3),
        )
        batt = min(batts, key=lambda b: abs(b.cells_s - cells))

        sol = solve_propulsion(
            cat,
            PropulsionSpec(
                motor_id=m.id,
                esc_id=esc.id,
                propeller_id=prop.id,
                battery_id=batt.id,
                rotor_count=1 if "fixed_wing" in m.tags else 4,
            ),
        )
        assert sol.tier in ("catalog_bench", "catalog_derived"), f"{m.id} stayed partial"
        assert sol.max_thrust_per_rotor_n is not None and sol.max_thrust_per_rotor_n > 1.0
        assert len(sol.thrust_curve) >= 3
        thrusts = [pt[1] for pt in sol.thrust_curve]
        assert thrusts[-1] > thrusts[0]

    # Every propeller with ct0/cq0 yields valid kappa & thrust on a paired motor
    ref_m_small = cat.require("tmotor_mn2212_kv920", category="motor")
    ref_m_med = cat.require("tmotor_mn3508_kv700", category="motor")
    ref_m_lg = cat.require("tmotor_mn5008_kv340", category="motor")
    for p in cat.list(category="propeller"):
        assert isinstance(p, PropellerSpec)
        if p.ct0 is None or p.cq0 is None:
            continue
        motor = (
            ref_m_small if p.diameter_in <= 10.5
            else (ref_m_med if p.diameter_in <= 16.5 else ref_m_lg)
        )
        sol = solve_propulsion(
            cat,
            PropulsionSpec(
                motor_id=motor.id,
                propeller_id=p.id,
                voltage_v=14.8 if motor is not ref_m_lg else 22.2,
                physics_only=True,
            ),
        )
        assert sol.tier == "catalog_derived"
        assert sol.max_thrust_per_rotor_n is not None and sol.max_thrust_per_rotor_n > 0.5
        assert sol.torque_to_thrust_m is not None and 0.005 <= sol.torque_to_thrust_m <= 0.06

    # Every bench combo reproduces positive thrust matching Tier 2 physics within 35%
    for combo in cat.list(category="bench_combo"):
        assert isinstance(combo, BenchComboSpec)
        s_bench = solve_propulsion(
            cat,
            PropulsionSpec(
                motor_id=combo.motor_id,
                propeller_id=combo.propeller_id,
                esc_id=combo.esc_id,
                voltage_v=combo.voltage_v,
            ),
        )
        assert s_bench.tier == "catalog_bench"
        s_phys = solve_propulsion(
            cat,
            PropulsionSpec(
                motor_id=combo.motor_id,
                propeller_id=combo.propeller_id,
                esc_id=combo.esc_id,
                voltage_v=combo.voltage_v,
                physics_only=True,
            ),
        )
        if s_phys.max_thrust_per_rotor_n is not None and s_bench.max_thrust_per_rotor_n is not None:
            ratio = s_phys.max_thrust_per_rotor_n / s_bench.max_thrust_per_rotor_n
            assert 0.70 <= ratio <= 1.35, f"{combo.id} physics ratio={ratio:.2f}"


def test_preflight_assembly_with_expanded_multicopter_and_fw_hardware(tmp_path: Path):
    clear_catalog_cache()
    cat = load_catalog(include_user=False, include_env=False)

    mc_setups = [
        {
            "name": "tmotor_quad_4s",
            "mass_kg": 1.6,
            "rotors": 4,
            "motor": "tmotor_mn2212_kv920",
            "prop": "apc_10x4.5_mr",
            "esc": "holybro_tekko32_4in1_50a",
            "batt": "gnb_4s_3000mah_60c",
        },
        {
            "name": "sunnysky_hexa_6s",
            "mass_kg": 4.2,
            "rotors": 6,
            "motor": "sunnysky_x4110s_kv400",
            "prop": "tmotor_p15x5_cf",
            "esc": "hobbywing_xrotor_pro_60a",
            "batt": "samsung_50s_6s1p_5000mah",
        },
        {
            "name": "hobbywing_heavy_quad_6s",
            "mass_kg": 4.8,
            "rotors": 4,
            "motor": "hobbywing_xrotor_x6_5010_kv360",
            "prop": "tmotor_p16x5.4_cf",
            "esc": "tmotor_alpha_80a_hv",
            "batt": "tattu_6s_22000mah_25c",
        },
    ]

    for setup in mc_setups:
        ypath = tmp_path / f"{setup['name']}.yaml"
        ypath.write_text(
            f"vehicle: {setup['name']}\n"
            "type: multicopter\n"
            f"mass_kg: {setup['mass_kg']}\n"
            "propulsion:\n"
            f"  rotor_count: {setup['rotors']}\n"
            "  components:\n"
            f"    motor: {setup['motor']}\n"
            f"    esc: {setup['esc']}\n"
            f"    propeller: {setup['prop']}\n"
            f"    battery: {setup['batt']}\n",
            encoding="utf-8",
        )
        vdata = load_vehicle_file(ypath)
        asm = assemble_preflight_model(vdata)
        assert asm.twr > 1.3, f"{setup['name']} low TWR {asm.twr:.2f}"
        dyn = dynamics_from_model(asm.model)
        assert isinstance(dyn, MulticopterDynamics)
        trace = simulate(dyn, dyn.hover_state(), dyn.hover_command(), duration_s=1.0, dt=0.01)
        assert np.allclose(trace.x[-1, 0:3], [0.0, 0.0, -10.0], atol=1e-3)

    # Fixed-wing / VTOL pusher setups resolve thrust and propwash data cleanly
    for fw_m, fw_p, fw_e, fw_b in (
        ("cobra_c2820_12_kv950", "apc_10x5_e", "hobbywing_platinum_80a_v4", "tattu_4s_4000mah_30c"),
        ("tmotor_at4120_kv560", "apc_12x6_e", "hobbywing_platinum_100a_v4", "gnb_6s_4000mah_60c"),
        ("tmotor_at4130_kv450", "apc_14x7_e", "hobbywing_platinum_100a_v4", "gnb_6s_4000mah_60c"),
    ):
        sol = solve_propulsion(
            cat,
            PropulsionSpec(
                motor_id=fw_m,
                propeller_id=fw_p,
                esc_id=fw_e,
                battery_id=fw_b,
                rotor_count=1,
                mass_kg=2.8,
                vehicle_type="fixed_wing",
            ),
        )
        assert sol.max_thrust_per_rotor_n is not None and sol.max_thrust_per_rotor_n > 15.0
        assert sol.max_current_per_motor_a is not None
        assert sol.voltage_v == pytest.approx(
            cat.require(fw_b, category="battery").nominal_voltage_v
        )
