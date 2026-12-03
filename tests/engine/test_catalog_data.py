"""Integrity and physical-sanity tests for the bundled propulsion catalog YAML files."""

from __future__ import annotations

import pytest

from spectra_flight.engine.catalog.loader import clear_catalog_cache, load_catalog
from spectra_flight.engine.catalog.schema import (
    BatterySpec,
    BenchComboSpec,
    EscSpec,
    MotorSpec,
    PropellerSpec,
)
from spectra_flight.engine.catalog.solver import PropulsionSpec, solve_propulsion


def test_bundled_catalog_populates_all_categories():
    clear_catalog_cache()
    cat = load_catalog(include_user=False, include_env=False)
    assert len(cat.list(category="motor")) >= 20
    assert len(cat.list(category="esc")) >= 14
    assert len(cat.list(category="propeller")) >= 22
    assert len(cat.list(category="battery")) >= 10
    assert len(cat.list(category="bench_combo")) >= 14


def test_bundled_catalog_physical_sanity_citations_and_foreign_keys():
    cat = load_catalog(include_user=False, include_env=False)
    for entry in cat.list():
        assert entry.source_note.strip(), f"{entry.id} missing source_note"

    for m in cat.list(category="motor"):
        assert isinstance(m, MotorSpec)
        assert 50.0 <= m.kv_rpm_v <= 6000.0, f"{m.id}: unexpected Kv {m.kv_rpm_v}"
        assert 5.0 <= m.mass_g <= 2000.0, f"{m.id}: unexpected mass {m.mass_g}"
        if m.resistance_ohm is not None:
            assert 0.005 <= m.resistance_ohm <= 2.0, f"{m.id}: unexpected R_m {m.resistance_ohm}"

    for e in cat.list(category="esc"):
        assert isinstance(e, EscSpec)
        assert 5.0 <= e.max_current_a <= 300.0

    for p in cat.list(category="propeller"):
        assert isinstance(p, PropellerSpec)
        assert 2.0 <= p.diameter_in <= 40.0
        if p.ct0 is not None and p.cq0 is not None:
            ratio = p.cq0 / p.ct0
            assert 0.035 <= ratio <= 0.15, f"{p.id}: unrealistic C_Q0/C_T0={ratio:.5f}"
            kappa_m = ratio * p.diameter_m
            assert 0.005 <= kappa_m <= 0.055, f"{p.id}: unrealistic kappa={kappa_m:.5f} m"

    for b in cat.list(category="battery"):
        assert isinstance(b, BatterySpec)
        assert 1 <= b.cells_s <= 14
        assert 200.0 <= b.capacity_mah <= 40000.0

    for combo in cat.list(category="bench_combo"):
        assert isinstance(combo, BenchComboSpec)
        motor = cat.require(combo.motor_id, category="motor")
        prop = cat.require(combo.propeller_id, category="propeller")
        assert isinstance(motor, MotorSpec)
        assert isinstance(prop, PropellerSpec)
        if combo.esc_id is not None:
            assert isinstance(cat.require(combo.esc_id, category="esc"), EscSpec)
        thrusts = [pt.thrust_n for pt in combo.points]
        assert thrusts[-1] > thrusts[0]
        assert combo.voltage_v == pytest.approx(combo.voltage_v)
        assert 6.0 <= combo.voltage_v <= 60.0

        # Physical electrical & Tier 1 vs Tier 2 consistency on every bundled combo
        top = combo.points[-1]
        if top.rpm is not None and top.rpm > 0.0:
            e_emf = top.rpm / motor.kv_rpm_v
            assert e_emf < combo.voltage_v, (
                f"{combo.id}: back-EMF {e_emf:.2f} V >= test voltage {combo.voltage_v} V"
            )
            if top.current_a is not None and motor.resistance_ohm is not None:
                v_needed = e_emf + top.current_a * motor.resistance_ohm
                assert v_needed <= 1.02 * combo.voltage_v, (
                    f"{combo.id}: E+IR={v_needed:.2f} V > test voltage {combo.voltage_v} V"
                )
        s2 = solve_propulsion(
            cat,
            PropulsionSpec(
                motor_id=combo.motor_id,
                esc_id=combo.esc_id,
                propeller_id=combo.propeller_id,
                voltage_v=combo.voltage_v,
                rho_kg_m3=combo.rho_kg_m3,
                physics_only=True,
            ),
        )
        if s2.max_thrust_per_rotor_n is not None and top.thrust_n > 0.0:
            ratio = s2.max_thrust_per_rotor_n / top.thrust_n
            assert 0.70 <= ratio <= 1.35, (
                f"{combo.id}: Tier 2 ({s2.max_thrust_per_rotor_n:.2f} N) vs "
                f"Tier 1 ({top.thrust_n:.2f} N) diverge (ratio={ratio:.2f})"
            )
