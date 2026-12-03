"""Tests for the propulsion catalog schema validation, overlay loader, and search."""

from __future__ import annotations

from pathlib import Path

import pytest

from spectra_flight.engine.catalog.loader import (
    Catalog,
    clear_catalog_cache,
    load_catalog,
    user_catalog_dir,
)
from spectra_flight.engine.catalog.schema import (
    BatterySpec,
    BenchComboSpec,
    CatalogError,
    EscSpec,
    MotorSpec,
    PropellerSpec,
    parse_catalog_file,
)


def test_parse_all_five_categories_and_optional_fields():
    text = """
format: spectra-flight-catalog
version: 1
entries:
  - id: demo_motor_partial
    category: motor
    brand: Demo
    model: M2216 KV920
    aliases: ["demo-2216"]
    tags: ["multicopter", "px4"]
    kv_rpm_v: 920
    max_current_a: 25
    mass_g: 65
    source_note: Demo datasheet
  - id: demo_esc
    category: esc
    brand: Holybro
    model: Tekko32 45A
    max_current_a: 45
    burst_current_a: 55
    cells_min: 3
    cells_max: 6
    mass_g: 7.2
    protocols: ["DShot600", "PWM"]
    active_braking: true
    telemetry: true
    source_note: Holybro spec
  - id: demo_prop_apc
    category: propeller
    brand: APC
    model: 10x4.5 MR
    diameter_in: 10.0
    pitch_in: 4.5
    blades: 2
    ct0: 0.115
    cq0: 0.0068
    coeff_source: apc_static
    mass_g: 12.5
    material: glass_nylon
    source_note: APC PER3_10x45MR.dat
  - id: demo_batt_6s
    category: battery
    brand: Tattu
    model: 6S 5000mAh 25C
    chemistry: lipo
    cells_s: 6
    capacity_mah: 5000
    c_rating: 25
    mass_g: 710
    internal_resistance_mohm: 18
    source_note: Tattu datasheet
  - id: demo_combo
    category: bench_combo
    motor_id: demo_motor_partial
    propeller_id: demo_prop_apc
    esc_id: demo_esc
    voltage_v: 14.8
    source_note: Demo bench table
    points:
      - {throttle: 0.5, thrust_n: 5.2, current_a: 6.1, rpm: 6100}
      - {throttle: 1.0, thrust_n: 11.4, current_a: 18.0, rpm: 8900, torque_nm: 0.19}
"""
    entries = parse_catalog_file(text, "demo.yaml")
    assert len(entries) == 5
    motor, esc, prop, batt, combo = entries
    assert isinstance(motor, MotorSpec)
    assert motor.resistance_ohm is None
    assert motor.no_load_current_a is None
    assert motor.aliases == ("demo-2216",)
    assert isinstance(esc, EscSpec)
    assert esc.resistance_ohm == pytest.approx(0.005)
    assert esc.efficiency == pytest.approx(0.95)
    assert isinstance(prop, PropellerSpec)
    assert prop.diameter_m == pytest.approx(0.254)
    assert isinstance(batt, BatterySpec)
    assert batt.nominal_voltage_v == pytest.approx(6 * 3.70)
    assert batt.effective_max_discharge_a == pytest.approx(125.0)
    assert isinstance(combo, BenchComboSpec)
    assert combo.brand == ""
    assert len(combo.points) == 2
    assert combo.points[1].torque_nm == pytest.approx(0.19)


@pytest.mark.parametrize(
    ("bad_yaml", "match"),
    [
        ("format: wrong\nversion: 1\nentries: []\n", "format"),
        ("format: spectra-flight-catalog\nversion: 2\nentries: []\n", "version"),
        (
            "format: spectra-flight-catalog\nversion: 1\nentries:\n"
            "  - id: p1\n    category: propeller\n    brand: X\n    model: 10x5\n"
            "    diameter_in: 10\n    pitch_in: 5\n    blades: 2\n    ct0: 0.1\n"
            "    source_note: T\n",
            "coeff_source",
        ),
        (
            "format: spectra-flight-catalog\nversion: 1\nentries:\n"
            "  - id: dup\n    category: motor\n    brand: X\n    model: M1\n"
            "    kv_rpm_v: 500\n    max_current_a: 20\n    mass_g: 50\n    source_note: T\n"
            "  - id: dup\n    category: motor\n    brand: X\n    model: M2\n"
            "    kv_rpm_v: 600\n    max_current_a: 20\n    mass_g: 50\n    source_note: T\n",
            "duplicate",
        ),
        (
            "format: spectra-flight-catalog\nversion: 1\nentries:\n"
            "  - id: bad_esc\n    category: esc\n    brand: X\n    model: E1\n"
            "    max_current_a: 30\n    cells_min: 6\n    cells_max: 4\n    mass_g: 10\n"
            "    source_note: T\n",
            "cells_max",
        ),
        (
            "format: spectra-flight-catalog\nversion: 1\nentries:\n"
            "  - id: bad_combo\n    category: bench_combo\n    motor_id: m\n    propeller_id: p\n"
            "    voltage_v: 22.2\n    source_note: T\n    points:\n"
            "      - {throttle: 0.8, thrust_n: 10}\n"
            "      - {throttle: 0.5, thrust_n: 5}\n",
            "throttle",
        ),
    ],
)
def test_parse_catalog_rejects_invalid_entries(bad_yaml: str, match: str):
    with pytest.raises(CatalogError, match=match):
        parse_catalog_file(bad_yaml, "bad.yaml")


def test_overlay_precedence_alias_search_suggest_and_cache_isolation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    clear_catalog_cache()
    base = tmp_path / "base.yaml"
    override = tmp_path / "override.yaml"
    base.write_text(
        """
format: spectra-flight-catalog
version: 1
entries:
  - id: test_m
    category: motor
    brand: BrandA
    model: MN3508 KV580
    aliases: ["m1-old"]
    tags: ["multicopter"]
    kv_rpm_v: 580
    max_current_a: 30
    mass_g: 80
    source_note: Base
  - id: test_p
    category: propeller
    brand: APC
    model: 15x5.5 MR
    diameter_in: 15.0
    pitch_in: 5.5
    blades: 2
    source_note: Base prop
  - id: test_c
    category: bench_combo
    motor_id: test_m
    propeller_id: test_p
    voltage_v: 22.2
    source_note: Base combo
    points:
      - {throttle: 0.5, thrust_n: 7.0}
      - {throttle: 1.0, thrust_n: 16.0}
""",
        encoding="utf-8",
    )
    override.write_text(
        """
format: spectra-flight-catalog
version: 1
entries:
  - id: test_m
    category: motor
    brand: BrandA
    model: MN3508 KV600
    tags: ["multicopter", "custom"]
    kv_rpm_v: 600
    max_current_a: 35
    mass_g: 80
    source_note: Override
""",
        encoding="utf-8",
    )
    monkeypatch.setenv("SPECTRA_FLIGHT_CATALOG", str(base))
    cat_env = load_catalog(include_bundled=False, include_user=False)
    assert isinstance(cat_env, Catalog)
    assert cat_env.require("M1-OLD", category="motor").kv_rpm_v == 580
    assert len(cat_env.find_combos("test_m", "test_p")) == 1
    assert [e.id for e in cat_env.search("3508")] == ["test_m"]
    assert [e.id for e in cat_env.list(tag="multicopter")] == ["test_m"]
    assert "test_m" in cat_env.suggest("test_n", category="motor")

    cat_cli = load_catalog([override], include_bundled=False, include_user=False)
    assert cat_cli.require("test_m", category="motor").kv_rpm_v == 600
    # Cached/env catalog must not be mutated by extra_paths overlay
    assert load_catalog(include_bundled=False, include_user=False).require("test_m").kv_rpm_v == 580

    with pytest.raises(CatalogError, match="not found|cannot read"):
        load_catalog([tmp_path / "missing.yaml"], include_bundled=False, include_user=False)

    assert isinstance(user_catalog_dir(), Path)


def test_same_layer_duplicate_id_raises_and_find_combos_resolves_aliases(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    dup_dir = tmp_path / "layer"
    dup_dir.mkdir()
    (dup_dir / "a.yaml").write_text(
        "format: spectra-flight-catalog\nversion: 1\nentries:\n"
        "  - id: same_motor\n    category: motor\n    brand: A\n    model: M1\n"
        "    kv_rpm_v: 500\n    max_current_a: 20\n    mass_g: 50\n    source_note: A\n",
        encoding="utf-8",
    )
    (dup_dir / "b.yaml").write_text(
        "format: spectra-flight-catalog\nversion: 1\nentries:\n"
        "  - id: same_motor\n    category: motor\n    brand: B\n    model: M2\n"
        "    kv_rpm_v: 600\n    max_current_a: 25\n    mass_g: 55\n    source_note: B\n",
        encoding="utf-8",
    )
    with pytest.raises(CatalogError, match="duplicate"):
        load_catalog([dup_dir], include_bundled=False, include_user=False, include_env=False)

    # find_combos must resolve aliases stored inside combo motor_id / propeller_id
    alias_file = tmp_path / "alias_combo.yaml"
    alias_file.write_text(
        "format: spectra-flight-catalog\nversion: 1\nentries:\n"
        "  - id: m_canon\n    category: motor\n    brand: A\n    model: M\n"
        "    aliases: ['m_alias']\n    kv_rpm_v: 500\n    max_current_a: 20\n"
        "    mass_g: 50\n    source_note: A\n"
        "  - id: p_canon\n    category: propeller\n    brand: A\n    model: P\n"
        "    aliases: ['p_alias']\n    diameter_in: 10\n    pitch_in: 4.5\n"
        "    blades: 2\n    source_note: A\n"
        "  - id: c_alias\n    category: bench_combo\n    motor_id: m_alias\n"
        "    propeller_id: p_alias\n    voltage_v: 14.8\n    source_note: A\n"
        "    points:\n"
        "      - {throttle: 0.5, thrust_n: 4.0}\n"
        "      - {throttle: 1.0, thrust_n: 10.0}\n",
        encoding="utf-8",
    )
    cat = load_catalog([alias_file], include_bundled=False, include_user=False, include_env=False)
    assert len(cat.find_combos("m_canon", "p_canon")) == 1
