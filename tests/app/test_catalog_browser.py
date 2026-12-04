"""Unit and GUI tests for catalog formatting, compatibility helpers, and CatalogBrowserDialog."""

from __future__ import annotations

from PySide6.QtCore import Qt, qInstallMessageHandler

from spectra_flight.app import theme
from spectra_flight.app.catalog_browser import (
    CatalogBrowserDialog,
    evaluate_compatibility,
    format_combo_choice,
    format_entry_choice,
    resolve_combo_power,
)
from spectra_flight.engine.catalog import load_catalog


def test_format_entry_choice_includes_specs_and_id():
    cat = load_catalog()
    m_txt = format_entry_choice(cat.require("tmotor_mn3508_kv580"))
    assert "580 KV" in m_txt and "82g" in m_txt and m_txt.endswith("[tmotor_mn3508_kv580]")

    p_txt = format_entry_choice(cat.require("apc_15x5.5_mr"))
    assert "15" in p_txt and "5.5" in p_txt and p_txt.endswith("[apc_15x5.5_mr]")

    c_txt = format_combo_choice(cat, cat.require("combo_holybro_2216_kv920_1045_4s"))
    assert "14.8V" in c_txt and "12.3 N" in c_txt
    assert c_txt.endswith("[combo_holybro_2216_kv920_1045_4s]")


def test_resolve_combo_power_handles_nominal_non_nominal_and_battery_mismatch():
    cat = load_catalog()
    combo_4s = cat.require("combo_holybro_2216_kv920_1045_4s")  # 14.8V
    combo_12s_47v = cat.require("combo_tmotor_u8_ii_kv100_g28x9.2_12s")  # 47.0V (non-nominal)

    # Nominal 14.8V with no battery -> 4S cells
    r1 = resolve_combo_power(cat, combo_4s, None)
    assert r1 == {"keep_battery": False, "battery_cells": 4, "voltage_v": None}

    # Non-nominal 47.0V must NOT become 13S; sets exact voltage_v=47.0
    r2 = resolve_combo_power(cat, combo_12s_47v, None)
    assert r2 == {"keep_battery": False, "battery_cells": None, "voltage_v": 47.0}

    # Existing compatible 4S battery is kept
    batt_4s = next(b for b in cat.list(category="battery") if b.cells_s == 4)
    r3 = resolve_combo_power(cat, combo_4s, batt_4s.id)
    assert r3["keep_battery"] is True

    # Existing incompatible 4S battery is cleared when picking 12S combo
    r4 = resolve_combo_power(cat, combo_12s_47v, batt_4s.id)
    assert r4["keep_battery"] is False and r4["voltage_v"] == 47.0


def test_propeller_compatibility_works_for_benchless_motors_and_pins_bench():
    cat = load_catalog()
    # Find a motor with zero bench combos
    bench_motors = {c.motor_id for c in cat.list(category="bench_combo")}
    benchless = next(m for m in cat.list(category="motor") if m.id not in bench_motors)
    cache: dict = {}
    ok_props = [
        p
        for p in cat.list(category="propeller")
        if evaluate_compatibility(
            cat,
            p,
            cells=benchless.cells_min or 4,
            voltage_v=None,
            motor_id=benchless.id,
            esc_id=None,
            prop_id=None,
            solver_cache=cache,
        )[0]
    ]
    assert len(ok_props) > 0  # never empty for bench-less motors

    # Motor with bench combo gets ★ Bench badge on its matched prop
    ok, badge = evaluate_compatibility(
        cat,
        cat.require("holybro_1045"),
        cells=4,
        voltage_v=14.8,
        motor_id="holybro_2216_kv920",
        esc_id=None,
        prop_id=None,
        solver_cache={},
    )
    assert ok is True and "Bench" in badge


def test_catalog_browser_search_filter_sort_pusher_and_zero_qss_warnings(qtbot):
    warnings: list[str] = []

    def handler(_mode, _ctx, message: str) -> None:
        if "Could not parse stylesheet" in message:
            warnings.append(message)

    cat = load_catalog()
    prev = qInstallMessageHandler(handler)
    try:
        theme.apply_theme(force=True)
        dlg = CatalogBrowserDialog(
            cat,
            initial_category="motor",
            current_cells=6,
        )
        qtbot.addWidget(dlg)
        dlg.show()
        dlg.grab()

        assert list(dlg.tables.keys()) == ["bench_combo", "motor", "esc", "propeller", "battery"]
        motor_table = dlg.tables["motor"]
        total_motors = motor_table.rowCount()
        assert total_motors == len(cat.list(category="motor"))

        # Multi-token search narrows rows
        dlg.search_edit.setText("tmotor 580")
        assert motor_table.rowCount() == 1
        dlg.search_edit.setText("")

        # Numeric sort by KV ascending puts lowest KV first (not lexicographic "100" > "1050")
        motor_table.sortItems(1, Qt.SortOrder.AscendingOrder)
        first_kv = float(motor_table.item(0, 1).data(Qt.ItemDataRole.UserRole))
        last_kv = float(
            motor_table.item(motor_table.rowCount() - 1, 1).data(Qt.ItemDataRole.UserRole)
        )
        assert first_kv <= last_kv

        # Selecting row + clicking Select populates selected_category & selected_entry
        motor_table.selectRow(0)
        dlg._accept_current()
        assert dlg.selected_category == "motor" and dlg.selected_entry is not None

        # Pusher target hides Batteries tab and updates title
        pusher_dlg = CatalogBrowserDialog(cat, initial_category="propeller", target="pusher")
        qtbot.addWidget(pusher_dlg)
        assert "Pusher" in pusher_dlg.windowTitle()
        assert "battery" not in pusher_dlg.tables
    finally:
        qInstallMessageHandler(prev)
    assert warnings == []


def test_propeller_tab_pins_bench_match_to_row_zero(qtbot):
    cat = load_catalog()
    for motor_id, expected_prop_id in (
        ("kde_2315xf_885", "apc_10x4.5_mr"),
        ("holybro_2216_kv920", "holybro_1045"),
    ):
        dlg = CatalogBrowserDialog(
            cat,
            initial_category="propeller",
            current_motor=motor_id,
            current_cells=4,
        )
        qtbot.addWidget(dlg)
        prop_table = dlg.tables["propeller"]
        assert prop_table.rowCount() > 1
        assert prop_table.item(0, 0).text() == cat.require(expected_prop_id).label
        assert "Bench" in prop_table.item(0, 6).text()


def test_bench_badges_respect_selected_prop_and_active_voltage(qtbot):
    cat = load_catalog()
    # Selecting holybro_1045 must not badge unrelated bench motors (e.g. tmotor_mn3508_kv580)
    dlg = CatalogBrowserDialog(
        cat,
        initial_category="motor",
        current_prop="holybro_1045",
    )
    qtbot.addWidget(dlg)
    motor_table = dlg.tables["motor"]
    badges = {
        motor_table.item(r, 0).text(): motor_table.item(r, 6).text()
        for r in range(motor_table.rowCount())
    }
    assert "Bench" in badges[cat.require("holybro_2216_kv920").label]
    assert "Bench" not in badges[cat.require("tmotor_mn3508_kv580").label]

    # 4S bench prop must NOT show ★ Bench when active voltage is 47.0V (overload)
    ok, badge = evaluate_compatibility(
        cat,
        cat.require("tmotor_p13x4.4_cf"),
        cells=None,
        voltage_v=47.0,
        motor_id="tmotor_mn3508_kv580",
        esc_id=None,
        prop_id=None,
        solver_cache={},
    )
    assert ok is False and "Bench" not in badge


def test_non_nominal_voltage_filters_incompatible_motors_and_escs():
    cat = load_catalog()
    ok_4s_m, badge_4s_m = evaluate_compatibility(
        cat,
        cat.require("holybro_2216_kv920"),
        cells=None,
        voltage_v=47.0,
        motor_id=None,
        esc_id=None,
        prop_id=None,
        solver_cache={},
    )
    assert ok_4s_m is False and "Range" in badge_4s_m

    ok_12s_m, _ = evaluate_compatibility(
        cat,
        cat.require("tmotor_u8_ii_kv100"),
        cells=None,
        voltage_v=47.0,
        motor_id=None,
        esc_id=None,
        prop_id=None,
        solver_cache={},
    )
    assert ok_12s_m is True

    ok_4s_e, badge_4s_e = evaluate_compatibility(
        cat,
        cat.require("holybro_blheli_s_20a"),
        cells=None,
        voltage_v=47.0,
        motor_id=None,
        esc_id=None,
        prop_id=None,
        solver_cache={},
    )
    assert ok_4s_e is False and "Range" in badge_4s_e

    ok_12s_e, _ = evaluate_compatibility(
        cat,
        cat.require("tmotor_flame_60a_hv"),
        cells=None,
        voltage_v=47.0,
        motor_id=None,
        esc_id=None,
        prop_id=None,
        solver_cache={},
    )
    assert ok_12s_e is True
