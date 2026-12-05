"""GUI tests for the PropulsionBuilderWidget, ImportPartDialog, and VehicleFileForm integration."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QPoint, QPointF, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtWidgets import QApplication

from spectra_flight.app.vehicle_form import VehicleFileForm
from spectra_flight.engine.vehicle_file import load_vehicle_file


def test_propulsion_builder_populates_preview_and_roundtrips_yaml(qtbot, tmp_path: Path):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.edits["mass_kg"].setText("3.0")
    form.edits["propulsion.rotor_count"].setText("4")
    form.builder.set_components(
        {
            "motor": "tmotor_mn3508_kv580",
            "esc": "holybro_tekko32_f4_45a",
            "propeller": "apc_15x5.5_mr",
            "battery_cells": 6,
        },
        None,
    )
    assert form.is_valid()
    sol = form.builder.solution()
    assert sol is not None
    assert sol.total_max_thrust_n is not None and sol.total_max_thrust_n > 30.0
    assert "N" in form.builder.preview_label.text()
    # Blank explicit fields show catalog-derived placeholder preview
    assert "0.381" in form.edits["propulsion.prop_diameter_m"].placeholderText()
    assert form.edits["propulsion.torque_to_thrust_m"].placeholderText() != "not given"

    out = tmp_path / "quad.yaml"
    assert form._write(out)
    loaded = load_vehicle_file(out)
    assert loaded.components is not None
    assert loaded.components.motor == "tmotor_mn3508_kv580"
    assert loaded.prop_diameter_m is not None

    form2 = VehicleFileForm(out)
    qtbot.addWidget(form2)
    assert form2.document()["propulsion"]["components"]["motor"] == "tmotor_mn3508_kv580"
    assert form2.note.text() == ""


def test_freeze_then_manual_edit_clears_derived_source(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.edits["propulsion.rotor_count"].setText("4")
    form.builder.set_components(
        {
            "motor": "tmotor_mn3508_kv580",
            "propeller": "apc_15x5.5_mr",
            "battery_cells": 6,
        },
        None,
    )
    form.freeze_derived_values()
    doc_frozen = form.document()
    assert "components" not in doc_frozen["propulsion"]
    assert doc_frozen["propulsion"]["derived_sources"]["torque_to_thrust_m"] == "catalog_derived"
    assert doc_frozen["propulsion"]["derived_sources"]["thrust_curve"] == "catalog_derived"
    assert len(doc_frozen["propulsion"]["thrust_curve"]) >= 5
    assert form.is_valid()

    # Hand-editing torque_to_thrust_m must clear its derived_sources entry
    edit = form.edits["propulsion.torque_to_thrust_m"]
    edit.setText("0.0175")
    edit.textEdited.emit("0.0175")
    doc_edited = form.document()
    assert "torque_to_thrust_m" not in doc_edited["propulsion"].get("derived_sources", {})
    # Unedited frozen fields keep their derived provenance
    assert doc_edited["propulsion"]["derived_sources"]["thrust_curve"] == "catalog_derived"

    # Deleting a row from a frozen thrust_curve must also clear its derived_sources entry
    form.curve.setCurrentCell(0, 0)
    form.remove_point.click()
    assert "thrust_curve" not in form.document()["propulsion"].get("derived_sources", {})


def test_pusher_only_selection_updates_preview_and_pusher_solution(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.type_combo.setCurrentIndex(form.type_combo.findData("fixed_wing"))
    form.builder.set_components(
        None,
        {"motor": "tmotor_at2820_kv1050", "propeller": "apc_11x7_e", "count": 1},
    )
    assert form.builder.pusher_solution() is not None
    assert "No catalog components selected." not in form.builder.preview_label.text()
    assert "Pusher" in form.builder.preview_label.text()


def test_pusher_section_visibility_and_roundtrip(qtbot, tmp_path: Path):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    assert not form.builder.pusher_box.isVisibleTo(form)
    idx = form.type_combo.findData("vtol")
    form.type_combo.setCurrentIndex(idx)
    assert form.builder.pusher_box.isVisibleTo(form)
    form.builder.set_components(
        {"motor": "tmotor_mn3508_kv580", "propeller": "tmotor_p15x5_cf", "battery_cells": 6},
        {"motor": "tmotor_at2820_kv1050", "propeller": "apc_11x7_e", "count": 1},
    )
    assert form.is_valid()
    out = tmp_path / "vtol.yaml"
    assert form._write(out)
    form2 = VehicleFileForm(out)
    qtbot.addWidget(form2)
    assert form2.document()["propulsion"]["pusher"]["motor"] == "tmotor_at2820_kv1050"
    assert form2.note.text() == ""


def test_bench_combo_quick_pick_populates_fields_and_hits_tier1(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.edits["mass_kg"].setText("1.6")
    form.edits["propulsion.rotor_count"].setText("4")

    assert form.builder.apply_bench_combo("combo_holybro_2216_kv920_1045_4s")
    comp = form.builder.components_dict()
    assert comp["motor"] == "holybro_2216_kv920"
    assert comp["propeller"] == "holybro_1045"
    assert comp["esc"] == "holybro_blheli_s_20a"
    assert comp["battery_cells"] == 4
    sol = form.builder.solution()
    assert sol is not None and sol.tier == "catalog_bench"
    assert "Bench" in form.builder.tier_badge.text()
    assert "N" in form.builder.kpi_thrust.text()


def test_bench_combo_47v_12s_sets_exact_voltage_and_clears_mismatched_battery(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    batt_4s = next(b for b in form.builder._catalog.list(category="battery") if b.cells_s == 4)
    form.builder.set_components({"battery": batt_4s.id}, None)

    assert form.builder.apply_bench_combo("combo_tmotor_u8_ii_kv100_g28x9.2_12s")
    comp = form.builder.components_dict()
    assert "battery" not in comp
    assert "battery_cells" not in comp
    assert comp["voltage_v"] == 47.0
    sol = form.builder.solution()
    assert sol is not None and sol.tier == "catalog_bench"
    assert not any("13S" in w for w in sol.warnings)


def test_pusher_combo_apply_does_not_overwrite_main_lift_rotors(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.type_combo.setCurrentIndex(form.type_combo.findData("vtol"))
    form.builder.set_components(
        {"motor": "tmotor_mn3508_kv580", "propeller": "tmotor_p15x5_cf", "battery_cells": 6},
        None,
    )

    assert form.builder.apply_bench_combo("combo_tmotor_at2820_1050_apc_11x7_4s", target="pusher")
    assert form.builder.components_dict()["motor"] == "tmotor_mn3508_kv580"
    assert form.builder.components_dict()["battery_cells"] == 6
    assert form.builder.pusher_dict()["motor"] == "tmotor_at2820_kv1050"
    assert form.builder.pusher_dict()["propeller"] == "apc_11x7_e"


def test_fixed_wing_pusher_combo_shows_pusher_kpis_not_partial_specs(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.type_combo.setCurrentIndex(form.type_combo.findData("fixed_wing"))

    assert form.builder.apply_bench_combo("combo_tmotor_at2820_1050_apc_11x7_4s", target="pusher")
    assert "Bench" in form.builder.tier_badge.text()
    assert "N" in form.builder.kpi_thrust.text()
    assert "Partial specs" not in form.builder.preview_label.text()
    assert "Pusher" in form.builder.preview_label.text()


def test_combo_picker_uses_clean_placeholder_and_resyncs_on_index_zero(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    assert form.builder.combo_picker.itemText(0) == ""
    assert form.builder.combo_picker.lineEdit().placeholderText() != ""

    assert form.builder.apply_bench_combo("combo_holybro_2216_kv920_1045_4s")
    assert form.builder.combo_picker.currentData() == "combo_holybro_2216_kv920_1045_4s"
    # Activating index 0 must not leave combo_picker desynced from active bench combo
    form.builder._on_combo_picked(0)
    assert form.builder.combo_picker.currentData() == "combo_holybro_2216_kv920_1045_4s"


def test_wheel_event_does_not_scroll_pick_catalog_combos(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.show()

    for combo in (
        form.type_combo,
        form.builder.combo_picker,
        form.builder.motor_combo,
        form.builder.esc_combo,
        form.builder.prop_combo,
        form.builder.batt_combo,
        form.builder.pusher_motor,
        form.builder.pusher_esc,
        form.builder.pusher_prop,
    ):
        before = combo.currentIndex()
        combo.setFocus()
        ev = QWheelEvent(
            QPointF(10.0, 10.0),
            QPointF(10.0, 10.0),
            QPoint(0, 0),
            QPoint(0, -120),
            Qt.MouseButton.NoButton,
            Qt.KeyboardModifier.NoModifier,
            Qt.ScrollPhase.NoScrollPhase,
            False,
        )
        QApplication.sendEvent(combo, ev)
        assert combo.currentIndex() == before
        assert not ev.isAccepted()
