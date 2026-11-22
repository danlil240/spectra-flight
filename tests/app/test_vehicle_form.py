from __future__ import annotations

from dataclasses import replace

import pytest
import yaml
from PySide6.QtWidgets import QMessageBox

from spectra_flight.app import vehicle_form as form_module
from spectra_flight.app.vehicle_form import (
    LogMassDialog,
    VehicleFileForm,
    dump_vehicle_file,
    has_comments,
)
from spectra_flight.engine.vehicle_file import load_vehicle_file

FULL = """\
vehicle: quad_x500
type: multicopter
mass_kg: 2.1              # take-off mass with battery
reference_area_m2:
  front: 0.045
  side: 0.05
  top: 0.11
propulsion:
  rotor_count: 4
  prop_diameter_m: 0.254
  thrust_curve:
    - {throttle: 0.2, thrust_n: 2.1}
    - {throttle: 1.0, thrust_n: 16.8}
wing:
  area_m2: 0.42
  span_m: 1.8
"""


MODEL = """vehicle: quad_x500
type: multicopter
mass_kg: 2.1
inertia_kg_m2: {xx: 0.021, yy: 0.022, zz: 0.04}
propulsion:
  rotor_count: 4
  rotor_positions_m: [[0.175, 0.175], [-0.175, -0.175], [0.175, -0.175], [-0.175, 0.175]]
  torque_to_thrust_m: 0.016
"""


@pytest.fixture
def form(qtbot):
    f = VehicleFileForm()
    qtbot.addWidget(f)
    return f


@pytest.fixture
def save_to(monkeypatch):
    def choose(path):
        monkeypatch.setattr(
            form_module.QFileDialog, "getSaveFileName",
            staticmethod(lambda *a, **k: (str(path), "")),
        )

    return choose


def answer(monkeypatch, button):
    asked = []

    def question(*args, **kwargs):
        asked.append(args[2])
        return button

    monkeypatch.setattr(form_module.QMessageBox, "question", staticmethod(question))
    return asked


def test_an_empty_form_is_a_valid_empty_file(form):
    assert form.document() == {} and form.is_valid()
    assert form.save_button.isEnabled()
    assert "new file" in form.windowTitle()


def test_every_field_shows_its_unit(form):
    from PySide6.QtWidgets import QFormLayout

    labels = []
    for layout in form.findChildren(QFormLayout):
        for row in range(layout.rowCount()):
            item = layout.itemAt(row, QFormLayout.ItemRole.LabelRole)
            if item is not None and item.widget() is not None:
                labels.append(item.widget().text())
    assert "Take-off mass [kg]" in labels
    assert "Front area [m²]" in labels and "Propeller diameter [m]" in labels
    assert "Wing span [m]" in labels
    assert form.curve.horizontalHeaderItem(1).text() == "Thrust [N]"


def test_a_file_loads_into_the_form_and_saves_back_the_same(form, tmp_path, save_to):
    source = tmp_path / "quad.yaml"
    source.write_text(FULL.replace("  # take-off mass with battery", ""))
    assert form.load(source)
    assert form.edits["mass_kg"].text() == "2.1"
    assert form.edits["propulsion.rotor_count"].text() == "4"
    assert form.type_combo.currentData() == "multicopter"
    assert form.curve.rowCount() == 2 and form.is_valid()
    assert not form.isWindowModified() and "quad.yaml" in form.windowTitle()
    copy = tmp_path / "copy.yaml"
    save_to(copy)
    with_signal = []
    form.saved.connect(with_signal.append)
    assert form.save_as()
    assert with_signal == [copy] and form.path == copy
    assert load_vehicle_file(copy) == load_vehicle_file(source).__class__(
        **{**load_vehicle_file(source).__dict__, "source": str(copy)}
    )


def test_fields_are_checked_as_they_are_typed(form):
    form.edits["mass_kg"].setText("-2")
    problems = form.problems()
    assert "mass_kg must be above 0" in problems["mass_kg"]
    assert form.edits["mass_kg"].styleSheet() and not form.save_button.isEnabled()
    assert "mass_kg" in form.problem.text()
    assert form.edits["mass_kg"].toolTip() == problems["mass_kg"]
    form.edits["propulsion.rotor_count"].setText("4.5")
    assert "whole number" in form.problems()["propulsion.rotor_count"]
    form.edits["wing.span_m"].setText("wide")
    assert "must be a number" in form.problems()["wing.span_m"]
    # several fields are wrong at once, and each says so
    assert {"mass_kg", "propulsion.rotor_count", "wing.span_m"} <= set(form.problems())
    form.edits["mass_kg"].setText("2.1")
    form.edits["propulsion.rotor_count"].setText("4")
    form.edits["wing.span_m"].setText("")
    assert form.is_valid() and form.save_button.isEnabled()
    assert form.edits["mass_kg"].styleSheet() == ""


def test_the_thrust_curve_is_checked_by_the_engines_rules(form):
    form.add_curve_point("0.5", "7.4")
    form.add_curve_point("0.2", "2.1")
    assert "rise" in form.problems()["thrust_curve"]
    form.curve.item(1, 0).setText("1.5")
    assert "from 0 to 1" in form.problems()["thrust_curve"]
    form.curve.item(1, 0).setText("1.0")
    form.curve.item(1, 1).setText("")
    assert "needs thrust_n" in form.problems()["thrust_curve"]
    form.curve.item(1, 1).setText("16.8")
    assert form.is_valid()
    assert form.document()["propulsion"]["thrust_curve"] == [
        {"throttle": 0.5, "thrust_n": 7.4}, {"throttle": 1.0, "thrust_n": 16.8}
    ]
    form.add_curve_point()  # an empty row is not a point yet
    assert form.is_valid() and len(form.document()["propulsion"]["thrust_curve"]) == 2
    form.curve.setCurrentCell(0, 0)
    form.remove_point.click()
    assert form.curve.rowCount() == 2


def test_the_model_fields_are_in_the_form(form):
    from PySide6.QtWidgets import QFormLayout

    labels = []
    for layout in form.findChildren(QFormLayout):
        for row in range(layout.rowCount()):
            item = layout.itemAt(row, QFormLayout.ItemRole.LabelRole)
            if item is not None and item.widget() is not None:
                labels.append(item.widget().text())
    for label in (
        "Torque per thrust [m]", "Inertia xx [kg·m²]", "Inertia yy [kg·m²]", "Inertia zz [kg·m²]"
    ):
        assert label in labels
    assert [form.positions.horizontalHeaderItem(c).text() for c in (0, 1)] == ["x [m]", "y [m]"]


def test_each_field_has_one_edit_in_its_own_group(form):
    from PySide6.QtWidgets import QGroupBox, QLineEdit

    owner = {
        "inertia_kg_m2": "Inertia", "propulsion": "Propulsion", "wing": "Wing",
        "reference_area_m2": "Reference areas",
    }
    for key, edit in form.edits.items():
        assert len(form.findChildren(QLineEdit, key)) == 1
        group = edit.parentWidget()
        while group is not None and not isinstance(group, QGroupBox):
            group = group.parentWidget()
        head = key.partition(".")[0]
        assert group.title() == owner.get(head, "Vehicle"), key


def test_rotor_positions_round_trip(form, tmp_path, save_to):
    source = tmp_path / "model.yaml"
    source.write_text(MODEL)
    assert form.load(source)
    assert form.positions.rowCount() == 4 and form.is_valid()
    assert form.edits["inertia_kg_m2.zz"].text() == "0.04"
    assert form.edits["propulsion.torque_to_thrust_m"].text() == "0.016"
    copy = tmp_path / "copy.yaml"
    save_to(copy)
    assert form.save_as()
    expected = load_vehicle_file(source)
    assert load_vehicle_file(copy) == replace(expected, source=str(copy))
    assert load_vehicle_file(copy).rotor_positions_m[1] == (-0.175, -0.175)


def test_a_positions_count_that_differs_from_rotors_is_marked(form, tmp_path):
    source = tmp_path / "model.yaml"
    source.write_text(MODEL)
    form.load(source)
    form.positions.removeRow(3)
    form._changed()
    problems = form.problems()
    assert "rotor_positions" in problems and "rotor_positions_m" in problems["rotor_positions"]
    assert not form.save_button.isEnabled()
    form.add_position("-0.175", "0.175")
    assert form.is_valid() and form.save_button.isEnabled()


def test_a_position_that_is_not_a_number_is_marked(form):
    form.add_position("0.1", "a")
    assert "rotor_positions_m" in form.problems()["rotor_positions"]
    assert form.positions.styleSheet()
    form.positions.item(0, 1).setText("-0.2")
    assert form.is_valid() and form.document()["propulsion"]["rotor_positions_m"] == [[0.1, -0.2]]


def test_a_new_file_asks_where_to_save(form, tmp_path, save_to):
    target = tmp_path / "new.yaml"
    save_to(target)
    form.edits["mass_kg"].setText("1.5")
    form.type_combo.setCurrentIndex(form.type_combo.findData("multicopter"))
    assert form.isWindowModified()
    assert form.save()
    assert yaml.safe_load(target.read_text()) == {"type": "multicopter", "mass_kg": 1.5}
    assert form.path == target and not form.isWindowModified()


def test_nothing_is_saved_while_a_field_is_wrong(form, tmp_path):
    form.path = tmp_path / "quad.yaml"
    form.edits["mass_kg"].setText("0")
    assert not form.save()
    assert not form.path.exists()


def test_overwriting_a_file_with_comments_asks_first(form, tmp_path, monkeypatch):
    path = tmp_path / "quad.yaml"
    path.write_text(FULL)
    form.load(path)
    form.edits["mass_kg"].setText("2.3")
    asked = answer(monkeypatch, QMessageBox.StandardButton.No)
    assert not form.save()
    assert len(asked) == 1 and "comments" in asked[0]
    assert path.read_text() == FULL  # untouched
    asked = answer(monkeypatch, QMessageBox.StandardButton.Yes)
    assert form.save()
    assert load_vehicle_file(path).mass_kg == 2.3 and not has_comments(path.read_text())
    form.edits["mass_kg"].setText("2.4")
    assert form.save() and len(asked) == 1  # asked once: the comments are gone now


def test_a_file_the_engine_refuses_is_shown_with_its_problem(form, tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text("mass_kg: -1\nballast: 3\npropulsion: {rotor_count: 4, blades: 2}\n")
    assert form.load(path)
    assert "mass_kg" in form.problems()
    assert "ballast" in form.note.text() and "propulsion.blades" in form.note.text()
    form.edits["mass_kg"].setText("1")
    assert form.is_valid()  # the unknown keys are dropped on save, which the note says


def test_a_file_that_is_not_a_mapping_is_not_loaded(form, tmp_path, monkeypatch):
    warned = []
    monkeypatch.setattr(
        form_module.QMessageBox, "warning", staticmethod(lambda *a, **k: warned.append(a[2]))
    )
    path = tmp_path / "list.yaml"
    path.write_text("- 1\n- 2\n")
    assert not form.load(path)
    path.write_text("mass_kg: [unclosed\n")
    assert not form.load(path)
    assert len(warned) == 2 and form.path is None


def test_has_comments():
    assert has_comments("# header\nmass_kg: 2\n")
    assert has_comments("mass_kg: 2  # kg\n")
    assert not has_comments("vehicle: quad#1\nmass_kg: 2\n")


def test_the_dump_keeps_the_documented_order():
    text = dump_vehicle_file({"wing": {"span_m": 1.0}, "mass_kg": 2.0, "vehicle": "q"})
    assert [line.split(":")[0] for line in text.splitlines() if not line.startswith(" ")] == [
        "vehicle", "mass_kg", "wing"
    ]


def test_the_log_mass_dialog(qtbot):
    dialog = LogMassDialog("a.ulg", None, 2.1)
    qtbot.addWidget(dialog)
    assert dialog.mass() is None and not dialog.spin.isEnabled()
    assert dialog.spin.value() == 2.1  # starts from the file's mass
    dialog.override.setChecked(True)
    dialog.spin.setValue(2.45)
    assert dialog.mass() == 2.45
    again = LogMassDialog("a.ulg", 2.45, None)
    qtbot.addWidget(again)
    assert again.override.isChecked() and again.mass() == 2.45
