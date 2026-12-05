"""The vehicle data file form, and the take-off mass for one log.

The form shows every field of the vehicle file with its unit and checks each one as it is
typed. The rules are the engine's own: every field is checked by parsing a vehicle file that
holds only that field, so the form and `--vehicle` can never disagree. Saving writes YAML.
Comments in a hand-written file are not kept, and the form says so before overwriting one.
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml
from PySide6.QtCore import Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import theme
from spectra_flight.app.propulsion_builder import NoWheelComboBox, PropulsionBuilderWidget
from spectra_flight.engine.catalog import PropulsionSolution
from spectra_flight.engine.vehicle import VEHICLE_CLASSES
from spectra_flight.engine.vehicle_file import VehicleFileError, parse_vehicle_file

_BAD = f"border: 1px solid {theme.STATUS_FAIL};"
_YAML_FILTER = "Vehicle files (*.yaml *.yml);;All files (*)"


@dataclass(frozen=True)
class _Field:
    key: str  # the place in the file: "mass_kg", "propulsion.rotor_count"
    label: str
    unit: str
    hint: str
    placeholder: str = "not given"


_FIELDS = (
    _Field(
        "vehicle",
        "Vehicle name",
        "",
        "Names the vehicle; a check file can name it too.",
        "e.g. quad_x500",
    ),
    _Field(
        "mass_kg",
        "Take-off mass",
        "kg",
        "With the battery. Gives drag area and force.",
        "e.g. 2.1",
    ),
    _Field(
        "reference_area_m2.front",
        "Front area",
        "m²",
        "Seen from ahead; gives Cd along x.",
        "e.g. 0.045",
    ),
    _Field(
        "reference_area_m2.side",
        "Side area",
        "m²",
        "Seen from the side; gives Cd along y.",
        "e.g. 0.05",
    ),
    _Field(
        "reference_area_m2.top",
        "Top area",
        "m²",
        "Seen from above; for vertical drag.",
        "e.g. 0.11",
    ),
    _Field("propulsion.rotor_count", "Rotors", "", "A whole number.", "e.g. 4"),
    _Field(
        "propulsion.prop_diameter_m", "Propeller diameter", "m",
        "Keeps drag samples above two diameters, out of ground effect.",
    ),
    _Field("wing.area_m2", "Wing area", "m²", "Fixed-wing and VTOL only.", "e.g. 0.42"),
    _Field("wing.span_m", "Wing span", "m", "Fixed-wing and VTOL only.", "e.g. 1.8"),
    _Field(
        "propulsion.torque_to_thrust_m", "Torque per thrust", "m",
        "Rotor torque divided by its thrust; gives the yaw model.",
    ),
    _Field(
        "inertia_kg_m2.xx",
        "Inertia xx",
        "kg·m²",
        "About the forward axis, at the CoM.",
        "e.g. 0.021",
    ),
    _Field(
        "inertia_kg_m2.yy",
        "Inertia yy",
        "kg·m²",
        "About the right axis, at the CoM.",
        "e.g. 0.022",
    ),
    _Field(
        "inertia_kg_m2.zz",
        "Inertia zz",
        "kg·m²",
        "About the down axis, at the CoM.",
        "e.g. 0.040",
    ),
)
_ORDER = (
    "vehicle",
    "type",
    "mass_kg",
    "catalog_files",
    "inertia_kg_m2",
    "reference_area_m2",
    "propulsion",
    "wing",
)
_KNOWN = {
    "": set(_ORDER),
    "inertia_kg_m2": {"xx", "yy", "zz"},
    "reference_area_m2": {"front", "side", "top"},
    "propulsion": {
        "rotor_count",
        "prop_diameter_m",
        "thrust_curve",
        "rotor_positions_m",
        "torque_to_thrust_m",
        "components",
        "pusher",
        "derived_sources",
    },
    "wing": {"area_m2", "span_m"},
}


def _value(text: str, key: str) -> Any:
    """What the text means in the file: a number when it reads as one, else the text itself
    (the engine then says what is wrong with it). The name is always text."""
    text = text.strip()
    if key == "vehicle":
        return text
    for kind in (int, float):
        try:
            return kind(text)
        except ValueError:
            pass
    return text


def _shown(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, float):
        return repr(value)
    return str(value)


def _set(doc: dict, key: str, value: Any) -> None:
    head, _, leaf = key.rpartition(".")
    (doc.setdefault(head, {}) if head else doc)[leaf] = value


def _get(doc: dict, key: str) -> Any:
    head, _, leaf = key.rpartition(".")
    part = doc.get(head) if head else doc
    return part.get(leaf) if isinstance(part, dict) else None


def _engine_problem(doc: dict, *, base_dir: Path | None = None) -> str | None:
    """The engine's objection to `doc`, without the file name it would start with; None."""
    try:
        parse_vehicle_file(yaml.safe_dump(doc, sort_keys=False), "-", base_dir=base_dir)
    except VehicleFileError as exc:
        return str(exc).removeprefix("-: ").removeprefix("-, ")
    return None


def dump_vehicle_file(doc: dict) -> str:
    """The YAML text of a vehicle file, its keys in the documented order."""
    ordered = {key: doc[key] for key in _ORDER if key in doc}
    return yaml.safe_dump(ordered, sort_keys=False, allow_unicode=True)


def has_comments(text: str) -> bool:
    """Whether a YAML text has a comment the form would not keep (a `#` at a line's start or
    after a space; a `#` inside quoted text can give a false yes, which only costs a question)."""
    return re.search(r"(^|\s)#", text, flags=re.MULTILINE) is not None


class VehicleFileForm(QDialog):
    """Edit a vehicle data file. `saved(Path)` fires after every save.

    `path` is the file being edited, None for a new one. `problems()` maps a field's key (or
    "thrust_curve", "rotor_positions", or "" for the file as a whole) to what is wrong with it.
    """

    saved = QtSignal(object)  # Path

    def __init__(self, path: str | Path | None = None, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.path: Path | None = None
        self._confirmed: Path | None = None  # the file whose comments may be dropped
        self._loading = False
        self._catalog_files: list[str] = []
        self._derived_sources: dict[str, str] = {}
        self.edits: dict[str, QLineEdit] = {}
        self.resize(700, 760)

        outer = QVBoxLayout(self)
        intro_box = QFrame()
        intro_box.setStyleSheet(
            f"QFrame {{ background-color: {theme.BG_SURFACE_ALT}; "
            f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 6px; }}"
        )
        intro_lay = QVBoxLayout(intro_box)
        intro_lay.setContentsMargins(10, 8, 10, 8)
        intro = QLabel(
            "Physical data the PX4 log does not hold. Every field is optional — fill only what "
            "your analysis needs; blank fields are skipped gracefully and noted in results."
        )
        intro.setWordWrap(True)
        intro.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 12px; border: none;")
        intro_lay.addWidget(intro)
        outer.addWidget(intro_box)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        body = QWidget()
        layout = QVBoxLayout(body)
        layout.setContentsMargins(0, 0, 6, 0)
        scroll.setWidget(body)
        outer.addWidget(scroll, 1)

        general = QGroupBox("Vehicle")
        gen_lay = QVBoxLayout(general)
        gen_lay.addWidget(
            self._section_hint(
                "Identifies the airframe and sets take-off mass (with battery) for drag force, "
                "hover TWR, and model scaling."
            )
        )
        form = QFormLayout()
        self._add_fields(form, "vehicle")
        self.type_combo = NoWheelComboBox()
        self.type_combo.addItem("(not given)", None)
        for kind in VEHICLE_CLASSES:
            if kind != "unknown":
                self.type_combo.addItem(kind.replace("_", "-"), kind)
        self.type_combo.currentIndexChanged.connect(self._changed)
        form.addRow("Type", self.type_combo)
        self._add_fields(form, "mass_kg")
        gen_lay.addLayout(form)
        layout.addWidget(general)

        propulsion = QGroupBox("Propulsion")
        prop_layout = QVBoxLayout(propulsion)
        prop_layout.addWidget(
            self._section_hint(
                "Pick COTS hardware below to auto-derive diameter, thrust curve, and yaw "
                "torque-per-thrust (κ), or enter bench measurements manually."
            )
        )
        self.builder = PropulsionBuilderWidget()
        self.builder.changed.connect(self._changed)
        self.builder.freeze_requested.connect(self.freeze_derived_values)
        prop_layout.addWidget(self.builder)

        form = QFormLayout()
        prop_layout.addLayout(form)
        self._add_fields(form, "propulsion.rotor_count", "propulsion.prop_diameter_m")
        self.curve = QTableWidget(0, 2)
        self.curve.setHorizontalHeaderLabels(["Throttle [0 to 1]", "Thrust [N]"])
        self.curve.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.curve.verticalHeader().setVisible(False)
        self.curve.setMinimumHeight(110)
        self.curve.setToolTip("Optional: from a bench test or the maker's table.")
        self.curve.itemChanged.connect(self._on_curve_edited)
        add = QPushButton("Add point")
        add.clicked.connect(lambda: self.add_curve_point())
        self.remove_point = QPushButton("Remove point")
        self.remove_point.clicked.connect(self._remove_curve_point)
        buttons = QHBoxLayout()
        buttons.addWidget(add)
        buttons.addWidget(self.remove_point)
        buttons.addStretch(1)
        curve_box = QVBoxLayout()
        curve_box.addWidget(self.curve)
        curve_box.addLayout(buttons)
        form.addRow("Thrust curve", curve_box)
        self._add_fields(form, "propulsion.torque_to_thrust_m")
        self.positions = QTableWidget(0, 2)
        self.positions.setHorizontalHeaderLabels(["x [m]", "y [m]"])
        self.positions.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.positions.setMinimumHeight(110)
        self.positions.setToolTip(
            "One row per rotor, in PX4's rotor order (CA_ROTORn): x forward, y right, "
            "from the centre of mass."
        )
        self.positions.itemChanged.connect(self._changed)
        add_rotor = QPushButton("Add rotor")
        add_rotor.clicked.connect(lambda: self.add_position())
        self.remove_rotor = QPushButton("Remove rotor")
        self.remove_rotor.clicked.connect(self._remove_position)
        rotor_buttons = QHBoxLayout()
        rotor_buttons.addWidget(add_rotor)
        rotor_buttons.addWidget(self.remove_rotor)
        rotor_buttons.addStretch(1)
        positions_box = QVBoxLayout()
        positions_box.addWidget(
            self._section_hint(
                "PX4 FRD body frame from CoM (CA_ROTORn order): +x forward, +y right."
            )
        )
        positions_box.addWidget(self.positions)
        positions_box.addLayout(rotor_buttons)
        form.addRow("Rotor positions", positions_box)
        layout.addWidget(propulsion)

        areas = QGroupBox("Reference areas")
        areas_lay = QVBoxLayout(areas)
        areas_lay.addWidget(
            self._section_hint(
                "Projected body cross-sections used to convert drag force into drag "
                "coefficients (Cd)."
            )
        )
        form = QFormLayout()
        self._add_fields(
            form, "reference_area_m2.front", "reference_area_m2.side", "reference_area_m2.top"
        )
        areas_lay.addLayout(form)
        layout.addWidget(areas)

        inertia = QGroupBox("Inertia")
        inertia_lay = QVBoxLayout(inertia)
        inertia_lay.addWidget(
            self._section_hint(
                "Principal moments of inertia at the CoM — required for physical rate-loop "
                "model identification and simulator export."
            )
        )
        form = QFormLayout()
        self._add_fields(form, "inertia_kg_m2.xx", "inertia_kg_m2.yy", "inertia_kg_m2.zz")
        inertia_lay.addLayout(form)
        layout.addWidget(inertia)

        wing = QGroupBox("Wing")
        wing_lay = QVBoxLayout(wing)
        wing_lay.addWidget(
            self._section_hint(
                "Fixed-wing and VTOL aerodynamic reference geometry for lift/drag and cruise "
                "analysis."
            )
        )
        form = QFormLayout()
        self._add_fields(form, "wing.area_m2", "wing.span_m")
        wing_lay.addLayout(form)
        self.wing_box = wing
        layout.addWidget(wing)

        # Manual edits on frozen fields clear their catalog provenance so user values win
        self.edits["propulsion.prop_diameter_m"].textEdited.connect(
            lambda _t: self._clear_derived_source("prop_diameter_m")
        )
        self.edits["propulsion.torque_to_thrust_m"].textEdited.connect(
            lambda _t: self._clear_derived_source("torque_to_thrust_m")
        )

        self.problem = QLabel()
        self.problem.setWordWrap(True)
        self.problem.setStyleSheet(f"color: {theme.STATUS_FAIL_TEXT};")
        self.problem.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        outer.addWidget(self.problem)
        self.note = QLabel()
        self.note.setWordWrap(True)
        outer.addWidget(self.note)

        self.buttons = QDialogButtonBox()
        self.open_button = self.buttons.addButton("Open...", QDialogButtonBox.ButtonRole.ActionRole)
        self.save_button = self.buttons.addButton(QDialogButtonBox.StandardButton.Save)
        self.save_as_button = self.buttons.addButton(
            "Save as...", QDialogButtonBox.ButtonRole.ActionRole
        )
        self.buttons.addButton(QDialogButtonBox.StandardButton.Close)
        self.open_button.clicked.connect(self._choose_file)
        self.save_button.clicked.connect(self.save)
        self.save_as_button.clicked.connect(self.save_as)
        self.buttons.rejected.connect(self.reject)
        outer.addWidget(self.buttons)

        if path is not None:
            self.load(path)
        else:
            self._show_title()
            self._changed()

    @staticmethod
    def _section_hint(text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setWordWrap(True)
        lbl.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 11px;")
        return lbl

    def _add_fields(self, form: QFormLayout, *keys: str) -> None:
        for key in keys:
            self._add_edit(form, next(f for f in _FIELDS if f.key == key))

    def _add_edit(self, form: QFormLayout, spec: _Field) -> None:
        edit = QLineEdit()
        edit.setObjectName(spec.key)
        edit.setToolTip(spec.hint)
        edit.setPlaceholderText(spec.placeholder)
        edit.textChanged.connect(self._changed)
        self.edits[spec.key] = edit
        label = f"{spec.label} [{spec.unit}]" if spec.unit else spec.label
        form.addRow(label, edit)

    # ── The document ─────────────────────────────────────────────────────

    def _curve_rows(self) -> list[dict]:
        rows = []
        for row in range(self.curve.rowCount()):
            cells = [self.curve.item(row, col) for col in (0, 1)]
            texts = [c.text().strip() if c is not None else "" for c in cells]
            if not any(texts):
                continue  # an empty row is not a point yet
            rows.append(
                {
                    "throttle": _value(texts[0], "") if texts[0] else None,
                    "thrust_n": _value(texts[1], "") if texts[1] else None,
                }
            )
        return rows

    def _position_rows(self) -> list[list]:
        rows = []
        for row in range(self.positions.rowCount()):
            cells = [self.positions.item(row, col) for col in (0, 1)]
            texts = [c.text().strip() if c is not None else "" for c in cells]
            if not any(texts):
                continue  # an empty row is not a rotor yet
            rows.append([_value(t, "") if t else None for t in texts])
        return rows

    def _clear_derived_source(self, field_name: str) -> None:
        if not self._loading and field_name in self._derived_sources:
            self._derived_sources.pop(field_name, None)

    def _on_curve_edited(self, *_args) -> None:
        self._clear_derived_source("thrust_curve")
        self._changed()

    def freeze_derived_values(self, solution: PropulsionSolution | None = None) -> None:
        """Copy catalog-derived values into explicit fields, clear components, and retain
        honest catalog provenance in `propulsion.derived_sources`."""
        sol = solution if solution is not None else self.builder.solution()
        if sol is None:
            return
        self._loading = True
        try:
            if (
                not self.edits["propulsion.prop_diameter_m"].text().strip()
                and sol.prop_diameter_m is not None
            ):
                self.edits["propulsion.prop_diameter_m"].setText(
                    f"{sol.prop_diameter_m:.4f}".rstrip("0").rstrip(".")
                )
                self._derived_sources["prop_diameter_m"] = "catalog_derived"
            if (
                not self.edits["propulsion.torque_to_thrust_m"].text().strip()
                and sol.torque_to_thrust_m is not None
            ):
                self.edits["propulsion.torque_to_thrust_m"].setText(
                    f"{sol.torque_to_thrust_m:.5f}".rstrip("0").rstrip(".")
                )
                self._derived_sources["torque_to_thrust_m"] = (
                    sol.torque_to_thrust_source or "catalog_derived"
                )
            if not self._curve_rows() and sol.thrust_curve:
                self.curve.setRowCount(0)
                for u, thrust_n in sol.thrust_curve:
                    self.add_curve_point(f"{u:g}", f"{thrust_n:.4f}".rstrip("0").rstrip("."))
                self._derived_sources["thrust_curve"] = (
                    sol.thrust_curve_source or "catalog_derived"
                )
            # Clear components so the YAML becomes standalone while keeping pusher if present
            pusher = self.builder.pusher_dict()
            self.builder.set_components(None, pusher or None)
        finally:
            self._loading = False
        self._changed()

    def document(self) -> dict:
        """The vehicle file the form holds, as the mapping that will be written."""
        doc: dict = {}
        for key, edit in self.edits.items():
            if edit.text().strip():
                _set(doc, key, _value(edit.text(), key))
        kind = self.type_combo.currentData()
        if kind is not None:
            doc["type"] = kind
        if self._catalog_files:
            doc["catalog_files"] = list(self._catalog_files)
        comp = self.builder.components_dict()
        if comp:
            doc.setdefault("propulsion", {})["components"] = comp
        pusher = self.builder.pusher_dict()
        if pusher:
            doc.setdefault("propulsion", {})["pusher"] = pusher
        curve = self._curve_rows()
        if curve:
            doc.setdefault("propulsion", {})["thrust_curve"] = curve
        positions = self._position_rows()
        if positions:
            doc.setdefault("propulsion", {})["rotor_positions_m"] = positions
        # Keep derived_sources only for fields that actually hold an explicit value
        active_derived = {
            k: v
            for k, v in self._derived_sources.items()
            if (
                (k == "thrust_curve" and bool(curve))
                or (k != "thrust_curve" and bool(self.edits[f"propulsion.{k}"].text().strip()))
            )
        }
        if active_derived:
            doc.setdefault("propulsion", {})["derived_sources"] = active_derived
        return {key: doc[key] for key in _ORDER if key in doc}

    def problems(self) -> dict[str, str]:
        """What is wrong, by field; each field is checked alone by the engine's own rules."""
        found: dict[str, str] = {}
        doc = self.document()
        base_dir = self.path.parent if self.path is not None else None
        for key in self.edits:
            value = _get(doc, key)
            if value is None:
                continue
            single: dict = {}
            _set(single, key, value)
            problem = _engine_problem(single, base_dir=base_dir)
            if problem:
                found[key] = problem
        curve = _get(doc, "propulsion.thrust_curve")
        if curve:
            problem = _engine_problem({"propulsion": {"thrust_curve": curve}}, base_dir=base_dir)
            if problem:
                found["thrust_curve"] = problem
        positions = _get(doc, "propulsion.rotor_positions_m")
        if positions:
            problem = _engine_problem(
                {"propulsion": {"rotor_positions_m": positions}}, base_dir=base_dir
            )
            if problem:
                found["rotor_positions"] = problem
        if not found:
            problem = _engine_problem(doc, base_dir=base_dir)
            if problem:
                # the one whole-file rule that belongs to a field: positions against rotors
                found["rotor_positions" if "rotor_positions_m" in problem else ""] = problem
        return found

    def is_valid(self) -> bool:
        return not self.problems()

    def _sync_builder_context(self) -> None:
        raw_rotors = _value(self.edits["propulsion.rotor_count"].text(), "")
        rotors = raw_rotors if isinstance(raw_rotors, int) and raw_rotors >= 1 else None
        raw_mass = _value(self.edits["mass_kg"].text(), "")
        mass = float(raw_mass) if isinstance(raw_mass, int | float) and raw_mass > 0 else None
        self.builder.set_vehicle_context(self.type_combo.currentData(), rotors, mass)

        sol = self.builder.solution()
        if sol is not None and sol.prop_diameter_m is not None:
            self.edits["propulsion.prop_diameter_m"].setPlaceholderText(
                f"catalog: {sol.prop_diameter_m:.4f}".rstrip("0").rstrip(".")
            )
        else:
            self.edits["propulsion.prop_diameter_m"].setPlaceholderText("not given")
        if sol is not None and sol.torque_to_thrust_m is not None:
            self.edits["propulsion.torque_to_thrust_m"].setPlaceholderText(
                f"catalog: {sol.torque_to_thrust_m:.5f}".rstrip("0").rstrip(".")
            )
        else:
            self.edits["propulsion.torque_to_thrust_m"].setPlaceholderText("not given")

    def _changed(self, *_args) -> None:
        self._sync_builder_context()
        has_wing_val = bool(
            self.edits["wing.area_m2"].text().strip() or self.edits["wing.span_m"].text().strip()
        )
        self.wing_box.setVisible(self.type_combo.currentData() != "multicopter" or has_wing_val)
        problems = self.problems()
        for key, edit in self.edits.items():
            edit.setStyleSheet(_BAD if key in problems else "")
            spec = next(f for f in _FIELDS if f.key == key)
            edit.setToolTip(problems.get(key, spec.hint))
        self.curve.setStyleSheet(_BAD if "thrust_curve" in problems else "")
        self.positions.setStyleSheet(_BAD if "rotor_positions" in problems else "")
        self.problem.setText("\n".join(problems.values()))
        self.save_button.setEnabled(not problems)
        self.save_as_button.setEnabled(not problems)
        self.remove_point.setEnabled(self.curve.rowCount() > 0)
        self.remove_rotor.setEnabled(self.positions.rowCount() > 0)
        if not self._loading:
            self.setWindowModified(True)

    # ── Thrust curve rows ────────────────────────────────────────────────

    def add_curve_point(self, throttle: str = "", thrust_n: str = "") -> None:
        row = self.curve.rowCount()
        self.curve.blockSignals(True)
        self.curve.insertRow(row)
        self.curve.setItem(row, 0, QTableWidgetItem(throttle))
        self.curve.setItem(row, 1, QTableWidgetItem(thrust_n))
        self.curve.blockSignals(False)
        self.curve.setCurrentCell(row, 0)
        self._changed()

    def _remove_curve_point(self) -> None:
        row = self.curve.currentRow()
        if row < 0:
            row = self.curve.rowCount() - 1
        if row >= 0:
            self.curve.removeRow(row)
            self._clear_derived_source("thrust_curve")
            self._changed()

    # ── Rotor position rows ──────────────────────────────────────────────

    def add_position(self, x: str = "", y: str = "") -> None:
        row = self.positions.rowCount()
        self.positions.blockSignals(True)
        self.positions.insertRow(row)
        self.positions.setItem(row, 0, QTableWidgetItem(x))
        self.positions.setItem(row, 1, QTableWidgetItem(y))
        self.positions.blockSignals(False)
        self.positions.setCurrentCell(row, 0)
        self._changed()

    def _remove_position(self) -> None:
        row = self.positions.currentRow()
        if row < 0:
            row = self.positions.rowCount() - 1
        if row >= 0:
            self.positions.removeRow(row)
            self._changed()

    # ── Files ────────────────────────────────────────────────────────────

    def _show_title(self) -> None:
        name = self.path.name if self.path is not None else "new file"
        self.setWindowTitle(f"Vehicle file: {name}[*]")

    def _choose_file(self) -> None:
        start = str(self.path.parent) if self.path is not None else ""
        name, _ = QFileDialog.getOpenFileName(self, "Open a vehicle file", start, _YAML_FILTER)
        if name:
            self.load(name)

    def load(self, path: str | Path) -> bool:
        """Fill the form from a file. A file the engine would refuse is still shown, with its
        problems marked, so it can be fixed here. False when it cannot be read as a mapping."""
        path = Path(path)
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
            QMessageBox.warning(self, "Vehicle file", f"{path} cannot be opened:\n{exc}")
            return False
        if data is None:
            data = {}
        if not isinstance(data, dict):
            QMessageBox.warning(
                self, "Vehicle file", f"{path} is not a vehicle file: it is not a mapping."
            )
            return False
        self._loading = True
        try:
            for key, edit in self.edits.items():
                edit.setText(_shown(_get(data, key)))
            kind = data.get("type")
            index = self.type_combo.findData(kind) if kind is not None else 0
            self.type_combo.setCurrentIndex(max(index, 0))
            cat_files = data.get("catalog_files")
            self._catalog_files = (
                [str(p) for p in cat_files if isinstance(p, str)]
                if isinstance(cat_files, list)
                else []
            )
            resolved_extra = [
                Path(p) if Path(p).is_absolute() else (path.parent / p)
                for p in self._catalog_files
            ]
            self.builder.reload_catalog(resolved_extra)
            ds = _get(data, "propulsion.derived_sources")
            self._derived_sources = (
                {str(k): str(v) for k, v in ds.items()} if isinstance(ds, dict) else {}
            )
            self.builder.set_components(
                _get(data, "propulsion.components"),
                _get(data, "propulsion.pusher"),
            )
            self.curve.setRowCount(0)
            curve = _get(data, "propulsion.thrust_curve")
            for point in curve if isinstance(curve, list) else []:
                if isinstance(point, dict):
                    self.add_curve_point(
                        _shown(point.get("throttle")), _shown(point.get("thrust_n"))
                    )
            self.positions.setRowCount(0)
            rotors = _get(data, "propulsion.rotor_positions_m")
            for point in rotors if isinstance(rotors, list) else []:
                if isinstance(point, list):
                    self.add_position(*[_shown(v) for v in point[:2]])
        finally:
            self._loading = False
        self.path = path
        self._confirmed = None
        dropped = self._not_kept(data)
        self.note.setText(
            f"Not shown here, and dropped on save: {', '.join(dropped)}." if dropped else ""
        )
        self._show_title()
        self._changed()
        self.setWindowModified(False)
        return True

    @staticmethod
    def _not_kept(data: dict) -> list[str]:
        """The parts of a file the form cannot show: unknown keys, a type it does not offer."""
        dropped = [str(k) for k in data if k not in _KNOWN[""]]
        for group in ("inertia_kg_m2", "reference_area_m2", "propulsion", "wing"):
            part = data.get(group)
            if isinstance(part, dict):
                dropped += [f"{group}.{k}" for k in part if k not in _KNOWN[group]]
            elif part is not None:
                dropped.append(group)
        kind = data.get("type")
        if kind is not None and (kind == "unknown" or kind not in VEHICLE_CLASSES):
            dropped.append(f"type {kind!r}")
        curve = _get(data, "propulsion.thrust_curve")
        if curve is not None and not (
            isinstance(curve, list) and all(isinstance(p, dict) for p in curve)
        ):
            dropped.append("thrust_curve entries that are not mappings")
        rotors = _get(data, "propulsion.rotor_positions_m")
        if rotors is not None and not (
            isinstance(rotors, list) and all(isinstance(p, list) and len(p) <= 2 for p in rotors)
        ):
            dropped.append("rotor_positions_m entries that are not [x, y] pairs")
        return dropped

    def save(self) -> bool:
        if self.path is None:
            return self.save_as()
        return self._write(self.path)

    def save_as(self) -> bool:
        start = str(self.path) if self.path is not None else "vehicle.yaml"
        name, _ = QFileDialog.getSaveFileName(self, "Save the vehicle file", start, _YAML_FILTER)
        if not name:
            return False
        return self._write(Path(name))

    def _write(self, path: Path) -> bool:
        if not self.is_valid():
            return False
        if path != self._confirmed and self._would_lose_comments(path):
            answer = QMessageBox.question(
                self,
                "Vehicle file",
                f"{path.name} has comments. The form does not keep comments: saving "
                "writes the file without them. Save anyway?",
            )
            if answer != QMessageBox.StandardButton.Yes:
                return False
            self._confirmed = path
        text = dump_vehicle_file(self.document())
        tmp = path.with_name(path.name + ".tmp")
        try:
            tmp.write_text(text, encoding="utf-8")
            os.replace(tmp, path)
        except OSError as exc:
            tmp.unlink(missing_ok=True)
            QMessageBox.warning(self, "Vehicle file", f"{path} could not be saved:\n{exc}")
            return False
        self.path = path
        self._confirmed = path  # what is in it now has no comments
        self.note.setText("")
        self._show_title()
        self.setWindowModified(False)
        self.saved.emit(path)
        return True

    @staticmethod
    def _would_lose_comments(path: Path) -> bool:
        try:
            return has_comments(path.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError):
            return False


class LogMassDialog(QDialog):
    """The take-off mass for one log, for a flight with a different payload or battery.

    `mass()` is the chosen mass in kg, None to use the vehicle file's.
    """

    def __init__(
        self,
        log_name: str,
        current: float | None,
        file_mass: float | None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle(f"Mass for {log_name}")
        layout = QVBoxLayout(self)
        self.override = QCheckBox("Use a different take-off mass for this log")
        self.spin = QDoubleSpinBox()
        self.spin.setRange(0.001, 10000.0)
        self.spin.setDecimals(3)
        self.spin.setSuffix(" kg")
        self.spin.setValue(current if current is not None else (file_mass or 1.0))
        self.override.setChecked(current is not None)
        self.spin.setEnabled(current is not None)
        self.override.toggled.connect(self.spin.setEnabled)
        source = (
            f"The vehicle file gives {file_mass:g} kg."
            if file_mass is not None
            else "The vehicle file gives no mass."
        )
        layout.addWidget(QLabel(source))
        layout.addWidget(self.override)
        layout.addWidget(self.spin)
        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def mass(self) -> float | None:
        return self.spin.value() if self.override.isChecked() else None
