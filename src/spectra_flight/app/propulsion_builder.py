"""Interactive Propulsion Catalog builder widget and offline part importer dialog.

Embedded inside `VehicleFileForm`'s Propulsion group box. Lets users pick standard COTS
motors, ESCs, propellers, and batteries from the offline catalog, previews derived static
thrust, TWR, hover throttle, kappa, current draw, mass rollup, and safety warnings live,
and supports importing APC `.dat` or RCbenchmark / Tyto thrust-stand CSVs into the user
catalog directory.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from PySide6.QtCore import Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtWidgets import (
    QComboBox,
    QCompleter,
    QDialog,
    QDialogButtonBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import theme
from spectra_flight.engine.catalog import (
    Catalog,
    CatalogError,
    PropulsionSolution,
    PropulsionSpec,
    import_apc_dat,
    import_thrust_stand_csv,
    load_catalog,
    save_user_entry,
    solve_propulsion,
)


def _searchable_combo(entries, placeholder: str = "(not selected)") -> QComboBox:
    combo = QComboBox()
    combo.setEditable(True)
    combo.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
    combo.setMinimumWidth(240)
    combo.lineEdit().setPlaceholderText(placeholder)
    _populate_combo(combo, entries, placeholder)
    comp = QCompleter(combo.model(), combo)
    comp.setFilterMode(Qt.MatchFlag.MatchContains)
    comp.setCaseSensitivity(Qt.CaseSensitivity.CaseInsensitive)
    comp.setCompletionMode(QCompleter.CompletionMode.PopupCompletion)
    combo.setCompleter(comp)
    return combo


def _populate_combo(combo: QComboBox, entries, placeholder: str = "(not selected)") -> None:
    prev = combo.currentData()
    combo.blockSignals(True)
    combo.clear()
    combo.addItem(placeholder, None)
    for entry in entries:
        combo.addItem(f"{entry.label}  [{entry.id}]", entry.id)
    if prev is not None:
        idx = combo.findData(prev)
        combo.setCurrentIndex(max(idx, 0))
    else:
        combo.setCurrentIndex(0)
    combo.blockSignals(False)


def _combo_id(combo: QComboBox) -> str | None:
    idx = combo.currentIndex()
    if idx >= 0:
        data = combo.itemData(idx)
        if data is not None and combo.currentText().strip() == combo.itemText(idx):
            return str(data)
    text = combo.currentText().strip()
    if not text or text == "(not selected)":
        return None
    # Allow typing a raw catalog ID directly into the editable combobox
    if "[" in text and text.endswith("]"):
        return text.rsplit("[", 1)[-1][:-1].strip() or None
    return text


def _select_id(combo: QComboBox, item_id: str | None) -> None:
    combo.blockSignals(True)
    if not item_id:
        combo.setCurrentIndex(0)
    else:
        idx = combo.findData(item_id)
        if idx >= 0:
            combo.setCurrentIndex(idx)
        else:
            combo.setEditText(item_id)
    combo.blockSignals(False)


def _opt_int(text: str) -> int | None:
    t = text.strip()
    if not t:
        return None
    try:
        return int(t)
    except ValueError:
        return None


def _opt_float(text: str) -> float | None:
    t = text.strip()
    if not t:
        return None
    try:
        return float(t)
    except ValueError:
        return None


class ImportPartDialog(QDialog):
    """Import an APC `.dat` propeller or RCbenchmark / Tyto CSV into the user catalog."""

    def __init__(self, catalog: Catalog, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Import Custom Propulsion Part")
        self.setMinimumWidth(460)
        self.saved_path: Path | None = None
        self._catalog = catalog

        layout = QVBoxLayout(self)
        form = QFormLayout()

        self.kind_combo = QComboBox()
        self.kind_combo.addItem("APC Propeller (.dat)", "apc")
        self.kind_combo.addItem("Thrust-Stand Bench CSV (RCbenchmark / Tyto)", "csv")
        self.kind_combo.currentIndexChanged.connect(self._update_mode)
        form.addRow("Format", self.kind_combo)

        file_row = QHBoxLayout()
        self.file_edit = QLineEdit()
        self.file_edit.setPlaceholderText("Choose a .dat or .csv file...")
        browse = QPushButton("Browse...")
        browse.clicked.connect(self._browse)
        file_row.addWidget(self.file_edit, 1)
        file_row.addWidget(browse)
        form.addRow("File", file_row)

        self.id_edit = QLineEdit()
        self.id_edit.setPlaceholderText("auto-generated slug if empty")
        form.addRow("Custom ID", self.id_edit)

        self.blades_edit = QLineEdit("2")
        self.blades_label = QLabel("Blades")
        form.addRow(self.blades_label, self.blades_edit)

        self.motor_combo = _searchable_combo(catalog.list(category="motor"))
        self.motor_label = QLabel("Motor")
        form.addRow(self.motor_label, self.motor_combo)

        self.prop_combo = _searchable_combo(catalog.list(category="propeller"))
        self.prop_label = QLabel("Propeller")
        form.addRow(self.prop_label, self.prop_combo)

        self.volt_edit = QLineEdit()
        self.volt_edit.setPlaceholderText("auto from CSV voltage column")
        self.volt_label = QLabel("Voltage [V]")
        form.addRow(self.volt_label, self.volt_edit)

        layout.addLayout(form)
        self.error_label = QLabel()
        self.error_label.setWordWrap(True)
        self.error_label.setStyleSheet(f"color: {theme.STATUS_FAIL_TEXT};")
        layout.addWidget(self.error_label)

        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel
        )
        buttons.accepted.connect(self._do_import)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self._update_mode()

    def _update_mode(self) -> None:
        is_apc = self.kind_combo.currentData() == "apc"
        self.blades_label.setVisible(is_apc)
        self.blades_edit.setVisible(is_apc)
        for w in (
            self.motor_label,
            self.motor_combo,
            self.prop_label,
            self.prop_combo,
            self.volt_label,
            self.volt_edit,
        ):
            w.setVisible(not is_apc)

    def _browse(self) -> None:
        is_apc = self.kind_combo.currentData() == "apc"
        flt = "APC Data (*.dat);;All files (*)" if is_apc else "CSV files (*.csv);;All files (*)"
        name, _ = QFileDialog.getOpenFileName(self, "Select file to import", "", flt)
        if name:
            self.file_edit.setText(name)

    def _do_import(self) -> None:
        raw_path = self.file_edit.text().strip()
        if not raw_path:
            self.error_label.setText("Select a file to import.")
            return
        custom_id = self.id_edit.text().strip() or None
        try:
            if self.kind_combo.currentData() == "apc":
                blades = _opt_int(self.blades_edit.text()) or 2
                entry = import_apc_dat(raw_path, entry_id=custom_id, blades=blades)
            else:
                motor_id = _combo_id(self.motor_combo)
                prop_id = _combo_id(self.prop_combo)
                if not motor_id or not prop_id:
                    self.error_label.setText("Select both a motor and a propeller for CSV import.")
                    return
                entry = import_thrust_stand_csv(
                    raw_path,
                    motor_id=motor_id,
                    propeller_id=prop_id,
                    voltage_v=_opt_float(self.volt_edit.text()),
                    entry_id=custom_id,
                )
            self.saved_path = save_user_entry(entry)
        except (OSError, CatalogError, ValueError) as exc:
            self.error_label.setText(str(exc))
            return
        QMessageBox.information(
            self,
            "Part Imported",
            f"Saved {entry['id']} to:\n{self.saved_path}",
        )
        self.accept()


class PropulsionBuilderWidget(QWidget):
    """Searchable COTS propulsion selector with live physics preview and Freeze action."""

    changed = QtSignal()
    freeze_requested = QtSignal(object)  # PropulsionSolution

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._extra_catalogs: list[Path] = []
        self._catalog = load_catalog()
        self._vehicle_type: str | None = None
        self._rotor_count: int = 1
        self._mass_kg: float | None = None
        self._solution: PropulsionSolution | None = None
        self._pusher_solution: PropulsionSolution | None = None
        self._suppress = False

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 6)
        root.setSpacing(6)

        header = QLabel(
            "Standard hardware catalog (optional): select motor, ESC, propeller & battery to "
            "derive diameter, thrust curve, and torque-per-thrust automatically."
        )
        header.setWordWrap(True)
        header.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 11px;")
        root.addWidget(header)

        pick_form = QFormLayout()
        pick_form.setContentsMargins(0, 0, 0, 0)
        self.motor_combo = _searchable_combo(self._catalog.list(category="motor"))
        self.esc_combo = _searchable_combo(self._catalog.list(category="esc"))
        self.prop_combo = _searchable_combo(self._catalog.list(category="propeller"))
        self.batt_combo = _searchable_combo(self._catalog.list(category="battery"))

        self.cells_edit = QLineEdit()
        self.cells_edit.setPlaceholderText("e.g. 4 or 6 (optional if battery selected)")
        self.voltage_edit = QLineEdit()
        self.voltage_edit.setPlaceholderText("auto from battery / cells")

        pick_form.addRow("Motor", self.motor_combo)
        pick_form.addRow("ESC", self.esc_combo)
        pick_form.addRow("Propeller", self.prop_combo)
        pick_form.addRow("Battery", self.batt_combo)

        power_row = QHBoxLayout()
        power_row.addWidget(QLabel("Cells [S]:"))
        power_row.addWidget(self.cells_edit)
        power_row.addWidget(QLabel("Voltage [V]:"))
        power_row.addWidget(self.voltage_edit)
        pick_form.addRow("Pack override", power_row)
        root.addLayout(pick_form)

        # Optional Pusher sub-panel (shown for fixed_wing and vtol)
        self.pusher_box = QFrame()
        self.pusher_box.setStyleSheet(
            f"QFrame {{ background: {theme.BG_SURFACE_ALT}; "
            f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 6px; padding: 6px; }}"
        )
        p_layout = QVBoxLayout(self.pusher_box)
        p_layout.setContentsMargins(8, 6, 8, 6)
        p_title = QLabel("Pusher propulsion (fixed-wing / VTOL cruise)")
        p_title.setStyleSheet(f"color: {theme.CYAN}; font-weight: 600; border: none;")
        p_layout.addWidget(p_title)
        p_form = QFormLayout()
        self.pusher_motor = _searchable_combo(self._catalog.list(category="motor"))
        self.pusher_esc = _searchable_combo(self._catalog.list(category="esc"))
        self.pusher_prop = _searchable_combo(self._catalog.list(category="propeller"))
        self.pusher_count = QLineEdit()
        self.pusher_count.setPlaceholderText("1")
        p_form.addRow("Pusher motor", self.pusher_motor)
        p_form.addRow("Pusher ESC", self.pusher_esc)
        p_form.addRow("Pusher propeller", self.pusher_prop)
        p_form.addRow("Pusher count", self.pusher_count)
        p_layout.addLayout(p_form)
        self.pusher_box.setVisible(False)
        root.addWidget(self.pusher_box)

        # Live preview card
        self.preview_card = QFrame()
        self.preview_card.setStyleSheet(
            f"QFrame {{ background: {theme.BG_SURFACE_ALT}; "
            f"border: 1px solid {theme.BORDER_DEFAULT}; border-radius: 6px; }}"
        )
        card_layout = QVBoxLayout(self.preview_card)
        card_layout.setContentsMargins(10, 8, 10, 8)
        card_layout.setSpacing(4)
        self.preview_label = QLabel("No catalog components selected.")
        self.preview_label.setWordWrap(True)
        self.preview_label.setStyleSheet(
            f"color: {theme.TEXT_PRIMARY}; font-size: 12px; border: none;"
        )
        self.warning_label = QLabel()
        self.warning_label.setWordWrap(True)
        self.warning_label.setStyleSheet(
            f"color: {theme.STATUS_WARN_TEXT}; font-size: 11px; border: none;"
        )
        self.warning_label.setVisible(False)
        card_layout.addWidget(self.preview_label)
        card_layout.addWidget(self.warning_label)
        root.addWidget(self.preview_card)

        # Action buttons
        btn_row = QHBoxLayout()
        self.freeze_btn = QPushButton("Freeze derived values")
        self.freeze_btn.setToolTip(
            "Copy catalog-derived diameter, thrust curve, and torque-per-thrust into the "
            "explicit fields below and clear catalog references (keeps derived_sources provenance)."
        )
        self.freeze_btn.setEnabled(False)
        self.freeze_btn.clicked.connect(self._on_freeze)
        self.import_btn = QPushButton("Import custom part...")
        self.import_btn.clicked.connect(self._on_import)
        self.clear_btn = QPushButton("Clear hardware")
        self.clear_btn.clicked.connect(self.clear_selection)
        btn_row.addWidget(self.freeze_btn)
        btn_row.addWidget(self.import_btn)
        btn_row.addWidget(self.clear_btn)
        btn_row.addStretch(1)
        root.addLayout(btn_row)

        for combo in (
            self.motor_combo,
            self.esc_combo,
            self.prop_combo,
            self.batt_combo,
            self.pusher_motor,
            self.pusher_esc,
            self.pusher_prop,
        ):
            combo.currentIndexChanged.connect(self._on_changed)
            combo.editTextChanged.connect(self._on_changed)
        for edit in (self.cells_edit, self.voltage_edit, self.pusher_count):
            edit.textChanged.connect(self._on_changed)

    def reload_catalog(self, extra_paths: list[Path] | None = None) -> None:
        if extra_paths is not None:
            self._extra_catalogs = list(extra_paths)
        try:
            self._catalog = load_catalog(self._extra_catalogs)
        except CatalogError:
            self._catalog = load_catalog()
        _populate_combo(self.motor_combo, self._catalog.list(category="motor"))
        _populate_combo(self.esc_combo, self._catalog.list(category="esc"))
        _populate_combo(self.prop_combo, self._catalog.list(category="propeller"))
        _populate_combo(self.batt_combo, self._catalog.list(category="battery"))
        _populate_combo(self.pusher_motor, self._catalog.list(category="motor"))
        _populate_combo(self.pusher_esc, self._catalog.list(category="esc"))
        _populate_combo(self.pusher_prop, self._catalog.list(category="propeller"))
        self._recompute()

    def set_vehicle_context(
        self, vehicle_type: str | None, rotor_count: int | None, mass_kg: float | None
    ) -> None:
        self._vehicle_type = vehicle_type
        self._rotor_count = rotor_count if (rotor_count is not None and rotor_count >= 1) else 1
        self._mass_kg = mass_kg if (mass_kg is not None and mass_kg > 0) else None
        show_pusher = vehicle_type in ("fixed_wing", "vtol") or bool(self.pusher_dict())
        self.pusher_box.setVisible(show_pusher)
        self._recompute()

    def clear_selection(self) -> None:
        self.set_components(None, None)

    def set_components(self, comp: dict[str, Any] | None, pusher: dict[str, Any] | None) -> None:
        self._suppress = True
        try:
            c = comp if isinstance(comp, dict) else {}
            _select_id(self.motor_combo, c.get("motor"))
            _select_id(self.esc_combo, c.get("esc"))
            _select_id(self.prop_combo, c.get("propeller"))
            _select_id(self.batt_combo, c.get("battery"))
            self.cells_edit.setText(
                "" if c.get("battery_cells") is None else str(c["battery_cells"])
            )
            self.voltage_edit.setText("" if c.get("voltage_v") is None else str(c["voltage_v"]))

            p = pusher if isinstance(pusher, dict) else {}
            _select_id(self.pusher_motor, p.get("motor"))
            _select_id(self.pusher_esc, p.get("esc"))
            _select_id(self.pusher_prop, p.get("propeller"))
            self.pusher_count.setText("" if p.get("count") is None else str(p["count"]))
            if p:
                self.pusher_box.setVisible(True)
        finally:
            self._suppress = False
        self._recompute()
        self.changed.emit()

    def components_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for key, combo in (
            ("motor", self.motor_combo),
            ("esc", self.esc_combo),
            ("propeller", self.prop_combo),
            ("battery", self.batt_combo),
        ):
            val = _combo_id(combo)
            if val is not None:
                out[key] = val
        cells_txt = self.cells_edit.text().strip()
        if cells_txt:
            cells_val = _opt_int(cells_txt)
            out["battery_cells"] = cells_val if cells_val is not None else cells_txt
        volt_txt = self.voltage_edit.text().strip()
        if volt_txt:
            volt_val = _opt_float(volt_txt)
            out["voltage_v"] = volt_val if volt_val is not None else volt_txt
        return out

    def pusher_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for key, combo in (
            ("motor", self.pusher_motor),
            ("esc", self.pusher_esc),
            ("propeller", self.pusher_prop),
        ):
            val = _combo_id(combo)
            if val is not None:
                out[key] = val
        cnt_txt = self.pusher_count.text().strip()
        if cnt_txt:
            cnt_val = _opt_int(cnt_txt)
            out["count"] = cnt_val if cnt_val is not None else cnt_txt
        return out

    def solution(self) -> PropulsionSolution | None:
        return self._solution

    def pusher_solution(self) -> PropulsionSolution | None:
        return self._pusher_solution

    def _on_changed(self, *_args) -> None:
        if self._suppress:
            return
        self._recompute()
        self.changed.emit()

    def _on_freeze(self) -> None:
        if self._solution is not None:
            self.freeze_requested.emit(self._solution)

    def _on_import(self) -> None:
        dlg = ImportPartDialog(self._catalog, self)
        if dlg.exec() == QDialog.DialogCode.Accepted:
            self.reload_catalog()

    @staticmethod
    def _format_solution_summary(sol: PropulsionSolution, *, prefix: str = "") -> str:
        tier_label = {
            "catalog_bench": "Bench table",
            "catalog_derived": "Physics solver",
            "partial": "Partial specs",
        }.get(sol.tier, sol.tier)
        head = f"<b>{prefix}{tier_label}</b>"
        bits = [head]
        if sol.voltage_v is not None:
            bits.append(f"{sol.voltage_v:.1f} V")
        if sol.prop_diameter_m is not None:
            bits.append(f"D = {sol.prop_diameter_m:.3f} m")
        if sol.max_thrust_per_rotor_n is not None and sol.total_max_thrust_n is not None:
            bits.append(
                f"Max thrust: {sol.max_thrust_per_rotor_n:.1f} N/rotor "
                f"({sol.total_max_thrust_n:.1f} N total)"
            )
        if sol.twr is not None:
            ht = "-" if sol.hover_throttle is None else f"{sol.hover_throttle:.2f}"
            bits.append(f"TWR {sol.twr:.2f} (hover ~{ht})")
        if sol.torque_to_thrust_m is not None:
            bits.append(f"κ = {sol.torque_to_thrust_m:.4f} m [{sol.torque_to_thrust_source}]")
        if sol.max_current_per_motor_a is not None:
            bits.append(f"Max {sol.max_current_per_motor_a:.1f} A/motor")
        if sol.propulsion_mass_kg is not None:
            bits.append(f"Propulsion + pack: {sol.propulsion_mass_kg:.2f} kg")
        return "  ·  ".join(bits)

    def _recompute(self) -> None:
        comp = self.components_dict()
        pusher = self.pusher_dict()
        if not comp and not pusher:
            self._solution = None
            self._pusher_solution = None
            self.preview_label.setText("No catalog components selected.")
            self.warning_label.setVisible(False)
            self.freeze_btn.setEnabled(False)
            return

        lines: list[str] = []
        warnings: list[str] = []

        self._solution = None
        if comp:
            cells = comp.get("battery_cells")
            volt = comp.get("voltage_v")
            try:
                sol = solve_propulsion(
                    self._catalog,
                    PropulsionSpec(
                        motor_id=comp.get("motor"),
                        esc_id=comp.get("esc"),
                        propeller_id=comp.get("propeller"),
                        battery_id=comp.get("battery"),
                        battery_cells=cells if isinstance(cells, int) else None,
                        voltage_v=volt if isinstance(volt, float) else None,
                        rotor_count=self._rotor_count,
                        mass_kg=self._mass_kg,
                        vehicle_type=self._vehicle_type,
                    ),
                )
            except (CatalogError, ValueError) as exc:
                lines.append(f"Catalog lookup error: {exc}")
            else:
                self._solution = sol
                lines.append(self._format_solution_summary(sol))
                warnings.extend(sol.warnings)

        self._pusher_solution = None
        if pusher:
            p_count = pusher.get("count")
            p_rotors = p_count if isinstance(p_count, int) and p_count >= 1 else 1
            p_batt = comp.get("battery") if comp else None
            p_cells = comp.get("battery_cells") if comp else None
            p_volt = comp.get("voltage_v") if comp else None
            try:
                psol = solve_propulsion(
                    self._catalog,
                    PropulsionSpec(
                        motor_id=pusher.get("motor"),
                        esc_id=pusher.get("esc"),
                        propeller_id=pusher.get("propeller"),
                        battery_id=p_batt,
                        battery_cells=p_cells if isinstance(p_cells, int) else None,
                        voltage_v=p_volt if isinstance(p_volt, float) else None,
                        rotor_count=p_rotors,
                        mass_kg=None,
                        vehicle_type="fixed_wing",
                    ),
                )
            except (CatalogError, ValueError) as exc:
                lines.append(f"Pusher catalog error: {exc}")
            else:
                self._pusher_solution = psol
                lines.append(self._format_solution_summary(psol, prefix="Pusher — "))
                warnings.extend(f"[Pusher] {w}" for w in psol.warnings)

        self.preview_label.setText(
            "<br>".join(lines) if lines else "No catalog components selected."
        )
        if warnings:
            self.warning_label.setText("⚠ " + "\n⚠ ".join(warnings))
            self.warning_label.setVisible(True)
        else:
            self.warning_label.setVisible(False)
        sol_ref = self._solution
        has_any_derived = bool(
            sol_ref is not None
            and (
                sol_ref.prop_diameter_m is not None
                or sol_ref.thrust_curve
                or sol_ref.torque_to_thrust_m is not None
            )
        )
        self.freeze_btn.setEnabled(has_any_derived)
