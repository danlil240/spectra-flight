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
from PySide6.QtGui import QWheelEvent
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

from spectra_flight.app import icons, theme
from spectra_flight.app.catalog_browser import (
    CatalogBrowserDialog,
    format_combo_choice,
    format_entry_choice,
    resolve_combo_power,
)
from spectra_flight.engine.catalog import (
    BenchComboSpec,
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


class NoWheelComboBox(QComboBox):
    """QComboBox that ignores wheel events so scrolling a form never changes selections."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event: QWheelEvent) -> None:  # noqa: N802
        event.ignore()


def _searchable_combo(entries, placeholder: str = "(not selected)") -> QComboBox:
    combo = NoWheelComboBox()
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
        combo.addItem(format_entry_choice(entry), entry.id)
    if prev is not None:
        idx = combo.findData(prev)
        combo.setCurrentIndex(max(idx, 0))
    else:
        combo.setCurrentIndex(0)
    combo.blockSignals(False)


def _populate_combo_picker(combo: QComboBox, catalog: Catalog) -> None:
    prev = combo.currentData()
    combo.blockSignals(True)
    combo.clear()
    combo.addItem("", None)
    for entry in catalog.list(category="bench_combo"):
        if isinstance(entry, BenchComboSpec):
            combo.addItem(format_combo_choice(catalog, entry), entry.id)
    if prev is not None:
        idx = combo.findData(prev)
        combo.setCurrentIndex(max(idx, 0))
    else:
        combo.setCurrentIndex(0)
    combo.blockSignals(False)


def _tier_pill_style(tier: str | None) -> tuple[str, str]:
    if tier == "catalog_bench":
        return (
            "Bench Table",
            f"background-color: {theme.STATUS_PASS_BG}; color: {theme.STATUS_PASS_TEXT}; "
            f"border: 1px solid {theme.STATUS_PASS_BORDER}; border-radius: 9px; "
            "padding: 1px 8px; font-size: 11px; font-weight: 700;",
        )
    if tier == "catalog_derived":
        return (
            "Physics Solver",
            f"background-color: {theme.ACCENT_SOFT}; color: {theme.ACCENT_HOVER}; "
            f"border: 1px solid {theme.ACCENT_BORDER}; border-radius: 9px; "
            "padding: 1px 8px; font-size: 11px; font-weight: 700;",
        )
    if tier == "partial":
        return (
            "Partial Specs",
            f"background-color: {theme.STATUS_WARN_BG}; color: {theme.STATUS_WARN_TEXT}; "
            f"border: 1px solid {theme.STATUS_WARN_BORDER}; border-radius: 9px; "
            "padding: 1px 8px; font-size: 11px; font-weight: 700;",
        )
    return (
        "No Hardware",
        f"background-color: {theme.BG_ELEVATED}; color: {theme.TEXT_MUTED}; "
        f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 9px; "
        "padding: 1px 8px; font-size: 11px; font-weight: 600;",
    )


def _metric_tile(title: str, accent: str) -> tuple[QFrame, QLabel]:
    tile = QFrame()
    tile.setStyleSheet(
        f"QFrame {{ background-color: {theme.BG_SURFACE}; "
        f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 6px; }}"
    )
    lay = QVBoxLayout(tile)
    lay.setContentsMargins(8, 5, 8, 5)
    lay.setSpacing(1)
    lbl = QLabel(title.upper())
    lbl.setStyleSheet(
        f"color: {theme.TEXT_MUTED}; font-size: 9px; font-weight: 600; "
        "letter-spacing: 0.5px; border: none;"
    )
    val = QLabel("—")
    val.setFont(theme.mono_font(10))
    val.setStyleSheet(f"color: {accent}; font-size: 12px; font-weight: 700; border: none;")
    lay.addWidget(lbl)
    lay.addWidget(val)
    return tile, val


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

        self.kind_combo = NoWheelComboBox()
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
            "Standard hardware catalog (optional): pick a bench-tested combo or browse by KV, "
            "cell count, diameter, and amp rating to derive thrust curve & yaw κ automatically."
        )
        header.setWordWrap(True)
        header.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 11px;")
        root.addWidget(header)

        # Quick-pick bench-tested combos + Catalog Browser button
        quick_frame = QFrame()
        quick_frame.setStyleSheet(
            f"QFrame {{ background-color: {theme.BG_SURFACE_ALT}; "
            f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 6px; }}"
        )
        q_row = QHBoxLayout(quick_frame)
        q_row.setContentsMargins(8, 6, 8, 6)
        q_row.setSpacing(8)
        q_lbl = QLabel("Bench combo:")
        q_lbl.setStyleSheet(
            f"color: {theme.CYAN}; font-size: 11px; font-weight: 600; border: none;"
        )
        q_row.addWidget(q_lbl)
        self.combo_picker = NoWheelComboBox()
        self.combo_picker.setEditable(True)
        self.combo_picker.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        self.combo_picker.setMinimumWidth(220)
        self.combo_picker.lineEdit().setPlaceholderText(
            "Pick a bench-tested combo or type to filter..."
        )
        _populate_combo_picker(self.combo_picker, self._catalog)
        picker_comp = QCompleter(self.combo_picker.model(), self.combo_picker)
        picker_comp.setFilterMode(Qt.MatchFlag.MatchContains)
        picker_comp.setCaseSensitivity(Qt.CaseSensitivity.CaseInsensitive)
        picker_comp.setCompletionMode(QCompleter.CompletionMode.PopupCompletion)
        self.combo_picker.setCompleter(picker_comp)
        self.combo_picker.activated.connect(self._on_combo_picked)
        q_row.addWidget(self.combo_picker, 1)

        self.browse_btn = QPushButton("Browse Catalog...")
        self.browse_btn.setIcon(icons.icon("catalog", theme.TEXT_SECONDARY, 14))
        self.browse_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.browse_btn.setToolTip(
            "Open searchable, sortable propulsion hardware table with compatibility filters"
        )
        self.browse_btn.clicked.connect(
            lambda: self.open_catalog_browser("bench_combo", target="main")
        )
        q_row.addWidget(self.browse_btn)
        root.addWidget(quick_frame)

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

        pick_form.addRow("Motor", self._with_browse(self.motor_combo, "motor", "main"))
        pick_form.addRow("ESC", self._with_browse(self.esc_combo, "esc", "main"))
        pick_form.addRow("Propeller", self._with_browse(self.prop_combo, "propeller", "main"))
        pick_form.addRow("Battery", self._with_browse(self.batt_combo, "battery", "main"))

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
        p_hdr = QHBoxLayout()
        p_title = QLabel("Pusher propulsion (fixed-wing / VTOL cruise)")
        p_title.setStyleSheet(f"color: {theme.CYAN}; font-weight: 600; border: none;")
        p_hdr.addWidget(p_title)
        p_hdr.addStretch(1)
        p_browse = QPushButton("Browse Pusher...")
        p_browse.setCursor(Qt.CursorShape.PointingHandCursor)
        p_browse.clicked.connect(lambda: self.open_catalog_browser("bench_combo", target="pusher"))
        p_hdr.addWidget(p_browse)
        p_layout.addLayout(p_hdr)
        p_form = QFormLayout()
        self.pusher_motor = _searchable_combo(self._catalog.list(category="motor"))
        self.pusher_esc = _searchable_combo(self._catalog.list(category="esc"))
        self.pusher_prop = _searchable_combo(self._catalog.list(category="propeller"))
        self.pusher_count = QLineEdit()
        self.pusher_count.setPlaceholderText("1")
        p_form.addRow("Pusher motor", self._with_browse(self.pusher_motor, "motor", "pusher"))
        p_form.addRow("Pusher ESC", self._with_browse(self.pusher_esc, "esc", "pusher"))
        p_form.addRow(
            "Pusher propeller", self._with_browse(self.pusher_prop, "propeller", "pusher")
        )
        p_form.addRow("Pusher count", self.pusher_count)
        p_layout.addLayout(p_form)
        self.pusher_box.setVisible(False)
        root.addWidget(self.pusher_box)

        # Live preview card with solver tier badge, 4 KPI tiles, detail summary, and warnings
        self.preview_card = QFrame()
        self.preview_card.setStyleSheet(
            f"QFrame {{ background: {theme.BG_SURFACE_ALT}; "
            f"border: 1px solid {theme.BORDER_DEFAULT}; border-radius: 6px; }}"
        )
        card_layout = QVBoxLayout(self.preview_card)
        card_layout.setContentsMargins(10, 8, 10, 8)
        card_layout.setSpacing(6)

        tier_row = QHBoxLayout()
        tier_row.setSpacing(8)
        self.tier_badge = QLabel()
        badge_text, badge_css = _tier_pill_style(None)
        self.tier_badge.setText(badge_text)
        self.tier_badge.setStyleSheet(badge_css)
        tier_row.addWidget(self.tier_badge)
        self.voltage_badge = QLabel("")
        self.voltage_badge.setStyleSheet(
            f"color: {theme.TEXT_SECONDARY}; font-size: 11px; border: none;"
        )
        tier_row.addWidget(self.voltage_badge)
        tier_row.addStretch(1)
        card_layout.addLayout(tier_row)

        self._kpi_widget = QWidget()
        self._kpi_widget.setStyleSheet("background: transparent; border: none;")
        kpi_row = QHBoxLayout(self._kpi_widget)
        kpi_row.setContentsMargins(0, 0, 0, 0)
        kpi_row.setSpacing(6)
        t1, self.kpi_thrust = _metric_tile("Max Thrust", theme.TEXT_PRIMARY)
        t2, self.kpi_twr = _metric_tile("TWR / Hover", theme.CYAN)
        t3, self.kpi_current = _metric_tile("Peak Current", "#a78bfa")
        t4, self.kpi_mass = _metric_tile("Hardware Mass", theme.STATUS_PASS_TEXT)
        for tile in (t1, t2, t3, t4):
            kpi_row.addWidget(tile, 1)
        self._kpi_widget.setVisible(False)
        card_layout.addWidget(self._kpi_widget)

        self.preview_label = QLabel("No catalog components selected.")
        self.preview_label.setWordWrap(True)
        self.preview_label.setStyleSheet(
            f"color: {theme.TEXT_SECONDARY}; font-size: 11px; border: none;"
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

    def _with_browse(self, combo: QComboBox, category: str, target: str) -> QWidget:
        wrap = QWidget()
        row = QHBoxLayout(wrap)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(4)
        row.addWidget(combo, 1)
        btn = QPushButton("...")
        btn.setFixedWidth(30)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        btn.setToolTip(f"Browse {category}s in searchable spec table")
        btn.clicked.connect(
            lambda _c=False, cat=category, tgt=target: self.open_catalog_browser(cat, target=tgt)
        )
        row.addWidget(btn)
        return wrap

    def _on_combo_picked(self, index: int) -> None:
        if self._suppress:
            return
        combo_id = self.combo_picker.itemData(index)
        if combo_id:
            self.apply_bench_combo(str(combo_id), target="main")
        else:
            self._sync_combo_picker(self._solution.combo_id if self._solution is not None else None)

    def apply_bench_combo(self, combo_id: str, *, target: str = "main") -> bool:
        """Apply a published bench_combo to main or pusher propulsion fields."""
        combo = self._catalog.get(combo_id, category="bench_combo")
        if not isinstance(combo, BenchComboSpec):
            return False
        self._suppress = True
        try:
            if target == "pusher":
                _select_id(self.pusher_motor, combo.motor_id)
                _select_id(self.pusher_prop, combo.propeller_id)
                if combo.esc_id is not None:
                    _select_id(self.pusher_esc, combo.esc_id)
                self.pusher_box.setVisible(True)
                has_pack = bool(
                    _combo_id(self.batt_combo)
                    or self.cells_edit.text().strip()
                    or self.voltage_edit.text().strip()
                )
                if not has_pack:
                    power = resolve_combo_power(self._catalog, combo, None)
                    self.cells_edit.setText(
                        "" if power["battery_cells"] is None else str(power["battery_cells"])
                    )
                    self.voltage_edit.setText(
                        "" if power["voltage_v"] is None else f"{power['voltage_v']:g}"
                    )
            else:
                _select_id(self.motor_combo, combo.motor_id)
                _select_id(self.prop_combo, combo.propeller_id)
                if combo.esc_id is not None:
                    _select_id(self.esc_combo, combo.esc_id)
                power = resolve_combo_power(self._catalog, combo, _combo_id(self.batt_combo))
                if not power["keep_battery"]:
                    _select_id(self.batt_combo, None)
                    self.cells_edit.setText(
                        "" if power["battery_cells"] is None else str(power["battery_cells"])
                    )
                    self.voltage_edit.setText(
                        "" if power["voltage_v"] is None else f"{power['voltage_v']:g}"
                    )
        finally:
            self._suppress = False
        self._recompute()
        self.changed.emit()
        return True

    def open_catalog_browser(
        self, category: str = "bench_combo", *, target: str = "main"
    ) -> None:
        """Open the searchable, sortable CatalogBrowserDialog and apply any accepted pick."""
        comp = self.components_dict()
        pusher = self.pusher_dict()
        src = pusher if target == "pusher" else comp
        cells = comp.get("battery_cells")
        volt = comp.get("voltage_v")

        def _do_import_and_reload() -> Catalog:
            dlg_imp = ImportPartDialog(self._catalog, self)
            if dlg_imp.exec() == QDialog.DialogCode.Accepted:
                self.reload_catalog()
            return self._catalog

        dlg = CatalogBrowserDialog(
            self._catalog,
            initial_category=category,
            target=target,
            vehicle_type=self._vehicle_type,
            current_motor=src.get("motor"),
            current_esc=src.get("esc"),
            current_prop=src.get("propeller"),
            current_battery=comp.get("battery"),
            current_cells=cells if isinstance(cells, int) else None,
            current_voltage_v=volt if isinstance(volt, float) else None,
            on_import=_do_import_and_reload,
            parent=self,
        )
        if dlg.exec() != QDialog.DialogCode.Accepted or dlg.selected_entry is None:
            return
        cat = dlg.selected_category
        entry = dlg.selected_entry
        if cat == "bench_combo":
            self.apply_bench_combo(entry.id, target=target)
            return
        target_map = (
            {
                "motor": self.pusher_motor,
                "esc": self.pusher_esc,
                "propeller": self.pusher_prop,
            }
            if target == "pusher"
            else {
                "motor": self.motor_combo,
                "esc": self.esc_combo,
                "propeller": self.prop_combo,
                "battery": self.batt_combo,
            }
        )
        combo = target_map.get(cat or "")
        if combo is not None:
            _select_id(combo, entry.id)
            self._on_changed()

    def reload_catalog(self, extra_paths: list[Path] | None = None) -> None:
        if extra_paths is not None:
            self._extra_catalogs = list(extra_paths)
        try:
            self._catalog = load_catalog(self._extra_catalogs)
        except CatalogError:
            self._catalog = load_catalog()
        _populate_combo_picker(self.combo_picker, self._catalog)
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

    def _update_preview_kpis(self, sol: PropulsionSolution | None) -> None:
        tier = sol.tier if sol is not None else None
        badge_text, badge_css = _tier_pill_style(tier)
        self.tier_badge.setText(badge_text)
        self.tier_badge.setStyleSheet(badge_css)
        if sol is None:
            self.voltage_badge.setText("")
            self._kpi_widget.setVisible(False)
            return
        v_bits = []
        if sol.voltage_v is not None:
            v_bits.append(f"{sol.voltage_v:.1f} V")
        if sol.voltage_source:
            v_bits.append(sol.voltage_source)
        self.voltage_badge.setText(" · ".join(v_bits))

        if sol.total_max_thrust_n is not None and sol.max_thrust_per_rotor_n is not None:
            self.kpi_thrust.setText(
                f"{sol.total_max_thrust_n:.1f} N ({sol.max_thrust_per_rotor_n:.1f}/r)"
            )
        else:
            self.kpi_thrust.setText("—")

        if sol.twr is not None:
            ht = "—" if sol.hover_throttle is None else f"{sol.hover_throttle:.2f}"
            self.kpi_twr.setText(f"{sol.twr:.2f} · u≈{ht}")
        else:
            self.kpi_twr.setText("Enter mass" if self._mass_kg is None else "—")

        if sol.max_current_per_motor_a is not None:
            self.kpi_current.setText(f"{sol.max_current_per_motor_a:.1f} A/m")
        else:
            self.kpi_current.setText("—")

        if sol.propulsion_mass_kg is not None:
            self.kpi_mass.setText(f"{sol.propulsion_mass_kg:.2f} kg")
        else:
            self.kpi_mass.setText("—")
        self._kpi_widget.setVisible(True)

    def _sync_combo_picker(self, combo_id: str | None) -> None:
        self.combo_picker.blockSignals(True)
        if combo_id:
            idx = self.combo_picker.findData(combo_id)
            self.combo_picker.setCurrentIndex(max(idx, 0))
        else:
            self.combo_picker.setCurrentIndex(0)
        self.combo_picker.blockSignals(False)

    def _recompute(self) -> None:
        comp = self.components_dict()
        pusher = self.pusher_dict()
        if not comp and not pusher:
            self._solution = None
            self._pusher_solution = None
            self._update_preview_kpis(None)
            self._sync_combo_picker(None)
            self.preview_label.setText("No catalog components selected.")
            self.warning_label.setVisible(False)
            self.freeze_btn.setEnabled(False)
            return

        lines: list[str] = []
        warnings: list[str] = []

        self._solution = None
        has_main_hw = any(k in comp for k in ("motor", "esc", "propeller"))
        if comp and (has_main_hw or not pusher):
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

        self._update_preview_kpis(self._solution or self._pusher_solution)
        self._sync_combo_picker(self._solution.combo_id if self._solution is not None else None)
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
