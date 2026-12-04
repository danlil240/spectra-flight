"""Spec-rich propulsion catalog formatting, compatibility checks, and CatalogBrowserDialog."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QAbstractItemView,
    QButtonGroup,
    QCheckBox,
    QDialog,
    QDialogButtonBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSizePolicy,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import icons, theme
from spectra_flight.engine.catalog import (
    BatterySpec,
    BenchComboSpec,
    Catalog,
    CatalogEntry,
    CatalogError,
    EscSpec,
    MotorSpec,
    PropellerSpec,
    PropulsionSpec,
    solve_propulsion,
)
from spectra_flight.engine.catalog.solver import LIPO_NOMINAL_CELL_V

_BENCH_VOLTAGE_TOL = 0.15
_NOMINAL_CELL_TOL = 0.02

_ROLE_TAGS: tuple[tuple[str | None, str], ...] = (
    (None, "All"),
    ("multicopter", "Multicopter"),
    ("fixed_wing", "Fixed-Wing"),
    ("vtol", "VTOL"),
    ("fpv", "FPV"),
    ("heavy_lift", "Heavy Lift"),
)

_TAB_META: tuple[tuple[str, str], ...] = (
    ("bench_combo", "Bench Combos"),
    ("motor", "Motors"),
    ("esc", "ESCs"),
    ("propeller", "Propellers"),
    ("battery", "Batteries"),
)


def _cell_range_text(cells_min: int | None, cells_max: int | None) -> str:
    if cells_min is not None and cells_max is not None:
        return f"{cells_min}S" if cells_min == cells_max else f"{cells_min}–{cells_max}S"
    if cells_min is not None:
        return f"{cells_min}S+"
    if cells_max is not None:
        return f"≤{cells_max}S"
    return ""


def _nominal_cells_for_voltage(voltage_v: float) -> int | None:
    n = round(voltage_v / LIPO_NOMINAL_CELL_V)
    if n < 1:
        return None
    nom = n * LIPO_NOMINAL_CELL_V
    if abs(voltage_v - nom) / nom <= _NOMINAL_CELL_TOL:
        return n
    return None


def format_entry_choice(entry: CatalogEntry) -> str:
    """Format a catalog entry for searchable dropdowns, always ending in `[entry.id]`."""
    specs: list[str] = []
    if isinstance(entry, MotorSpec):
        specs.append(f"{entry.kv_rpm_v:g} KV")
        cells = _cell_range_text(entry.cells_min, entry.cells_max)
        if cells:
            specs.append(cells)
        specs.append(f"{entry.max_current_a:g}A")
        specs.append(f"{entry.mass_g:g}g")
    elif isinstance(entry, EscSpec):
        specs.append(f"{entry.max_current_a:g}A")
        cells = _cell_range_text(entry.cells_min, entry.cells_max)
        if cells:
            specs.append(cells)
        specs.append(f"{entry.mass_g:g}g")
    elif isinstance(entry, PropellerSpec):
        size = f"{entry.diameter_in:g}×{entry.pitch_in:g}″ {entry.blades}B"
        specs.append(size)
        if entry.material:
            specs.append(entry.material)
        if entry.mass_g is not None:
            specs.append(f"{entry.mass_g:g}g")
    elif isinstance(entry, BatterySpec):
        specs.append(f"{entry.cells_s}S {entry.chemistry.upper()}")
        specs.append(f"{entry.capacity_mah:g} mAh")
        specs.append(f"{entry.mass_g:g}g")
    if specs:
        return f"{entry.label}  ·  {' · '.join(specs)}  [{entry.id}]"
    return f"{entry.label}  [{entry.id}]"


def format_combo_choice(catalog: Catalog, combo: BenchComboSpec) -> str:
    """Format a bench-tested combo with motor/prop names, voltage, and peak thrust."""
    motor = catalog.get(combo.motor_id, category="motor")
    prop = catalog.get(combo.propeller_id, category="propeller")
    m_lbl = motor.label if motor is not None else combo.motor_id
    p_lbl = prop.label if prop is not None else combo.propeller_id
    nom_s = _nominal_cells_for_voltage(combo.voltage_v)
    v_str = f"{combo.voltage_v:g}V ({nom_s}S)" if nom_s is not None else f"{combo.voltage_v:g}V"
    max_t = max((pt.thrust_n for pt in combo.points), default=0.0)
    return f"{m_lbl} + {p_lbl}  ·  {v_str} · {max_t:.1f} N max  [{combo.id}]"


def resolve_combo_power(
    catalog: Catalog,
    combo: BenchComboSpec,
    current_battery_id: str | None,
) -> dict[str, Any]:
    """Decide how selecting a bench combo should update battery, cells, and voltage.

    - Keeps an existing battery if its nominal voltage is within +/-15% of `combo.voltage_v`.
    - Otherwise clears any mismatched battery and sets `battery_cells` when `combo.voltage_v`
      matches an integer LiPo nominal voltage `n * 3.7 V` within +/-2% AND lies inside the
      combo motor/ESC published cell range; else sets exact `voltage_v`.
    """
    if current_battery_id:
        batt = catalog.get(current_battery_id, category="battery")
        if isinstance(batt, BatterySpec) and combo.voltage_v > 0:
            rel = abs(batt.nominal_voltage_v - combo.voltage_v) / combo.voltage_v
            if rel <= _BENCH_VOLTAGE_TOL:
                return {"keep_battery": True, "battery_cells": None, "voltage_v": None}

    nom_s = _nominal_cells_for_voltage(combo.voltage_v)
    if nom_s is not None:
        in_range = True
        motor = catalog.get(combo.motor_id, category="motor")
        if isinstance(motor, MotorSpec):
            if motor.cells_min is not None and nom_s < motor.cells_min:
                in_range = False
            if motor.cells_max is not None and nom_s > motor.cells_max:
                in_range = False
        if combo.esc_id:
            esc = catalog.get(combo.esc_id, category="esc")
            if isinstance(esc, EscSpec) and not (esc.cells_min <= nom_s <= esc.cells_max):
                in_range = False
        if in_range:
            return {"keep_battery": False, "battery_cells": nom_s, "voltage_v": None}

    return {"keep_battery": False, "battery_cells": None, "voltage_v": float(combo.voltage_v)}


def _is_overload_warning(text: str) -> bool:
    low = text.lower()
    return "full-throttle" in low and "exceeds" in low


def _cells_or_voltage_in_range(
    cells_min: int | None,
    cells_max: int | None,
    cells: int | None,
    voltage_v: float | None,
) -> bool | None:
    if cells_min is None and cells_max is None:
        return None
    if cells is not None:
        lo = cells_min if cells_min is not None else 1
        hi = cells_max if cells_max is not None else 99
        return lo <= cells <= hi
    if voltage_v is not None:
        if cells_min is not None and voltage_v < cells_min * 3.0:
            return False
        if cells_max is not None and voltage_v > cells_max * 4.35:
            return False
        return True
    return None


def evaluate_compatibility(
    catalog: Catalog,
    entry: CatalogEntry,
    *,
    cells: int | None,
    voltage_v: float | None,
    motor_id: str | None,
    esc_id: str | None,
    prop_id: str | None,
    solver_cache: dict[tuple, tuple[bool, str]],
) -> tuple[bool, str]:
    """Evaluate compatibility of `entry` against the current selection context."""
    ref_v = (
        voltage_v
        if voltage_v is not None
        else (cells * LIPO_NOMINAL_CELL_V if cells is not None else None)
    )

    if isinstance(entry, MotorSpec):
        in_range = _cells_or_voltage_in_range(entry.cells_min, entry.cells_max, cells, voltage_v)
        if in_range is False:
            return (False, "⚠ Range")
        if prop_id:
            combos = catalog.find_combos(entry.id, prop_id)
            if combos and (
                ref_v is None
                or any(
                    c.voltage_v > 0 and abs(ref_v - c.voltage_v) / c.voltage_v <= _BENCH_VOLTAGE_TOL
                    for c in combos
                )
            ):
                return (True, "★ Bench")
        if in_range is True:
            tag = f"{cells}S" if cells is not None else f"{voltage_v:g}V"
            return (True, f"✓ Fits {tag}")
        return (True, "")

    if isinstance(entry, EscSpec):
        in_range = _cells_or_voltage_in_range(entry.cells_min, entry.cells_max, cells, voltage_v)
        if in_range is False:
            return (False, "⚠ Range")
        if in_range is True:
            tag = f"{cells}S" if cells is not None else f"{voltage_v:g}V"
            return (True, f"✓ Fits {tag}")
        return (True, "")

    if isinstance(entry, BatterySpec):
        lo, hi = 1, 99
        constrained = False
        if motor_id:
            m = catalog.get(motor_id, category="motor")
            if isinstance(m, MotorSpec):
                if m.cells_min is not None:
                    lo = max(lo, m.cells_min)
                    constrained = True
                if m.cells_max is not None:
                    hi = min(hi, m.cells_max)
                    constrained = True
        if esc_id:
            e = catalog.get(esc_id, category="esc")
            if isinstance(e, EscSpec):
                lo = max(lo, e.cells_min)
                hi = min(hi, e.cells_max)
                constrained = True
        if constrained:
            if lo <= entry.cells_s <= hi:
                return (True, f"✓ Fits {entry.cells_s}S")
            return (False, "⚠ Range")
        return (True, "")

    if isinstance(entry, PropellerSpec):
        if not motor_id or catalog.get(motor_id, category="motor") is None:
            return (True, "")
        valid_esc = esc_id if (esc_id and catalog.get(esc_id, category="esc") is not None) else None
        key = (motor_id, valid_esc, entry.id, cells, voltage_v)
        cached = solver_cache.get(key)
        if cached is not None:
            return cached
        try:
            sol = solve_propulsion(
                catalog,
                PropulsionSpec(
                    motor_id=motor_id,
                    esc_id=valid_esc,
                    propeller_id=entry.id,
                    battery_cells=cells,
                    voltage_v=voltage_v,
                ),
            )
        except (CatalogError, ValueError):
            res = (True, "")
        else:
            if sol.tier == "catalog_bench":
                res = (True, "★ Bench")
            elif any(_is_overload_warning(w) for w in sol.warnings):
                res = (False, "⚠ Limit")
            elif sol.tier == "catalog_derived":
                res = (True, "✓ OK")
            elif ref_v is None and catalog.find_combos(motor_id, entry.id):
                res = (True, "★ Bench")
            else:
                res = (True, "")
        solver_cache[key] = res
        return res

    if isinstance(entry, BenchComboSpec):
        if ref_v is not None and entry.voltage_v > 0:
            rel = abs(ref_v - entry.voltage_v) / entry.voltage_v
            if rel <= _BENCH_VOLTAGE_TOL:
                return (True, "✓ Voltage")
            return (False, "⚠ Voltage")
        return (True, "")

    return (True, "")


def _entry_tags(catalog: Catalog, entry: CatalogEntry) -> tuple[str, ...]:
    if isinstance(entry, BenchComboSpec):
        tags = list(entry.tags)
        motor = catalog.get(entry.motor_id, category="motor")
        prop = catalog.get(entry.propeller_id, category="propeller")
        if motor is not None:
            tags.extend(motor.tags)
        if prop is not None:
            tags.extend(prop.tags)
        return tuple(dict.fromkeys(tags))
    return entry.tags


def _search_haystack(catalog: Catalog, entry: CatalogEntry) -> str:
    parts = [
        entry.id,
        entry.brand,
        entry.model,
        entry.label,
        " ".join(entry.aliases),
        " ".join(_entry_tags(catalog, entry)),
        format_combo_choice(catalog, entry)
        if isinstance(entry, BenchComboSpec)
        else format_entry_choice(entry),
    ]
    return " ".join(parts).lower()


def _format_details(catalog: Catalog, entry: CatalogEntry) -> str:
    """Two-line datasheet detail readout for the bottom inspector strip."""
    extras: list[str] = [f"ID: {entry.id}"]
    if isinstance(entry, MotorSpec):
        if entry.stator_mm:
            extras.append(f"Stator {entry.stator_mm}")
        if entry.resistance_ohm is not None:
            extras.append(f"Rm {entry.resistance_ohm:.3f} Ω")
        if entry.no_load_current_a is not None:
            extras.append(f"I0 {entry.no_load_current_a:g} A")
        if entry.poles is not None:
            extras.append(f"{entry.poles}P")
        if entry.max_power_w is not None:
            extras.append(f"{entry.max_power_w:g} W max")
    elif isinstance(entry, EscSpec):
        if entry.burst_current_a is not None:
            extras.append(f"Burst {entry.burst_current_a:g} A")
        if entry.protocols:
            extras.append(f"Protocols: {', '.join(entry.protocols)}")
        extras.append(f"η {entry.efficiency:.2f}")
    elif isinstance(entry, PropellerSpec):
        if entry.ct0 is not None and entry.cq0 is not None:
            extras.append(
                f"Ct0={entry.ct0:.4f}, Cq0={entry.cq0:.5f} ({entry.coeff_source or 'coeff'})"
            )
        if entry.max_rpm is not None:
            extras.append(f"Max {entry.max_rpm:g} RPM")
        if entry.folding:
            extras.append("Folding")
    elif isinstance(entry, BatterySpec):
        if entry.c_rating is not None:
            extras.append(f"{entry.c_rating:g}C")
        if entry.effective_max_discharge_a is not None:
            extras.append(f"Max {entry.effective_max_discharge_a:g} A")
        if entry.internal_resistance_mohm is not None:
            extras.append(f"IR {entry.internal_resistance_mohm:g} mΩ")
        extras.append(f"{entry.nominal_voltage_v:.1f}V nom / {entry.full_voltage_v:.1f}V full")
    elif isinstance(entry, BenchComboSpec):
        max_t = max((pt.thrust_n for pt in entry.points), default=0.0)
        max_a = max((pt.current_a or 0.0 for pt in entry.points), default=0.0)
        extras.append(f"{len(entry.points)} bench points")
        extras.append(f"{max_t:.1f} N max")
        if max_a > 0:
            extras.append(f"{max_a:.1f} A peak")
        if entry.esc_id:
            extras.append(f"ESC: {entry.esc_id}")
    if entry.aliases:
        extras.append(f"Aliases: {', '.join(entry.aliases)}")
    line1 = "  ·  ".join(extras)
    line2 = entry.source_note or ""
    return f"{line1}\n{line2}" if line2 else line1


class _SortItem(QTableWidgetItem):
    """Table item that sorts numerically by `UserRole` key when present."""

    def __init__(
        self,
        text: str,
        sort_key: float | int | str | None = None,
        *,
        align_right: bool = False,
        color: str | None = None,
        mono: bool = False,
    ) -> None:
        super().__init__(text)
        self.setFlags(self.flags() & ~Qt.ItemFlag.ItemIsEditable)
        if sort_key is not None:
            self.setData(Qt.ItemDataRole.UserRole, sort_key)
        if align_right:
            self.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        if color:
            self.setForeground(QColor(color))
        if mono:
            self.setFont(theme.mono_font(9))

    def __lt__(self, other: QTableWidgetItem) -> bool:
        a = self.data(Qt.ItemDataRole.UserRole)
        b = other.data(Qt.ItemDataRole.UserRole)
        if a is not None and b is not None:
            if isinstance(a, int | float) and isinstance(b, int | float):
                return float(a) < float(b)
            return str(a).lower() < str(b).lower()
        return super().__lt__(other)


def _badge_color(badge: str) -> str | None:
    if badge.startswith("★"):
        return theme.CYAN
    if badge.startswith("✓"):
        return theme.STATUS_PASS_TEXT
    if badge.startswith("⚠"):
        return theme.STATUS_WARN_TEXT
    return theme.TEXT_MUTED


class CatalogBrowserDialog(QDialog):
    """Tabbed, searchable, sortable propulsion hardware catalog picker."""

    def __init__(
        self,
        catalog: Catalog,
        *,
        initial_category: str = "bench_combo",
        target: str = "main",
        vehicle_type: str | None = None,
        current_motor: str | None = None,
        current_esc: str | None = None,
        current_prop: str | None = None,
        current_battery: str | None = None,
        current_cells: int | None = None,
        current_voltage_v: float | None = None,
        on_import: Callable[[], Catalog] | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._catalog = catalog
        self._target = target
        self._vehicle_type = vehicle_type
        self._current_motor = current_motor
        self._current_esc = current_esc
        self._current_prop = current_prop
        self._current_battery = current_battery
        self._current_cells = current_cells
        self._current_voltage_v = current_voltage_v
        self._on_import = on_import
        self._active_tag: str | None = None
        self._solver_cache: dict[tuple, tuple[bool, str]] = {}
        self._row_entries: dict[str, list[CatalogEntry]] = {}
        self.selected_category: str | None = None
        self.selected_entry: CatalogEntry | None = None

        self.setWindowTitle(
            "Propulsion Catalog — Pusher"
            if target == "pusher"
            else "Propulsion Hardware Catalog"
        )
        self.resize(900, 580)

        root = QVBoxLayout(self)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(10)

        # ── Search & compatibility filter bar ────────────────────────────
        top_row = QHBoxLayout()
        top_row.setSpacing(10)
        self.search_edit = QLineEdit()
        self.search_edit.setPlaceholderText(
            "Search brand, model, KV, cells, diameter, tags, or ID..."
        )
        self.search_edit.setClearButtonEnabled(True)
        self.search_edit.addAction(
            icons.icon("search", theme.TEXT_MUTED, 14),
            QLineEdit.ActionPosition.LeadingPosition,
        )
        self.search_edit.textChanged.connect(self._refresh_tables)
        top_row.addWidget(self.search_edit, 1)

        self.compatible_check = QCheckBox("Compatible with current selection")
        self.compatible_check.setToolTip(
            "Filter to hardware matching the selected pack voltage/cells and motor without "
            "electrical or tip-Mach overloads."
        )
        self.compatible_check.toggled.connect(self._refresh_tables)
        top_row.addWidget(self.compatible_check)
        root.addLayout(top_row)

        # ── Role / vehicle tag pills ─────────────────────────────────────
        tag_row = QHBoxLayout()
        tag_row.setSpacing(5)
        tag_lbl = QLabel("Filter:")
        tag_lbl.setStyleSheet(f"color: {theme.TEXT_MUTED}; font-size: 11px;")
        tag_row.addWidget(tag_lbl)

        self._tag_group = QButtonGroup(self)
        self._tag_group.setExclusive(True)
        for tag_key, label in _ROLE_TAGS:
            btn = QToolButton()
            btn.setText(label)
            btn.setCheckable(True)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setProperty("chip", True)
            btn.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Fixed)
            if tag_key is None:
                btn.setChecked(True)
            btn.clicked.connect(lambda _c=False, t=tag_key: self._set_tag(t))
            self._tag_group.addButton(btn)
            tag_row.addWidget(btn)
        tag_row.addStretch(1)
        root.addLayout(tag_row)

        # ── Category tabs & sortable tables ──────────────────────────────
        self.tabs = QTabWidget()
        self.tables: dict[str, QTableWidget] = {}
        self._categories: list[str] = []
        for cat_key, title in _TAB_META:
            if target == "pusher" and cat_key == "battery":
                continue
            table = self._make_table(cat_key)
            table.itemSelectionChanged.connect(self._update_details)
            table.cellDoubleClicked.connect(lambda _r, _c: self._accept_current())
            self.tables[cat_key] = table
            self._categories.append(cat_key)
            self.tabs.addTab(table, title)
        self.tabs.currentChanged.connect(lambda _idx: self._update_details())
        root.addWidget(self.tabs, 1)

        # ── Bottom datasheet inspector strip ─────────────────────────────
        detail_frame = QFrame()
        detail_frame.setStyleSheet(
            f"QFrame {{ background-color: {theme.BG_SURFACE_ALT}; "
            f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 6px; }}"
        )
        d_lay = QVBoxLayout(detail_frame)
        d_lay.setContentsMargins(10, 7, 10, 7)
        self.details_label = QLabel(
            "Select a component to inspect full specs, or double-click to pick."
        )
        self.details_label.setWordWrap(True)
        self.details_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.details_label.setStyleSheet(
            f"color: {theme.TEXT_SECONDARY}; font-size: 11px; border: none;"
        )
        d_lay.addWidget(self.details_label)
        root.addWidget(detail_frame)

        # ── Footer buttons ───────────────────────────────────────────────
        footer = QHBoxLayout()
        footer.setSpacing(8)
        self.import_btn = QPushButton("Import Custom Part...")
        self.import_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.import_btn.setVisible(on_import is not None)
        self.import_btn.clicked.connect(self._trigger_import)
        footer.addWidget(self.import_btn)
        footer.addStretch(1)

        self.buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Cancel)
        self.select_btn = self.buttons.addButton("Select", QDialogButtonBox.ButtonRole.AcceptRole)
        self.select_btn.setProperty("accent", True)
        self.select_btn.setEnabled(False)
        self.select_btn.clicked.connect(self._accept_current)
        self.buttons.rejected.connect(self.reject)
        footer.addWidget(self.buttons)
        root.addLayout(footer)

        self._refresh_tables()
        if initial_category in self._categories:
            self.tabs.setCurrentIndex(self._categories.index(initial_category))
        self._update_details()

    @staticmethod
    def _headers_for(category: str) -> list[str]:
        if category == "bench_combo":
            return ["Motor", "Propeller", "Voltage", "Max Thrust", "Peak A", "ESC", "Match"]
        if category == "motor":
            return ["Brand & Model", "KV", "Cells", "Max A", "Mass", "Stator", "Match", "Tags"]
        if category == "esc":
            return ["Brand & Model", "Max A", "Burst A", "Cells", "Mass", "Match", "Protocols"]
        if category == "propeller":
            return ["Brand & Model", "Size (D×P″)", "Blades", "Material", "Mass", "Coeffs", "Match"]
        return ["Brand & Model", "Cells", "Chem", "Capacity", "Max A", "Mass", "Match"]

    def _make_table(self, category: str) -> QTableWidget:
        headers = self._headers_for(category)
        table = QTableWidget(0, len(headers))
        table.setHorizontalHeaderLabels(headers)
        table.verticalHeader().setVisible(False)
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        table.setAlternatingRowColors(True)
        table.horizontalHeader().setSortIndicator(-1, Qt.SortOrder.AscendingOrder)
        table.setSortingEnabled(True)
        table.horizontalHeader().setStretchLastSection(True)
        return table

    def _set_tag(self, tag: str | None) -> None:
        self._active_tag = tag
        self._refresh_tables()

    def _active_cells(self) -> int | None:
        if self._current_cells is not None:
            return self._current_cells
        if self._current_battery:
            b = self._catalog.get(self._current_battery, category="battery")
            if isinstance(b, BatterySpec):
                return b.cells_s
        return None

    def _active_voltage(self) -> float | None:
        if self._current_voltage_v is not None:
            return self._current_voltage_v
        if self._current_battery:
            b = self._catalog.get(self._current_battery, category="battery")
            if isinstance(b, BatterySpec):
                return b.nominal_voltage_v
        return None

    def _refresh_tables(self) -> None:
        tokens = [t.lower() for t in self.search_edit.text().strip().split() if t]
        tag = self._active_tag
        compat_only = self.compatible_check.isChecked()
        cells = self._active_cells()
        voltage_v = self._active_voltage()
        bench_motors = {c.motor_id for c in self._catalog.list(category="bench_combo")}

        for idx, cat_key in enumerate(self._categories):
            table = self.tables[cat_key]
            prev_sort_col = table.horizontalHeader().sortIndicatorSection()
            prev_sort_order = table.horizontalHeader().sortIndicatorOrder()
            table.setSortingEnabled(False)
            table.setRowCount(0)

            rows: list[tuple[int, CatalogEntry, str]] = []
            for entry in self._catalog.list(category=cat_key):
                if tag is not None and tag not in _entry_tags(self._catalog, entry):
                    continue
                if tokens:
                    hay = _search_haystack(self._catalog, entry)
                    if not all(tok in hay for tok in tokens):
                        continue
                ok, badge = evaluate_compatibility(
                    self._catalog,
                    entry,
                    cells=cells,
                    voltage_v=voltage_v,
                    motor_id=self._current_motor,
                    esc_id=self._current_esc,
                    prop_id=self._current_prop,
                    solver_cache=self._solver_cache,
                )
                if compat_only and not ok:
                    continue
                if (
                    isinstance(entry, MotorSpec)
                    and not badge
                    and not self._current_prop
                    and entry.id in bench_motors
                ):
                    badge = "★ Bench"
                prio = 0 if badge.startswith("★") else (1 if ok else 2)
                rows.append((prio, entry, badge))

            if cat_key == "propeller" and self._current_motor:
                rows.sort(key=lambda item: (item[0], item[1].diameter_in, item[1].id))

            self._row_entries[cat_key] = [entry for _, entry, _ in rows]
            for r, (_prio, entry, badge) in enumerate(rows):
                table.insertRow(r)
                items = self._build_row_items(cat_key, entry, badge)
                items[0].setData(Qt.ItemDataRole.UserRole + 1, entry)
                for col, item in enumerate(items):
                    table.setItem(r, col, item)

            table.resizeColumnsToContents()
            table.horizontalHeader().setSortIndicator(-1, Qt.SortOrder.AscendingOrder)
            table.setSortingEnabled(True)
            if prev_sort_col >= 0:
                table.sortItems(prev_sort_col, prev_sort_order)
            base_title = dict(_TAB_META)[cat_key]
            self.tabs.setTabText(idx, f"{base_title} ({len(rows)})")
        self._update_details()

    def _build_row_items(
        self, category: str, entry: CatalogEntry, badge: str
    ) -> list[QTableWidgetItem]:
        b_col = _badge_color(badge)
        if category == "bench_combo" and isinstance(entry, BenchComboSpec):
            m = self._catalog.get(entry.motor_id, category="motor")
            p = self._catalog.get(entry.propeller_id, category="propeller")
            e = self._catalog.get(entry.esc_id, category="esc") if entry.esc_id else None
            max_t = max((pt.thrust_n for pt in entry.points), default=0.0)
            max_a = max((pt.current_a or 0.0 for pt in entry.points), default=0.0)
            nom_s = _nominal_cells_for_voltage(entry.voltage_v)
            v_txt = f"{entry.voltage_v:g}V ({nom_s}S)" if nom_s else f"{entry.voltage_v:g}V"
            m_lbl = m.label if m else entry.motor_id
            p_lbl = p.label if p else entry.propeller_id
            peak_a_txt = f"{max_a:.1f} A" if max_a > 0 else "—"
            return [
                _SortItem(m_lbl, m_lbl),
                _SortItem(p_lbl, p_lbl),
                _SortItem(v_txt, entry.voltage_v, align_right=True, mono=True),
                _SortItem(f"{max_t:.1f} N", max_t, align_right=True, mono=True),
                _SortItem(peak_a_txt, max_a, align_right=True, mono=True),
                _SortItem(e.label if e else (entry.esc_id or "—")),
                _SortItem(badge or "★ Bench", badge or "★", color=b_col or theme.CYAN),
            ]
        if category == "motor" and isinstance(entry, MotorSpec):
            cells_txt = _cell_range_text(entry.cells_min, entry.cells_max) or "—"
            max_a_txt = f"{entry.max_current_a:g} A"
            return [
                _SortItem(entry.label, entry.label),
                _SortItem(f"{entry.kv_rpm_v:g}", entry.kv_rpm_v, align_right=True, mono=True),
                _SortItem(cells_txt, entry.cells_max or entry.cells_min or 0, mono=True),
                _SortItem(max_a_txt, entry.max_current_a, align_right=True, mono=True),
                _SortItem(f"{entry.mass_g:g} g", entry.mass_g, align_right=True, mono=True),
                _SortItem(entry.stator_mm or "—", entry.stator_mm or "", mono=True),
                _SortItem(badge or "—", badge, color=b_col),
                _SortItem(", ".join(entry.tags[:3])),
            ]
        if category == "esc" and isinstance(entry, EscSpec):
            cells_txt = _cell_range_text(entry.cells_min, entry.cells_max)
            burst = f"{entry.burst_current_a:g} A" if entry.burst_current_a is not None else "—"
            max_a_txt = f"{entry.max_current_a:g} A"
            return [
                _SortItem(entry.label, entry.label),
                _SortItem(max_a_txt, entry.max_current_a, align_right=True, mono=True),
                _SortItem(burst, entry.burst_current_a or 0.0, align_right=True, mono=True),
                _SortItem(cells_txt, entry.cells_max, mono=True),
                _SortItem(f"{entry.mass_g:g} g", entry.mass_g, align_right=True, mono=True),
                _SortItem(badge or "—", badge, color=b_col),
                _SortItem(", ".join(entry.protocols[:3]) or "—"),
            ]
        if category == "propeller" and isinstance(entry, PropellerSpec):
            mass_txt = f"{entry.mass_g:g} g" if entry.mass_g is not None else "—"
            coeff = "Ct0/Cq0" if (entry.ct0 is not None and entry.cq0 is not None) else "—"
            coeff_col = theme.STATUS_PASS_TEXT if coeff != "—" else theme.TEXT_MUTED
            return [
                _SortItem(entry.label, entry.label),
                _SortItem(
                    f"{entry.diameter_in:g}×{entry.pitch_in:g}″",
                    entry.diameter_in * 100.0 + entry.pitch_in,
                    align_right=True,
                    mono=True,
                ),
                _SortItem(f"{entry.blades}B", entry.blades, align_right=True, mono=True),
                _SortItem(entry.material or "—"),
                _SortItem(mass_txt, entry.mass_g or 0.0, align_right=True, mono=True),
                _SortItem(coeff, coeff, color=coeff_col),
                _SortItem(badge or "—", badge, color=b_col),
            ]
        assert isinstance(entry, BatterySpec)
        max_a = entry.effective_max_discharge_a
        cap_txt = f"{entry.capacity_mah:g} mAh"
        max_a_txt = f"{max_a:g} A" if max_a is not None else "—"
        return [
            _SortItem(entry.label, entry.label),
            _SortItem(f"{entry.cells_s}S", entry.cells_s, align_right=True, mono=True),
            _SortItem(entry.chemistry.upper()),
            _SortItem(cap_txt, entry.capacity_mah, align_right=True, mono=True),
            _SortItem(max_a_txt, max_a or 0.0, align_right=True, mono=True),
            _SortItem(f"{entry.mass_g:g} g", entry.mass_g, align_right=True, mono=True),
            _SortItem(badge or "—", badge, color=b_col),
        ]

    def _current_selection(self) -> tuple[str, CatalogEntry] | None:
        idx = self.tabs.currentIndex()
        if idx < 0 or idx >= len(self._categories):
            return None
        cat_key = self._categories[idx]
        table = self.tables[cat_key]
        row = table.currentRow()
        if row < 0:
            return None
        item = table.item(row, 0)
        if item is None:
            return None
        entry = item.data(Qt.ItemDataRole.UserRole + 1)
        if entry is None:
            return None
        return (cat_key, entry)

    def _update_details(self) -> None:
        sel = self._current_selection()
        if sel is None:
            self.details_label.setText(
                "Select a component to inspect full specs, or double-click to pick."
            )
            self.select_btn.setEnabled(False)
            return
        _cat, entry = sel
        self.details_label.setText(_format_details(self._catalog, entry))
        self.select_btn.setEnabled(True)

    def _accept_current(self) -> None:
        sel = self._current_selection()
        if sel is None:
            return
        self.selected_category, self.selected_entry = sel
        self.accept()

    def _trigger_import(self) -> None:
        if self._on_import is None:
            return
        self._catalog = self._on_import()
        self._solver_cache.clear()
        self._refresh_tables()
