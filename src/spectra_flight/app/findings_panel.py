"""FindingsPanel: the summary block and the findings tree, grouped by job."""

from __future__ import annotations

from PySide6.QtCore import QModelIndex, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import QColor, QIcon, QPixmap, QStandardItem, QStandardItemModel
from PySide6.QtWidgets import (
    QAbstractItemView,
    QFormLayout,
    QGroupBox,
    QLabel,
    QTreeView,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.engine.results import JOBS, LEVELS, Finding, Results

COLUMNS = ("Finding", "Level", "Value", "Limit")
_LEVEL_COLORS = {"fail": "#c62828", "warning": "#e08a00", "info": "#1565c0", "pass": "#2e7d32"}
NOT_APPLICABLE = "Not applicable"
_MARKER_SIZE = 10


def _number(value: float) -> str:
    if float(value).is_integer() and abs(value) < 1e9:
        return str(int(value))
    return f"{value:.4g}"


def _scalar(value: float | str) -> str:
    return value if isinstance(value, str) else _number(value)


def value_text(f: Finding) -> str:
    return "" if f.value is None else f"{_number(f.value)} {f.unit}".strip()


def limit_text(f: Finding) -> str:
    if f.limit is None:
        return ""
    sign = {"max": "<= ", "min": ">= "}.get(f.limit_kind or "", "")
    return f"{sign}{_number(f.limit)} {f.unit}".strip()


class FindingsPanel(QWidget):
    """Summary form above a tree: jobs, each with its findings, failures first."""

    finding_selected = QtSignal(object)  # Finding

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._icons: dict[str, QIcon] = {}
        self._items: dict[str, QStandardItem] = {}  # finding id -> its first-column item

        self._summary_box = QGroupBox("Summary")
        self._summary_form = QFormLayout(self._summary_box)
        self._summary_box.hide()

        self._model = QStandardItemModel(self)
        self._model.setHorizontalHeaderLabels(list(COLUMNS))
        self.tree = QTreeView()
        self.tree.setModel(self._model)
        self.tree.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.tree.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.tree.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.tree.setUniformRowHeights(True)
        self.tree.setAlternatingRowColors(True)
        self.tree.setTextElideMode(Qt.TextElideMode.ElideRight)
        self.tree.selectionModel().currentChanged.connect(self._on_current_changed)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self._summary_box)
        layout.addWidget(self.tree, 1)

    # ── Public API ───────────────────────────────────────────────────────

    def set_results(self, results: Results) -> None:
        self.clear()
        self._fill_summary(results)
        for job in JOBS:
            found = [f for f in results.findings if f.job == job]
            if not found:
                continue
            found.sort(key=lambda f: LEVELS.index(f.level))  # stable: failures first
            group = self._row(job.capitalize(), found[0].level)
            for f in found:
                row = self._row(f.title, f.level, value_text(f), limit_text(f), f.detail)
                row[0].setData(f, Qt.ItemDataRole.UserRole)
                self._items[f.id] = row[0]
                group[0].appendRow(row)
            self._model.appendRow(group)
        if results.not_applicable:
            group = self._row(NOT_APPLICABLE)
            for item in results.not_applicable:
                reason = item.get("reason", "")
                row = self._row(f"{item['analyzer']}: {reason}", tooltip=reason)
                group[0].appendRow(row)
            self._model.appendRow(group)
        self.tree.expandAll()
        for column in range(len(COLUMNS)):
            self.tree.resizeColumnToContents(column)

    def first_needing_attention(self) -> Finding | None:
        """First failure in display order, else the first warning; None when there is neither."""
        ordered = [
            self._model.index(r, 0, group).data(Qt.ItemDataRole.UserRole)
            for g in range(self._model.rowCount())
            for group in [self._model.index(g, 0)]
            for r in range(self._model.rowCount(group))
        ]
        findings = [f for f in ordered if isinstance(f, Finding)]
        for level in ("fail", "warning"):
            for f in findings:
                if f.level == level:
                    return f
        return None

    def clear(self) -> None:
        self._model.removeRows(0, self._model.rowCount())
        self._items.clear()
        while self._summary_form.rowCount():
            self._summary_form.removeRow(0)
        self._summary_box.hide()

    def select_finding(self, finding_id: str) -> bool:
        """Select a finding by id (emits finding_selected); False when there is no such id."""
        item = self._items.get(finding_id)
        if item is None:
            return False
        self.tree.setCurrentIndex(item.index())
        return True

    # ── Building ─────────────────────────────────────────────────────────

    def _fill_summary(self, results: Results) -> None:
        for entry in results.summary.values():
            text = f"{_scalar(entry['value'])} {entry.get('unit', '')}".strip()
            value = QLabel(text)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            self._summary_form.addRow(f"{entry['label']}:", value)
        self._summary_box.setVisible(bool(results.summary))

    def _marker(self, level: str) -> QIcon:
        icon = self._icons.get(level)
        if icon is None:
            pixmap = QPixmap(_MARKER_SIZE, _MARKER_SIZE)
            pixmap.fill(QColor(_LEVEL_COLORS[level]))
            icon = self._icons[level] = QIcon(pixmap)
        return icon

    def _row(
        self,
        title: str,
        level: str | None = None,
        value: str = "",
        limit: str = "",
        tooltip: str = "",
    ) -> list[QStandardItem]:
        """One tree row; the level word sits next to its colored marker, never color alone."""
        cells = [QStandardItem(title), QStandardItem(level or ""), QStandardItem(value)]
        cells.append(QStandardItem(limit))
        if level is not None:
            cells[1].setIcon(self._marker(level))
        for cell in cells:
            cell.setEditable(False)
            if tooltip:
                cell.setToolTip(tooltip)
        return cells

    # ── Selection ────────────────────────────────────────────────────────

    def _on_current_changed(self, current: QModelIndex, _previous: QModelIndex) -> None:
        if not current.isValid():
            return
        finding = current.siblingAtColumn(0).data(Qt.ItemDataRole.UserRole)
        if isinstance(finding, Finding):
            self.finding_selected.emit(finding)
