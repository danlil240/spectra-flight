"""FindingsPanel: the summary block and the findings tree, grouped by job."""

from __future__ import annotations

from PySide6.QtCore import QModelIndex, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import QColor, QIcon, QPixmap, QResizeEvent, QStandardItem, QStandardItemModel
from PySide6.QtWidgets import (
    QAbstractItemView,
    QFormLayout,
    QGroupBox,
    QLabel,
    QScrollArea,
    QSizePolicy,
    QTreeView,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.engine.formatting import entry_text, limit_text, value_text
from spectra_flight.engine.results import JOBS, LEVELS, Finding, Results

COLUMNS = ("Finding", "Level", "Value", "Limit")
_LEVEL_COLORS = {"fail": "#c62828", "warning": "#e08a00", "info": "#1565c0", "pass": "#2e7d32"}
NOT_APPLICABLE = "Not applicable"
_MARKER_SIZE = 10
_SUMMARY_SHARE = 3  # the summary block takes at most 1/_SUMMARY_SHARE of the panel's height
_SUMMARY_MIN_HEIGHT = 72
TUNING_GROUPS = {
    "hover": "Hover",
    "cruise": "Cruise",
    "transition": "Transition",
    "rate": "Rate",
    "attitude": "Attitude",
    "velocity": "Velocity",
    "position": "Position",
    "tecs": "TECS",
    "oscillation": "Oscillation",
    "limits": "Limits",
    "noise": "Noise",
}

# Within a tuning group the axes read in their natural order, then anything else (motors,
# torque); the engine's id order is alphabetical (pitch, roll, yaw).
AXIS_ORDER = ("roll", "pitch", "yaw", "north", "east", "down")


def _axis_rank(f: Finding) -> int:
    for part in f.id.split(".")[2:]:
        if part in AXIS_ORDER:
            return AXIS_ORDER.index(part)
    return len(AXIS_ORDER)


class FindingsPanel(QWidget):
    """Summary form above a tree: jobs, each with its findings, failures first."""

    finding_selected = QtSignal(object)  # Finding

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._icons: dict[str, QIcon] = {}
        self._items: dict[str, QStandardItem] = {}  # finding id -> its first-column item

        self._summary_box = QGroupBox("Summary")
        self._summary_form = QFormLayout(self._summary_box)
        self._summary_form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        self._summary_form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.DontWrapRows)
        # Many rows, so the block scrolls inside a capped height (see resizeEvent) and the
        # findings tree keeps the rest of the panel.
        self._summary_scroll = QScrollArea()
        self._summary_scroll.setWidgetResizable(True)
        self._summary_scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        self._summary_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._summary_scroll.setSizeAdjustPolicy(QScrollArea.SizeAdjustPolicy.AdjustToContents)
        self._summary_scroll.setWidget(self._summary_box)
        self._summary_scroll.hide()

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
        layout.addWidget(self._summary_scroll)
        layout.addWidget(self.tree, 1)

    def resizeEvent(self, event: QResizeEvent) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._summary_scroll.setMaximumHeight(
            max(_SUMMARY_MIN_HEIGHT, self.height() // _SUMMARY_SHARE)
        )

    # ── Public API ───────────────────────────────────────────────────────

    def set_results(self, results: Results) -> None:
        self.clear()
        self._fill_summary(results)
        for job in JOBS:
            found = [f for f in results.findings if f.job == job]
            if not found:
                continue
            if job == "crash":
                ranks = {
                    s["key"]: int(s["rank"])
                    for s in (results.crash or {}).get("suspects", ())
                }

                def _crash_key(f: Finding, ranks: dict[str, int] = ranks) -> tuple[int, str]:
                    if f.id in ("crash.status", "crash.onset"):
                        return (0, f.id)
                    if f.id.startswith("crash.suspect."):
                        return (ranks.get(f.id.removeprefix("crash.suspect."), 50), f.id)
                    if f.id == "crash.timeline":
                        return (100, f.id)
                    if f.id == "crash.ruled_out":
                        return (110, f.id)
                    return (120, f.id)

                found.sort(key=_crash_key)
                worst = min(found, key=lambda f: LEVELS.index(f.level)).level
            else:
                found.sort(key=lambda f: LEVELS.index(f.level))  # stable: failures first
                worst = found[0].level
            group = self._row(job.capitalize(), worst)
            if job == "tuning":
                self._fill_tuning(group[0], found)
            else:
                for f in found:
                    group[0].appendRow(self._finding_row(f))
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
        findings: list[Finding] = []

        def walk(parent: QModelIndex) -> None:
            for r in range(self._model.rowCount(parent)):
                index = self._model.index(r, 0, parent)
                data = index.data(Qt.ItemDataRole.UserRole)
                if isinstance(data, Finding):
                    findings.append(data)
                walk(index)

        walk(QModelIndex())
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
        self._summary_scroll.hide()

    def select_finding(self, finding_id: str) -> bool:
        """Select a finding by id (emits finding_selected); False when there is no such id."""
        item = self._items.get(finding_id)
        if item is None:
            return False
        self.tree.setCurrentIndex(item.index())
        return True

    # ── Building ─────────────────────────────────────────────────────────

    def _finding_row(self, f: Finding) -> list[QStandardItem]:
        row = self._row(f.title, f.level, value_text(f), limit_text(f), f.detail)
        row[0].setData(f, Qt.ItemDataRole.UserRole)
        self._items[f.id] = row[0]
        return row

    def _fill_tuning(self, job_item: QStandardItem, found: list[Finding]) -> None:
        """Tuning findings under one group per loop (the id's second part), then loose ones."""
        by_part: dict[str, list[Finding]] = {}
        loose: list[Finding] = []
        for f in found:  # already failures first
            parts = f.id.split(".")
            if len(parts) > 2:
                by_part.setdefault(parts[1], []).append(f)
            else:
                loose.append(f)
        known = [p for p in TUNING_GROUPS if p in by_part]
        others = sorted(p for p in by_part if p not in TUNING_GROUPS)
        for part in known + others:
            # failures first, then axes in natural order; stable, so ids order the rest
            members = sorted(by_part[part], key=lambda f: (LEVELS.index(f.level), _axis_rank(f)))
            title = TUNING_GROUPS.get(part, part.capitalize())
            group = self._row(title, members[0].level)
            for f in members:
                group[0].appendRow(self._finding_row(f))
            job_item.appendRow(group)
        for f in loose:
            job_item.appendRow(self._finding_row(f))

    def _fill_summary(self, results: Results) -> None:
        for entry in results.summary.values():
            value = QLabel(entry_text(entry))
            value.setWordWrap(True)  # a long "not checked" list wraps instead of widening the panel
            value.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            self._summary_form.addRow(f"{entry['label']}:", value)
        self._summary_scroll.setVisible(bool(results.summary))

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
