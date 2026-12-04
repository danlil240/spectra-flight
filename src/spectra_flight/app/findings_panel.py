"""FindingsPanel: Mission Summary card, search/filter chips, and pill-badged findings tree."""

from __future__ import annotations

from PySide6.QtCore import QModelIndex, QRectF, QSize, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import (
    QColor,
    QFont,
    QIcon,
    QPainter,
    QPen,
    QResizeEvent,
    QStandardItem,
    QStandardItemModel,
)
from PySide6.QtWidgets import (
    QAbstractItemView,
    QButtonGroup,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QScrollArea,
    QSizePolicy,
    QStyledItemDelegate,
    QStyleOptionViewItem,
    QToolButton,
    QTreeView,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import icons, theme
from spectra_flight.engine.formatting import entry_text, limit_text, value_text
from spectra_flight.engine.results import JOBS, LEVELS, Finding, Results

COLUMNS = ("Finding", "Level", "Value", "Limit")
_LEVEL_COLORS = {
    "fail": theme.STATUS_FAIL,
    "warning": theme.STATUS_WARN,
    "info": theme.STATUS_INFO,
    "pass": theme.STATUS_PASS,
}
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


class _LevelBadgeDelegate(QStyledItemDelegate):
    """Paints a modern rounded status pill for the Level column."""

    def paint(
        self, painter: QPainter, option: QStyleOptionViewItem, index: QModelIndex
    ) -> None:
        level = str(index.data(Qt.ItemDataRole.DisplayRole) or "").strip().lower()
        if level not in theme.LEVEL_STYLES:
            super().paint(painter, option, index)
            return

        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        # Let Qt draw the row selection/hover background first without text/icon
        opt = QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        opt.text = ""
        opt.icon = QIcon()
        style = opt.widget.style() if opt.widget is not None else None
        if style is not None:
            style.drawControl(style.ControlElement.CE_ItemViewItem, opt, painter, opt.widget)

        dot_hex, text_hex, bg_hex, border_hex = theme.LEVEL_STYLES[level]
        font = QFont(option.font)
        font.setPointSize(max(8, font.pointSize() - 1))
        font.setWeight(QFont.Weight.DemiBold)
        painter.setFont(font)

        label = level.upper()
        fm = painter.fontMetrics()
        pill_h = min(20.0, float(option.rect.height() - 4))
        dot_d = 6.0
        text_w = float(fm.horizontalAdvance(label))
        pill_w = min(float(option.rect.width() - 6), 8.0 + dot_d + 5.0 + text_w + 8.0)
        x = float(option.rect.left() + 4)
        y = float(option.rect.top()) + (float(option.rect.height()) - pill_h) / 2.0
        pill = QRectF(x, y, pill_w, pill_h)

        painter.setBrush(QColor(bg_hex))
        painter.setPen(QPen(QColor(border_hex), 1.0))
        painter.drawRoundedRect(pill, pill_h / 2.0, pill_h / 2.0)

        # Glowing status dot
        dot_x = x + 7.0
        dot_y = y + (pill_h - dot_d) / 2.0
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(dot_hex))
        painter.drawEllipse(QRectF(dot_x, dot_y, dot_d, dot_d))

        # Status text
        text_rect = QRectF(dot_x + dot_d + 5.0, y, max(0.0, pill_w - (dot_d + 18.0)), pill_h)
        painter.setPen(QColor(text_hex))
        painter.drawText(
            text_rect,
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
            label,
        )
        painter.restore()

    def sizeHint(self, option: QStyleOptionViewItem, index: QModelIndex) -> QSize:
        base = super().sizeHint(option, index)
        return QSize(max(base.width(), 86), max(base.height(), 26))


class _FilterChip(QToolButton):
    """Compact pill toggle button whose size tracks its text cleanly without style bloat."""

    def __init__(self, label: str, chip_kind: str | bool, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setText(label)
        self.setCheckable(True)
        self.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextOnly)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setProperty("chip", chip_kind)
        self.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Fixed)

    def sizeHint(self) -> QSize:  # noqa: N802
        w = self.fontMetrics().horizontalAdvance(self.text()) + 22
        return QSize(max(36, w), 24)

    def minimumSizeHint(self) -> QSize:  # noqa: N802
        return QSize(min(self.sizeHint().width(), 68), 24)


class FindingsPanel(QWidget):
    """Mission Summary card above a searchable, severity-filterable tree of findings."""

    finding_selected = QtSignal(object)  # Finding

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._icons: dict[str, QIcon] = {}
        self._items: dict[str, QStandardItem] = {}  # finding id -> its first-column item
        self._active_level: str | None = None  # None = All

        self._summary_box = QGroupBox("Mission Summary")
        self._summary_form = QFormLayout(self._summary_box)
        self._summary_form.setContentsMargins(10, 10, 10, 8)
        self._summary_form.setVerticalSpacing(4)
        self._summary_form.setHorizontalSpacing(10)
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

        # ── Search + severity filter chip bar ────────────────────────────
        self._filter_bar = QWidget()
        filter_col = QVBoxLayout(self._filter_bar)
        filter_col.setContentsMargins(2, 2, 2, 2)
        filter_col.setSpacing(5)

        self.filter_edit = QLineEdit()
        self.filter_edit.setPlaceholderText("Filter findings...")
        self.filter_edit.setClearButtonEnabled(True)
        self.filter_edit.addAction(
            icons.icon("search", theme.TEXT_MUTED, 14),
            QLineEdit.ActionPosition.LeadingPosition,
        )
        self.filter_edit.textChanged.connect(self._apply_filter)
        filter_col.addWidget(self.filter_edit)

        chip_row = QHBoxLayout()
        chip_row.setContentsMargins(0, 0, 0, 0)
        chip_row.setSpacing(3)
        self._level_group = QButtonGroup(self)
        self._level_group.setExclusive(True)
        self._level_buttons: dict[str | None, QToolButton] = {}
        for level, label in (
            (None, "All"),
            ("fail", "Fail"),
            ("warning", "Warn"),
            ("info", "Info"),
            ("pass", "Pass"),
        ):
            btn = _FilterChip(label, level or True)
            if level is None:
                btn.setChecked(True)
            btn.clicked.connect(lambda _c=False, lv=level: self._set_level_filter(lv))
            self._level_group.addButton(btn)
            self._level_buttons[level] = btn
            chip_row.addWidget(btn)
        chip_row.addStretch(1)
        filter_col.addLayout(chip_row)
        self._filter_bar.hide()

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
        self.tree.setIndentation(16)
        self.tree.setItemDelegateForColumn(1, _LevelBadgeDelegate(self.tree))
        self.tree.selectionModel().currentChanged.connect(self._on_current_changed)

        self._empty_hint = QLabel(
            "No flight loaded.\n\n"
            "Open a PX4 .ulg log (Ctrl+O) to run automated health, tuning, crash, and "
            "aerodynamic checks. Select any finding to plot and highlight its time window."
        )
        self._empty_hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._empty_hint.setWordWrap(True)
        self._empty_hint.setStyleSheet(
            f"background-color: {theme.BG_SURFACE}; color: {theme.TEXT_MUTED}; "
            f"border: 1px dashed {theme.BORDER_SUBTLE}; border-radius: 8px; "
            "padding: 14px 12px; font-size: 12px;"
        )

        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(6)
        layout.addWidget(self._summary_scroll)
        layout.addWidget(self._filter_bar)
        layout.addWidget(self._empty_hint)
        layout.addWidget(self.tree, 1)

    def resizeEvent(self, event: QResizeEvent) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._summary_scroll.setMaximumHeight(
            max(_SUMMARY_MIN_HEIGHT, self.height() // _SUMMARY_SHARE)
        )

    # ── Public API ───────────────────────────────────────────────────────

    def set_results(self, results: Results) -> None:
        self.clear()
        self._empty_hint.hide()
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
            group = self._row(job.capitalize(), worst, is_group=True)
            if job == "tuning":
                self._fill_tuning(group[0], found)
            else:
                for f in found:
                    group[0].appendRow(self._finding_row(f))
            self._model.appendRow(group)
        if results.not_applicable:
            group = self._row(NOT_APPLICABLE, is_group=True)
            for item in results.not_applicable:
                reason = item.get("reason", "")
                row = self._row(f"{item['analyzer']}: {reason}", tooltip=reason)
                group[0].appendRow(row)
            self._model.appendRow(group)
        self._update_level_counts(results.findings)
        self._filter_bar.setVisible(bool(results.findings))
        self.tree.expandAll()
        for column in range(len(COLUMNS)):
            self.tree.resizeColumnToContents(column)
        self.tree.setColumnWidth(0, min(max(self.tree.columnWidth(0), 150), 210))
        self.tree.setColumnWidth(1, max(self.tree.columnWidth(1), 88))
        self._apply_filter()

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
        self._filter_bar.hide()
        self._empty_hint.show()
        self._active_level = None
        self._level_buttons[None].setChecked(True)
        self.filter_edit.blockSignals(True)
        self.filter_edit.clear()
        self.filter_edit.blockSignals(False)

    def select_finding(self, finding_id: str) -> bool:
        """Select a finding by id (emits finding_selected); False when there is no such id."""
        item = self._items.get(finding_id)
        if item is None:
            return False
        self.tree.setCurrentIndex(item.index())
        return True

    # ── Filtering (via QTreeView row hiding; keeps QStandardItemModel intact) ─

    def _set_level_filter(self, level: str | None) -> None:
        self._active_level = level
        self._apply_filter()

    def _update_level_counts(self, findings: list[Finding]) -> None:
        counts = {lv: 0 for lv in LEVELS}
        for f in findings:
            if f.level in counts:
                counts[f.level] += 1
        self._level_buttons[None].setText(f"All {len(findings)}" if findings else "All")
        short = {"fail": "Fail", "warning": "Warn", "info": "Info", "pass": "Pass"}
        for lv, name in short.items():
            c = counts[lv]
            self._level_buttons[lv].setText(f"{name} {c}" if c else name)

    def _apply_filter(self) -> None:
        needle = self.filter_edit.text().strip().lower()
        want_level = self._active_level
        no_filter = not needle and want_level is None

        def walk(parent: QModelIndex) -> bool:
            any_visible = False
            for r in range(self._model.rowCount(parent)):
                idx = self._model.index(r, 0, parent)
                has_children = self._model.rowCount(idx) > 0
                if no_filter:
                    self.tree.setRowHidden(r, parent, False)
                    if has_children:
                        walk(idx)
                    any_visible = True
                    continue
                if has_children:
                    child_visible = walk(idx)
                    self.tree.setRowHidden(r, parent, not child_visible)
                    any_visible = any_visible or child_visible
                else:
                    data = idx.data(Qt.ItemDataRole.UserRole)
                    if isinstance(data, Finding):
                        level_ok = want_level is None or data.level == want_level
                        text_ok = (
                            not needle
                            or needle in data.title.lower()
                            or needle in data.id.lower()
                            or needle in (data.detail or "").lower()
                        )
                        show = level_ok and text_ok
                    else:
                        # Not-applicable row: only show when level filter is All and text matches
                        show = want_level is None and (
                            not needle or needle in str(idx.data() or "").lower()
                        )
                    self.tree.setRowHidden(r, parent, not show)
                    any_visible = any_visible or show
            return any_visible

        walk(QModelIndex())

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
            group = self._row(title, members[0].level, is_group=True)
            for f in members:
                group[0].appendRow(self._finding_row(f))
            job_item.appendRow(group)
        for f in loose:
            job_item.appendRow(self._finding_row(f))

    def _fill_summary(self, results: Results) -> None:
        for entry in results.summary.values():
            key_lbl = QLabel(f"{entry['label']}:")
            key_lbl.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 12px;")
            value = QLabel(entry_text(entry))
            value.setWordWrap(True)  # a long "not checked" list wraps instead of widening the panel
            value.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            value.setStyleSheet(f"color: {theme.TEXT_PRIMARY}; font-size: 12px; font-weight: 500;")
            self._summary_form.addRow(key_lbl, value)
        self._summary_scroll.setVisible(bool(results.summary))

    def _marker(self, level: str) -> QIcon:
        icon = self._icons.get(level)
        if icon is None:
            icon = self._icons[level] = icons.level_dot_icon(level, _MARKER_SIZE)
        return icon

    def _row(
        self,
        title: str,
        level: str | None = None,
        value: str = "",
        limit: str = "",
        tooltip: str = "",
        *,
        is_group: bool = False,
    ) -> list[QStandardItem]:
        """One tree row; the level word sits next to its colored marker, never color alone."""
        cells = [QStandardItem(title), QStandardItem(level or ""), QStandardItem(value)]
        cells.append(QStandardItem(limit))
        if level is not None:
            cells[1].setIcon(self._marker(level))
        if is_group:
            bold = theme.ui_font(10, QFont.Weight.DemiBold)
            cells[0].setFont(bold)
        if value:
            cells[2].setFont(theme.mono_font(9))
            cells[2].setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        if limit:
            cells[3].setFont(theme.mono_font(9))
            cells[3].setForeground(QColor(theme.TEXT_SECONDARY))
            cells[3].setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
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
