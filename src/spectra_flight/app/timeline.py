"""TimelineWidget: the whole flight as one painted strip, with a filterable table of events below.

The widget draws only what the results file holds (segments, events, messages); it computes
no verdict. The strip is painted, never built from child widgets, so 2000 events cost 2000
line segments in one paint call.
"""

from __future__ import annotations

import zlib

from PySide6.QtCore import QAbstractTableModel, QLine, QModelIndex, QPoint, QRect, QRectF, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import QColor, QMouseEvent, QPainter, QPainterPath, QPaintEvent, QPen
from PySide6.QtWidgets import (
    QAbstractItemView,
    QButtonGroup,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSizePolicy,
    QTableView,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import theme
from spectra_flight.engine.results import Results, Segment

# Light-theme pastel palette (kept for standalone light-palette widgets)
MODE_PALETTE = (
    "#a5c8e8",
    "#b9dfa6",
    "#f2d38b",
    "#d9b8e6",
    "#8fd6cf",
    "#f0b3a0",
    "#c9cf8a",
    "#b6bcc9",
)  # fmt: skip

# Dark-theme jewel-toned pill palette: (fill, border, text)
_DARK_MODE_PALETTE = (
    ("#1e3a5f", "#3b82f6", "#dbeafe"),  # cobalt
    ("#173d36", "#10b981", "#d1fae5"),  # emerald
    ("#3b2f16", "#f59e0b", "#fef3c7"),  # amber
    ("#332252", "#8b5cf6", "#ede9fe"),  # violet
    ("#153d44", "#06b6d4", "#cffafe"),  # cyan
    ("#44202b", "#f43f5e", "#ffe4e6"),  # rose
    ("#2a371a", "#84cc16", "#ecfccb"),  # lime
    ("#252d3f", "#64748b", "#e2e8f0"),  # slate
)

_LABEL_COLOR = QColor("#202020")
_MARGIN = 8
_MODE_BAND = (4, 24)  # y, height
_AIR_BAND = (32, 12)
_TICK_BAND = (48, 18)
_RULER_Y = 70
_STRIP_HEIGHT = 88
_DRAG_THRESHOLD_PX = 4
_MIN_RANGE_S = 1e-3
_ABNORMAL = QColor(198, 40, 40, 70)
_ABNORMAL_DARK = QColor(244, 63, 94, 72)
_ARMED = QColor("#9e9e9e")
_ARMED_DARK = QColor("#475569")
_IN_AIR = QColor("#1565c0")
_IN_AIR_DARK = QColor("#3b82f6")
_PHASE_COLORS = {
    "hover": QColor("#3b82f6"),
    "transition_to_fw": QColor("#f59e0b"),
    "transition_to_mc": QColor("#f59e0b"),
    "cruise": QColor("#10b981"),
}
_EVENT_TICK = QColor("#616161")
_EVENT_TICK_DARK = QColor("#64748b")
_WARNING_TICK = QColor("#f59e0b")
_SEVERE_TICK = QColor("#f43f5e")
_SEVERE_LEVELS = ("error", "critical", "alert", "emergency")
_BRACKET = QColor("#38bdf8")  # luminous cyan-blue: blue > red + 40 on both light and dark

COLUMNS = ("Time (s)", "Kind", "Text")


def mode_color(name: str) -> QColor:
    """Stable colour for a mode name: the same name always gets the same palette entry."""
    return QColor(MODE_PALETTE[zlib.crc32(name.encode("utf-8")) % len(MODE_PALETTE)])


def _dark_mode_style(name: str) -> tuple[QColor, QColor, QColor]:
    fill, border, text = _DARK_MODE_PALETTE[
        zlib.crc32(name.encode("utf-8")) % len(_DARK_MODE_PALETTE)
    ]
    return QColor(fill), QColor(border), QColor(text)


def _kind_text(event: dict) -> str:
    level = event.get("level")
    text = f"{event['kind']} ({level})" if level else str(event["kind"])
    count = event.get("count")
    return f"{text} x{count}" if count else text  # a collapsed run of one message


class EventsModel(QAbstractTableModel):
    """The events of a results file as rows (time, kind, text); one row per event, no widgets."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._events: list[dict] = []

    def set_events(self, events: list[dict]) -> None:
        self.beginResetModel()
        self._events = list(events)
        self.endResetModel()

    def event_at(self, row: int) -> dict:
        return self._events[row]

    def rowCount(self, parent: QModelIndex = QModelIndex()) -> int:  # noqa: B008, N802
        return 0 if parent.isValid() else len(self._events)

    def columnCount(self, parent: QModelIndex = QModelIndex()) -> int:  # noqa: B008, N802
        return 0 if parent.isValid() else len(COLUMNS)

    def headerData(  # noqa: N802
        self, section: int, orientation: Qt.Orientation, role: int = Qt.ItemDataRole.DisplayRole
    ):
        if orientation == Qt.Orientation.Horizontal and role == Qt.ItemDataRole.DisplayRole:
            return COLUMNS[section]
        return None

    def data(self, index: QModelIndex, role: int = Qt.ItemDataRole.DisplayRole):
        if not index.isValid():
            return None
        event = self._events[index.row()]
        col = index.column()
        if role == Qt.ItemDataRole.DisplayRole:
            if col == 0:
                return f"{event['t']:.1f}"
            if col == 1:
                return _kind_text(event)
            return str(event["text"])
        if role == Qt.ItemDataRole.FontRole and col == 0:
            return theme.mono_font(9)
        if role == Qt.ItemDataRole.TextAlignmentRole and col == 0:
            return Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
        if role == Qt.ItemDataRole.ForegroundRole and col == 1:
            kind = event.get("kind")
            if kind == "message":
                if event.get("level") in _SEVERE_LEVELS:
                    return QColor(theme.STATUS_FAIL_TEXT)
                return QColor(theme.STATUS_WARN_TEXT)
            if kind == "mode":
                return QColor(theme.CYAN)
            return QColor(theme.ACCENT_HOVER)
        return None


class TimelineStrip(QWidget):
    """The painted strip. Times map linearly onto [_MARGIN, width - _MARGIN]."""

    time_selected = QtSignal(float)
    range_selected = QtSignal(float, float)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._duration = 0.0
        self._segments: list[Segment] = []
        self._events: list[dict] = []
        self._view: tuple[float, float] | None = None
        self._press: QPoint | None = None
        self._drag_to: int | None = None
        self._hover_x: int | None = None
        self.setMinimumHeight(_STRIP_HEIGHT)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setFixedHeight(_STRIP_HEIGHT)
        self.setCursor(Qt.CursorShape.CrossCursor)
        self.setMouseTracking(True)

    # ── Data ─────────────────────────────────────────────────────────────

    def set_results(self, results: Results | None) -> None:
        if results is None:
            self._duration, self._segments, self._events = 0.0, [], []
        else:
            self._duration = float(results.log.get("duration_s") or 0.0)
            self._segments = list(results.segments)
            self._events = list(results.events)
        self._view = None
        self.update()

    def set_view_range(self, t0: float, t1: float) -> None:
        self._view = (float(t0), float(t1))
        self.update()

    def view_range(self) -> tuple[float, float] | None:
        return self._view

    # ── Geometry ─────────────────────────────────────────────────────────

    def _span_px(self) -> float:
        return max(1.0, float(self.width() - 2 * _MARGIN))

    def time_to_x(self, t: float) -> float:
        if self._duration <= 0:
            return float(_MARGIN)
        return _MARGIN + t / self._duration * self._span_px()

    def x_to_time(self, x: float) -> float:
        """Time under pixel column `x`, clamped to the log."""
        if self._duration <= 0:
            return 0.0
        t = (x - _MARGIN) / self._span_px() * self._duration
        return min(max(t, 0.0), self._duration)

    def _is_dark(self) -> bool:
        return self.palette().base().color().lightness() < 128

    # ── Painting ─────────────────────────────────────────────────────────

    def paintEvent(self, _event: QPaintEvent) -> None:  # noqa: N802
        painter = QPainter(self)
        dark = self._is_dark()
        painter.fillRect(self.rect(), self.palette().base())
        if self._duration <= 0:
            painter.setPen(QColor(theme.TEXT_MUTED) if dark else self.palette().text().color())
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "No flight timeline loaded")
            return
        self._paint_modes(painter, dark)
        self._paint_air(painter, dark)
        self._paint_ticks(painter, dark)
        self._paint_abnormal_end(painter, dark)
        self._paint_ruler(painter, dark)
        self._paint_view(painter, dark)
        if self._hover_x is not None and self._press is None:
            self._paint_hover(painter, dark)
        if self._drag_to is not None and self._press is not None:
            self._paint_drag(painter, dark)

    def _x_span(self, t0: float, t1: float) -> tuple[int, int]:
        left = round(self.time_to_x(t0))
        return left, max(left + 1, round(self.time_to_x(t1)))

    def _paint_modes(self, painter: QPainter, dark: bool) -> None:
        y, h = _MODE_BAND
        metrics = painter.fontMetrics()
        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        for seg in self._segments:
            if seg.kind != "mode":
                continue
            x0, x1 = self._x_span(seg.t0, seg.t1)
            w = x1 - x0
            rect = QRect(x0, y, w, h)
            if dark:
                fill, border, label_color = _dark_mode_style(seg.name)
                if w >= 6:
                    path = QPainterPath()
                    path.addRoundedRect(QRectF(x0 + 0.5, y + 0.5, w - 1.0, h - 1.0), 5.0, 5.0)
                    painter.fillPath(path, fill)
                    painter.setPen(QPen(border, 1.0))
                    painter.drawPath(path)
                else:
                    painter.fillRect(rect, border)
                if metrics.horizontalAdvance(seg.name) + 10 <= w:
                    painter.setPen(label_color)
                    painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, seg.name)
            else:
                painter.fillRect(rect, mode_color(seg.name))
                painter.setPen(QPen(self.palette().base().color(), 1))
                painter.drawRect(rect)
                if metrics.horizontalAdvance(seg.name) + 6 <= w:
                    painter.setPen(_LABEL_COLOR)
                    painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, seg.name)
        painter.restore()

    def _paint_air(self, painter: QPainter, dark: bool) -> None:
        y, h = _AIR_BAND
        faint = QColor(_ARMED_DARK if dark else _ARMED)
        faint.setAlpha(130 if dark else 110)
        in_air = _IN_AIR_DARK if dark else _IN_AIR
        for seg in self._segments:
            if seg.kind == "armed":
                x0, x1 = self._x_span(seg.t0, seg.t1)
                painter.fillRect(QRect(x0, y, x1 - x0, h), faint)
        for seg in self._segments:
            if seg.kind == "in_air":
                x0, x1 = self._x_span(seg.t0, seg.t1)
                painter.fillRect(QRect(x0, y + h // 2, x1 - x0, h - h // 2), in_air)
        for seg in self._segments:
            if seg.kind == "phase":
                x0, x1 = self._x_span(seg.t0, seg.t1)
                color = _PHASE_COLORS.get(seg.name, in_air)
                painter.fillRect(QRect(x0, y + h // 2, x1 - x0, h - h // 2), color)

    def _paint_ticks(self, painter: QPainter, dark: bool) -> None:
        y, h = _TICK_BAND
        groups: dict[str, list[QLine]] = {"event": [], "mode": [], "warning": [], "severe": []}
        for e in self._events:
            x = round(self.time_to_x(float(e["t"])))
            if e["kind"] == "message":
                key = "severe" if e.get("level") in _SEVERE_LEVELS else "warning"
                groups[key].append(QLine(x, y, x, y + h))
                if e.get("t_last") is not None:  # a collapsed run: a thin span to its last one
                    x_last = round(self.time_to_x(float(e["t_last"])))
                    groups[key].append(QLine(x, y + h - 1, x_last, y + h - 1))
            elif e["kind"] == "mode":
                groups["mode"].append(QLine(x, y + h // 2, x, y + h))
            else:
                groups["event"].append(QLine(x, y + h // 4, x, y + h))
        ev_tick = _EVENT_TICK_DARK if dark else _EVENT_TICK
        styles = (
            ("event", ev_tick, 1),
            ("mode", ev_tick, 1),
            ("warning", _WARNING_TICK, 2),  # messages are warning or worse: drawn stronger
            ("severe", _SEVERE_TICK, 2),
        )
        for key, color, width in styles:
            if groups[key]:
                painter.setPen(QPen(color, width))
                painter.drawLines(groups[key])

    def _paint_abnormal_end(self, painter: QPainter, dark: bool) -> None:
        tint = _ABNORMAL_DARK if dark else _ABNORMAL
        for seg in self._segments:
            if seg.kind == "abnormal_end":
                x0, x1 = self._x_span(seg.t0, seg.t1)
                painter.fillRect(QRect(x0, 0, x1 - x0, _RULER_Y), tint)

    def _paint_ruler(self, painter: QPainter, dark: bool) -> None:
        line_col = QColor(theme.BORDER_DEFAULT) if dark else self.palette().text().color()
        text_col = QColor(theme.TEXT_MUTED) if dark else self.palette().text().color()
        painter.setPen(line_col)
        painter.drawLine(_MARGIN, _RULER_Y, self.width() - _MARGIN, _RULER_Y)
        painter.setPen(text_col)
        metrics = painter.fontMetrics()
        label_w = metrics.horizontalAdvance(f"{self._duration:.0f}s") + 28
        step = self._nice_step(self._duration * label_w / self._span_px())
        t = 0.0
        while t <= self._duration + 1e-9:
            x = round(self.time_to_x(t))
            painter.drawLine(x, _RULER_Y, x, _RULER_Y + 3)
            painter.drawText(x + 2, _RULER_Y + 3 + metrics.ascent(), f"{t:g}s")
            t += step

    @staticmethod
    def _nice_step(minimum: float) -> float:
        for step in (1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600):
            if step >= minimum:
                return float(step)
        return 3600.0

    def _paint_view(self, painter: QPainter, dark: bool) -> None:
        if self._view is None:
            return
        t0, t1 = self._view
        x0 = round(self.time_to_x(min(max(t0, 0.0), self._duration)))
        x1 = round(self.time_to_x(min(max(t1, 0.0), self._duration)))
        rect = QRect(x0, 1, max(x1 - x0, 2), _RULER_Y - 2)
        fill = QColor(_BRACKET)
        fill.setAlpha(40 if dark else 36)
        painter.fillRect(rect, fill)
        painter.setPen(QPen(_BRACKET, 2))
        painter.drawRect(rect)

    def _paint_hover(self, painter: QPainter, dark: bool) -> None:
        if self._hover_x is None:
            return
        x = min(max(self._hover_x, _MARGIN), self.width() - _MARGIN)
        t = self.x_to_time(x)
        cursor_col = QColor(theme.CYAN) if dark else QColor("#1565c0")
        cursor_col.setAlpha(180)
        painter.save()
        painter.setPen(QPen(cursor_col, 1, Qt.PenStyle.DashLine))
        painter.drawLine(x, 0, x, _RULER_Y)

        label = f"{t:.1f} s"
        fm = painter.fontMetrics()
        tw = fm.horizontalAdvance(label) + 12
        th = 18
        bx = min(max(x - tw // 2, _MARGIN), max(_MARGIN, self.width() - _MARGIN - tw))
        badge = QRectF(bx, 2, tw, th)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setBrush(QColor(theme.BG_ELEVATED if dark else "#ffffff"))
        painter.setPen(QPen(QColor(theme.CYAN if dark else "#1565c0"), 1))
        painter.drawRoundedRect(badge, 4, 4)
        painter.setPen(QColor(theme.TEXT_PRIMARY if dark else "#111111"))
        painter.drawText(badge, Qt.AlignmentFlag.AlignCenter, label)
        painter.restore()

    def _paint_drag(self, painter: QPainter, dark: bool) -> None:
        a, b = sorted((self._press.x(), self._drag_to))
        col = QColor(theme.ACCENT_HOVER) if dark else self.palette().text().color()
        fill = QColor(col)
        fill.setAlpha(45)
        rect = QRect(a, 1, max(b - a, 1), _RULER_Y - 2)
        painter.fillRect(rect, fill)
        painter.setPen(QPen(col, 1, Qt.PenStyle.DashLine))
        painter.drawRect(rect)

    # ── Mouse ────────────────────────────────────────────────────────────

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton and self._duration > 0:
            self._press = event.position().toPoint()
            self._drag_to = None

    def mouseMoveEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        x = event.position().toPoint().x()
        if self._press is None:
            if self._duration > 0:
                self._hover_x = x
                self.update()
            return
        if self._drag_to is not None or abs(x - self._press.x()) >= _DRAG_THRESHOLD_PX:
            self._drag_to = x
            self.update()

    def leaveEvent(self, event) -> None:  # noqa: ANN001, N802
        if self._hover_x is not None:
            self._hover_x = None
            self.update()
        super().leaveEvent(event)

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        press, self._press = self._press, None
        dragged, self._drag_to = self._drag_to, None
        if press is None or event.button() != Qt.MouseButton.LeftButton:
            return
        x = event.position().toPoint().x()
        if dragged is None and abs(x - press.x()) < _DRAG_THRESHOLD_PX:
            self.time_selected.emit(self.x_to_time(press.x()))
        else:
            t0, t1 = sorted((self.x_to_time(press.x()), self.x_to_time(x)))
            if t1 - t0 >= _MIN_RANGE_S:
                self.range_selected.emit(t0, t1)
        self.update()


class TimelineWidget(QWidget):
    """Strip above a filterable table of events and messages.

    `time_selected(t)` on a click on the strip or a row; `range_selected(t0, t1)` (ordered)
    after a drag on the strip.
    """

    time_selected = QtSignal(float)
    range_selected = QtSignal(float, float)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._event_filter: str = "all"
        self.strip = TimelineStrip()
        self.model = EventsModel(self)
        self.table = QTableView()
        self.table.setModel(self.model)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setAlternatingRowColors(True)
        self.table.setWordWrap(False)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Fixed)
        self.table.verticalHeader().setDefaultSectionSize(24)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setColumnWidth(0, 82)
        self.table.setColumnWidth(1, 148)

        # Compact event filter bar
        bar = QWidget()
        bar_row = QHBoxLayout(bar)
        bar_row.setContentsMargins(8, 3, 8, 3)
        bar_row.setSpacing(6)
        hint = QLabel("Click strip to jump · drag to zoom")
        hint.setStyleSheet(f"color: {theme.TEXT_MUTED}; font-size: 11px;")
        bar_row.addWidget(hint)
        bar_row.addStretch(1)

        self._filter_group = QButtonGroup(self)
        self._filter_group.setExclusive(True)
        for key, label in (
            ("all", "All events"),
            ("messages", "Warnings && Errors"),
            ("flight", "Modes && Events"),
        ):
            btn = QPushButton(label)
            btn.setCheckable(True)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setProperty("chip", True)
            if key == "all":
                btn.setChecked(True)
            btn.clicked.connect(lambda _c=False, k=key: self._set_event_filter(k))
            self._filter_group.addButton(btn)
            bar_row.addWidget(btn)

        self._empty_hint = QLabel(
            "Flight modes, armed/in-air spans, and PX4 status messages appear here once a log "
            "is loaded. Click to centre plots; click-and-drag to zoom a time span."
        )
        self._empty_hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._empty_hint.setWordWrap(True)
        self._empty_hint.setStyleSheet(
            f"background-color: {theme.BG_SURFACE}; color: {theme.TEXT_MUTED}; "
            f"border: 1px dashed {theme.BORDER_SUBTLE}; border-radius: 6px; "
            "padding: 8px 12px; font-size: 11px;"
        )

        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 2, 4, 4)
        layout.setSpacing(3)
        layout.addWidget(self.strip)
        layout.addWidget(bar)
        layout.addWidget(self._empty_hint)
        layout.addWidget(self.table, 1)

        self.strip.time_selected.connect(self.time_selected)
        self.strip.range_selected.connect(self.range_selected)
        self.table.clicked.connect(self._row_chosen)
        self.table.activated.connect(self._row_chosen)

    def set_results(self, results: Results | None) -> None:
        self._empty_hint.setVisible(results is None)
        self.strip.set_results(results)
        self.model.set_events([] if results is None else results.events)
        self.table.resizeColumnToContents(1)  # "message (warning) x184" must not be cut off
        self._apply_event_filter()

    def clear(self) -> None:
        self.set_results(None)

    def set_view_range(self, t0: float, t1: float) -> None:
        self.strip.set_view_range(t0, t1)

    def _set_event_filter(self, mode: str) -> None:
        self._event_filter = mode
        self._apply_event_filter()

    def _apply_event_filter(self) -> None:
        mode = self._event_filter
        for row in range(self.model.rowCount()):
            if mode == "all":
                self.table.setRowHidden(row, False)
                continue
            kind = self.model.event_at(row).get("kind")
            show = (kind == "message") if mode == "messages" else (kind != "message")
            self.table.setRowHidden(row, not show)

    def _row_chosen(self, index: QModelIndex) -> None:
        if index.isValid():
            self.time_selected.emit(float(self.model.event_at(index.row())["t"]))
