"""TimelineWidget: the whole flight as one painted strip, with a table of events below it.

The widget draws only what the results file holds (segments, events, messages); it computes
no verdict. The strip is painted, never built from child widgets, so 2000 events cost 2000
line segments in one paint call.
"""

from __future__ import annotations

import zlib

from PySide6.QtCore import QAbstractTableModel, QLine, QModelIndex, QPoint, QRect, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import QColor, QMouseEvent, QPainter, QPaintEvent, QPen
from PySide6.QtWidgets import (
    QAbstractItemView,
    QHeaderView,
    QSizePolicy,
    QTableView,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.engine.results import Results, Segment

MODE_PALETTE = (
    "#a5c8e8",
    "#b9dfa6",
    "#f2d38b",
    "#d9b8e6",
    "#8fd6cf",
    "#f0b3a0",
    "#c9cf8a",
    "#b6bcc9",
)  # fmt: skip  (pale on purpose: the dark label text must stay readable on every one)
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
_ARMED = QColor("#9e9e9e")
_IN_AIR = QColor("#1565c0")
_PHASE_COLORS = {
    "hover": QColor("#1565c0"),
    "transition_to_fw": QColor("#ef6c00"),
    "transition_to_mc": QColor("#ef6c00"),
    "cruise": QColor("#2e7d32"),
}
_EVENT_TICK = QColor("#616161")
_WARNING_TICK = QColor("#e08a00")
_SEVERE_TICK = QColor("#c62828")
_SEVERE_LEVELS = ("error", "critical", "alert", "emergency")
_BRACKET = QColor("#1565c0")

COLUMNS = ("Time (s)", "Kind", "Text")


def mode_color(name: str) -> QColor:
    """Stable colour for a mode name: the same name always gets the same palette entry."""
    return QColor(MODE_PALETTE[zlib.crc32(name.encode("utf-8")) % len(MODE_PALETTE)])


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
        if not index.isValid() or role != Qt.ItemDataRole.DisplayRole:
            return None
        event = self._events[index.row()]
        if index.column() == 0:
            return f"{event['t']:.1f}"
        if index.column() == 1:
            return _kind_text(event)
        return str(event["text"])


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
        self.setMinimumHeight(_STRIP_HEIGHT)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setFixedHeight(_STRIP_HEIGHT)
        self.setCursor(Qt.CursorShape.CrossCursor)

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

    # ── Painting ─────────────────────────────────────────────────────────

    def paintEvent(self, _event: QPaintEvent) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.fillRect(self.rect(), self.palette().base())
        if self._duration <= 0:
            painter.setPen(self.palette().text().color())
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "No log")
            return
        self._paint_modes(painter)
        self._paint_air(painter)
        self._paint_ticks(painter)
        self._paint_abnormal_end(painter)
        self._paint_ruler(painter)
        self._paint_view(painter)
        if self._drag_to is not None and self._press is not None:
            self._paint_drag(painter)

    def _x_span(self, t0: float, t1: float) -> tuple[int, int]:
        left = round(self.time_to_x(t0))
        return left, max(left + 1, round(self.time_to_x(t1)))

    def _paint_modes(self, painter: QPainter) -> None:
        y, h = _MODE_BAND
        metrics = painter.fontMetrics()
        for seg in self._segments:
            if seg.kind != "mode":
                continue
            x0, x1 = self._x_span(seg.t0, seg.t1)
            rect = QRect(x0, y, x1 - x0, h)
            painter.fillRect(rect, mode_color(seg.name))
            painter.setPen(QPen(self.palette().base().color(), 1))
            painter.drawRect(rect)
            if metrics.horizontalAdvance(seg.name) + 6 <= rect.width():
                painter.setPen(_LABEL_COLOR)
                painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, seg.name)

    def _paint_air(self, painter: QPainter) -> None:
        y, h = _AIR_BAND
        faint = QColor(_ARMED)
        faint.setAlpha(110)
        for seg in self._segments:
            if seg.kind == "armed":
                x0, x1 = self._x_span(seg.t0, seg.t1)
                painter.fillRect(QRect(x0, y, x1 - x0, h), faint)
        for seg in self._segments:
            if seg.kind == "in_air":
                x0, x1 = self._x_span(seg.t0, seg.t1)
                painter.fillRect(QRect(x0, y + h // 2, x1 - x0, h - h // 2), _IN_AIR)
        for seg in self._segments:
            if seg.kind == "phase":
                x0, x1 = self._x_span(seg.t0, seg.t1)
                color = _PHASE_COLORS.get(seg.name, _IN_AIR)
                painter.fillRect(QRect(x0, y + h // 2, x1 - x0, h - h // 2), color)

    def _paint_ticks(self, painter: QPainter) -> None:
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
        styles = (
            ("event", _EVENT_TICK, 1),
            ("mode", _EVENT_TICK, 1),
            ("warning", _WARNING_TICK, 2),  # messages are warning or worse: drawn stronger
            ("severe", _SEVERE_TICK, 2),
        )
        for key, color, width in styles:
            if groups[key]:
                painter.setPen(QPen(color, width))
                painter.drawLines(groups[key])

    def _paint_abnormal_end(self, painter: QPainter) -> None:
        for seg in self._segments:
            if seg.kind == "abnormal_end":
                x0, x1 = self._x_span(seg.t0, seg.t1)
                painter.fillRect(QRect(x0, 0, x1 - x0, _RULER_Y), _ABNORMAL)

    def _paint_ruler(self, painter: QPainter) -> None:
        painter.setPen(self.palette().text().color())
        painter.drawLine(_MARGIN, _RULER_Y, self.width() - _MARGIN, _RULER_Y)
        metrics = painter.fontMetrics()
        label_w = metrics.horizontalAdvance(f"{self._duration:.0f}s") + 24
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

    def _paint_view(self, painter: QPainter) -> None:
        if self._view is None:
            return
        t0, t1 = self._view
        x0 = round(self.time_to_x(min(max(t0, 0.0), self._duration)))
        x1 = round(self.time_to_x(min(max(t1, 0.0), self._duration)))
        rect = QRect(x0, 1, max(x1 - x0, 2), _RULER_Y - 2)
        fill = QColor(_BRACKET)
        fill.setAlpha(36)
        painter.fillRect(rect, fill)
        painter.setPen(QPen(_BRACKET, 2))
        painter.drawRect(rect)

    def _paint_drag(self, painter: QPainter) -> None:
        a, b = sorted((self._press.x(), self._drag_to))
        painter.setPen(QPen(self.palette().text().color(), 1, Qt.PenStyle.DashLine))
        painter.drawRect(QRect(a, 1, max(b - a, 1), _RULER_Y - 2))

    # ── Mouse ────────────────────────────────────────────────────────────

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton and self._duration > 0:
            self._press = event.position().toPoint()
            self._drag_to = None

    def mouseMoveEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if self._press is None:
            return
        x = event.position().toPoint().x()
        if self._drag_to is not None or abs(x - self._press.x()) >= _DRAG_THRESHOLD_PX:
            self._drag_to = x
            self.update()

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
    """Strip above a table of events and messages.

    `time_selected(t)` on a click on the strip or a row; `range_selected(t0, t1)` (ordered)
    after a drag on the strip.
    """

    time_selected = QtSignal(float)
    range_selected = QtSignal(float, float)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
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
        self.table.verticalHeader().setDefaultSectionSize(20)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setColumnWidth(0, 80)
        self.table.setColumnWidth(1, 130)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)
        layout.addWidget(self.strip)
        layout.addWidget(self.table, 1)

        self.strip.time_selected.connect(self.time_selected)
        self.strip.range_selected.connect(self.range_selected)
        self.table.clicked.connect(self._row_chosen)
        self.table.activated.connect(self._row_chosen)

    def set_results(self, results: Results | None) -> None:
        self.strip.set_results(results)
        self.model.set_events([] if results is None else results.events)
        self.table.resizeColumnToContents(1)  # "message (warning) x184" must not be cut off

    def clear(self) -> None:
        self.set_results(None)

    def set_view_range(self, t0: float, t1: float) -> None:
        self.strip.set_view_range(t0, t1)

    def _row_chosen(self, index: QModelIndex) -> None:
        if index.isValid():
            self.time_selected.emit(float(self.model.event_at(index.row())["t"]))
