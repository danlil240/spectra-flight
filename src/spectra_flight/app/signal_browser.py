"""SignalBrowser: every topic of the log with its numeric fields, loaded when a topic is opened."""

from __future__ import annotations

from collections.abc import Callable

import numpy as np
from PySide6.QtCore import QModelIndex, QSortFilterProxyModel, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import QColor, QStandardItem, QStandardItemModel
from PySide6.QtWidgets import (
    QAbstractItemView,
    QLabel,
    QLineEdit,
    QTreeView,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import icons, theme
from spectra_flight.engine.signals import FlightLog

# Callable(refs, callback): call `callback` on the GUI thread once the topics behind `refs` are
# in memory (MainWindow.run_with_topics). The browser never loads data itself.
TopicLoader = Callable[[list[str], Callable[[], None]], None]

_REF_ROLE = Qt.ItemDataRole.UserRole  # on field rows: the signal reference
_STATE_ROLE = Qt.ItemDataRole.UserRole + 1  # on topic rows: "idle" | "loading" | "done"
_KEY_ROLE = Qt.ItemDataRole.UserRole + 2  # on topic rows: (topic, multi_id)
_HIDDEN_FIELDS = ("timestamp", "timestamp_sample")  # time bases, not signals
LOADING = "loading..."


def signal_ref(topic: str, multi_id: int, field: str) -> str:
    """The reference of a field: "<topic>.<field>", or "<topic>#<id>.<field>" for instance > 0."""
    head = topic if multi_id == 0 else f"{topic}#{multi_id}"
    return f"{head}.{field}"


def plottable_fields(log: FlightLog, topic: str, multi_id: int) -> list[str]:
    """Numeric fields of a loaded topic: no padding, no time base, no text or other dtypes."""
    data = log.topics.get((topic, multi_id), {})
    return [
        name
        for name, values in data.items()
        if name not in _HIDDEN_FIELDS
        and not name.startswith("_padding")
        and np.asarray(values).dtype.kind in "iufb"
    ]


class _FilterModel(QSortFilterProxyModel):
    """Keeps a topic whose name matches (with all its fields) or that has a matching field."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._needle = ""
        self.setRecursiveFilteringEnabled(True)  # a matching field keeps its topic visible

    def set_needle(self, text: str) -> None:
        self._needle = text.strip().lower()
        # Setting the filter string re-runs filterAcceptsRow (invalidateFilter() is deprecated
        # from Qt 6.10 and its replacement needs 6.9, while the project allows PySide6 6.6).
        self.setFilterFixedString(self._needle)

    def filterAcceptsRow(self, row: int, parent: QModelIndex) -> bool:  # noqa: N802
        if not self._needle:
            return True
        model = self.sourceModel()
        index = model.index(row, 0, parent)
        if self._needle in str(index.data()).lower():
            return True
        return parent.isValid() and self._needle in str(parent.data()).lower()


class SignalBrowser(QWidget):
    """Filter box over a tree of topics; a topic's fields appear when it is expanded.

    `signal_activated(ref)` on double click or Enter on a field.
    """

    signal_activated = QtSignal(str)

    def __init__(self, loader: TopicLoader, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._loader = loader
        self._log: FlightLog | None = None
        self._generation = 0
        self._topic_items: dict[tuple[str, int], QStandardItem] = {}

        self.filter_edit = QLineEdit()
        self.filter_edit.setPlaceholderText("Filter topics and signals...")
        self.filter_edit.setClearButtonEnabled(True)
        self.filter_edit.addAction(
            icons.icon("search", theme.TEXT_MUTED, 14),
            QLineEdit.ActionPosition.LeadingPosition,
        )
        self._model = QStandardItemModel(self)
        self._filter = _FilterModel(self)
        self._filter.setSourceModel(self._model)
        self.tree = QTreeView()
        self.tree.setModel(self._filter)
        self.tree.setHeaderHidden(True)
        self.tree.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.tree.setUniformRowHeights(True)
        self.tree.setIndentation(16)

        self._empty_hint = QLabel(
            "Logged ULog topics load lazily here. Filter by topic or field name, then "
            "double-click or press Enter to overlay a signal on the active plot."
        )
        self._empty_hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._empty_hint.setWordWrap(True)
        self._empty_hint.setStyleSheet(
            f"background-color: {theme.BG_SURFACE}; color: {theme.TEXT_MUTED}; "
            f"border: 1px dashed {theme.BORDER_SUBTLE}; border-radius: 8px; "
            "padding: 12px 10px; font-size: 11px;"
        )

        hint = QLabel("Double-click or press Enter to overlay on plot")
        hint.setStyleSheet(f"color: {theme.TEXT_MUTED}; font-size: 11px; padding: 2px 4px;")

        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(6)
        layout.addWidget(self.filter_edit)
        layout.addWidget(self._empty_hint)
        layout.addWidget(self.tree, 1)
        layout.addWidget(hint)

        self.filter_edit.textChanged.connect(self._filter.set_needle)
        self.tree.expanded.connect(self._on_expanded)
        self.tree.activated.connect(self._on_activated)

    # ── Public API ───────────────────────────────────────────────────────

    def set_log(self, log: FlightLog | None) -> None:
        """List the topics of `log` (their fields load on expand); None empties the browser."""
        self.clear()
        self._log = log
        if log is None:
            return
        self._empty_hint.hide()
        for topic, multi_id in sorted(log.logged_topics):
            label = topic if multi_id == 0 else f"{topic}#{multi_id}"
            item = QStandardItem(label)
            item.setEditable(False)
            item.setData("idle", _STATE_ROLE)
            item.setData((topic, multi_id), _KEY_ROLE)
            item.appendRow(self._note(LOADING))  # gives the row its expand arrow
            self._model.appendRow(item)
            self._topic_items[(topic, multi_id)] = item

    def clear(self) -> None:
        self._generation += 1  # answers still on their way are ignored
        self._model.removeRows(0, self._model.rowCount())
        self._topic_items.clear()
        self._log = None
        self._empty_hint.show()

    def visible_topics(self) -> list[str]:
        """The topic labels the filter currently lets through, in display order."""
        return [self._filter.index(row, 0).data() for row in range(self._filter.rowCount())]

    def fields_of(self, topic: str, multi_id: int = 0) -> list[str]:
        """The field names currently listed under a topic (empty until it was expanded)."""
        item = self._topic_items.get((topic, multi_id))
        if item is None or item.data(_STATE_ROLE) != "done":
            return []
        return [
            item.child(r).text() for r in range(item.rowCount()) if item.child(r).data(_REF_ROLE)
        ]

    # ── Lazy loading ─────────────────────────────────────────────────────

    @staticmethod
    def _note(text: str) -> QStandardItem:
        note = QStandardItem(text)
        note.setEditable(False)
        note.setSelectable(False)
        note.setEnabled(False)
        return note

    def _on_expanded(self, proxy_index: QModelIndex) -> None:
        item = self._model.itemFromIndex(self._filter.mapToSource(proxy_index))
        if item is None or item.data(_STATE_ROLE) != "idle" or self._log is None:
            return
        item.setData("loading", _STATE_ROLE)
        topic, multi_id = item.data(_KEY_ROLE)
        generation = self._generation
        self._loader(
            [signal_ref(topic, multi_id, "timestamp")],
            lambda: self._fill(generation, topic, multi_id),
        )

    def _fill(self, generation: int, topic: str, multi_id: int) -> None:
        item = self._topic_items.get((topic, multi_id))
        if generation != self._generation or item is None or self._log is None:
            return
        item.removeRows(0, item.rowCount())
        fields = plottable_fields(self._log, topic, multi_id)
        field_font = theme.mono_font(9)
        field_color = QColor(theme.CYAN)
        for name in fields:
            child = QStandardItem(name)
            child.setEditable(False)
            child.setFont(field_font)
            child.setForeground(field_color)
            child.setData(signal_ref(topic, multi_id, name), _REF_ROLE)
            item.appendRow(child)
        if not fields:
            item.appendRow(self._note("(no numeric fields loaded)"))
        item.setData("done", _STATE_ROLE)

    # ── Activation ───────────────────────────────────────────────────────

    def _on_activated(self, proxy_index: QModelIndex) -> None:
        ref = proxy_index.data(_REF_ROLE)
        if ref:
            self.signal_activated.emit(ref)
