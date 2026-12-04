"""Modern obsidian welcome screen with drag-and-drop card, quick actions, and recent flights."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QPointF, QSettings, QSize, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import QColor, QPainter, QPaintEvent, QRadialGradient
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from spectra_flight import __version__
from spectra_flight.app import icons, theme

_RECENT_KEY = "recent_logs"
_MAX_RECENT = 6


def load_recent_logs() -> list[Path]:
    """Return remembered recent `.ulg` paths (most recent first), skipping missing files."""
    raw = QSettings().value(_RECENT_KEY, [], list)
    paths: list[Path] = []
    seen: set[str] = set()
    for entry in raw or []:
        text = str(entry).strip()
        if not text:
            continue
        p = Path(text)
        key = str(p)
        if key not in seen and p.is_file():
            seen.add(key)
            paths.append(p)
    return paths[:_MAX_RECENT]


def record_recent_log(path: str | Path) -> list[Path]:
    """Push `path` to the front of recent logs in QSettings and return the updated list."""
    p = Path(path)
    items = [str(p)]
    for existing in QSettings().value(_RECENT_KEY, [], list) or []:
        text = str(existing).strip()
        if text and text != str(p):
            items.append(text)
    items = items[:_MAX_RECENT]
    QSettings().setValue(_RECENT_KEY, items)
    return load_recent_logs()


def clear_recent_logs() -> None:
    QSettings().remove(_RECENT_KEY)


class WelcomeView(QWidget):
    """Startup & empty-state landing canvas: drop zone, quick actions, and recent logs."""

    open_requested = QtSignal()
    log_selected = QtSignal(str)
    diff_requested = QtSignal()
    identify_requested = QtSignal()
    vehicle_requested = QtSignal()
    guide_requested = QtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._drag_active = False

        outer = QVBoxLayout(self)
        outer.setContentsMargins(32, 24, 32, 24)
        outer.addStretch(1)

        # Centered hero container
        container = QWidget()
        container.setMaximumWidth(740)
        container.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        col = QVBoxLayout(container)
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(16)

        # ── Brand header ─────────────────────────────────────────────────
        brand_row = QHBoxLayout()
        brand_row.setSpacing(12)
        brand_row.addStretch(1)
        logo = QLabel()
        logo.setPixmap(icons.brand_pixmap(42))
        logo.setFixedSize(42, 42)
        brand_row.addWidget(logo)

        title_col = QVBoxLayout()
        title_col.setSpacing(2)
        name_row = QHBoxLayout()
        name_row.setSpacing(8)
        title = QLabel("spectra-flight")
        title.setStyleSheet(
            f"font-size: 22px; font-weight: 700; color: {theme.TEXT_PRIMARY}; "
            "letter-spacing: -0.3px;"
        )
        name_row.addWidget(title)
        ver_pill = QLabel(f"v{__version__}")
        ver_pill.setStyleSheet(
            f"background-color: {theme.ACCENT_SOFT}; color: {theme.ACCENT_HOVER}; "
            f"border: 1px solid {theme.ACCENT_BORDER}; border-radius: 9px; "
            "padding: 1px 8px; font-size: 11px; font-weight: 600;"
        )
        name_row.addWidget(ver_pill)
        name_row.addStretch(1)
        title_col.addLayout(name_row)

        subtitle = QLabel(
            "PX4 Flight Analysis, Crash Investigation & Physical Model Identification"
        )
        subtitle.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 13px;")
        title_col.addWidget(subtitle)
        brand_row.addLayout(title_col)
        brand_row.addStretch(1)
        col.addLayout(brand_row)

        # ── Drop-zone card ───────────────────────────────────────────────
        self._drop_card = QFrame()
        self._drop_card.setObjectName("welcome_drop_card")
        self._apply_drop_style(False)
        drop_lay = QVBoxLayout(self._drop_card)
        drop_lay.setContentsMargins(28, 28, 28, 26)
        drop_lay.setSpacing(12)

        drop_icon = QLabel()
        drop_icon.setAlignment(Qt.AlignmentFlag.AlignCenter)
        drop_icon.setPixmap(icons.icon("upload", theme.ACCENT_HOVER, 34).pixmap(34, 34))
        drop_lay.addWidget(drop_icon)

        drop_title = QLabel("Drop a PX4 .ulg flight log anywhere")
        drop_title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        drop_title.setStyleSheet(
            f"font-size: 16px; font-weight: 600; color: {theme.TEXT_PRIMARY};"
        )
        drop_lay.addWidget(drop_title)

        drop_sub = QLabel(
            "Instant findings, GPU-accelerated Spectra plots, PID & TECS tuning, "
            "crash onset forensics, and simulator export — 100% offline."
        )
        drop_sub.setAlignment(Qt.AlignmentFlag.AlignCenter)
        drop_sub.setWordWrap(True)
        drop_sub.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 12px;")
        drop_lay.addWidget(drop_sub)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)
        btn_row.addStretch(1)

        self.open_button = QPushButton("  Open Flight Log")
        self.open_button.setIcon(icons.icon("open", theme.TEXT_ON_ACCENT, 16))
        self.open_button.setIconSize(QSize(16, 16))
        self.open_button.setProperty("accent", True)
        self.open_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.open_button.setMinimumHeight(38)
        self.open_button.clicked.connect(self.open_requested)
        btn_row.addWidget(self.open_button)

        self.diff_button = QPushButton("  Compare Flights")
        self.diff_button.setIcon(icons.icon("diff", theme.TEXT_SECONDARY, 16))
        self.diff_button.setIconSize(QSize(16, 16))
        self.diff_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.diff_button.setMinimumHeight(38)
        self.diff_button.clicked.connect(self.diff_requested)
        btn_row.addWidget(self.diff_button)

        self.identify_button = QPushButton("  Identify Model")
        self.identify_button.setIcon(icons.icon("model", theme.TEXT_SECONDARY, 16))
        self.identify_button.setIconSize(QSize(16, 16))
        self.identify_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.identify_button.setMinimumHeight(38)
        self.identify_button.clicked.connect(self.identify_requested)
        btn_row.addWidget(self.identify_button)

        self.vehicle_button = QPushButton("  Vehicle & Propulsion")
        self.vehicle_button.setIcon(icons.icon("vehicle", theme.TEXT_SECONDARY, 16))
        self.vehicle_button.setIconSize(QSize(16, 16))
        self.vehicle_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.vehicle_button.setMinimumHeight(38)
        self.vehicle_button.setToolTip(
            "Configure airframe mass, COTS propulsion hardware, and geometry"
        )
        self.vehicle_button.clicked.connect(self.vehicle_requested)
        btn_row.addWidget(self.vehicle_button)

        btn_row.addStretch(1)
        drop_lay.addSpacing(4)
        drop_lay.addLayout(btn_row)
        col.addWidget(self._drop_card)

        # ── Compact 3-step workflow strip ────────────────────────────────
        steps_row = QHBoxLayout()
        steps_row.setSpacing(10)
        for num, heading, desc in (
            (
                "1",
                "Open Log",
                "Drop a PX4 .ulg or press Ctrl+O for instant health, tuning & crash checks.",
            ),
            (
                "2",
                "Inspect & Zoom",
                "Click findings to jump to windows; drag the timeline or double-click signals.",
            ),
            (
                "3",
                "Add Vehicle Data",
                "Pick mass & COTS propulsion once to unlock drag, hover TWR, yaw κ & model export.",
            ),
        ):
            step_card = QFrame()
            step_card.setStyleSheet(
                f"QFrame {{ background-color: {theme.BG_SURFACE}; "
                f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 10px; }}"
            )
            s_lay = QVBoxLayout(step_card)
            s_lay.setContentsMargins(12, 10, 12, 10)
            s_lay.setSpacing(4)
            s_hdr = QHBoxLayout()
            s_hdr.setSpacing(6)
            num_pill = QLabel(num)
            num_pill.setAlignment(Qt.AlignmentFlag.AlignCenter)
            num_pill.setFixedSize(18, 18)
            num_pill.setStyleSheet(
                f"background-color: {theme.ACCENT_SOFT}; color: {theme.ACCENT_HOVER}; "
                f"border: 1px solid {theme.ACCENT_BORDER}; border-radius: 9px; "
                "font-size: 10px; font-weight: 700;"
            )
            s_hdr.addWidget(num_pill)
            h_lbl = QLabel(heading)
            h_lbl.setStyleSheet(
                f"color: {theme.TEXT_PRIMARY}; font-size: 12px; font-weight: 600; border: none;"
            )
            s_hdr.addWidget(h_lbl, 1)
            s_lay.addLayout(s_hdr)
            d_lbl = QLabel(desc)
            d_lbl.setWordWrap(True)
            d_lbl.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 11px; border: none;")
            s_lay.addWidget(d_lbl)
            steps_row.addWidget(step_card, 1)
        col.addLayout(steps_row)

        # ── Recent flights card ──────────────────────────────────────────
        self._recent_card = QFrame()
        self._recent_card.setProperty("card", True)
        recent_lay = QVBoxLayout(self._recent_card)
        recent_lay.setContentsMargins(16, 12, 16, 12)
        recent_lay.setSpacing(6)

        recent_hdr = QHBoxLayout()
        recent_title = QLabel("RECENT FLIGHTS")
        recent_title.setStyleSheet(
            f"font-size: 11px; font-weight: 600; color: {theme.TEXT_MUTED}; letter-spacing: 0.6px;"
        )
        recent_hdr.addWidget(recent_title)
        recent_hdr.addStretch(1)
        self._clear_recent_btn = QPushButton("Clear")
        self._clear_recent_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self._clear_recent_btn.setStyleSheet(
            f"QPushButton {{ background: transparent; border: none; color: {theme.TEXT_MUTED}; "
            "padding: 2px 6px; font-size: 11px; }"
            f"QPushButton:hover {{ color: {theme.TEXT_PRIMARY}; }}"
        )
        self._clear_recent_btn.clicked.connect(self._clear_recent)
        recent_hdr.addWidget(self._clear_recent_btn)
        recent_lay.addLayout(recent_hdr)

        self._recent_rows = QVBoxLayout()
        self._recent_rows.setSpacing(4)
        recent_lay.addLayout(self._recent_rows)
        self._recent_card.hide()
        col.addWidget(self._recent_card)

        # ── Capability footer pills ──────────────────────────────────────
        pills = QHBoxLayout()
        pills.setSpacing(8)
        pills.addStretch(1)
        for text in (
            "Multicopter · Fixed-Wing · VTOL",
            "Spectra GPU Engine",
            "100% Local & Offline",
        ):
            badge = QLabel(text)
            badge.setStyleSheet(
                f"background-color: {theme.BG_SURFACE}; color: {theme.TEXT_MUTED}; "
                f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 10px; "
                "padding: 3px 10px; font-size: 11px;"
            )
            pills.addWidget(badge)
        self.guide_button = QPushButton("Quick Guide & Shortcuts")
        self.guide_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.guide_button.setToolTip("Open offline workflow & keyboard shortcuts guide (F1)")
        self.guide_button.setStyleSheet(
            f"QPushButton {{ background-color: {theme.BG_ELEVATED}; color: {theme.CYAN}; "
            f"border: 1px solid {theme.BORDER_DEFAULT}; border-radius: 10px; "
            "padding: 3px 11px; font-size: 11px; font-weight: 600; }"
            f"QPushButton:hover {{ background-color: {theme.BG_HOVER}; "
            f"border-color: {theme.ACCENT_BORDER}; color: {theme.TEXT_PRIMARY}; }}"
        )
        self.guide_button.clicked.connect(self.guide_requested)
        pills.addWidget(self.guide_button)
        pills.addStretch(1)
        col.addLayout(pills)

        center_row = QHBoxLayout()
        center_row.addStretch(1)
        center_row.addWidget(container, 1)
        center_row.addStretch(1)
        outer.addLayout(center_row)
        outer.addStretch(1)

        self.refresh_recent()

    def set_drag_active(self, active: bool) -> None:
        if self._drag_active != active:
            self._drag_active = active
            self._apply_drop_style(active)

    def _apply_drop_style(self, active: bool) -> None:
        if active:
            self._drop_card.setStyleSheet(
                f"QFrame#welcome_drop_card {{"
                f"  background-color: rgba(99, 102, 241, 0.12);"
                f"  border: 2px dashed {theme.ACCENT_HOVER};"
                f"  border-radius: 14px;"
                f"}}"
            )
        else:
            self._drop_card.setStyleSheet(
                f"QFrame#welcome_drop_card {{"
                f"  background-color: {theme.BG_SURFACE};"
                f"  border: 1px dashed {theme.BORDER_STRONG};"
                f"  border-radius: 14px;"
                f"}}"
            )

    def refresh_recent(self, paths: list[Path] | None = None) -> None:
        recent = load_recent_logs() if paths is None else list(paths)
        while self._recent_rows.count():
            item = self._recent_rows.takeAt(0)
            if item.widget() is not None:
                item.widget().deleteLater()
        for p in recent:
            btn = QPushButton()
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            parent_str = str(p.parent)
            if len(parent_str) > 54:
                parent_str = "..." + parent_str[-51:]
            btn.setText(f"{p.name}    {parent_str}")
            btn.setToolTip(str(p))
            btn.setStyleSheet(
                f"QPushButton {{ text-align: left; background-color: {theme.BG_ELEVATED}; "
                f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 8px; "
                f"padding: 7px 12px; color: {theme.TEXT_PRIMARY}; font-weight: 500; }}"
                f"QPushButton:hover {{ background-color: {theme.BG_HOVER}; "
                f"border-color: {theme.ACCENT_BORDER}; }}"
            )
            btn.clicked.connect(
                lambda _checked=False, target=str(p): self.log_selected.emit(target)
            )
            self._recent_rows.addWidget(btn)
        self._recent_card.setVisible(bool(recent))

    def _clear_recent(self) -> None:
        clear_recent_logs()
        self.refresh_recent([])

    def paintEvent(self, event: QPaintEvent) -> None:  # noqa: N802
        super().paintEvent(event)
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(theme.BG_APP))
        # Subtle ambient indigo & cyan radial glow behind hero card
        r1 = max(self.width(), 500) * 0.55
        glow1 = QRadialGradient(QPointF(self.width() * 0.42, self.height() * 0.22), r1)
        glow1.setColorAt(0.0, QColor(99, 102, 241, 34))
        glow1.setColorAt(0.6, QColor(99, 102, 241, 8))
        glow1.setColorAt(1.0, QColor(0, 0, 0, 0))
        p.fillRect(self.rect(), glow1)

        r2 = max(self.width(), 500) * 0.45
        glow2 = QRadialGradient(QPointF(self.width() * 0.72, self.height() * 0.75), r2)
        glow2.setColorAt(0.0, QColor(56, 189, 248, 22))
        glow2.setColorAt(1.0, QColor(0, 0, 0, 0))
        p.fillRect(self.rect(), glow2)
        p.end()
