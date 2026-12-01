"""Help menu, GitHub Pages documentation links, and obsidian About dialog."""

from __future__ import annotations

from PySide6.QtCore import Qt, QUrl
from PySide6.QtGui import QAction, QDesktopServices, QKeySequence
from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QHBoxLayout,
    QLabel,
    QMenu,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from spectra_flight import __version__
from spectra_flight.app import icons, theme

DOCS_BASE_URL = "https://danlil240.github.io/spectra-flight/"
REPO_URL = "https://github.com/danlil240/spectra-flight"

HELP_SECTIONS: tuple[tuple[str, str], ...] = (
    ("Workspace & Getting Started", "workspace"),
    ("Flight Summary & Health", "summary"),
    ("PID & TECS Tuning", "tuning"),
    ("Crash Investigation", "crash"),
    ("Checks, CI Gates & Two-Log Diff", "checks"),
    ("Drag, Power Curve & Aerodynamics", "drag"),
    ("Fixed-Wing & VTOL Guide", "vehicles"),
    ("Vehicle Model, Validation & Export", "model"),
    ("HTML Reports, Shortcuts & CLI", "shortcuts"),
)


def docs_url(anchor: str = "") -> str:
    """Return the GitHub Pages documentation URL, optionally targeting a section anchor."""
    clean = anchor.lstrip("#").strip()
    return f"{DOCS_BASE_URL}#{clean}" if clean else DOCS_BASE_URL


def open_docs(anchor: str = "") -> bool:
    """Open the GitHub Pages documentation in the system web browser."""
    return bool(QDesktopServices.openUrl(QUrl(docs_url(anchor))))


class AboutDialog(QDialog):
    """Compact dark obsidian About dialog with direct links to GH Pages docs and GitHub."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("About spectra-flight")
        self.setMinimumWidth(440)

        root = QVBoxLayout(self)
        root.setContentsMargins(22, 20, 22, 18)
        root.setSpacing(14)

        top = QHBoxLayout()
        top.setSpacing(14)
        logo = QLabel()
        logo.setPixmap(icons.brand_pixmap(48))
        logo.setFixedSize(48, 48)
        top.addWidget(logo, 0, Qt.AlignmentFlag.AlignTop)

        col = QVBoxLayout()
        col.setSpacing(4)
        title_row = QHBoxLayout()
        title_row.setSpacing(8)
        title = QLabel("spectra-flight")
        title.setStyleSheet(
            f"font-size: 18px; font-weight: 700; color: {theme.TEXT_PRIMARY};"
        )
        ver = QLabel(f"v{__version__}")
        ver.setStyleSheet(
            f"background-color: {theme.ACCENT_SOFT}; color: {theme.ACCENT_HOVER}; "
            f"border: 1px solid {theme.ACCENT_BORDER}; border-radius: 9px; "
            "padding: 1px 8px; font-size: 11px; font-weight: 600;"
        )
        title_row.addWidget(title)
        title_row.addWidget(ver)
        title_row.addStretch(1)
        col.addLayout(title_row)

        desc = QLabel(
            "Offline Qt 6 desktop application powered by Spectra for PX4 flight log analysis, "
            "saved regression checks, crash forensics, and physical vehicle-model identification."
        )
        desc.setWordWrap(True)
        desc.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 12px;")
        col.addWidget(desc)
        top.addLayout(col, 1)
        root.addLayout(top)

        links_row = QHBoxLayout()
        links_row.setSpacing(8)
        self.docs_button = QPushButton("Open Documentation (GitHub Pages)")
        self.docs_button.setProperty("accent", True)
        self.docs_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.docs_button.clicked.connect(lambda: open_docs())
        links_row.addWidget(self.docs_button)

        self.repo_button = QPushButton("GitHub Repository")
        self.repo_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.repo_button.clicked.connect(lambda: QDesktopServices.openUrl(QUrl(REPO_URL)))
        links_row.addWidget(self.repo_button)
        links_row.addStretch(1)
        root.addLayout(links_row)

        footer = QLabel("MIT License · 100% local & offline · PX4 v1.14+ ULogs")
        footer.setStyleSheet(f"color: {theme.TEXT_MUTED}; font-size: 11px;")
        root.addWidget(footer)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)


class HelpMixin:
    """Adds the `&Help` menu, F1 documentation shortcut, toolbar Help button, and About dialog."""

    def _build_help_menu(self) -> None:
        self.help_menu: QMenu = self.menuBar().addMenu("&Help")

        self.help_docs_action = QAction(
            icons.icon("help", theme.TEXT_SECONDARY, 16),
            "&Documentation (GitHub Pages)",
            self,
        )
        self.help_docs_action.setIconText("Help")
        self.help_docs_action.setShortcut(QKeySequence.StandardKey.HelpContents)
        self.help_docs_action.setToolTip(f"Open interactive feature guide ({DOCS_BASE_URL})")
        self.help_docs_action.triggered.connect(lambda: open_docs())
        self.help_menu.addAction(self.help_docs_action)

        guides_menu = self.help_menu.addMenu("Feature &Guides")
        self.help_section_actions: dict[str, QAction] = {}
        for label, anchor in HELP_SECTIONS:
            act = QAction(label, self)
            act.triggered.connect(lambda _c=False, a=anchor: open_docs(a))
            guides_menu.addAction(act)
            self.help_section_actions[anchor] = act

        self.help_menu.addSeparator()
        self.github_repo_action = QAction(
            icons.icon("external", theme.TEXT_SECONDARY, 16),
            "GitHub &Repository",
            self,
        )
        self.github_repo_action.triggered.connect(
            lambda: QDesktopServices.openUrl(QUrl(REPO_URL))
        )
        self.help_menu.addAction(self.github_repo_action)

        self.help_menu.addSeparator()
        self.about_action = QAction("&About spectra-flight", self)
        self.about_action.triggered.connect(self.open_about_dialog)
        self.help_menu.addAction(self.about_action)

    def open_about_dialog(self) -> AboutDialog:
        dlg = AboutDialog(self)
        dlg.show()
        return dlg
