"""Help menu, GitHub Pages documentation links, and obsidian About dialog."""

from __future__ import annotations

from PySide6.QtCore import Qt, QUrl
from PySide6.QtGui import QAction, QDesktopServices, QKeySequence
from PySide6.QtWidgets import (
    QAbstractItemView,
    QDialog,
    QDialogButtonBox,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMenu,
    QPushButton,
    QScrollArea,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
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


def _guide_card(step: str, title: str, body: str) -> QFrame:
    card = QFrame()
    card.setStyleSheet(
        f"QFrame {{ background-color: {theme.BG_SURFACE}; "
        f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 8px; }}"
    )
    lay = QVBoxLayout(card)
    lay.setContentsMargins(14, 10, 14, 10)
    lay.setSpacing(4)

    hdr = QHBoxLayout()
    hdr.setSpacing(8)
    badge = QLabel(step)
    badge.setStyleSheet(
        f"background-color: {theme.ACCENT_SOFT}; color: {theme.ACCENT_HOVER}; "
        f"border: 1px solid {theme.ACCENT_BORDER}; border-radius: 9px; "
        "padding: 1px 8px; font-size: 11px; font-weight: 700;"
    )
    hdr.addWidget(badge)
    title_lbl = QLabel(title)
    title_lbl.setStyleSheet(
        f"color: {theme.TEXT_PRIMARY}; font-size: 13px; font-weight: 600; border: none;"
    )
    hdr.addWidget(title_lbl, 1)
    lay.addLayout(hdr)

    body_lbl = QLabel(body)
    body_lbl.setWordWrap(True)
    body_lbl.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 12px; border: none;")
    lay.addWidget(body_lbl)
    return card


def _guide_table(headers: tuple[str, ...], rows: tuple[tuple[str, ...], ...]) -> QTableWidget:
    table = QTableWidget(len(rows), len(headers))
    table.setHorizontalHeaderLabels(list(headers))
    table.verticalHeader().setVisible(False)
    table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
    table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
    table.setAlternatingRowColors(True)
    table.setWordWrap(True)
    for r, row in enumerate(rows):
        for c, text in enumerate(row):
            item = QTableWidgetItem(text)
            if c == 0:
                item.setFont(theme.mono_font(9))
            table.setItem(r, c, item)
    table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
    for c in range(1, len(headers)):
        table.horizontalHeader().setSectionResizeMode(c, QHeaderView.ResizeMode.Stretch)
    table.resizeRowsToContents()
    return table


class QuickGuideDialog(QDialog):
    """Offline tabbed PX4 workflow, shortcuts, and vehicle-setup reference dialog."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Quick Guide & Shortcuts — spectra-flight")
        self.setMinimumSize(700, 500)

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 14, 16, 14)
        root.setSpacing(10)

        header = QLabel(
            "Offline PX4 flight analysis reference. Everything below works 100% locally."
        )
        header.setStyleSheet(f"color: {theme.TEXT_SECONDARY}; font-size: 12px;")
        root.addWidget(header)

        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_workflow_tab(), "Workflow")
        self.tabs.addTab(self._build_shortcuts_tab(), "Shortcuts & Controls")
        self.tabs.addTab(self._build_vehicle_tab(), "Vehicle & Propulsion")
        root.addWidget(self.tabs, 1)

        footer = QHBoxLayout()
        footer.setSpacing(10)
        self.docs_button = QPushButton("Open Full Online Docs (GitHub Pages)")
        self.docs_button.setIcon(icons.icon("external", theme.TEXT_SECONDARY, 14))
        self.docs_button.setCursor(Qt.CursorShape.PointingHandCursor)
        self.docs_button.clicked.connect(lambda: open_docs())
        footer.addWidget(self.docs_button)
        footer.addStretch(1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        footer.addWidget(buttons)
        root.addLayout(footer)

    @staticmethod
    def _build_workflow_tab() -> QWidget:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        body = QWidget()
        lay = QVBoxLayout(body)
        lay.setContentsMargins(6, 8, 6, 8)
        lay.setSpacing(10)
        steps = (
            (
                "Step 1",
                "Open a PX4 .ulg log (Ctrl+O or drag-and-drop)",
                "Results are cached by log hash, checks YAML, vehicle YAML, and mass override "
                "so switching configs or reopening logs is instant. Press F5 to bypass cache.",
            ),
            (
                "Step 2",
                "Triage findings & inspect Spectra plots",
                "Filter findings by severity (Fail / Warn / Info / Pass) or keyword. Clicking a "
                "finding draws its plots and zooms to the highlighted event window.",
            ),
            (
                "Step 3",
                "Correlate with Timeline & lazy Signal Browser",
                "Click the bottom Timeline to centre plots or drag across a time span to zoom. "
                "Double-click or press Enter on any ULog field in Signals to overlay it.",
            ),
            (
                "Step 4",
                "Attach Vehicle/Propulsion data, model, analyze stability & export",
                "Click the Vehicle button or header chip to configure mass and COTS propulsion. "
                "Use Tools to compare flights (Ctrl+D), assemble a pre-flight model, identify "
                "(with optional Level-2 OE) and strictly validate a physical model, run trim & "
                "stability analysis, or export to Gazebo / PX4 SIH / MATLAB and HTML reports "
                "(Ctrl+E).",
            ),
        )
        for step, title, text in steps:
            lay.addWidget(_guide_card(step, title, text))
        lay.addStretch(1)
        scroll.setWidget(body)
        return scroll

    @staticmethod
    def _build_shortcuts_tab() -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 8, 6, 8)
        rows = (
            ("Ctrl+O", "Open a PX4 .ulg flight log"),
            ("F5", "Re-analyse the open log (ignore cached results)"),
            ("Ctrl+E", "Export self-contained HTML flight report"),
            ("Ctrl+D", "Compare two flights (checks, metrics, changed PX4 params)"),
            ("Ctrl+Home", "Fit plots to whole flight time span"),
            ("F1", "Open this offline Quick Guide & Shortcuts dialog"),
            ("Ctrl+Q", "Quit spectra-flight"),
            ("Drag & drop .ulg", "Drop any .ulg file anywhere onto the window to analyse"),
            ("Timeline click / drag", "Click to centre plots; drag horizontally to zoom range"),
            ("Signals double-click / Enter", "Overlay the selected ULog topic field on the plot"),
            ("Header config chips", "Click Checks / Vehicle / Model chips for quick actions"),
        )
        lay.addWidget(_guide_table(("Shortcut / Control", "Action"), rows), 1)
        return page

    @staticmethod
    def _build_vehicle_tab() -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 8, 6, 8)
        lay.setSpacing(10)
        rows = (
            (
                "mass_kg",
                "Hover TWR, aerodynamic drag force, power curve, and physical model scaling",
            ),
            (
                "propulsion.components",
                "Auto-derives prop diameter, thrust curve, hover throttle, and yaw κ "
                "from published bench tables (Tier 1) or physics solver (Tier 2)",
            ),
            (
                "reference_area_m2",
                "Converts aerodynamic drag forces into directional drag coefficients (Cd)",
            ),
            (
                "inertia_kg_m2 + rotor_positions_m",
                "Physical rate-loop model identification and Gazebo / SIH / MATLAB export "
                "(FRD frame from CoM in PX4 CA_ROTORn order: +x forward, +y right)",
            ),
            (
                "wing (area_m2, span_m)",
                "Fixed-wing and VTOL cruise lift/drag polar and TECS energy analysis",
            ),
        )
        lay.addWidget(_guide_table(("Vehicle YAML Field", "Unlocked Analyses"), rows), 1)
        note = QLabel(
            "Tip: Use 'Freeze derived values' in the Vehicle form to copy catalog-derived "
            "prop diameter, thrust curve, and κ into standalone explicit YAML fields while "
            "recording provenance in derived_sources."
        )
        note.setWordWrap(True)
        note.setStyleSheet(
            f"background-color: {theme.BG_SURFACE}; color: {theme.TEXT_SECONDARY}; "
            f"border: 1px solid {theme.BORDER_SUBTLE}; border-radius: 6px; "
            "padding: 8px 10px; font-size: 12px;"
        )
        lay.addWidget(note)
        return page


class HelpMixin:
    """Adds the `&Help` menu, F1 offline quick guide, online docs links, and About dialog."""

    def _build_help_menu(self) -> None:
        self._quick_guide_dialog: QuickGuideDialog | None = None
        self.help_menu: QMenu = self.menuBar().addMenu("&Help")

        self.quick_guide_action = QAction(
            icons.icon("help", theme.TEXT_SECONDARY, 16),
            "&Quick Guide && Shortcuts",
            self,
        )
        self.quick_guide_action.setIconText("Help")
        self.quick_guide_action.setShortcut(QKeySequence.StandardKey.HelpContents)
        self.quick_guide_action.setToolTip("Open offline PX4 workflow & shortcuts guide (F1)")
        self.quick_guide_action.triggered.connect(self.open_quick_guide_dialog)
        self.help_menu.addAction(self.quick_guide_action)
        self.help_menu.addSeparator()

        self.help_docs_action = QAction(
            icons.icon("external", theme.TEXT_SECONDARY, 16),
            "&Documentation (GitHub Pages)",
            self,
        )
        self.help_docs_action.setToolTip(f"Open online feature guide ({DOCS_BASE_URL})")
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

    def open_quick_guide_dialog(self) -> QuickGuideDialog:
        existing = getattr(self, "_quick_guide_dialog", None)
        if existing is not None:
            existing.raise_()
            existing.activateWindow()
            return existing
        dlg = QuickGuideDialog(self)
        dlg.finished.connect(lambda _r, d=dlg: self._forget_quick_guide(d))
        self._quick_guide_dialog = dlg
        dlg.show()
        return dlg

    def _forget_quick_guide(self, dlg: QuickGuideDialog) -> None:
        if getattr(self, "_quick_guide_dialog", None) is dlg:
            self._quick_guide_dialog = None
        dlg.deleteLater()

    def open_about_dialog(self) -> AboutDialog:
        dlg = AboutDialog(self)
        dlg.show()
        return dlg
