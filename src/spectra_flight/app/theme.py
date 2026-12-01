"""Modern obsidian-dark design system for `spectra-flight-app`.

Matches Spectra's `night` plot canvas seamlessly with deep slate surfaces, hairline borders,
luminous indigo primary accents, cyan telemetry highlights, and pill-style status colors.
"""

from __future__ import annotations

from PySide6.QtGui import QColor, QFont, QFontDatabase, QPalette
from PySide6.QtWidgets import QApplication

# ── Core palette tokens ──────────────────────────────────────────────────────

BG_APP = "#0a0d14"  # Main canvas & window backdrop (matches Spectra night)
BG_SURFACE = "#111622"  # Cards, docks, panels
BG_SURFACE_ALT = "#0e131e"  # Subtle alternating table/tree row
BG_ELEVATED = "#171e2e"  # Inputs, secondary buttons, headers
BG_HOVER = "#1e273c"  # Hover surface
BG_ACTIVE = "#26314c"  # Pressed / selected subtle surface

BORDER_SUBTLE = "#1b2335"  # Hairline card & dock separators
BORDER_DEFAULT = "#28344d"  # Inputs, buttons, pills
BORDER_STRONG = "#364566"  # Hovered borders
BORDER_FOCUS = "#6366f1"  # Focused input border

ACCENT = "#6366f1"  # Primary indigo CTA & active indicator
ACCENT_HOVER = "#7c7ff7"
ACCENT_PRESSED = "#4f46e5"
ACCENT_SOFT = "rgba(99, 102, 241, 0.16)"
ACCENT_BORDER = "rgba(129, 140, 248, 0.45)"

CYAN = "#38bdf8"  # Secondary telemetry highlight
CYAN_SOFT = "rgba(56, 189, 248, 0.14)"

TEXT_PRIMARY = "#f1f5f9"
TEXT_SECONDARY = "#94a3b8"
TEXT_MUTED = "#64748b"
TEXT_ON_ACCENT = "#ffffff"

# Semantic status colors — vivid and accessible on dark obsidian surfaces
STATUS_PASS = "#10b981"
STATUS_PASS_TEXT = "#34d399"
STATUS_PASS_BG = "#0d2922"
STATUS_PASS_BORDER = "#165c47"

STATUS_WARN = "#f59e0b"
STATUS_WARN_TEXT = "#fbbf24"
STATUS_WARN_BG = "#2b200d"
STATUS_WARN_BORDER = "#6e4d12"

STATUS_FAIL = "#f43f5e"
STATUS_FAIL_TEXT = "#fb7185"
STATUS_FAIL_BG = "#2d111a"
STATUS_FAIL_BORDER = "#7f1d34"

STATUS_INFO = "#38bdf8"
STATUS_INFO_TEXT = "#7dd3fc"
STATUS_INFO_BG = "#0d2233"
STATUS_INFO_BORDER = "#174b6d"

LEVEL_STYLES: dict[str, tuple[str, str, str, str]] = {
    # level -> (dot/accent hex, text hex, pill bg hex, pill border hex)
    "fail": (STATUS_FAIL, STATUS_FAIL_TEXT, STATUS_FAIL_BG, STATUS_FAIL_BORDER),
    "warning": (STATUS_WARN, STATUS_WARN_TEXT, STATUS_WARN_BG, STATUS_WARN_BORDER),
    "info": (STATUS_INFO, STATUS_INFO_TEXT, STATUS_INFO_BG, STATUS_INFO_BORDER),
    "pass": (STATUS_PASS, STATUS_PASS_TEXT, STATUS_PASS_BG, STATUS_PASS_BORDER),
}

DIFF_STATUS_HEX: dict[str, str] = {
    "regressed": STATUS_FAIL_TEXT,
    "improved": STATUS_PASS_TEXT,
    "changed": STATUS_WARN_TEXT,
    "unchanged": TEXT_MUTED,
}

# ── Typography ───────────────────────────────────────────────────────────────

_UI_CANDIDATES = (
    "Inter",
    "Segoe UI Variable",
    "Segoe UI",
    "Ubuntu",
    "Cantarell",
    "Arial",
    "DejaVu Sans",
)
_MONO_CANDIDATES = (
    "JetBrains Mono",
    "Cascadia Code",
    "Cascadia Mono",
    "Fira Code",
    "Consolas",
    "DejaVu Sans Mono",
    "Courier New",
)


def _pick_family(candidates: tuple[str, ...], fallback: str) -> str:
    """Return the first installed font family so Qt QSS never renders missing-font tofu."""
    if QApplication.instance() is None:
        return fallback
    installed = set(QFontDatabase.families())
    for name in candidates:
        if name in installed:
            return name
    return fallback


def ui_family() -> str:
    default = (
        QFontDatabase.systemFont(QFontDatabase.SystemFont.GeneralFont).family()
        if QApplication.instance() is not None
        else "Segoe UI"
    )
    return _pick_family(_UI_CANDIDATES, default)


def mono_family() -> str:
    default = (
        QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont).family()
        if QApplication.instance() is not None
        else "Consolas"
    )
    return _pick_family(_MONO_CANDIDATES, default)


def ui_font(size_pt: int = 10, weight: QFont.Weight = QFont.Weight.Normal) -> QFont:
    font = QFont(ui_family(), size_pt)
    font.setWeight(weight)
    return font


def mono_font(size_pt: int = 10, weight: QFont.Weight = QFont.Weight.Normal) -> QFont:
    font = QFont(mono_family(), size_pt)
    font.setWeight(weight)
    font.setStyleHint(QFont.StyleHint.Monospace)
    return font


# ── Palette & global stylesheet ──────────────────────────────────────────────

_THEME_APPLIED_PROP = "_spectra_flight_obsidian_theme"


def build_palette() -> QPalette:
    """Dark QPalette aligned with the obsidian QSS so custom painters inherit dark roles."""
    p = QPalette()
    bg_app = QColor(BG_APP)
    bg_surf = QColor(BG_SURFACE)
    bg_alt = QColor(BG_SURFACE_ALT)
    bg_elev = QColor(BG_ELEVATED)
    text = QColor(TEXT_PRIMARY)
    text_dim = QColor(TEXT_MUTED)
    border = QColor(BORDER_DEFAULT)
    border_soft = QColor(BORDER_SUBTLE)

    for group in (
        QPalette.ColorGroup.Active,
        QPalette.ColorGroup.Inactive,
        QPalette.ColorGroup.Disabled,
    ):
        disabled = group == QPalette.ColorGroup.Disabled
        fg = text_dim if disabled else text
        p.setColor(group, QPalette.ColorRole.Window, bg_app)
        p.setColor(group, QPalette.ColorRole.WindowText, fg)
        p.setColor(group, QPalette.ColorRole.Base, bg_surf)
        p.setColor(group, QPalette.ColorRole.AlternateBase, bg_alt)
        p.setColor(group, QPalette.ColorRole.Text, fg)
        p.setColor(group, QPalette.ColorRole.PlaceholderText, text_dim)
        p.setColor(group, QPalette.ColorRole.Button, bg_elev)
        p.setColor(group, QPalette.ColorRole.ButtonText, fg)
        p.setColor(group, QPalette.ColorRole.BrightText, QColor(STATUS_FAIL_TEXT))
        p.setColor(group, QPalette.ColorRole.ToolTipBase, bg_elev)
        p.setColor(group, QPalette.ColorRole.ToolTipText, text)
        p.setColor(group, QPalette.ColorRole.Highlight, border if disabled else QColor("#242e52"))
        p.setColor(group, QPalette.ColorRole.HighlightedText, text_dim if disabled else text)
        p.setColor(group, QPalette.ColorRole.Link, QColor(CYAN))
        p.setColor(group, QPalette.ColorRole.LinkVisited, QColor(ACCENT_HOVER))
        p.setColor(group, QPalette.ColorRole.Light, border)
        p.setColor(group, QPalette.ColorRole.Midlight, border_soft)
        p.setColor(group, QPalette.ColorRole.Mid, border_soft)
        p.setColor(group, QPalette.ColorRole.Dark, bg_app)
        p.setColor(group, QPalette.ColorRole.Shadow, bg_app)
    return p


def build_stylesheet() -> str:
    """Return the complete obsidian-dark QSS using verified installed font families."""
    ui_fam = ui_family()
    mono_fam = mono_family()
    return f"""
/* ── Global base ─────────────────────────────────────────────────────────── */
QWidget {{
    color: {TEXT_PRIMARY};
    font-family: "{ui_fam}";
    font-size: 13px;
    selection-background-color: rgba(99, 102, 241, 0.35);
    selection-color: {TEXT_PRIMARY};
}}

QMainWindow, QDialog {{
    background-color: {BG_APP};
}}

QMainWindow::separator {{
    background-color: {BORDER_SUBTLE};
    width: 1px;
    height: 1px;
}}

QMainWindow::separator:hover {{
    background-color: {ACCENT};
}}

/* ── Menu bar & dropdown menus ───────────────────────────────────────────── */
QMenuBar {{
    background-color: {BG_APP};
    border-bottom: 1px solid {BORDER_SUBTLE};
    padding: 3px 8px;
    spacing: 2px;
}}

QMenuBar::item {{
    background: transparent;
    color: {TEXT_SECONDARY};
    padding: 5px 10px;
    border-radius: 6px;
}}

QMenuBar::item:selected, QMenuBar::item:pressed {{
    background-color: {BG_ELEVATED};
    color: {TEXT_PRIMARY};
}}

QMenu {{
    background-color: {BG_SURFACE};
    border: 1px solid {BORDER_DEFAULT};
    border-radius: 10px;
    padding: 6px;
}}

QMenu::item {{
    padding: 7px 24px 7px 12px;
    border-radius: 6px;
    color: {TEXT_PRIMARY};
}}

QMenu::item:selected {{
    background-color: {BG_HOVER};
    color: {TEXT_PRIMARY};
}}

QMenu::item:disabled {{
    color: {TEXT_MUTED};
}}

QMenu::separator {{
    height: 1px;
    background-color: {BORDER_SUBTLE};
    margin: 5px 8px;
}}

/* ── Modern top toolbar ──────────────────────────────────────────────────── */
QToolBar {{
    background-color: {BG_SURFACE};
    border: none;
    border-bottom: 1px solid {BORDER_SUBTLE};
    padding: 6px 12px;
    spacing: 6px;
}}

QToolBar::separator {{
    width: 1px;
    background-color: {BORDER_DEFAULT};
    margin: 6px 6px;
}}

QToolButton {{
    background-color: transparent;
    color: {TEXT_SECONDARY};
    border: 1px solid transparent;
    border-radius: 8px;
    padding: 6px 11px;
    font-weight: 500;
    spacing: 6px;
}}

QToolButton:hover {{
    background-color: {BG_ELEVATED};
    border-color: {BORDER_DEFAULT};
    color: {TEXT_PRIMARY};
}}

QToolButton:pressed {{
    background-color: {BG_ACTIVE};
    color: {TEXT_PRIMARY};
}}

QToolButton:checked {{
    background-color: {ACCENT_SOFT};
    border-color: {ACCENT_BORDER};
    color: {TEXT_PRIMARY};
}}

QToolButton:disabled {{
    color: {TEXT_MUTED};
}}

QToolButton[primary="true"] {{
    background-color: {ACCENT};
    border: 1px solid {ACCENT_HOVER};
    color: {TEXT_ON_ACCENT};
    font-weight: 600;
    padding: 6px 14px;
}}

QToolButton[primary="true"]:hover {{
    background-color: {ACCENT_HOVER};
}}

QToolButton[primary="true"]:pressed {{
    background-color: {ACCENT_PRESSED};
}}

/* ── Docks & splitters ───────────────────────────────────────────────────── */
QDockWidget {{
    titlebar-close-icon: none;
    titlebar-normal-icon: none;
    color: {TEXT_SECONDARY};
    font-weight: 600;
}}

QDockWidget::title {{
    background-color: {BG_SURFACE};
    border-top: 1px solid {BORDER_SUBTLE};
    border-bottom: 1px solid {BORDER_SUBTLE};
    padding: 7px 12px;
    text-align: left;
    font-size: 11px;
    font-weight: 600;
    letter-spacing: 0.6px;
    text-transform: uppercase;
    color: {TEXT_SECONDARY};
}}

QSplitter::handle {{
    background-color: {BORDER_SUBTLE};
}}

QSplitter::handle:horizontal {{
    width: 1px;
}}

QSplitter::handle:vertical {{
    height: 1px;
}}

QSplitter::handle:hover {{
    background-color: {ACCENT};
}}

/* ── Status bar & progress bar ───────────────────────────────────────────── */
QStatusBar {{
    background-color: {BG_SURFACE};
    border-top: 1px solid {BORDER_SUBTLE};
    color: {TEXT_SECONDARY};
    font-size: 12px;
    padding: 2px 10px;
}}

QStatusBar::item {{
    border: none;
}}

QProgressBar {{
    background-color: {BG_ELEVATED};
    border: 1px solid {BORDER_DEFAULT};
    border-radius: 5px;
    height: 10px;
    text-align: center;
    color: transparent;
}}

QProgressBar::chunk {{
    background: qlineargradient(
        x1:0, y1:0, x2:1, y2:0,
        stop:0 {ACCENT},
        stop:1 {CYAN}
    );
    border-radius: 4px;
}}

/* ── Trees, tables & lists ───────────────────────────────────────────────── */
QTreeView, QTableView, QTableWidget, QListWidget {{
    background-color: {BG_SURFACE};
    alternate-background-color: {BG_SURFACE_ALT};
    border: 1px solid {BORDER_SUBTLE};
    border-radius: 8px;
    gridline-color: {BORDER_SUBTLE};
    outline: 0;
    color: {TEXT_PRIMARY};
    show-decoration-selected: 1;
}}

QTreeView::item, QTableView::item, QListWidget::item {{
    padding: 5px 8px;
    border: none;
}}

QTreeView::item:hover, QTableView::item:hover, QListWidget::item:hover {{
    background-color: {BG_ELEVATED};
}}

QTreeView::item:selected, QTableView::item:selected, QListWidget::item:selected {{
    background-color: rgba(99, 102, 241, 0.24);
    color: {TEXT_PRIMARY};
}}

QTreeView::branch:selected {{
    background-color: rgba(99, 102, 241, 0.24);
}}

QTreeView::branch:hover {{
    background-color: {BG_ELEVATED};
}}

QHeaderView::section {{
    background-color: {BG_ELEVATED};
    color: {TEXT_SECONDARY};
    border: none;
    border-bottom: 1px solid {BORDER_DEFAULT};
    border-right: 1px solid {BORDER_SUBTLE};
    padding: 6px 10px;
    font-size: 11px;
    font-weight: 600;
    text-transform: uppercase;
}}

QHeaderView::section:last {{
    border-right: none;
}}

QTableCornerButton::section {{
    background-color: {BG_ELEVATED};
    border: none;
    border-bottom: 1px solid {BORDER_DEFAULT};
}}

/* ── Inputs, combos, spinboxes, text views ───────────────────────────────── */
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit, QTextEdit {{
    background-color: {BG_ELEVATED};
    border: 1px solid {BORDER_DEFAULT};
    border-radius: 8px;
    padding: 6px 10px;
    color: {TEXT_PRIMARY};
}}

QLineEdit:hover, QComboBox:hover, QSpinBox:hover, QDoubleSpinBox:hover {{
    border-color: {BORDER_STRONG};
}}

QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus,
QPlainTextEdit:focus, QTextEdit:focus {{
    border-color: {BORDER_FOCUS};
    background-color: {BG_SURFACE};
}}

QLineEdit:disabled, QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {{
    background-color: {BG_SURFACE_ALT};
    color: {TEXT_MUTED};
    border-color: {BORDER_SUBTLE};
}}

QComboBox::drop-down {{
    border: none;
    width: 22px;
}}

QComboBox QAbstractItemView {{
    background-color: {BG_SURFACE};
    border: 1px solid {BORDER_DEFAULT};
    border-radius: 8px;
    padding: 4px;
    selection-background-color: {BG_HOVER};
}}

QPlainTextEdit, QTextEdit {{
    font-family: "{mono_fam}";
    font-size: 12px;
}}

/* ── Buttons ─────────────────────────────────────────────────────────────── */
QPushButton {{
    background-color: {BG_ELEVATED};
    border: 1px solid {BORDER_DEFAULT};
    border-radius: 8px;
    padding: 7px 14px;
    color: {TEXT_PRIMARY};
    font-weight: 500;
}}

QPushButton:hover {{
    background-color: {BG_HOVER};
    border-color: {BORDER_STRONG};
}}

QPushButton:pressed {{
    background-color: {BG_ACTIVE};
}}

QPushButton:disabled {{
    background-color: {BG_SURFACE_ALT};
    border-color: {BORDER_SUBTLE};
    color: {TEXT_MUTED};
}}

QPushButton[accent="true"], QPushButton:default {{
    background-color: {ACCENT};
    border: 1px solid {ACCENT_HOVER};
    color: {TEXT_ON_ACCENT};
    font-weight: 600;
}}

QPushButton[accent="true"]:hover, QPushButton:default:hover {{
    background-color: {ACCENT_HOVER};
}}

QPushButton[accent="true"]:pressed, QPushButton:default:pressed {{
    background-color: {ACCENT_PRESSED};
}}

QPushButton[accent="true"]:disabled, QPushButton:default:disabled {{
    background-color: #262c44;
    border-color: {BORDER_SUBTLE};
    color: {TEXT_MUTED};
}}

/* ── Filter chips & pills ────────────────────────────────────────────────── */
QPushButton[chip="true"], QToolButton[chip] {{
    background-color: {BG_ELEVATED};
    border: 1px solid {BORDER_SUBTLE};
    border-radius: 11px;
    padding: 2px 7px;
    font-size: 11px;
    font-weight: 600;
    color: {TEXT_SECONDARY};
}}

QPushButton[chip="true"]:hover, QToolButton[chip]:hover {{
    background-color: {BG_HOVER};
    border-color: {BORDER_DEFAULT};
    color: {TEXT_PRIMARY};
}}

QPushButton[chip="true"]:checked, QToolButton[chip="true"]:checked {{
    background-color: {ACCENT_SOFT};
    border-color: {ACCENT_BORDER};
    color: {TEXT_PRIMARY};
}}

QPushButton[chip="fail"]:checked, QToolButton[chip="fail"]:checked {{
    background-color: {STATUS_FAIL_BG};
    border-color: {STATUS_FAIL_BORDER};
    color: {STATUS_FAIL_TEXT};
}}

QPushButton[chip="warning"]:checked, QToolButton[chip="warning"]:checked {{
    background-color: {STATUS_WARN_BG};
    border-color: {STATUS_WARN_BORDER};
    color: {STATUS_WARN_TEXT};
}}

QPushButton[chip="pass"]:checked, QToolButton[chip="pass"]:checked {{
    background-color: {STATUS_PASS_BG};
    border-color: {STATUS_PASS_BORDER};
    color: {STATUS_PASS_TEXT};
}}

QPushButton[chip="info"]:checked, QToolButton[chip="info"]:checked {{
    background-color: {STATUS_INFO_BG};
    border-color: {STATUS_INFO_BORDER};
    color: {STATUS_INFO_TEXT};
}}

/* ── Group boxes & cards ─────────────────────────────────────────────────── */
QGroupBox {{
    background-color: {BG_SURFACE};
    border: 1px solid {BORDER_SUBTLE};
    border-radius: 10px;
    margin-top: 14px;
    padding: 14px 12px 10px 12px;
    font-weight: 600;
    color: {TEXT_SECONDARY};
}}

QGroupBox::title {{
    subcontrol-origin: margin;
    subcontrol-position: top left;
    left: 12px;
    padding: 0 6px;
    background-color: {BG_SURFACE};
    color: {TEXT_SECONDARY};
    font-size: 11px;
    font-weight: 600;
    letter-spacing: 0.5px;
    text-transform: uppercase;
}}

QFrame[card="true"] {{
    background-color: {BG_SURFACE};
    border: 1px solid {BORDER_SUBTLE};
    border-radius: 10px;
}}

QFrame[kpiCard="true"] {{
    background-color: {BG_SURFACE};
    border: 1px solid {BORDER_SUBTLE};
    border-radius: 10px;
}}

QFrame[kpiCard="true"]:hover {{
    border-color: {BORDER_DEFAULT};
    background-color: #141a28;
}}

/* ── Tabs ────────────────────────────────────────────────────────────────── */
QTabWidget::pane {{
    background-color: {BG_SURFACE};
    border: 1px solid {BORDER_SUBTLE};
    border-radius: 10px;
    top: -1px;
    padding: 6px;
}}

QTabBar::tab {{
    background-color: transparent;
    color: {TEXT_SECONDARY};
    padding: 7px 14px;
    margin-right: 4px;
    border-top-left-radius: 8px;
    border-top-right-radius: 8px;
    font-weight: 500;
}}

QTabBar::tab:hover {{
    background-color: {BG_ELEVATED};
    color: {TEXT_PRIMARY};
}}

QTabBar::tab:selected {{
    background-color: {BG_SURFACE};
    color: {TEXT_PRIMARY};
    border: 1px solid {BORDER_SUBTLE};
    border-bottom: 2px solid {ACCENT};
    font-weight: 600;
}}

/* ── Checkboxes ──────────────────────────────────────────────────────────── */
QCheckBox {{
    spacing: 8px;
    color: {TEXT_PRIMARY};
}}

QCheckBox::indicator {{
    width: 16px;
    height: 16px;
    border-radius: 4px;
    border: 1px solid {BORDER_STRONG};
    background-color: {BG_ELEVATED};
}}

QCheckBox::indicator:hover {{
    border-color: {ACCENT_HOVER};
}}

QCheckBox::indicator:checked {{
    background-color: {ACCENT};
    border-color: {ACCENT_HOVER};
}}

/* ── Scroll areas & slim modern scrollbars ───────────────────────────────── */
QScrollArea {{
    background: transparent;
    border: none;
}}

QScrollBar:vertical {{
    background: transparent;
    width: 10px;
    margin: 2px;
}}

QScrollBar::handle:vertical {{
    background: {BORDER_DEFAULT};
    min-height: 28px;
    border-radius: 4px;
}}

QScrollBar::handle:vertical:hover {{
    background: {BORDER_STRONG};
}}

QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical,
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {{
    background: none;
    height: 0px;
}}

QScrollBar:horizontal {{
    background: transparent;
    height: 10px;
    margin: 2px;
}}

QScrollBar::handle:horizontal {{
    background: {BORDER_DEFAULT};
    min-width: 28px;
    border-radius: 4px;
}}

QScrollBar::handle:horizontal:hover {{
    background: {BORDER_STRONG};
}}

QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal,
QScrollBar::add-page:horizontal, QScrollBar::sub-page:horizontal {{
    background: none;
    width: 0px;
}}

/* ── Tooltips ────────────────────────────────────────────────────────────── */
QToolTip {{
    background-color: {BG_ELEVATED};
    color: {TEXT_PRIMARY};
    border: 1px solid {BORDER_STRONG};
    border-radius: 6px;
    padding: 5px 8px;
    font-size: 12px;
}}
"""


def apply_theme(app: QApplication | None = None, *, force: bool = False) -> bool:
    """Apply the obsidian dark theme to the running QApplication (idempotent)."""
    target = app or QApplication.instance()
    if not isinstance(target, QApplication):
        return False
    if not force and target.property(_THEME_APPLIED_PROP):
        return False
    target.setStyle("Fusion")
    target.setPalette(build_palette())
    target.setFont(ui_font(10))
    target.setStyleSheet(build_stylesheet())
    target.setProperty(_THEME_APPLIED_PROP, True)
    return True
