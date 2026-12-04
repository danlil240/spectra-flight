"""GUI tests for offline Quick Guide, welcome workflow cues, empty states, menus, and form UX."""

from __future__ import annotations

from PySide6.QtCore import qInstallMessageHandler
from PySide6.QtGui import QKeySequence

from spectra_flight.app import icons, plot_panel, theme
from spectra_flight.app import window_help as help_module
from spectra_flight.app.main_window import MainWindow
from spectra_flight.app.window_help import DOCS_BASE_URL, QuickGuideDialog


def test_new_vector_icons_render(qtbot):
    for name in ("vehicle", "catalog"):
        assert not icons.icon(name).isNull()


def test_quick_guide_dialog_tabs_docs_button_and_zero_qss_warnings(qtbot, monkeypatch):
    warnings: list[str] = []

    def handler(_mode, _ctx, message: str) -> None:
        if "Could not parse stylesheet" in message:
            warnings.append(message)

    opened: list[str] = []
    monkeypatch.setattr(
        help_module.QDesktopServices,
        "openUrl",
        staticmethod(lambda url: opened.append(url.toString()) or True),
    )

    prev = qInstallMessageHandler(handler)
    try:
        theme.apply_theme(force=True)
        dlg = QuickGuideDialog()
        qtbot.addWidget(dlg)
        dlg.show()
        dlg.grab()
        tab_titles = [dlg.tabs.tabText(i) for i in range(dlg.tabs.count())]
        assert tab_titles == ["Workflow", "Shortcuts & Controls", "Vehicle & Propulsion"]
        dlg.docs_button.click()
        assert opened == [DOCS_BASE_URL]
    finally:
        qInstallMessageHandler(prev)
    assert warnings == []


def test_help_f1_and_toolbar_open_offline_quick_guide(qtbot, tmp_path, monkeypatch):
    monkeypatch.setattr(plot_panel, "load_spectra", lambda: object())
    win = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(win)
    assert win.quick_guide_action.shortcut() == QKeySequence(QKeySequence.StandardKey.HelpContents)
    assert win.help_docs_action.shortcut().isEmpty()
    assert win.quick_guide_action in win.tools_toolbar.actions()
    dlg = win.open_quick_guide_dialog()
    assert isinstance(dlg, QuickGuideDialog)
    assert dlg.isVisible()
    dlg.close()
