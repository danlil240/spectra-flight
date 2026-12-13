"""GUI tests for offline Quick Guide, welcome workflow cues, empty states, menus, and form UX."""

from __future__ import annotations

from PySide6.QtCore import qInstallMessageHandler
from PySide6.QtGui import QKeySequence
from PySide6.QtWidgets import QLabel

from spectra_flight.app import icons, plot_panel, theme
from spectra_flight.app import window_help as help_module
from spectra_flight.app.findings_panel import FindingsPanel
from spectra_flight.app.main_window import MainWindow
from spectra_flight.app.signal_browser import SignalBrowser
from spectra_flight.app.timeline import TimelineWidget
from spectra_flight.app.vehicle_form import VehicleFileForm
from spectra_flight.app.welcome_view import WelcomeView
from spectra_flight.app.window_help import DOCS_BASE_URL, QuickGuideDialog
from tests.app.test_modern_ui import _sample_results
from tests.synth import quad_hover_log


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


def test_view_menu_keeps_dock_toggles_after_startup(qtbot, tmp_path, monkeypatch):
    monkeypatch.setattr(plot_panel, "load_spectra", lambda: object())
    win = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(win)
    win.show()

    assert win.view_menu.menuAction() in win.menuBar().actions()
    actions = win.view_menu.actions()
    assert win.whole_flight_action in actions
    for dock in (win.timeline_dock, win.signal_browser_dock):
        toggle = dock.toggleViewAction()
        assert toggle in actions
        toggle.trigger()
        assert not dock.isVisible()
        toggle.trigger()
        assert dock.isVisible()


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


def test_welcome_view_workflow_strip_and_vehicle_guide_signals(qtbot):
    welcome = WelcomeView()
    qtbot.addWidget(welcome)
    welcome.show()
    seen: list[str] = []
    welcome.vehicle_requested.connect(lambda: seen.append("vehicle"))
    welcome.guide_requested.connect(lambda: seen.append("guide"))
    welcome.vehicle_button.click()
    welcome.guide_button.click()
    assert seen == ["vehicle", "guide"]
    all_text = " ".join(lbl.text() for lbl in welcome.findChildren(QLabel))
    assert "Open Log" in all_text and "Inspect" in all_text and "Vehicle" in all_text


def test_empty_state_hints_toggle_cleanly_on_load_and_clear(qtbot):
    res = _sample_results()
    log = quad_hover_log(duration_s=120.0)

    panel = FindingsPanel()
    qtbot.addWidget(panel)
    panel.show()
    assert panel._empty_hint.isVisible()
    panel.set_results(res)
    assert not panel._empty_hint.isVisible()
    panel.clear()
    assert panel._empty_hint.isVisible()

    tl = TimelineWidget()
    qtbot.addWidget(tl)
    tl.show()
    assert tl._empty_hint.isVisible()
    tl.set_results(res)
    assert not tl._empty_hint.isVisible()
    tl.clear()
    assert tl._empty_hint.isVisible()

    browser = SignalBrowser(lambda refs, cb: cb())
    qtbot.addWidget(browser)
    browser.show()
    assert browser._empty_hint.isVisible()
    browser.set_log(log)
    assert not browser._empty_hint.isVisible()
    browser.set_log(None)
    assert browser._empty_hint.isVisible()


def test_toolbar_has_vehicle_action_and_header_chips_have_menus_and_tooltips(
    qtbot, tmp_path, monkeypatch
):
    monkeypatch.setattr(plot_panel, "load_spectra", lambda: object())
    win = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(win)
    assert win.edit_vehicle_action in win.tools_toolbar.actions()
    assert win.flight_header._vehicle_chip.toolTip()
    assert win.flight_header._checks_chip.toolTip()
    assert win.flight_header._model_chip.toolTip()

    veh_menu = win._build_vehicle_chip_menu()
    veh_labels = [a.text() for a in veh_menu.actions() if not a.isSeparator()]
    assert any("Edit" in t for t in veh_labels)
    assert any("Choose" in t for t in veh_labels)
    assert any("Clear" in t for t in veh_labels)

    chk_menu = win._build_checks_chip_menu()
    assert len([a for a in chk_menu.actions() if not a.isSeparator()]) == 2

    mdl_menu = win._build_model_chip_menu()
    assert len([a for a in mdl_menu.actions() if not a.isSeparator()]) == 3


def test_vehicle_form_smart_wing_visibility_and_guidance_labels(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.show()

    # Untyped form keeps Wing visible
    assert form.wing_box.isVisibleTo(form)

    # Selecting multicopter with empty wing fields hides Wing
    form.type_combo.setCurrentIndex(form.type_combo.findData("multicopter"))
    assert not form.wing_box.isVisibleTo(form)

    # Selecting fixed_wing or vtol shows Wing
    form.type_combo.setCurrentIndex(form.type_combo.findData("fixed_wing"))
    assert form.wing_box.isVisibleTo(form)
    form.type_combo.setCurrentIndex(form.type_combo.findData("vtol"))
    assert form.wing_box.isVisibleTo(form)

    # Multicopter with non-empty wing value keeps Wing visible so user can see/clear it
    form.edits["wing.span_m"].setText("1.8")
    form.type_combo.setCurrentIndex(form.type_combo.findData("multicopter"))
    assert form.wing_box.isVisibleTo(form)

    # Guidance text and FRD rotor hint are present
    all_text = " ".join(lbl.text() for lbl in form.findChildren(QLabel))
    assert "CA_ROTOR" in all_text
    assert "drag" in all_text.lower()
