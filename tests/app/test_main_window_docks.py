"""The timeline and signal browser docks and the spectra-px4 action of the main window."""

from __future__ import annotations

import sys
import threading
from dataclasses import replace

import pytest
from PySide6.QtGui import QAction
from PySide6.QtWidgets import QApplication

from spectra_flight.app import px4_handoff
from spectra_flight.app import window_tasks as window_tasks_module
from spectra_flight.app.main_window import MainWindow
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import write_results
from tests.synth import quad_hover_log

pytestmark = pytest.mark.gui

EXE = "spectra-px4.exe" if sys.platform == "win32" else "spectra-px4"


@pytest.fixture(scope="module")
def log():
    return quad_hover_log(duration_s=120.0)


@pytest.fixture
def results_file(tmp_path, log):
    results, derived = analyze_log(log)
    for f in results.findings:
        f.level = "info"  # nothing needs attention: no plot is drawn on load
    path = tmp_path / "quad.results.json"
    write_results(results, path, derived)
    return path


@pytest.fixture
def window(qtbot, tmp_path, monkeypatch):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    monkeypatch.setenv("PATH", str(bin_dir))  # no spectra-px4 unless a test puts one there
    monkeypatch.setenv("SPECTRA_ROOT", str(tmp_path / "Spectra"))
    w = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(w)
    w.show()
    return w


def loaded(window, results_file, log):
    window.load_results(results_file, log)
    return window


def test_loading_fills_both_docks(window, results_file, log):
    loaded(window, results_file, log)
    assert window.timeline.model.rowCount() == len(window.results.events) > 0
    assert "battery_status" in window.signal_browser.visible_topics()


def test_a_new_open_clears_both_docks(window, results_file, log):
    loaded(window, results_file, log)
    window._reset_views()
    assert window.timeline.model.rowCount() == 0
    assert window.signal_browser.visible_topics() == []
    assert not window.px4_action.isEnabled()


def test_timeline_click_centres_the_plots_keeping_the_span(window, results_file, log):
    loaded(window, results_file, log)
    window.plot_view.set_time_range(10.0, 30.0)
    window.timeline.time_selected.emit(70.0)
    t0, t1 = window.plot_view.time_range()
    assert (t0, t1) == pytest.approx((60.0, 80.0))


def test_timeline_drag_sets_the_range(window, results_file, log):
    loaded(window, results_file, log)
    window.timeline.range_selected.emit(40.0, 50.0)
    assert window.plot_view.time_range() == (40.0, 50.0)


def test_plot_range_changes_move_the_bracket(window, results_file, log):
    loaded(window, results_file, log)
    window.plot_view.set_time_range(12.0, 24.0)
    assert window.timeline.strip.view_range() == (12.0, 24.0)


def test_browser_activation_adds_the_signal_to_the_plot(window, qtbot, results_file, log):
    loaded(window, results_file, log)
    window.signal_browser.signal_activated.emit("battery_status.voltage_v")
    assert window.plot_view._specs[-1].signals == ["battery_status.voltage_v"]
    assert window._center.currentWidget() is window.plot_view
    assert window.plot_view._panels[-1].axes is not None


def test_expanding_and_adding_a_signal_of_an_unloaded_topic_loads_off_the_gui_thread(
    window, qtbot, results_file, log, monkeypatch
):
    needed = "battery_status"
    lazy = replace(log, topics={k: v for k, v in log.topics.items() if k[0] != needed})
    seen = []

    def fake_ensure(scratch, topics):
        seen.append((threading.current_thread(), set(topics)))
        scratch.topics[(needed, 0)] = log.topics[(needed, 0)]

    monkeypatch.setattr(window_tasks_module, "ensure_topics", fake_ensure)
    loaded(window, results_file, lazy)
    browser = window.signal_browser
    model = browser.tree.model()
    index = next(
        model.index(r, 0) for r in range(model.rowCount()) if model.index(r, 0).data() == needed
    )
    browser.tree.expand(index)
    assert model.index(0, 0, index).data() == "loading..."
    qtbot.waitUntil(lambda: "voltage_v" in browser.fields_of(needed), timeout=10000)
    assert seen[0][0] is not threading.main_thread() and seen[0][1] == {needed}
    child = next(
        model.index(r, 0, index)
        for r in range(model.rowCount(index))
        if model.index(r, 0, index).data() == "voltage_v"
    )
    browser.tree.activated.emit(child)
    assert window.plot_view._specs[-1].signals == ["battery_status.voltage_v"]
    assert len(seen) == 1  # the topic was already in memory the second time
    assert window.statusBar().currentMessage() != "Loading signals..."
    assert QApplication.overrideCursor() is None


def test_view_menu_toggles_both_docks(window):
    for dock in (window.timeline_dock, window.signal_browser_dock):
        assert dock.isVisible()
        dock.toggleViewAction().trigger()
        assert not dock.isVisible()
        dock.toggleViewAction().trigger()
        assert dock.isVisible()
    view = next(a.menu() for a in window.menuBar().actions() if a.text() == "&View")
    assert window.timeline_dock.toggleViewAction() in view.actions()
    assert window.signal_browser_dock.toggleViewAction() in view.actions()


def test_navigation_keys_stay_with_the_widgets(window):
    shortcuts = {a.shortcut().toString() for a in window.findChildren(QAction)}
    assert "Home" not in shortcuts and "Ctrl+Home" in shortcuts


def test_px4_action_is_disabled_with_a_tooltip_when_not_found(window, results_file, log, tmp_path):
    loaded(window, results_file, replace(log, path=tmp_path / "a.ulg"))
    assert not window.px4_action.isEnabled()
    tip = window.px4_action.toolTip()
    assert "spectra-px4 was not found" in tip and "PATH" in tip
    assert str(tmp_path / "Spectra" / "build-win") in tip


def test_px4_action_starts_the_tool_with_the_log(window, results_file, log, tmp_path, monkeypatch):
    exe = tmp_path / "bin" / EXE
    exe.write_bytes(b"")
    exe.chmod(0o755)
    calls = []
    monkeypatch.setattr(
        px4_handoff, "_start_detached", lambda program, args: calls.append((program, args)) or True
    )
    ulg = tmp_path / "a.ulg"
    loaded(window, results_file, replace(log, path=ulg))
    assert window.px4_action.isEnabled()
    window.px4_action.trigger()
    assert len(calls) == 1
    assert calls[0][1] == ["--ulog", str(ulg)]
    assert calls[0][0].lower().endswith(EXE)


def test_px4_action_needs_a_log_on_disk(window, results_file, log, tmp_path):
    exe = tmp_path / "bin" / EXE
    exe.write_bytes(b"")
    exe.chmod(0o755)
    loaded(window, results_file, log)  # the synthetic log has no file
    assert not window.px4_action.isEnabled()
    assert window.px4_action.toolTip() == "Open a log first"
