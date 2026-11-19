from __future__ import annotations

import threading
from dataclasses import replace

import pytest
from PySide6.QtCore import QMimeData, QPointF, Qt, QUrl
from PySide6.QtGui import QDropEvent
from PySide6.QtWidgets import QApplication

from spectra_flight.app import main_window as main_window_module
from spectra_flight.app.main_window import MainWindow
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import write_results
from tests.synth import quad_hover_log

pytestmark = pytest.mark.gui

ROLL = "tuning.rate.roll.tracking"
PITCH = "tuning.rate.pitch.tracking"


@pytest.fixture(scope="module")
def log():
    return quad_hover_log(duration_s=120.0)


@pytest.fixture
def results_file(tmp_path, log):
    results, derived = analyze_log(log)
    for f in results.findings:  # the synthetic flight has no failure; make one for ordering
        if f.id == ROLL:
            f.level = "fail"
    path = tmp_path / "quad.results.json"
    write_results(results, path, derived)
    return path


@pytest.fixture
def window(qtbot, tmp_path):
    w = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(w)
    w.show()
    return w


def test_load_results_shows_findings_and_emits(window, qtbot, results_file, log):
    with qtbot.waitSignal(window.results_loaded) as blocker:
        window.load_results(results_file, log)
    assert blocker.args[0] is window.results
    assert window.log is log
    assert window.findings_panel.select_finding(ROLL)  # the finding is in the tree


def test_selecting_the_failing_finding_shows_its_plot_at_its_window(
    window, qtbot, results_file, log
):
    window.load_results(results_file, log)
    finding = next(f for f in window.results.findings if f.id == ROLL)
    with qtbot.waitSignal(window.plot_shown, timeout=10000) as blocker:
        window.findings_panel.select_finding(ROLL)
    spec = blocker.args[0]
    assert spec.id == "tuning.rate.roll"
    t0, t1 = finding.window
    pad = 0.25 * (t1 - t0)
    view_t0, view_t1 = window.plot_view.time_range()
    assert view_t0 == pytest.approx(t0 - pad)
    assert view_t1 == pytest.approx(t1 + pad)
    assert len(window.plot_view._panels) == len(spec.panels) == 2
    assert window._center.currentWidget() is window.plot_view


def test_derived_signals_resolve_from_the_derived_file(window, results_file, log):
    window.load_results(results_file, log)
    sig = window.resolve_signal("derived:rate.roll.error")
    assert len(sig.t) > 0
    with pytest.raises(KeyError):
        window.resolve_signal("derived:nope")
    with pytest.raises(KeyError):
        window.resolve_signal("not a ref")
    with pytest.raises(KeyError):
        window.resolve_signal("battery_status.nope")


def test_finding_without_a_plot_shows_its_signals_in_one_panel(window, qtbot, results_file, log):
    window.load_results(results_file, log)
    bare = replace(
        next(f for f in window.results.findings if f.id == ROLL),
        id="x",
        plot=None,
        signals=["vehicle_angular_velocity.xyz[0]", "battery_status.voltage_v"],
        window=(30.0, 40.0),
    )
    with qtbot.waitSignal(window.plot_shown, timeout=10000) as blocker:
        window.show_finding(bare)
    spec = blocker.args[0]
    assert [p.signals for p in spec.panels] == [bare.signals]
    assert spec.window == (30.0, 40.0)
    assert len(window.plot_view._panels) == 1


def test_finding_without_plot_or_signals_leaves_the_plot_alone(window, results_file, log):
    window.load_results(results_file, log)
    bare = replace(next(f for f in window.results.findings if f.id == ROLL), plot=None, signals=[])
    window.show_finding(bare)
    assert window.plot_view._panels == []
    assert "no plot" in window.statusBar().currentMessage()


def test_whole_flight_action_fits_everything(window, qtbot, results_file, log):
    window.load_results(results_file, log)
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.findings_panel.select_finding(ROLL)
    window.whole_flight_action.trigger()
    t0, t1 = window.plot_view.time_range()
    assert t0 == pytest.approx(0.0, abs=1.0)
    assert t1 > 100.0


def test_topics_load_off_the_gui_thread_and_merge_on_it(
    window, qtbot, results_file, log, monkeypatch
):
    """A topic that is in the file but not in memory is loaded by a pool thread."""
    needed = "vehicle_angular_velocity"
    lazy = replace(
        log,
        topics={k: v for k, v in log.topics.items() if k[0] != needed},
        logged_topics=sorted(set(log.logged_topics) | {(needed, 0)}),
    )
    seen = {}

    def fake_ensure(scratch, topics):
        seen["thread"] = threading.current_thread()
        seen["topics"] = set(topics)
        scratch.topics[(needed, 0)] = log.topics[(needed, 0)]

    monkeypatch.setattr(main_window_module, "ensure_topics", fake_ensure)
    window.load_results(results_file, lazy)
    assert (needed, 0) not in lazy.topics
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.findings_panel.select_finding(ROLL)
    assert seen["thread"] is not threading.main_thread()
    assert seen["topics"] == {needed}
    assert (needed, 0) in lazy.topics
    assert len(window.plot_view._panels) == 2
    assert QApplication.overrideCursor() is None  # busy cursor restored


def test_a_failed_topic_load_still_draws_with_notices(
    window, qtbot, results_file, log, monkeypatch
):
    needed = "vehicle_angular_velocity"
    lazy = replace(
        log,
        topics={k: v for k, v in log.topics.items() if k[0] != needed},
        logged_topics=sorted(set(log.logged_topics) | {(needed, 0)}),
    )

    def broken(scratch, topics):
        raise ValueError("disk gone")

    monkeypatch.setattr(main_window_module, "ensure_topics", broken)
    window.load_results(results_file, lazy)
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.findings_panel.select_finding(ROLL)
    assert QApplication.overrideCursor() is None
    first = window.plot_view._panels[0]
    assert first.axes is None  # a notice stands where the missing signal would be plotted
    assert window.plot_view._panels[1].axes is not None


def test_a_newer_selection_wins_over_a_slow_load(window, qtbot, results_file, log, monkeypatch):
    needed = "vehicle_angular_velocity"
    lazy = replace(
        log,
        topics={k: v for k, v in log.topics.items() if k[0] != needed},
        logged_topics=sorted(set(log.logged_topics) | {(needed, 0)}),
    )
    gate = threading.Event()

    def slow(scratch, topics):
        gate.wait(5)
        scratch.topics[(needed, 0)] = log.topics[(needed, 0)]

    monkeypatch.setattr(main_window_module, "ensure_topics", slow)
    window.load_results(results_file, lazy)
    shown = []
    window.plot_shown.connect(shown.append)
    window.findings_panel.select_finding(ROLL)  # waits on the gate
    window.findings_panel.select_finding("summary.battery_min_voltage")  # needs no load
    qtbot.waitUntil(lambda: len(shown) == 1, timeout=10000)
    gate.set()
    qtbot.wait(300)
    assert [s.id for s in shown] == ["summary.battery_min_voltage.plot"]


def test_failed_analysis_shows_the_error_and_stays_usable(
    window, qtbot, tmp_path, results_file, log
):
    window.load_results(results_file, log)
    window.open_log(tmp_path / "missing.ulg")
    qtbot.waitUntil(lambda: "could not be analysed" in window._message.text(), timeout=30000)
    assert "missing.ulg" in window._message.text()
    assert window._center.currentWidget() is window._message
    assert window.results is None
    window.load_results(results_file, log)  # still works afterwards
    assert window.results is not None


def test_open_log_uses_the_cache_and_loads_the_log_in_the_background(
    window, qtbot, tmp_path, results_file, log, monkeypatch
):
    from spectra_flight.app.worker import cache_dir_for

    ulg = tmp_path / "quad.ulg"
    ulg.write_bytes(b"x")
    directory = cache_dir_for(ulg, tmp_path / "cache")
    directory.mkdir(parents=True)
    for source in results_file.parent.glob("quad.*"):
        (directory / source.name).write_bytes(source.read_bytes())
    calls = []

    def fake_load(path, topics=None):
        calls.append((path, set(topics)))
        assert threading.current_thread() is not threading.main_thread()
        return log

    monkeypatch.setattr(main_window_module, "load_ulog", fake_load)
    with qtbot.waitSignal(window.results_loaded, timeout=10000):
        window.open_log(ulg)
    assert calls == [(ulg, set())]  # metadata only: no topic data
    assert window.log is log
    assert window.windowTitle().startswith("quad.ulg")


def test_drop_of_a_ulg_opens_it(window, tmp_path, monkeypatch):
    opened = []
    monkeypatch.setattr(window, "open_log", opened.append)
    mime = QMimeData()
    mime.setUrls([QUrl.fromLocalFile(str(tmp_path / "a.ULG"))])
    window.dropEvent(
        QDropEvent(
            QPointF(5, 5),
            Qt.DropAction.CopyAction,
            mime,
            Qt.MouseButton.LeftButton,
            Qt.KeyboardModifier.NoModifier,
        )
    )
    assert opened == [tmp_path / "a.ULG"]
    other = QMimeData()
    other.setUrls([QUrl.fromLocalFile(str(tmp_path / "a.txt"))])
    window.dropEvent(
        QDropEvent(
            QPointF(5, 5),
            Qt.DropAction.CopyAction,
            other,
            Qt.MouseButton.LeftButton,
            Qt.KeyboardModifier.NoModifier,
        )
    )
    assert len(opened) == 1


def test_menu_has_open_with_ctrl_o_and_whole_flight_with_home(window):
    assert window.open_action.shortcut().toString() == "Ctrl+O"
    assert window.whole_flight_action.shortcut().toString() == "Home"
