from __future__ import annotations

import json
import threading
from dataclasses import replace
from pathlib import Path

import pytest
from PySide6.QtCore import QMimeData, QPointF, Qt, QThreadPool, QUrl
from PySide6.QtGui import QDropEvent
from PySide6.QtWidgets import QApplication

from spectra_flight.app import main_window as main_window_module
from spectra_flight.app import window_tasks as window_tasks_module
from spectra_flight.app import worker as worker_module
from spectra_flight.app.main_window import MainWindow
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import read_results, referenced_topics, write_results
from tests.synth import quad_hover_log

pytestmark = pytest.mark.gui

ROLL = "tuning.rate.roll.tracking"
PITCH = "tuning.rate.pitch.tracking"


@pytest.fixture(scope="module")
def log():
    return quad_hover_log(duration_s=120.0)


@pytest.fixture
def make_results_file(tmp_path, log):
    """Results of the synthetic flight with chosen levels: {"all": level} or {id: level}."""

    def make(levels: dict[str, str], name: str = "quad") -> Path:
        results, derived = analyze_log(log)
        for f in results.findings:
            f.level = levels.get(f.id, levels.get("all", f.level))
        path = tmp_path / f"{name}.results.json"
        write_results(results, path, derived)
        return path

    return make


@pytest.fixture
def results_file(make_results_file):
    # the synthetic flight has no failure; make one (the first in display order after load)
    return make_results_file({ROLL: "fail"})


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


def test_loading_selects_the_first_failure_and_shows_its_plot_at_its_window(
    window, qtbot, results_file, log
):
    with qtbot.waitSignal(window.plot_shown, timeout=10000) as blocker:
        window.load_results(results_file, log)
    finding = next(f for f in window.results.findings if f.id == ROLL)
    assert window.findings_panel.tree.currentIndex().siblingAtColumn(0).data() == finding.title
    spec = blocker.args[0]
    assert spec.id == "tuning.rate.roll"
    t0, t1 = finding.window
    pad = 0.25 * (t1 - t0)
    view_t0, view_t1 = window.plot_view.time_range()
    assert view_t0 == pytest.approx(t0 - pad)
    assert view_t1 == pytest.approx(t1 + pad)
    assert len(window.plot_view._panels) == len(spec.panels) == 2
    assert window._center.currentWidget() is window.plot_view


def test_a_failure_in_a_later_job_beats_a_warning_in_an_earlier_one(
    window, qtbot, make_results_file, log
):
    path = make_results_file({"summary.battery_min_voltage": "warning", PITCH: "fail"})
    with qtbot.waitSignal(window.plot_shown, timeout=10000) as blocker:
        window.load_results(path, log)
    assert blocker.args[0].id == "tuning.rate.pitch"


def test_loading_selects_the_first_warning_when_there_is_no_failure(
    window, qtbot, make_results_file, log
):
    path = make_results_file(
        {"all": "pass", "summary.rc_loss": "warning", "summary.gps.eph": "warning"}
    )
    with qtbot.waitSignal(window.plot_shown, timeout=10000) as blocker:
        window.load_results(path, log)
    first = blocker.args[0]
    assert first.id in ("summary.rc_loss.plot", "summary.gps.eph.plot")
    ids = [f.id for f in window.results.findings if f.level == "warning"]
    assert first.id == f"{ids[0]}.plot"  # the first one in display order


def test_nothing_is_selected_when_nothing_needs_attention(window, qtbot, make_results_file, log):
    path = make_results_file({"all": "info"})
    shown = []
    window.plot_shown.connect(shown.append)
    window.load_results(path, log)
    qtbot.wait(200)
    assert shown == []
    assert not window.findings_panel.tree.currentIndex().isValid()
    assert window._center.currentWidget() is window._message
    assert window._message.text() == "Select a finding to see its plots."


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
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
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


def test_a_bare_panel_is_labelled_by_its_signals_not_the_findings_unit(
    window, qtbot, results_file, log
):
    # A step finding without a curve, or a limits finding without a number, has the unit "%"
    # (its value's) over signals in rad/s, m/s or m.
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.load_results(results_file, log)
    roll = next(f for f in window.results.findings if f.id == ROLL)
    bare = replace(roll, id="x", plot=None, unit="%", value=None)
    derived = window.spec_for(replace(bare, signals=["derived:rate.roll.error"]))
    assert derived.panels[0].ylabel == "[rad/s]"  # the derived signal's own unit
    logged = window.spec_for(replace(bare, signals=["vehicle_angular_velocity.xyz[0]"]))
    assert logged.panels[0].ylabel == ""  # a log field has no unit: a neutral label
    mixed = window.spec_for(
        replace(bare, signals=["derived:rate.roll.error", "vehicle_angular_velocity.xyz[0]"])
    )
    assert mixed.panels[0].ylabel == ""


def test_finding_without_plot_or_signals_leaves_the_plot_alone(window, qtbot, results_file, log):
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.load_results(results_file, log)
    before = list(window.plot_view._panels)
    bare = replace(next(f for f in window.results.findings if f.id == ROLL), plot=None, signals=[])
    window.show_finding(bare)
    assert window.plot_view._panels == before
    assert "no plot" in window.statusBar().currentMessage()


def test_whole_flight_action_fits_everything(window, qtbot, results_file, log):
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.load_results(results_file, log)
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

    monkeypatch.setattr(window_tasks_module, "ensure_topics", fake_ensure)
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.load_results(results_file, lazy)  # selects the failing finding, loads its topic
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

    monkeypatch.setattr(window_tasks_module, "ensure_topics", broken)
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.load_results(results_file, lazy)
    qtbot.waitUntil(lambda: "disk gone" in window.statusBar().currentMessage(), timeout=5000)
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

    monkeypatch.setattr(window_tasks_module, "ensure_topics", slow)
    shown = []
    window.plot_shown.connect(shown.append)
    window.load_results(results_file, lazy)  # auto-selects ROLL, which waits on the gate
    window.findings_panel.select_finding("summary.battery_min_voltage")  # needs no load
    qtbot.waitUntil(lambda: len(shown) == 1, timeout=10000)
    gate.set()
    qtbot.wait(300)
    assert [s.id for s in shown] == ["summary.battery_min_voltage.plot"]


def test_failed_analysis_shows_the_error_and_stays_usable(
    window, qtbot, tmp_path, results_file, log
):
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
        window.load_results(results_file, log)
    window.open_log(tmp_path / "missing.ulg")
    qtbot.waitUntil(lambda: "could not be analysed" in window._message.text(), timeout=30000)
    assert "missing.ulg" in window._message.text()
    assert window._center.currentWidget() is window._message
    assert window.results is None
    with qtbot.waitSignal(window.plot_shown, timeout=10000):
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

    monkeypatch.setattr(window_tasks_module, "load_ulog", fake_load)
    with qtbot.waitSignal(window.results_loaded, timeout=10000):
        window.open_log(ulg)
    # one pass loads exactly the topics the findings and plots need, so a click draws at once
    assert calls == [(ulg, referenced_topics(read_results(results_file)))]
    assert calls[0][1]  # the synthetic flight's findings do reference topics
    assert window.log is log
    assert window.windowTitle().startswith("quad.ulg")


def test_a_malformed_results_file_shows_the_error_instead_of_raising(
    window, qtbot, tmp_path, results_file, log, monkeypatch
):
    import json

    from spectra_flight.app.worker import cache_dir_for

    ulg = tmp_path / "quad.ulg"
    ulg.write_bytes(b"x")
    directory = cache_dir_for(ulg, tmp_path / "cache")
    directory.mkdir(parents=True)
    for source in results_file.parent.glob("quad.*"):
        (directory / source.name).write_bytes(source.read_bytes())
    cached = directory / "quad.results.json"
    data = json.loads(cached.read_text(encoding="utf-8"))
    data["findings"].append(5)  # passes the cache check, breaks the reader
    cached.write_text(json.dumps(data), encoding="utf-8")
    monkeypatch.setattr(window_tasks_module, "load_ulog", lambda path, topics=None: log)
    window.open_log(ulg)
    qtbot.waitUntil(lambda: "could not be read" in window._message.text(), timeout=10000)
    assert "quad.results.json" in window._message.text()
    assert window.results is None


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


def test_menu_shortcuts_leave_plain_home_to_the_tree(window):
    assert window.open_action.shortcut().toString() == "Ctrl+O"
    assert window.whole_flight_action.shortcut().toString() == "Ctrl+Home"


def make_cached_ulg(tmp_path, results_file, name):
    from spectra_flight.app.worker import cache_dir_for

    ulg = tmp_path / f"{name}.ulg"
    ulg.write_bytes(name.encode())
    directory = cache_dir_for(ulg, tmp_path / "cache")
    directory.mkdir(parents=True)
    for source in results_file.parent.glob(f"{name}.*"):  # the JSON and its derived file
        (directory / source.name).write_bytes(source.read_bytes())
    return ulg


def test_opening_twice_shows_only_the_second_log(
    window, qtbot, tmp_path, make_results_file, log, monkeypatch
):
    first_file = make_results_file({ROLL: "fail"}, name="first")
    second_file = make_results_file({PITCH: "fail"}, name="second")
    one = make_cached_ulg(tmp_path, first_file, "first")
    two = make_cached_ulg(tmp_path, second_file, "second")
    log_one, log_two = replace(log), replace(log)
    gate = threading.Event()

    def slow_load(path, topics=None):
        if Path(path).stem == "first":
            gate.wait(10)
            return log_one
        return log_two

    monkeypatch.setattr(window_tasks_module, "load_ulog", slow_load)
    loaded = []
    window.results_loaded.connect(loaded.append)
    window.open_log(one)  # its log load is stuck on the gate
    window.open_log(two)
    qtbot.waitUntil(lambda: len(loaded) == 1, timeout=10000)
    gate.set()  # the first log arrives late
    qtbot.wait(500)
    assert len(loaded) == 1
    assert window.log is log_two
    assert any(f.id == PITCH and f.level == "fail" for f in window.results.findings)
    assert window.windowTitle().startswith("second.ulg")


def test_closing_while_a_task_runs_is_safe(window, qtbot, results_file, log, monkeypatch):
    needed = "vehicle_angular_velocity"
    lazy = replace(
        log,
        topics={k: v for k, v in log.topics.items() if k[0] != needed},
        logged_topics=sorted(set(log.logged_topics) | {(needed, 0)}),
    )
    gate = threading.Event()
    entered = threading.Event()

    def slow(scratch, topics):
        entered.set()
        gate.wait(10)
        scratch.topics[(needed, 0)] = log.topics[(needed, 0)]

    monkeypatch.setattr(window_tasks_module, "ensure_topics", slow)
    shown = []
    window.plot_shown.connect(shown.append)
    window.load_results(results_file, lazy)  # starts the slow load; busy cursor is set
    qtbot.waitUntil(entered.is_set, timeout=10000)
    assert QApplication.overrideCursor() is not None
    window.close()
    assert QApplication.overrideCursor() is None  # restored at close
    gate.set()
    QThreadPool.globalInstance().waitForDone(10000)
    qtbot.wait(300)  # let the queued result arrive
    assert shown == []  # late result ignored
    assert QApplication.overrideCursor() is None
    qtbot.waitUntil(lambda: not worker_module._active_tasks, timeout=3000)  # task released


def test_reanalyse_bypasses_the_cache_for_the_open_log(window, tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(
        main_window_module.AnalysisWorker, "start",
        lambda self, path, use_cache=True: calls.append((path, use_cache)),
    )
    assert not window.reanalyse_action.isEnabled()  # nothing open yet
    window.reanalyse()
    assert calls == []
    ulg = tmp_path / "quad.ulg"
    ulg.write_bytes(b"x")
    window.open_log(ulg)
    assert window.reanalyse_action.isEnabled()
    assert window.reanalyse_action.shortcut().toString() == "F5"
    window.reanalyse_action.trigger()
    assert calls == [(ulg, True), (ulg, False)]


def test_a_check_file_is_remembered_and_the_open_log_is_analysed_with_it(
    window, qtbot, tmp_path, monkeypatch
):
    started = []
    real_init = main_window_module.AnalysisWorker.__init__

    def init(self, *args, **kwargs):
        started.append(kwargs.get("checks"))
        real_init(self, *args, **kwargs)

    monkeypatch.setattr(main_window_module.AnalysisWorker, "__init__", init)
    monkeypatch.setattr(
        main_window_module.AnalysisWorker, "start", lambda self, path, use_cache=True: None
    )
    assert window.checks_file is None and not window.default_checks_action.isEnabled()
    checks = tmp_path / "quad.yaml"
    window.set_checks_file(checks)
    assert started == []  # no log open: nothing to analyse yet
    ulg = tmp_path / "quad.ulg"
    ulg.write_bytes(b"x")
    window.open_log(ulg)
    assert started == [checks] and window.default_checks_action.isEnabled()

    again = MainWindow(cache_root=tmp_path / "cache")  # the choice outlives the window
    qtbot.addWidget(again)
    assert again.checks_file == checks

    window.default_checks_action.trigger()
    assert window.checks_file is None and started == [checks, None]
    assert not window.default_checks_action.isEnabled()
    fresh = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(fresh)
    assert fresh.checks_file is None


def test_the_checks_dialog_sets_the_file(window, tmp_path, monkeypatch):
    chosen = tmp_path / "quad.yaml"
    monkeypatch.setattr(
        main_window_module.QFileDialog, "getOpenFileName",
        staticmethod(lambda *args, **kwargs: (str(chosen), "")),
    )
    window.checks_action.trigger()
    assert window.checks_file == chosen


def test_the_status_bar_names_a_check_file_in_use(window, make_results_file, log, tmp_path):
    path = make_results_file({})
    window.load_results(path, log)
    assert "checks" not in window.statusBar().currentMessage()
    data = json.loads(path.read_text())
    data["checks"]["file"] = str(tmp_path / "quad.yaml")
    path.write_text(json.dumps(data))
    window.load_results(path, log)
    assert window.statusBar().currentMessage().endswith("checks: quad.yaml")
