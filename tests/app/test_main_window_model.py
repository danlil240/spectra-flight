from __future__ import annotations

import sys

import pytest

from spectra_flight.app import main_window as main_window_module
from spectra_flight.app import window_model as window_model_module
from spectra_flight.app.main_window import MainWindow
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import Finding, write_results
from tests.synth import quad_hover_log

pytestmark = pytest.mark.gui


@pytest.fixture
def window(qtbot, tmp_path):
    w = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(w)
    w.show()
    return w


@pytest.fixture
def started(monkeypatch):
    """The worker of every analysis the window starts; nothing really runs."""
    commands = []
    real_init = main_window_module.AnalysisWorker.__init__

    def init(self, *args, **kwargs):
        real_init(self, *args, **kwargs)
        commands.append(self)

    monkeypatch.setattr(main_window_module.AnalysisWorker, "__init__", init)
    monkeypatch.setattr(
        main_window_module.AnalysisWorker, "start", lambda self, path, use_cache=True: None
    )
    return commands


@pytest.fixture
def ulg(tmp_path):
    path = tmp_path / "quad.ulg"
    path.write_bytes(b"x")
    return path


def _args(worker, tmp_path):
    return worker._command(tmp_path / "quad.ulg", tmp_path / "out")[1]


def test_the_fast_fit_switch_analyses_again_and_is_remembered(window, tmp_path, started, ulg,
                                                              qtbot):
    assert window.fast_fit_action.isCheckable() and not window.fast_fit_action.isChecked()
    window.open_log(ulg)
    assert "--fit" not in _args(started[-1], tmp_path)
    window.fast_fit_action.trigger()
    args = _args(started[-1], tmp_path)
    assert len(started) == 2 and args[args.index("--fit") + 1] == "fast"
    again = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(again)
    assert again.fast_fit_action.isChecked()
    window.fast_fit_action.trigger()
    assert len(started) == 3 and "--fit" not in _args(started[-1], tmp_path)


def test_choosing_a_model_analyses_again(window, tmp_path, started, ulg):
    model = tmp_path / "m.yaml"
    window.set_model_file(model)
    assert started == [] and window.model_file == model  # no log open: only stored
    window.open_log(ulg)
    assert len(started) == 1
    args = _args(started[-1], tmp_path)
    assert args[args.index("--model") + 1] == str(model)
    window.set_model_file(None)
    assert "--model" not in _args(started[-1], tmp_path) and len(started) == 2
    window.set_model_file(model)
    assert len(started) == 3 and "--model" in _args(started[-1], tmp_path)


def test_the_model_file_is_remembered(window, qtbot, tmp_path):
    assert window.model_file is None and not window.no_model_action.isEnabled()
    model = tmp_path / "m.yaml"
    window.set_model_file(model)
    assert window.no_model_action.isEnabled()
    again = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(again)
    assert again.model_file == model and again.no_model_action.isEnabled()


def test_no_model_file_clears_it(window, qtbot, tmp_path):
    window.set_model_file(tmp_path / "m.yaml")
    window.no_model_action.trigger()
    assert window.model_file is None and not window.no_model_action.isEnabled()
    fresh = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(fresh)
    assert fresh.model_file is None


def test_the_model_dialog_sets_the_file(window, tmp_path, monkeypatch):
    chosen = tmp_path / "m.yaml"
    monkeypatch.setattr(
        window_model_module.QFileDialog, "getOpenFileName",
        staticmethod(lambda *a, **k: (str(chosen), "")),
    )
    window.model_action.trigger()
    assert window.model_file == chosen


def test_a_refused_model_file_is_said(window, qtbot, tmp_path, ulg, monkeypatch):
    real_init = main_window_module.AnalysisWorker.__init__
    body = "import sys; sys.stderr.write('the model file is of another vehicle type'); sys.exit(2)"

    def init(self, *args, **kwargs):
        kwargs["command"] = lambda log, out: (sys.executable, ["-c", body])
        real_init(self, *args, **kwargs)

    monkeypatch.setattr(main_window_module.AnalysisWorker, "__init__", init)
    model = tmp_path / "m.yaml"
    model.write_text("a: 1\n")
    window.open_log(ulg)
    window.set_model_file(model)
    qtbot.waitUntil(
        lambda: "another vehicle type" in window._message.text(), timeout=30000
    )
    assert window.statusBar().currentMessage() == "Analysis failed"
    assert window.model_file == model and window.no_model_action.isEnabled()


def test_validation_findings_show_with_the_others(window, tmp_path):
    log = quad_hover_log(duration_s=120.0)
    results, derived = analyze_log(log)
    results.findings.append(
        Finding(id="validation.score", job="validation", level="warning", title="Model score")
    )
    path = tmp_path / "quad.results.json"
    write_results(results, path, derived)
    window.load_results(path, log)
    model = window.findings_panel.tree.model()
    groups = [model.index(r, 0).data() for r in range(model.rowCount())]
    assert "Validation" in groups
    group = model.index(groups.index("Validation"), 0)
    assert model.rowCount(group) == 1 and model.index(0, 0, group).data() == "Model score"
