from __future__ import annotations

import json

import pytest
from PySide6.QtWidgets import QDialog

from spectra_flight.app import main_window as main_window_module
from spectra_flight.app import vehicle_form as vehicle_form_module
from spectra_flight.app import window_vehicle as window_vehicle_module
from spectra_flight.app.main_window import MainWindow
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import write_results
from spectra_flight.engine.vehicle_file import VehicleData, with_mass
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
    """The (vehicle, mass) every analysis is started with; nothing really runs."""
    calls = []
    real_init = main_window_module.AnalysisWorker.__init__

    def init(self, *args, **kwargs):
        calls.append((kwargs.get("vehicle"), kwargs.get("mass_kg")))
        real_init(self, *args, **kwargs)

    monkeypatch.setattr(main_window_module.AnalysisWorker, "__init__", init)
    monkeypatch.setattr(
        main_window_module.AnalysisWorker, "start", lambda self, path, use_cache=True: None
    )
    return calls


@pytest.fixture
def ulg(tmp_path):
    path = tmp_path / "quad.ulg"
    path.write_bytes(b"x")
    return path


def test_a_vehicle_file_is_remembered_and_the_open_log_is_analysed_with_it(
    window, qtbot, tmp_path, started, ulg
):
    assert window.vehicle_file is None and not window.no_vehicle_action.isEnabled()
    vehicle = tmp_path / "quad.yaml"
    window.set_vehicle_file(vehicle)
    assert started == []  # no log open
    window.open_log(ulg)
    assert started == [(vehicle, None)] and window.no_vehicle_action.isEnabled()

    again = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(again)
    assert again.vehicle_file == vehicle

    window.no_vehicle_action.trigger()
    assert window.vehicle_file is None and started[-1] == (None, None)
    fresh = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(fresh)
    assert fresh.vehicle_file is None


def test_the_vehicle_dialog_sets_the_file(window, tmp_path, monkeypatch):
    chosen = tmp_path / "quad.yaml"
    monkeypatch.setattr(
        window_vehicle_module.QFileDialog, "getOpenFileName",
        staticmethod(lambda *a, **k: (str(chosen), "")),
    )
    window.vehicle_action.trigger()
    assert window.vehicle_file == chosen


def test_the_mass_is_given_per_log_and_remembered(window, qtbot, tmp_path, started, ulg):
    assert not window.mass_action.isEnabled()
    window.set_log_mass(2.4)  # no log open: nothing to give it to
    window.open_log(ulg)
    assert window.mass_action.isEnabled() and window.log_mass() is None
    window.set_log_mass(2.4)
    assert started == [(None, None), (None, 2.4)]
    other = tmp_path / "other.ulg"
    other.write_bytes(b"y")
    window.open_log(other)
    assert started[-1] == (None, None)  # another log keeps its own mass
    again = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(again)
    assert again.log_mass(ulg) == 2.4
    window.open_log(ulg)
    assert started[-1] == (None, 2.4)
    window.set_log_mass(None)
    assert started[-1] == (None, None) and window.log_mass() is None


def test_the_mass_dialog_shows_the_files_mass_and_sets_the_logs(
    window, tmp_path, started, ulg, monkeypatch
):
    vehicle = tmp_path / "quad.yaml"
    vehicle.write_text("mass_kg: 2.1\n")
    window.set_vehicle_file(vehicle)
    window.open_log(ulg)
    seen = []

    def run(dialog):
        seen.append((dialog.spin.value(), dialog.override.isChecked()))
        dialog.override.setChecked(True)
        dialog.spin.setValue(2.6)
        return QDialog.DialogCode.Accepted

    monkeypatch.setattr(window_vehicle_module.LogMassDialog, "exec", run)
    window.mass_action.trigger()
    assert seen == [(2.1, False)]
    assert window.log_mass() == 2.6 and started[-1] == (vehicle, 2.6)


def test_saving_from_the_form_uses_the_file_and_analyses_again(
    window, tmp_path, started, ulg, monkeypatch
):
    window.open_log(ulg)
    form = window.edit_vehicle_file()
    assert form.isVisible() and form.path is None
    assert window.edit_vehicle_file() is form  # one form at a time
    target = tmp_path / "new.yaml"
    monkeypatch.setattr(
        vehicle_form_module.QFileDialog, "getSaveFileName",
        staticmethod(lambda *a, **k: (str(target), "")),
    )
    form.edits["mass_kg"].setText("1.9")
    assert form.save()
    assert window.vehicle_file == target and started[-1] == (target, None)
    form.close()
    assert window.vehicle_form is None
    reopened = window.edit_vehicle_file()  # now on the file in use
    assert reopened.path == target and reopened.edits["mass_kg"].text() == "1.9"


def test_the_status_bar_names_the_vehicle_file_and_the_logs_mass(window, tmp_path):
    log = quad_hover_log(duration_s=120.0)
    data = with_mass(VehicleData(vehicle="q", mass_kg=2.1, source=str(tmp_path / "q.yaml")), 2.45)
    results, derived = analyze_log(log, vehicle_data=data)
    path = tmp_path / "quad.results.json"
    write_results(results, path, derived)
    window.load_results(path, log)
    message = window.statusBar().currentMessage()
    assert message.endswith("vehicle: q.yaml, mass 2.45 kg for this log")
    raw = json.loads(path.read_text())
    raw["vehicle_file"]["mass_source"] = "file"
    path.write_text(json.dumps(raw))
    window.load_results(path, log)
    assert window.statusBar().currentMessage().endswith("vehicle: q.yaml")
