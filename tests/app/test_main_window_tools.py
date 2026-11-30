"""GUI tests for HTML report export, two-log diff, model lifecycle, and replay dialogs."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from spectra_flight.app import diff_dialog as diff_dialog_module
from spectra_flight.app import model_dialogs as model_dialogs_module
from spectra_flight.app import replay_dialogs as replay_dialogs_module
from spectra_flight.app import report_dialog as report_dialog_module
from spectra_flight.app.main_window import MainWindow
from spectra_flight.engine.analyzers import summary as summary_module
from spectra_flight.engine.export import Export, Note
from spectra_flight.engine.model_file import (
    COEFFICIENTS,
    Coefficient,
    ModelFile,
    write_model_file,
)
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import write_results
from tests.synth import quad_hover_log

pytestmark = pytest.mark.gui


def _sample_model(log_name: str = "flight.ulg") -> ModelFile:
    coeffs = {
        k: Coefficient(None, "", "none", "not_determined", note="stub") for k in COEFFICIENTS
    }
    coeffs["mass"] = Coefficient(1.5, "kg", "n/a", "vehicle_file")
    coeffs["thrust_per_kg"] = Coefficient(5.0, "m/s^2", "A", "identified", (4.9, 5.1))
    return ModelFile(
        vehicle="quad_test",
        type="multicopter",
        engine_version="0.2.0",
        created="2026-12-01T00:00:00Z",
        flights=[
            {
                "log": log_name,
                "sha256": "0" * 64,
                "duration_s": 120.0,
                "mass_kg": 1.5,
                "mass_source": "file",
                "trim_rad_s2": [0.0, 0.0, 0.0],
                "v_ref": 16.0,
                "w_z_source": "ground velocity",
                "thr_mdl_fac": 0.3,
                "holdout_s": [],
                "fitted": True,
            }
        ],
        geometry={
            "source": "log_parameters",
            "rotor_count": 4,
            "rotors": [
                {"x": 0.15, "y": 0.15, "spin": 1},
                {"x": -0.15, "y": -0.15, "spin": 1},
                {"x": 0.15, "y": -0.15, "spin": -1},
                {"x": -0.15, "y": 0.15, "spin": -1},
            ],
        },
        coefficients=coeffs,
        not_modelled=["rotor inertia"],
    )


@pytest.fixture
def window(qtbot, tmp_path):
    w = MainWindow(cache_root=tmp_path / "cache")
    qtbot.addWidget(w)
    w.show()
    return w


@pytest.fixture
def loaded_results(tmp_path):
    log = quad_hover_log(duration_s=120.0)
    results, derived = analyze_log(log, analyzers=[summary_module.ANALYZER])
    json_path = tmp_path / "quad.results.json"
    write_results(results, json_path, derived)
    return json_path, log, results


def test_tools_menu_and_toolbar_expose_all_workflows(window):
    tools_actions = {a.text() for a in window.tools_menu.actions() if not a.isSeparator()}
    assert "Compare two &flights..." in tools_actions
    assert "&Identify vehicle model..." in tools_actions
    assert "&Validate model..." in tools_actions
    assert "&Export model to simulator..." in tools_actions
    assert "Create &replay plan..." in tools_actions
    assert "Compare real vs &simulated replay..." in tools_actions
    assert "Open in spectra-&px4" in tools_actions
    assert not window.export_html_action.isEnabled()


def test_export_html_report_from_loaded_results(
    window, qtbot, tmp_path, loaded_results, monkeypatch
):
    json_path, log, _results = loaded_results
    opened_urls: list[str] = []
    monkeypatch.setattr(
        report_dialog_module.QDesktopServices,
        "openUrl",
        staticmethod(lambda url: opened_urls.append(url.toLocalFile()) or True),
    )

    window.load_results(json_path, log)
    assert window.export_html_action.isEnabled()

    dlg = window.open_export_report_dialog()
    assert dlg is not None
    # Re-opening raises the existing dialog instead of duplicating it.
    assert window.open_export_report_dialog() is dlg

    out_html = tmp_path / "out-report.html"
    dlg.out_edit.setText(str(out_html))
    dlg.include_plots.setChecked(True)
    dlg.open_after.setChecked(True)
    dlg.start_export()

    qtbot.waitUntil(lambda: dlg.written_path == out_html, timeout=15000)
    assert out_html.is_file()
    content = out_html.read_text(encoding="utf-8")
    assert "<!DOCTYPE html>" in content
    assert opened_urls and Path(opened_urls[-1]).resolve() == out_html.resolve()


def test_diff_dialog_compares_two_results_and_exports_html_and_json(
    window, qtbot, tmp_path, monkeypatch
):
    log_a = quad_hover_log(duration_s=120.0)
    log_b = quad_hover_log(duration_s=140.0)
    res_a, der_a = analyze_log(log_a, analyzers=[summary_module.ANALYZER])
    res_b, der_b = analyze_log(log_b, analyzers=[summary_module.ANALYZER])
    path_a = tmp_path / "base.results.json"
    path_b = tmp_path / "cand.results.json"
    write_results(res_a, path_a, der_a)
    write_results(res_b, path_b, der_b)

    dlg = window.open_diff_dialog()
    dlg.baseline_edit.setText(str(path_a))
    dlg.candidate_edit.setText(str(path_b))
    dlg.run_diff()

    qtbot.waitUntil(lambda: dlg.diff is not None, timeout=15000)
    assert dlg.export_html_button.isEnabled()
    assert dlg.export_json_button.isEnabled()
    assert dlg.measures_table.rowCount() >= 1
    assert dlg.findings_table.rowCount() >= 1

    html_out = tmp_path / "diff.html"
    json_out = tmp_path / "diff.json"
    monkeypatch.setattr(
        diff_dialog_module.QDesktopServices, "openUrl", staticmethod(lambda _u: True)
    )
    monkeypatch.setattr(
        diff_dialog_module.QFileDialog,
        "getSaveFileName",
        staticmethod(lambda *a, **k: (str(html_out), "")),
    )
    dlg.export_html_button.click()
    assert html_out.is_file() and "<!DOCTYPE html>" in html_out.read_text(encoding="utf-8")

    monkeypatch.setattr(
        diff_dialog_module.QFileDialog,
        "getSaveFileName",
        staticmethod(lambda *a, **k: (str(json_out), "")),
    )
    dlg.export_json_button.click()
    assert json_out.is_file()
    data = json.loads(json_out.read_text(encoding="utf-8"))
    assert data["format"] == "spectra-flight-diff"


def test_model_export_dialog_lists_targets_and_writes_export(window, qtbot, tmp_path, monkeypatch):
    model = _sample_model()
    model_path = tmp_path / "quad.model.yaml"
    write_model_file(model, model_path)
    window.set_model_file(model_path)

    captured: dict[str, object] = {}

    def fake_write_export(m, mpath, target, options, out_dir):
        captured["target"] = target
        captured["options"] = options
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "model.m").write_text("% stub\n", encoding="utf-8")
        return Export(
            target_version="test-1.0",
            files={"model.m": "% stub\n"},
            values=[],
            assumed=[Note("mass", "from model")],
            dropped=[],
        )

    monkeypatch.setattr(model_dialogs_module, "write_export", fake_write_export)
    monkeypatch.setattr(
        model_dialogs_module, "validation_block", lambda _p, _s: (None, "not validated")
    )

    dlg = window.open_export_model_dialog()
    targets = [dlg.target_combo.itemData(i) for i in range(dlg.target_combo.count())]
    assert {"gazebo", "matlab", "sih"}.issubset(set(targets))
    assert dlg.model_edit.text() == str(model_path)

    dlg.target_combo.setCurrentIndex(targets.index("matlab"))
    out_dir = tmp_path / "export-matlab"
    dlg.out_edit.setText(str(out_dir))
    dlg.run_export()

    qtbot.waitUntil(lambda: dlg.export_dir == out_dir, timeout=15000)
    assert captured["target"] == "matlab"
    assert dlg.open_folder_button.isEnabled()
    assert "model.m" in dlg.output_view.toPlainText()


def test_model_identify_dialog_builds_and_sets_window_model(window, qtbot, tmp_path, monkeypatch):
    fake_log = tmp_path / "flight.ulg"
    fake_log.write_bytes(b"ULog")
    out_model = tmp_path / "fitted.model.yaml"
    model = _sample_model(fake_log.name)
    monkeypatch.setattr(
        model_dialogs_module,
        "build_model",
        lambda logs, veh, progress=None, holdout_every=None, holdout_logs=None: (model, []),
    )

    dlg = window.open_identify_model_dialog()
    dlg.logs_list.addItem(str(fake_log))
    dlg.out_edit.setText(str(out_model))
    dlg.use_in_window.setChecked(True)
    dlg.run_identify()

    qtbot.waitUntil(lambda: dlg.written_path == out_model, timeout=15000)
    assert out_model.is_file()
    assert dlg.coeff_table.rowCount() == len(COEFFICIENTS)
    assert dlg.coeff_table.item(0, 0).text() == "thrust_per_kg"
    assert window.model_file == out_model


def test_model_validate_and_replay_dialogs_validate_inputs(window, qtbot, tmp_path):
    val_dlg = window.open_validate_model_dialog()
    val_dlg.run_validate()
    assert "Choose a model YAML" in val_dlg.status_label.text()

    plan_dlg = window.open_replay_plan_dialog()
    targets = [plan_dlg.target_combo.itemData(i) for i in range(plan_dlg.target_combo.count())]
    assert "sih" in targets and "gazebo" in targets
    plan_dlg.run_plan()
    assert "Choose a .ulg" in plan_dlg.status_label.text()

    cmp_dlg = window.open_replay_compare_dialog()
    cmp_dlg.run_compare()
    assert "Choose the real log" in cmp_dlg.status_label.text()
    assert replay_dialogs_module is not None
