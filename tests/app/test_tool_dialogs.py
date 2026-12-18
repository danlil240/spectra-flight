"""Direct Qt tests for report, diff, model, and replay dialogs (no Spectra required)."""

from __future__ import annotations

import json
from pathlib import Path

from spectra_flight.app import diff_dialog as diff_dialog_module
from spectra_flight.app import model_dialogs as model_dialogs_module
from spectra_flight.app import replay_dialogs as replay_dialogs_module
from spectra_flight.app import report_dialog as report_dialog_module
from spectra_flight.app.diff_dialog import DiffDialog
from spectra_flight.app.model_dialogs import (
    ModelExportDialog,
    ModelIdentifyDialog,
    ModelValidateDialog,
)
from spectra_flight.app.replay_dialogs import ReplayCompareDialog, ReplayPlanDialog
from spectra_flight.app.report_dialog import ExportReportDialog
from spectra_flight.engine.analyzers import summary as summary_module
from spectra_flight.engine.export import Export, Note
from spectra_flight.engine.model_file import (
    COEFFICIENTS,
    Coefficient,
    ModelFile,
)
from spectra_flight.engine.pipeline import analyze_log
from spectra_flight.engine.results import write_results
from tests.synth import quad_hover_log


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


def test_export_report_dialog_writes_html(qtbot, tmp_path, monkeypatch):
    log = quad_hover_log(duration_s=120.0)
    results, derived = analyze_log(log, analyzers=[summary_module.ANALYZER])
    json_path = tmp_path / "quad.results.json"
    write_results(results, json_path, derived)

    opened: list[str] = []
    monkeypatch.setattr(
        report_dialog_module.QDesktopServices,
        "openUrl",
        staticmethod(lambda url: opened.append(url.toLocalFile()) or True),
    )

    dlg = ExportReportDialog(results, derived, log, results_path=json_path)
    qtbot.addWidget(dlg)
    out_html = tmp_path / "report.html"
    dlg.out_edit.setText(str(out_html))
    dlg.include_plots.setChecked(True)
    dlg.open_after.setChecked(True)
    dlg.start_export()

    qtbot.waitUntil(lambda: dlg.written_path == out_html, timeout=15000)
    assert out_html.is_file()
    assert "<!DOCTYPE html>" in out_html.read_text(encoding="utf-8")
    assert opened and Path(opened[-1]).resolve() == out_html.resolve()


def test_diff_dialog_compares_and_exports(qtbot, tmp_path, monkeypatch):
    log_a = quad_hover_log(duration_s=120.0)
    log_b = quad_hover_log(duration_s=140.0)
    res_a, der_a = analyze_log(log_a, analyzers=[summary_module.ANALYZER])
    res_b, der_b = analyze_log(log_b, analyzers=[summary_module.ANALYZER])
    path_a = tmp_path / "base.results.json"
    path_b = tmp_path / "cand.results.json"
    write_results(res_a, path_a, der_a)
    write_results(res_b, path_b, der_b)

    dlg = DiffDialog()
    qtbot.addWidget(dlg)
    dlg.baseline_edit.setText(str(path_a))
    dlg.candidate_edit.setText(str(path_b))
    dlg.run_diff()

    qtbot.waitUntil(lambda: dlg.diff is not None, timeout=15000)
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
    assert json.loads(json_out.read_text(encoding="utf-8"))["format"] == "spectra-flight-diff"


def test_model_identify_and_export_dialogs(qtbot, tmp_path, monkeypatch):
    fake_log = tmp_path / "flight.ulg"
    fake_log.write_bytes(b"ULog")
    out_model = tmp_path / "quad.model.yaml"
    model = _sample_model(fake_log.name)
    monkeypatch.setattr(
        model_dialogs_module,
        "build_model",
        lambda logs, veh, progress=None, holdout_every=None, holdout_logs=None: (model, []),
    )

    emitted: list[Path] = []
    id_dlg = ModelIdentifyDialog(initial_log=fake_log)
    qtbot.addWidget(id_dlg)
    id_dlg.model_written.connect(emitted.append)
    id_dlg.out_edit.setText(str(out_model))
    id_dlg.run_identify()

    qtbot.waitUntil(lambda: id_dlg.written_path == out_model, timeout=15000)
    assert out_model.is_file()
    assert id_dlg.coeff_table.item(0, 0).text() == "thrust_per_kg"
    assert emitted == [out_model]

    def fake_write_export(m, mpath, target, options, out_dir):
        out_dir.mkdir(parents=True, exist_ok=True)
        return Export(
            target_version="test-1.0",
            files={"model.m": "% ok\n"},
            values=[],
            assumed=[Note("mass", "from model")],
            dropped=[],
        )

    monkeypatch.setattr(model_dialogs_module, "write_export", fake_write_export)
    monkeypatch.setattr(
        model_dialogs_module, "validation_block", lambda _p, _s: (None, "not validated")
    )

    exp_dlg = ModelExportDialog(model_file=out_model)
    qtbot.addWidget(exp_dlg)
    targets = [exp_dlg.target_combo.itemData(i) for i in range(exp_dlg.target_combo.count())]
    assert {"gazebo", "matlab", "sih"}.issubset(set(targets))
    exp_dlg.target_combo.setCurrentIndex(targets.index("matlab"))
    out_dir = tmp_path / "export-matlab"
    exp_dlg.out_edit.setText(str(out_dir))
    exp_dlg.run_export()

    qtbot.waitUntil(lambda: exp_dlg.export_dir == out_dir, timeout=15000)
    assert exp_dlg.open_folder_button.isEnabled()
    assert "model.m" in exp_dlg.output_view.toPlainText()


def test_validate_and_replay_dialogs_input_guards(qtbot):
    val_dlg = ModelValidateDialog()
    qtbot.addWidget(val_dlg)
    val_dlg.run_validate()
    assert "Choose a model YAML" in val_dlg.status_label.text()

    plan_dlg = ReplayPlanDialog()
    qtbot.addWidget(plan_dlg)
    targets = [plan_dlg.target_combo.itemData(i) for i in range(plan_dlg.target_combo.count())]
    assert {"sih", "gazebo"}.issubset(set(targets))
    plan_dlg.run_plan()
    assert "Choose a .ulg" in plan_dlg.status_label.text()

    cmp_dlg = ReplayCompareDialog()
    qtbot.addWidget(cmp_dlg)
    cmp_dlg.run_compare()
    assert "Choose the real log" in cmp_dlg.status_label.text()
    assert replay_dialogs_module is not None


def test_preflight_and_stability_dialogs(qtbot, tmp_path):
    from spectra_flight.app.model_dialogs import PreflightModelDialog, StabilityAnalysisDialog
    from spectra_flight.engine.model_file import write_model_file
    from tests.engine.test_export_physical import _model as _mc_model

    # 1. Pre-flight assembly dialog from a minimal catalog-backed quad vehicle YAML
    veh_yaml = tmp_path / "quad.yaml"
    veh_yaml.write_text(
        "vehicle: gui_preflight_quad\n"
        "type: multicopter\n"
        "mass_kg: 1.6\n"
        "propulsion:\n"
        "  rotor_count: 4\n"
        "  components:\n"
        "    motor: tmotor_mn3508_kv580\n"
        "    propeller: tmotor_p15x5_cf\n"
        "    battery_cells: 4\n",
        encoding="utf-8",
    )
    out_model = tmp_path / "preflight.model.yaml"
    pf_dlg = PreflightModelDialog(vehicle_file=veh_yaml)
    qtbot.addWidget(pf_dlg)
    pf_dlg.out_edit.setText(str(out_model))
    pf_dlg.run_preflight()
    qtbot.waitUntil(lambda: pf_dlg.written_path == out_model, timeout=15000)
    assert out_model.is_file()
    assert pf_dlg.coeff_table.rowCount() > 0

    # 2. Stability analysis dialog on a model YAML
    stab_model = tmp_path / "stab.model.yaml"
    write_model_file(_mc_model(), stab_model)
    st_dlg = StabilityAnalysisDialog(model_file=stab_model)
    qtbot.addWidget(st_dlg)
    st_dlg.run_analysis()
    qtbot.waitUntil(lambda: st_dlg.analysis is not None, timeout=15000)
    assert st_dlg.analysis is not None
    assert st_dlg.analysis.trim.converged is True
    assert st_dlg.modes_table.rowCount() > 0
    assert st_dlg.save_json_button.isEnabled()
