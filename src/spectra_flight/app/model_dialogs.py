"""Model lifecycle dialogs: identify a vehicle model, validate across logs, and export."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from PySide6.QtCore import QObject, Qt, QUrl
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QListWidget,
    QPlainTextEdit,
    QPushButton,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import theme
from spectra_flight.app.worker import BackgroundTask
from spectra_flight.engine import export as export_module
from spectra_flight.engine.analyzers.model.build import build_model, same_file
from spectra_flight.engine.export import Export, ExportOptions, validation_block, write_export
from spectra_flight.engine.formatting import format_number
from spectra_flight.engine.model_file import (
    ModelFile,
    file_sha256,
    read_model_file,
    write_model_file,
)
from spectra_flight.engine.preflight import PreflightAssembly, assemble_preflight_model
from spectra_flight.engine.stability import (
    StabilityAnalysis,
    analyze_model_stability,
    stability_to_dict,
)
from spectra_flight.engine.validation import (
    AXES as VALIDATION_AXES,
)
from spectra_flight.engine.validation import (
    REGIMES,
    AxisScore,
    validate_logs,
    validation_path,
    write_validation,
)
from spectra_flight.engine.validation import Report as ValidationReport
from spectra_flight.engine.vehicle_file import load_vehicle_file, with_mass

_ULG_FILTER = "PX4 logs (*.ulg);;All files (*)"
_YAML_FILTER = "YAML files (*.yaml *.yml);;All files (*)"
_JSON_FILTER = "JSON files (*.json);;All files (*)"


class _ProgressBridge(QObject):
    """Thread-safe progress relay from a worker thread to the GUI thread."""

    updated = QtSignal(str, float)

    def emit_progress(self, stage: str, fraction: float) -> None:
        self.updated.emit(stage, fraction)


def _cell(text: str, align_right: bool = False) -> QTableWidgetItem:
    item = QTableWidgetItem(text)
    item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
    if align_right:
        item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
    return item


def _make_table(headers: list[str]) -> QTableWidget:
    table = QTableWidget(0, len(headers))
    table.setHorizontalHeaderLabels(headers)
    table.verticalHeader().setVisible(False)
    table.setAlternatingRowColors(True)
    table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
    table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
    table.horizontalHeader().setStretchLastSection(True)
    return table


def _path_row(
    parent: QWidget,
    edit: QLineEdit,
    title: str,
    file_filter: str,
    save: bool = False,
    directory: bool = False,
    default_suffix: str = "",
) -> QHBoxLayout:
    row = QHBoxLayout()
    row.addWidget(edit, 1)
    browse = QPushButton("Browse...")

    def pick() -> None:
        start = edit.text().strip()
        if directory:
            chosen = QFileDialog.getExistingDirectory(parent, title, start)
        elif save:
            chosen, _ = QFileDialog.getSaveFileName(parent, title, start, file_filter)
            if chosen and default_suffix and not Path(chosen).suffix:
                chosen += default_suffix
        else:
            chosen, _ = QFileDialog.getOpenFileName(parent, title, start, file_filter)
        if chosen:
            edit.setText(chosen)

    browse.clicked.connect(pick)
    row.addWidget(browse)
    return row


def _log_list_widget(
    parent: QWidget, initial: list[Path] | None = None
) -> tuple[QListWidget, QVBoxLayout]:
    widget = QListWidget()
    widget.setMinimumHeight(80)
    for path in initial or []:
        widget.addItem(str(path))

    add_btn = QPushButton("Add logs...")
    remove_btn = QPushButton("Remove")

    def add() -> None:
        names, _ = QFileDialog.getOpenFileNames(parent, "Select PX4 logs", "", _ULG_FILTER)
        existing = {widget.item(i).text() for i in range(widget.count())}
        for name in names:
            if name and name not in existing:
                widget.addItem(name)
                existing.add(name)

    def remove() -> None:
        for item in widget.selectedItems():
            widget.takeItem(widget.row(item))

    add_btn.clicked.connect(add)
    remove_btn.clicked.connect(remove)
    btns = QHBoxLayout()
    btns.addWidget(add_btn)
    btns.addWidget(remove_btn)
    btns.addStretch(1)
    box = QVBoxLayout()
    box.addWidget(widget)
    box.addLayout(btns)
    return widget, box


# ── Model identification ─────────────────────────────────────────────────────


class ModelIdentifyDialog(QDialog):
    """Identify a physical vehicle model (multicopter, fixed-wing, or VTOL) from logs."""

    model_written = QtSignal(object)  # Path

    def __init__(
        self,
        initial_log: Path | None = None,
        vehicle_file: Path | None = None,
        mass_kg: float | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._task: BackgroundTask | None = None
        self._bridge = _ProgressBridge(self)
        self._bridge.updated.connect(self._on_progress)
        self._closed = False
        self.model: ModelFile | None = None
        self.written_path: Path | None = None

        self.setWindowTitle("Identify vehicle model")
        self.resize(780, 620)

        layout = QVBoxLayout(self)
        inputs = QGroupBox("Training flights & options")
        form = QFormLayout(inputs)

        initial_logs = [initial_log] if initial_log is not None else []
        self.logs_list, logs_box = _log_list_widget(self, initial_logs)
        form.addRow("Training logs", logs_box)

        self.holdout_list, holdout_box = _log_list_widget(self)
        self.holdout_list.setMaximumHeight(64)
        form.addRow("Hold-out logs", holdout_box)

        holdout_row = QHBoxLayout()
        self.holdout_every_check = QCheckBox("Hold out every Nth 20 s block:")
        self.holdout_every_check.setChecked(True)
        self.holdout_every_spin = QSpinBox()
        self.holdout_every_spin.setRange(2, 20)
        self.holdout_every_spin.setValue(5)
        self.holdout_every_check.toggled.connect(self.holdout_every_spin.setEnabled)
        holdout_row.addWidget(self.holdout_every_check)
        holdout_row.addWidget(self.holdout_every_spin)
        holdout_row.addStretch(1)
        form.addRow("Block hold-out", holdout_row)

        self.vehicle_edit = QLineEdit(str(vehicle_file) if vehicle_file else "")
        self.vehicle_edit.setPlaceholderText("(optional vehicle data YAML)")
        form.addRow(
            "Vehicle file",
            _path_row(self, self.vehicle_edit, "Select vehicle file", _YAML_FILTER),
        )

        self.mass_edit = QLineEdit("" if mass_kg is None else f"{mass_kg:g}")
        self.mass_edit.setPlaceholderText("(optional mass override in kg)")
        form.addRow("Mass [kg]", self.mass_edit)

        default_out = (
            str(initial_log.with_suffix(".model.yaml"))
            if initial_log is not None
            else "vehicle.model.yaml"
        )
        self.out_edit = QLineEdit(default_out)
        form.addRow(
            "Output model",
            _path_row(
                self,
                self.out_edit,
                "Save model YAML",
                _YAML_FILTER,
                save=True,
                default_suffix=".yaml",
            ),
        )

        self.refine_oe_check = QCheckBox(
            "Level-2 output-error trajectory refinement (--refine-oe)"
        )
        self.refine_oe_check.setChecked(True)
        form.addRow("Refinement", self.refine_oe_check)

        self.use_in_window = QCheckBox("Load this model in the main window after fitting")
        self.use_in_window.setChecked(True)
        form.addRow("", self.use_in_window)
        layout.addWidget(inputs)

        action_row = QHBoxLayout()
        self.run_button = QPushButton("Identify model")
        self.run_button.setDefault(True)
        self.run_button.clicked.connect(self.run_identify)
        action_row.addWidget(self.run_button)
        action_row.addStretch(1)
        layout.addLayout(action_row)

        self.status_label = QLabel(
            "Add one or more high-rate .ulg logs, then click Identify model."
        )
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status_label)

        self.coeff_table = _make_table(["Coefficient", "Value", "Unit", "Grade", "Source"])
        layout.addWidget(self.coeff_table, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _log_paths(self, widget: QListWidget) -> list[Path]:
        return [Path(widget.item(i).text()) for i in range(widget.count())]

    def run_identify(self) -> None:
        logs = self._log_paths(self.logs_list)
        if not logs:
            self._show_error("Add at least one .ulg training log.")
            return
        out_text = self.out_edit.text().strip()
        if not out_text:
            self._show_error("Choose an output model YAML path.")
            return
        out_path = Path(out_text)
        holdout_logs = self._log_paths(self.holdout_list)
        clash = next((p for p in [*logs, *holdout_logs] if same_file(out_path, p)), None)
        if clash is not None:
            self._show_error(f"Output path {out_path} would overwrite input log {clash}.")
            return
        vehicle_text = self.vehicle_edit.text().strip()
        mass_text = self.mass_edit.text().strip()
        mass_kg: float | None = None
        if mass_text:
            try:
                mass_kg = float(mass_text)
            except ValueError:
                self._show_error(f"Mass must be a number (got {mass_text!r}).")
                return
        holdout_every = (
            self.holdout_every_spin.value() if self.holdout_every_check.isChecked() else None
        )
        refine_oe = self.refine_oe_check.isChecked()

        self._set_busy(True, "Fitting vehicle model...")

        def work() -> tuple[ModelFile, list[str], Path]:
            vehicle_data = load_vehicle_file(vehicle_text) if vehicle_text else None
            if mass_kg is not None:
                vehicle_data = with_mass(vehicle_data, mass_kg)
            extra_kw = {} if refine_oe else {"refine_oe": False}
            model, warnings = build_model(
                logs,
                vehicle_data,
                progress=self._bridge.emit_progress,
                holdout_every=holdout_every,
                holdout_logs=holdout_logs,
                **extra_kw,
            )
            out_path.parent.mkdir(parents=True, exist_ok=True)
            write_model_file(model, out_path)
            return model, warnings, out_path

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_progress(self, stage: str, fraction: float) -> None:
        if not self._closed and stage != "done":
            self.status_label.setText(f"Fitting model ({round(fraction * 100)}%): {stage}")

    def _on_done(self, _tag: object, result: object) -> None:
        if self._closed:
            return
        model, warnings, out_path = result  # type: ignore[misc]
        assert isinstance(model, ModelFile) and isinstance(out_path, Path)
        self.model = model
        self.written_path = out_path
        self._set_busy(False, "")
        warn_text = f" ({len(warnings)} warning(s): {'; '.join(warnings)})" if warnings else ""
        self.status_label.setStyleSheet(f"color: {theme.STATUS_PASS_TEXT};")
        self.status_label.setText(
            f"Saved {out_path} — {model.vehicle} ({model.type}), "
            f"{len(model.flights)} flight(s){warn_text}"
        )
        rows = list(model.coefficients.items())
        self.coeff_table.setRowCount(len(rows))
        for r, (name, coeff) in enumerate(rows):
            val_text = format_number(coeff.value) or "-"
            self.coeff_table.setItem(r, 0, _cell(name))
            self.coeff_table.setItem(r, 1, _cell(val_text, align_right=True))
            self.coeff_table.setItem(r, 2, _cell(coeff.unit))
            self.coeff_table.setItem(r, 3, _cell(coeff.grade))
            self.coeff_table.setItem(r, 4, _cell(coeff.source))
        if self.use_in_window.isChecked():
            self.model_written.emit(out_path)

    def _on_failed(self, _tag: object, text: str) -> None:
        if self._closed:
            return
        self._set_busy(False, "")
        self._show_error(text)

    def _show_error(self, text: str) -> None:
        self.status_label.setStyleSheet(f"color: {theme.STATUS_FAIL_TEXT};")
        self.status_label.setText(text)

    def _set_busy(self, busy: bool, message: str) -> None:
        self.run_button.setEnabled(not busy)
        if busy:
            self.status_label.setStyleSheet("")
            self.status_label.setText(message)

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)


# ── Model validation ─────────────────────────────────────────────────────────


def _score_cells(axis: str, s: AxisScore) -> tuple[str, str]:
    if axis == "thrust":
        error = "-" if s.bias_pct is None else f"{round(s.bias_pct, 1) + 0.0:+.1f} %"
    else:
        error = "-" if s.error is None else f"{s.error:.3g}"
    return error, "-" if s.accel_error is None else f"{s.accel_error:.3g}"


class ModelValidateDialog(QDialog):
    """Score a model file across one or more logs (hold-out spans or unseen flights)."""

    def __init__(
        self,
        model_file: Path | None = None,
        initial_log: Path | None = None,
        vehicle_file: Path | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._task: BackgroundTask | None = None
        self._bridge = _ProgressBridge(self)
        self._bridge.updated.connect(self._on_progress)
        self._closed = False
        self.report: ValidationReport | None = None
        self.written_path: Path | None = None

        self.setWindowTitle("Validate vehicle model")
        self.resize(840, 620)

        layout = QVBoxLayout(self)
        inputs = QGroupBox("Model & evaluation logs")
        form = QFormLayout(inputs)

        self.model_edit = QLineEdit(str(model_file) if model_file else "")
        form.addRow(
            "Model file",
            _path_row(self, self.model_edit, "Select model file", _YAML_FILTER),
        )

        initial_logs = [initial_log] if initial_log is not None else []
        self.logs_list, logs_box = _log_list_widget(self, initial_logs)
        form.addRow("Logs to score", logs_box)

        self.vehicle_edit = QLineEdit(str(vehicle_file) if vehicle_file else "")
        self.vehicle_edit.setPlaceholderText("(optional vehicle data YAML)")
        form.addRow(
            "Vehicle file",
            _path_row(self, self.vehicle_edit, "Select vehicle file", _YAML_FILTER),
        )

        self.mode_combo = QComboBox()
        self.mode_combo.addItem("Conditional (estimate missing trims/V_ref/wind)", "conditional")
        self.mode_combo.addItem("Strict (frozen model parameters, no refitting)", "strict")
        form.addRow("Validation mode", self.mode_combo)

        self.wind_edit = QLineEdit()
        self.wind_edit.setPlaceholderText("(optional horizontal wind 'N,E' m/s NED)")
        form.addRow("Wind [m/s]", self.wind_edit)

        self.out_edit = QLineEdit()
        self.out_edit.setPlaceholderText("(default: <model>.validation.json beside the model)")
        form.addRow(
            "Output JSON",
            _path_row(
                self,
                self.out_edit,
                "Save validation JSON",
                _JSON_FILTER,
                save=True,
                default_suffix=".json",
            ),
        )
        layout.addWidget(inputs)

        action_row = QHBoxLayout()
        self.run_button = QPushButton("Validate")
        self.run_button.setDefault(True)
        self.run_button.clicked.connect(self.run_validate)
        action_row.addWidget(self.run_button)
        action_row.addStretch(1)
        layout.addLayout(action_row)

        self.status_label = QLabel("Choose a model YAML and one or more logs, then click Validate.")
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status_label)

        self.scores_table = _make_table(
            ["Axis", "Regime", "Windows", "Error", "Level 1", "Grade", "Note"]
        )
        layout.addWidget(self.scores_table, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def run_validate(self) -> None:
        model_text = self.model_edit.text().strip()
        if not model_text:
            self._show_error("Choose a model YAML file.")
            return
        model_path = Path(model_text)
        logs = [Path(self.logs_list.item(i).text()) for i in range(self.logs_list.count())]
        if not logs:
            self._show_error("Add at least one .ulg log to validate against.")
            return
        out_text = self.out_edit.text().strip()
        out_path = Path(out_text) if out_text else validation_path(model_path)
        if same_file(out_path, model_path):
            self._show_error("Output validation JSON cannot overwrite the model file.")
            return
        clash = next((p for p in logs if same_file(out_path, p)), None)
        if clash is not None:
            self._show_error(f"Output path {out_path} would overwrite input log {clash}.")
            return
        vehicle_text = self.vehicle_edit.text().strip()
        val_mode = str(self.mode_combo.currentData() or "conditional")
        wind_text = self.wind_edit.text().strip()
        wind_ne: tuple[float, float] | None = None
        if wind_text:
            parts = [p.strip() for p in wind_text.split(",") if p.strip()]
            if len(parts) != 2:
                self._show_error("Wind must be two comma-separated numbers 'N,E' in m/s.")
                return
            try:
                wind_ne = (float(parts[0]), float(parts[1]))
            except ValueError:
                self._show_error(f"Wind must be numeric 'N,E' (got {wind_text!r}).")
                return

        self._set_busy(True, f"Validating model ({val_mode}) on logs...")

        def work() -> tuple[ValidationReport, Path]:
            vehicle_data = load_vehicle_file(vehicle_text) if vehicle_text else None
            model = read_model_file(model_path)
            sha = file_sha256(model_path)
            extra_kw: dict[str, object] = {}
            if val_mode != "conditional":
                extra_kw["mode"] = val_mode
            if wind_ne is not None:
                extra_kw["wind"] = wind_ne
            report = validate_logs(
                model, sha, logs, vehicle_data, progress=self._bridge.emit_progress, **extra_kw
            )
            out_path.parent.mkdir(parents=True, exist_ok=True)
            write_validation(report, out_path)
            return report, out_path

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_progress(self, stage: str, fraction: float) -> None:
        if not self._closed and stage != "done":
            self.status_label.setText(f"Validating ({round(fraction * 100)}%): {stage}")

    def _on_done(self, _tag: object, result: object) -> None:
        if self._closed:
            return
        report, out_path = result  # type: ignore[misc]
        assert isinstance(report, ValidationReport) and isinstance(out_path, Path)
        self.report = report
        self.written_path = out_path
        self._set_busy(False, "")
        self.status_label.setStyleSheet(f"color: {theme.STATUS_PASS_TEXT};")
        self.status_label.setText(
            f"Saved {out_path} — scope: {report.scope} ({len(report.logs)} log(s))"
        )
        rows: list[tuple[str, str, AxisScore]] = []
        for axis in VALIDATION_AXES:
            rows.append((axis, "all", report.axes[axis]))
            if axis != "drag":
                for regime in REGIMES:
                    rows.append((axis, regime.replace("_", " "), report.regimes[regime][axis]))
        self.scores_table.setRowCount(len(rows))
        for r, (axis, regime, score) in enumerate(rows):
            err, l1 = _score_cells(axis, score)
            self.scores_table.setItem(r, 0, _cell(axis))
            self.scores_table.setItem(r, 1, _cell(regime))
            self.scores_table.setItem(r, 2, _cell(str(score.windows), align_right=True))
            self.scores_table.setItem(r, 3, _cell(err, align_right=True))
            self.scores_table.setItem(r, 4, _cell(l1, align_right=True))
            self.scores_table.setItem(r, 5, _cell(score.grade))
            self.scores_table.setItem(r, 6, _cell(score.note))

    def _on_failed(self, _tag: object, text: str) -> None:
        if self._closed:
            return
        self._set_busy(False, "")
        self._show_error(text)

    def _show_error(self, text: str) -> None:
        self.status_label.setStyleSheet(f"color: {theme.STATUS_FAIL_TEXT};")
        self.status_label.setText(text)

    def _set_busy(self, busy: bool, message: str) -> None:
        self.run_button.setEnabled(not busy)
        if busy:
            self.status_label.setStyleSheet("")
            self.status_label.setText(message)

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)


# ── Model export (PX4 SIH, Gazebo, MATLAB / Simulink, plug-ins) ──────────────


class ModelExportDialog(QDialog):
    """Export an identified model YAML to PX4 SIH, Gazebo, MATLAB / Simulink, or plug-ins."""

    def __init__(
        self,
        model_file: Path | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._task: BackgroundTask | None = None
        self._closed = False
        self.export_dir: Path | None = None

        self.setWindowTitle("Export model to simulator")
        self.resize(680, 500)

        layout = QVBoxLayout(self)
        inputs = QGroupBox("Export configuration")
        form = QFormLayout(inputs)

        self.model_edit = QLineEdit(str(model_file) if model_file else "")
        form.addRow(
            "Model file",
            _path_row(self, self.model_edit, "Select model file", _YAML_FILTER),
        )

        self.target_combo = QComboBox()
        for name in sorted(export_module.exporters()):
            self.target_combo.addItem(name, name)
        form.addRow("Target", self.target_combo)

        default_out = (
            str(model_file.parent / f"export-{model_file.stem}")
            if model_file is not None
            else ""
        )
        self.out_edit = QLineEdit(default_out)
        self.out_edit.setPlaceholderText(
            "Output folder (new, empty, or an earlier export folder)"
        )
        form.addRow(
            "Output folder",
            _path_row(self, self.out_edit, "Select output folder", "", directory=True),
        )

        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText("(optional vehicle name override)")
        form.addRow("Vehicle name", self.name_edit)

        self.mass_edit = QLineEdit()
        self.mass_edit.setPlaceholderText("(optional mass override in kg)")
        form.addRow("Mass [kg]", self.mass_edit)

        self.thr_mdl_fac_edit = QLineEdit()
        self.thr_mdl_fac_edit.setPlaceholderText("(optional THR_MDL_FAC override)")
        form.addRow("THR_MDL_FAC", self.thr_mdl_fac_edit)

        self.vtol_model_combo = QComboBox()
        self.vtol_model_combo.addItem("Blended (scalar hover/cruise blend)", "blended")
        self.vtol_model_combo.addItem(
            "Component (continuous rotor slipstream + post-stall strips)", "component"
        )
        form.addRow("VTOL MATLAB model", self.vtol_model_combo)
        layout.addWidget(inputs)

        action_row = QHBoxLayout()
        self.export_button = QPushButton("Export")
        self.export_button.setDefault(True)
        self.export_button.clicked.connect(self.run_export)
        action_row.addWidget(self.export_button)

        self.open_folder_button = QPushButton("Open export folder")
        self.open_folder_button.setEnabled(False)
        self.open_folder_button.clicked.connect(self._open_folder)
        action_row.addWidget(self.open_folder_button)
        action_row.addStretch(1)
        layout.addLayout(action_row)

        self.status_label = QLabel("Pick a model file, target simulator, and output folder.")
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status_label)

        self.output_view = QPlainTextEdit()
        self.output_view.setReadOnly(True)
        layout.addWidget(self.output_view, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def run_export(self) -> None:
        model_text = self.model_edit.text().strip()
        out_text = self.out_edit.text().strip()
        target = self.target_combo.currentData()
        if not model_text:
            self._show_error("Choose a model YAML file.")
            return
        if not target:
            self._show_error("No simulator export targets are registered.")
            return
        if not out_text:
            self._show_error("Choose an output folder.")
            return

        mass_kg: float | None = None
        if self.mass_edit.text().strip():
            try:
                mass_kg = float(self.mass_edit.text().strip())
            except ValueError:
                self._show_error("Mass must be a number.")
                return
        thr_mdl_fac: float | None = None
        if self.thr_mdl_fac_edit.text().strip():
            try:
                thr_mdl_fac = float(self.thr_mdl_fac_edit.text().strip())
            except ValueError:
                self._show_error("THR_MDL_FAC must be a number.")
                return
        vehicle_name = self.name_edit.text().strip() or None
        vtol_model = str(self.vtol_model_combo.currentData() or "blended")
        model_path = Path(model_text)
        out_dir = Path(out_text)

        self._set_busy(True, f"Exporting to {target}...")

        def work() -> tuple[Export, Path, str | None]:
            model = read_model_file(model_path)
            options = ExportOptions(mass_kg, thr_mdl_fac, vehicle_name, vtol_model=vtol_model)
            result = write_export(model, model_path, str(target), options, out_dir)
            _, val_line = validation_block(model_path, file_sha256(model_path))
            return result, out_dir, val_line

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_done(self, _tag: object, result: object) -> None:
        if self._closed:
            return
        exp, out_dir, val_line = result  # type: ignore[misc]
        assert isinstance(exp, Export) and isinstance(out_dir, Path)
        self.export_dir = out_dir
        self._set_busy(False, "")
        self.open_folder_button.setEnabled(True)
        self.status_label.setStyleSheet(f"color: {theme.STATUS_PASS_TEXT};")
        self.status_label.setText(f"Exported to {out_dir} ({exp.target_version})")

        lines = [f"Export: {out_dir} ({exp.target_version})", "", "Files:"]
        lines += [f"  {out_dir / name}" for name in (*exp.files, "manifest.json", "MANIFEST.md")]
        for title, notes in (("Assumed", exp.assumed), ("Dropped", exp.dropped)):
            lines += ["", f"{title}:"]
            lines += [f"  {n.what}: {n.text}" for n in notes] or ["  nothing"]
        if val_line:
            lines += ["", val_line]
        self.output_view.setPlainText("\n".join(lines))

    def _on_failed(self, _tag: object, text: str) -> None:
        if self._closed:
            return
        self._set_busy(False, "")
        self._show_error(text)

    def _show_error(self, text: str) -> None:
        self.status_label.setStyleSheet(f"color: {theme.STATUS_FAIL_TEXT};")
        self.status_label.setText(text)

    def _set_busy(self, busy: bool, message: str) -> None:
        self.export_button.setEnabled(not busy)
        if busy:
            self.status_label.setStyleSheet("")
            self.status_label.setText(message)

    def _open_folder(self) -> None:
        if self.export_dir is not None:
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.export_dir.resolve())))

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)


# ── Pre-flight model assembly ────────────────────────────────────────────────


class PreflightModelDialog(QDialog):
    """Assemble an exportable pre-flight model YAML from a vehicle spec before first flight."""

    model_written = QtSignal(object)  # Path

    def __init__(
        self,
        vehicle_file: Path | None = None,
        mass_kg: float | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._task: BackgroundTask | None = None
        self._closed = False
        self.assembly: PreflightAssembly | None = None
        self.written_path: Path | None = None

        self.setWindowTitle("Assemble pre-flight vehicle model")
        self.resize(740, 540)

        layout = QVBoxLayout(self)
        inputs = QGroupBox("Vehicle specification & output")
        form = QFormLayout(inputs)

        self.vehicle_edit = QLineEdit(str(vehicle_file) if vehicle_file else "")
        self.vehicle_edit.setPlaceholderText("Vehicle YAML with propulsion hardware specs")
        form.addRow(
            "Vehicle file",
            _path_row(self, self.vehicle_edit, "Select vehicle file", _YAML_FILTER),
        )

        self.mass_edit = QLineEdit("" if mass_kg is None else f"{mass_kg:g}")
        self.mass_edit.setPlaceholderText("(optional mass override in kg)")
        form.addRow("Mass [kg]", self.mass_edit)

        default_out = (
            str(vehicle_file.with_suffix(".preflight.model.yaml"))
            if vehicle_file is not None
            else "preflight.model.yaml"
        )
        self.out_edit = QLineEdit(default_out)
        form.addRow(
            "Output model",
            _path_row(
                self,
                self.out_edit,
                "Save pre-flight model YAML",
                _YAML_FILTER,
                save=True,
                default_suffix=".yaml",
            ),
        )

        self.use_in_window = QCheckBox("Load this model in the main window after assembly")
        self.use_in_window.setChecked(True)
        form.addRow("", self.use_in_window)
        layout.addWidget(inputs)

        action_row = QHBoxLayout()
        self.run_button = QPushButton("Assemble model")
        self.run_button.setDefault(True)
        self.run_button.clicked.connect(self.run_preflight)
        action_row.addWidget(self.run_button)
        action_row.addStretch(1)
        layout.addLayout(action_row)

        self.status_label = QLabel(
            "Select a vehicle YAML with propulsion specs, then click Assemble model."
        )
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status_label)

        self.coeff_table = _make_table(["Coefficient", "Value", "Unit", "Grade", "Source"])
        layout.addWidget(self.coeff_table, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def run_preflight(self) -> None:
        vehicle_text = self.vehicle_edit.text().strip()
        if not vehicle_text:
            self._show_error("Choose a vehicle YAML file.")
            return
        out_text = self.out_edit.text().strip()
        if not out_text:
            self._show_error("Choose an output model YAML path.")
            return
        mass_kg: float | None = None
        if self.mass_edit.text().strip():
            try:
                mass_kg = float(self.mass_edit.text().strip())
            except ValueError:
                self._show_error("Mass must be a number.")
                return
        out_path = Path(out_text)
        self._set_busy(True, "Assembling pre-flight model...")

        def work() -> tuple[PreflightAssembly, Path]:
            vdata = load_vehicle_file(vehicle_text)
            asm = assemble_preflight_model(vdata, mass_kg=mass_kg)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            write_model_file(asm.model, out_path)
            return asm, out_path

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_done(self, _tag: object, result: object) -> None:
        if self._closed:
            return
        asm, out_path = result  # type: ignore[misc]
        assert isinstance(asm, PreflightAssembly) and isinstance(out_path, Path)
        self.assembly = asm
        self.written_path = out_path
        self._set_busy(False, "")
        warn_text = f" | Warnings: {'; '.join(asm.warnings)}" if asm.warnings else ""
        self.status_label.setStyleSheet(f"color: {theme.STATUS_PASS_TEXT};")
        self.status_label.setText(
            f"Saved {out_path} — TWR {asm.twr:.2f}, hover throttle {asm.hover_throttle:.2f}"
            f"{warn_text}"
        )
        rows = list(asm.model.coefficients.items())
        self.coeff_table.setRowCount(len(rows))
        for r, (name, coeff) in enumerate(rows):
            val_text = format_number(coeff.value) or "-"
            self.coeff_table.setItem(r, 0, _cell(name))
            self.coeff_table.setItem(r, 1, _cell(val_text, align_right=True))
            self.coeff_table.setItem(r, 2, _cell(coeff.unit))
            self.coeff_table.setItem(r, 3, _cell(coeff.grade))
            self.coeff_table.setItem(r, 4, _cell(coeff.source))
        if self.use_in_window.isChecked():
            self.model_written.emit(out_path)

    def _on_failed(self, _tag: object, text: str) -> None:
        if self._closed:
            return
        self._set_busy(False, "")
        self._show_error(text)

    def _show_error(self, text: str) -> None:
        self.status_label.setStyleSheet(f"color: {theme.STATUS_FAIL_TEXT};")
        self.status_label.setText(text)

    def _set_busy(self, busy: bool, message: str) -> None:
        self.run_button.setEnabled(not busy)
        if busy:
            self.status_label.setStyleSheet("")
            self.status_label.setText(message)

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)


# ── Trim, linearization & modal stability analysis ───────────────────────────


class StabilityAnalysisDialog(QDialog):
    """Solve equilibrium trim, 3-parameter attitude linearization (A, B), and dynamic modes."""

    def __init__(
        self,
        model_file: Path | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._task: BackgroundTask | None = None
        self._closed = False
        self.analysis: StabilityAnalysis | None = None

        self.setWindowTitle("Trim, linearization & stability analysis")
        self.resize(840, 620)

        layout = QVBoxLayout(self)
        inputs = QGroupBox("Trim operating point")
        form = QFormLayout(inputs)

        self.model_edit = QLineEdit(str(model_file) if model_file else "")
        form.addRow(
            "Model file",
            _path_row(self, self.model_edit, "Select model file", _YAML_FILTER),
        )

        self.airspeed_edit = QLineEdit()
        self.airspeed_edit.setPlaceholderText("(blank: 0 m/s hover, or model cruise trim airspeed)")
        form.addRow("Airspeed [m/s]", self.airspeed_edit)

        self.climb_edit = QLineEdit("0")
        form.addRow("Climb angle [deg]", self.climb_edit)

        self.turn_rate_edit = QLineEdit("0")
        form.addRow("Turn rate [deg/s]", self.turn_rate_edit)

        self.wind_edit = QLineEdit()
        self.wind_edit.setPlaceholderText("(optional NED wind 'N,E,D' or 'N,E' m/s)")
        form.addRow("Wind [m/s]", self.wind_edit)

        self.require_lateral_check = QCheckBox(
            "Require lateral-directional sideslip derivatives"
        )
        form.addRow("", self.require_lateral_check)
        layout.addWidget(inputs)

        action_row = QHBoxLayout()
        self.run_button = QPushButton("Analyze stability")
        self.run_button.setDefault(True)
        self.run_button.clicked.connect(self.run_analysis)
        action_row.addWidget(self.run_button)

        self.save_json_button = QPushButton("Save JSON...")
        self.save_json_button.setEnabled(False)
        self.save_json_button.clicked.connect(self._save_json)
        action_row.addWidget(self.save_json_button)
        action_row.addStretch(1)
        layout.addLayout(action_row)

        self.status_label = QLabel("Choose a model YAML and click Analyze stability.")
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status_label)

        self.modes_table = _make_table(
            ["Mode", "Eigenvalue", "wn [rad/s]", "zeta", "f [Hz]", "tau [s]", "Stable"]
        )
        layout.addWidget(self.modes_table, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def run_analysis(self) -> None:
        model_text = self.model_edit.text().strip()
        if not model_text:
            self._show_error("Choose a model YAML file.")
            return
        try:
            airspeed = (
                float(self.airspeed_edit.text().strip())
                if self.airspeed_edit.text().strip()
                else None
            )
            climb_deg = float(self.climb_edit.text().strip() or "0")
            turn_deg_s = float(self.turn_rate_edit.text().strip() or "0")
        except ValueError:
            self._show_error("Airspeed, climb angle, and turn rate must be numeric.")
            return

        wind_ned: np.ndarray | None = None
        wind_text = self.wind_edit.text().strip()
        if wind_text:
            parts = [p.strip() for p in wind_text.split(",") if p.strip()]
            if len(parts) not in (2, 3):
                self._show_error("Wind must be 'N,E' or 'N,E,D' in m/s.")
                return
            try:
                vals = [float(p) for p in parts]
                if len(vals) == 2:
                    vals.append(0.0)
                wind_ned = np.array(vals, dtype=np.float64)
            except ValueError:
                self._show_error("Wind entries must be numeric.")
                return

        model_path = Path(model_text)
        req_lat = self.require_lateral_check.isChecked()
        self._set_busy(True, "Solving trim & linearizing...")

        def work() -> StabilityAnalysis:
            model = read_model_file(model_path)
            return analyze_model_stability(
                model,
                airspeed=airspeed,
                flight_path_angle_rad=math.radians(climb_deg),
                turn_rate_rad_s=math.radians(turn_deg_s),
                wind_ned=wind_ned,
                require_lateral=req_lat,
            )

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_done(self, _tag: object, result: object) -> None:
        if self._closed:
            return
        assert isinstance(result, StabilityAnalysis)
        self.analysis = result
        self._set_busy(False, "")
        self.save_json_button.setEnabled(True)
        t = result.trim
        ctrl = result.controllability
        warn_s = f" | Warnings: {'; '.join(result.modes.warnings)}" if result.modes.warnings else ""
        self.status_label.setStyleSheet(f"color: {theme.STATUS_PASS_TEXT};")
        self.status_label.setText(
            f"{result.vehicle} ({t.regime}, V={t.airspeed_m_s:.1f} m/s) — "
            f"roll={math.degrees(t.phi_rad):+.1f}°, pitch={math.degrees(t.theta_rad):+.1f}°, "
            f"rank {ctrl.rank}/{ctrl.state_dim}{warn_s}"
        )
        modes = result.modes.modes
        self.modes_table.setRowCount(len(modes))
        for r, m in enumerate(modes):
            eig_str = (
                f"{m.eigval.real:+.4g} ± {abs(m.eigval.imag):.4g}j"
                if m.is_oscillatory
                else f"{m.eigval.real:+.4g}"
            )
            tau_str = f"{m.time_constant_s:.3g}" if math.isfinite(m.time_constant_s) else "inf"
            self.modes_table.setItem(r, 0, _cell(m.kind))
            self.modes_table.setItem(r, 1, _cell(eig_str, align_right=True))
            self.modes_table.setItem(r, 2, _cell(f"{m.omega_n:.4g}", align_right=True))
            self.modes_table.setItem(
                r, 3, _cell(f"{m.zeta:.3f}" if m.is_oscillatory else "-", align_right=True)
            )
            self.modes_table.setItem(
                r, 4, _cell(f"{m.freq_hz:.3g}" if m.is_oscillatory else "-", align_right=True)
            )
            self.modes_table.setItem(r, 5, _cell(tau_str, align_right=True))
            self.modes_table.setItem(r, 6, _cell("yes" if m.is_stable else "NO"))

    def _save_json(self) -> None:
        if self.analysis is None:
            return
        chosen, _ = QFileDialog.getSaveFileName(
            self, "Save stability JSON", "stability.json", _JSON_FILTER
        )
        if chosen:
            path = Path(chosen)
            if not path.suffix:
                path = path.with_suffix(".json")
            path.write_text(
                json.dumps(stability_to_dict(self.analysis), indent=2) + "\n", encoding="utf-8"
            )
            self.status_label.setText(f"Saved stability JSON -> {path}")

    def _on_failed(self, _tag: object, text: str) -> None:
        if self._closed:
            return
        self._set_busy(False, "")
        self._show_error(text)

    def _show_error(self, text: str) -> None:
        self.status_label.setStyleSheet(f"color: {theme.STATUS_FAIL_TEXT};")
        self.status_label.setText(text)

    def _set_busy(self, busy: bool, message: str) -> None:
        self.run_button.setEnabled(not busy)
        if busy:
            self.status_label.setStyleSheet("")
            self.status_label.setText(message)

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)
