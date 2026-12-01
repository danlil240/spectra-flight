"""Closed-loop replay dialogs: create a replay plan and compare real vs simulated logs."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

from PySide6.QtCore import Qt, QUrl
from PySide6.QtGui import QDesktopServices, QFontDatabase
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import theme
from spectra_flight.app.worker import BackgroundTask
from spectra_flight.engine import export as export_module
from spectra_flight.engine import pipeline as pipeline_module
from spectra_flight.engine import segments as segments_module
from spectra_flight.engine import vehicle as vehicle_module
from spectra_flight.engine.analyzers import required_topics
from spectra_flight.engine.analyzers import tuning as tuning_module
from spectra_flight.engine.analyzers.model.build import same_file
from spectra_flight.engine.compare import (
    REQUIRED_TOPICS as COMPARE_TOPICS,
)
from spectra_flight.engine.compare import (
    Comparison,
    compare_logs,
    format_comparison,
    write_comparison,
)
from spectra_flight.engine.model_file import file_sha256
from spectra_flight.engine.pipeline import InputError, build_context
from spectra_flight.engine.replay import (
    MAX_S,
    SEGMENT_S,
    Plan,
    controller_params,
    plan_replay,
    read_plan,
    span_text,
    write_plan,
)
from spectra_flight.engine.replay import REQUIRED_TOPICS as REPLAY_TOPICS
from spectra_flight.engine.rotors import rotor_geometry

_ULG_FILTER = "PX4 logs (*.ulg);;All files (*)"
_JSON_FILTER = "JSON files (*.json);;All files (*)"
_ALWAYS_TOPICS = vehicle_module.REQUIRED_TOPICS | segments_module.REQUIRED_TOPICS


def _path_row(
    parent: QWidget,
    edit: QLineEdit,
    title: str,
    file_filter: str = "",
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


class ReplayPlanDialog(QDialog):
    """Create a simulator replay plan (`plan.json` + `controller.params`) from a real flight."""

    def __init__(
        self,
        initial_log: Path | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._task: BackgroundTask | None = None
        self._closed = False
        self.plan: Plan | None = None
        self.plan_dir: Path | None = None

        self.setWindowTitle("Create replay plan")
        self.resize(680, 480)

        layout = QVBoxLayout(self)
        inputs = QGroupBox("Replay plan settings")
        form = QFormLayout(inputs)

        self.log_edit = QLineEdit(str(initial_log) if initial_log else "")
        form.addRow(
            "Real flight log", _path_row(self, self.log_edit, "Select PX4 log", _ULG_FILTER)
        )

        self.target_combo = QComboBox()
        for name in sorted(export_module.exporters()):
            self.target_combo.addItem(name, name)
        form.addRow("Target simulator", self.target_combo)

        self.segment_spin = QDoubleSpinBox()
        self.segment_spin.setRange(1.0, 120.0)
        self.segment_spin.setDecimals(1)
        self.segment_spin.setSuffix(" s")
        self.segment_spin.setValue(float(SEGMENT_S))
        form.addRow("Segment length", self.segment_spin)

        self.max_spin = QDoubleSpinBox()
        self.max_spin.setRange(5.0, 600.0)
        self.max_spin.setDecimals(1)
        self.max_spin.setSuffix(" s")
        self.max_spin.setValue(float(MAX_S))
        form.addRow("Max total time", self.max_spin)

        default_out = (
            str(initial_log.parent / f"replay-{initial_log.stem}")
            if initial_log is not None
            else ""
        )
        self.out_edit = QLineEdit(default_out)
        form.addRow(
            "Output folder",
            _path_row(self, self.out_edit, "Select replay plan folder", directory=True),
        )
        layout.addWidget(inputs)

        action_row = QHBoxLayout()
        self.run_button = QPushButton("Create plan")
        self.run_button.setDefault(True)
        self.run_button.clicked.connect(self.run_plan)
        action_row.addWidget(self.run_button)

        self.open_folder_button = QPushButton("Open folder")
        self.open_folder_button.setEnabled(False)
        self.open_folder_button.clicked.connect(self._open_folder)
        action_row.addWidget(self.open_folder_button)
        action_row.addStretch(1)
        layout.addLayout(action_row)

        self.status_label = QLabel(
            "Extract active attitude & thrust setpoint segments and controller params for replay."
        )
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status_label)

        self.output_view = QPlainTextEdit()
        self.output_view.setReadOnly(True)
        self.output_view.setFont(QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont))
        layout.addWidget(self.output_view, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def run_plan(self) -> None:
        log_text = self.log_edit.text().strip()
        out_text = self.out_edit.text().strip()
        target = self.target_combo.currentData()
        if not log_text:
            self._show_error("Choose a .ulg log file.")
            return
        if not target:
            self._show_error("No targets are registered.")
            return
        if not out_text:
            self._show_error("Choose an output folder.")
            return

        log_path = Path(log_text)
        out_dir = Path(out_text)
        seg_s = self.segment_spin.value()
        max_s = self.max_spin.value()

        self._set_busy(True, "Building replay plan...")

        def work() -> tuple[Plan, Path]:
            try:
                log = pipeline_module.load_ulog(log_path, REPLAY_TOPICS | _ALWAYS_TOPICS)
            except ValueError as exc:
                raise InputError(str(exc)) from exc
            sha = file_sha256(log_path)
            plan = plan_replay(build_context(log), log_path.name, sha, str(target), seg_s, max_s)
            controller, notes = controller_params(
                log.params, rotor_geometry(log.params, None), str(target)
            )
            plan = replace(plan, controller_notes=notes)
            write_plan(plan, controller, out_dir)
            return plan, out_dir

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_done(self, _tag: object, result: object) -> None:
        if self._closed:
            return
        plan, out_dir = result  # type: ignore[misc]
        assert isinstance(plan, Plan) and isinstance(out_dir, Path)
        self.plan = plan
        self.plan_dir = out_dir
        self._set_busy(False, "")
        self.open_folder_button.setEnabled(True)
        seconds = sum(len(s.roll_deg) for s in plan.segments) / plan.sample_hz
        self.status_label.setStyleSheet(f"color: {theme.STATUS_PASS_TEXT};")
        self.status_label.setText(
            f"Saved replay plan to {out_dir} ({len(plan.segments)} segment(s), {seconds:.1f} s)"
        )

        lines = [
            "Files:",
            f"  {out_dir / 'plan.json'}",
            f"  {out_dir / 'controller.params'}",
            "",
            "Segments:",
        ]
        for s in plan.segments:
            low = "-" if s.min_height_m is None else f"{s.min_height_m:.1f} m"
            dur = len(s.roll_deg) / plan.sample_hz
            lines.append(f"  start {s.t0:.1f} s   length {dur:.1f} s   lowest {low}")
        lines += ["", "Skipped:"]
        lines += [f"  {span_text(s['t0'], s['t1'])}  {s['reason']}" for s in plan.skipped] or [
            "  nothing"
        ]
        lines += ["", "Notes:"]
        lines += [f"  {note}" for note in [*plan.notes, *plan.controller_notes]] or ["  nothing"]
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
        self.run_button.setEnabled(not busy)
        if busy:
            self.status_label.setStyleSheet("")
            self.status_label.setText(message)

    def _open_folder(self) -> None:
        if self.plan_dir is not None:
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.plan_dir.resolve())))

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)


class ReplayCompareDialog(QDialog):
    """Compare a real flight log against its closed-loop simulated replay."""

    def __init__(
        self,
        initial_real_log: Path | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._task: BackgroundTask | None = None
        self._closed = False
        self.comparison: Comparison | None = None
        self.written_path: Path | None = None

        self.setWindowTitle("Compare real vs simulated replay")
        self.resize(760, 540)

        layout = QVBoxLayout(self)
        inputs = QGroupBox("Real flight, simulated replay, and plan")
        form = QFormLayout(inputs)

        self.real_edit = QLineEdit(str(initial_real_log) if initial_real_log else "")
        form.addRow(
            "Real flight", _path_row(self, self.real_edit, "Select real flight log", _ULG_FILTER)
        )

        self.sim_edit = QLineEdit()
        form.addRow(
            "Simulated replay",
            _path_row(self, self.sim_edit, "Select simulated log", _ULG_FILTER),
        )

        self.plan_edit = QLineEdit()
        form.addRow(
            "Replay plan", _path_row(self, self.plan_edit, "Select plan.json", _JSON_FILTER)
        )

        self.out_edit = QLineEdit()
        self.out_edit.setPlaceholderText("(default: <sim>.comparison.json beside simulated log)")
        form.addRow(
            "Output JSON",
            _path_row(
                self,
                self.out_edit,
                "Save comparison JSON",
                _JSON_FILTER,
                save=True,
                default_suffix=".json",
            ),
        )
        layout.addWidget(inputs)

        action_row = QHBoxLayout()
        self.run_button = QPushButton("Compare replay")
        self.run_button.setDefault(True)
        self.run_button.clicked.connect(self.run_compare)
        action_row.addWidget(self.run_button)
        action_row.addStretch(1)
        layout.addLayout(action_row)

        self.status_label = QLabel("Choose the real log, simulated replay log, and plan.json.")
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status_label)

        self.output_view = QPlainTextEdit()
        self.output_view.setReadOnly(True)
        self.output_view.setFont(QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont))
        layout.addWidget(self.output_view, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def run_compare(self) -> None:
        real_text = self.real_edit.text().strip()
        sim_text = self.sim_edit.text().strip()
        plan_text = self.plan_edit.text().strip()
        if not real_text or not sim_text or not plan_text:
            self._show_error("Choose the real log, simulated replay log, and plan.json.")
            return
        real_path = Path(real_text)
        sim_path = Path(sim_text)
        plan_path = Path(plan_text)
        out_text = self.out_edit.text().strip()
        out_path = (
            Path(out_text)
            if out_text
            else sim_path.with_name(f"{sim_path.stem}.comparison.json")
        )
        clash = next((p for p in (real_path, sim_path, plan_path) if same_file(out_path, p)), None)
        if clash is not None:
            self._show_error(f"Output path {out_path} would overwrite input {clash}.")
            return

        self._set_busy(True, "Comparing real flight with simulated replay...")

        def work() -> tuple[Comparison, Path, list[str]]:
            topics = (
                COMPARE_TOPICS
                | REPLAY_TOPICS
                | _ALWAYS_TOPICS
                | required_topics(tuning_module.ANALYZERS)
            )
            plan = read_plan(plan_path)
            try:
                real_log = pipeline_module.load_ulog(real_path, topics)
                sim_log = pipeline_module.load_ulog(sim_path, topics)
            except ValueError as exc:
                raise InputError(str(exc)) from exc
            comparison = compare_logs(
                build_context(real_log),
                file_sha256(real_path),
                build_context(sim_log),
                file_sha256(sim_path),
                plan,
            )
            out_path.parent.mkdir(parents=True, exist_ok=True)
            write_comparison(comparison, out_path)
            lines = [f"Comparison: {out_path}", *format_comparison(comparison, real_path, sim_path)]
            return comparison, out_path, lines

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_done(self, _tag: object, result: object) -> None:
        if self._closed:
            return
        comparison, out_path, lines = result  # type: ignore[misc]
        assert isinstance(comparison, Comparison) and isinstance(out_path, Path)
        self.comparison = comparison
        self.written_path = out_path
        self._set_busy(False, "")
        self.status_label.setStyleSheet(f"color: {theme.STATUS_PASS_TEXT};")
        self.status_label.setText(f"Saved comparison to {out_path}")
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
        self.run_button.setEnabled(not busy)
        if busy:
            self.status_label.setStyleSheet("")
            self.status_label.setText(message)

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)
