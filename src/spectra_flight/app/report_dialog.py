"""Export the open flight's analysis as a standalone offline HTML report."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path

from PySide6.QtCore import Qt, QUrl
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QDialogButtonBox,
    QFileDialog,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import theme
from spectra_flight.app.worker import BackgroundTask
from spectra_flight.engine.model_file import write_text_atomic
from spectra_flight.engine.report import (
    ReportError,
    default_report_path,
    render_html,
    write_html_report,
)
from spectra_flight.engine.results import Results
from spectra_flight.engine.signals import FlightLog, Signal

_HTML_FILTER = "HTML files (*.html *.htm);;All files (*)"


def _default_output(log_path: Path | None, results_path: Path | None) -> Path:
    if log_path is not None:
        return log_path.with_suffix(".html")
    if results_path is not None:
        return default_report_path(results_path)
    return Path("flight-report.html")


class ExportReportDialog(QDialog):
    """Export the open flight's results to a standalone offline HTML file.

    Uses the already-loaded `results`, `derived` and `log` when present (avoiding a second ULog
    parse), falling back to `write_html_report(results_path, ...)` otherwise. Runs on the
    thread pool so large SVG plots never freeze the window.
    """

    def __init__(
        self,
        results: Results | None,
        derived: Mapping[str, Signal] | None = None,
        log: FlightLog | None = None,
        log_path: Path | None = None,
        results_path: Path | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._results = results
        self._derived = dict(derived) if derived is not None else {}
        self._log = log
        self._log_path = Path(log_path) if log_path is not None else None
        self._results_path = Path(results_path) if results_path is not None else None
        self._task: BackgroundTask | None = None
        self._closed = False
        self.written_path: Path | None = None

        self.setWindowTitle("Export HTML report")
        self.resize(540, 190)

        layout = QVBoxLayout(self)
        intro = QLabel(
            "Write a self-contained offline HTML report with summary cards, timeline, findings, "
            "checks, parameter proposals, and embedded SVG plots."
        )
        intro.setWordWrap(True)
        layout.addWidget(intro)

        form = QFormLayout()
        out_row = QHBoxLayout()
        self.out_edit = QLineEdit(str(_default_output(self._log_path, self._results_path)))
        browse = QPushButton("Browse...")
        browse.clicked.connect(self._browse_out)
        out_row.addWidget(self.out_edit, 1)
        out_row.addWidget(browse)
        form.addRow("Output file", out_row)

        self.include_plots = QCheckBox("Include embedded SVG plots")
        self.include_plots.setChecked(True)
        form.addRow("", self.include_plots)

        self.open_after = QCheckBox("Open in browser after saving")
        self.open_after.setChecked(True)
        form.addRow("", self.open_after)
        layout.addLayout(form)

        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.status_label)

        self.buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        self.export_button = self.buttons.addButton(
            "Export", QDialogButtonBox.ButtonRole.AcceptRole
        )
        self.export_button.clicked.connect(self.start_export)
        self.buttons.rejected.connect(self.reject)
        layout.addWidget(self.buttons)

    def _browse_out(self) -> None:
        start = self.out_edit.text().strip()
        name, _ = QFileDialog.getSaveFileName(self, "Save HTML report", start, _HTML_FILTER)
        if name:
            if not Path(name).suffix:
                name += ".html"
            self.out_edit.setText(name)

    def start_export(self) -> None:
        raw = self.out_edit.text().strip()
        if not raw:
            self._show_error("Choose an output HTML file.")
            return
        if self._results is None and self._results_path is None:
            self._show_error("No flight results are loaded.")
            return
        target = Path(raw)
        include_plots = self.include_plots.isChecked()
        self._set_busy(True, "Generating HTML report...")

        def work() -> Path:
            if self._results is not None:
                target.parent.mkdir(parents=True, exist_ok=True)
                html_text = render_html(
                    self._results,
                    self._derived if include_plots else {},
                    self._log if include_plots else None,
                    include_plots=include_plots,
                )
                write_text_atomic(target, html_text)
                return target
            assert self._results_path is not None
            return write_html_report(
                self._results_path,
                target,
                log_path=self._log_path,
                include_plots=include_plots,
            )

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_done(self, _tag: object, path: object) -> None:
        if self._closed:
            return
        assert isinstance(path, Path)
        self.written_path = path
        self._set_busy(False, f"Saved: {path}")
        self.status_label.setStyleSheet(f"color: {theme.STATUS_PASS_TEXT};")
        if self.open_after.isChecked():
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(path.resolve())))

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
        self.out_edit.setEnabled(not busy)
        self.include_plots.setEnabled(not busy)
        self.status_label.setStyleSheet("")
        self.status_label.setText(message)

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)


__all__ = ["ExportReportDialog", "ReportError"]
