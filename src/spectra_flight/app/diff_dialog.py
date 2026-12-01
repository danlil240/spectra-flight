"""Two-log comparison dialog: checks, findings, measures, and changed PX4 parameters."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import Qt, QUrl
from PySide6.QtGui import QColor, QDesktopServices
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
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import theme
from spectra_flight.app.worker import BackgroundTask
from spectra_flight.engine.analyzers import ALL
from spectra_flight.engine.checks import load_checks
from spectra_flight.engine.diff import (
    FlightDiff,
    diff_files,
    write_diff_html,
    write_diff_json,
)
from spectra_flight.engine.formatting import format_number
from spectra_flight.engine.results import JOBS
from spectra_flight.engine.vehicle_file import load_vehicle_file, with_mass

_INPUT_FILTER = "PX4 logs or results (*.ulg *.results.json);;All files (*)"
_YAML_FILTER = "YAML files (*.yaml *.yml);;All files (*)"
_HTML_FILTER = "HTML files (*.html *.htm);;All files (*)"
_JSON_FILTER = "JSON files (*.json);;All files (*)"

_STATUS_COLORS = {
    "regressed": QColor(theme.STATUS_FAIL_TEXT),
    "improved": QColor(theme.STATUS_PASS_TEXT),
    "changed": QColor(theme.STATUS_WARN_TEXT),
    "unchanged": QColor(theme.TEXT_MUTED),
}


def _fmt(value: float | None) -> str:
    return "-" if value is None else (format_number(value) or f"{value:.4g}")


def _fmt_delta(value: float | None) -> str:
    if value is None:
        return "-"
    text = format_number(value) or f"{value:.4g}"
    return f"+{text}" if value > 0 else text


def _fmt_pct(value: float | None) -> str:
    if value is None:
        return "-"
    return f"{value:+.1f}%"


def _cell(text: str, status: str | None = None, align_right: bool = False) -> QTableWidgetItem:
    item = QTableWidgetItem(text)
    item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
    if align_right:
        item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
    if status and status in _STATUS_COLORS:
        item.setForeground(_STATUS_COLORS[status])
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


class DiffDialog(QDialog):
    """Compare any two flights (`.ulg` or `.results.json`) across checks, measures, and params."""

    def __init__(
        self,
        baseline: Path | None = None,
        checks_file: Path | None = None,
        vehicle_file: Path | None = None,
        mass_kg: float | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.diff: FlightDiff | None = None
        self._task: BackgroundTask | None = None
        self._closed = False

        self.setWindowTitle("Compare two flights")
        self.resize(940, 680)

        layout = QVBoxLayout(self)
        inputs = QGroupBox("Flights to compare")
        form = QFormLayout(inputs)

        self.baseline_edit = QLineEdit(str(baseline) if baseline else "")
        form.addRow("Baseline", self._path_row(self.baseline_edit, "Select baseline flight"))

        self.candidate_edit = QLineEdit()
        form.addRow("Candidate", self._path_row(self.candidate_edit, "Select candidate flight"))

        self.checks_edit = QLineEdit(str(checks_file) if checks_file else "")
        self.checks_edit.setPlaceholderText("(built-in default checks)")
        form.addRow(
            "Checks file",
            self._path_row(self.checks_edit, "Select checks file", _YAML_FILTER),
        )

        self.vehicle_edit = QLineEdit(str(vehicle_file) if vehicle_file else "")
        self.vehicle_edit.setPlaceholderText("(optional vehicle data YAML)")
        form.addRow(
            "Vehicle file",
            self._path_row(self.vehicle_edit, "Select vehicle file", _YAML_FILTER),
        )

        self.mass_edit = QLineEdit("" if mass_kg is None else f"{mass_kg:g}")
        self.mass_edit.setPlaceholderText("(optional mass override in kg)")
        form.addRow("Mass [kg]", self.mass_edit)

        action_row = QHBoxLayout()
        self.compare_button = QPushButton("Compare")
        self.compare_button.setDefault(True)
        self.compare_button.clicked.connect(self.run_diff)
        action_row.addWidget(self.compare_button)

        self.job_combo = QComboBox()
        self.job_combo.addItem("All jobs", None)
        for job in JOBS:
            self.job_combo.addItem(job.capitalize(), job)
        self.job_combo.currentIndexChanged.connect(self._refresh_tables)
        action_row.addWidget(QLabel("Job:"))
        action_row.addWidget(self.job_combo)

        self.changed_only = QCheckBox("Changed only")
        self.changed_only.toggled.connect(self._refresh_tables)
        action_row.addWidget(self.changed_only)
        action_row.addStretch(1)

        self.export_html_button = QPushButton("Export HTML...")
        self.export_html_button.setEnabled(False)
        self.export_html_button.clicked.connect(self._export_html)
        action_row.addWidget(self.export_html_button)

        self.export_json_button = QPushButton("Export JSON...")
        self.export_json_button.setEnabled(False)
        self.export_json_button.clicked.connect(self._export_json)
        action_row.addWidget(self.export_json_button)

        layout.addWidget(inputs)
        layout.addLayout(action_row)

        self.verdict_label = QLabel("Choose a baseline and candidate flight, then click Compare.")
        self.verdict_label.setWordWrap(True)
        self.verdict_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.verdict_label)

        self.tabs = QTabWidget()
        self.checks_table = _make_table(
            ["Check", "Measure", "Baseline", "Candidate", "Status", "Delta"]
        )
        self.findings_table = _make_table(
            ["Job", "Finding", "Baseline", "Candidate", "Status", "Base val", "Cand val"]
        )
        self.measures_table = _make_table(
            ["Job", "Measure", "Unit", "Baseline", "Candidate", "Delta", "%"]
        )
        self.params_table = _make_table(["Parameter", "Baseline", "Candidate", "Delta"])
        self.tabs.addTab(self.checks_table, "Checks (0)")
        self.tabs.addTab(self.findings_table, "Findings (0)")
        self.tabs.addTab(self.measures_table, "Measures (0)")
        self.tabs.addTab(self.params_table, "Changed parameters (0)")
        layout.addWidget(self.tabs, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _path_row(
        self, edit: QLineEdit, title: str, file_filter: str = _INPUT_FILTER
    ) -> QHBoxLayout:
        row = QHBoxLayout()
        row.addWidget(edit, 1)
        browse = QPushButton("Browse...")

        def pick() -> None:
            name, _ = QFileDialog.getOpenFileName(self, title, edit.text().strip(), file_filter)
            if name:
                edit.setText(name)

        browse.clicked.connect(pick)
        row.addWidget(browse)
        return row

    def run_diff(self) -> None:
        base_text = self.baseline_edit.text().strip()
        cand_text = self.candidate_edit.text().strip()
        if not base_text or not cand_text:
            self._show_error("Choose both a baseline file and a candidate file.")
            return
        checks_text = self.checks_edit.text().strip()
        vehicle_text = self.vehicle_edit.text().strip()
        mass_text = self.mass_edit.text().strip()
        mass_kg: float | None = None
        if mass_text:
            try:
                mass_kg = float(mass_text)
            except ValueError:
                self._show_error(f"Mass must be a number (got {mass_text!r}).")
                return

        self._set_busy(True, "Comparing flights (this analyses any .ulg inputs)...")

        def work() -> FlightDiff:
            checks = load_checks(checks_text) if checks_text else None
            vehicle = load_vehicle_file(vehicle_text) if vehicle_text else None
            if mass_kg is not None:
                vehicle = with_mass(vehicle, mass_kg)
            return diff_files(
                Path(base_text),
                Path(cand_text),
                checks=checks,
                vehicle_data=vehicle,
                analyzers=ALL,
            )

        task = BackgroundTask(work)
        self._task = task
        task.signals.done.connect(self._on_done)
        task.signals.failed.connect(self._on_failed)
        task.start()

    def _on_done(self, _tag: object, result: object) -> None:
        if self._closed:
            return
        assert isinstance(result, FlightDiff)
        self.diff = result
        self._set_busy(False, "")
        self.export_html_button.setEnabled(True)
        self.export_json_button.setEnabled(True)
        color = _STATUS_COLORS.get(result.verdict, QColor(theme.TEXT_PRIMARY)).name()
        self.verdict_label.setStyleSheet(f"font-weight: bold; color: {color};")
        self.verdict_label.setText(
            f"Verdict: {result.verdict.upper()} — "
            f"{result.regressed_count} regressed, {result.improved_count} improved, "
            f"{len(result.params)} changed parameter(s)."
        )
        self._refresh_tables()

    def _on_failed(self, _tag: object, text: str) -> None:
        if self._closed:
            return
        self._set_busy(False, "")
        self._show_error(text)

    def _show_error(self, text: str) -> None:
        self.verdict_label.setStyleSheet(f"color: {theme.STATUS_FAIL_TEXT};")
        self.verdict_label.setText(text)

    def _set_busy(self, busy: bool, message: str) -> None:
        self.compare_button.setEnabled(not busy)
        if busy:
            self.verdict_label.setStyleSheet("")
            self.verdict_label.setText(message)

    def _refresh_tables(self) -> None:
        diff = self.diff
        if diff is None:
            return
        job = self.job_combo.currentData()
        only_changed = self.changed_only.isChecked()

        checks = [c for c in diff.checks if not only_changed or c.status != "unchanged"]
        self.checks_table.setRowCount(len(checks))
        for r, c in enumerate(checks):
            self.checks_table.setItem(r, 0, _cell(c.name))
            self.checks_table.setItem(r, 1, _cell(c.measure))
            self.checks_table.setItem(r, 2, _cell(c.baseline_outcome or "-"))
            self.checks_table.setItem(r, 3, _cell(c.candidate_outcome or "-"))
            self.checks_table.setItem(r, 4, _cell(c.status, status=c.status))
            self.checks_table.setItem(r, 5, _cell(_fmt_delta(c.delta), align_right=True))
        self.tabs.setTabText(0, f"Checks ({len(checks)})")

        findings = [
            f
            for f in diff.findings
            if (job is None or f.job == job) and (not only_changed or f.status != "unchanged")
        ]
        self.findings_table.setRowCount(len(findings))
        for r, f in enumerate(findings):
            self.findings_table.setItem(r, 0, _cell(f.job))
            self.findings_table.setItem(r, 1, _cell(f.title))
            self.findings_table.setItem(r, 2, _cell(f.baseline_level or "-"))
            self.findings_table.setItem(r, 3, _cell(f.candidate_level or "-"))
            self.findings_table.setItem(r, 4, _cell(f.status, status=f.status))
            self.findings_table.setItem(r, 5, _cell(_fmt(f.baseline_value), align_right=True))
            self.findings_table.setItem(r, 6, _cell(_fmt(f.candidate_value), align_right=True))
        self.tabs.setTabText(1, f"Findings ({len(findings)})")

        measures = [
            m
            for m in diff.measures
            if (job is None or m.job == job)
            and (not only_changed or (m.delta is not None and abs(m.delta) > 1e-12))
        ]
        self.measures_table.setRowCount(len(measures))
        for r, m in enumerate(measures):
            self.measures_table.setItem(r, 0, _cell(m.job))
            self.measures_table.setItem(r, 1, _cell(m.name))
            self.measures_table.setItem(r, 2, _cell(m.unit))
            self.measures_table.setItem(r, 3, _cell(_fmt(m.baseline), align_right=True))
            self.measures_table.setItem(r, 4, _cell(_fmt(m.candidate), align_right=True))
            self.measures_table.setItem(r, 5, _cell(_fmt_delta(m.delta), align_right=True))
            self.measures_table.setItem(r, 6, _cell(_fmt_pct(m.pct_change), align_right=True))
        self.tabs.setTabText(2, f"Measures ({len(measures)})")

        self.params_table.setRowCount(len(diff.params))
        for r, p in enumerate(diff.params):
            self.params_table.setItem(r, 0, _cell(p.name))
            self.params_table.setItem(r, 1, _cell(_fmt(p.baseline), align_right=True))
            self.params_table.setItem(r, 2, _cell(_fmt(p.candidate), align_right=True))
            self.params_table.setItem(r, 3, _cell(_fmt_delta(p.delta), align_right=True))
        self.tabs.setTabText(3, f"Changed parameters ({len(diff.params)})")

    def _export_html(self) -> None:
        if self.diff is None:
            return
        name, _ = QFileDialog.getSaveFileName(
            self, "Save diff HTML", "flight-diff.html", _HTML_FILTER
        )
        if not name:
            return
        if not Path(name).suffix:
            name += ".html"
        path = write_diff_html(self.diff, Path(name))
        self.verdict_label.setText(f"Diff HTML saved: {path}")
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(path.resolve())))

    def _export_json(self) -> None:
        if self.diff is None:
            return
        name, _ = QFileDialog.getSaveFileName(
            self, "Save diff JSON", "flight-diff.json", _JSON_FILTER
        )
        if not name:
            return
        if not Path(name).suffix:
            name += ".json"
        path = write_diff_json(self.diff, Path(name))
        self.verdict_label.setText(f"Diff JSON saved: {path}")

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True
        super().closeEvent(event)
