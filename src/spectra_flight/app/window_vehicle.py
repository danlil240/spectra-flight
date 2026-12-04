"""The vehicle data file and the take-off mass for one log, for MainWindow.

The vehicle file is chosen once and remembered, like the check file. The mass for a log is
remembered per log file. Either change analyses the open log again; the results are cached
per vehicle file and per mass, so going back is quick.
"""

from __future__ import annotations

import hashlib
from pathlib import Path

from PySide6.QtCore import QSettings
from PySide6.QtGui import QAction
from PySide6.QtWidgets import QDialog, QFileDialog, QMenu

from spectra_flight.app import icons, theme
from spectra_flight.app.vehicle_form import LogMassDialog, VehicleFileForm
from spectra_flight.engine.results import Results
from spectra_flight.engine.vehicle_file import VehicleFileError, load_vehicle_file

_VEHICLE_KEY = "vehicle_file"  # QSettings: the chosen vehicle file, "" for none
_MASS_GROUP = "log_mass"  # QSettings: <digest of the log's path> -> mass in kg


def _log_key(path: Path) -> str:
    return f"{_MASS_GROUP}/{hashlib.sha256(str(path.resolve()).encode()).hexdigest()[:16]}"


def vehicle_status(results: Results) -> str:
    """The status bar's words on the vehicle file and the mass, "" when neither was used."""
    block = results.vehicle_file or {}
    parts = []
    if block.get("file"):
        parts.append(f"vehicle: {Path(block['file']).name}")
    if block.get("mass_source") == "override" and block.get("mass_kg") is not None:
        parts.append(f"mass {block['mass_kg']:g} kg for this log")
    return "".join(f", {p}" for p in parts)


class VehicleMixin:
    """Vehicle file and per-log mass for MainWindow; relies on `_log_path` and `open_log`."""

    def _init_vehicle(self) -> None:
        stored = QSettings().value(_VEHICLE_KEY, "", str)
        self._vehicle_path: Path | None = Path(stored) if stored else None
        self.vehicle_form: VehicleFileForm | None = None

    def _build_vehicle_menu(self, file_menu: QMenu) -> None:
        self.vehicle_action = QAction("&Vehicle file...", self)
        self.vehicle_action.triggered.connect(self._choose_vehicle)
        file_menu.addAction(self.vehicle_action)
        self.edit_vehicle_action = QAction(
            icons.icon("vehicle", theme.TEXT_SECONDARY, 16),
            "&Edit vehicle file...",
            self,
        )
        self.edit_vehicle_action.setIconText("Vehicle")
        self.edit_vehicle_action.setToolTip(
            "Create or edit vehicle parameters & COTS propulsion hardware"
        )
        self.edit_vehicle_action.triggered.connect(self.edit_vehicle_file)
        file_menu.addAction(self.edit_vehicle_action)
        self.no_vehicle_action = QAction("&No vehicle file", self)
        self.no_vehicle_action.setEnabled(self._vehicle_path is not None)
        self.no_vehicle_action.triggered.connect(lambda: self.set_vehicle_file(None))
        file_menu.addAction(self.no_vehicle_action)
        self.mass_action = QAction("&Mass for this log...", self)
        self.mass_action.setEnabled(False)  # until a log has been opened
        self.mass_action.triggered.connect(self._choose_log_mass)
        file_menu.addAction(self.mass_action)

    # ── The vehicle file ─────────────────────────────────────────────────

    @property
    def vehicle_file(self) -> Path | None:
        """The vehicle data file the analysis runs with; None for none."""
        return self._vehicle_path

    def set_vehicle_file(self, path: str | Path | None) -> None:
        """Use a vehicle file (None: none) from now on, remember it, and analyse the open log
        with it."""
        self._vehicle_path = Path(path) if path is not None else None
        QSettings().setValue(_VEHICLE_KEY, str(self._vehicle_path or ""))
        self.no_vehicle_action.setEnabled(self._vehicle_path is not None)
        if self._log_path is not None:
            self.open_log(self._log_path)

    def _choose_vehicle(self) -> None:
        start = str(self._vehicle_path.parent) if self._vehicle_path is not None else ""
        name, _ = QFileDialog.getOpenFileName(
            self, "Choose a vehicle file", start, "Vehicle files (*.yaml *.yml);;All files (*)"
        )
        if name:
            self.set_vehicle_file(name)

    def edit_vehicle_file(self) -> VehicleFileForm:
        """Open the form on the vehicle file in use (a new one when there is none). A file
        saved from it becomes the vehicle file, and the open log is analysed with it."""
        if self.vehicle_form is not None:
            self.vehicle_form.raise_()
            self.vehicle_form.activateWindow()
            return self.vehicle_form
        path = self._vehicle_path if self._vehicle_path and self._vehicle_path.is_file() else None
        form = VehicleFileForm(path, self)
        form.saved.connect(self.set_vehicle_file)  # an edit of the same file: a new cache key
        form.finished.connect(lambda _result: self._forget_vehicle_form(form))
        self.vehicle_form = form
        form.show()
        return form

    def _forget_vehicle_form(self, form: VehicleFileForm) -> None:
        if self.vehicle_form is form:
            self.vehicle_form = None
        form.deleteLater()

    # ── The mass for one log ─────────────────────────────────────────────

    def log_mass(self, path: str | Path | None = None) -> float | None:
        """The take-off mass given for a log (default: the open one); None when not given."""
        path = Path(path) if path is not None else self._log_path
        if path is None:
            return None
        value = QSettings().value(_log_key(path), None)
        try:
            return float(value) if value not in (None, "") else None
        except (TypeError, ValueError):
            return None

    def set_log_mass(self, mass_kg: float | None) -> None:
        """Give the open log its own take-off mass (None: the vehicle file's), remember it for
        that log, and analyse it again."""
        if self._log_path is None:
            return
        if mass_kg is None:
            QSettings().remove(_log_key(self._log_path))
        else:
            QSettings().setValue(_log_key(self._log_path), float(mass_kg))
        self.open_log(self._log_path)

    def _file_mass(self) -> float | None:
        if self._vehicle_path is None:
            return None
        try:
            return load_vehicle_file(self._vehicle_path).mass_kg
        except VehicleFileError:
            return None

    def _choose_log_mass(self) -> None:
        if self._log_path is None:
            return
        dialog = LogMassDialog(self._log_path.name, self.log_mass(), self._file_mass(), self)
        if dialog.exec() == QDialog.DialogCode.Accepted and dialog.mass() != self.log_mass():
            self.set_log_mass(dialog.mass())
