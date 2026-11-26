"""The model file for MainWindow: the open log is scored against it (the validation job).

The model file is chosen once and remembered, like the vehicle file. Choosing or clearing it
analyses the open log again; the results are cached per model file. A file the analysis
refuses (unreadable, or of another vehicle type) is reported by the window's usual failure
path and stays chosen, so "No model file" is one click away.
"""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QSettings
from PySide6.QtGui import QAction
from PySide6.QtWidgets import QFileDialog, QMenu

_MODEL_KEY = "model_file"  # QSettings: the chosen model file, "" for none


class ModelMixin:
    """The model file for MainWindow; relies on `_log_path` and `open_log`."""

    def _init_model(self) -> None:
        stored = QSettings().value(_MODEL_KEY, "", str)
        self._model_path: Path | None = Path(stored) if stored else None

    def _build_model_menu(self, file_menu: QMenu) -> None:
        self.model_action = QAction("Mo&del file...", self)
        self.model_action.triggered.connect(self._choose_model)
        file_menu.addAction(self.model_action)
        self.no_model_action = QAction("No mode&l file", self)
        self.no_model_action.setEnabled(self._model_path is not None)
        self.no_model_action.triggered.connect(lambda: self.set_model_file(None))
        file_menu.addAction(self.no_model_action)

    @property
    def model_file(self) -> Path | None:
        """The model file the open log is scored against; None for none."""
        return self._model_path

    def set_model_file(self, path: str | Path | None) -> None:
        """Use a model file (None: none) from now on, remember it, and analyse the open log
        with it."""
        self._model_path = Path(path) if path is not None else None
        QSettings().setValue(_MODEL_KEY, str(self._model_path or ""))
        self.no_model_action.setEnabled(self._model_path is not None)
        if self._log_path is not None:
            self.open_log(self._log_path)

    def _choose_model(self) -> None:
        start = str(self._model_path.parent) if self._model_path is not None else ""
        name, _ = QFileDialog.getOpenFileName(
            self, "Choose a model file", start, "Model files (*.yaml *.yml);;All files (*)"
        )
        if name:
            self.set_model_file(name)
