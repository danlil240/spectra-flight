"""Report export, two-log diff, model lifecycle, and replay actions for MainWindow."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtGui import QAction, QKeySequence
from PySide6.QtWidgets import QDialog, QMenu, QToolBar

from spectra_flight.app import icons, theme
from spectra_flight.app.diff_dialog import DiffDialog
from spectra_flight.app.model_dialogs import (
    ModelExportDialog,
    ModelIdentifyDialog,
    ModelValidateDialog,
    PreflightModelDialog,
    StabilityAnalysisDialog,
)
from spectra_flight.app.replay_dialogs import ReplayCompareDialog, ReplayPlanDialog
from spectra_flight.app.report_dialog import ExportReportDialog


class ToolsMixin:
    """Wires HTML report export, two-log diff, model ID/validation/export, and replay tools."""

    def _init_tools(self) -> None:
        self._results_path: Path | None = None
        self._open_dialogs: dict[str, QDialog] = {}

    def _build_report_action(self, file_menu: QMenu) -> None:
        self.export_html_action = QAction(
            icons.icon("report", theme.TEXT_SECONDARY, 16), "Export &HTML report...", self
        )
        self.export_html_action.setIconText("HTML Report")
        self.export_html_action.setShortcut(QKeySequence("Ctrl+E"))
        self.export_html_action.setEnabled(False)  # until results are loaded
        self.export_html_action.triggered.connect(self.open_export_report_dialog)
        file_menu.addAction(self.export_html_action)

    def _build_tool_actions(self, tools_menu: QMenu, toolbar: QToolBar) -> None:
        self.diff_action = QAction(
            icons.icon("diff", theme.TEXT_SECONDARY, 16), "Compare two &flights...", self
        )
        self.diff_action.setIconText("Compare")
        self.diff_action.setShortcut(QKeySequence("Ctrl+D"))
        self.diff_action.setToolTip(
            "Compare two flights: checks, metrics & changed PX4 params (Ctrl+D)"
        )
        self.diff_action.triggered.connect(self.open_diff_dialog)

        self.identify_model_action = QAction(
            icons.icon("model", theme.TEXT_SECONDARY, 16), "&Identify vehicle model...", self
        )
        self.identify_model_action.setIconText("Identify Model")
        self.identify_model_action.setToolTip(
            "Fit physical vehicle dynamics model from one or more PX4 logs"
        )
        self.identify_model_action.triggered.connect(self.open_identify_model_dialog)

        self.validate_model_action = QAction("&Validate model...", self)
        self.validate_model_action.triggered.connect(self.open_validate_model_dialog)

        self.preflight_model_action = QAction("Assemble &pre-flight model...", self)
        self.preflight_model_action.triggered.connect(self.open_preflight_model_dialog)

        self.stability_analysis_action = QAction("Trim && &stability analysis...", self)
        self.stability_analysis_action.triggered.connect(self.open_stability_dialog)

        self.export_model_action = QAction(
            icons.icon("export", theme.TEXT_SECONDARY, 16), "&Export model to simulator...", self
        )
        self.export_model_action.setIconText("Export Model")
        self.export_model_action.setToolTip("Export identified model to Gazebo, PX4 SIH, or MATLAB")
        self.export_model_action.triggered.connect(self.open_export_model_dialog)

        self.replay_plan_action = QAction(
            icons.icon("replay", theme.TEXT_SECONDARY, 16), "Create &replay plan...", self
        )
        self.replay_plan_action.triggered.connect(self.open_replay_plan_dialog)

        self.replay_compare_action = QAction("Compare real vs &simulated replay...", self)
        self.replay_compare_action.triggered.connect(self.open_replay_compare_dialog)

        # Insert before the existing spectra-px4 hand-off action so analysis tools come first.
        anchor = self.px4_action
        tools_menu.insertAction(anchor, self.diff_action)
        tools_menu.insertSeparator(anchor)
        tools_menu.insertAction(anchor, self.identify_model_action)
        tools_menu.insertAction(anchor, self.preflight_model_action)
        tools_menu.insertAction(anchor, self.validate_model_action)
        tools_menu.insertAction(anchor, self.stability_analysis_action)
        tools_menu.insertAction(anchor, self.export_model_action)
        tools_menu.insertSeparator(anchor)
        tools_menu.insertAction(anchor, self.replay_plan_action)
        tools_menu.insertAction(anchor, self.replay_compare_action)
        tools_menu.insertSeparator(anchor)

        # Keep the main toolbar concise with the highest-frequency GUI actions.
        self.open_action.setToolTip("Open a PX4 .ulg flight log (Ctrl+O)")
        self.export_html_action.setToolTip("Export self-contained HTML flight report (Ctrl+E)")
        toolbar.insertAction(anchor, self.open_action)
        toolbar.insertAction(anchor, self.export_html_action)
        toolbar.insertAction(anchor, self.diff_action)
        toolbar.insertSeparator(anchor)
        toolbar.insertAction(anchor, self.edit_vehicle_action)
        toolbar.insertAction(anchor, self.identify_model_action)
        toolbar.insertAction(anchor, self.export_model_action)
        toolbar.insertSeparator(anchor)

    def _update_results_actions(self) -> None:
        self.export_html_action.setEnabled(self.results is not None)

    def _show_tool_dialog(self, key: str, factory) -> QDialog:
        existing = self._open_dialogs.get(key)
        if existing is not None:
            existing.raise_()
            existing.activateWindow()
            return existing
        dialog = factory()
        dialog.finished.connect(lambda _res, k=key, d=dialog: self._forget_tool_dialog(k, d))
        self._open_dialogs[key] = dialog
        dialog.show()
        return dialog

    def _forget_tool_dialog(self, key: str, dialog: QDialog) -> None:
        if self._open_dialogs.get(key) is dialog:
            self._open_dialogs.pop(key, None)
        dialog.deleteLater()

    def open_export_report_dialog(self) -> ExportReportDialog | None:
        if self.results is None and self._results_path is None:
            return None
        dialog = self._show_tool_dialog(
            "report",
            lambda: ExportReportDialog(
                self.results,
                self._derived,
                self.log,
                log_path=self._log_path,
                results_path=self._results_path,
                parent=self,
            ),
        )
        assert isinstance(dialog, ExportReportDialog)
        return dialog

    def open_diff_dialog(self) -> DiffDialog:
        dialog = self._show_tool_dialog(
            "diff",
            lambda: DiffDialog(
                baseline=self._log_path,
                checks_file=self._checks_path,
                vehicle_file=self._vehicle_path,
                mass_kg=self.log_mass(),
                parent=self,
            ),
        )
        assert isinstance(dialog, DiffDialog)
        return dialog

    def open_identify_model_dialog(self) -> ModelIdentifyDialog:
        def make() -> ModelIdentifyDialog:
            dlg = ModelIdentifyDialog(
                initial_log=self._log_path,
                vehicle_file=self._vehicle_path,
                mass_kg=self.log_mass(),
                parent=self,
            )
            dlg.model_written.connect(self.set_model_file)
            return dlg

        dialog = self._show_tool_dialog("identify_model", make)
        assert isinstance(dialog, ModelIdentifyDialog)
        return dialog

    def open_validate_model_dialog(self) -> ModelValidateDialog:
        dialog = self._show_tool_dialog(
            "validate_model",
            lambda: ModelValidateDialog(
                model_file=self._model_path,
                initial_log=self._log_path,
                vehicle_file=self._vehicle_path,
                parent=self,
            ),
        )
        assert isinstance(dialog, ModelValidateDialog)
        return dialog

    def open_export_model_dialog(self) -> ModelExportDialog:
        dialog = self._show_tool_dialog(
            "export_model",
            lambda: ModelExportDialog(model_file=self._model_path, parent=self),
        )
        assert isinstance(dialog, ModelExportDialog)
        return dialog

    def open_preflight_model_dialog(self) -> PreflightModelDialog:
        def make() -> PreflightModelDialog:
            dlg = PreflightModelDialog(
                vehicle_file=self._vehicle_path,
                mass_kg=self.log_mass(),
                parent=self,
            )
            dlg.model_written.connect(self.set_model_file)
            return dlg

        dialog = self._show_tool_dialog("preflight_model", make)
        assert isinstance(dialog, PreflightModelDialog)
        return dialog

    def open_stability_dialog(self) -> StabilityAnalysisDialog:
        dialog = self._show_tool_dialog(
            "stability_analysis",
            lambda: StabilityAnalysisDialog(model_file=self._model_path, parent=self),
        )
        assert isinstance(dialog, StabilityAnalysisDialog)
        return dialog

    def open_replay_plan_dialog(self) -> ReplayPlanDialog:
        dialog = self._show_tool_dialog(
            "replay_plan",
            lambda: ReplayPlanDialog(initial_log=self._log_path, parent=self),
        )
        assert isinstance(dialog, ReplayPlanDialog)
        return dialog

    def open_replay_compare_dialog(self) -> ReplayCompareDialog:
        dialog = self._show_tool_dialog(
            "replay_compare",
            lambda: ReplayCompareDialog(initial_real_log=self._log_path, parent=self),
        )
        assert isinstance(dialog, ReplayCompareDialog)
        return dialog
