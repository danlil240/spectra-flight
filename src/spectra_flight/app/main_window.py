"""MainWindow: KPI flight header, findings panel, Spectra plots, welcome canvas, and docks."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

from PySide6.QtCore import QSettings, Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import (
    QAction,
    QDragEnterEvent,
    QDragLeaveEvent,
    QDropEvent,
    QIcon,
    QKeySequence,
)
from PySide6.QtWidgets import (
    QApplication,
    QFileDialog,
    QLabel,
    QMainWindow,
    QMenu,
    QProgressBar,
    QSplitter,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from spectra_flight.app import icons, theme
from spectra_flight.app.findings_panel import FindingsPanel
from spectra_flight.app.header_bar import FindingBanner, FlightHeaderBar
from spectra_flight.app.plot_panel import PlotView
from spectra_flight.app.welcome_view import WelcomeView, record_recent_log
from spectra_flight.app.window_docks import DocksMixin
from spectra_flight.app.window_help import HelpMixin
from spectra_flight.app.window_model import ModelMixin
from spectra_flight.app.window_tasks import TasksMixin
from spectra_flight.app.window_tools import ToolsMixin
from spectra_flight.app.window_vehicle import VehicleMixin, vehicle_status
from spectra_flight.app.worker import AnalysisWorker
from spectra_flight.engine.results import (
    Finding,
    PlotPanel,
    PlotSpec,
    Results,
    read_derived,
    read_results,
)
from spectra_flight.engine.signals import FlightLog, Signal, parse_ref

_CHECKS_KEY = "checks_file"  # QSettings: the chosen check file, "" for the built-in checks
_FAST_FIT_KEY = "fast_model_fit"  # QSettings: the quicker, coarser model fit
_HINT = "Open a PX4 log with File > Open (Ctrl+O), or drop a .ulg file here."


class MainWindow(
    DocksMixin, HelpMixin, TasksMixin, VehicleMixin, ModelMixin, ToolsMixin, QMainWindow
):
    """Open a log, list its findings, show a finding's plots at its time window.

    Attributes for the docks and tools built on top of this window: `plot_view`,
    `findings_panel`, `results` and `log` (None until a log is loaded). `results_loaded`
    fires after the results of a log are shown; `plot_shown` after a plot is drawn.
    """

    results_loaded = QtSignal(object)  # Results
    plot_shown = QtSignal(object)  # PlotSpec

    def __init__(self, cache_root: Path | None = None, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        theme.apply_theme()
        self.setWindowIcon(QIcon(icons.brand_pixmap(64)))

        self._cache_root = Path(cache_root) if cache_root is not None else None
        self.results: Results | None = None
        self.log: FlightLog | None = None
        self._derived: dict[str, Signal] = {}
        self._worker: AnalysisWorker | None = None
        self._log_path: Path | None = None
        self._active_finding: Finding | None = None
        stored = QSettings().value(_CHECKS_KEY, "", str)
        self._checks_path: Path | None = Path(stored) if stored else None
        self._init_vehicle()
        self._init_model()
        self._init_tools()
        self._tasks: dict[int, tuple] = {}  # tag -> (task, on_done, on_failed, on_finish)
        self._task_counter = 0
        self._open_generation = 0
        self._plot_request = 0
        self._busy_count = 0
        self._closed = False

        self.flight_header = FlightHeaderBar()
        self.findings_panel = FindingsPanel()
        self.finding_banner = FindingBanner()
        self.plot_view = PlotView(self.resolve_signal)
        self.welcome_view = WelcomeView()

        self._message = QLabel(_HINT)
        self._message.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._message.setWordWrap(True)
        self._message.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self._message.setStyleSheet(
            f"background-color: {theme.BG_APP}; color: {theme.TEXT_SECONDARY}; "
            "font-size: 14px; padding: 32px;"
        )

        self._center = QStackedWidget()
        self._center.addWidget(self.plot_view)
        self._center.addWidget(self._message)
        self._center.addWidget(self.welcome_view)
        self._center.setCurrentWidget(self.welcome_view)

        right_pane = QWidget()
        right_lay = QVBoxLayout(right_pane)
        right_lay.setContentsMargins(0, 0, 0, 0)
        right_lay.setSpacing(0)
        right_lay.addWidget(self.finding_banner)
        right_lay.addWidget(self._center, 1)

        self.splitter = QSplitter(Qt.Orientation.Horizontal)
        self.splitter.addWidget(self.findings_panel)
        self.splitter.addWidget(right_pane)
        self.splitter.setStretchFactor(1, 1)
        self.splitter.setSizes([500, 940])

        central_root = QWidget()
        central_lay = QVBoxLayout(central_root)
        central_lay.setContentsMargins(0, 0, 0, 0)
        central_lay.setSpacing(0)
        central_lay.addWidget(self.flight_header)
        central_lay.addWidget(self.splitter, 1)
        self.setCentralWidget(central_root)

        self._progress = QProgressBar()
        self._progress.setRange(0, 100)
        self._progress.setMaximumWidth(220)
        self._progress.hide()
        self.statusBar().addPermanentWidget(self._progress)

        self._build_menus()
        self._build_docks()
        self._build_tool_actions(self.tools_menu, self.tools_toolbar)
        self._build_help_menu()
        self._style_toolbar()
        self._wire_docks()

        self.findings_panel.finding_selected.connect(self.show_finding)
        self.flight_header.checks_clicked.connect(self._show_checks_menu)
        self.flight_header.vehicle_clicked.connect(self._show_vehicle_menu)
        self.flight_header.model_clicked.connect(self._show_model_menu)
        self.finding_banner.fit_whole_flight.connect(self.plot_view.fit_all)
        self.finding_banner.zoom_to_finding.connect(self._zoom_to_active_finding)
        self.welcome_view.open_requested.connect(self._choose_log)
        self.welcome_view.log_selected.connect(self.open_log)
        self.welcome_view.diff_requested.connect(self.open_diff_dialog)
        self.welcome_view.identify_requested.connect(self.open_identify_model_dialog)
        self.welcome_view.vehicle_requested.connect(self.edit_vehicle_file)
        self.welcome_view.guide_requested.connect(self.open_quick_guide_dialog)

        self.setAcceptDrops(True)
        self.setWindowTitle("spectra-flight")
        self.resize(1440, 880)

    def _build_menus(self) -> None:
        """All menus in one place; later features add their entries here."""
        file_menu = self.menuBar().addMenu("&File")
        self.open_action = QAction(icons.icon("open", theme.TEXT_ON_ACCENT, 16), "&Open...", self)
        self.open_action.setIconText("Open Log")
        self.open_action.setShortcut(QKeySequence.StandardKey.Open)
        self.open_action.triggered.connect(self._choose_log)
        file_menu.addAction(self.open_action)
        self.reanalyse_action = QAction(
            icons.icon("refresh", theme.TEXT_SECONDARY, 16), "&Re-analyse", self
        )
        self.reanalyse_action.setShortcut(QKeySequence("F5"))
        self.reanalyse_action.setEnabled(False)  # until a log has been opened
        self.reanalyse_action.triggered.connect(self.reanalyse)
        file_menu.addAction(self.reanalyse_action)
        file_menu.addSeparator()
        self._build_report_action(file_menu)
        file_menu.addSeparator()
        self.checks_action = QAction("&Checks file...", self)
        self.checks_action.triggered.connect(self._choose_checks)
        file_menu.addAction(self.checks_action)
        self.default_checks_action = QAction("Use &default checks", self)
        self.default_checks_action.setEnabled(self._checks_path is not None)
        self.default_checks_action.triggered.connect(lambda: self.set_checks_file(None))
        file_menu.addAction(self.default_checks_action)
        file_menu.addSeparator()
        self._build_vehicle_menu(file_menu)
        self._build_model_menu(file_menu)
        self.fast_fit_action = QAction("&Fast model fit (less accurate)", self)
        self.fast_fit_action.setCheckable(True)
        self.fast_fit_action.setChecked(QSettings().value(_FAST_FIT_KEY, False, bool))
        self.fast_fit_action.toggled.connect(self._set_fast_fit)
        file_menu.addAction(self.fast_fit_action)
        file_menu.addSeparator()
        quit_action = QAction("&Quit", self)
        quit_action.setShortcut(QKeySequence.StandardKey.Quit)
        quit_action.triggered.connect(self.close)
        file_menu.addAction(quit_action)

        self.view_menu = self.menuBar().addMenu("&View")
        self.whole_flight_action = QAction(
            icons.icon("fit", theme.TEXT_SECONDARY, 16), "&Whole flight", self
        )
        # Ctrl+Home, not plain Home: Home must keep moving to the first row in the findings tree.
        self.whole_flight_action.setShortcut(QKeySequence("Ctrl+Home"))
        self.whole_flight_action.triggered.connect(self.plot_view.fit_all)
        self.view_menu.addAction(self.whole_flight_action)

    # ── Header chip quick-action menus ───────────────────────────────────

    def _build_checks_chip_menu(self) -> QMenu:
        menu = QMenu(self)
        choose = menu.addAction("Choose checks file...")
        choose.triggered.connect(self._choose_checks)
        reset = menu.addAction("Use built-in defaults")
        reset.setEnabled(self._checks_path is not None)
        reset.triggered.connect(lambda: self.set_checks_file(None))
        return menu

    def _build_vehicle_chip_menu(self) -> QMenu:
        menu = QMenu(self)
        edit = menu.addAction("Edit / Create vehicle & propulsion...")
        edit.triggered.connect(self.edit_vehicle_file)
        choose = menu.addAction("Choose vehicle file...")
        choose.triggered.connect(self._choose_vehicle)
        mass = menu.addAction("Set take-off mass for this log...")
        mass.setEnabled(self._log_path is not None)
        mass.triggered.connect(self._choose_log_mass)
        menu.addSeparator()
        clear = menu.addAction("Clear vehicle file")
        clear.setEnabled(self._vehicle_path is not None)
        clear.triggered.connect(lambda: self.set_vehicle_file(None))
        return menu

    def _build_model_chip_menu(self) -> QMenu:
        menu = QMenu(self)
        choose = menu.addAction("Choose model file...")
        choose.triggered.connect(self._choose_model)
        identify = menu.addAction("Identify vehicle model...")
        identify.triggered.connect(self.open_identify_model_dialog)
        clear = menu.addAction("Clear model file")
        clear.setEnabled(self._model_path is not None)
        clear.triggered.connect(lambda: self.set_model_file(None))
        return menu

    def _popup_under_chip(self, chip: QWidget, menu: QMenu) -> None:
        menu.popup(chip.mapToGlobal(chip.rect().bottomLeft()))

    def _show_checks_menu(self) -> None:
        self._popup_under_chip(self.flight_header._checks_chip, self._build_checks_chip_menu())

    def _show_vehicle_menu(self) -> None:
        self._popup_under_chip(self.flight_header._vehicle_chip, self._build_vehicle_chip_menu())

    def _show_model_menu(self) -> None:
        self._popup_under_chip(self.flight_header._model_chip, self._build_model_chip_menu())

    # ── Opening a log ────────────────────────────────────────────────────

    def _choose_log(self) -> None:
        name, _ = QFileDialog.getOpenFileName(
            self, "Open PX4 log", "", "PX4 logs (*.ulg);;All files (*)"
        )
        if name:
            self.open_log(name)

    def _choose_checks(self) -> None:
        start = str(self._checks_path.parent) if self._checks_path is not None else ""
        name, _ = QFileDialog.getOpenFileName(
            self, "Choose a checks file", start, "Check files (*.yaml *.yml);;All files (*)"
        )
        if name:
            self.set_checks_file(name)

    @property
    def checks_file(self) -> Path | None:
        """The check file the analysis runs with; None for the built-in checks."""
        return self._checks_path

    def set_checks_file(self, path: str | Path | None) -> None:
        """Use a check file (None: the built-in checks) from now on, remember it, and analyse
        the open log with it. Results are cached per check file, so going back is quick."""
        self._checks_path = Path(path) if path is not None else None
        QSettings().setValue(_CHECKS_KEY, str(self._checks_path or ""))
        self.default_checks_action.setEnabled(self._checks_path is not None)
        if self._log_path is not None:
            self.open_log(self._log_path)

    def _set_fast_fit(self, fast: bool) -> None:
        """Fit the vehicle model quickly or accurately from now on, remember it, and analyse the
        open log that way. Each has its own cached results, so going back is quick."""
        QSettings().setValue(_FAST_FIT_KEY, fast)
        if self._log_path is not None:
            self.open_log(self._log_path)

    def reanalyse(self) -> None:
        """Analyse the open log again, ignoring its cached results."""
        if self._log_path is not None:
            self.open_log(self._log_path, use_cache=False)

    def open_log(self, path: str | Path, use_cache: bool = True) -> None:
        """Analyse a log in the background (or reuse its cached results), then show it."""
        path = Path(path)
        self._log_path = path
        self.reanalyse_action.setEnabled(True)
        self.mass_action.setEnabled(True)
        self._open_generation += 1
        generation = self._open_generation
        self._stop_worker()
        self.setWindowTitle(f"{path.name} - spectra-flight")
        self._reset_views()
        self._show_message(f"Analysing {path.name}...")
        self.statusBar().showMessage(f"Analysing {path.name}...")
        self._progress.setValue(0)
        self._progress.show()

        worker = AnalysisWorker(
            self._cache_root,
            self,
            checks=self._checks_path,
            vehicle=self._vehicle_path,
            mass_kg=self.log_mass(path),
            model=self._model_path,
            fast_fit=self.fast_fit_action.isChecked(),
        )
        self._worker = worker
        worker.progress.connect(self._on_progress)
        worker.finished.connect(lambda found, g=generation: self._on_analysed(g, path, found))
        worker.failed.connect(lambda text, g=generation: self._on_failed(g, text))
        worker.start(path, use_cache)

    def _stop_worker(self) -> None:
        if self._worker is not None:
            self._worker.cancel()
            self._worker.deleteLater()
            self._worker = None

    def _on_progress(self, stage: str, fraction: float) -> None:
        self._progress.setValue(round(fraction * 100))
        self.statusBar().showMessage(f"Analysing: {stage}")

    def _on_log_loaded(self, generation: int, json_path: Path, log: FlightLog) -> None:
        if generation != self._open_generation:
            return
        try:
            self.load_results(json_path, log)
        except (OSError, ValueError, KeyError) as exc:
            self._on_failed(generation, f"The results file could not be read: {exc}")
            return
        if self._log_path is not None and self._log_path.is_file():
            self.welcome_view.refresh_recent(record_recent_log(self._log_path))

    def _on_failed(self, generation: int, text: str) -> None:
        if generation != self._open_generation:
            return
        self._progress.hide()
        self._reset_views()
        self.statusBar().showMessage("Analysis failed")
        self._show_message(f"The log could not be analysed.\n\n{text}")

    def load_results(self, json_path: str | Path, log: FlightLog) -> None:
        """Show a results file together with the log it was made from (also used by tests)."""
        results = read_results(json_path)
        derived = read_derived(json_path)
        self._plot_request += 1
        self._results_path = Path(json_path)
        self.results, self.log, self._derived = results, log, derived
        self._active_finding = None
        self.plot_view.clear()
        self.finding_banner.clear()
        self.findings_panel.set_results(results)
        self.flight_header.set_results(results, self._log_path)
        self._progress.hide()
        self._update_results_actions()
        name = Path(results.log.get("path") or "").name
        if name:
            self.setWindowTitle(f"{name} - spectra-flight")
        checks = (results.checks or {}).get("file", "")
        with_checks = f", checks: {Path(checks).name}" if checks not in ("", "default") else ""
        self.statusBar().showMessage(
            f"{len(results.findings)} findings{with_checks}{vehicle_status(results)}"
        )
        self._show_message("Select a finding to see its plots.")
        self.results_loaded.emit(results)
        first = self.findings_panel.first_needing_attention()
        if first is not None:
            self.findings_panel.select_finding(first.id)

    def _reset_views(self) -> None:
        self._plot_request += 1
        self._results_path = None
        self._active_finding = None
        self.results, self.log, self._derived = None, None, {}
        self.plot_view.clear()
        self.flight_header.clear()
        self.finding_banner.clear()
        self.findings_panel.clear()
        self.timeline.clear()
        self.signal_browser.set_log(None)
        self._update_px4_action()
        self._update_results_actions()

    def _show_message(self, text: str) -> None:
        self._message.setText(text)
        self._center.setCurrentWidget(self._message)

    # ── Signals and lazy topic loading ───────────────────────────────────

    def resolve_signal(self, ref: str) -> Signal:
        """The resolver for the plot view; never loads (see run_with_topics). KeyError if absent."""
        try:
            kind, _topic, _multi_id, _field = parse_ref(ref)
        except ValueError as exc:
            raise KeyError(ref) from exc
        if kind == "derived":
            return self._derived[ref]
        if self.log is None:
            raise KeyError(ref)
        return self.log.signal(ref)

    # ── Showing a finding ────────────────────────────────────────────────

    def _signals_unit(self, refs: list[str]) -> str:
        """The unit every one of the signals carries, "" when they differ or one is unknown
        (a log field has none; a topic not loaded yet cannot be asked)."""
        units = set()
        for ref in refs:
            try:
                units.add(self.resolve_signal(ref).unit)
            except KeyError:
                units.add("")
        return units.pop() if len(units) == 1 else ""

    def spec_for(self, finding: Finding) -> PlotSpec | None:
        """The finding's plot zoomed to its window, or its signals in one panel; None if neither.
        The one panel is labelled with the signals' own unit, not the finding's: a step
        finding without a curve has the unit "%" over signals in rad/s, m/s or m."""
        assert self.results is not None
        spec = next((p for p in self.results.plots if p.id == finding.plot), None)
        if spec is None and finding.signals:
            unit = self._signals_unit(finding.signals)
            spec = PlotSpec(
                id=f"finding:{finding.id}",
                job=finding.job,
                title=finding.title,
                panels=[PlotPanel(f"[{unit}]" if unit else "", list(finding.signals))],
            )
        if spec is None:
            return None
        return replace(spec, window=finding.window or spec.window)

    def _zoom_to_active_finding(self) -> None:
        finding = self._active_finding
        if finding is None or not finding.window or finding.window[1] <= finding.window[0]:
            return
        t0, t1 = finding.window
        pad = 0.25 * (t1 - t0)
        self.plot_view.set_time_range(t0 - pad, t1 + pad)

    def show_finding(self, finding: Finding) -> None:
        if self.results is None:
            return
        self._active_finding = finding
        self.finding_banner.set_finding(finding)
        spec = self.spec_for(finding)
        if spec is None:
            self.statusBar().showMessage(f"{finding.title}: no plot for this finding")
            return
        self._plot_request += 1
        request = self._plot_request
        refs = [s for panel in spec.panels for s in panel.signals]

        def draw() -> None:
            if request != self._plot_request:
                return  # another finding was selected while the topics loaded
            self._center.setCurrentWidget(self.plot_view)
            self.plot_view.show_plot(spec, highlight=finding.window)
            self.statusBar().showMessage(finding.detail or finding.title)
            self.plot_shown.emit(spec)

        self.run_with_topics(refs, draw)

    # ── Drag and drop, closing ───────────────────────────────────────────

    @staticmethod
    def _dropped_log(event: QDragEnterEvent | QDropEvent) -> Path | None:
        for url in event.mimeData().urls():
            path = Path(url.toLocalFile())
            if url.isLocalFile() and path.suffix.lower() == ".ulg":
                return path
        return None

    def dragEnterEvent(self, event: QDragEnterEvent) -> None:  # noqa: N802
        if self._dropped_log(event) is not None:
            self.welcome_view.set_drag_active(True)
            event.acceptProposedAction()

    def dragLeaveEvent(self, event: QDragLeaveEvent) -> None:  # noqa: N802
        self.welcome_view.set_drag_active(False)
        super().dragLeaveEvent(event)

    def dropEvent(self, event: QDropEvent) -> None:  # noqa: N802
        self.welcome_view.set_drag_active(False)
        path = self._dropped_log(event)
        if path is not None:
            event.acceptProposedAction()
            self.open_log(path)

    def closeEvent(self, event) -> None:  # noqa: ANN001, N802
        self._closed = True  # results of tasks still running are ignored from now on
        self._open_generation += 1
        self._stop_worker()
        if self._busy_count > 0:
            QApplication.restoreOverrideCursor()
            self._busy_count = 0
        super().closeEvent(event)
