"""MainWindow: findings on the left, the plots in the center, progress in the status bar."""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import replace
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtCore import Signal as QtSignal
from PySide6.QtGui import QAction, QDragEnterEvent, QDropEvent, QKeySequence
from PySide6.QtWidgets import (
    QApplication,
    QDockWidget,
    QFileDialog,
    QLabel,
    QMainWindow,
    QProgressBar,
    QSplitter,
    QStackedWidget,
    QToolBar,
    QWidget,
)

from spectra_flight.app import px4_handoff
from spectra_flight.app.findings_panel import FindingsPanel
from spectra_flight.app.plot_panel import PlotView
from spectra_flight.app.signal_browser import SignalBrowser
from spectra_flight.app.timeline import TimelineWidget
from spectra_flight.app.worker import AnalysisWorker, BackgroundTask
from spectra_flight.engine.reader import ensure_topics, load_ulog
from spectra_flight.engine.results import (
    Finding,
    PlotPanel,
    PlotSpec,
    Results,
    read_derived,
    read_results,
    referenced_topics,
)
from spectra_flight.engine.signals import FlightLog, Signal, parse_ref

_LOADING = "Loading signals..."
_HINT = "Open a PX4 log with File > Open (Ctrl+O), or drop a .ulg file here."


def _topics_for(json_path: Path) -> set[str]:
    """The topics the results' findings and plots draw, loaded with the log in one pass.

    Clicking a finding then draws at once instead of parsing the log again (2 to 3 s on a large
    log). The signal browser still loads other topics on demand. An unreadable results file
    preloads nothing; load_results reports it.
    """
    try:
        return referenced_topics(read_results(json_path))
    except (OSError, ValueError):
        return set()


class MainWindow(QMainWindow):
    """Open a log, list its findings, show a finding's plots at its time window.

    Attributes for the docks and tools built on top of this window: `plot_view`,
    `findings_panel`, `results` and `log` (None until a log is loaded). `results_loaded`
    fires after the results of a log are shown; `plot_shown` after a plot is drawn.
    """

    results_loaded = QtSignal(object)  # Results
    plot_shown = QtSignal(object)  # PlotSpec

    def __init__(self, cache_root: Path | None = None, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._cache_root = Path(cache_root) if cache_root is not None else None
        self.results: Results | None = None
        self.log: FlightLog | None = None
        self._derived: dict[str, Signal] = {}
        self._worker: AnalysisWorker | None = None
        self._log_path: Path | None = None
        self._tasks: dict[int, tuple] = {}  # tag -> (task, on_done, on_failed, on_finish)
        self._task_counter = 0
        self._open_generation = 0
        self._plot_request = 0
        self._busy_count = 0
        self._closed = False

        self.findings_panel = FindingsPanel()
        self.plot_view = PlotView(self.resolve_signal)
        self._message = QLabel(_HINT)
        self._message.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._message.setWordWrap(True)
        self._message.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self._center = QStackedWidget()
        self._center.addWidget(self.plot_view)
        self._center.addWidget(self._message)
        self._center.setCurrentWidget(self._message)

        self.splitter = QSplitter(Qt.Orientation.Horizontal)
        self.splitter.addWidget(self.findings_panel)
        self.splitter.addWidget(self._center)
        self.splitter.setStretchFactor(1, 1)
        self.splitter.setSizes([560, 840])
        self.setCentralWidget(self.splitter)

        self._progress = QProgressBar()
        self._progress.setRange(0, 100)
        self._progress.setMaximumWidth(220)
        self._progress.hide()
        self.statusBar().addPermanentWidget(self._progress)

        self._build_menus()
        self._build_docks()
        self._wire_docks()
        self.findings_panel.finding_selected.connect(self.show_finding)
        self.setAcceptDrops(True)
        self.setWindowTitle("spectra-flight")
        self.resize(1280, 800)

    def _build_menus(self) -> None:
        """All menus in one place; later features add their entries here."""
        file_menu = self.menuBar().addMenu("&File")
        self.open_action = QAction("&Open...", self)
        self.open_action.setShortcut(QKeySequence.StandardKey.Open)
        self.open_action.triggered.connect(self._choose_log)
        file_menu.addAction(self.open_action)
        self.reanalyse_action = QAction("&Re-analyse", self)
        self.reanalyse_action.setShortcut(QKeySequence("F5"))
        self.reanalyse_action.setEnabled(False)  # until a log has been opened
        self.reanalyse_action.triggered.connect(self.reanalyse)
        file_menu.addAction(self.reanalyse_action)
        file_menu.addSeparator()
        quit_action = QAction("&Quit", self)
        quit_action.setShortcut(QKeySequence.StandardKey.Quit)
        quit_action.triggered.connect(self.close)
        file_menu.addAction(quit_action)

        view_menu = self.menuBar().addMenu("&View")
        self.whole_flight_action = QAction("&Whole flight", self)
        # Ctrl+Home, not plain Home: Home must keep moving to the first row in the findings tree.
        self.whole_flight_action.setShortcut(QKeySequence("Ctrl+Home"))
        self.whole_flight_action.triggered.connect(self.plot_view.fit_all)
        view_menu.addAction(self.whole_flight_action)

    # ── Opening a log ────────────────────────────────────────────────────

    def _build_docks(self) -> None:
        """Timeline (bottom), signal browser (right), the spectra-px4 action, View toggles."""
        self.timeline = TimelineWidget()
        self.timeline_dock = QDockWidget("Timeline", self)
        self.timeline_dock.setObjectName("timeline_dock")
        self.timeline_dock.setWidget(self.timeline)
        self.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea, self.timeline_dock)
        self.signal_browser = SignalBrowser(self.run_with_topics)
        self.signal_browser_dock = QDockWidget("Signals", self)
        self.signal_browser_dock.setObjectName("signal_browser_dock")
        self.signal_browser_dock.setWidget(self.signal_browser)
        self.addDockWidget(Qt.DockWidgetArea.RightDockWidgetArea, self.signal_browser_dock)
        self.resizeDocks([self.timeline_dock], [250], Qt.Orientation.Vertical)
        self.resizeDocks([self.signal_browser_dock], [300], Qt.Orientation.Horizontal)

        self.px4_action = QAction("Open in spectra-&px4", self)
        self.px4_action.triggered.connect(self._open_in_px4)
        self.menuBar().addMenu("&Tools").addAction(self.px4_action)
        toolbar = QToolBar("Tools", self)
        toolbar.setObjectName("tools_toolbar")
        toolbar.addAction(self.px4_action)
        self.addToolBar(toolbar)
        view_menu = next(a.menu() for a in self.menuBar().actions() if a.text() == "&View")
        view_menu.addSeparator()
        view_menu.addAction(self.timeline_dock.toggleViewAction())
        view_menu.addAction(self.signal_browser_dock.toggleViewAction())
        self._update_px4_action()

    def _wire_docks(self) -> None:
        self.timeline.time_selected.connect(self._centre_on)
        self.timeline.range_selected.connect(self.plot_view.set_time_range)
        self.plot_view.time_range_changed.connect(self.timeline.set_view_range)
        self.signal_browser.signal_activated.connect(self.add_signal)
        self.results_loaded.connect(self._show_in_docks)

    def _show_in_docks(self, results: Results) -> None:
        self.timeline.set_results(results)
        self.signal_browser.set_log(self.log)
        self._update_px4_action()

    def _centre_on(self, t: float) -> None:
        """Centre the plots on `t`, keeping the span they show now."""
        t0, t1 = self.plot_view.time_range()
        half = (t1 - t0) / 2
        self.plot_view.set_time_range(t - half, t + half)

    def add_signal(self, ref: str) -> None:
        """Add a signal to the plot once its topic is in memory (never loads on the GUI thread)."""

        def add() -> None:
            self._center.setCurrentWidget(self.plot_view)
            self.plot_view.add_signal(ref)

        self.run_with_topics([ref], add)

    def _update_px4_action(self) -> None:
        path = self.log.path if self.log is not None else None
        _exe, enabled, tip = px4_handoff.action_state(path)
        self.px4_action.setEnabled(enabled)
        self.px4_action.setToolTip(tip)

    def _open_in_px4(self) -> None:
        path = self.log.path if self.log is not None else None
        exe, enabled, _tip = px4_handoff.action_state(path)
        if enabled and not px4_handoff.open_in_spectra_px4(exe, Path(path)):
            self.statusBar().showMessage(f"Could not start {exe}")

    def _choose_log(self) -> None:
        name, _ = QFileDialog.getOpenFileName(
            self, "Open PX4 log", "", "PX4 logs (*.ulg);;All files (*)"
        )
        if name:
            self.open_log(name)

    def reanalyse(self) -> None:
        """Analyse the open log again, ignoring its cached results."""
        if self._log_path is not None:
            self.open_log(self._log_path, use_cache=False)

    def open_log(self, path: str | Path, use_cache: bool = True) -> None:
        """Analyse a log in the background (or reuse its cached results), then show it."""
        path = Path(path)
        self._log_path = path
        self.reanalyse_action.setEnabled(True)
        self._open_generation += 1
        generation = self._open_generation
        self._stop_worker()
        self.setWindowTitle(f"{path.name} - spectra-flight")
        self._reset_views()
        self.statusBar().showMessage(f"Analysing {path.name}...")
        self._progress.setValue(0)
        self._progress.show()

        worker = AnalysisWorker(self._cache_root, self)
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

    def _on_analysed(self, generation: int, log_path: Path, json_path: Path) -> None:
        if generation != self._open_generation:
            return
        self.statusBar().showMessage("Loading the log...")
        self._run_task(
            lambda: load_ulog(log_path, topics=_topics_for(json_path)),
            lambda log: self._on_log_loaded(generation, json_path, log),
            lambda text: self._on_failed(generation, text),
        )

    def _on_log_loaded(self, generation: int, json_path: Path, log: FlightLog) -> None:
        if generation != self._open_generation:
            return
        try:
            self.load_results(json_path, log)
        except (OSError, ValueError, KeyError) as exc:
            self._on_failed(generation, f"The results file could not be read: {exc}")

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
        self.results, self.log, self._derived = results, log, derived
        self.plot_view.clear()
        self.findings_panel.set_results(results)
        self._progress.hide()
        name = Path(results.log.get("path") or "").name
        if name:
            self.setWindowTitle(f"{name} - spectra-flight")
        self.statusBar().showMessage(f"{len(results.findings)} findings")
        self._show_message("Select a finding to see its plots.")
        self.results_loaded.emit(results)
        first = self.findings_panel.first_needing_attention()
        if first is not None:
            self.findings_panel.select_finding(first.id)

    def _reset_views(self) -> None:
        self._plot_request += 1
        self.results, self.log, self._derived = None, None, {}
        self.plot_view.clear()
        self.findings_panel.clear()
        self.timeline.clear()
        self.signal_browser.set_log(None)
        self._update_px4_action()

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

    def _missing_topics(self, refs: Iterable[str]) -> set[str]:
        """Topics the refs need that the log holds on disk but not yet in memory."""
        if self.log is None:
            return set()
        loaded = {name for name, _ in self.log.topics}
        in_file = {name for name, _ in self.log.logged_topics}
        needed = set()
        for ref in refs:
            try:
                kind, topic, _multi_id, _field = parse_ref(ref)
            except ValueError:
                continue
            if kind == "topic" and topic in in_file and topic not in loaded:
                needed.add(topic)
        return needed

    def run_with_topics(self, refs: Iterable[str], callback: Callable[[], None]) -> None:
        """Call `callback` once the topics behind `refs` are in memory, without blocking the GUI.

        Loading runs on a pool thread into a scratch log; the result is merged into the real
        log here on the GUI thread, so nothing reads `log.topics` while it is being filled.
        The callback is dropped when another log was opened meanwhile.
        """
        log = self.log
        needed = self._missing_topics(refs)
        if log is None or not needed:
            callback()
            return

        def load() -> dict:
            scratch = replace(log, topics={})
            ensure_topics(scratch, needed)
            return scratch.topics

        def merge(topics: dict) -> None:
            for key, data in topics.items():
                log.topics.setdefault(key, data)

        def done(topics: dict) -> None:
            merge(topics)
            if log is self.log:
                callback()

        def failed(text: str) -> None:
            if log is self.log:
                callback()  # the plot then shows "signal not in this log" for what is missing
            self.statusBar().showMessage(f"Could not load signals: {text}")

        def finished() -> None:
            self._busy(-1)
            if self.statusBar().currentMessage() == _LOADING:
                self.statusBar().clearMessage()  # the handlers below may set a message of their own

        self._busy(+1)
        self.statusBar().showMessage(_LOADING)
        self._run_task(load, done, failed, on_finish=finished)

    def _run_task(
        self,
        fn: Callable[[], object],
        on_done: Callable[[object], None],
        on_failed: Callable[[str], None],
        on_finish: Callable[[], None] | None = None,
    ) -> None:
        """Run `fn` on a pool thread; one of the handlers then runs here, on the GUI thread."""
        self._task_counter += 1
        tag = self._task_counter
        task = BackgroundTask(fn, tag)
        self._tasks[tag] = (task, on_done, on_failed, on_finish)
        task.signals.done.connect(self._on_task_done)
        task.signals.failed.connect(self._on_task_failed)
        task.start()

    def _finish_task(self, tag: int) -> tuple[Callable, Callable]:
        _task, on_done, on_failed, on_finish = self._tasks.pop(tag)
        if on_finish is not None and not self._closed:
            on_finish()
        return on_done, on_failed

    def _on_task_done(self, tag: int, result: object) -> None:
        handlers = self._finish_task(tag)
        if not self._closed:
            handlers[0](result)

    def _on_task_failed(self, tag: int, text: str) -> None:
        handlers = self._finish_task(tag)
        if not self._closed:
            handlers[1](text)

    def _busy(self, delta: int) -> None:
        self._busy_count += delta
        if delta > 0 and self._busy_count == 1:
            QApplication.setOverrideCursor(Qt.CursorShape.BusyCursor)
        elif delta < 0 and self._busy_count == 0:
            QApplication.restoreOverrideCursor()

    # ── Showing a finding ────────────────────────────────────────────────

    def spec_for(self, finding: Finding) -> PlotSpec | None:
        """The finding's plot zoomed to its window, or its signals in one panel; None if neither."""
        assert self.results is not None
        spec = next((p for p in self.results.plots if p.id == finding.plot), None)
        if spec is None and finding.signals:
            spec = PlotSpec(
                id=f"finding:{finding.id}",
                job=finding.job,
                title=finding.title,
                panels=[PlotPanel(finding.unit, list(finding.signals))],
            )
        if spec is None:
            return None
        return replace(spec, window=finding.window or spec.window)

    def show_finding(self, finding: Finding) -> None:
        if self.results is None:
            return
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
            event.acceptProposedAction()

    def dropEvent(self, event: QDropEvent) -> None:  # noqa: N802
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
