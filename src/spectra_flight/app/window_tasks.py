"""Background tasks and lazy topic loading for the main window."""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import replace
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from spectra_flight.app.worker import BackgroundTask
from spectra_flight.engine.reader import ensure_topics, load_ulog
from spectra_flight.engine.results import read_results, referenced_topics
from spectra_flight.engine.signals import parse_ref

_LOADING = "Loading signals..."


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



class TasksMixin:
    """Pool-thread tasks and on-demand topic loading; relies on MainWindow's attributes."""

    def _on_analysed(self, generation: int, log_path: Path, json_path: Path) -> None:
        if generation != self._open_generation:
            return
        self.statusBar().showMessage("Loading the log...")
        self._run_task(
            lambda: load_ulog(log_path, topics=_topics_for(json_path)),
            lambda log: self._on_log_loaded(generation, json_path, log),
            lambda text: self._on_failed(generation, text),
        )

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
