"""Background work for the app: the analysis process and short in-process tasks."""

from __future__ import annotations

import json
import sys
from collections.abc import Callable
from pathlib import Path
from typing import Any

from PySide6.QtCore import (
    QObject,
    QProcess,
    QProcessEnvironment,
    QRunnable,
    QStandardPaths,
    QThreadPool,
)
from PySide6.QtCore import Signal as QtSignal

from spectra_flight import __version__
from spectra_flight.engine.results import SCHEMA_VERSION

_CRASHED = "the analysis process ended abnormally"


def default_cache_root() -> Path:
    """The per-user cache folder (needs the application name set for a meaningful path)."""
    location = QStandardPaths.writableLocation(QStandardPaths.StandardLocation.CacheLocation)
    return Path(location)


def cache_dir_for(log_path: Path, cache_root: Path) -> Path:
    """`<cache>/results/<stem>-<size>-<mtime_ns>/`; changes when the log file changes."""
    stat = log_path.stat()
    return Path(cache_root) / "results" / f"{log_path.stem}-{stat.st_size}-{stat.st_mtime_ns}"


def cached_results(directory: Path, stem: str) -> Path | None:
    """The results file in `directory` when it is of the current schema and engine version."""
    path = directory / f"{stem}.results.json"
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    if data.get("schema_version") != SCHEMA_VERSION or data.get("engine_version") != __version__:
        return None
    derived = data.get("derived_file")
    if derived and not (directory / derived).is_file():
        return None
    return path


class AnalysisWorker(QObject):
    """Runs `spectra_flight.cli analyze` in a separate process and reports back with signals.

    `finished(Path)` carries the results file; exit code 1 (a finding failed) is still a
    finished analysis. `failed(str)` carries the error text. After `cancel()` neither fires.
    """

    progress = QtSignal(str, float)
    finished = QtSignal(object)
    failed = QtSignal(str)

    def __init__(self, cache_root: Path | None = None, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._cache_root = Path(cache_root) if cache_root is not None else default_cache_root()
        self._process: QProcess | None = None
        self._out = b""
        self._err = b""
        self._done_path: Path | None = None
        self._settled = False

    def start(self, log_path: str | Path) -> None:
        """Analyse `log_path`, or reuse the cached results; connect the signals first."""
        log_path = Path(log_path)
        self._settled = False
        self._done_path = None
        self._out = self._err = b""
        try:
            directory = cache_dir_for(log_path, self._cache_root)
        except OSError as exc:
            self._fail(f"cannot read the log file {log_path}: {exc}")
            return
        cached = cached_results(directory, log_path.stem)
        if cached is not None:
            self._settled = True
            self.finished.emit(cached)
            return
        process = QProcess(self)
        env = QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONUTF8", "1")  # one encoding for the error text we decode
        process.setProcessEnvironment(env)
        process.readyReadStandardOutput.connect(self._read_stdout)
        process.readyReadStandardError.connect(self._read_stderr)
        process.finished.connect(self._on_process_finished)
        process.errorOccurred.connect(self._on_error)
        self._process = process
        process.start(
            sys.executable,
            [
                "-m",
                "spectra_flight.cli",
                "analyze",
                str(log_path),
                "--out",
                str(directory),
                "--progress-json",
            ],
        )

    def cancel(self) -> None:
        """Stop the analysis; no signal follows."""
        self._settled = True
        process, self._process = self._process, None
        if process is not None:
            process.blockSignals(True)
            if process.state() != QProcess.ProcessState.NotRunning:
                process.kill()
                process.waitForFinished(2000)
            process.deleteLater()

    def is_running(self) -> bool:
        return self._process is not None and not self._settled

    # ── Process callbacks ────────────────────────────────────────────────

    def _read_stdout(self) -> None:
        assert self._process is not None
        self._out += bytes(self._process.readAllStandardOutput().data())
        *lines, self._out = self._out.split(b"\n")
        for line in lines:
            self._handle_line(line)

    def _read_stderr(self) -> None:
        assert self._process is not None
        self._err += bytes(self._process.readAllStandardError().data())

    def _handle_line(self, line: bytes) -> None:
        try:
            message = json.loads(line.decode("utf-8", errors="replace"))
        except ValueError:
            return
        if not isinstance(message, dict):
            return
        if "done" in message:
            self._done_path = Path(message["done"])
        elif "stage" in message and not self._settled:
            self.progress.emit(str(message["stage"]), float(message.get("fraction", 0.0)))

    def _on_process_finished(self, code: int, status: QProcess.ExitStatus) -> None:
        if self._settled:
            return
        self._read_stdout()
        self._read_stderr()
        if self._out.strip():
            self._handle_line(self._out)
        stderr = self._err.decode("utf-8", errors="replace").strip()
        if status != QProcess.ExitStatus.NormalExit:
            self._fail(f"{_CRASHED}\n{stderr}".strip())
        elif code in (0, 1) and self._done_path is not None:
            self._settled = True
            self.finished.emit(self._done_path)
        else:
            self._fail(f"{stderr or 'the analysis process reported no result'}\n(exit code {code})")

    def _on_error(self, error: QProcess.ProcessError) -> None:
        if error == QProcess.ProcessError.FailedToStart and not self._settled:
            self._fail(f"could not start the analysis process ({sys.executable})")

    def _fail(self, text: str) -> None:
        self._settled = True
        self.failed.emit(text)


class _TaskSignals(QObject):
    done = QtSignal(object, object)  # tag, result
    failed = QtSignal(object, str)  # tag, error text


class BackgroundTask(QRunnable):
    """Runs `fn()` on the global thread pool and reports on the GUI thread.

    The result goes back as a queued signal so the receiver resolves it on its own thread.
    Create the task on the GUI thread and keep a reference until a signal fires.
    """

    def __init__(self, fn: Callable[[], Any], tag: object = None) -> None:
        super().__init__()
        self.setAutoDelete(False)
        self._fn = fn
        self._tag = tag
        self.signals = _TaskSignals()

    def run(self) -> None:
        try:
            result = self._fn()
        except Exception as exc:  # reported to the GUI, never lost on a pool thread
            self.signals.failed.emit(self._tag, f"{type(exc).__name__}: {exc}")
        else:
            self.signals.done.emit(self._tag, result)

    def start(self) -> None:
        QThreadPool.globalInstance().start(self)
