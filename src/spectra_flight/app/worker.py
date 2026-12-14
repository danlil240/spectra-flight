"""Background work for the app: the analysis process and short in-process tasks."""

from __future__ import annotations

import functools
import hashlib
import json
import os
import shutil
import sys
import tempfile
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
    QTimer,
)
from PySide6.QtCore import Signal as QtSignal

from spectra_flight import __version__
from spectra_flight.engine.results import SCHEMA_VERSION

_CRASHED = "the analysis process ended abnormally"
_dying: set[QProcess] = set()  # killed processes, kept alive until they have ended
_active_tasks: set[BackgroundTask] = set()  # running tasks, kept alive independent of any window

Command = Callable[[Path, Path], tuple[str, list[str]]]


def cli_command(
    log_path: Path,
    out_dir: Path,
    checks: Path | None = None,
    vehicle: Path | None = None,
    mass_kg: float | None = None,
    model: Path | None = None,
    fast_fit: bool = False,
) -> tuple[str, list[str]]:
    """The real analysis command: the spectra-flight CLI in this interpreter, with the check
    file when one is given (the built-in checks otherwise), the vehicle data file, the
    take-off mass for this log and the model file to score the log against when they are
    given; `fast_fit`: the quicker, coarser model fit."""
    args = ["-m", "spectra_flight.cli", "analyze", str(log_path)]
    if checks is not None:
        args += ["--checks", str(checks)]
    if vehicle is not None:
        args += ["--vehicle", str(vehicle)]
    if mass_kg is not None:
        args += ["--mass-kg", repr(float(mass_kg))]  # repr: the exact float, no rounding
    if model is not None:
        args += ["--model", str(model)]
    if fast_fit:
        args += ["--fit", "fast"]
    return sys.executable, [*args, "--out", str(out_dir), "--progress-json"]


def default_cache_root() -> Path:
    """The per-user cache folder (needs the application name set for a meaningful path)."""
    location = QStandardPaths.writableLocation(QStandardPaths.StandardLocation.CacheLocation)
    return Path(location)


@functools.cache
def engine_fingerprint() -> str:
    """Identifies the engine sources while the version string says "dev", else "".

    A development version number never changes, so a fix to the engine would otherwise keep
    serving results from before it. The fingerprint hashes the relative path, size and mtime of
    every `*.py` and `*.yaml` (the built-in checks) under `spectra_flight/engine` and of
    `cli.py`; computed once per process.
    """
    if "dev" not in __version__:
        return ""
    root = Path(__file__).resolve().parents[1]
    engine = root / "engine"
    sources = sorted([*engine.rglob("*.py"), *engine.rglob("*.yaml"), root / "cli.py"])
    digest = hashlib.sha256()
    for path in sources:
        try:
            stat = path.stat()
        except OSError:
            continue
        rel = path.relative_to(root).as_posix()
        digest.update(f"{rel}:{stat.st_size}:{stat.st_mtime_ns};".encode())
    return digest.hexdigest()[:12]


def _file_digest(path: Path, kind: str) -> str:
    """Names a small file by its path and content; `kind` keeps two roles of one path apart.
    Content, not size and mtime: an edit to the same size within the file system's time tick
    (about 15 ms on Windows) must still be a new analysis. A file that cannot be read still
    gets a name, so the analysis runs and reports it."""
    try:
        state = hashlib.sha256(path.read_bytes()).hexdigest()
    except OSError:
        state = "unreadable"
    return hashlib.sha256(f"{kind}:{path.resolve()}:{state}".encode()).hexdigest()[:12]


def cache_dir_for(
    log_path: Path,
    cache_root: Path,
    checks: Path | None = None,
    vehicle: Path | None = None,
    mass_kg: float | None = None,
    model: Path | None = None,
    fast_fit: bool = False,
) -> Path:
    """`<cache>/results/<stem>-<size>-<mtime_ns>[-<engine fingerprint>]` and then
    `[-c…][-v…][-m…][-d…][-fast]/`.

    Changes when the log file changes, (development versions only) when the engine does,
    with the check file, the vehicle data file and the model file (each by path and
    content), with the take-off mass given for this log and with the fast model fit.
    """
    stat = log_path.stat()
    name = f"{log_path.stem}-{stat.st_size}-{stat.st_mtime_ns}"
    fingerprint = engine_fingerprint()
    if fingerprint:
        name += f"-{fingerprint}"
    if checks is not None:
        name += f"-c{_file_digest(checks, 'checks')}"
    if vehicle is not None:
        name += f"-v{_file_digest(vehicle, 'vehicle')}"
    if mass_kg is not None:
        name += f"-m{hashlib.sha256(repr(float(mass_kg)).encode()).hexdigest()[:8]}"
    if model is not None:
        name += f"-d{_file_digest(model, 'model')}"
    if fast_fit:
        name += "-fast"
    return Path(cache_root) / "results" / name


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

    def __init__(
        self,
        cache_root: Path | None = None,
        parent: QObject | None = None,
        command: Command | None = None,
        checks: Path | None = None,
        vehicle: Path | None = None,
        mass_kg: float | None = None,
        model: Path | None = None,
        fast_fit: bool = False,
    ) -> None:
        """`command(log, out_dir)` gives (program, arguments); default runs the real CLI,
        with `checks` as its check file (None: the built-in checks), `vehicle` as its vehicle
        data file, `mass_kg` as the take-off mass for this log (None: not given) and `model`
        as the model file to score the log against (None: none); `fast_fit` the quicker,
        coarser model fit."""
        super().__init__(parent)
        self._checks = Path(checks) if checks is not None else None
        self._vehicle = Path(vehicle) if vehicle is not None else None
        self._mass_kg = mass_kg
        self._model = Path(model) if model is not None else None
        self._fast_fit = fast_fit
        self._command = command or (
            lambda log, out: cli_command(
                log, out, self._checks, self._vehicle, self._mass_kg, self._model, self._fast_fit
            )
        )
        self._directory: Path | None = None
        self._tmp: Path | None = None
        self._cache_root = Path(cache_root) if cache_root is not None else default_cache_root()
        self._process: QProcess | None = None
        self._out = b""
        self._err = b""
        self._done_path: Path | None = None
        self._settled = False

    def start(self, log_path: str | Path, use_cache: bool = True) -> None:
        """Analyse `log_path`, or reuse the cached results; connect the signals first.

        `use_cache=False` always runs the analysis (and replaces the cached results).
        """
        log_path = Path(log_path)
        self._settled = False
        self._done_path = None
        self._out = self._err = b""
        try:
            directory = cache_dir_for(
                log_path, self._cache_root, self._checks, self._vehicle, self._mass_kg,
                self._model, self._fast_fit,
            )
        except OSError as exc:
            self._fail(f"cannot read the log file {log_path}: {exc}")
            return
        cached = cached_results(directory, log_path.stem) if use_cache else None
        if cached is not None:
            self._settled = True
            self.finished.emit(cached)
            return
        self._directory = directory
        self._tmp = None
        try:
            # A folder of its own per run: a cancelled run's process may still hold files in
            # its folder for a moment after the kill, and must never meet this one.
            directory.parent.mkdir(parents=True, exist_ok=True)
            tmp = tempfile.mkdtemp(prefix=directory.name + ".tmp-", dir=directory.parent)
            self._tmp = Path(tmp)
        except OSError as exc:
            self._fail(f"cannot create the results folder in {directory.parent}: {exc}")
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
        program, args = self._command(log_path, self._tmp)
        process.start(program, args)

    def cancel(self) -> None:
        """Stop the analysis without waiting; no signal follows."""
        self._settled = True
        process, self._process = self._process, None
        if process is not None:
            for signal in (
                process.readyReadStandardOutput,
                process.readyReadStandardError,
                process.finished,
                process.errorOccurred,
            ):
                signal.disconnect()
            if process.state() == QProcess.ProcessState.NotRunning:
                process.deleteLater()
            else:
                process.setParent(None)  # outlives this worker until it is really gone
                _dying.add(process)

                def reap(*_args, p=process, tmp=self._tmp) -> None:
                    _dying.discard(p)
                    p.deleteLater()
                    if tmp is not None:  # it may have held files the first removal could not
                        shutil.rmtree(tmp, ignore_errors=True)

                process.finished.connect(reap)
                process.kill()
        self._discard_tmp()

    def _discard_tmp(self) -> None:
        if self._tmp is not None:
            shutil.rmtree(self._tmp, ignore_errors=True)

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
        """One stdout line; anything that is not a well-formed message is ignored."""
        try:
            message = json.loads(line.decode("utf-8", errors="replace"))
            if not isinstance(message, dict):
                return
            if "done" in message:
                self._done_path = Path(message["done"])
            elif "stage" in message and not self._settled:
                fraction = float(message.get("fraction", 0.0))
                self.progress.emit(str(message["stage"]), fraction)
        except (ValueError, TypeError, OSError):
            return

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
            self._publish()
        else:
            self._fail(f"{stderr or 'the analysis process reported no result'}\n(exit code {code})")

    def _publish(self) -> None:
        """Move the finished run into its cache folder and report the results file."""
        done = self._done_path
        assert done is not None and self._tmp is not None and self._directory is not None
        try:
            if done.parent == self._tmp:  # the CLI wrote into our temporary folder
                shutil.rmtree(self._directory, ignore_errors=True)
                os.replace(self._tmp, self._directory)
                done = self._directory / done.name
        except OSError as exc:
            self._fail(f"could not store the results: {exc}")
            return
        if not done.is_file():
            self._fail(f"the analysis reported a results file that does not exist: {done}")
            return
        self._settled = True
        self.finished.emit(done)

    def _on_error(self, error: QProcess.ProcessError) -> None:
        if error == QProcess.ProcessError.FailedToStart and not self._settled:
            self._fail(f"could not start the analysis process ({sys.executable})")

    def _fail(self, text: str) -> None:
        self._settled = True
        self._discard_tmp()
        self.failed.emit(text)


class _TaskSignals(QObject):
    done = QtSignal(object, object)  # tag, result
    failed = QtSignal(object, str)  # tag, error text

    def __init__(self, owner: BackgroundTask) -> None:
        super().__init__()
        self._owner = owner

    def release(self, *_args) -> None:
        """Runs on the GUI thread once the result was delivered: let go of the task."""
        QTimer.singleShot(0, lambda: _active_tasks.discard(self._owner))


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
        self.signals = _TaskSignals(self)

    def run(self) -> None:
        try:
            result = self._fn()
        except Exception as exc:  # reported to the GUI, never lost on a pool thread
            self.signals.failed.emit(self._tag, f"{type(exc).__name__}: {exc}")
        else:
            self.signals.done.emit(self._tag, result)

    def start(self) -> None:
        _active_tasks.add(self)  # the pool thread must never run a freed wrapper
        self.signals.done.connect(self.signals.release)
        self.signals.failed.connect(self.signals.release)
        QThreadPool.globalInstance().start(self)
