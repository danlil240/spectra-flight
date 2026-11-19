"""Find and start spectra-px4, the Spectra application for PX4 logs."""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

from PySide6.QtCore import QProcess

from spectra_flight.app.spectra_loader import spectra_root

PROGRAM = "spectra-px4"
_BUILD_FOLDERS = ("build-win", "build", "build-release")


def _exe_name() -> str:
    return f"{PROGRAM}.exe" if sys.platform == "win32" else PROGRAM


def find_spectra_px4() -> tuple[Path | None, list[str]]:
    """(executable or None, the places that were looked at, in order)."""
    looked = ["PATH"]
    on_path = shutil.which(PROGRAM)
    if on_path:
        return Path(on_path), looked
    root = spectra_root()
    for folder in _BUILD_FOLDERS:
        candidate = root / folder / _exe_name()
        looked.append(str(candidate.parent))
        if candidate.is_file():
            return candidate, looked
    return None, looked


def not_found_text(looked: list[str]) -> str:
    return f"{PROGRAM} was not found. Looked in: " + "; ".join(looked)


def action_state(log_path: Path | None) -> tuple[Path | None, bool, str]:
    """(executable, whether the action is enabled, tooltip) for a window showing `log_path`."""
    exe, looked = find_spectra_px4()
    if exe is None:
        return None, False, not_found_text(looked)
    if log_path is None:
        return exe, False, "Open a log first"
    return exe, True, f"Open {Path(log_path).name} in {exe}"


def _start_detached(program: str, arguments: list[str]) -> bool:
    result = QProcess.startDetached(program, arguments)
    return bool(result[0]) if isinstance(result, tuple) else bool(result)


def open_in_spectra_px4(exe: Path, log_path: Path) -> bool:
    """Start `spectra-px4 --ulog FILE` detached; False when the process could not start."""
    return _start_detached(str(exe), ["--ulog", str(log_path)])
