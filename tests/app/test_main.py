from __future__ import annotations

import pytest
from PySide6.QtWidgets import QMessageBox

from spectra_flight.app import __main__ as entry
from spectra_flight.app.spectra_loader import SpectraNotFound


def test_missing_spectra_shows_the_message_and_exits_3(qtbot, monkeypatch):
    def not_found():
        raise SpectraNotFound("Spectra was not found. Looked at: nowhere")

    shown = []
    monkeypatch.setattr(entry, "load_spectra", not_found)
    monkeypatch.setattr(QMessageBox, "critical", lambda *args: shown.append(args[2]))
    assert entry.main([]) == 3
    assert shown == ["Spectra was not found. Looked at: nowhere"]


@pytest.mark.gui
def test_main_opens_the_given_log_and_runs_the_loop(qtbot, monkeypatch, tmp_path):
    from spectra_flight.app import main_window

    opened = []
    monkeypatch.setattr(main_window.MainWindow, "open_log", lambda self, p: opened.append(p))

    def loop_until_the_window_closes(self=None) -> int:
        # The real loop returns once the window is closed. Returning with it still shown
        # leaves an unreferenced window that the collector can delete during its own paint.
        entry.QApplication.closeAllWindows()
        return 0

    monkeypatch.setattr(entry.QApplication, "exec", loop_until_the_window_closes)
    assert entry.main([str(tmp_path / "a.ulg")]) == 0
    assert opened == [str(tmp_path / "a.ulg")]
