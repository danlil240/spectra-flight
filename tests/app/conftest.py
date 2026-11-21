"""App test fixtures. GUI tests need Qt and the Spectra embed library; they skip without it.

The Spectra embed surface renders correctly under QT_QPA_PLATFORM=offscreen on the
development machine (checked: a canvas grabbed offscreen shows axes, grid and line), so the
tests run offscreen and open no windows. Set QT_QPA_PLATFORM yourself to override.
"""

from __future__ import annotations

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest  # noqa: E402

from spectra_flight.app.spectra_loader import SpectraNotFound, load_spectra  # noqa: E402


@pytest.fixture(scope="session")
def spectra_backend():
    try:
        return load_spectra()
    except SpectraNotFound as exc:
        pytest.skip(str(exc))


@pytest.fixture(autouse=True)
def _require_spectra_for_gui(request):
    """Skip tests marked `gui` when Spectra cannot be loaded."""
    if request.node.get_closest_marker("gui"):
        request.getfixturevalue("spectra_backend")


@pytest.fixture(autouse=True)
def _own_settings(tmp_path_factory, monkeypatch):
    """Every test gets empty application settings in a folder of its own, so a check file a
    developer chose in the real app never reaches a test, and no test leaves one behind."""
    from PySide6.QtCore import QSettings

    folder = tmp_path_factory.mktemp("settings")
    QSettings.setDefaultFormat(QSettings.Format.IniFormat)
    QSettings.setPath(QSettings.Format.IniFormat, QSettings.Scope.UserScope, str(folder))
