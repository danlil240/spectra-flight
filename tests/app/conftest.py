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
