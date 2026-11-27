from __future__ import annotations

import importlib.util

import pytest

from spectra_flight.app import spectra_loader


def test_missing_spectra_lists_every_place_and_how_to_fix(monkeypatch, tmp_path):
    monkeypatch.setattr(importlib.util, "find_spec", lambda name: None)
    monkeypatch.setenv("SPECTRA_ROOT", str(tmp_path / "nowhere"))
    monkeypatch.delenv("SPECTRA_EMBED_LIB", raising=False)
    with pytest.raises(spectra_loader.SpectraNotFound) as err:
        spectra_loader.load_spectra()
    message = str(err.value)
    assert "spectra-flight[app]" in message
    assert "SPECTRA_ROOT" in message
    assert str(tmp_path / "nowhere") in message
    assert "importable 'spectra'" in message


def test_spectra_not_found_is_a_runtime_error():
    assert issubclass(spectra_loader.SpectraNotFound, RuntimeError)
