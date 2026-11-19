from __future__ import annotations

import os
import sys

import pytest

from spectra_flight.app import px4_handoff

EXE = "spectra-px4.exe" if sys.platform == "win32" else "spectra-px4"


def fake_exe(folder):
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / EXE
    path.write_bytes(b"")
    path.chmod(0o755)
    return path


@pytest.fixture
def empty_world(monkeypatch, tmp_path):
    """No spectra-px4 on PATH, and a SPECTRA_ROOT without builds."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    monkeypatch.setenv("PATH", str(bin_dir))
    root = tmp_path / "Spectra"
    root.mkdir()
    monkeypatch.setenv("SPECTRA_ROOT", str(root))
    return bin_dir, root


def test_found_on_path(empty_world):
    bin_dir, _root = empty_world
    exe = fake_exe(bin_dir)
    found, looked = px4_handoff.find_spectra_px4()
    assert found is not None and found.samefile(exe)
    assert looked == ["PATH"]


def test_found_under_spectra_root_build_folder(empty_world):
    _bin, root = empty_world
    exe = fake_exe(root / "build-win")
    found, looked = px4_handoff.find_spectra_px4()
    assert found == exe
    assert looked[0] == "PATH"


def test_not_found_lists_where_it_looked(empty_world):
    _bin, root = empty_world
    found, looked = px4_handoff.find_spectra_px4()
    assert found is None
    text = px4_handoff.not_found_text(looked)
    assert "PATH" in text and str(root / "build-win") in text
    exe, enabled, tip = px4_handoff.action_state(None)
    assert exe is None and not enabled and tip == text


def test_action_state_needs_a_log(empty_world):
    bin_dir, _root = empty_world
    fake_exe(bin_dir)
    assert px4_handoff.action_state(None)[1:] == (False, "Open a log first")
    exe, enabled, tip = px4_handoff.action_state(os.path.join("some", "flight.ulg"))
    assert exe is not None and enabled and "flight.ulg" in tip


def test_launch_passes_the_ulog_argument(monkeypatch, tmp_path):
    calls = []
    monkeypatch.setattr(
        px4_handoff, "_start_detached", lambda program, args: calls.append((program, args)) or True
    )
    exe = tmp_path / EXE
    log = tmp_path / "a.ulg"
    assert px4_handoff.open_in_spectra_px4(exe, log) is True
    assert calls == [(str(exe), ["--ulog", str(log)])]
