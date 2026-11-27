"""Find Spectra and import its Qt backend. The only place the app imports Spectra."""

from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path
from types import ModuleType

REPO_ROOT = Path(__file__).resolve().parents[3]


class SpectraNotFound(RuntimeError):
    """Spectra or its embed library could not be located."""


def spectra_root() -> Path:
    """The Spectra source checkout: env SPECTRA_ROOT, else `Spectra` beside this repository."""
    return Path(os.environ.get("SPECTRA_ROOT") or REPO_ROOT.parent / "Spectra")


def _embed_lib_in(root: Path) -> Path:
    if sys.platform == "win32":
        return root / "build-win" / "spectra_embed.dll"
    return root / "build" / "libspectra_embed.so"


def _installed_spectra_has_library() -> tuple[bool, str]:
    """(usable, note) for a `spectra` package that is already importable."""
    try:
        spec = importlib.util.find_spec("spectra")
    except (ImportError, ValueError):
        spec = None
    if spec is None:
        return False, "no importable 'spectra' package on sys.path"
    from importlib import import_module

    try:
        embed = import_module("spectra._embed")
        return True, f"installed spectra package, embed library {embed._find_library()}"
    except (ImportError, FileNotFoundError) as exc:
        return False, f"installed spectra package without an embed library ({exc})"


def load_spectra() -> ModuleType:
    """Return `spectra.backends.backend_qtagg`, importing Spectra on first use.

    Uses an importable `spectra` when its embed library is found; otherwise the source
    checkout in SPECTRA_ROOT (default: `Spectra` beside this repository). Raises
    SpectraNotFound listing every place that was tried.
    """
    tried: list[str] = []
    ok, note = _installed_spectra_has_library()
    tried.append(note)
    if not ok:
        root = spectra_root()
        package = root / "python" / "spectra"
        lib = Path(os.environ.get("SPECTRA_EMBED_LIB") or _embed_lib_in(root))
        found = "found" if package.is_dir() else "missing"
        tried.append(f"Spectra package folder {package} ({found})")
        found = "found" if lib.is_file() else "missing"
        tried.append(f"embed library {lib} ({found})")
        if not package.is_dir() or not lib.is_file():
            raise SpectraNotFound(
                "Spectra was not found. Looked at:\n  - "
                + "\n  - ".join(tried)
                + '\nOn Linux: install with pip install "spectra-flight[app]".\n'
                + "On Windows/macOS or from source: set SPECTRA_ROOT to a Spectra checkout that "
                "has its embed library built (and optionally SPECTRA_EMBED_LIB to the library "
                "file)."
            )
        os.environ.setdefault("SPECTRA_EMBED_LIB", str(lib))
        python_dir = str(root / "python")
        if python_dir not in sys.path:
            sys.path.insert(0, python_dir)
    os.environ.setdefault("QT_API", "pyside6")
    from importlib import import_module

    try:
        return import_module("spectra.backends.backend_qtagg")
    except OSError as exc:  # the embed library exists but cannot be loaded
        raise SpectraNotFound(f"Spectra's embed library could not be loaded: {exc}") from exc
