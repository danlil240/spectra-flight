"""Offline 5-layer propulsion component catalog loader, lookup, and search.

Overlay precedence (lowest -> highest; higher layers override matching `id`):
  1. Bundled package YAML under `spectra_flight/engine/catalog/data/*.yaml`
  2. User config dir (`~/.config/spectra-flight/catalog/` or `%APPDATA%/spectra-flight/catalog/`)
  3. Environment variable `SPECTRA_FLIGHT_CATALOG` (`os.pathsep`-delimited files or dirs)
  4. Explicit extra paths (`vehicle.yaml`'s `catalog_files`, then CLI `--catalog`)
"""

from __future__ import annotations

import difflib
import importlib.resources as importlib_resources
import os
import sys
from collections.abc import Sequence
from pathlib import Path

from .schema import (
    CATEGORIES,
    BenchComboSpec,
    CatalogEntry,
    CatalogError,
    parse_catalog_file,
)

_BUNDLED_CACHE: list[CatalogEntry] | None = None
_BUNDLED_FILES = ("motors.yaml", "escs.yaml", "propellers.yaml", "batteries.yaml", "combos.yaml")


def user_catalog_dir() -> Path:
    """Per-user custom propulsion catalog directory (may not exist yet)."""
    if sys.platform == "win32":
        appdata = os.environ.get("APPDATA")
        if appdata:
            return Path(appdata) / "spectra-flight" / "catalog"
    xdg = os.environ.get("XDG_CONFIG_HOME")
    base = Path(xdg) if xdg else (Path.home() / ".config")
    return base / "spectra-flight" / "catalog"


def clear_catalog_cache() -> None:
    """Clear the cached bundled catalog entries (mainly for tests)."""
    global _BUNDLED_CACHE
    _BUNDLED_CACHE = None


def _load_bundled_entries() -> list[CatalogEntry]:
    global _BUNDLED_CACHE
    if _BUNDLED_CACHE is not None:
        return list(_BUNDLED_CACHE)
    entries: list[CatalogEntry] = []
    try:
        data_root = importlib_resources.files("spectra_flight.engine.catalog").joinpath("data")
    except (FileNotFoundError, ModuleNotFoundError):
        _BUNDLED_CACHE = []
        return []
    for name in _BUNDLED_FILES:
        res = data_root.joinpath(name)
        if not res.is_file():
            continue
        text = res.read_text(encoding="utf-8")
        entries.extend(parse_catalog_file(text, f"bundled:{name}"))
    _BUNDLED_CACHE = entries
    return list(entries)


def _iter_yaml_paths(path: Path, *, required: bool) -> list[Path]:
    if not path.exists():
        if required:
            raise CatalogError(f"{path}: catalog path not found")
        return []
    if path.is_dir():
        return sorted(
            p for p in path.iterdir() if p.is_file() and p.suffix.lower() in (".yaml", ".yml")
        )
    return [path]


def _load_path_layer(paths: Sequence[Path], *, required: bool) -> list[CatalogEntry]:
    entries: list[CatalogEntry] = []
    seen_in_layer: dict[str, tuple[str, str]] = {}  # lower key -> (entry.id, origin)
    for raw_path in paths:
        for file_path in _iter_yaml_paths(raw_path, required=required):
            try:
                text = file_path.read_text(encoding="utf-8")
            except (OSError, UnicodeDecodeError) as exc:
                raise CatalogError(f"{file_path}: cannot read catalog file: {exc}") from exc
            origin = str(file_path)
            for entry in parse_catalog_file(text, origin):
                for key_str in (entry.id, *entry.aliases):
                    low = key_str.lower()
                    if low in seen_in_layer:
                        prev_id, prev_origin = seen_in_layer[low]
                        raise CatalogError(
                            f"{file_path}, {entry.id}: duplicate id/alias {key_str!r} in layer "
                            f"(already defined by {prev_id} in {prev_origin})"
                        )
                    seen_in_layer[low] = (entry.id, origin)
                entries.append(entry)
    return entries


class Catalog:
    """In-memory read-only view over merged propulsion catalog layers."""

    def __init__(self, layers: Sequence[Sequence[CatalogEntry]]) -> None:
        self._entries: dict[str, CatalogEntry] = {}
        self._aliases: dict[str, str] = {}
        for layer in layers:
            for entry in layer:
                # If overriding an existing entry ID, clear its stale aliases first.
                old = self._entries.get(entry.id)
                if old is not None:
                    for old_alias in old.aliases:
                        if self._aliases.get(old_alias.lower()) == old.id:
                            del self._aliases[old_alias.lower()]
                self._entries[entry.id] = entry
                self._aliases[entry.id.lower()] = entry.id
                for alias in entry.aliases:
                    low = alias.lower()
                    # If an alias collides with a lower-layer canonical ID, evict that shadowed ID
                    prev_target = self._aliases.get(low)
                    if prev_target is not None and prev_target != entry.id:
                        shadowed = self._entries.get(prev_target)
                        if shadowed is not None and shadowed.id.lower() == low:
                            del self._entries[prev_target]
                    self._aliases[low] = entry.id

    def __len__(self) -> int:
        return len(self._entries)

    def get(self, key: str, *, category: str | None = None) -> CatalogEntry | None:
        """Look up an entry by canonical ID or case-insensitive alias."""
        if not key:
            return None
        canonical = self._aliases.get(key.strip().lower())
        if canonical is None:
            return None
        entry = self._entries[canonical]
        if category is not None and entry.category != category:
            return None
        return entry

    def require(self, key: str, *, category: str | None = None) -> CatalogEntry:
        """Look up an entry or raise `CatalogError` with category/suggestion details."""
        canonical = self._aliases.get(key.strip().lower())
        if canonical is None:
            hints = self.suggest(key, category=category)
            hint_str = f" (did you mean: {', '.join(hints)}?)" if hints else ""
            cat_str = f" {category}" if category else ""
            raise CatalogError(f"unknown{cat_str} component {key!r}{hint_str}")
        entry = self._entries[canonical]
        if category is not None and entry.category != category:
            raise CatalogError(
                f"component {key!r} has category {entry.category!r}, expected {category!r}"
            )
        return entry

    def list(
        self, *, category: str | None = None, tag: str | None = None
    ) -> list[CatalogEntry]:
        """List entries filtered by optional category and/or tag, sorted by category then id."""
        if category is not None and category not in CATEGORIES:
            raise CatalogError(
                f"unknown category {category!r} (known: {', '.join(CATEGORIES)})"
            )
        tag_low = tag.strip().lower() if tag else None
        out = [
            e
            for e in self._entries.values()
            if (category is None or e.category == category)
            and (tag_low is None or any(t.lower() == tag_low for t in e.tags))
        ]
        order = {c: i for i, c in enumerate(CATEGORIES)}
        return sorted(out, key=lambda e: (order[e.category], e.id))

    def search(self, query: str, *, category: str | None = None) -> list[CatalogEntry]:
        """Case-insensitive multi-token substring search across id, brand, model, aliases, tags."""
        tokens = [tok.lower() for tok in query.strip().split() if tok]
        candidates = self.list(category=category)
        if not tokens:
            return candidates
        matched: list[CatalogEntry] = []
        for entry in candidates:
            haystack = " ".join(
                (
                    entry.id,
                    entry.brand,
                    entry.model,
                    entry.label,
                    " ".join(entry.aliases),
                    " ".join(entry.tags),
                )
            ).lower()
            if all(tok in haystack for tok in tokens):
                matched.append(entry)
        return matched

    def _resolve_id(self, key: str) -> str:
        low = key.strip().lower()
        return self._aliases.get(low, low)

    def find_combos(self, motor_id: str, propeller_id: str) -> list[BenchComboSpec]:
        """All bench combos matching `(motor_id, propeller_id)` (accepting aliases on both)."""
        m_id = self._resolve_id(motor_id)
        p_id = self._resolve_id(propeller_id)
        return [
            e
            for e in self._entries.values()
            if isinstance(e, BenchComboSpec)
            and self._resolve_id(e.motor_id) == m_id
            and self._resolve_id(e.propeller_id) == p_id
        ]

    def suggest(self, key: str, *, category: str | None = None, n: int = 3) -> list[str]:
        """Closest canonical IDs for typo suggestions."""
        pool = [
            e.id for e in self._entries.values() if category is None or e.category == category
        ]
        return difflib.get_close_matches(key.strip().lower(), pool, n=n, cutoff=0.45)


def load_catalog(
    extra_paths: Sequence[Path | str] = (),
    *,
    include_bundled: bool = True,
    include_user: bool = True,
    include_env: bool = True,
) -> Catalog:
    """Load the merged propulsion catalog across all enabled overlay layers."""
    layers: list[list[CatalogEntry]] = []
    if include_bundled:
        layers.append(_load_bundled_entries())
    if include_user:
        layers.append(_load_path_layer([user_catalog_dir()], required=False))
    if include_env:
        env_raw = os.environ.get("SPECTRA_FLIGHT_CATALOG", "").strip()
        if env_raw:
            env_paths = [Path(p) for p in env_raw.split(os.pathsep) if p.strip()]
            layers.append(_load_path_layer(env_paths, required=False))
    for item in extra_paths:
        # Each explicit extra path is its own layer so later paths override earlier ones.
        layers.append(_load_path_layer([Path(item)], required=True))
    return Catalog(layers)
