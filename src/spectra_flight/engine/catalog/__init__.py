"""Offline propulsion component catalog (motors, ESCs, propellers, batteries, bench combos)."""

from __future__ import annotations

from .loader import Catalog, clear_catalog_cache, load_catalog, user_catalog_dir
from .schema import (
    CATALOG_FORMAT,
    CATALOG_VERSION,
    CATEGORIES,
    CHEMISTRY_DEFAULTS,
    COEFF_SOURCES,
    INCH_TO_M,
    MATERIALS,
    BatterySpec,
    BenchComboSpec,
    BenchPoint,
    CatalogEntry,
    CatalogError,
    EscSpec,
    MotorSpec,
    PropellerSpec,
    parse_catalog_file,
)

__all__ = [
    "CATALOG_FORMAT",
    "CATALOG_VERSION",
    "CATEGORIES",
    "CHEMISTRY_DEFAULTS",
    "COEFF_SOURCES",
    "INCH_TO_M",
    "MATERIALS",
    "BatterySpec",
    "BenchComboSpec",
    "BenchPoint",
    "Catalog",
    "CatalogEntry",
    "CatalogError",
    "EscSpec",
    "MotorSpec",
    "PropellerSpec",
    "clear_catalog_cache",
    "load_catalog",
    "parse_catalog_file",
    "user_catalog_dir",
]
