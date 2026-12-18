"""Offline propulsion component catalog (motors, ESCs, propellers, batteries, bench combos)."""

from __future__ import annotations

from .importers import (
    dump_catalog_entries,
    import_apc_dat,
    import_thrust_stand_csv,
    save_user_entry,
)
from .loader import Catalog, clear_catalog_cache, load_catalog, user_catalog_dir
from .schema import (
    CATALOG_FORMAT,
    CATALOG_VERSION,
    CATEGORIES,
    CHEMISTRY_DEFAULTS,
    COEFF_SOURCES,
    INCH_TO_M,
    MATERIALS,
    AdvancePoint,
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
from .solver import (
    RHO_ISA,
    PropulsionSolution,
    PropulsionSpec,
    SolvedPoint,
    propeller_coeffs_at_j,
    solve_propulsion,
)

__all__ = [
    "CATALOG_FORMAT",
    "CATALOG_VERSION",
    "CATEGORIES",
    "CHEMISTRY_DEFAULTS",
    "COEFF_SOURCES",
    "INCH_TO_M",
    "MATERIALS",
    "RHO_ISA",
    "AdvancePoint",
    "BatterySpec",
    "BenchComboSpec",
    "BenchPoint",
    "Catalog",
    "CatalogEntry",
    "CatalogError",
    "EscSpec",
    "MotorSpec",
    "PropellerSpec",
    "PropulsionSolution",
    "PropulsionSpec",
    "SolvedPoint",
    "clear_catalog_cache",
    "dump_catalog_entries",
    "import_apc_dat",
    "import_thrust_stand_csv",
    "load_catalog",
    "parse_catalog_file",
    "propeller_coeffs_at_j",
    "save_user_entry",
    "solve_propulsion",
    "user_catalog_dir",
]
