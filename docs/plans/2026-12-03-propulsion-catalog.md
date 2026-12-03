# Propulsion Core Component Catalog Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add an offline, versioned, user-extensible propulsion component catalog (motors, ESCs, propellers, batteries, and published manufacturer bench combos) with a two-tier physics propulsion solver, declarative `vehicle.yaml` integration, honest provenance across analysis/model/export/reports, CLI tooling & offline importers, and an interactive Propulsion Builder in `VehicleFileForm`.

**Architecture:** A self-contained `spectra_flight.engine.catalog` package holds the entry dataclasses/schema validation, 5-layer overlay loader, curated starter YAML files under `engine/catalog/data/`, two-tier physics solver (published bench combo match → coupled steady-state motor+ESC+prop+battery quadratic solver), and APC `.dat` / RCbenchmark-Tyto CSV importers. `vehicle_file.py` resolves `propulsion.components` / `propulsion.pusher` declaratively (explicit fields always win) and attaches `field_sources` provenance that flows cleanly into `model_file.py`, `analyzers/model`, `analyzers/drag` (with static-curve cruise guards), `export/physical.py`, `report.py`, `cli.py`, and `app/vehicle_form.py`.

**Tech Stack:** Python 3.10+, NumPy, SciPy, PyYAML, PySide6 (`[app]`), `importlib.resources`, pytest, ruff.

**Spec:** [docs/design/2026-12-03-propulsion-catalog.md](../design/2026-12-03-propulsion-catalog.md)

## Global Constraints

- **100% offline at runtime:** No network calls; all bundled YAML loads from `src/spectra_flight/engine/catalog/data/` via `importlib.resources`.
- **Zero new dependencies:** Only existing dependencies (`numpy`, `scipy`, `pyyaml`, `PySide6`).
- **No fabricated datasheet specs:** Unpublished motor (`resistance_ohm`, `no_load_current_a`) or propeller (`ct0`, `cq0`) fields remain `None`; electrical-power back-calculated `cq0` must be explicitly tagged `coeff_source: bench_electrical_fit` with citation.
- **Honest provenance everywhere:** Catalog-derived $\kappa$ must never be labeled `source: measured` in `model.yaml` (even after "Freeze derived values").
- **Backward compatibility:** Existing `vehicle.yaml` and `model.yaml` (`version: 2`) files remain valid with unchanged behavior.
- **Remote heavy verification:** Per `AGENTS.md`, run lightweight syntax/single-file `ruff` locally, and sync modified files to `user@192.168.0.74` (`C:\Users\user\projects\spectra-flight`) to run multi-file/full `pytest` suites.

## Review Focus

- **Partial-spec hardware without a matching bench combo** (e.g. motor missing `resistance_ohm` paired with non-bench prop, or prop missing `ct0`/`cq0`): must not crash or fabricate a thrust curve; returns `prop_diameter_m` (and `kappa` if available) plus a clear warning naming missing fields → pinned in Task 3 (`test_partial_spec_graceful_degradation`).
- **Hand-editing a frozen field in `VehicleFileForm`**: clicking Freeze writes `propulsion.derived_sources`, and subsequently editing a frozen field (e.g. typing a bench-measured `torque_to_thrust_m`) must remove that key from `derived_sources` so it becomes `vehicle_file` (`measured`) → pinned in Task 7 (`test_freeze_then_manual_edit_clears_derived_source`).
- **Static catalog curves blocked from fixed-wing & VTOL cruise drag polar**: `fixed_wing.py` must ignore catalog-sourced static `thrust_curve`, and VTOL cruise must strip hover lift-rotor `thrust_curve` so static $V = 0$ curves never corrupt cruise `L/D_max` / `CD0` → pinned in Task 5 (`test_static_catalog_curve_blocked_in_fixed_wing_and_vtol_cruise`).
- **Invalid/conflicting hardware declarations in `vehicle.yaml`**: unknown component ID (with `did you mean` suggestions), category mismatch (ESC ID under `motor`), or conflicting `battery` + `battery_cells` must raise `VehicleFileError` naming file and key → pinned in Task 5 (`test_vehicle_file_component_validation_errors`).
- **Overlay precedence & noisy importer edge cases**: CLI `--catalog` overrides `vehicle.yaml` `catalog_files` (resolved relative to vehicle file dir) without mutating cached bundled entries; RCbenchmark CSV with duplicate/non-monotonic idle rows and APC `.dat` $C_{P0} \to C_{Q0} = C_{P0}/(2\pi)$ conversion produce strictly ascending valid catalog YAML → pinned in Tasks 1, 4, and 6.

---

## File Structure

- **Create:**
  - `src/spectra_flight/engine/catalog/__init__.py` — public re-exports
  - `src/spectra_flight/engine/catalog/schema.py` — frozen entry dataclasses, `CatalogError`, YAML parsing & validation
  - `src/spectra_flight/engine/catalog/loader.py` — `Catalog`, 5-layer overlay loader, alias index, fuzzy suggestions, lazy cache
  - `src/spectra_flight/engine/catalog/data/{motors,escs,propellers,batteries,combos}.yaml` — curated offline COTS hardware database
  - `src/spectra_flight/engine/catalog/solver.py` — two-tier propulsion solver (bench combo + coupled electromechanical quadratic solver), diagnostics, mass rollup
  - `src/spectra_flight/engine/catalog/importers.py` — APC `.dat` and RCbenchmark/Tyto CSV offline importers + YAML writer
  - `src/spectra_flight/app/propulsion_builder.py` — searchable Propulsion Builder widget + Import Custom Part dialog
  - `docs/guide/propulsion-catalog.md` — user guide
  - Tests: `tests/engine/test_catalog_loader.py`, `tests/engine/test_catalog_data.py`, `tests/engine/test_catalog_solver.py`, `tests/engine/test_catalog_importers.py`, `tests/engine/test_vehicle_catalog_integration.py`, `tests/test_cli_catalog.py`, `tests/app/test_propulsion_builder.py`
- **Modify:**
  - `src/spectra_flight/engine/vehicle_file.py` — declarative `catalog_files`, `propulsion.components`, `propulsion.pusher`, `propulsion.derived_sources`, resolution & provenance
  - `src/spectra_flight/engine/model_file.py` — add `"catalog_bench"`, `"catalog_derived"` to `SOURCES` and `GRADES_BY_SOURCE`
  - `src/spectra_flight/engine/analyzers/model/__init__.py` & `build.py` — `_kappa` provenance, `inertia_zz` grade caps (B for `catalog_bench`, C for `catalog_derived`), single-log notes
  - `src/spectra_flight/engine/analyzers/drag/vertical.py` — `catalog_derived` max Grade C + `thrust_note` provenance
  - `src/spectra_flight/engine/analyzers/drag/fixed_wing.py` & `src/spectra_flight/engine/analyzers/vtol/runner.py` — cruise static-curve guard & VTOL hover curve stripping
  - `src/spectra_flight/engine/export/physical.py` & `vtol_physical.py` — manifest provenance `Note` for catalog `torque_to_thrust` (preserving `Exported.source` token format)
  - `src/spectra_flight/engine/report.py` — display resolved hardware components & warnings in HTML report
  - `src/spectra_flight/cli.py` — `catalog` subcommand group + repeatable `--catalog` on `--vehicle` commands
  - `src/spectra_flight/app/vehicle_form.py` — `QScrollArea`, embed `PropulsionBuilderWidget`, support new keys & `derived_sources` clearing on manual edit
  - `docs/design/design.md`, `README.md`, `docs/guide/drag-and-model.md`, `docs/site/index.html` — documentation + Future Development note

---

### Task 1: Catalog Schema, Loader, Search & Overlay Resolution

**Files:**
- Create: `src/spectra_flight/engine/catalog/__init__.py`
- Create: `src/spectra_flight/engine/catalog/schema.py`
- Create: `src/spectra_flight/engine/catalog/loader.py`
- Test: `tests/engine/test_catalog_loader.py`

**Interfaces:**
- Consumes: stdlib (`dataclasses`, `difflib`, `importlib.resources`, `os`, `pathlib`), `yaml`.
- Produces:
  - `CatalogError(ValueError)`
  - `CATEGORIES = ("motor", "esc", "propeller", "battery", "bench_combo")`
  - `COEFF_SOURCES = ("apc_static", "uiuc_tunnel", "bench_torque", "bench_electrical_fit", "datasheet")`
  - `CHEMISTRY_DEFAULTS: dict[str, tuple[float, float]]` (`lipo`: `(3.70, 4.20)`, `lihv`: `(3.80, 4.35)`, `liion`: `(3.60, 4.20)`)
  - Frozen dataclasses: `MotorSpec`, `EscSpec`, `PropellerSpec` (with property `diameter_m: float`), `BatterySpec` (with properties `nominal_voltage_v: float`, `effective_max_discharge_a: float | None`), `BenchPoint`, `BenchComboSpec`
  - `CatalogEntry = MotorSpec | EscSpec | PropellerSpec | BatterySpec | BenchComboSpec`
  - `parse_catalog_file(text: str, source: str) -> list[CatalogEntry]`
  - `user_catalog_dir() -> Path`
  - `Catalog` with methods: `get(key: str, *, category: str | None = None) -> CatalogEntry | None`, `require(key: str, *, category: str | None = None) -> CatalogEntry`, `list(*, category: str | None = None, tag: str | None = None) -> list[CatalogEntry]`, `search(query: str, *, category: str | None = None) -> list[CatalogEntry]`, `find_combos(motor_id: str, propeller_id: str) -> list[BenchComboSpec]`, `suggest(key: str, *, category: str | None = None, n: int = 3) -> list[str]`
  - `load_catalog(extra_paths: Sequence[Path | str] = (), *, include_bundled: bool = True, include_user: bool = True, include_env: bool = True) -> Catalog`
  - `clear_catalog_cache() -> None`

- [ ] **Step 1: Write failing tests in `tests/engine/test_catalog_loader.py`**

```python
from pathlib import Path
import pytest
from spectra_flight.engine.catalog.loader import Catalog, load_catalog, clear_catalog_cache
from spectra_flight.engine.catalog.schema import CatalogError, MotorSpec, PropellerSpec, parse_catalog_file

def test_parse_valid_entries_and_optional_motor_prop_fields():
    text = """
format: spectra-flight-catalog
version: 1
entries:
  - id: demo_motor_partial
    category: motor
    brand: Demo
    model: M2216 KV920
    kv_rpm_v: 920
    max_current_a: 25
    mass_g: 65
    source_note: Demo datasheet
  - id: demo_prop_apc
    category: propeller
    brand: APC
    model: 10x4.5 MR
    diameter_in: 10.0
    pitch_in: 4.5
    blades: 2
    ct0: 0.115
    cq0: 0.0068
    coeff_source: apc_static
    source_note: APC PER3_10x45MR.dat
"""
    entries = parse_catalog_file(text, "demo.yaml")
    assert len(entries) == 2
    assert isinstance(entries[0], MotorSpec) and entries[0].resistance_ohm is None
    assert isinstance(entries[1], PropellerSpec)
    assert entries[1].diameter_m == pytest.approx(0.254)

def test_propeller_requires_coeff_source_when_ct0_or_cq0_present():
    text = """
format: spectra-flight-catalog
version: 1
entries:
  - id: bad_prop
    category: propeller
    brand: X
    model: 10x5
    diameter_in: 10
    pitch_in: 5
    blades: 2
    ct0: 0.10
    source_note: Test
"""
    with pytest.raises(CatalogError, match="coeff_source"):
        parse_catalog_file(text, "bad.yaml")

def test_overlay_precedence_and_cache_isolation(tmp_path: Path, monkeypatch):
    clear_catalog_cache()
    base = tmp_path / "base.yaml"
    override = tmp_path / "override.yaml"
    base.write_text("""
format: spectra-flight-catalog
version: 1
entries:
  - id: test_m
    category: motor
    brand: BrandA
    model: M1
    aliases: ["m1-old"]
    kv_rpm_v: 580
    max_current_a: 30
    mass_g: 80
    source_note: Base
""", encoding="utf-8")
    override.write_text("""
format: spectra-flight-catalog
version: 1
entries:
  - id: test_m
    category: motor
    brand: BrandA
    model: M1
    kv_rpm_v: 600
    max_current_a: 35
    mass_g: 80
    source_note: Override
""", encoding="utf-8")
    monkeypatch.setenv("SPECTRA_FLIGHT_CATALOG", str(base))
    cat_env = load_catalog(include_bundled=False, include_user=False)
    assert cat_env.require("m1-old", category="motor").kv_rpm_v == 580
    cat_cli = load_catalog([override], include_bundled=False, include_user=False)
    assert cat_cli.require("test_m", category="motor").kv_rpm_v == 600
    # Cached env catalog must not be mutated by extra_paths overlay
    assert load_catalog(include_bundled=False, include_user=False).require("test_m").kv_rpm_v == 580
```

- [ ] **Step 2: Run test remotely (or syntax check) to verify failure**

Run on `192.168.0.74`: `pytest tests/engine/test_catalog_loader.py -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'spectra_flight.engine.catalog'`).

- [ ] **Step 3: Implement `schema.py`, `loader.py`, and `__init__.py`**

Implement strict YAML validation in `schema.py` matching `vehicle_file.py` error style (`CatalogError` naming file, entry id, key, and reason). Reject duplicate canonical IDs or aliases within the same file/layer. Enforce `format == "spectra-flight-catalog"` and `version == 1` (int, not bool/float). Enforce `coeff_source in COEFF_SOURCES` whenever `ct0` or `cq0` is given; enforce strictly ascending `throttle` in `[0, 1]` and `len(points) >= 2` for `bench_combo`.
In `loader.py`, implement 5-layer loading (`bundled` → `user_catalog_dir()` → `SPECTRA_FLIGHT_CATALOG` → `extra_paths` in order), caching the default bundled catalog safely and constructing a fresh `Catalog` view when overlays/extra_paths are supplied so cached bundled entries are never mutated. Support case-insensitive alias lookup, substring `search()`, `find_combos()`, and `difflib.get_close_matches` `suggest()`.

- [ ] **Step 4: Run tests to verify pass**

Run on `192.168.0.74`: `ruff check src/spectra_flight/engine/catalog tests/engine/test_catalog_loader.py && pytest tests/engine/test_catalog_loader.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/catalog tests/engine/test_catalog_loader.py
git commit -m "Catalog: add propulsion component schema, overlay loader, and search"
```

---

### Task 2: Curated Starter Hardware Catalog Data (`data/*.yaml`)

**Files:**
- Create: `src/spectra_flight/engine/catalog/data/motors.yaml`
- Create: `src/spectra_flight/engine/catalog/data/escs.yaml`
- Create: `src/spectra_flight/engine/catalog/data/propellers.yaml`
- Create: `src/spectra_flight/engine/catalog/data/batteries.yaml`
- Create: `src/spectra_flight/engine/catalog/data/combos.yaml`
- Test: `tests/engine/test_catalog_data.py`

**Interfaces:**
- Consumes: `load_catalog`, `MotorSpec`, `EscSpec`, `PropellerSpec`, `BatterySpec`, `BenchComboSpec` from Task 1.
- Produces: Bundled starter catalog (`~24` motors, `~16` ESCs, `~26` propellers, `~12` batteries, `~16` official bench combos) loaded by `load_catalog(include_user=False, include_env=False)`.

- [ ] **Step 1: Write failing catalog integrity tests in `tests/engine/test_catalog_data.py`**

```python
from spectra_flight.engine.catalog.loader import load_catalog
from spectra_flight.engine.catalog.schema import (
    BatterySpec, BenchComboSpec, EscSpec, MotorSpec, PropellerSpec,
)

def test_bundled_catalog_populates_all_categories():
    cat = load_catalog(include_user=False, include_env=False)
    assert len(cat.list(category="motor")) >= 20
    assert len(cat.list(category="esc")) >= 14
    assert len(cat.list(category="propeller")) >= 22
    assert len(cat.list(category="battery")) >= 10
    assert len(cat.list(category="bench_combo")) >= 14

def test_bundled_catalog_physical_sanity_and_foreign_keys():
    cat = load_catalog(include_user=False, include_env=False)
    for entry in cat.list():
        assert entry.source_note.strip(), f"{entry.id} missing source_note"
    for p in cat.list(category="propeller"):
        assert isinstance(p, PropellerSpec)
        if p.ct0 is not None and p.cq0 is not None:
            ratio = p.cq0 / p.ct0
            assert 0.004 <= ratio <= 0.04, f"{p.id}: unrealistic C_Q0/C_T0={ratio}"
    for combo in cat.list(category="bench_combo"):
        assert isinstance(combo, BenchComboSpec)
        assert isinstance(cat.require(combo.motor_id, category="motor"), MotorSpec)
        assert isinstance(cat.require(combo.propeller_id, category="propeller"), PropellerSpec)
        if combo.esc_id is not None:
            assert isinstance(cat.require(combo.esc_id, category="esc"), EscSpec)
        thrusts = [pt.thrust_n for pt in combo.points]
        assert thrusts[-1] > thrusts[0]
```

- [ ] **Step 2: Run test to verify it fails**

Run on `192.168.0.74`: `pytest tests/engine/test_catalog_data.py -v`
Expected: FAIL (0 bundled entries found).

- [ ] **Step 3: Author curated YAML data files under `src/spectra_flight/engine/catalog/data/`**

Populate all 5 files (`motors.yaml`, `escs.yaml`, `propellers.yaml`, `batteries.yaml`, `combos.yaml`) covering the exact flagship COTS products in Section 8 of the spec:
- Motors: Holybro 2216 KV920/880, T-Motor MN3508 KV580/700, MN4014 KV330/400, MN5008 KV340, U5 KV400, U8 II KV100, Antigravity 4004 KV300, Antigravity 6007 II KV160, KDE2315XF-885, KDE3510XF-475, KDE4215XF-465, SunnySky X2212 KV980, X3508S KV580, DJI E310 2312 KV960, EMAX ECO II 2207 KV1900/2400, BrotherHobby Avenger 2806.5 KV1300, T-Motor F60 Pro IV KV1750/2550, F40 Pro IV KV1950, AT2820 KV1050, AT3520 KV550, SunnySky X2820 KV800, KDE2814XF-515. Leave unpublished $R_m$/$I_0$ omitted on kit motors where datasheets omit them (e.g. DJI E310 / Holybro 2216).
- ESCs: Holybro Tekko32 F4 45A / Metal 65A / BLHeli_S 20A, Hobbywing XRotor Micro 40A/60A, XRotor Pro 40A/80A, Platinum 60A V4, T-Motor Flame 60A HV/80A HV, Alpha 40A LV/60A HV, F55A Pro II, KDE-UAS35HVC/55HVC, Zubax Myxa.
- Propellers: 13 APC MR/SF/E sizes (`coeff_source: apc_static`), 6 T-Motor Carbon Fiber (`P13x4.4`..`G28x9.2`, `coeff_source: bench_electrical_fit` derived from official T-Motor bench tables + full-spec motor $R_m, I_0$ with explicit citation), Holybro `1045`, Gemfan `51466` / `7040`, HQProp `Ethix S5 5x4x3` / `DP 7x4x3`.
- Batteries: 12 standard LiPo & Li-Ion packs (3S–12S).
- Bench Combos: 16 official manufacturer static test tables matching the flagship motors & props.

- [ ] **Step 4: Run tests to verify pass**

Run on `192.168.0.74`: `pytest tests/engine/test_catalog_data.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/catalog/data tests/engine/test_catalog_data.py
git commit -m "Catalog: add curated offline propulsion hardware database (motors, ESCs, props, batteries, combos)"
```

---

### Task 3: Two-Tier Physics Propulsion Solver

**Files:**
- Create: `src/spectra_flight/engine/catalog/solver.py`
- Modify: `src/spectra_flight/engine/catalog/__init__.py` (re-export solver types & function)
- Test: `tests/engine/test_catalog_solver.py`

**Interfaces:**
- Consumes: `Catalog`, `MotorSpec`, `EscSpec`, `PropellerSpec`, `BatterySpec`, `BenchComboSpec` from Task 1.
- Produces:
  - `RHO_ISA = 1.225`, `SPEED_OF_SOUND_MS = 343.0`, `DEFAULT_THROTTLE_GRID = (0.0, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)`
  - `PropulsionSpec` (frozen dataclass: `motor_id: str | None = None`, `esc_id: str | None = None`, `propeller_id: str | None = None`, `battery_id: str | None = None`, `battery_cells: int | None = None`, `voltage_v: float | None = None`, `rotor_count: int = 1`, `mass_kg: float | None = None`, `rho_kg_m3: float = RHO_ISA`, `physics_only: bool = False`)
  - `SolvedPoint` (frozen dataclass: `throttle: float`, `thrust_n: float`, `rpm: float | None = None`, `current_a: float | None = None`, `torque_nm: float | None = None`, `power_w: float | None = None`, `voltage_v: float | None = None`)
  - `PropulsionSolution` (frozen dataclass: `tier: str` (`"catalog_bench"` | `"catalog_derived"` | `"partial"`), `voltage_v: float | None`, `voltage_source: str`, `cells_s: int | None`, `rho_kg_m3: float`, `prop_diameter_m: float | None`, `thrust_curve: tuple[tuple[float, float], ...]`, `thrust_curve_source: str | None`, `torque_to_thrust_m: float | None`, `torque_to_thrust_source: str | None`, `torque_to_thrust_note: str`, `points: tuple[SolvedPoint, ...]`, `max_thrust_per_rotor_n: float | None`, `total_max_thrust_n: float | None`, `max_current_per_motor_a: float | None`, `hover_throttle: float | None`, `twr: float | None`, `propulsion_mass_kg: float | None`, `combo_id: str | None`, `warnings: tuple[str, ...]`, `notes: tuple[str, ...]`)
  - `solve_propulsion(catalog: Catalog, spec: PropulsionSpec) -> PropulsionSolution`

- [ ] **Step 1: Write failing tests in `tests/engine/test_catalog_solver.py`**

```python
import math
import pytest
from spectra_flight.engine.catalog.loader import load_catalog
from spectra_flight.engine.catalog.solver import PropulsionSpec, solve_propulsion

def test_tier2_quadratic_equilibrium_exact():
    cat = load_catalog(include_user=False, include_env=False)
    sol = solve_propulsion(cat, PropulsionSpec(
        motor_id="tmotor_mn3508_kv580",
        esc_id="holybro_tekko32_f4_45a",
        propeller_id="apc_15x5.5_mr",
        voltage_v=22.2,
        rotor_count=4,
        mass_kg=3.0,
        physics_only=True,
    ))
    assert sol.tier == "catalog_derived"
    assert sol.thrust_curve_source == "catalog_derived"
    assert sol.torque_to_thrust_source == "catalog_derived"
    prop = cat.require("apc_15x5.5_mr", category="propeller")
    assert sol.torque_to_thrust_m == pytest.approx((prop.cq0 / prop.ct0) * prop.diameter_m)
    assert sol.prop_diameter_m == pytest.approx(prop.diameter_m)
    assert len(sol.thrust_curve) >= 5
    # Verify exact equilibrium at full throttle u=1.0
    m = cat.require("tmotor_mn3508_kv580", category="motor")
    esc = cat.require("holybro_tekko32_f4_45a", category="esc")
    ke = 60.0 / (2.0 * math.pi * m.kv_rpm_v)
    r_tot = m.resistance_ohm + esc.resistance_ohm
    pt_max = sol.points[-1]
    omega = pt_max.rpm * 2.0 * math.pi / 60.0
    tau_m = ke * ((22.2 - ke * omega) / r_tot - m.no_load_current_a)
    assert pt_max.torque_nm == pytest.approx(tau_m, rel=1e-4)

def test_tier1_bench_combo_preferred_and_voltage_scaled():
    cat = load_catalog(include_user=False, include_env=False)
    sol = solve_propulsion(cat, PropulsionSpec(
        motor_id="tmotor_mn3508_kv580",
        propeller_id="tmotor_p15x5_cf",
        battery_cells=6,
        rotor_count=4,
    ))
    assert sol.tier == "catalog_bench"
    assert sol.thrust_curve_source == "catalog_bench"
    assert sol.combo_id is not None

def test_partial_spec_graceful_degradation():
    # Motor missing R_m/I_0 paired with a prop that has no matching bench combo
    cat = load_catalog(include_user=False, include_env=False)
    sol = solve_propulsion(cat, PropulsionSpec(
        motor_id="holybro_2216_kv920",
        propeller_id="apc_12x4.5_mr",
        battery_cells=4,
        rotor_count=4,
    ))
    assert sol.thrust_curve == ()
    assert sol.prop_diameter_m == pytest.approx(12.0 * 0.0254)
    assert sol.torque_to_thrust_m is not None
    assert any("resistance" in w.lower() or "datasheet" in w.lower() for w in sol.warnings)

def test_compatibility_warnings_overcurrent_cells_tip_mach_and_twr():
    cat = load_catalog(include_user=False, include_env=False)
    sol = solve_propulsion(cat, PropulsionSpec(
        motor_id="emax_eco2_2207_kv2400",
        esc_id="holybro_blheli_s_20a",
        propeller_id="apc_10x4.5_mr",
        battery_cells=6,
        rotor_count=4,
        mass_kg=8.0,
        physics_only=True,
    ))
    joined = " | ".join(sol.warnings).lower()
    assert "cell" in joined
    assert "current" in joined
    assert "tip" in joined or "mach" in joined
```

- [ ] **Step 2: Run test to verify it fails**

Run on `192.168.0.74`: `pytest tests/engine/test_catalog_solver.py -v`
Expected: FAIL (`ModuleNotFoundError`).

- [ ] **Step 3: Implement `solver.py`**

Implement `solve_propulsion` following Section 6 of the spec exactly:
- Voltage resolution priority (`voltage_v` > `battery` > `battery_cells * 3.70` > motor cell midpoint with warning).
- Tier 1 bench combo matching within ±15% voltage (exact within ±2%, $(V/V_{\text{ref}})^2$ scaling between 2% and 15%, density scaling $\rho/\rho_{\text{combo}}$; median `torque_nm / thrust_n` for `throttle >= 0.4` if torque column exists, else propeller `(cq0 / ct0) * D`).
- Tier 2 coupled quadratic solver including ESC resistance/efficiency and battery pack sag $N u^2 R_{\text{batt}} / \eta_e$.
- Partial-spec degradation (prop-only, or motor missing $R_m/I_0$ without matching bench combo).
- All 6 compatibility diagnostics (motor current, ESC current, cell range, tip Mach / `max_rpm`, battery discharge, hover TWR < 1.8 / hover throttle > 0.65) and propulsion mass rollup.

- [ ] **Step 4: Run tests to verify pass**

Run on `192.168.0.74`: `ruff check src/spectra_flight/engine/catalog tests/engine/test_catalog_solver.py && pytest tests/engine/test_catalog_solver.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/catalog/solver.py src/spectra_flight/engine/catalog/__init__.py tests/engine/test_catalog_solver.py
git commit -m "Catalog: add two-tier propulsion physics solver, compatibility checks, and mass rollup"
```

---

### Task 4: Offline Importers (APC `.dat` & RCbenchmark / Tyto CSV)

**Files:**
- Create: `src/spectra_flight/engine/catalog/importers.py`
- Modify: `src/spectra_flight/engine/catalog/__init__.py`
- Test: `tests/engine/test_catalog_importers.py`

**Interfaces:**
- Consumes: `CatalogError`, `PropellerSpec`, `BenchComboSpec`, `BenchPoint`, `parse_catalog_file`, `user_catalog_dir` from Task 1.
- Produces:
  - `import_apc_dat(path: Path | str, *, entry_id: str | None = None, blades: int = 2, brand: str = "APC") -> dict`
  - `import_thrust_stand_csv(path: Path | str, *, motor_id: str, propeller_id: str, esc_id: str | None = None, voltage_v: float | None = None, pwm_min: float = 1000.0, pwm_max: float = 2000.0, entry_id: str | None = None) -> dict`
  - `dump_catalog_entries(entries: Sequence[dict]) -> str`
  - `save_user_entry(entry: dict, filename: str | None = None, target_dir: Path | None = None) -> Path`

- [ ] **Step 1: Write failing tests in `tests/engine/test_catalog_importers.py`**

```python
import math
from pathlib import Path
import pytest
from spectra_flight.engine.catalog.importers import (
    dump_catalog_entries, import_apc_dat, import_thrust_stand_csv,
)
from spectra_flight.engine.catalog.schema import BenchComboSpec, PropellerSpec, parse_catalog_file

def test_import_apc_dat_extracts_static_ct0_and_cq0(tmp_path: Path):
    dat = tmp_path / "PER3_10x45MR.dat"
    dat.write_text("""
    10x4.5MR (10x4.5MR)
    PROP RPM =    2000
      V       J      Pe       Ct       Cp
     0.0     0.00   0.0000   0.1100   0.0410
     5.0     0.15   0.3500   0.0950   0.0390
    PROP RPM =    5000
      V       J      Pe       Ct       Cp
     0.0     0.00   0.0000   0.1160   0.0430
    PROP RPM =    7000
      V       J      Pe       Ct       Cp
     0.0     0.00   0.0000   0.1180   0.0440
""", encoding="utf-8")
    entry = import_apc_dat(dat)
    assert entry["diameter_in"] == pytest.approx(10.0)
    assert entry["pitch_in"] == pytest.approx(4.5)
    assert entry["coeff_source"] == "apc_static"
    assert entry["ct0"] == pytest.approx(0.117, rel=1e-3)
    assert entry["cq0"] == pytest.approx(0.0435 / (2.0 * math.pi), rel=1e-3)
    parsed = parse_catalog_file(dump_catalog_entries([entry]), "out.yaml")
    assert isinstance(parsed[0], PropellerSpec)

def test_import_rcbenchmark_csv_handles_pwm_kgf_and_noisy_idle(tmp_path: Path):
    csv_path = tmp_path / "run.csv"
    csv_path.write_text(
        "ESC signal (µs),Thrust (kgf),Torque (N·m),Voltage (V),Current (A),Motor Electrical Speed (RPM)\n"
        "1000,0.0,0.0,22.2,0.1,0\n"
        "1000,0.0,0.0,22.2,0.1,0\n"
        "1500,0.65,0.11,22.1,6.2,4800\n"
        "1800,1.25,0.22,21.9,14.5,6900\n"
        "2000,1.65,0.30,21.8,21.0,7900\n",
        encoding="utf-8",
    )
    entry = import_thrust_stand_csv(
        csv_path, motor_id="tmotor_mn3508_kv580", propeller_id="tmotor_p15x5_cf"
    )
    parsed = parse_catalog_file(dump_catalog_entries([entry]), "combo.yaml")
    combo = parsed[0]
    assert isinstance(combo, BenchComboSpec)
    throttles = [p.throttle for p in combo.points]
    assert throttles == sorted(set(throttles))
    assert combo.points[-1].thrust_n == pytest.approx(1.65 * 9.80665, rel=1e-3)
    assert combo.points[-1].torque_nm == pytest.approx(0.30)
```

- [ ] **Step 2: Run test to verify it fails**

Run on `192.168.0.74`: `pytest tests/engine/test_catalog_importers.py -v`
Expected: FAIL (`ModuleNotFoundError`).

- [ ] **Step 3: Implement `importers.py`**

Implement `import_apc_dat` (regex parse `PROP RPM = ...` blocks, extract `V == 0.0` `Ct`/`Cp`, drop lowest idle block when $\ge 3$ blocks exist, take median `Ct` and `Cp / (2π)`, parse `diameter_in` / `pitch_in` from header/filename, raise `CatalogError` on unreadable/malformed files) and `import_thrust_stand_csv` (auto-detect RCbenchmark & Tyto header aliases case-insensitively, convert `kgf`/`gf`/`lbf` → `N`, map PWM µs → `[0, 1]` throttle, average duplicate throttle bins, ensure strictly ascending points, auto-derive `voltage_v` from median voltage if omitted).

- [ ] **Step 4: Run tests to verify pass**

Run on `192.168.0.74`: `ruff check src/spectra_flight/engine/catalog tests/engine/test_catalog_importers.py && pytest tests/engine/test_catalog_importers.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/catalog/importers.py src/spectra_flight/engine/catalog/__init__.py tests/engine/test_catalog_importers.py
git commit -m "Catalog: add offline APC .dat and RCbenchmark/Tyto CSV importers"
```

---

### Task 5: `vehicle_file.py` Integration & Downstream Engine Provenance

**Files:**
- Modify: `src/spectra_flight/engine/vehicle_file.py`
- Modify: `src/spectra_flight/engine/model_file.py`
- Modify: `src/spectra_flight/engine/analyzers/model/__init__.py`
- Modify: `src/spectra_flight/engine/analyzers/model/build.py`
- Modify: `src/spectra_flight/engine/analyzers/drag/vertical.py`
- Modify: `src/spectra_flight/engine/analyzers/drag/fixed_wing.py`
- Modify: `src/spectra_flight/engine/analyzers/vtol/runner.py`
- Modify: `src/spectra_flight/engine/export/physical.py`
- Modify: `src/spectra_flight/engine/export/vtol_physical.py`
- Modify: `src/spectra_flight/engine/report.py`
- Test: `tests/engine/test_vehicle_catalog_integration.py`

**Interfaces:**
- Consumes: `Catalog`, `load_catalog`, `PropulsionSpec`, `PropulsionSolution`, `solve_propulsion`, `CatalogError` from Tasks 1–3.
- Produces:
  - `PropulsionComponents` (frozen dataclass on `vehicle_file.py`: `motor: str | None`, `esc: str | None`, `propeller: str | None`, `battery: str | None`, `battery_cells: int | None`, `voltage_v: float | None`, `count: int | None = None`)
  - Extended `VehicleData` fields: `catalog_files: tuple[str, ...] = ()`, `components: PropulsionComponents | None = None`, `pusher_components: PropulsionComponents | None = None`, `derived_sources: dict[str, str] = field(default_factory=dict)`, `field_sources: dict[str, str] = field(default_factory=dict)`, `propulsion_solution: PropulsionSolution | None = None`, `pusher_solution: PropulsionSolution | None = None`
  - Extended signatures: `parse_vehicle_file(text: str, source: str, *, base_dir: Path | None = None, extra_catalogs: Sequence[Path | str] = ()) -> VehicleData` and `load_vehicle_file(path: Path, *, extra_catalogs: Sequence[Path | str] = ()) -> VehicleData`
  - `model_file.SOURCES` includes `"catalog_bench"` and `"catalog_derived"` (both `("n/a",)` in `GRADES_BY_SOURCE`).

- [ ] **Step 1: Write failing integration tests in `tests/engine/test_vehicle_catalog_integration.py`**

```python
from pathlib import Path
import pytest
from spectra_flight.engine.vehicle_file import VehicleFileError, as_results_block, parse_vehicle_file
from spectra_flight.engine.analyzers.model.build import _kappa
from spectra_flight.engine.model_file import GRADES_BY_SOURCE, SOURCES

def test_vehicle_file_resolves_components_and_explicit_always_wins():
    yaml_text = """
vehicle: quad_mn3508
type: multicopter
mass_kg: 3.2
propulsion:
  rotor_count: 4
  components:
    motor: tmotor_mn3508_kv580
    esc: holybro_tekko32_f4_45a
    propeller: apc_15x5.5_mr
    battery_cells: 6
  torque_to_thrust_m: 0.0195
"""
    vd = parse_vehicle_file(yaml_text, "quad.yaml")
    assert vd.prop_diameter_m == pytest.approx(15.0 * 0.0254)
    assert len(vd.thrust_curve) >= 5
    assert vd.torque_to_thrust_m == pytest.approx(0.0195)
    assert vd.field_sources["prop_diameter_m"] == "catalog_derived"
    assert vd.field_sources["thrust_curve"] == "catalog_derived"
    assert vd.field_sources["torque_to_thrust_m"] == "vehicle_file"
    block = as_results_block(vd)
    assert "components" in block and block["field_sources"]["torque_to_thrust_m"] == "vehicle_file"

def test_vehicle_file_component_validation_errors():
    with pytest.raises(VehicleFileError, match="did you mean|unknown"):
        parse_vehicle_file("propulsion:\n  components:\n    motor: tmotor_mn3508_kv999\n", "v.yaml")
    with pytest.raises(VehicleFileError, match="category|motor"):
        parse_vehicle_file("propulsion:\n  components:\n    motor: holybro_tekko32_f4_45a\n", "v.yaml")
    with pytest.raises(VehicleFileError, match="battery_cells"):
        parse_vehicle_file(
            "propulsion:\n  components:\n    battery: tattu_6s_5000mah_25c\n    battery_cells: 4\n",
            "v.yaml",
        )

def test_derived_sources_preserves_catalog_provenance_in_model_kappa():
    assert "catalog_bench" in SOURCES and "catalog_derived" in SOURCES
    assert GRADES_BY_SOURCE["catalog_derived"] == ("n/a",)
    vd = parse_vehicle_file(
        "propulsion:\n  torque_to_thrust_m: 0.022\n  derived_sources:\n    torque_to_thrust_m: catalog_derived\n",
        "frozen.yaml",
    )
    k = _kappa(vd)
    assert k.source == "catalog_derived"
    assert k.grade == "n/a"

def test_static_catalog_curve_blocked_in_fixed_wing_and_vtol_cruise():
    # Assert fixed_wing.py rejects catalog_derived/catalog_bench thrust_curve for cruise polar,
    # and VTOL cruise context strips hover thrust_curve.
    ...
```

Add focused tests in the same file for:
- `inertia_zz` grade cap (`B` for `catalog_bench`, `C` for `catalog_derived`, uncapped for explicit `vehicle_file`) in `coefficient_block` / `build.py`.
- `vertical.py` grade cap (`C` for `catalog_derived`, `B` for `catalog_bench`) + provenance in `thrust_note`.
- `export/physical.py` emitting a manifest `Note("torque to thrust", ...)` for catalog-sourced $\kappa$ while keeping `Exported.source` tokens intact for `sih.py`.
- `report.py` rendering resolved component IDs and warnings in the generated HTML.

- [ ] **Step 2: Run test to verify it fails**

Run on `192.168.0.74`: `pytest tests/engine/test_vehicle_catalog_integration.py -v`
Expected: FAIL.

- [ ] **Step 3: Implement engine integration across the listed modules**

- `vehicle_file.py`: parse `catalog_files`, `propulsion.components`, `propulsion.pusher`, `propulsion.derived_sources`; load catalog with `catalog_files` (relative to `base_dir`) + `extra_catalogs`; validate IDs/categories/battery_cells consistency; run `solve_propulsion`; apply explicit-wins precedence and record `field_sources`; expose `components`, `field_sources`, `propulsion_warnings` in `as_results_block`.
- `model_file.py`: add `"catalog_bench"` and `"catalog_derived"` to `SOURCES` / `GRADES_BY_SOURCE`.
- `analyzers/model/__init__.py` & `build.py`: update `_kappa(data)` to emit `"catalog_bench"` / `"catalog_derived"` / `"measured"`; cap `inertia_zz` grade at `"B"` (`catalog_bench`) or `"C"` (`catalog_derived`) with explanatory note in `coefficient_block` and `build.py` (and propagate through tailsitter VTOL transfer).
- `analyzers/drag/vertical.py`: check `field_sources.get("thrust_curve")`, cap `catalog_derived` at `"C"` and annotate `thrust_note`.
- `analyzers/drag/fixed_wing.py`: guard powered-cruise fallback with `vd.field_sources.get("thrust_curve", "vehicle_file") == "vehicle_file"`.
- `analyzers/vtol/runner.py` & `analyzers/model/build.py`: strip `thrust_curve` on cruise `VehicleData` copy before running fixed-wing cruise analyzers.
- `export/physical.py` & `vtol_physical.py`: keep `Exported.source` unchanged (`"torque_to_thrust"`), append `Note("torque to thrust", ...)` whenever `co["torque_to_thrust"].source in ("catalog_bench", "catalog_derived")`.
- `report.py`: render resolved propulsion hardware & warnings block when present in `results.vehicle_file`.

- [ ] **Step 4: Run integration & existing engine regression tests remotely**

Run on `192.168.0.74`: `ruff check src tests && pytest tests/engine/test_vehicle_catalog_integration.py tests/engine/test_vehicle.py tests/engine/test_model_file.py tests/engine/test_vertical_drag.py tests/engine/test_fixed_wing_drag.py tests/engine/test_vtol*.py tests/engine/test_export*.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine tests/engine/test_vehicle_catalog_integration.py
git commit -m "Engine: integrate propulsion catalog into vehicle files, model provenance, drag guards, exports, and HTML reports"
```

---

### Task 6: CLI `spectra-flight catalog` & `--catalog` on Vehicle Commands

**Files:**
- Modify: `src/spectra_flight/cli.py`
- Test: `tests/test_cli_catalog.py`

**Interfaces:**
- Consumes: `load_catalog`, `solve_propulsion`, `PropulsionSpec`, `import_apc_dat`, `import_thrust_stand_csv`, `dump_catalog_entries`, `save_user_entry`, `load_vehicle_file(..., extra_catalogs=...)`.
- Produces:
  - `spectra-flight catalog {list,search,show,solve,import-apc,import-csv}` CLI subcommands
  - Repeatable `--catalog PATH` flag on `analyze`, `model`, `validate`, `crash`, `diff` (highest Layer-5 precedence)

- [ ] **Step 1: Write failing CLI tests in `tests/test_cli_catalog.py`**

```python
import json
from pathlib import Path
from spectra_flight.cli import main

def test_cli_catalog_list_search_show_and_solve(capsys):
    assert main(["catalog", "list", "--category", "motor"]) == 0
    assert "tmotor_mn3508_kv580" in capsys.readouterr().out

    assert main(["catalog", "search", "tekko32"]) == 0
    assert "holybro_tekko32_f4_45a" in capsys.readouterr().out

    assert main(["catalog", "show", "apc_10x4.5_mr"]) == 0
    assert "apc_static" in capsys.readouterr().out

    assert main([
        "catalog", "solve", "--motor", "tmotor_mn3508_kv580",
        "--propeller", "apc_15x5.5_mr", "--cells", "6", "--rotors", "4", "--mass-kg", "3.0", "--json",
    ]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["tier"] == "catalog_derived"
    assert data["torque_to_thrust_m"] > 0

def test_cli_catalog_unknown_id_returns_exit_usage(capsys):
    assert main(["catalog", "show", "nonexistent_part"]) == 2
    assert "nonexistent_part" in capsys.readouterr().err

def test_cli_catalog_import_apc_and_extra_catalog_flag(tmp_path: Path, capsys):
    # Import an APC .dat to YAML, then query it via --catalog
    ...
```

- [ ] **Step 2: Run test to verify it fails**

Run on `192.168.0.74`: `pytest tests/test_cli_catalog.py -v`
Expected: FAIL.

- [ ] **Step 3: Wire `catalog` subcommands and `--catalog` flag into `src/spectra_flight/cli.py`**

Add `catalog` parser with subparsers `list`, `search`, `show`, `solve`, `import-apc`, `import-csv` following existing CLI exit codes (`0` OK, `2` usage/CatalogError, `3` internal). Thread repeatable `--catalog` (`action="append", default=[]`) into `load_vehicle_file(path, extra_catalogs=args.catalog)` on `analyze`, `model`, `validate`, `crash`, and `diff`.

- [ ] **Step 4: Run tests remotely to verify pass**

Run on `192.168.0.74`: `ruff check src/spectra_flight/cli.py tests/test_cli_catalog.py && pytest tests/test_cli_catalog.py tests/test_cli.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/cli.py tests/test_cli_catalog.py
git commit -m "CLI: add spectra-flight catalog commands and --catalog flag on vehicle commands"
```

---

### Task 7: Desktop App Propulsion Builder (`VehicleFileForm`)

**Files:**
- Create: `src/spectra_flight/app/propulsion_builder.py`
- Modify: `src/spectra_flight/app/vehicle_form.py`
- Test: `tests/app/test_propulsion_builder.py`

**Interfaces:**
- Consumes: `Catalog`, `load_catalog`, `solve_propulsion`, `PropulsionSpec`, `PropulsionSolution`, `import_apc_dat`, `import_thrust_stand_csv`, `save_user_entry`, `app.theme`.
- Produces:
  - `PropulsionBuilderWidget(QWidget)` with signal `changed`, `freeze_requested(PropulsionSolution)`, methods `components_dict() -> dict`, `pusher_dict() -> dict`, `set_components(data: dict | None, pusher: dict | None)`, `set_vehicle_context(vehicle_type: str | None, rotor_count: int | None, mass_kg: float | None)`, `solution() -> PropulsionSolution | None`, `reload_catalog()`
  - `ImportPartDialog(QDialog)` for importing APC `.dat` or RCbenchmark/Tyto CSV into `user_catalog_dir()`
  - Updated `VehicleFileForm` supporting `catalog_files`, `propulsion.components`, `propulsion.pusher`, `propulsion.derived_sources`, scrollable layout, placeholder preview of derived values, Freeze button, and automatic clearing of `derived_sources[key]` on manual edit.

- [ ] **Step 1: Write failing GUI tests in `tests/app/test_propulsion_builder.py`**

```python
import pytest
from pathlib import Path
from spectra_flight.app.vehicle_form import VehicleFileForm

pytestmark = pytest.mark.gui

def test_propulsion_builder_populates_preview_and_roundtrips_yaml(qtbot, tmp_path: Path):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.edits["mass_kg"].setText("3.0")
    form.edits["propulsion.rotor_count"].setText("4")
    form.builder.set_components({
        "motor": "tmotor_mn3508_kv580",
        "esc": "holybro_tekko32_f4_45a",
        "propeller": "apc_15x5.5_mr",
        "battery_cells": 6,
    }, None)
    assert form.is_valid()
    sol = form.builder.solution()
    assert sol is not None and sol.total_max_thrust_n > 30.0
    out = tmp_path / "quad.yaml"
    assert form._write(out)
    form2 = VehicleFileForm(out)
    qtbot.addWidget(form2)
    assert form2.document()["propulsion"]["components"]["motor"] == "tmotor_mn3508_kv580"
    assert form2.note.text() == ""

def test_freeze_then_manual_edit_clears_derived_source(qtbot):
    form = VehicleFileForm()
    qtbot.addWidget(form)
    form.edits["propulsion.rotor_count"].setText("4")
    form.builder.set_components({
        "motor": "tmotor_mn3508_kv580",
        "propeller": "apc_15x5.5_mr",
        "battery_cells": 6,
    }, None)
    form.freeze_derived_values()
    doc_frozen = form.document()
    assert "components" not in doc_frozen["propulsion"]
    assert doc_frozen["propulsion"]["derived_sources"]["torque_to_thrust_m"] == "catalog_derived"
    # Hand-editing torque_to_thrust_m must clear its derived_sources entry
    form.edits["propulsion.torque_to_thrust_m"].setText("0.0175")
    doc_edited = form.document()
    assert "torque_to_thrust_m" not in doc_edited["propulsion"].get("derived_sources", {})
```

- [ ] **Step 2: Run test remotely to verify it fails**

Run on `192.168.0.74` (`QT_QPA_PLATFORM=offscreen`): `pytest tests/app/test_propulsion_builder.py -v`
Expected: FAIL.

- [ ] **Step 3: Implement `propulsion_builder.py` and update `vehicle_form.py`**

Build `PropulsionBuilderWidget` with obsidian-dark styling (`theme.py`), searchable `QComboBox` + `QCompleter` (`MatchContains`) pickers for Motor, ESC, Propeller, Battery, Cells (S), Voltage override, collapsible Pusher section (shown for `fixed_wing` / `vtol`), live Preview card (tier badge, max thrust, TWR, hover throttle, $\kappa$, current vs motor/ESC limits, propulsion mass subtotal, warning badges), **Freeze derived values** button, and **Import custom part...** button (`ImportPartDialog`).
Update `VehicleFileForm`: wrap content in `QScrollArea`, add `catalog_files` / `components` / `pusher` / `derived_sources` to `_KNOWN` and `_ORDER`, show derived placeholder text when explicit edits are blank, track `_derived_sources: dict[str, str]`, and pop a key from `_derived_sources` whenever the user edits that explicit field (`textEdited` / curve item change).

- [ ] **Step 4: Run GUI tests remotely to verify pass**

Run on `192.168.0.74` (`QT_QPA_PLATFORM=offscreen`): `ruff check src/spectra_flight/app tests/app/test_propulsion_builder.py && pytest tests/app/test_propulsion_builder.py tests/app/test_vehicle_form.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/app/propulsion_builder.py src/spectra_flight/app/vehicle_form.py tests/app/test_propulsion_builder.py
git commit -m "App: add interactive Propulsion Builder, live preview, freeze, and part importer to VehicleFileForm"
```

---

### Task 8: Documentation, Future Development Note & Full Remote Verification

**Files:**
- Modify: `docs/design/design.md` (add completed milestone summary + **Future Development** note: servos, standard airframe kits, and pre-flight full model assembly)
- Modify: `docs/design/2026-12-03-propulsion-catalog.md` (status → `Implemented`)
- Create: `docs/guide/propulsion-catalog.md`
- Modify: `docs/guide/drag-and-model.md`
- Modify: `README.md`
- Modify: `docs/site/index.html`

**Interfaces:**
- Consumes: Final CLI syntax, `vehicle.yaml` schema, and `VehicleFileForm` UI from Tasks 1–7.
- Produces: Up-to-date docs, GitHub Pages feature entry, and Future Development roadmap note.

- [ ] **Step 1: Write `docs/guide/propulsion-catalog.md` and update `design.md`, `drag-and-model.md`, `README.md`, and `docs/site/index.html`**

Include:
- Quickstart `vehicle.yaml` example with `propulsion.components` and explicit override.
- Explanation of Tier 1 (`catalog_bench`) vs Tier 2 (`catalog_derived`) provenance and grade caps (`inertia_zz`, `vertical_drag`).
- Custom catalog overlay locations (`~/.config/spectra-flight/catalog/`, `%APPDATA%/spectra-flight/catalog/`, `SPECTRA_FLIGHT_CATALOG`, `catalog_files`, `--catalog`) and APC `.dat` / RCbenchmark-Tyto CSV import walkthrough.
- Explicit **Future Development** note in `docs/design/design.md` recording:
  - Additional hardware categories: **servos** and **standard airframe kits** (e.g. Holybro X500/S500 reference geometries & mass/inertia priors).
  - **Pre-flight model assembly**: synthesizing an exportable `.model.yaml` (Gazebo/SIH/MATLAB) from catalog components + frame layout prior to first flight, then refining with flight logs.

- [ ] **Step 2: Sync full workspace to `192.168.0.74` and run complete verification suite**

Run on `192.168.0.74`:
- `ruff check src tests`
- `QT_QPA_PLATFORM=offscreen pytest` (entire test suite, zero failures)
Expected: 0 lint errors, all tests PASS.

- [ ] **Step 3: Commit**

```bash
git add docs README.md
git commit -m "Docs: add propulsion catalog guide, GitHub Pages entry, and future-development roadmap note"
```
