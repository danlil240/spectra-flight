# Propulsion Core Component Catalog: Design

**Date:** 2026-12-03
**Status:** Ready for approval
**Covers:** Vehicle setup for flight-log analysis & model ID (multicopters, fixed-wing, VTOL)

## 1. Intent & Why

Setting up a `vehicle.yaml` file today requires hunting through datasheets and manually typing `prop_diameter_m`, `thrust_curve`, and `torque_to_thrust_m` ($\kappa$). In practice, most users leave `thrust_curve` and `torque_to_thrust_m` blank—which leaves yaw inertia (`inertia_zz`) undetermined in `model.yaml` and forces `vertical_drag` onto its lower-confidence joint self-fit fallback.

Most PX4 aircraft are built from widely used off-the-shelf propulsion hardware (T-Motor, Holybro, KDE, SunnySky, Hobbywing, EMAX, BrotherHobby, APC, Gemfan, HQProp, standard LiPo/Li-Ion packs) whose electrical, geometric, and static aerodynamic parameters are published in manufacturer datasheets and public propeller databases.

Adding an offline, versioned, user-extensible **Propulsion Core Component Catalog** with a physics propulsion solver lets users select their actual **motor**, **ESC**, **propeller**, and **battery / cell count** in `vehicle.yaml` (or in the desktop app's vehicle form) and automatically derive `prop_diameter_m`, `thrust_curve`, `torque_to_thrust_m`, electrical/thermal margins, and propulsion mass subtotals—with honest provenance carried all the way into `results.json`, `model.yaml`, HTML reports, and simulator export manifests.

## 2. Goals, Non-Goals & Anti-Goals

### Goals
- Ship a curated, offline, citation-backed YAML catalog of industry-standard **motors**, **ESCs**, **propellers**, **batteries**, and **published manufacturer static bench combos**.
- Resolve `propulsion.components` (and optional `propulsion.pusher` for fixed-wing / VTOL) declaratively when loading `vehicle.yaml`, using:
  1. Published bench-test combo tables when an exact motor + propeller match exists.
  2. A coupled steady-state motor + ESC + propeller + battery electromechanical solver for arbitrary combinations.
- Preserve **explicit-wins precedence**: any explicit `prop_diameter_m`, `thrust_curve`, or `torque_to_thrust_m` written in `vehicle.yaml` always overrides catalog-derived values.
- Track honest provenance (`vehicle_file` vs `catalog_bench` vs `catalog_derived`) through `VehicleData`, `results.json`, `model.yaml`, `vertical_drag`, HTML reports, and export manifests.
- Support user-extensible local catalogs (user config dir, `SPECTRA_FLIGHT_CATALOG`, and per-vehicle `catalog_files`) plus offline importers for **APC `.dat` (`PER3_*.dat`)** propeller files and **RCbenchmark / Tyto Robotics CSV** thrust-stand logs.
- Provide both a searchable **Propulsion Builder** in `VehicleFileForm` (with live thrust/TWR/current preview, compatibility warnings, and a **Freeze derived values** action) and a headless `spectra-flight catalog` CLI.
- Record deferred scope (**servos & standard airframe kits**, and **pre-flight full model assembly**) in [design.md](design.md) for future milestones.

### Non-Goals (deferred to future milestones)
- Servos, flight controllers, sensors, and full airframe kits (e.g., Holybro X500 geometry/inertia presets).
- Pre-flight `.model.yaml` synthesis without flight logs.
- Advance-ratio / forward-flight rotor aerodynamics ($C_T(J, \mu)$) or dynamic motor thermal states.
- Runtime web scraping or online database syncing (the tool stays 100% offline).
- Employer-specific or proprietary components (public COTS hardware only).

### Anti-Goals
- Presenting a catalog estimate as a bench-measured or flight-identified value (catalog $\kappa$ must never be labeled `source: measured` in `model.yaml`).
- Fabricating datasheet values: missing optional parameters stay `null` rather than invented numbers.
- Breaking existing `vehicle.yaml` files or forcing catalog usage when a user prefers raw numeric fields.

## 3. Constraints

- **Offline-first:** No network calls at runtime; all bundled catalog YAML ships inside `src/spectra_flight/engine/catalog/data/` and loads via `importlib.resources`.
- **Zero new dependencies:** Uses only existing core dependencies (`numpy`, `scipy`, `pyyaml`, and `PySide6` in `[app]`).
- **Strict validation:** Follows `vehicle_file.py` conventions (`CatalogError` / `VehicleFileError` naming the file, key, and reason).
- **Backward compatibility:** Existing `vehicle.yaml` files and `model.yaml` (`version: 2`) remain valid; `model_file.py` adds two provenance tags to `SOURCES` without bumping the schema version.
- **Fast load:** Catalog loads lazily on first lookup and caches in memory (sub-20 ms for ~100 entries).

## 4. Approaches Considered

| Approach | Summary | Trade-off |
|---|---|---|
| **A. Stamp-only preset helper** | UI/CLI calculator computes raw numbers and stamps them into `vehicle.yaml` with no catalog IDs stored. | Zero schema changes, but loses hardware provenance, cannot recompute on 4S→6S pack swaps, and cannot distinguish catalog estimates from bench tests. |
| **B. Declarative references + offline physics resolver *(Chosen)*** | `vehicle.yaml` optionally references catalog IDs under `propulsion.components`; loader resolves unset fields from bench tables or the coupled electromechanical solver with explicit overrides always winning. | Clean self-documenting YAML, instant recomputation on pack/prop changes, honest provenance into `model.yaml` & exports, plus an optional "Freeze" action for standalone files. |
| **C. Online sync + local cache** | Runtime downloader pulling live specs from manufacturer sites. | Rejected: violates `design.md`'s hard offline constraint and creates reproducibility/scraper fragility. |

Daniel selected **Approach B**.

## 5. Catalog Data Model & Extensibility

### 5.1 Bundled Files & User Overlay Precedence
Bundled catalog files live under `src/spectra_flight/engine/catalog/data/`:
- `motors.yaml`
- `escs.yaml`
- `propellers.yaml`
- `batteries.yaml`
- `combos.yaml`

Each YAML file has top-level keys:
```yaml
format: spectra-flight-catalog
version: 1
entries:
  - id: ...
```
(`combos.yaml` uses `category: bench_combo` entries in the same structure, so a single loader handles both bundled files and mixed user YAML files.)

**Overlay precedence (lowest → highest; higher overrides same `id`):**
1. Bundled package catalog (`engine/catalog/data/*.yaml`).
2. User config catalog directory:
   - Linux/macOS: `${XDG_CONFIG_HOME:-~/.config}/spectra-flight/catalog/` (`*.yaml`, `*.yml`, sorted by name)
   - Windows: `%APPDATA%/spectra-flight/catalog/` (fallback `~/.config/spectra-flight/catalog/`)
3. Environment variable `SPECTRA_FLIGHT_CATALOG` (`os.pathsep`-delimited list of files or directories).
4. `catalog_files` declared in `vehicle.yaml` (resolved relative to the vehicle file's parent directory, in listed order).
5. Explicit CLI `--catalog PATH` (repeatable; highest precedence so a CLI run can override a part without editing `vehicle.yaml`) *(Claude's call)*.

Missing optional overlay directories (layers 2–3) are silently skipped; an explicitly named file in `catalog_files` or `--catalog` that does not exist or fails schema validation raises `CatalogError` / `VehicleFileError`.

### 5.2 Component IDs & Aliases
- Canonical IDs are lowercase ASCII slugs: `<brand>_<model>`, e.g. `tmotor_mn3508_kv580`, `holybro_2216_kv920`, `holybro_tekko32_f4_45a`, `apc_10x4.5_mr`, `tattu_6s_5000mah_25c`.
- Each entry may declare `aliases: [...]` (case-insensitive lookup). Duplicate canonical IDs within the same layer raise `CatalogError`; duplicate aliases within the same layer raise `CatalogError`.

### 5.3 Entry Schemas

Common fields on every entry:
- `id` (str, required), `category` (`motor` | `esc` | `propeller` | `battery` | `bench_combo`, required)
- `brand` (str, required), `model` (str, required) — for `bench_combo`, optional (auto-labeled from motor + prop if omitted)
- `source_note` (str, required — datasheet/database citation, e.g. `"T-Motor MN3508 KV580 official datasheet"`)
- `source_url` (str, optional)
- `aliases` (list[str], optional), `tags` (list[str], optional, e.g. `["multicopter", "px4"]`, `["fpv"]`, `["fixed_wing"]`)

#### Motor (`category: motor`)
- Required:
  - `kv_rpm_v` (float > 0): velocity constant $K_v$ [RPM/V]
  - `max_current_a` (float > 0): maximum rated current [A]
  - `mass_g` (float > 0): motor mass (excluding prop) [g]
- Optional (omitted / `null` when unpublished on official datasheets; never fabricated):
  - `resistance_ohm` (float > 0): equivalent DC winding resistance $R_m$ [$\Omega$] used in $V_m = R_m I + K_e \Omega$ (matches standard manufacturer phase-to-phase DC resistance spec; required for Tier 2 physics solve)
  - `no_load_current_a` (float $\ge 0$): no-load current $I_0$ [A] (required for Tier 2 physics solve)
  - `no_load_voltage_v` (float > 0, default `10.0`)
  - `max_continuous_current_a` (float > 0)
  - `max_power_w` (float > 0)
  - `cells_min` (int $\ge 1$), `cells_max` (int $\ge$ `cells_min`)
  - `stator_mm` (str, e.g. `"3508"`), `poles` (int, even $\ge 2$)
  - `rotor_inertia_kg_m2` (float > 0): optional bell rotational inertia

#### ESC (`category: esc`)
- Required:
  - `max_current_a` (float > 0): continuous current rating [A]
  - `cells_min` (int $\ge 1$), `cells_max` (int $\ge$ `cells_min`)
  - `mass_g` (float > 0)
- Optional:
  - `burst_current_a` (float $\ge$ `max_current_a`)
  - `resistance_ohm` (float $\ge 0$, default `0.005`): effective MOSFET/trace resistance [$\Omega$]
  - `efficiency` (float in `(0.5, 1.0]`, default `0.95`): switching efficiency $\eta_e$
  - `delay_s` (float $\ge 0$): command transport delay [s]
  - `protocols` (list[str], e.g. `["DShot600", "PWM"]`)
  - `active_braking` (bool)
  - `telemetry` (bool)

#### Propeller (`category: propeller`)
- Required:
  - `diameter_in` (float > 0): propeller diameter [in]; SI diameter $D = 0.0254 \times \text{diameter\_in}$
  - `pitch_in` (float > 0): nominal pitch [in]
  - `blades` (int $\ge 2$)
- Optional (omitted / `null` when unavailable; never fabricated):
  - `ct0` (float > 0): static thrust coefficient $C_{T0}$ in $T = C_{T0} \rho n^2 D^4$ ($n$ in rev/s)
  - `cq0` (float > 0): static torque coefficient $C_{Q0}$ in $Q = C_{Q0} \rho n^2 D^5$ (note $C_{Q0} = C_{P0} / (2\pi)$). May come directly from APC/UIUC/torque-stand data, or from a documented electrical-power back-calculation on an official manufacturer bench table paired with a full-spec motor:
    $$P_{\text{mech}} \approx \eta_{\text{esc}}\, P_{\text{elec}} - I^2 R_m - V I_0, \qquad Q = \frac{P_{\text{mech}}}{\Omega}, \qquad C_{Q0} = \frac{Q}{\rho\, n^2 D^5}$$
    (using $\eta_{\text{esc}} = 0.95$, tagged `coeff_source: bench_electrical_fit` with citation to the source table).
  - `coeff_source` (str, required whenever `ct0` or `cq0` is set: `apc_static`, `uiuc_tunnel`, `bench_torque`, `bench_electrical_fit`, `datasheet`)
  - `mass_g` (float > 0)
  - `material` (str: `carbon`, `nylon`, `glass_nylon`, `polycarbonate`, `wood`)
  - `folding` (bool, default `false`)
  - `max_rpm` (float > 0)
  - `max_tip_mach` (float in `(0.3, 0.95]`, default `0.70`)

#### Battery (`category: battery`)
- Required:
  - `chemistry` (`lipo` | `lihv` | `liion`)
  - `cells_s` (int $\ge 1$)
  - `capacity_mah` (float > 0)
  - `mass_g` (float > 0)
- Optional:
  - `c_rating` (float > 0)
  - `max_discharge_a` (float > 0; if omitted and `c_rating` given, derived as `c_rating * capacity_mah / 1000`)
  - `internal_resistance_mohm` (float $\ge 0$): total pack $R_{\text{batt}}$ [m$\Omega$]
  - `nominal_cell_v` (float > 0; defaults: `3.70` LiPo, `3.80` LiHV, `3.60` Li-Ion)
  - `full_cell_v` (float > 0; defaults: `4.20` LiPo, `4.35` LiHV, `4.20` Li-Ion)

#### Published Bench Combo (`category: bench_combo`)
- Required:
  - `motor_id` (str — must resolve to a `motor` entry)
  - `propeller_id` (str — must resolve to a `propeller` entry)
  - `voltage_v` (float > 0): test voltage [V]
  - `points` (list of $\ge 2$ mappings, strictly ascending `throttle` in `[0, 1]`):
    - Required per point: `throttle` (float in `[0, 1]`), `thrust_n` (float $\ge 0$)
    - Optional per point: `current_a` ($\ge 0$), `rpm` ($\ge 0$), `torque_nm` ($\ge 0$), `power_w` ($\ge 0$)
- Optional:
  - `esc_id` (str)
  - `rho_kg_m3` (float > 0, default `1.225`)

## 6. Physics Propulsion Solver

Implemented in `src/spectra_flight/engine/catalog/solver.py`. Pure NumPy/stdlib, deterministic, zero I/O.

### 6.1 Operating Voltage & Air Density
- Air density $\rho$ defaults to sea-level ISA $\rho_0 = 1.225\text{ kg/m}^3$ (overridable in CLI `catalog solve --rho`).
- Operating pack voltage $V_{\text{oc}}$ resolution priority:
  1. Explicit `voltage_v` in `propulsion.components`
  2. Referenced `battery` entry: `cells_s * nominal_cell_v` (also supplies `R_batt` and `max_discharge_a`)
  3. Explicit `battery_cells` integer: `battery_cells * 3.70` V (LiPo nominal)
  4. Fallback when none given: midpoint of motor's `[cells_min, cells_max]` $\times 3.70$ V (or `4 * 3.70 = 14.8 V` if motor omits cell limits), emitting a clear warning that pack voltage was assumed.

### 6.2 Two-Tier Resolution

**Tier 1 — Published Bench Combo (`catalog_bench`):**
- Searches all `bench_combo` entries matching `(motor_id, propeller_id)` (preferring exact `esc_id` if given, then closest `voltage_v`).
- Accepted if `|V_oc - combo.voltage_v| / combo.voltage_v <= 0.15`:
  - Within ±2%: uses published `(throttle, thrust_n)` points directly (density-scaled by $\rho / \rho_{\text{combo}}$).
  - Between 2% and 15%: scales static thrust by $(V_{\text{oc}} / V_{\text{combo}})^2 \cdot (\rho / \rho_{\text{combo}})$ and current by $(V_{\text{oc}} / V_{\text{combo}})^2$ with an explicit note in the solution summary.
- `torque_to_thrust_m` ($\kappa$):
  - If $\ge 2$ bench points at `throttle >= 0.4` with `thrust_n > 0` include `torque_nm > 0`, takes the median of `torque_nm / thrust_n` with provenance `catalog_bench`.
  - Otherwise derives $\kappa = (C_{Q0} / C_{T0}) \cdot D$ from the propeller entry with provenance `catalog_derived`.

**Tier 2 — Coupled Electromechanical Solver (`catalog_derived`):**
Used whenever no compatible `bench_combo` matches (or when explicitly requested via `--physics-only` in `catalog solve`):
- Motor constants:
  $$K_e = K_t = \frac{60}{2\pi K_v}$$
- Propeller static load constants:
  $$k_T = \frac{C_{T0}\,\rho\, D^4}{(2\pi)^2}, \qquad k_Q = \frac{C_{Q0}\,\rho\, D^5}{(2\pi)^2}$$
- Effective series resistance per motor at duty cycle $u \in (0, 1]$ with $N = \text{rotor\_count}$ (default `1` if unknown), ESC resistance $R_{\text{esc}}$ (default `0.005` $\Omega$), ESC efficiency $\eta_e$ (default `0.95`), and battery internal resistance $R_{\text{batt}}$ (default `0` $\Omega$):
  $$R_{\text{tot}}(u) = R_m + R_{\text{esc}} + \frac{N\, u^2\, R_{\text{batt}}}{\eta_e}$$
- Steady-state torque equilibrium $K_t(I_m - I_0) = k_Q \Omega^2$ with $u V_{\text{oc}} = R_{\text{tot}}(u) I_m + K_e \Omega$ yields the quadratic:
  $$k_Q \Omega^2 + \frac{K_t K_e}{R_{\text{tot}}(u)}\Omega - K_t\!\left(\frac{u V_{\text{oc}}}{R_{\text{tot}}(u)} - I_0\right) = 0$$
  For $u V_{\text{oc}} / R_{\text{tot}}(u) \le I_0$, $\Omega = 0$; otherwise $\Omega(u)$ is the unique positive root:
  $$T(u) = k_T \Omega(u)^2, \quad Q(u) = k_Q \Omega(u)^2, \quad I_m(u) = \frac{u V_{\text{oc}} - K_e \Omega(u)}{R_{\text{tot}}(u)}, \quad P_{\text{elec}}(u) = V_b(u)\frac{u I_m(u)}{\eta_e}$$
- Evaluated on the standard throttle grid `(0.0, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)` to produce `thrust_curve` (strictly ascending throttle, `(0.0, 0.0)` included).
- Static torque-to-thrust ratio (when both `prop.ct0` and `prop.cq0` are present):
  $$\kappa = \frac{Q}{T} = \frac{C_{Q0}}{C_{T0}} D \quad [\text{m}]$$
  with provenance `catalog_derived` (and carrying `prop.coeff_source` in the note, e.g. `apc_static` vs `bench_electrical_fit`).
- **Partial-spec graceful degradation:**
  - If a motor omits `resistance_ohm` or `no_load_current_a`, or a propeller omits `ct0` or `cq0`, **Tier 1 `bench_combo` lookup still succeeds** whenever a compatible bench table exists (providing `thrust_curve`, `prop_diameter_m`, mass rollup, and electrical warnings).
  - If no compatible `bench_combo` exists and required Tier 2 fields are missing, the solver cleanly declines to synthesize `thrust_curve` (leaving `thrust_curve = ()`), still populates `prop_diameter_m` (and `torque_to_thrust_m` if `ct0`/`cq0` are present), and emits a clear diagnostic warning naming the missing datasheet parameter(s).
  - Propeller-only partial resolution: if a `vehicle.yaml` specifies *only* `propulsion.components.propeller` (no motor), the resolver still populates `prop_diameter_m` and (when `ct0`/`cq0` are present) `torque_to_thrust_m` (`catalog_derived`) without fabricating a `thrust_curve`.

### 6.3 Compatibility Diagnostics & Mass Rollup
The solver returns structured `warnings: tuple[str, ...]` (non-blocking, informational — never rejects a valid `vehicle.yaml`):
- **Motor over-current:** $I_m(1.0) > I_{\max,\text{motor}}$ (or continuous rating note if between continuous and burst).
- **ESC over-current:** $I_m(1.0) > I_{\max,\text{esc}}$.
- **Cell-count mismatch:** resolved `cells_s` outside motor or ESC `[cells_min, cells_max]`.
- **Tip Mach limit:** $v_{\text{tip}}(1.0) = \Omega(1.0) D / 2 > \text{max\_tip\_mach} \times 343\text{ m/s}$ (or `rpm > max_rpm`).
- **Battery discharge limit:** $N \cdot I_b(1.0) > I_{\max,\text{batt}}$.
- **Thrust-to-weight / hover margin (when `mass_kg` and `rotor_count` are known):** warns if total max thrust / weight $< 1.8$ (multicopter) or hover throttle $> 0.65$.

**Component mass rollup:** computes `propulsion_mass_kg` = $(N(m_{\text{motor}} + m_{\text{esc}} + m_{\text{prop}}) + m_{\text{batt}}) / 1000$ (plus pusher components if present) for display in CLI and GUI. Never silently overwrites `mass_kg` (because airframe, avionics, and payload mass are unknown to the propulsion catalog).

## 7. Vehicle File, Engine & Provenance Integration

### 7.1 `vehicle.yaml` Schema Extension
All additions are optional; existing `vehicle.yaml` files remain 100% valid.

```yaml
vehicle: quad_x500
type: multicopter
mass_kg: 2.10
catalog_files:               # optional: extra local component YAML files (relative to this file)
  - ./custom_parts.yaml
propulsion:
  rotor_count: 4
  components:
    motor: holybro_2216_kv920
    esc: holybro_tekko32_f4_45a
    propeller: apc_10x4.5_mr
    battery: tattu_4s_5000mah_25c   # optional (or use battery_cells: 4)
    battery_cells: 4                # optional; must agree with battery.cells_s if both given
    voltage_v: 14.8                 # optional explicit nominal voltage override
  pusher:                           # optional (fixed-wing / VTOL pusher; separate from lift rotors)
    motor: tmotor_at2820_kv1050
    esc: hobbywing_platinum_60a_v4
    propeller: apc_11x7_e
    count: 1
    battery: tattu_6s_5000mah_25c   # optional; defaults to components.battery / battery_cells
  # Optional persisted provenance written by "Freeze derived values" (cleared when edited by hand):
  # derived_sources:
  #   prop_diameter_m: catalog_derived
  #   thrust_curve: catalog_bench
  #   torque_to_thrust_m: catalog_derived
  # Explicit fields below ALWAYS override catalog-derived values:
  # prop_diameter_m: 0.254
  # thrust_curve: [...]
  # torque_to_thrust_m: 0.016
```

Rules enforced by `parse_vehicle_file`:
- Unknown component IDs raise `VehicleFileError` naming the file, key, and closest catalog matches (`did you mean ...?`).
- Category mismatch (e.g. putting an ESC ID under `motor`) raises `VehicleFileError`.
- If both `battery` and `battery_cells` are given and disagree, raises `VehicleFileError`.
- `pusher` solves independently and is stored on `VehicleData.pusher_solution` (for fixed-wing / VTOL reporting, mass rollup, and compatibility warnings); it does **not** overwrite multicopter/VTOL hover lift-rotor fields (`prop_diameter_m`, `thrust_curve`, `torque_to_thrust_m`), nor does it populate `VehicleData.thrust_curve` for fixed-wing cruise *(Claude's call: static $V=0$ thrust curves systematically overestimate cruise thrust by 30–60% and would corrupt powered-cruise polar fits)*.
- `derived_sources` *(Claude's call)*: optional mapping from `{"prop_diameter_m", "thrust_curve", "torque_to_thrust_m"}` to `{"catalog_bench", "catalog_derived"}`, written by the GUI's **Freeze derived values** action so frozen standalone YAML files still carry honest provenance into `model.yaml` and `vertical_drag`. Editing a frozen field by hand in the form removes its entry from `derived_sources` so user-measured edits become `vehicle_file` (`measured`).

### 7.2 `VehicleData` & Downstream Consumers
- `VehicleData` keeps all existing fields populated with resolved values (`prop_diameter_m`, `thrust_curve`, `torque_to_thrust_m`), so `drag`, `vertical_drag`, `power_curve`, `rotors`, `model`, and `validation` work seamlessly.
- New fields on `VehicleData`:
  - `catalog_files: tuple[str, ...] = ()`
  - `components: PropulsionComponents | None = None`
  - `pusher_components: PropulsionComponents | None = None`
  - `field_sources: dict[str, str]` (default empty; keys `"prop_diameter_m"`, `"thrust_curve"`, `"torque_to_thrust_m"` → `"vehicle_file"` | `"catalog_bench"` | `"catalog_derived"`)
  - `propulsion_solution: PropulsionSolution | None = None`
  - `pusher_solution: PropulsionSolution | None = None`
- `load_vehicle_file(path, *, extra_catalogs=())` and `parse_vehicle_file(text, source, *, base_dir=None, extra_catalogs=())` accept optional extra catalog paths (default empty so all existing callers stay unchanged) *(Claude's call)*.
- **`model_file.py`, `analyzers/model/__init__.py` & `analyzers/model/build.py`:**
  - Extend `SOURCES` with `"catalog_bench"` and `"catalog_derived"`, both mapped to `GRADES_BY_SOURCE = ("n/a",)`.
  - `_kappa(data)` checks `data.field_sources.get("torque_to_thrust_m", "vehicle_file")`:
    - `"vehicle_file"` → `source="measured"` (preserves existing behavior for hand-entered bench values).
    - `"catalog_bench"` → `source="catalog_bench"`, note names the bench combo (`"from catalog bench table (motor + prop)"`).
    - `"catalog_derived"` → `source="catalog_derived"`, note names the propeller ID and notes that a thrust-stand measurement refines yaw inertia.
  - **Downstream `inertia_zz` grading *(Claude's call)*:** Because `identified_inertia` treats $\kappa$ as exact in its bootstrap CI, cap `inertia_zz` grade at **B** when $\kappa$ is `catalog_bench` and at **C** when $\kappa$ is `catalog_derived` (while keeping explicit `measured` uncapped), and append the $\kappa$ provenance note to `inertia_zz` in both `model.yaml` and single-log `results.model` (plus cruise `inertia_xx` for tailsitter VTOLs via the existing transfer).
- **`analyzers/drag/vertical.py` *(Claude's call)*:**
  - When `thrust_curve` comes from `catalog_bench`, keeps max **Grade B** with `thrust_note` citing the bench combo.
  - When `thrust_curve` comes from `catalog_derived`, caps at **Grade C** with `thrust_note` explaining it rests on a physics-solved catalog static curve.
- **`analyzers/drag/fixed_wing.py` & VTOL cruise guard *(Claude's call)*:**
  - Powered-cruise drag polar fallback in `fixed_wing.py` only accepts `thrust_curve` when `field_sources.get("thrust_curve", "vehicle_file") == "vehicle_file"` (blocking static $V=0$ catalog curves from biasing cruise `L/D_max` / `CD0`).
  - VTOL cruise pass (`analyzers/vtol/runner.py` and `analyzers/model/build.py`) strips hover lift-rotor `thrust_curve` from the cruise context so hover propulsion never leaks into fixed-wing cruise drag.
- **`export/physical.py` / `vtol_physical.py` / `sih.py` / `gazebo.py` / `matlab.py` *(Claude's call)*:**
  - Keep `Exported.source` token format intact (`"torque_to_thrust"`, preserving `sih.py`'s comma-split parser), and emit an explicit `Note("torque to thrust", ...)` in `notes` (manifest caveats) whenever `co["torque_to_thrust"].source in ("catalog_bench", "catalog_derived")`, naming the exact provenance and hardware ID.
- **`as_results_block(data)` & `report.py`:** serialize `components`, `field_sources`, and `propulsion_warnings` in `results.json` (`vehicle_file` block) and render the resolved hardware list & warnings in the standalone HTML report.

## 8. Curated Starter Catalog

Target ~70–85 real, well-known COTS components + ~15–20 official manufacturer static bench combo tables, all sourced from public manufacturer datasheets and public APC / UIUC static propeller data:

- **Motors (~24):**
  - PX4 / Commercial multirotor: Holybro 2216 KV920, Holybro 2216 KV880, T-Motor MN3508 KV580 / KV700, T-Motor MN4014 KV330 / KV400, T-Motor MN5008 KV340, T-Motor U5 KV400, T-Motor U8 II KV100, T-Motor Antigravity 4004 KV300, T-Motor Antigravity 6007 II KV160, KDE2315XF-885, KDE3510XF-475, KDE4215XF-465, SunnySky X2212 KV980, SunnySky X3508S KV580, DJI E310 2312 KV960
  - 5"–7" FPV / agile: EMAX ECO II 2207 KV1900 / KV2400, BrotherHobby Avenger 2806.5 KV1300, T-Motor F60 Pro IV KV1750 / KV2550, T-Motor F40 Pro IV KV1950
  - Fixed-wing / VTOL pusher: T-Motor AT2820 KV1050, T-Motor AT3520 KV550, SunnySky X2820 KV800, KDE2814XF-515
- **ESCs (~16):**
  - Holybro Tekko32 F4 45A, Holybro Tekko32 F4 Metal 65A, Holybro BLHeli_S 20A, Hobbywing XRotor Micro 40A / 60A, Hobbywing XRotor Pro 40A / 80A, Hobbywing Platinum 60A V4, T-Motor Flame 60A HV / 80A HV, T-Motor Alpha 40A LV / 60A HV, T-Motor F55A Pro II, KDE-UAS35HVC / KDE-UAS55HVC, Zubax Myxa
- **Propellers (~26):**
  - APC Thin Electric / MR / SF (published APC static $C_{T0}, C_{P0}$): `8x4.5 MR`, `9x4.5 MR`, `10x4.5 MR`, `10x4.7 SF`, `11x4.7 SF`, `12x4.5 MR`, `13x4.5 MR`, `14x4.7 SF`, `15x5.5 MR`, `10x5 E`, `11x7 E`, `12x6 E`, `13x6.5 E`
  - T-Motor Carbon Fiber: `P13x4.4`, `P15x5`, `P16x5.4`, `P18x6.1`, `P22x6.6`, `G28x9.2`
  - Holybro / PX4 X500: `1045` (10x4.5)
  - 5"–7" FPV: Gemfan Hurricane 51466 (3-blade), HQProp Ethix S5 5x4x3, HQProp DP 7x4x3, Gemfan 7040 (3-blade)
- **Batteries (~12):**
  - Standard LiPo & Li-Ion reference packs: 3S 2200mAh, 4S 1500mAh FPV, 4S 4000mAh / 5000mAh, 6S 1300mAh FPV, 6S 4500mAh / 6000mAh / 10000mAh / 16000mAh, 6S 4200mAh Molicel P42A Li-Ion, 12S 16000mAh / 22000mAh
- **Bench Combos (~16):**
  - Published static thrust/current/RPM tables for flagship pairings (Holybro 2216+1045 4S, T-Motor MN3508 KV580+P15x5 6S, MN4014 KV330+P16x5.4 6S, U5 KV400+P15x5 6S, U8 II KV100+G28x9.2 12S, Antigravity 4004+P15x5 6S, KDE2315XF+10x4.5 4S, KDE3510XF+15x5 6S, EMAX ECO II 2207 KV1900+51466 6S, T-Motor AT2820+11x7 4S, etc.)

A dedicated catalog validation test suite verifies every bundled entry on every CI run (valid schema, zero duplicate IDs/aliases, valid foreign keys in `combos.yaml`, positive physical bounds, realistic $\kappa / D = C_{Q0}/C_{T0} \in [0.004, 0.04]$, monotone throttle curves, and non-empty `source_note`).

## 9. Offline Importers (`engine/catalog/importers.py`)

1. **APC Propeller `.dat` importer (`import_apc_dat`):**
   - Parses standard APC `PER3_*.dat` performance files (`PROP RPM = ...` blocks).
   - Extracts static (`V = 0.0`) rows for $C_T$ and $C_P$, converts $C_{Q0} = C_{P0} / (2\pi)$, computes median $(C_{T0}, C_{Q0})$ across the normal operating RPM blocks (ignoring lowest idle block), and parses diameter/pitch/variant from the header/filename.
   - Emits a schema-valid `propeller` catalog YAML entry.
2. **RCbenchmark / Tyto Robotics CSV importer (`import_thrust_stand_csv`):**
   - Accepts CSV exports from RCbenchmark Series 1520/1580/1585 and Tyto Flight Stand (auto-detecting header aliases for ESC signal µs or throttle, thrust in N / kgf / gf, torque in N·m, voltage in V, current in A, electrical/optical RPM).
   - Maps ESC PWM µs (configurable `--pwm-min`/`--pwm-max`, default 1000–2000 µs) to throttle `[0, 1]`, bins/sorts ascending throttle steps, removes idle zero-thrust duplicates, and emits a schema-valid `bench_combo` YAML entry.

## 10. CLI Surface (`spectra-flight catalog` & `--catalog`)

```bash
spectra-flight catalog list [--category motor|esc|propeller|battery|combo] [--tag TAG] [--catalog PATH]
spectra-flight catalog search QUERY [--category ...] [--catalog PATH]
spectra-flight catalog show ID [--catalog PATH]
spectra-flight catalog solve --motor ID --propeller ID [--esc ID] [--battery ID | --cells N | --voltage V] \
                             [--rotors N] [--mass-kg KG] [--rho RHO] [--physics-only] [--json] [--catalog PATH]
spectra-flight catalog import-apc FILE.dat [--id ID] [--blades N] [--out FILE.yaml]
spectra-flight catalog import-csv FILE.csv --motor ID --propeller ID [--esc ID] [--voltage V] \
                                  [--pwm-min 1000] [--pwm-max 2000] [--out FILE.yaml]
```

Existing commands that accept `--vehicle` (`analyze`, `model`, `validate`, `crash`, `diff`) also accept repeatable `--catalog PATH` flags passed into `load_vehicle_file` *(Claude's call)*.

Exit codes match existing CLI conventions: `0` success, `2` usage/validation/unknown-ID error, `3` internal error.

## 11. Desktop App UI (`VehicleFileForm`)

- Wrap the form body in a `QScrollArea` so adding the Propulsion Builder stays comfortable on standard 1080p screens.
- Inside the **Propulsion** group box, add a **Standard Hardware (Propulsion Catalog)** panel above the raw numeric fields:
  - Searchable editable `QComboBox` (with `QCompleter` substring filtering) for **Motor**, **ESC**, **Propeller**, and **Battery** (plus an integer spin/edit for **Cells (S)** and optional **Voltage [V]** override).
  - For `fixed_wing` and `vtol` vehicle types, reveal a collapsible **Pusher propulsion** sub-panel with Motor / ESC / Propeller / Count pickers.
  - **Live Propulsion Preview card** (obsidian-dark styled): shows resolved source badge (`Bench table` vs `Physics solver`), prop diameter, max thrust (per rotor & total), hover throttle & TWR (when `mass_kg` & `rotor_count` are entered), derived $\kappa$ (`torque_to_thrust_m`), full-throttle current vs motor/ESC ratings, propulsion mass subtotal, and inline warning pills if any compatibility diagnostic fires.
  - When a numeric field (`prop_diameter_m`, `torque_to_thrust_m`, `thrust_curve`) is left blank while components are selected, display the catalog-derived value clearly as placeholder / read-only preview hint; typing into the field overrides it immediately.
  - **"Freeze derived values"** button: copies catalog-derived `prop_diameter_m`, `thrust_curve`, and `torque_to_thrust_m` into the explicit fields, clears `components` so the file becomes standalone, and writes `propulsion.derived_sources` so catalog provenance is preserved until a field is edited by hand *(Claude's call)*.
  - **"Import custom part..."** button: opens a lightweight dialog to import an APC `.dat` or thrust-stand CSV directly into the user's local catalog directory and immediately refreshes the dropdowns.
- Update `VehicleFileForm._KNOWN` and `dump_vehicle_file` so `catalog_files`, `propulsion.components`, `propulsion.pusher`, and `propulsion.derived_sources` round-trip cleanly without triggering "Not shown here, and dropped on save".

## 12. Left to the Builder

- Exact throttle grid interpolation / monotonic cleanup details when bench tables have slightly noisy idle rows.
- Exact UI layout polish (spacing, badge colors matching `app/theme.py` obsidian palette) and keyboard shortcuts inside `VehicleFileForm`.
- Exact wording of CLI table formatting and help text.
- Documentation updates: add a **Propulsion Catalog** section to `docs/guide/drag-and-model.md` (or dedicated `docs/guide/propulsion-catalog.md`), update `docs/site/index.html`, and add the **Future Development** note (servos, standard airframe kits, and pre-flight full model assembly) to `docs/design/design.md`.
