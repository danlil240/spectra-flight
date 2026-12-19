# Propulsion Hardware Catalog

`spectra-flight` ships with a curated, **100% offline** library of widely used COTS propulsion
hardware—**brushless motors**, **ESCs**, **propellers**, **LiPo / Li-Ion batteries**, and
**published manufacturer static bench tables**—so you can assemble a `vehicle.yaml` in seconds
instead of hand-typing propeller diameters, thrust curves, and torque-to-thrust ratios.

---

## Using the catalog in the desktop app (`spectra-flight-app`)

1. Open the Vehicle form from the Welcome screen (**Vehicle & Propulsion**), the main toolbar
   (**Vehicle**), the flight header **`Vehicle:`** chip menu (**Edit / Create vehicle &
   propulsion...**), or **File → Edit vehicle file...**.
2. In the **Propulsion** section (right below **Vehicle**):
   - **One-click bench combos:** Pick any published manufacturer bench setup from the **Bench
     combo** bar (searchable by brand, model, voltage, or thrust) to auto-populate motor,
     propeller, ESC (when specified), and pack power—keeping an existing compatible battery within
     ±15%, or setting nominal cells / exact bench voltage (e.g. `47.0 V` for 12S full-charge bench
     data) without false cell-range warnings.
   - **Searchable, sortable Catalog Browser:** Click **Browse Catalog...** (or any row's **`...`**
     button) to open the tabbed **Propulsion Hardware Catalog** dialog (**Bench Combos**,
     **Motors**, **ESCs**, **Propellers**, **Batteries**) with multi-token search, role filter
     chips (`All`, `Multicopter`, `Fixed-Wing`, `VTOL`, `FPV`, `Heavy Lift`), numeric column
     sorting, and **Compatible with current selection** (filters motors/ESCs/batteries by active
     cells or voltage bounds, runs physics-solver overload checks on propellers, and pins
     `★ Bench` matches to the top).
   - **Spec-rich inline dropdowns:** Every component dropdown displays key specs inline (KV, cell
     range, max amps, diameter×pitch, capacity, mass) and supports substring typing while ignoring
     accidental mouse-wheel scroll picking as you scroll the form.
3. For fixed-wing and VTOL aircraft (`Type = fixed-wing` or `vtol`), a **Pusher propulsion**
   sub-panel appears automatically with its own **Browse Pusher...** / **`...`** buttons (hiding
   the shared **Batteries** tab and applying picks exclusively to pusher fields without touching
   main lift rotors).
4. Watch the live preview card for the solver-tier pill (**Bench Table**, **Physics Solver**, or
   **Partial Specs**), 4 KPI tiles (**Max Thrust**, **TWR / Hover**, **Peak Current**, **Hardware
   Mass**), full summary with derived `torque_to_thrust_m` ($\kappa$), and compatibility warnings
   (over-current, out-of-range cell count, transonic tip speed, low TWR).
5. Save your `vehicle.yaml` declaratively, or click **Freeze derived values** to copy the derived
   numbers into explicit fields and remove catalog ID references (retaining honest provenance in
   `propulsion.derived_sources` until you hand-edit a field).

---

## Declarative `vehicle.yaml` format

```yaml
vehicle: quad_mn4014
type: multicopter
mass_kg: 3.6
catalog_files:               # optional project-local custom parts (relative to this file)
  - ./custom_parts.yaml
propulsion:
  rotor_count: 4
  components:
    motor: tmotor_mn4014_kv330
    esc: holybro_tekko32_f4_45a
    propeller: tmotor_p16x5.4_cf
    battery: tattu_6s_5000mah_25c   # or battery_cells: 6 (optional voltage_v override)
  # Explicit numeric fields ALWAYS win over catalog-derived values:
  # torque_to_thrust_m: 0.0195
```

For VTOLs and fixed-wing aircraft, add an optional `propulsion.pusher` block (`motor`, `esc`,
`propeller`, `count`). When the pusher propeller carries a dynamic advance-ratio table
(`advance_curve`, e.g., imported from an APC `PER3_*.dat` file), `spectra-flight` solves
airspeed-dependent thrust $T(u, V)$ and zero-thrust airspeed `v_zero_thrust_m_s` for fixed-wing
and VTOL cruise/transition dynamics and MATLAB export. Static ($V = 0$) catalog thrust curves are
never substituted into powered-cruise drag polar fits.

---

## Two-tier physics resolution & honest provenance

When `spectra-flight` loads a vehicle file with `propulsion.components`:

1. **Tier 1 — Published bench table (`catalog_bench`):** If an official static bench table matches
   `(motor, propeller)` within ±15% of pack voltage (exact within ±2%, $(V/V_{\text{ref}})^2$
   scaled between 2% and 15%, density scaled by $\rho / \rho_{\text{ref}}$), `thrust_curve`
   comes directly from that bench table. If the table includes shaft torque (`torque_nm`),
   `torque_to_thrust_m` ($\kappa$) is also tagged `catalog_bench`.
2. **Tier 2 — Coupled electromechanical solver (`catalog_derived`):** For arbitrary combinations
   without a matching bench table, the solver finds steady-state motor + ESC + propeller +
   battery equilibrium ($V_m = u V_{\text{oc}} - \frac{N u^2 R_{\text{batt}}}{\eta_e} I_m =
   (R_m + R_{\text{esc}}) I_m + K_e \Omega$, $K_t(I_m - I_0) = C_Q(J) \rho n^2 D^5$) across
   throttle points, and derives $\kappa = (C_{Q0}/C_{T0}) D$.
   - **Dynamic forward airspeed (`--airspeed V`):** when a propeller defines `advance_curve`
     ($C_T(J)$, $C_Q(J)$ vs advance ratio $J = V / (n D)$, tagged `apc_dynamic`), the coupled
     solver evaluates forward-flight thrust, torque, power, and zero-thrust airspeed
     (`v_zero_thrust_m_s`, where $C_T(J) = 0$) at any airspeed $V > 0$, falling back to a linear
     pitch-speed model when only static `(ct0, cq0)` and pitch are present.
3. **Graceful degradation:** Unpublished motor specs (`resistance_ohm`, `no_load_current_a`) or
   propeller coefficients (`ct0`, `cq0`) are never fabricated; partial-spec hardware still resolves
   Tier 1 bench tables, `prop_diameter_m`, and mass subtotals while warning clearly if Tier 2
   cannot run.

Provenance flows transparently into downstream grades and manifests:
- **`model.yaml` (`torque_to_thrust` & `inertia_zz`):** Explicit bench measurements stay
  `source: measured` (uncapped grade). Catalog bench torque tables tag `catalog_bench` (caps
  `inertia_zz` at **Grade B**), and propeller $C_{Q0}/C_{T0}$ derivations tag `catalog_derived`
  (caps `inertia_zz` at **Grade C**). Simulator export manifests include a clear caveat note.
- **`vertical_drag`:** `catalog_bench` keeps max **Grade B**; `catalog_derived` caps at
  **Grade C**.
- **Fixed-wing & VTOL cruise drag:** Static ($V = 0$) catalog thrust curves are never used for
  powered-cruise drag polar estimation.

---

## CLI commands (`spectra-flight catalog`)

```bash
# Browse and search the bundled + local catalog
spectra-flight catalog list --category motor
spectra-flight catalog list --category combo
spectra-flight catalog search mn3508
spectra-flight catalog show apc_10x4.5_mr

# Solve a propulsion combination headlessly (static hover or dynamic cruise --airspeed)
spectra-flight catalog solve --motor tmotor_mn3508_kv580 --esc holybro_tekko32_f4_45a \
    --propeller apc_15x5.5_mr --cells 6 --rotors 4 --mass-kg 3.0
spectra-flight catalog solve --motor tmotor_mn3508_kv580 --propeller apc_10x7_e \
    --cells 4 --rotors 1 --airspeed 18.0 --json
spectra-flight catalog solve --motor tmotor_mn3508_kv580 --propeller tmotor_p15x5_cf \
    --battery tattu_6s_5000mah_25c --rotors 4 --json

# Pass custom catalog files to any analysis / model / diff command
spectra-flight analyze flight.ulg --vehicle quad.yaml --catalog ./my_parts.yaml
```

---

## Extending the catalog & offline importers

Overlay lookup order (later layers override earlier entries with the same `id`):
1. Bundled package catalog (`motors`, `escs`, `propellers`, `batteries`, `combos`).
2. Per-user catalog directory (`~/.config/spectra-flight/catalog/` on Linux/macOS,
   `%APPDATA%\spectra-flight\catalog\` on Windows).
3. Environment variable `SPECTRA_FLIGHT_CATALOG` (`:` or `;`-separated files/directories).
4. `catalog_files` declared inside `vehicle.yaml` (resolved relative to the vehicle file).
5. Explicit repeatable CLI `--catalog PATH` flags.

Import standard third-party data files offline (CLI or **Import custom part...** in the app):

```bash
# Import an APC PER3_*.dat propeller performance file (extracts static ct0/cq0 AND full C_T(J)/C_Q(J) advance_curve)
spectra-flight catalog import-apc PER3_10x45MR.dat

# Import an RCbenchmark or Tyto Robotics thrust-stand CSV as a bench_combo
spectra-flight catalog import-csv bench_run.csv \
    --motor tmotor_mn3508_kv580 --propeller tmotor_p15x5_cf
```
