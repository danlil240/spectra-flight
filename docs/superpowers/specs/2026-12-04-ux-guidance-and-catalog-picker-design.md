# Engineer-First UI/UX Guidance & Propulsion Catalog Picker Design

**Date:** 2026-12-04  
**Status:** Proposed (pending approval)  
**Target Users:** PX4 flight-control and systems engineers analyzing `.ulg` logs, tuning controllers, configuring vehicle physical models, and sizing/matching COTS propulsion hardware offline.

---

## 1. Intent & Why

Today, `spectra-flight` already has a solid obsidian-dark desktop UI and a capable offline propulsion catalog + physics solver, but three UX gaps slow down PX4 engineers:

1. **Discoverability & empty workspace friction:** On startup, the Welcome screen sits between blank Findings, Timeline, and Signals panels with no cues explaining what each panel does or how to interact with it. The Vehicle & Propulsion editor is buried under `File → Edit vehicle file…`, and clicking the `Vehicle: none` header chip only opens a raw file picker instead of offering edit/create/clear actions.
2. **Missing offline guidance:** In-app help currently opens external GitHub Pages docs. Inside the app—especially in the Welcome canvas, empty docks, header chips, and the Vehicle file form—engineers have no concise inline cues explaining the workflow, keyboard/plot shortcuts, or which physical parameters unlock which PX4 checks.
3. **High-friction propulsion catalog selection:** Inside `VehicleFileForm`, picking a motor, ESC, propeller, and battery uses four plain dropdowns displaying only `Brand Model [id]`. Engineers cannot see KV, cell range, amp rating, diameter/pitch, or mass while browsing; cannot filter or sort by specs or compatibility; and cannot one-click pick any of the 16 built-in bench-tested combos in `combos.yaml`.

The goal is to make the app immediately clear, fast to navigate, and effortless to configure—**without** adding intrusive onboarding tours, modal popups on launch, or visual clutter.

---

## 2. Goals, Non-Goals & Anti-Goals

### Goals
- Make the core PX4 analysis workflow obvious at a glance (log → findings/timeline/plots → optional vehicle/propulsion → model ID/export).
- Provide concise, engineer-grade inline instructions, empty-state hints, tooltips, and an offline **Quick Guide & Shortcuts** dialog.
- Make Vehicle & Propulsion setup one click away from the Welcome screen, main toolbar, and flight header bar.
- Make propulsion hardware selection fast and spec-driven:
  - One-click selection of bench-tested combos (`bench_combo` entries).
  - Spec-rich inline dropdown labels and quick-pick summaries.
  - A dedicated searchable, filterable, sortable **Catalog Browser** dialog with compatibility indicators.
  - Scannable live physics telemetry cards (`Max Thrust`, `TWR & Hover`, `Peak Current`, `Hardware Mass`) with solver-tier badges.
- Maintain 100% offline operation and full backward compatibility with existing YAML schemas, catalog layers, CLI behavior, and GUI test contracts.

### Non-Goals
- Redesigning the Spectra GPU plot engine, findings analysis engine, or catalog YAML schema.
- Adding new bundled motors/ESCs/props/batteries to `engine/catalog/data/*.yaml`.
- Moving Vehicle & Propulsion out of its dialog into a multi-mode main window architecture.
- Modifying external GitHub Pages documentation (`docs/site/index.html`).

### Anti-Goals (Failure Conditions)
- **Popup/wizard fatigue:** No forced startup tutorials, blocking tooltips, or multi-step wizard modals that get in an engineer's way when opening a `.ulg` log.
- **Regression of existing workflows/tests:** Breaking `VehicleFileForm`, `PropulsionBuilderWidget`, `MainWindow`, `FlightHeaderBar`, `FindingsPanel`, `TimelineWidget`, `SignalBrowser`, or emitting Qt QSS parse warnings.
- **Visual bloat:** Turning the obsidian-dark engineering aesthetic into a crowded dashboard with redundant banners or oversized chrome.

---

## 3. Approaches Considered

| Approach | Summary | Trade-offs |
|---|---|---|
| **A — Lightweight Inline Polish + Spec-Rich Dropdowns** | Keep current inline 4-dropdown propulsion picker with spec text in items, add bench-combo dropdown + filter pills, and add workspace empty states/tooltips/Quick Guide. | Smallest footprint, zero new dialogs. Still cramped when comparing 25+ motors or props side-by-side by KV, diameter/pitch, amp rating, or mass. |
| **B — Engineer-First Workspace Polish + Searchable Spec-Table Catalog Browser *(Selected)*** | Upgrade workspace discoverability, empty states, header-chip menus, Vehicle form section guidance, and offline Quick Guide; add one-click Bench Combos, spec-rich inline pickers, a tabbed sortable/filterable **Catalog Browser** dialog with compatibility hints, and scannable physics KPI readouts. | Moderate scope (one new dialog module + focused enhancements to existing views). Delivers both one-click speed for known combos and real tabular spec comparison without disrupting the log-analysis main window. |
| **C — Full Top-Level "Vehicle & Propulsion" Workspace Mode** | Promote Vehicle & Propulsion into a persistent top-level tab in `MainWindow` alongside Flight Analysis. | Roomiest for iterative sizing, but heavy architectural churn to `MainWindow` and adds mode-switching overhead for everyday `.ulg` inspection. |

**Decision:** **Approach B** — chosen by the user for balancing fast log triage with real engineering-grade propulsion hardware browsing.

---

## 4. Detailed Design

### 4.1 Main Workspace Discoverability & Empty-State Guidance

#### A. Welcome Screen (`src/spectra_flight/app/welcome_view.py`)
- **Action row:** Add a **Vehicle & Propulsion** secondary button (`vehicle_requested` signal) alongside *Open Flight Log*, *Compare Flights*, and *Identify Model*, wired in `MainWindow` to `self.edit_vehicle_file()`.
- **Compact Workflow Strip:** Directly beneath the drop-zone card (above Recent Flights), add a clean 3-column horizontal step strip styled in obsidian surface tones:
  1. **1. Open Log** — Drop a PX4 `.ulg` or press `Ctrl+O` for instant health, tuning & crash checks.
  2. **2. Inspect & Zoom** — Click any finding to jump to its window; drag the timeline or double-click signals to overlay.
  3. **3. Add Vehicle Data** — Pick COTS propulsion & mass once to unlock drag, hover TWR, yaw κ, and simulator export.
- **Quick Guide link:** Add a subtle text button (`Quick Guide & Shortcuts`) in the footer pill row (`guide_requested` signal) so engineers can open the offline cheat-sheet directly from landing.

#### B. Main Toolbar & Header Bar (`main_window.py`, `window_tools.py`, `window_vehicle.py`, `header_bar.py`, `icons.py`)
- **Toolbar:** Add a `Vehicle` toolbar action (mapped to `edit_vehicle_file`, with a clean vector icon in `icons.py`) grouped next to *Identify Model* / *Export Model*, and ensure every toolbar action has a concise `toolTip` stating its purpose and keyboard shortcut (where applicable).
- **Header Config Chips (`FlightHeaderBar`):**
  - Keep existing signals `checks_clicked`, `vehicle_clicked`, `model_clicked` firing on chip click so existing callers and tests keep working.
  - Add descriptive tooltips to all three chips:
    - `Checks:` — *"Active regression check thresholds (default built-in or custom YAML). Click for options."*
    - `Vehicle:` — *"Vehicle physical parameters & COTS propulsion (unlocks drag, hover TWR, yaw κ, and model ID). Click to choose, edit, or clear."*
    - `Model:` — *"Identified physical vehicle model used for validation & simulator export. Click for options."*
  - In `MainWindow`, clicking the `Vehicle:` chip opens a compact popup `QMenu` anchored beneath the chip with:
    - *Edit / Create vehicle & propulsion…* (`edit_vehicle_file`)
    - *Choose vehicle file…* (`_choose_vehicle`)
    - *Set take-off mass for this log…* (`_choose_log_mass`, enabled when a log is open)
    - *Clear vehicle file* (`set_vehicle_file(None)`, enabled when a vehicle file is set)
  - Clicking `Checks:` opens a compact popup menu (*Choose checks file…*, *Use built-in defaults*), and clicking `Model:` opens (*Choose model file…*, *Identify vehicle model…*, *Clear model file*).
  - Also keep `File` menu entries (`Vehicle file…`, `Edit vehicle file…`, `No vehicle file`, `Mass for this log…`, etc.) untouched so existing menu actions and tests behave identically.

#### C. Contextual Empty States for Panes (`findings_panel.py`, `timeline.py`, `signal_browser.py`)
Instead of empty blank boxes before a log is loaded, each dock/panel displays a subtle, non-intrusive centered hint widget (using a `QStackedWidget` or toggleable overlay label) that disappears as soon as results/log are loaded and reappears on `clear()`:
- **`FindingsPanel`:** *"No flight loaded. Open a PX4 `.ulg` log (`Ctrl+O`) to run automated summary, tuning, crash, and aerodynamic checks. Select any finding to plot and highlight its time window."*
- **`TimelineWidget`:** *"Flight modes, armed/in-air spans, and PX4 status messages appear here once a log is loaded. Click to centre plots; click-and-drag to zoom a time span."*
- **`SignalBrowser`:** *"Logged ULog topics load lazily here. Filter by topic or field name, then double-click or press Enter to overlay a signal on the active plot."*
- **Contract check:** Keep `FindingsPanel.tree`, `TimelineWidget.model` / `table` / `strip`, `SignalBrowser.tree` / `visible_topics()`, and `MainWindow._message` (`"Select a finding to see its plots."`) intact so all model/view APIs and tests remain unchanged.

#### D. Offline Quick Guide & Shortcuts Dialog (`src/spectra_flight/app/window_help.py`)
- Add `QuickGuideDialog(QDialog)` — a concise, obsidian-themed, 3-tab offline engineering reference:
  1. **Workflow** — Step-by-step PX4 triage flow (Opening logs & cache behavior → Severity chips & finding banners → Timeline & lazy signal overlays → Vehicle/propulsion config → Comparing flights & exporting models/reports).
  2. **Shortcuts & Controls** — Clean two-column reference table covering keyboard shortcuts (`Ctrl+O`, `F5`, `Ctrl+E`, `Ctrl+D`, `Ctrl+Home`, `F1`, `Ctrl+Q`) and mouse interactions (drag-and-drop `.ulg`, timeline click-to-center & drag-to-zoom, Spectra plot pan/zoom/scroll, Signal Browser double-click/Enter).
  3. **Vehicle & Propulsion** — Compact matrix showing which vehicle YAML sections unlock which analyses (Mass & Reference Areas → drag force & Cd; Propulsion Catalog → prop diameter, thrust curve, TWR, hover throttle, yaw κ; Inertia & Rotor Positions → physical model ID & simulator export; Freeze vs dynamic catalog references).
- Wire `Help → &Quick Guide & Shortcuts` (`quick_guide_action`) as the first item in `HelpMixin`.
- *(Design call)* Bind `F1` (`QKeySequence.StandardKey.HelpContents`) and the right-aligned toolbar `Help` button to `quick_guide_action` so offline engineers get instant in-app help without launching a browser; include a prominent **Open Full Online Docs (GitHub Pages)** button inside `QuickGuideDialog`, and keep `Help → Documentation (GitHub Pages)`, `Feature Guides`, `AboutDialog`, and `help_docs_action` intact in the Help menu.

---

### 4.2 Vehicle File Form Guidance & Polish (`src/spectra_flight/app/vehicle_form.py`)

- **Top Banner:** Replace the bare 2-line intro label with a styled info strip summarizing the optional-field model: *"Every field is optional—fill only what your analysis needs. Blank fields are skipped gracefully and noted in results."*
- **Section Guidance Headers:** Add a crisp 1-line muted hint label at the top of each `QGroupBox` telling engineers what it unlocks:
  - **Vehicle:** *"Identifies the airframe and sets take-off mass (with battery) for drag force, hover TWR, and model scaling."*
  - **Propulsion:** *"Pick COTS hardware below to auto-derive diameter, thrust curve, and yaw torque-per-thrust (κ), or enter bench measurements manually."*
  - **Reference areas:** *"Projected body cross-sections used to convert drag force into drag coefficients (Cd)."*
  - **Inertia:** *"Principal moments of inertia at the CoM — required for physical rate-loop model identification and simulator export."*
  - **Wing:** *"Fixed-wing and VTOL aerodynamic reference geometry for lift/drag and cruise analysis."*
- **Section Ordering:** Move **Propulsion** right below **Vehicle** (above Reference areas and Inertia) since take-off mass + propulsion hardware is what engineers configure first and most frequently.
- **Helpful Placeholders & Hints:**
  - Provide concrete PX4-typical example placeholders on non-catalog fields (e.g., `e.g. quad_x500`, `e.g. 2.1`, `e.g. 4`, `e.g. 0.045`, `e.g. 0.021`), while keeping `"not given"` as the fallback placeholder on `propulsion.prop_diameter_m` and `propulsion.torque_to_thrust_m` (switching to `"catalog: ..."` when catalog-derived) to keep existing placeholder expectations unambiguous.
  - Add a subtle 1-line coordinate reminder above the Rotor Positions table: *"PX4 FRD body frame from CoM (`CA_ROTORn` order): +x forward, +y right."*
- **Smart Wing Visibility:** Hide the `Wing` group box only when `Type` is explicitly `multicopter` AND both `wing.area_m2` and `wing.span_m` are empty. Whenever `Type` is `(not given)`, `fixed_wing`, or `vtol`, or either wing field has text, keep `Wing` visible.
- **Contract check:** Keep all `QFormLayout` label strings with units (`"Take-off mass [kg]"`, `"Front area [m²]"`, `"Propeller diameter [m]"`, `"Wing span [m]"`), all `edits` keys, `curve`, `positions`, `problems()`, `document()`, and `freeze_derived_values()` unchanged.

---

### 4.3 Convenient Propulsion Hardware Catalog Picker (`propulsion_builder.py` & `catalog_browser.py`)

#### A. Inline Propulsion Builder Improvements (`src/spectra_flight/app/propulsion_builder.py`)
1. **One-Click Bench-Tested Combo Selector:**
   - Placed prominently at the top of `PropulsionBuilderWidget` inside a subtle highlighted strip: **Quick-pick bench combo** (`combo_picker` searchable `QComboBox`) + **Browse Catalog…** button.
   - Lists all `bench_combo` catalog entries sorted cleanly, formatted with readable engineering specs, e.g.:
     `Holybro Air2216 KV920 + Holybro 1045  ·  14.8V (4S) · 12.3 N max  [combo_holybro_2216_kv920_1045_4s]`
   - Selecting a bench combo immediately populates:
     - `motor_combo` → `combo.motor_id`
     - `prop_combo` → `combo.propeller_id`
     - `esc_combo` → `combo.esc_id` when specified by the combo; *(Design call)* when `combo.esc_id` is `None`, preserve any already-selected ESC (live warnings flag any current/cell mismatch).
     - Power pack *(Design call)*:
       - If an existing `battery` is selected whose nominal voltage is within ±15% of `combo.voltage_v` (still hitting Tier 1), keep that battery and leave `cells_edit`/`voltage_edit` unchanged.
       - Otherwise (no battery selected, or existing battery is outside ±15% of `combo.voltage_v`), clear any incompatible `battery` selection, then: if `combo.voltage_v` matches an integer LiPo nominal voltage `n × 3.7 V` within **±2%** AND `n` lies within the combo motor's `[cells_min, cells_max]` (when published), set `cells_edit = str(n)` and clear `voltage_edit`; otherwise (e.g., `47.0 V` for a 12S full-charge bench test), clear `cells_edit` and set `voltage_edit = f"{combo.voltage_v:g}"` so Tier 1 matches at exact unscaled voltage with no false cell-count warnings.
   - Changing any individual dropdown afterwards leaves the user free to mix-and-match; if the current `(motor, prop, voltage)` still matches a bench combo, the combo selector reflects it (or resets to placeholder when custom).

2. **Spec-Rich Component Dropdowns + Per-Row `Browse…` Buttons:**
   - Format every dropdown entry with concise inline specs while preserving `[entry.id]` at the end so `_combo_id()` and raw-ID typing keep working identically:
     - **Motor:** `{label}  ·  {kv:g} KV · {cells} · {max_a:g}A · {mass:g}g  [{id}]` (e.g., `T-Motor MN3508 KV580  ·  580 KV · 4–6S · 28A · 82g  [tmotor_mn3508_kv580]`)
     - **ESC:** `{label}  ·  {max_a:g}A · {cells_min}–{cells_max}S · {mass:g}g  [{id}]`
     - **Propeller:** `{label}  ·  {diam:g}×{pitch:g}″ {blades}B{mat}  [{id}]`
     - **Battery:** `{label}  ·  {cells_s}S {chem} · {cap:g} mAh · {mass:g}g  [{id}]`
   - Because `QCompleter` uses `MatchContains`, engineers can type `"580"`, `"6S"`, `"15x5"`, `"45A"`, `"tmotor"`, or any catalog ID right into the combobox and immediately narrow results.
   - Each main row (`Motor`, `ESC`, `Propeller`, `Battery`) and pusher row (`Pusher motor`, `Pusher ESC`, `Pusher propeller`) gets a compact `…` (`Browse`) button beside the combobox that opens `CatalogBrowserDialog` pre-focused on that category tab (and target: main vs pusher).
   - Keep `motor_combo`, `esc_combo`, `prop_combo`, `batt_combo`, `pusher_motor`, `pusher_esc`, `pusher_prop`, `cells_edit`, `voltage_edit`, `pusher_count` as the exact public attributes.

3. **Scannable Live Physics Preview Card:**
   - Upgrade `preview_card` to display:
     - **Top status bar:** Solver tier pill (`Bench Table` / `Physics Solver` / `Partial Specs` / `No Hardware`) + active voltage & source note (`22.2 V · 6S LiPo`).
     - **4 compact metric tiles** (shown when a solution is available):
       - `Max Thrust` (per rotor & total N)
       - `TWR / Hover` (TWR ratio + hover throttle, or `"Enter mass"` hint when `mass_kg` is empty)
       - `Peak Current` (A/motor)
       - `Propulsion Mass` (kg rollup)
     - **Detail line (`self.preview_label`):** Still renders the full formatted summary string (including `N`, `κ`, `Pusher — ...`, and `"No catalog components selected."` when empty) so engineers have exact numbers (like `κ` and diameter) at a glance and existing tests inspecting `preview_label.text()` remain 100% green.
     - **Warnings banner (`self.warning_label`):** Styled amber warning block below when solver compatibility/safety warnings are present.

#### B. Searchable, Sortable Catalog Browser Dialog (`src/spectra_flight/app/catalog_browser.py`)
A new dedicated modal dialog `CatalogBrowserDialog(QDialog)` opened from `Browse Catalog…` or any row's `…` button:

- **Tabs:** `Bench Combos` | `Motors` | `ESCs` | `Propellers` | `Batteries` (each showing live item counts, e.g., `Motors (26)`).
- **Filter Controls (shared across tabs):**
  - **Search box:** Instant multi-token search across `id`, `brand`, `model`, `aliases`, `tags`, and formatted spec strings (e.g., `"tmotor 6s"`, `"15x5"`, `"holybro"`).
  - **Role / Vehicle Tag filter pills:** `All`, `Multicopter`, `Fixed-Wing`, `VTOL`, `FPV`, `Heavy Lift` (maps to existing catalog tags `multicopter`, `fixed_wing`, `vtol`, `fpv`, `heavy_lift`; auto-hints based on `vehicle_type` if desired, while defaulting to `All` so nothing is unexpectedly hidden).
  - **Smart Compatibility toggle (`Compatible with current selection`):**
    - When checked, narrows the active tab using the builder's current context (selected cell count / voltage, selected motor, selected propeller):
      - *Motors / ESCs:* keeps items whose `[cells_min, cells_max]` includes the active cell count (if known), and keeps items with unpublished cell range.
      - *Batteries:* keeps batteries compatible with the selected motor/ESC cell range.
      - *Propellers (Design call):* when a motor is selected, runs a cached `solve_propulsion` check per propeller at the active voltage/cells/ESC; filters out propellers that trigger electrical (motor/ESC current) or tip-Mach overload warnings while keeping clean physics-solved props and pinning `★ Bench` matches to the top. When no motor is selected, all propellers remain visible.
      - *Bench Combos:* filters by active vehicle tag / cell count when set.
    - Even when unchecked, rows display a clear compatibility/match badge (`★ Bench`, `✓ OK` / `✓ Fits 6S`, or `⚠ Limit` / `⚠ Range`) so engineers see compatibility without losing access to the full catalog.
- **Pusher target behavior (`target="pusher"`) *(Design call)*:**
  - When `CatalogBrowserDialog` is opened from a Pusher row's `…` button (`target="pusher"`):
    - Window title displays `"Propulsion Catalog — Pusher"`.
    - Shows tabs `Bench Combos | Motors | ESCs | Propellers` and hides the `Batteries` tab (since pusher shares the main vehicle pack).
    - Compatibility filtering evaluates against the **pusher** motor/prop + **shared** pack cells/voltage.
    - Selecting an individual part or a `Bench Combo` applies `(motor, prop, esc)` to the **pusher** fields only (never modifying main lift rotors; only populates shared cells/voltage when both main battery and pack overrides are currently empty).
- **Sortable Engineering Spec Tables (`QTableWidget` with numeric sort items):**
  - **Bench Combos:** Motor | Propeller | Voltage | Max Thrust (N) | Peak Current (A) | ESC | Source
  - **Motors:** Brand & Model | KV | Cells | Max Current (A) | Mass (g) | Stator | Bench Data | Tags
  - **ESCs:** Brand & Model | Max Current (A) | Burst (A) | Cells | Mass (g) | Protocols | Tags
  - **Propellers:** Brand & Model | Size (D×P″) | Blades | Material | Mass (g) | Aero Coeffs | Bench Match | Tags
  - **Batteries:** Brand & Model | Cells | Chemistry | Capacity (mAh) | Max Discharge (A) | Mass (g) | Tags
  - Numeric columns sort numerically (not lexicographically) via custom `QTableWidgetItem.__lt__` storing `UserRole` float/int sort keys.
- **Bottom Spec Inspector & Actions:**
  - Selecting a row populates a compact 2-line spec detail strip showing unpublished/extra specs (`R_m`, `I_0`, `C_T0`/`C_Q0`, `coeff_source`, `source_note`, `id`, and aliases).
  - Double-clicking a row or clicking **Select** accepts the dialog and returns the selected `(category, entry)` — or for `Bench Combos`, applies the full combo (motor + prop + ESC + cells/voltage) directly to the builder!
  - Includes an **Import Custom Part…** button right in the dialog footer (reusing `ImportPartDialog` and refreshing the table immediately).

---

## 5. Constraints & Compatibility

- **Zero Qt stylesheet parse warnings:** All new QSS must pass `test_modern_widgets_emit_no_stylesheet_parse_warnings` (valid Qt 6 CSS properties only; no unsupported CSS properties like `gap` or `box-shadow`).
- **Existing GUI test suite contracts:**
  - `VehicleFileForm`: preserve field labels with units, `edits` dict keys, `type_combo`, `curve`, `positions`, `builder`, `problems()`, `document()`, `freeze_derived_values()`.
  - `PropulsionBuilderWidget`: preserve `preview_label.text()` contents (`"N"`, `"Pusher"`, `"No catalog components selected."`), `pusher_box` visibility rules, `set_components()`, `components_dict()`, `pusher_dict()`, `solution()`, `pusher_solution()`, and `reload_catalog()`.
  - `MainWindow` / `FlightHeaderBar` / `FindingsPanel` / `TimelineWidget` / `SignalBrowser`: preserve public attributes, signals (`checks_clicked`, `vehicle_clicked`, `model_clicked`, `finding_selected`, etc.), and `MainWindow._message` text `"Select a finding to see its plots."`.
- **Verification environment:** Per repository rules (`AGENTS.md`), lightweight lint/syntax checks run locally, while full `pytest` + GUI test verification runs on the LAN i9-12900K host (`192.168.0.74`).

---

## 6. Left to the Builder

- Exact SVG path definitions for any new icon(s) in `icons.py` (e.g., `vehicle` / `catalog` / `book` icons matching the existing 16 px stroke style).
- Exact table column widths, default dialog geometry (`CatalogBrowserDialog` ~860×560, `QuickGuideDialog` ~720×520), and QSS padding/margin tuning.
- Structuring helper functions (e.g., spec-formatting helpers and compatibility predicates) cleanly so they are directly unit-testable without needing widget grabs.
- Writing focused GUI/unit tests covering the new Quick Guide dialog, welcome/header/empty-state UX, bench combo quick-pick, spec-rich dropdown formatting, and `CatalogBrowserDialog` search/filter/sort/selection flows.
