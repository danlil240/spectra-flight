# Getting started & desktop app guide

`spectra-flight` is a **Qt 6 desktop application** (`spectra-flight-app`) powered by
[Spectra](https://github.com/danlil240/Spectra) for offline PX4 flight log analysis, regression
checking, crash investigation, and physical vehicle-model identification. The underlying engine
also exposes a headless CLI (`spectra-flight`) for CI gates and automated batch pipelines.

This guide covers installing the desktop app, configuring PX4 logging, using every workflow in
the GUI, and running the headless CLI companion.

## Installation

### Desktop app (`spectra-flight-app`)

Requires Python 3.10 or later. Everything runs locally and offline; no log leaves the machine.

**Linux (Ubuntu 22.04 / 24.04 — out of the box):**

```bash
pip install "spectra-flight[app]"
```

On Linux, the `app` extra installs PySide6, `flatbuffers`, and `spectra-plot>=0.4.2`, whose wheel
bundles `libspectra_embed.so`.

**Windows / macOS (from a Spectra source checkout):**

`spectra-plot` does not yet publish Windows or macOS wheels with the embed library. Install
the Python dependencies with `pip install "spectra-flight[app]"`, build
[Spectra](https://github.com/danlil240/Spectra) with its embed library, and point
`SPECTRA_ROOT` at the checkout (default: `../Spectra`, looking for
`<root>/build-win/spectra_embed.dll` on Windows or `<root>/build/libspectra_embed.so` on
Linux/macOS; or set `SPECTRA_EMBED_LIB` to the library file directly). If Spectra cannot be
located, the app shows every path it tried and exits with code 3.

### Headless CLI / CI engine only (`spectra-flight`)

For CI runners or servers without a GUI:

```bash
pip install spectra-flight
```

This installs the `spectra-flight` command with only `numpy`, `scipy`, `pyulog`, and `pyyaml`.

---

## Using the desktop app (`spectra-flight-app`)

Launch the desktop app from a terminal or application shortcut (optionally passing a `.ulg` file):

```bash
spectra-flight-app
spectra-flight-app flight.ulg
```

Open a `.ulg` via **File → Open...** (`Ctrl+O`) or drag and drop a `.ulg` file directly onto
the window. Analysis runs in a background worker process so the UI stays responsive even on
large high-rate logs.

### Main workspace

- **Welcome canvas (startup):** drag-and-drop `.ulg` zone, quick action buttons (**Open Flight
  Log**, **Compare Flights**, **Identify Model**, **Vehicle & Propulsion**), a concise 3-step
  workflow strip, remembered **Recent Flights**, and a **Quick Guide & Shortcuts** button.
- **Flight header bar (top):** filename, verdict pill, live telemetry KPI cards, and clickable
  configuration chips (**`Checks:`**, **`Vehicle:`**, **`Model:`**) with hover tooltips and
  quick-action popup menus (edit/create, choose file, set per-log mass, or clear).
- **Findings panel (left):** grouped by analysis job (`Summary`, `Tuning`, `Crash`, `Commands`,
  `Drag`, `Model`, `Validation`), with failures first, live text search, severity filter chips, and
  an empty-state hint before a log loads. Clicking any finding jumps every Spectra plot to its
  evidence signals and time window.
- **Plot area (center):** embedded hardware-accelerated Spectra plots with a finding detail banner,
  linked time axes, smooth zooming on high-rate logs, highlighted finding windows, and
  step-response, spectrum, and airspeed-polar views. Press `Ctrl+Home` (**View → Whole flight**) to
  zoom back out.
- **Timeline dock (bottom):** flight modes, VTOL hover/transition/cruise phases, events, and
  deduplicated log messages; clicking centres plots and dragging zooms a time span (shows a
  guidance hint when empty).
- **Signals dock (right):** searchable raw ULog signal browser that loads topics lazily on a
  background thread; double-click or press `Enter` to overlay any raw field onto the active plot.

### File menu

- **Open... (`Ctrl+O`)** — open and analyse a PX4 `.ulg` flight log.
- **Re-analyse (`F5`)** — bypass the per-user results cache and re-run analysis.
- **Export HTML report... (`Ctrl+E`)** — write a self-contained offline HTML report (summary
  cards, timeline, findings, checks, `param set` proposals, and embedded vector SVG plots) and
  optionally open it in your browser.
- **Fast model fit (less accurate)** — fit the multicopter model in seconds instead of up to about a
  minute on a long flight (remembered across sessions; each choice has its own cached results).
- **Checks file...** / **Use default checks** — choose a custom YAML checks file (remembered
  across sessions; results cached per check file).
- **Vehicle file...** / **Edit vehicle file...** / **No vehicle file** — open or edit your
  vehicle's physical data YAML in a guided form with section unlock hints, realistic examples,
  smart Wing visibility, a searchable/sortable **Propulsion Hardware Catalog** browser & bench
  combo quick-picker, and live validation (warns before overwriting comments in a hand-written
  file). Also one click away from the toolbar **Vehicle** button, Welcome screen, or header
  **`Vehicle:`** chip.
- **Mass for this log...** — per-log take-off mass override, remembered per log path.
- **Model file...** / **No model file** — score every opened log against an identified vehicle
  model, showing the `Validation` job's findings, measured-vs-predicted plots, and crash
  per-rotor counterfactuals.

### Tools menu & toolbar

- **Compare two flights... (`Ctrl+D`)** — compare any two `.ulg` or `.results.json` files across
  checks, findings, catalogue measures, and changed PX4 parameters, with job/changed-only
  filters and one-click HTML and JSON export.
- **Assemble pre-flight model...** — build a `model.yaml` directly from a `vehicle.yaml` hardware
  specification and propulsion catalog before first flight (with optional mass override, ready for
  trim/stability checks and simulator export).
- **Identify vehicle model...** — fit a physical multicopter, fixed-wing, or VTOL model across
  one or more logs with optional block or whole-log hold-outs and `R²`-guarded Level-2 output-error
  refinement (checked by default; CLI `--no-refine-oe` to disable), inspect identified coefficients
  and grades in a table, and optionally load the new model straight into the main window.
- **Validate model...** — score a model file across held-out spans or unseen flights in
  `conditional` or `strict` (frozen-parameter) mode with optional ambient NED wind, and view the
  pooled axis-by-regime table while writing `<model>.validation.json`.
- **Trim & stability analysis...** — compute equilibrium trim, linearized state-space `(A, B)`
  matrices, controllability rank, and longitudinal/lateral eigenmodes (phugoid, short-period,
  Dutch roll, roll subsidence, spiral) for any vehicle model at a chosen airspeed, climb angle,
  turn rate, heading, wind, and air density, with JSON export.
- **Export model to simulator...** — export a model file to **PX4 SIH**, **Gazebo**, **MATLAB /
  Simulink** (with selectable `blended` or `component` VTOL dynamics), or any installed exporter
  plug-in, reviewing the provenance manifest notes and opening the output folder directly.
- **Create replay plan...** — build a closed-loop simulator replay plan (`plan.json` and
  `controller.params`) from the open flight.
- **Compare real vs simulated replay...** — compare a real flight log against its simulated
  replay log using `plan.json`.
- **Open in spectra-px4** — hand the open `.ulg` log off to `spectra-px4` for free-form signal
  exploration.
- **Vehicle (toolbar)** — jump straight to the Vehicle & Propulsion form editor.

### Help menu

- **Quick Guide & Shortcuts (`F1`, toolbar Help)** — offline 3-tab reference covering the PX4
  analysis workflow, keyboard/mouse controls, and which vehicle YAML fields unlock each analysis
  (with a button to open the full online documentation).
- **Documentation (GitHub Pages)** / **Feature Guides** — jump directly to the searchable online
  feature guide and individual topic sections.

Results are cached per user (keyed by log file name, size, modification time, check file,
vehicle file, mass override, model file, and engine version), making reopening a log instant.

---

## Logging for tuning and system identification

PX4's default logging profile records the attitude and rate loops at ~50 Hz and
`actuator_motors` at ~10 Hz—enough for flight summary, commands, and drag, but too slow for
oscillations, step responses, or vehicle-model identification.

Set `SDLOG_PROFILE` before the flight:

| Profile value | Bits set | What works |
|---|---|---|
| `17` | Default (bit 0) + high rate (bit 4) | Summary, commands, drag, tuning (tracking, step response, oscillations, saturation), and full vehicle model (`actuator_motors` and rates at ≥100 Hz) |
| `273` | Default (bit 0) + high rate (bit 4) + raw gyro FIFO (bit 8) | Everything above plus pre-filter vs post-filter gyro noise spectra |

Practical tips:

- Fly with deliberate stick input on each axis you want measured (windows without input are
  skipped for step responses); sharp inputs or Acro mode give the cleanest rate step response.
- The raw gyro FIFO (bit 8) is heavy: on an 8 kHz IMU the logger can drop samples hundreds of
  times per flight. Analyses require unbroken stretches (1.5 s for a rate step, 1 s for a
  spectrum), so check the **Dropped log samples** finding if results come back unmeasured.

---

## What analysis measures

`spectra-flight` automatically detects **multicopter**, **fixed-wing**, and **VTOL** (standard
quadplane, tiltrotor, tailsitter) vehicles and adapts every job accordingly:

- **Flight summary** *(all vehicles)*: vehicle class, firmware and hardware, flight time,
  distance, maximum speed/altitude/tilt, airspeed & stall margin (fixed-wing/VTOL), battery used
  across all packs and lowest voltage, plus health findings for vibration, accelerometer
  clipping, estimator resets, GPS quality, RC and data-link losses, logging dropouts, and
  parameters changed from default.
- **PID & TECS tuning** *(multicopters, fixed-wing & VTOL)*: tracking error for rate, attitude,
  velocity, position, and fixed-wing TECS loops; oscillation peaks in body rates, motors, and
  control surfaces; saturation and integrator limits; pre-/post-filter gyro noise spectra;
  closed-loop step responses; and VTOL hover/transition/cruise phase splitting.
- **Crash investigation** *(all vehicles)*: two-stage onset backtracking, pre-incident timeline,
  9 ranked evidence-backed suspects (including fixed-wing stall/pitot and VTOL transition
  failure), and per-rotor model counterfactuals when a model file is active.
- **Commands** *(all vehicles)*: flight commands against acknowledgements, failsafe mode
  mismatches, position/altitude/velocity/TECS setpoint tracking, offboard setpoint stream
  health, and vehicle-class limits (`MPC_*` or `FW_*`).
- **Drag & aerodynamics**: multicopter EKF2 horizontal drag proposals (`EKF2_BCOEF_X/Y`,
  `EKF2_MCOEF`), steady-level power curve (best endurance & best range speeds), axial vertical
  drag, and fixed-wing / VTOL cruise glide ratio & parabolic drag polar.
- **Vehicle model & validation**: reduced-form physical model identification (multicopter,
  fixed-wing, and unified VTOL) plus hold-out scoring. See [Drag & vehicle model](drag-and-model.md),
  [Fixed-wing](fixed-wing.md), and [VTOL](vtol.md).

---

## Headless CLI reference (CI & automation)

Every desktop workflow is also available headlessly through `spectra-flight` for CI pipelines
and scripting:

```bash
spectra-flight analyze LOG [--checks FILE] [--out DIR] [--vehicle FILE] [--mass-kg KG]
                       [--model FILE] [--fit accurate|fast] [--html]
                       [--quiet | --progress-json]
spectra-flight report RESULTS.results.json [--out FILE.html] [--log LOG] [--no-plots] [--quiet]
spectra-flight diff BASELINE CANDIDATE [--checks FILE] [--vehicle FILE] [--mass-kg KG]
                    [--job JOB] [--changed-only] [--out FILE.json] [--html FILE.html]
                    [--fail-on-regression] [--quiet]
spectra-flight crash LOG [--model FILE] [--vehicle FILE] [--mass-kg KG] [--out DIR] [--quiet]
spectra-flight measures [LOG]
spectra-flight preflight VEHICLE.yaml --out MODEL.yaml [--mass-kg KG]
spectra-flight model LOG [LOG ...] --out FILE [--vehicle FILE] [--mass-kg KG]
                     [--holdout-every N] [--holdout-log LOG ...] [--refine-oe | --no-refine-oe] [--quiet]
spectra-flight validate MODEL LOG [LOG ...] [--vehicle FILE] [--out FILE]
                        [--mode conditional|strict] [--wind NORTH,EAST] [--quiet]
spectra-flight stability MODEL [--airspeed M_S] [--climb-deg DEG] [--turn-rate-deg-s DEG_S]
                         [--heading-deg DEG] [--wind N,E[,D]] [--rho KG_M3] [--tilt T]
                         [--mass-kg KG] [--require-lateral] [--out FILE.json] [--json]
spectra-flight export MODEL --to NAME --out DIR [--mass-kg KG] [--thr-mdl-fac F]
                      [--name NAME] [--vtol-model blended|component] [--list] [--quiet]
spectra-flight replay-plan LOG --to NAME --out DIR [--segment-s S] [--max-s S] [--quiet]
spectra-flight compare REAL SIM --plan PLAN.json [--out FILE] [--quiet]
spectra-flight catalog list|search|show|solve|import-apc|import-csv ...
```

`analyze` prints a summary and findings table and writes `<log name>.results.json` (plus
`<log name>.results.derived.npz` when derived signals exist) into `DIR` (default: the log's
directory). `--quiet` prints only the output path; `--progress-json` streams JSON progress
lines ending with `{"done": path}` (used internally by the desktop app).

### Exit codes

| Code | Meaning |
|---|---|
| `0` | Completed; no check of level `fail` was broken (or files written for `model`, `validate`, `export`, `replay-plan`, `compare`) |
| `1` | Analysis finished and at least one finding has level `fail` (or regression found in `diff --fail-on-regression`) |
| `2` | Usage or input error (missing/unreadable log, invalid YAML file, unusable model or target) |
| `3` | Internal error (or missing Spectra embed library in `spectra-flight-app`) |
