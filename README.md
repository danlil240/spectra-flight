# spectra-flight

[![CI](https://github.com/danlil240/spectra-flight/actions/workflows/ci.yml/badge.svg)](https://github.com/danlil240/spectra-flight/actions/workflows/ci.yml)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](https://github.com/danlil240/spectra-flight/blob/main/LICENSE)

**An offline Qt 6 desktop application powered by [Spectra](https://github.com/danlil240/Spectra)
for PX4 flight log analysis, saved YAML regression checks, crash investigation, and physical
vehicle-model identification—with a headless CLI companion for CI and batch pipelines.**

Instead of dragging twenty signals into a viewer after every flight and judging by eye, open a
PX4 ULog in `spectra-flight-app` to get graded findings linked directly to native Spectra evidence
plots, compare two flights side by side, export standalone offline HTML reports, identify a
physical vehicle model with honest uncertainty, validate it on held-out flight data, and export
it to PX4 SIH, Gazebo, or MATLAB / Simulink. Every workflow in the desktop app also runs
headlessly via `spectra-flight` for automated regression gates.

---

## What it does (0.3.1 — multicopters, fixed-wing & VTOL)

- **Interactive Qt 6 + Spectra desktop app** (`spectra-flight-app`):
  - **Findings panel & linked Spectra plots:** findings grouped by job (failures first); clicking
    any finding jumps hardware-accelerated Spectra plots straight to its signals and time window.
  - **Flight timeline & signal browser docks:** modes, VTOL phases, events, and deduplicated log
    messages linked to the plot time range, plus on-demand raw signal overlays and one-click
    hand-off to `spectra-px4`.
  - **Built-in guidance & dialogs for every workflow:** 3-step welcome workflow cues, empty-state
    pane hints, offline **Quick Guide & Shortcuts** (`F1`), clickable header config chips
    (`Checks`, `Vehicle`, `Model`), HTML report export (**File → Export HTML report**), two-log
    flight comparison (**Tools → Compare two flights**), guided Vehicle & Propulsion editor
    (toolbar **Vehicle** / **File → Edit vehicle file**), pre-flight model assembly (**Tools →
    Assemble pre-flight model**), physical model identification with `R²`-guarded Level-2 OE
    refinement (on by default), conditional/strict multi-log validation, trim & stability analysis (**Tools →
    Trim & stability analysis**), simulator export (**Tools → Export model to simulator**,
    including component-based VTOL MATLAB export), and closed-loop replay planning & comparison
    (**Tools → Replay plan / Compare replay**).
- **Flight summary & health** *(all PX4 vehicles)*: duration, distance, max speed/altitude/
  tilt, airspeed & stall margin, battery use across packs, `esc_status` telemetry dropout and
  RPM-tracking health checks (`summary.esc_dropouts`, `summary.esc_rpm_tracking`), vibration,
  accelerometer clipping, estimator resets, GPS quality, RC/data-link losses, dropouts, and
  changed parameters.
- **PID & TECS tuning** *(multicopters, fixed-wing & VTOL)*: tracking error across rate,
  attitude, velocity, position, and fixed-wing TECS loops; stick-instrumented closed-loop
  step responses; gyro/motor oscillation peaks; saturation; pre-/post-filter gyro noise
  spectra; and VTOL hover/transition/cruise phase splitting.
- **Crash investigation** *(all vehicles)*: two-stage onset backtracking, pre-incident
  timeline, 9 ranked evidence-backed suspects (including fixed-wing stall/pitot and VTOL
  transition failure), and per-rotor model failure counterfactuals.
- **Saved checks, two-log diff & CI gates**: versioned YAML check files (`checks.yaml`) with
  `when` mode/phase/signal filters, built-in per-class defaults, check/parameter/measure diffing
  across any two flights, and headless pass/fail exit codes in CI.
- **Drag, power curve & aerodynamics**: multicopter EKF2 drag (`EKF2_BCOEF_X/Y`,
  `EKF2_MCOEF`) + tilt cross-check, steady-level electric power curve (best-endurance &
  best-range speeds), axial vertical drag, and fixed-wing glide ratio & parabolic drag polar.
- **Offline propulsion hardware catalog (`spectra-flight catalog` & Vehicle Form)**: curated
  offline library of standard COTS motors, ESCs, propellers, batteries, and official static bench
  tables, with one-click bench combos, a searchable/sortable **Catalog Browser** with compatibility
  filtering, a two-tier static + dynamic airspeed (`--airspeed`, APC `C_T(J)`/`C_Q(J)`) propulsion
  solver with live KPI preview, honest provenance into `model.yaml` & exports, and offline APC
  `.dat` / RCbenchmark-Tyto CSV importers.
- **Physical vehicle model, stability, validation & export**: assembles pre-flight models from
  hardware specs (`spectra-flight preflight`); identifies multicopter (including direct `>= 50 Hz`
  `esc_status` RPM motor ID / $\omega^2$ regressors and gated rotor spin-up `yaw_inertia`),
  fixed-wing (with Cragg–Donald-gated closed-loop 2SLS IV, gated `servo_lag`, and 6-component
  aero derivatives), and unified VTOL models with 90 % block-bootstrap intervals and `R²`-guarded
  Level-2 output-error refinement enabled by default (`--no-refine-oe` to opt out); computes
  equilibrium trim, linearized `(A, B)` state-space matrices, and eigenmodes (`spectra-flight
  stability`); scores held-out flights in conditional or strict frozen-parameter mode (`--mode
  strict`, multi-horizon 1–10 s); exports to **PX4 SIH**, **Gazebo** (with fixed-wing tail
  stiffness), and **MATLAB / Simulink** (with `p.linear` A/B matrices, component-based VTOL
  dynamics, and GNU Octave `< 1e-9` CI verification) alongside provenance manifests; and renders
  standalone offline **HTML reports**.

---

## Quick start

### 1. Install the desktop app

| Platform | Command | Notes |
|---|---|---|
| **Linux (Ubuntu 22.04 / 24.04)** | `pip install "spectra-flight[app]"` | Out of the box (`spectra-plot>=0.4.2` bundles `libspectra_embed.so`) |
| **Windows / macOS** | `pip install "spectra-flight[app]"` | Point `SPECTRA_ROOT` at a built [Spectra](https://github.com/danlil240/Spectra) checkout (default: `../Spectra`) |
| **Headless CLI / CI only** | `pip install spectra-flight` | Engine + CLI only (`numpy`, `scipy`, `pyulog`, `pyyaml`); no Qt or Spectra needed |

Requires Python 3.10+ and PX4 v1.14+ ULogs. Everything runs locally and offline; no log data
leaves your machine.

### 2. Launch the desktop app

```bash
# Open the Qt 6 desktop app (or pass a .ulg file directly)
spectra-flight-app
spectra-flight-app flight.ulg
```

Inside the app:

- **Open a flight:** **File → Open...** (`Ctrl+O`) or drag and drop any `.ulg` file onto the
  window.
- **Inspect findings & plots:** select any finding on the left to zoom the Spectra plots to its
  evidence window; use the **Timeline** and **Signals** docks to explore modes, VTOL phases,
  events, and raw topics.
- **Configure vehicle, checks & model scoring:** click the toolbar **Vehicle** button, the
  header **`Checks:`** / **`Vehicle:`** / **`Model:`** chips, or use **File → Checks file...**,
  **File → Edit vehicle file...**, **File → Mass for this log...**, and **File → Model file...**
  (remembered across sessions and cached per configuration). Press `F1` anytime for the offline
  **Quick Guide & Shortcuts** reference.
- **Export an offline HTML report:** **File → Export HTML report...** (`Ctrl+E`).
- **Compare two flights:** **Tools → Compare two flights...** (`Ctrl+D`) to inspect check
  regressions, measure deltas, and changed PX4 parameters, with one-click HTML/JSON export.
- **Assemble, identify, analyze, validate & export a vehicle model:** **Tools → Assemble
  pre-flight model...** (before first flight), **Tools → Identify vehicle model...** (with
  `R²`-guarded Level-2 OE enabled by default), **Tools → Validate model...** (`conditional` or
  `strict` mode with optional NED wind), **Tools → Trim & stability analysis...** (equilibrium
  trim, modes, and rank), and **Tools → Export model to simulator...** (PX4 SIH, Gazebo, or
  MATLAB / Simulink including component-based VTOL dynamics).
- **Closed-loop replay:** **Tools → Create replay plan...** and **Tools → Compare real vs
  simulated replay...**.

### 3. Headless CLI (for CI gates & scripting)

Every desktop workflow runs on the same engine from the terminal without Qt or a display:

```bash
# Run checks, write flight.results.json, and render a standalone HTML report
spectra-flight analyze flight.ulg --checks checks.yaml --html

# Compare two flights and fail CI on any check regression
spectra-flight diff baseline.ulg candidate.ulg --fail-on-regression --html diff.html

# Identify (Level-2 OE refinement on by default; pass --no-refine-oe to skip), check trim/stability, validate strictly, and export
spectra-flight model flight.ulg --vehicle quad.yaml --holdout-every 5 --out quad.model.yaml
spectra-flight stability quad.model.yaml
spectra-flight validate quad.model.yaml flight.ulg other_flight.ulg --vehicle quad.yaml --mode strict
spectra-flight export quad.model.yaml --to matlab --out export-quad-matlab/

# Or assemble a pre-flight model from hardware specs before first flight
spectra-flight preflight quad.yaml --out preflight.model.yaml

# Investigate a crash or in-flight failsafe (optionally with per-rotor model counterfactuals)
spectra-flight crash flight.ulg --model quad.model.yaml
```

For tuning and model identification, set `SDLOG_PROFILE` to `17` (default + high rate) or
`273` (adds raw gyro FIFO for noise spectra) before flying.

---

## Documentation

- **[Interactive Feature Guide (GitHub Pages)](https://danlil240.github.io/spectra-flight/)** — modern searchable walkthrough of every desktop app panel, analysis job, dialog, keyboard shortcut, and CLI command (also reachable from **Help → Documentation (GitHub Pages)**; press `F1` for the offline **Quick Guide & Shortcuts** dialog)
- [Getting started & desktop app guide](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/getting-started.md) — install, `SDLOG_PROFILE`, desktop app walkthrough, and headless CLI reference
- [Check files & CI gates](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/checks-and-ci.md) — YAML format, `when` filters, `min_duration_s`, desktop check selection, and CI gate examples
- [Crash investigation](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/crash-investigation.md) — onset backtracking, pre-incident timeline, suspects (including fixed-wing stall/pitot), and model counterfactuals
- [Fixed-wing analysis, model & export](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/fixed-wing.md) — airspeed & stall margin, TECS tuning, `FW_*` limits, glide & drag polar, rotational derivative ID, hold-out validation, and Gazebo/SIH/MATLAB export
- [VTOL flight analysis, model & export](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/vtol.md) — hover/transition/cruise split across standard (quadplane), tiltrotor, and tailsitter frames, transition quality, `when: phase == ...` checks, VTOL crash investigation, unified hover+cruise physical model ID, hold-out validation, and simulator export
- [Drag, vehicle model & validation](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/drag-and-model.md) — vehicle data file & form editor, EKF2 drag proposals, power curve, vertical drag, closed-loop model ID, and hold-out grades
- [Propulsion hardware catalog](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/propulsion-catalog.md) — offline COTS motors, ESCs, propellers, batteries, bench tables, physics solver, and APC `.dat` / RCbenchmark-Tyto CSV importers
- [Export, replay & compare](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/export-and-replay.md) — SIH, Gazebo & MATLAB exports, manifests, nominal mass, closed-loop replay, and exporter plug-ins
- [Examples: CI pipeline](https://github.com/danlil240/spectra-flight/blob/main/examples/pipeline/README.md) & [PX4 SITL gate](https://github.com/danlil240/spectra-flight/blob/main/examples/sitl-gate/README.md)
- [Design doc](https://github.com/danlil240/spectra-flight/blob/main/docs/design/design.md), [physics model](https://github.com/danlil240/spectra-flight/blob/main/docs/design/physics-model.md), and [Changelog](https://github.com/danlil240/spectra-flight/blob/main/CHANGELOG.md)

---

## Current status & known limits

`0.3.1` delivers a full unified 6-DOF dynamics, identification, validation, trim/stability,
pre-flight assembly, and simulator export suite across multicopters, fixed-wing aircraft, and
VTOLs—with every workflow available in both the Qt 6 desktop app and the headless CLI:

- **Proven & continuously verified:**
  - End-to-end model identification, hold-out validation, export, and closed-loop replay are
    verified on PX4 v1.15.4 SIH and Gazebo (`gz_x500`); four public quadrotor logs replay cleanly
    through the replay pipeline.
  - Every MATLAB / Simulink export (multicopter, fixed-wing, and all 6 VTOL blended/component
    variants, plus linearized `p.linear` `A`/`B` matrices and airspeed-dependent pusher thrust)
    is verified in GNU Octave against Python `dynamics.py` to `< 1e-9` in CI (`pytest -m octave`).
  - A 3-tier regression benchmark (`benchmarks/baseline.json` — synthetic ground truth, PX4 SITL,
    and real flight hold-outs) guards identification accuracy in scheduled CI.
- **Not yet proven on a real vehicle's own model:** none of the public quadrotor logs fits at
  grade B or better on all axes, so real-vehicle closed-loop round-trip validation is still open.
  If you have a high-rate (`SDLOG_PROFILE=17`) multicopter flight with stick doublets and climbs
  that you can share publicly, open an issue—it helps directly.
- **Not yet implemented:** VTOL transition parameter fitting from flight logs (component-based
  forward transition dynamics & MATLAB export are implemented; log-based transition ID is open),
  Sphera exporter (private plug-in), and ground/water/helicopter classes.
- **Desktop app platforms:** Linux wheels of `spectra-plot>=0.4.2` bundle `libspectra_embed.so`
  out of the box. Windows and macOS GUI support follows Spectra's own wheel builds.

---

## Development setup

```bash
python -m venv .venv
.venv/bin/python -m pip install -e ".[app,dev]"   # Windows: .venv\Scripts\python
.venv/bin/python -m pytest
.venv/bin/python -m ruff check src tests
```

App tests (`-m gui`) run with `QT_QPA_PLATFORM=offscreen` and skip automatically if Spectra's
embed library is absent. `reallog` and `sitllog` tests skip when their log directories
(`SPECTRA_FLIGHT_TEST_LOGS`, `SPECTRA_FLIGHT_SITL_LOGS`) are not present.

## License

[MIT](https://github.com/danlil240/spectra-flight/blob/main/LICENSE) © 2026 Daniel Lilintal.
