# spectra-flight

[![CI](https://github.com/danlil240/spectra-flight/actions/workflows/ci.yml/badge.svg)](https://github.com/danlil240/spectra-flight/actions/workflows/ci.yml)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](https://github.com/danlil240/spectra-flight/blob/main/LICENSE)

**PX4 flight log analysis, saved YAML regression checks, and physical vehicle-model
identification—fully offline, from the command line or a Qt 6 desktop app powered by
[Spectra](https://github.com/danlil240/Spectra).**

Instead of dragging twenty signals into a viewer after every flight and judging by eye,
`spectra-flight` turns a PX4 ULog into graded findings with evidence plots, gates firmware or
parameter changes in CI with versioned check files, identifies a physical multicopter model
with honest uncertainty, validates it on held-out flight data, and exports it to PX4 SIH and
Gazebo.

---

## What it does (0.2.0 — multicopters, fixed-wing & VTOL)

- **Flight summary & health** *(all PX4 vehicles)*: duration, distance, max speed/altitude/
  tilt, airspeed & stall margin, battery use across packs, vibration, accelerometer clipping,
  estimator resets, GPS quality, RC/data-link losses, dropouts, and changed parameters.
- **PID & TECS tuning** *(multicopters, fixed-wing & VTOL)*: tracking error across rate,
  attitude, velocity, position, and fixed-wing TECS loops; stick-instrumented closed-loop
  step responses; gyro/motor oscillation peaks; saturation; pre-/post-filter gyro noise
  spectra; and VTOL hover/transition/cruise phase splitting.
- **Crash investigation** *(all vehicles)*: two-stage onset backtracking, pre-incident
  timeline, 9 ranked evidence-backed suspects (including fixed-wing stall/pitot and VTOL
  transition failure), and `--model` per-rotor failure counterfactuals (`spectra-flight crash`).
- **Saved checks, CI gates & two-log diff**: versioned YAML check files (`checks.yaml`) with
  `when` mode/phase/signal filters, built-in per-class defaults, pass/fail exit codes, and
  check/parameter/measure diffing across any two flights (`spectra-flight diff`).
- **Drag, power curve & aerodynamics**: multicopter EKF2 drag (`EKF2_BCOEF_X/Y`,
  `EKF2_MCOEF`) + tilt cross-check, steady-level electric power curve (best-endurance &
  best-range speeds), axial vertical drag, and fixed-wing glide ratio & parabolic drag polar.
- **Physical vehicle model, validation & export**: identifies multicopter, fixed-wing, and
  unified VTOL models with 90 % block-bootstrap intervals; scores hold-out flights
  (`validate` / `analyze --model`); exports to **PX4 SIH**, **Gazebo**, and **MATLAB /
  Simulink** (`--to matlab`) with provenance manifests; and renders standalone offline **HTML
  reports** (`spectra-flight report` / `analyze --html`).

---

## Quick start

### Install

| Component | Linux (Ubuntu 22.04 / 24.04) | Windows / macOS |
|---|---|---|
| Engine & CLI (`spectra-flight`) | `pip install spectra-flight` | `pip install spectra-flight` |
| Desktop app (`spectra-flight-app`) | `pip install "spectra-flight[app]"` | `pip install "spectra-flight[app]"` + built Spectra checkout (`SPECTRA_ROOT`) |

Requires Python 3.10+ and PX4 v1.14+ ULogs. Everything runs locally; no data leaves your
machine.

### Analyze a log and check regressions

```bash
# Run built-in checks, write flight.results.json, and render a standalone HTML report
spectra-flight analyze flight.ulg --html

# Gate a flight against your vehicle's YAML check file (exit 1 on any fail)
spectra-flight analyze flight.ulg --checks checks.yaml

# Compare two flights across checks, measures, and changed PX4 parameters
spectra-flight diff baseline.ulg candidate.ulg --fail-on-regression --html diff.html

# Open the log in the Qt 6 + Spectra desktop app
spectra-flight-app flight.ulg
```

### Identify, validate, and export a multicopter model

```bash
# Fit across one or more high-rate logs (SDLOG_PROFILE bit 4), holding out every 5th block
spectra-flight model flight.ulg --vehicle quad.yaml --holdout-every 5 --out quad.model.yaml

# Score predictions on held-out spans or unseen flights
spectra-flight validate quad.model.yaml flight.ulg other_flight.ulg --vehicle quad.yaml

# Export to PX4 Gazebo, SIH, or MATLAB/Simulink with provenance manifest
spectra-flight export quad.model.yaml --to matlab --out export-quad-matlab/

# Investigate a crash or in-flight failsafe (optionally with per-rotor model counterfactuals)
spectra-flight crash flight.ulg --model quad.model.yaml
```

For tuning and model identification, set `SDLOG_PROFILE` to `17` (default + high rate) or
`273` (adds raw gyro FIFO for noise spectra) before flying.

---

## Documentation

- [Getting started & logging](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/getting-started.md) — install, `SDLOG_PROFILE`, CLI reference, exit codes, and desktop app walkthrough
- [Check files & CI gates](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/checks-and-ci.md) — YAML format, `when` filters, `min_duration_s`, and CI gate examples
- [Crash investigation](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/crash-investigation.md) — onset backtracking, pre-incident timeline, suspects (including fixed-wing stall/pitot), and `--model` per-rotor counterfactuals
- [Fixed-wing analysis, model & export](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/fixed-wing.md) — airspeed & stall margin, TECS tuning, `FW_*` limits, glide & drag polar, rotational derivative ID, hold-out validation, and Gazebo/SIH export
- [VTOL flight analysis, model & export](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/vtol.md) — hover/transition/cruise split across standard (quadplane), tiltrotor, and tailsitter frames, transition quality, `when: phase == ...` checks, VTOL crash investigation, unified hover+cruise physical model ID, hold-out validation, and Gazebo/SIH export
- [Drag, vehicle model & validation](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/drag-and-model.md) — vehicle data file, EKF2 drag proposals, closed-loop model ID, and hold-out grades
- [Export, replay & compare](https://github.com/danlil240/spectra-flight/blob/main/docs/guide/export-and-replay.md) — SIH & Gazebo exports, manifests, nominal mass, closed-loop replay, and exporter plug-ins
- [Examples: CI pipeline](https://github.com/danlil240/spectra-flight/blob/main/examples/pipeline/README.md) & [PX4 SITL gate](https://github.com/danlil240/spectra-flight/blob/main/examples/sitl-gate/README.md)
- [Design doc](https://github.com/danlil240/spectra-flight/blob/main/docs/design/design.md), [physics model](https://github.com/danlil240/spectra-flight/blob/main/docs/design/physics-model.md), and [Changelog](https://github.com/danlil240/spectra-flight/blob/main/CHANGELOG.md)

---

## Current status & known limits

`0.2.0` expands `spectra-flight` across multicopters, fixed-wing aircraft, and VTOLs:

- **Proven:** end-to-end model identification, hold-out validation, export, and closed-loop
  replay are verified on simulated vehicles in PX4 v1.15.4 SIH and Gazebo (`gz_x500`); four
  public quadrotor logs replay cleanly through the replay pipeline.
- **Not yet proven on a real vehicle's own model:** none of the seven public test logs
  fits at grade B or better on all axes, so real-vehicle closed-loop round-trip validation is
  still open. If you have a high-rate (`SDLOG_PROFILE=17`) multicopter flight with stick
  doublets and climbs that you can share publicly, open an issue—it helps directly.
- **Not yet implemented:** VTOL transition fitting, Sphera exporter (private plug-in), and
  ground/water/helicopter classes. Multicopters cover the full drag suite (horizontal EKF2
  drag, power curve with best-endurance/best-range speeds, and axial vertical drag);
  fixed-wing and VTOL logs (standard/quadplane, tiltrotor, tailsitter) support full analysis,
  physical model ID, hold-out validation, and simulator export to **PX4 SIH**, **Gazebo**, and
  **MATLAB / Simulink** (`--to matlab`); any `.results.json` exports to a standalone offline
  **HTML report** (`spectra-flight report` / `analyze --html`), and any two flights can be
  compared check-by-check and parameter-by-parameter with `spectra-flight diff`.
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
