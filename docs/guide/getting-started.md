# Getting started & logging

This guide covers installing `spectra-flight`, configuring PX4 logging for tuning and model
identification, running the command line, and using the desktop app.

## Installation

### Command-line engine (Linux, Windows, macOS)

Requires Python 3.10 or later:

```bash
pip install spectra-flight
```

This installs the `spectra-flight` command (engine and CLI) with only `numpy`, `scipy`,
`pyulog`, and `pyyaml`. Everything runs locally and offline; no log leaves the machine.

### Desktop app (`spectra-flight-app`)

**Linux (Ubuntu 22.04 / 24.04 — out of the box):**

```bash
pip install "spectra-flight[app]"
```

On Linux, the `app` extra pulls PySide6, `flatbuffers`, and `spectra-plot>=0.4.2`, whose wheel
bundles `libspectra_embed.so`.

**Windows / macOS (from a Spectra source checkout):**

`spectra-plot` does not yet publish Windows or macOS wheels with the embed library. Install
the Python dependencies with `pip install "spectra-flight[app]"`, build
[Spectra](https://github.com/danlil240/Spectra) with its embed library, and point
`SPECTRA_ROOT` at the checkout (default: `../Spectra`, looking for
`<root>/build-win/spectra_embed.dll` on Windows or `<root>/build/libspectra_embed.so` on
Linux/macOS; or set `SPECTRA_EMBED_LIB` to the library file directly). If Spectra cannot be
located, the app shows every path it tried and exits with code 3.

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

## What `analyze` measures

- **Flight summary** (all vehicles): vehicle class, firmware and hardware, flight time,
  distance, maximum speed/altitude/tilt, battery used across all packs and lowest voltage,
  plus health findings for vibration, accelerometer clipping, estimator resets, GPS quality,
  RC and data-link losses, logging dropouts, and parameters changed from default. Repeated
  text log messages collapse into one timeline event with a count.
- **PID tuning** (multicopters): tracking error for rate, attitude, velocity, and position
  loops; oscillation peaks in body rates and motor commands; time spent at motor, torque, and
  integrator limits; gyro noise before and after filtering; and step responses (rise time,
  overshoot, delay, spread, and fitted curve):
  - *Attitude:* works from ordinary stabilized flight with stick input.
  - *Rate:* in Stabilized and Altitude modes, the rate setpoint is driven by the attitude
    loop reacting to motion, so the response is separated through the pilot's stick
    (`rate.<axis>.step_instrument`); Acro provides a direct rate setpoint. In Position mode
    and missions the setpoint is used directly (biased) and is usually refused.
  - *Velocity and position:* rarely excited cleanly in ordinary flights.
  - Refused measures produce no number and explain why (too little input, weak stick
    explanation, low sample rate, closed loop, poor fit, dropouts, or disagreeing windows).
  - Note: the measure `<loop>.<axis>.overshoot` is a fraction of `<loop>.<axis>.step_gain`;
    the finding displays the same value in `%`.
- **Commands** (all vehicles for command/mode checks; multicopters for setpoint response and
  limits): flight commands against acknowledgements (accepted, refused, unanswered, response
  time), time in the air not in the requested mode (failsafes), position/altitude/velocity
  setpoint tracking (RMS, worst moment, RMS per mode), offboard setpoint stream rate/gaps/
  jumps, and speed, tilt, climb rate, descent rate, and horizontal acceleration against the
  vehicle's own `MPC_*` parameters. Acro and Offboard are excluded from `MPC_*` limits.
- **Drag** (multicopters): EKF2 ballistic and momentum drag coefficients (`EKF2_BCOEF_X`,
  `EKF2_BCOEF_Y`, `EKF2_MCOEF`), wind, tilt cross-check, and copy-paste `param set` proposals.
  See [Drag & vehicle model](drag-and-model.md).
- **Vehicle model & validation** (multicopters): reduced-form physical model per log or across
  multiple logs, plus hold-out scoring with `--model`. See
  [Drag & vehicle model](drag-and-model.md).

Logs from fixed-wing and VTOL vehicles currently get the flight summary and vehicle-generic
command checks; multicopter-only analyzers report themselves as not applicable (never as pass).

## Command-line reference

```bash
spectra-flight analyze LOG [--checks FILE] [--out DIR] [--vehicle FILE] [--mass-kg KG]
                       [--model FILE] [--html] [--quiet | --progress-json]
spectra-flight report RESULTS.results.json [--out FILE.html] [--log LOG] [--no-plots] [--quiet]
spectra-flight diff BASELINE CANDIDATE [--checks FILE] [--vehicle FILE] [--mass-kg KG]
                    [--job JOB] [--changed-only] [--out FILE.json] [--html FILE.html]
                    [--fail-on-regression] [--quiet]
spectra-flight measures [LOG]
spectra-flight model LOG [LOG ...] --out FILE [--vehicle FILE] [--mass-kg KG]
                     [--holdout-every N] [--holdout-log LOG ...] [--quiet]
spectra-flight validate MODEL LOG [LOG ...] [--vehicle FILE] [--out FILE] [--quiet]
spectra-flight export MODEL --to NAME --out DIR [--mass-kg KG] [--thr-mdl-fac F]
                      [--name NAME] [--list] [--quiet]
spectra-flight replay-plan LOG --to NAME --out DIR [--segment-s S] [--max-s S] [--quiet]
spectra-flight compare REAL SIM --plan PLAN.json [--out FILE] [--quiet]
```

`analyze` prints a summary and findings table and writes `<log name>.results.json` (plus
`<log name>.results.derived.npz` when derived signals exist) into `DIR` (default: the log's
directory). `--quiet` prints only the output path; `--progress-json` streams JSON progress
lines ending with `{"done": path}` (used by the desktop app).

### Exit codes

| Code | Meaning |
|---|---|
| `0` | Completed; no check of level `fail` was broken (or files written for `model`, `validate`, `export`, `replay-plan`, `compare`) |
| `1` | Analysis finished and at least one finding has level `fail` |
| `2` | Usage or input error (missing/unreadable log, invalid YAML file, unusable model or target) |
| `3` | Internal error (or missing Spectra embed library in `spectra-flight-app`) |

## Desktop app (`spectra-flight-app`)

```bash
spectra-flight-app [LOG]
```

Open a `.ulg` via the command line, **File > Open** (`Ctrl+O`), or drag-and-drop onto the
window. Analysis runs in a separate worker process so the UI stays responsive.

- **Findings panel (left):** grouped by job, failures first. Clicking a finding jumps every
  Spectra plot to its evidence signals and time window.
- **Plot area (center):** embedded Spectra plots with linked time axes, smooth zooming on
  high-rate logs, and step-response/spectrum views.
- **Timeline & signal browser docks:** flight modes, events, and deduplicated log messages
  (clicking jumps all plots), plus a signal browser to overlay any raw logged field.
- **File menu configuration:**
  - **Checks file...** / **Use default checks** — remembered across sessions; results cached
    per check file.
  - **Vehicle file...** / **Edit vehicle file...** / **No vehicle file** — form editor with
    live unit/range validation matching `--vehicle` (warns before overwriting comments in a
    hand-written file).
  - **Mass for this log...** — per-log take-off mass override (`--mass-kg`), remembered per
    log path.
  - **Model file...** / **No model file** — scores every opened log with `--model`, showing
    the `validation` job's findings and measured-vs-predicted plots.
  - **Re-analyse (`F5`)** — bypasses the per-user results cache.

Results are cached per user (keyed by log file name, size, modification time, check file,
vehicle file, mass override, model file, and engine version), making reopening a log instant.
