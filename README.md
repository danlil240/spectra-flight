# spectra-flight

PX4 flight log analysis: an engine that turns a ULog into findings with evidence, and a
Qt 6 app that shows them on [Spectra](https://github.com/danlil240/Spectra) plots.

Status: early development. Design: [docs/design/design.md](docs/design/design.md),
physics model: [docs/design/physics-model.md](docs/design/physics-model.md).

## What works today

- Flight summary: vehicle class, firmware and hardware, flight time, distance, maximum speed,
  altitude and tilt, battery used (all packs) and lowest voltage, plus health findings for
  vibration, accelerometer clipping, estimator resets, GPS quality, RC and data-link loss,
  logging dropouts and parameters changed from default. Repeated log messages are collapsed
  into one timeline event with a count.
- Tuning for multicopters: tracking error for the rate, attitude, velocity and position
  loops; oscillation peaks in the body rates and motor commands; time at motor, torque and
  integrator limits; gyro noise before and after filtering. Findings are grouped by loop under
  Tuning; step responses and spectra are plotted over lag and frequency.
- Step responses (rise time, overshoot and delay, each with its spread, and the curve against
  the fitted model), estimated from the flight's own stick input. What to expect:
  - Attitude: works from ordinary stabilised flight with some stick input.
  - Rate: in Stabilized and Altitude the rate setpoint mostly comes from the attitude loop
    reacting to the measured motion, so the response is separated through the pilot's stick
    (the part of the setpoint the stick explains, `rate.<axis>.step_instrument`). It needs
    stick inputs on that axis. Acro gives the rate loop a direct setpoint. In Position mode and
    missions the setpoint is still used directly, which is biased there, and the curve is
    usually refused (it first moves the wrong way).
  - Velocity and position: rarely measurable from ordinary flight; none of the public test
    logs gives one.
  - A refused measure gives no number and says why (too little input, a stick that explains
    too little of the setpoint, logged too slowly, closed loop, poor fit, a rate response that
    does not settle at its setpoint, dropouts, windows that disagree); the curve is still shown
    when there is one.
- The step-response measure `<loop>.<axis>.overshoot` is a fraction of the gain
  (`<loop>.<axis>.step_gain`, the level the response settles at); the finding's value is the
  same overshoot in %.
- The app: open a log, see the summary and the findings grouped by job, click a finding to
  get its plots at the right time window, a timeline of modes, flights and messages, and a
  signal browser for adding any logged signal to the plot.

## What does not work yet

Checks as files (YAML), drag analysis, the identified vehicle model, crash investigation,
fixed-wing and VTOL analyzers, and the HTML report. Logs from fixed-wing and VTOL vehicles
get the flight summary only; the tuning analyzers report themselves as not applicable.

## Logging for tuning

The default logging profile records the loops at about 50 Hz, too slowly for oscillations or
a step response. Set `SDLOG_PROFILE` to 273 (default, bit 4 high rate, and bit 8 raw gyro
FIFO) before the flight; bit 4 alone (value 17 with the default) gives everything except the
noise analysis, which needs the raw gyro. Fly with some stick input on each axis (windows
without it are not used for the step response), and with sharp inputs or in Acro for the
rate step. The raw gyro FIFO is heavy: with an 8 kHz IMU
the logger can drop data hundreds of times a flight, and the analyses need unbroken stretches
(1.5 s for a rate step, 1 s for a spectrum), so check the logging-dropouts finding.

## Command line

```
spectra-flight analyze LOG [--out DIR] [--quiet | --progress-json]
```

Reads the ULog `LOG`, runs the analyzers and prints a table of the summary and the findings.
It writes `<log name>.results.json` (the findings, plots, measures, summary and timeline
events) and, when there are derived signals, `<log name>.results.derived.npz` beside it, into
`DIR` (default: the log's folder). `--quiet` prints only the path of the results file.
`--progress-json` prints one JSON object per line, progress first and `{"done": path}` last;
the app uses this. Nothing is sent over the network.

Exit codes:

- 0: the analysis finished and no finding failed.
- 1: the analysis finished and at least one finding has level `fail`.
- 2: usage or input error, such as a missing or unreadable log.
- 3: internal error.

## App

```
spectra-flight-app [LOG]
```

Opens the window, and `LOG` when one is given. A log can also be opened with File > Open
(Ctrl+O) or by dropping a `.ulg` file on the window. The analysis runs in a separate process;
the app only displays what the results file holds.

The app needs Spectra's Python package and embed library. Until a wheel with the embed
library is published, point `SPECTRA_ROOT` at a Spectra source checkout that has been built
(default: `../Spectra`, library at `<root>/build-win/spectra_embed.dll` or
`<root>/build/libspectra_embed.so`). `SPECTRA_EMBED_LIB` names the embed library file when it
is somewhere else. When Spectra cannot be found the app shows a message and exits with
code 3.

Results are cached per user, so reopening a log is instant. The cache folder is the
application's cache location (on Windows
`%LOCALAPPDATA%\spectra-flight\spectra-flight\cache\results\`), one folder per log, keyed by
file name, size and modification time. While the version is a development version
(`0.1.0.dev0`) the key also includes a fingerprint of the engine sources, so an engine change
is not hidden by stale results. File > Re-analyse (F5) runs the analysis again for the open
log and ignores the cache.

## Development setup

```
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[app,dev]"     # Linux: .venv/bin/python
.venv/Scripts/python -m pytest
.venv/Scripts/python -m ruff check src tests
```

The app tests are marked `gui` and run with `QT_QPA_PLATFORM=offscreen` (the test setup sets
it), so they open no windows; they are skipped when Spectra cannot be loaded.

Tests marked `reallog` use public PX4 logs from Flight Review; put them in `spike/logs/` or
set `SPECTRA_FLIGHT_TEST_LOGS`. They are skipped when the logs are absent.
