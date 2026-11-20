# Tuning milestone, multicopter: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Measure how well each multicopter control loop works from an ordinary high-rate
flight log: tracking, step response, oscillation, limits and gyro noise, each with its plot.

**Architecture:** Tuning becomes a package of independent analyzers under
`engine/analyzers/tuning/` that share one loop table and pure-math modules (deconvolution and
fit, spectra). Step responses and spectra are written as derived signals whose `t` holds lag
or frequency, drawn by `PlotView` in panels that are not linked to the timeline.

**Tech Stack:** Python 3.10+, NumPy, SciPy (`signal`, `optimize`), pyulog, PySide6, Spectra.

**Spec:** `docs/design/2026-11-20-tuning-multicopter.md` (binding), on top of
`docs/design/design.md`. The previous plan
`docs/plans/2026-11-19-engine-core-app-shell.md` describes the code this plan changes.

## Global Constraints

- Everything in the previous plan's Global Constraints still holds (engine never imports the
  app; canonical names through `engine/topic_map.py`; SI units on every value; ruff clean; no
  new dependencies; tools through `.venv/Scripts/python.exe`; commit only the files a task
  names, never `git add -A`).
- PX4 1.14 and later, public topics only. No gain suggestions anywhere, in findings or details.
- `SCHEMA_VERSION` stays 1. New results fields are optional additions with defaults.
- A measure the log cannot support gives no number: the finding has `value=None`, level
  `info`, and its detail says why and, where it helps, which logging setting fixes it
  (`SDLOG_PROFILE` bit 4 "High rate", value 16; bit 8 "Raw FIFO high-rate IMU (Gyro)",
  value 256).
- No analysis window spans a logging dropout (`log.dropouts`, `(t, duration_s)`) or the gap
  between two in-air spans.
- Comparisons resample onto a uniform grid at the measured signal's median sample rate,
  holding the setpoint (previous value) between its samples.
- Level starting points (spec): rate-loop overshoot above 30 % is `warning`; a reported
  oscillation peak is `warning`; a motor at a limit, or an integrator above 90 % of its
  limit, for more than 5 % of air time is `warning`; everything else `info`.
- Finding ids `tuning.<loop>.<axis>.<measure>`; existing `tuning.rate.<axis>.tracking` ids
  stay. Loops `rate`, `attitude`, `velocity`, `position`; axes `roll`, `pitch`, `yaw` and
  `north`, `east`, `down`.
- Public test logs live in `spike/logs/` (git-ignored), fixtures skip when absent, tests on
  them are marked `reallog`.

## Review Focus

1. Logs with dropouts (the octo test logs lost 12.5 s of 38 s): every windowed analysis must
   skip the gap, not smear across it. Pinned in Task 4 (`split_spans`) and Task 6.
2. Velocity and position setpoints that are NaN in modes that do not control them: those
   samples are excluded, and an axis that is NaN throughout is not applicable, never a crash.
   Pinned in Task 9.
3. Attitude yaw crossing plus or minus 180 degrees: no 360-degree error spike, no step-response
   artefact. Pinned in Task 8.
4. Repeated or non-increasing timestamps in a topic (seen after dropouts): resampling must
   not raise or produce NaN. Pinned in Task 4 (`uniform_pair`).
5. `sensor_gyro_fifo` messages with fewer than 32 valid samples, or zero: only the first
   `samples` values are used. Pinned in Task 10.

## Shared facts

- Test logs (all in `spike/logs/`, add constants and session fixtures to `tests/conftest.py`
  in Task 12, same `_require` pattern as today):

  | Fixture | File | What it is |
  |---|---|---|
  | `quad_log_path` | `47d788e6-2ce2-44d3-a9ff-fc62a00c3a3f.ulg` | 50 Hz default profile: must give "too slow" reasons |
  | `octo_log_path` | `34d336ff-3d61-4b6f-a03f-a285c1ffca82.ulg` | 286 Hz high-rate, no FIFO, modified PX4 |
  | `fifo_clean_path` | `bf15f2d3-34b1-43b2-883f-41e83f98993c.ulg` | Quad, 59 s in air, flies well |
  | `fifo_vibrating_path` | `fe53b4ce-501f-4772-9b26-0740dc411402.ulg` | Same quad, vibrating |
  | `fifo_unstable_path` | `0e913883-de30-43f4-8539-aa82b6da9375.ulg` | Same quad, unstable, motors 0 to 100 % |
  | `fifo_octo_path` | `e8a25ffb-249b-42d0-9ce6-2e71cb0885d6.ulg` | Coax octo, 12.5 s dropouts, no position setpoint |
  | `fifo_octo_quiet_path` | `5bb11f24-a27a-4ac2-a00a-ac00abca78be.ulg` | Same octo, little stick input |

- Quad FIFO logs: rate setpoint 220 Hz, body rate and motors 659 Hz, attitude 220 Hz,
  attitude setpoint 110 Hz, local position and setpoint 10 Hz, `rate_ctrl_status` 49 Hz,
  `control_allocator_status` 5 Hz, `sensor_gyro_fifo` 659 msg/s with 3 samples each at
  `dt` 500 us, `scale` 0.00106526, `SENS_BOARD_ROT` 0.
- `sensor_gyro_fifo` fields: `timestamp`, `timestamp_sample`, `device_id`, `dt` (us),
  `scale`, `samples`, `x[0..31]`, `y[0..31]`, `z[0..31]` (int16 counts, board frame FRD).
- `tests/synth.py` `quad_hover_log` already drives the rate response through
  `wn² / (s² + 2·ζ·wn·s + wn²)` with a pure delay (`natural_freq` 40 rad/s, `damping` 0.6,
  `rate_delay_s` 0.020), at `rate_hz` 250 for setpoint and response. Attitude setpoint and
  attitude are the integrals of rate setpoint and measured rate, so the attitude loop has the
  same transfer function: a known answer for Task 8 too.
- Known answers for a step of that system with gain 1: overshoot
  `exp(-ζπ/√(1-ζ²))` (9.48 % at ζ 0.6); rise time (10 to 90 %) is computed in the test by
  `scipy.signal.step` on a fine grid, never hard-coded.

## File structure

```
src/spectra_flight/
  engine/
    fifo.py                        Task 10  unroll_fifo
    topic_map.py                   Tasks 4, 7, 8, 9, 10  new canonicals
    results.py                     Task 3   PlotPanel.x
    analyzers/
      __init__.py                  Tasks 1, 4  registry
      summary/                     Task 1   was summary.py
        __init__.py                run, ANALYZER, CANONICALS, constants
        flight.py                  speed, altitude, tilt, distance, battery, summary entries
        health.py                  the _Check producers
        events.py                  timeline events and message events
      tuning/                      Task 4
        __init__.py                ANALYZERS
        loops.py                   Loop, LOOPS, loop_pair, split_spans, uniform_pair
        tracking.py                Task 4 (was rate_tracking.py); Tasks 8, 9 add loops
        step_response.py           Task 5   pure math
        step.py                    Task 6   step-response analyzer
        spectrum.py                Task 7   welch_in_air, find_peaks_db, strongest_window
        oscillation.py             Task 7
        limits.py                  Task 7
        attitude.py                Task 8   quaternion helpers
        noise.py                   Task 10
  app/
    main_window.py                 Task 2   keeps the public API
    window_docks.py                Task 2   DocksMixin
    window_tasks.py                Task 2   TasksMixin
    plot_panel.py                  Task 3
    findings_panel.py              Task 11
tests/
  synth.py                         Tasks 6, 9, 10 new knobs
  engine/test_tuning_*.py          one per tuning module
```

---

### Task 1: Split `summary.py` into a package

Pure move: no behaviour change, no test changes except imports.

**Files:**
- Create: `src/spectra_flight/engine/analyzers/summary/{__init__,flight,health,events}.py`
- Delete: `src/spectra_flight/engine/analyzers/summary.py`
- Test: existing `tests/engine/test_summary.py`, `tests/engine/test_pipeline.py`

**Interfaces:**
- Produces: `spectra_flight.engine.analyzers.summary` still exports `ANALYZER`, `CANONICALS`,
  `run`, `RESET_ROUTINE_S`, `MESSAGE_MERGE_GAP_S` and every other public constant the module
  has today.

- [ ] **Step 1:** Move code: `flight.py` gets `_horizontal_speed` through `_summary_entries`
  and `_overview`; `health.py` gets `_Check` and every `_vibration`..`_abnormal_end`
  producer; `events.py` gets `_events`, `_message_events`; shared helpers (`_within`,
  `_hull`, `_around`, `_plot`, `_level`, `_first_hit`, `_entry`) go in `__init__.py` only if
  two modules need them, else in their one user. `run` and `ANALYZER` stay in `__init__.py`.
- [ ] **Step 2:** Run `.venv/Scripts/python.exe -m pytest -q` and `ruff check src tests`.
  Expected: same pass count as before the move (347), ruff clean.
- [ ] **Step 3:** Commit `src/spectra_flight/engine/analyzers/summary*` with message
  "Split the summary analyzer into flight, health and events modules".

### Task 2: Split `main_window.py`

Pure move into mixins. `MainWindow`'s public API and the private attributes tests use
(`_center`, `_message`, `_reset_views`) stay on `MainWindow`.

**Files:**
- Create: `src/spectra_flight/app/window_docks.py`, `src/spectra_flight/app/window_tasks.py`
- Modify: `src/spectra_flight/app/main_window.py`
- Test: existing `tests/app/test_main_window*.py`

**Interfaces:**
- Produces: `class DocksMixin` with `_build_docks`, `_wire_docks`, `_show_in_docks`,
  `_centre_on`, `add_signal`, `_update_px4_action`, `_open_in_px4`;
  `class TasksMixin` with `_topics_for` (module function), `_missing_topics`,
  `run_with_topics`, `_run_task`, `_finish_task`, `_on_task_done`, `_on_task_failed`,
  `_busy`. `class MainWindow(DocksMixin, TasksMixin, QMainWindow)`.

- [ ] **Step 1:** Move the methods. `load_ulog` and `ensure_topics` are now imported in
  `window_tasks.py`, so change the tests that monkeypatch `main_window_module.load_ulog` to
  patch `spectra_flight.app.window_tasks.load_ulog`, in the same commit.
- [ ] **Step 2:** Run the full suite and ruff. Expected: all pass, ruff clean.
- [ ] **Step 3:** Commit the three app files and any test whose monkeypatch target changed:
  "Split the main window into docks and background-task mixins".

### Task 3: Plots that are not over time

**Files:**
- Modify: `src/spectra_flight/engine/results.py`, `src/spectra_flight/app/plot_panel.py`,
  `src/spectra_flight/app/main_window.py` (`whole_flight_action` stays on time panels)
- Test: `tests/engine/test_results.py`, `tests/app/test_plot_panel.py`

**Interfaces:**
- Produces: `PlotPanel.x: str = "time"`, one of `PANEL_X = ("time", "lag", "frequency")`;
  `read_results` rejects another value with ValueError naming the plot. `PlotView` labels:
  `"time since log start (s)"`, `"time after step (s)"`, `"frequency (Hz)"`.

- [ ] **Step 1: Failing tests**
  - `test_panel_x_round_trips_and_defaults_to_time`: write a plot with a `"lag"` panel and a
    default panel; read back `x == "lag"` and `x == "time"`; a file without `x` reads `"time"`.
  - `test_invalid_panel_x_rejected`: `x="bogus"` raises ValueError matching `"bogus"`.
  - `test_lag_panel_is_not_linked_to_the_time_range` (gui): a spec with a time panel and a lag
    panel (`derived:` signal with `t` 0..0.5); `set_time_range(10, 20)` changes the time
    panel's x limits only; the lag panel keeps `(0, 0.5)`; `time_range_changed` carries
    `(10, 20)`.
  - `test_zooming_a_lag_panel_emits_no_time_range` (gui): simulate `_on_view` on the lag panel;
    no `time_range_changed` emission.
  - `test_each_panel_kind_gets_its_own_x_label` (gui): last time panel shows the time label,
    the lag panel `"time after step (s)"`, a frequency panel `"frequency (Hz)"`.
  - `test_highlight_shades_time_panels_only` (gui): with a highlight, only time panels get the
    shading bar.
- [ ] **Step 2:** Run them; expect failures (`PlotPanel` has no `x`).
- [ ] **Step 3:** Implement. `_Panel` gets `x: str`; `show_plot` copies `x`; `_apply_range`,
  `_on_view`, `_full` and the window zoom consider time panels only; a lag or frequency panel
  sets its x limits once to its data span and keeps them. `add_signal` always adds to (or
  creates) a time panel.
- [ ] **Step 4:** Run the two test files, then the full suite. Expected: pass.
- [ ] **Step 5:** Commit: "Plot panels over lag or frequency, not linked to the timeline".

### Task 4: Tuning package, loop table, resampling helpers

Moves `rate_tracking.py` into the package without changing its findings (delay included for
now) and adds the shared helpers later tasks use.

**Files:**
- Create: `src/spectra_flight/engine/analyzers/tuning/{__init__,loops,tracking}.py`
- Delete: `src/spectra_flight/engine/analyzers/rate_tracking.py`
- Modify: `src/spectra_flight/engine/analyzers/__init__.py`
- Test: rename `tests/engine/test_rate_tracking.py` to `tests/engine/test_tuning_tracking.py`;
  create `tests/engine/test_tuning_loops.py`

**Interfaces:**
- Produces, in `loops.py`:
  - `@dataclass(frozen=True) class Loop: name: str; axes: tuple[str, ...];
    setpoint: tuple[str, ...]; measured: tuple[str, ...]; unit: str; window_s: float;
    response_s: float; min_input: float` (canonical names per axis, same order as `axes`).
  - `LOOPS: dict[str, Loop]`, now only `"rate"`: axes roll/pitch/yaw, canonicals
    `rate.<axis>.setpoint` / `rate.<axis>.measured`, unit `rad/s`, `window_s` 1.5,
    `response_s` 0.5, `min_input` 0.05.
  - `split_spans(spans: list[Span], dropouts: list[tuple[float, float]]) -> list[Span]`:
    in-air spans cut at every dropout.
  - `uniform_pair(sp: Signal, meas: Signal, t0: float, t1: float, fs: float)
    -> tuple[np.ndarray, np.ndarray, np.ndarray]`: grid, held setpoint, interpolated
    measurement; tolerates repeated or non-increasing timestamps (sort, drop duplicates).
  - `median_rate(t: np.ndarray) -> float` (Hz, from positive diffs).
- `tuning.ANALYZERS: list[Analyzer]`, registry `ALL = [summary.ANALYZER, *tuning.ANALYZERS]`.
- `tracking.ANALYZER` keeps the analyzer name `"rate_tracking"` until Task 8 renames it
  `"loop_tracking"`.

- [ ] **Step 1: Failing tests** in `test_tuning_loops.py`:
  - `test_split_spans_cuts_at_dropouts`: `[(0, 10)]` with dropout `(4.0, 1.0)` gives
    `[(0, 4), (5, 10)]`; a dropout outside every span changes nothing.
  - `test_uniform_pair_holds_the_setpoint`: setpoint samples at 0, 0.1 with values 1, 2;
    grid at 100 Hz; held values are 1 up to 0.09 and 2 from 0.1.
  - `test_uniform_pair_tolerates_repeated_timestamps`: measurement with a repeated time
    gives finite output and no exception.
- [ ] **Step 2:** Run; expect ImportError.
- [ ] **Step 3:** Implement `loops.py`; move `rate_tracking.py` to `tuning/tracking.py`,
  using `split_spans` for its spans; update imports in the renamed test file.
- [ ] **Step 4:** Full suite. Expected: all pass (the tracking tests unchanged in substance).
- [ ] **Step 5:** Commit the package, registry and both test files: "Tuning package with a
  loop table and shared resampling helpers".

### Task 5: Step response math

Pure functions, no `AnalysisContext`.

**Files:**
- Create: `src/spectra_flight/engine/analyzers/tuning/step_response.py`
- Test: `tests/engine/test_tuning_step_response.py`

**Interfaces:**
- Produces:
  - `@dataclass class StepCurve: t: np.ndarray; mean: np.ndarray; std: np.ndarray;
    windows: list[Span]; inputs: np.ndarray; curves: np.ndarray` (one entry or row per
    kept window; `inputs` is the setpoint std in that window).
  - `deconvolve(sp: Signal, meas: Signal, spans: list[Span], loop: Loop, fs: float)
    -> StepCurve | str` (a str is the reason nothing came out).
  - `@dataclass class StepFit: gain: float; wn: float; zeta: float; delay_s: float;
    rise_time_s: float; overshoot: float; nrmse: float; std: dict[str, float]`
    (std keys `delay_s`, `rise_time_s`, `overshoot`).
  - `fit_step(curve: StepCurve, fs: float) -> StepFit | str`.
  - Constants: `HOP_FRACTION = 0.25`, `REGULARISATION = 0.01`, `MIN_WINDOWS = 5`,
    `MAX_NRMSE = 0.1`, `MIN_RISE_SAMPLES = 5`, `BOOTSTRAP = 30`.

Algorithm for `deconvolve` (the spec leaves the details; these are the decisions):

```python
# for each span, windows of loop.window_s with hop HOP_FRACTION * window_s
x, y = uniform_pair(sp, meas, w0, w1, fs)[1:]       # setpoint, measured on the grid
if np.std(x) < loop.min_input: skip window
taper = np.hanning(n); X = rfft((x - x.mean()) * taper); Y = rfft((y - y.mean()) * taper)
H = Y * conj(X) / (abs(X)**2 + REGULARISATION * mean(abs(X)**2))
step = cumsum(irfft(H, n))[: round(loop.response_s * fs)]
# mean and std over kept windows; fewer than MIN_WINDOWS -> reason string
```

`fit_step` fits `gain · wn² / (s² + 2ζ·wn·s + wn²) · e^(-s·delay)` to `curve.mean` with
`scipy.optimize.least_squares` (bounds gain 0.2..2, wn 1..π·fs, ζ 0.05..3, delay
0..response_s/2), computes rise time (10 to 90 % of gain) and overshoot ((peak − gain)/gain)
from the fitted model on a 10x finer grid, and the std of those three from `BOOTSTRAP`
refits on windows resampled with replacement (fixed seed). Reasons: `nrmse > MAX_NRMSE`
("the step response does not fit a second-order loop"); rise time shorter than
`MIN_RISE_SAMPLES / fs` ("logged too slowly: ...", naming the measured rate in Hz and
`SDLOG_PROFILE` bit 4).

- [ ] **Step 1: Failing tests** (inputs from `quad_hover_log`, rate loop, roll axis):
  - `test_fit_recovers_the_generator_system` parametrised over (ζ, delay) in
    (0.6, 0.020), (0.35, 0.020), (0.9, 0.050): delay within 3 ms; overshoot within 2
    percentage points of `exp(-ζπ/√(1-ζ²))·100`; rise time within 10 % of the value from
    `scipy.signal.step` of the true system.
  - `test_curve_spread_is_reported`: `std` has the curve's length and is finite and > 0.
  - `test_flat_setpoint_gives_a_reason` (`flat_setpoint=True`): returns a str containing
    `"input"`.
  - `test_slow_logging_gives_a_reason` (`rate_hz=50`): `fit_step` returns a str containing
    `"logged too slowly"` and `"50 Hz"`.
  - `test_windows_never_cross_a_span_gap`: spans `[(8, 50), (70, 110)]`: every kept window
    lies inside one span.
- [ ] **Step 2:** Run; expect ImportError.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** Run the file; expected pass, under 10 s.
- [ ] **Step 5:** Commit: "Step response by deconvolution with a second-order-plus-delay fit".

### Task 6: Step-response analyzer for the rate loop

The fitted delay replaces the cross-correlation delay, which is deleted from `tracking.py`.

**Files:**
- Create: `src/spectra_flight/engine/analyzers/tuning/step.py`
- Modify: `tuning/tracking.py` (remove `_delay_s`, `_segment_curve`, the delay constants and
  delay text), `tuning/__init__.py`, `tests/synth.py` (knob `dropout_s: float = 0.0`, a 1 s
  dropout at that time added to `dropouts`)
- Test: `tests/engine/test_tuning_step.py`; move the delay tests out of
  `test_tuning_tracking.py`

**Interfaces:**
- Consumes: `deconvolve`, `fit_step`, `LOOPS`, `split_spans`, `median_rate`.
- Produces: analyzer `"step_response"`, job `tuning`, multicopter. Per loop and axis:
  - Finding `tuning.<loop>.<axis>.step`, title `"Roll rate step response"`, value overshoot
    in `%`, `limit` 30 with `limit_kind="max"` for the rate loop only, level per Global
    Constraints, detail e.g. `"Roll rate step response: rise 32 ± 3 ms, overshoot 28 ± 4 %,
    delay 14 ± 2 ms (41 windows)."`; when gated, `value=None` and the reason.
  - Plot `tuning.<loop>.<axis>.step`: panel 1 `x="lag"` with `derived:<loop>.<axis>.step`,
    `.step_hi`, `.step_lo` (mean, ±1 std) and, when fitted, `.step_fit`; panel 2 `x="time"`
    setpoint and measured. Finding window and plot window: the kept window with the largest
    `inputs` value.
  - Measures `<loop>.<axis>.{rise_time_s, overshoot, delay_s, damping, natural_freq_rad_s}`
    and `<loop>.<axis>.{rise_time_s, overshoot, delay_s}_std` when fitted.
  - A curve that exists but does not fit still gets its plot.

- [ ] **Step 1: Failing tests:** `test_rate_step_findings_on_the_synthetic_flight` (three
  findings, measures present, delay within 3 ms of 0.020); `test_overshoot_above_30_percent_
  warns` (`damping=0.3`); `test_delay_follows_the_injected_delay` (0.020 vs 0.050, difference
  within 3 ms); `test_a_dropout_is_not_crossed` (`dropout_s=40`: no kept window contains
  40..41, checked on `deconvolve(..., split_spans(air, log.dropouts), ...)`);
  `test_step_plot_has_a_lag_panel_and_a_time_panel`; and the moved
  `test_flat_setpoint_gives_no_delay_number` now asserting `rate.roll.delay_s` absent and the
  step finding's detail mentions the input.
- [ ] **Step 2:** Run; expect failures.
- [ ] **Step 3:** Implement `step.py`; strip the delay from `tracking.py` (detail becomes
  `"Roll rate follows its setpoint with 0.08 rad/s RMS error."`).
- [ ] **Step 4:** Full suite; update `test_pipeline.py` / app tests only where they asserted
  the old delay text. Expected: pass.
- [ ] **Step 5:** Commit: "Rate-loop step response; the fitted delay replaces correlation".

### Task 7: Oscillation and limits

**Files:**
- Create: `tuning/spectrum.py`, `tuning/oscillation.py`, `tuning/limits.py`
- Modify: `engine/topic_map.py` (canonicals `rate_ctrl.<axis>_integ` →
  `rate_ctrl_status.{rollspeed,pitchspeed,yawspeed}_integ`;
  `allocator.unallocated_torque{0,1,2}` → `control_allocator_status.unallocated_torque[i]`),
  `tuning/__init__.py`, `tests/synth.py` (knobs `motor_saturation_s: float = 0.0` pins motor 0
  at 1.0 for that many seconds from 30 s; `integrator_windup: bool = False` adds a
  `rate_ctrl_status` topic at 50 Hz whose roll integrator sits at 0.95 · `MC_RR_INT_LIM`
  from 30 to 40 s and is 0 otherwise; params gain `MC_RR_INT_LIM` 0.3)
- Test: `tests/engine/test_tuning_spectrum.py`, `test_tuning_oscillation.py`,
  `test_tuning_limits.py`

**Interfaces:**
- `spectrum.py`: `welch_in_air(sig: Signal, spans: list[Span]) -> tuple[np.ndarray,
  np.ndarray] | None` (frequency Hz, PSD, averaged over spans weighted by length, segments of
  about 1 s, None when no span holds one segment); `find_peaks_db(f, psd, f_max: float)
  -> list[tuple[float, float]]` (frequency, RMS amplitude in the band ±2 bins), peaks at least
  `PEAK_PROMINENCE_DB = 10` above a 15-bin median floor, between `MIN_PEAK_HZ = 2` and
  `0.8 · f_max`, at most 3, strongest first; `strongest_window(sig, spans, band: tuple[float,
  float], length_s: float = 5.0) -> Span`.
- `oscillation.py`: analyzer `"oscillation"`. Findings `tuning.oscillation.<axis>` (body
  rate) and `tuning.oscillation.motors` (mean of the motors' PSDs; detail names the motor
  with the largest peak). Value: largest peak amplitude (rad/s, or unitless for motors) or
  0.0 with detail "no oscillation peak" (`info`); any peak is `warning`. Plot: panel 1
  `x="frequency"` PSD in dB (`derived:oscillation.<axis>.psd`), panel 2 time, the signal over
  `strongest_window` of the largest peak. Body-rate Nyquist below 25 Hz: `value=None`, reason
  names the rate and `SDLOG_PROFILE` bit 4.
- `limits.py`: analyzer `"limits"`. `tuning.limits.motors` (worst motor's fraction of air
  time at ≤ 0.01 or ≥ 0.99, in %; detail lists each motor above 1 % and the command rate in
  Hz); `tuning.limits.torque` (fraction of air time any `|unallocated_torque|` > 0.05, per
  axis in detail); `tuning.limits.integrator.<axis>` (fraction of air time
  `|integ| ≥ 0.9 · MC_{RR,PR,YR}_INT_LIM`). Levels: > 5 % is `warning`. Missing topic or
  parameter: not applicable for that item only (`AnalyzerOutput.not_applicable`).

- [ ] **Step 1: Failing tests:** spectrum: a 14 Hz sine plus noise gives one peak at
  14 ± 1 Hz with amplitude within 10 % of `A/√2`; white noise gives no peak.
  Oscillation: `rate_osc_hz=14` gives `tuning.oscillation.roll` warning at 14 ± 1 Hz with
  window inside 30..40 s; the clean synthetic flight gives `info` with value 0.0; `rate_hz=40`
  gives the "too slow" reason. Limits: `motor_saturation_s=5` gives motors warning near
  `5 / air_time · 100` % (within 1 point); the clean flight is `info`;
  `integrator_windup=True` gives roll integrator warning about `10 / air_time · 100` %; no
  `rate_ctrl_status` topic gives a not-applicable entry for the integrators only.
- [ ] **Step 2:** Run; expect ImportError.
- [ ] **Step 3:** Implement the three modules and register both analyzers.
- [ ] **Step 4:** Run the files and the full suite. Expected: pass.
- [ ] **Step 5:** Commit: "Oscillation peaks and limits (motors, torque, integrators)".

### Task 8: Attitude loop

**Files:**
- Create: `tuning/attitude.py`
- Modify: `tuning/loops.py` (add `"attitude"`), `tuning/tracking.py` and `tuning/step.py` (use
  a per-loop signal source, below), rename tracking analyzer to `"loop_tracking"`
- Test: `tests/engine/test_tuning_attitude.py`, extend `test_tuning_tracking.py`,
  `test_tuning_step.py`

**Interfaces:**
- `attitude.py`: `quat_to_euler(q: np.ndarray) -> np.ndarray` (shape (3, n), rad, yaw
  unwrapped with `np.unwrap`); `attitude_error(q_sp: np.ndarray, q: np.ndarray) -> np.ndarray`
  ((3, n) roll, pitch, yaw error from the rotation `q⁻¹ ⊗ q_sp` as a rotation vector, so no
  wrap); `attitude_signals(log, t_ref: np.ndarray) -> tuple[list[Signal], list[Signal],
  list[Signal]] | str` (setpoint angles, measured angles, errors on the measured attitude's
  times; setpoint quaternion held then normalised).
- `loops.py`: `Loop` gains `source: str` (`"canonical"` or `"attitude"`); a helper
  `loop_pair(ctx, loop, axis) -> tuple[Signal, Signal] | str` hides the difference.
  `"attitude"`: unit `rad`, `window_s` 3.0, `response_s` 1.0, `min_input` 0.02. Derived
  signals `attitude.<axis>.setpoint`, `.measured`, `.error` are saved so findings can point
  at them.

- [ ] **Step 1: Failing tests:** `test_quat_to_euler_round_trips` (the synth's
  `_euler_to_quaternion` inverse within 1e-9); `test_yaw_wrap_gives_no_error_spike`
  (setpoint yaw 179°, measured −179°: error 2° not 358°); `test_attitude_step_matches_the_rate
  _system` (synthetic: delay within 3 ms of 0.020, overshoot within 2 points of 9.48 %);
  `test_attitude_tracking_findings` (three `tuning.attitude.<axis>.tracking` findings, unit
  `rad`).
- [ ] **Step 2:** Run the new tests; expect failures.
- [ ] **Step 3:** Implement to the Interfaces above.
- [ ] **Step 4:** Run the task's test files, then the full suite and ruff; expect pass.
- [ ] **Step 5:** Commit: "Attitude loop: tracking and step response from quaternions".

### Task 9: Velocity and position loops

**Files:**
- Modify: `engine/topic_map.py` (`velocity_setpoint.{x,y,z}` →
  `vehicle_local_position_setpoint.v{x,y,z}`, `position_setpoint.{x,y,z}` →
  `vehicle_local_position_setpoint.{x,y,z}`), `tuning/loops.py` (add loops), `tests/synth.py`
  (knob `velocity_loop: bool = False`: adds `vehicle_local_position_setpoint` at 10 Hz with
  velocity steps of ±2 m/s every 8 s on one axis at a time, and makes measured velocity the
  setpoint through `wn` 4 rad/s, ζ 0.7, delay 0.2 s; positions are the integrals; with the
  knob off nothing changes)
- Test: extend `test_tuning_tracking.py`, `test_tuning_step.py`

**Interfaces:**
- `"velocity"`: axes north/east/down mapped to x/y/z, unit `m/s`, `window_s` 10.0,
  `response_s` 3.0, `min_input` 0.2. `"position"`: unit `m`, `window_s` 20.0,
  `response_s` 5.0, `min_input` 0.3.
- Samples where the setpoint is NaN are excluded before windowing; an axis NaN throughout the
  air is not applicable for that axis with reason "no <loop> setpoint in flight (not
  controlled in the modes flown)".

- [ ] **Step 1: Failing tests:** `test_velocity_step_matches_the_generator` (delay within
  0.05 s of 0.2, overshoot within 3 points of the ζ 0.7 value); `test_position_tracking_
  findings_exist`; `test_nan_setpoint_axis_is_not_applicable` (velocity setpoint z all NaN);
  `test_partial_nan_setpoint_is_excluded` (NaN for 20 s: findings still present, no NaN in
  measures).
- [ ] **Step 2:** Run the new tests; expect failures.
- [ ] **Step 3:** Implement to the Interfaces above.
- [ ] **Step 4:** Run the task's test files, then the full suite and ruff; expect pass.
- [ ] **Step 5:** Commit: "Velocity and position loops".

### Task 10: Raw gyro FIFO and noise

**Files:**
- Create: `src/spectra_flight/engine/fifo.py`, `tuning/noise.py`
- Modify: `engine/topic_map.py` (canonical `gyro_fifo.dt` → `sensor_gyro_fifo.dt`, used only
  so filtered loading includes the topic), `tuning/__init__.py`, `tests/synth.py` (knob
  `gyro_fifo: bool = False`: a `sensor_gyro_fifo` topic, 2 kHz, 4 samples per message with
  the last message of each second holding 2, counts = (measured rate + 0.05 rad/s sine at
  120 Hz) / scale; `vehicle_angular_velocity` unchanged; params `IMU_GYRO_CUTOFF` 30,
  `IMU_DGYRO_CUTOFF` 20, `SENS_BOARD_ROT` 0)
- Test: `tests/engine/test_fifo.py`, `tests/engine/test_tuning_noise.py`

**Interfaces:**
- `unroll_fifo(fields: dict[str, np.ndarray]) -> tuple[np.ndarray, np.ndarray]`: times
  (s, shape (n,)) and rad/s (shape (3, n)), using only the first `samples` of each message,
  sample k at `timestamp_sample` offset by `k · dt` in the direction the PX4
  `SensorGyroFifo.msg` defines (check the message definition; spectra do not depend on it,
  ordering does).
- `board_to_body(xyz: np.ndarray, rotation: int) -> np.ndarray | None`: PX4 rotations 0 to 7
  (yaw 0..315 in 45° steps) and 8 to 15 (roll 180 then the same yaw); None for any other value.
- `noise.py`: analyzer `"noise"`. Applies when `sensor_gyro_fifo` exists, or `sensor_gyro` is
  logged at 400 Hz or more; else not applicable naming `SDLOG_PROFILE` bit 8 (value 256).
  Rotation None: not applicable with reason naming the `SENS_BOARD_ROT` value. Findings
  `tuning.noise.<axis>`, level `info`, value: raw noise RMS above `NOISE_FROM_HZ = 20` in
  rad/s; detail: raw and filtered RMS above 20 Hz, the filter parameters (`IMU_GYRO_CUTOFF`,
  `IMU_DGYRO_CUTOFF`, `IMU_GYRO_NF0_FRQ`/`_BW`, `IMU_GYRO_NF1_FRQ`/`_BW`,
  `IMU_GYRO_DNF_EN`), the up-to-3 dominant raw peaks. Plot: one `x="frequency"` panel, raw
  and filtered PSD in dB (`derived:noise.<axis>.raw_psd`, `.filtered_psd`). Measures
  `noise.<axis>.raw_rms`, `noise.<axis>.filtered_rms`.

- [ ] **Step 1: Failing tests:** `test_unroll_uses_only_valid_samples` (a message with
  `samples=2` contributes 2 values; `samples=0` none); `test_unrolled_times_are_increasing_
  at_dt`; `test_board_rotation_yaw_90_swaps_axes`; `test_noise_finds_the_120_hz_line`
  (`gyro_fifo=True`: a raw peak at 120 ± 2 Hz, raw RMS above the filtered RMS);
  `test_no_raw_gyro_is_not_applicable_with_the_profile_bit` (reason contains `"256"`).
- [ ] **Step 2:** Run the new tests; expect failures.
- [ ] **Step 3:** Implement to the Interfaces above.
- [ ] **Step 4:** Run the task's test files, then the full suite and ruff; expect pass.
- [ ] **Step 5:** Commit: "Raw gyro FIFO and noise before and after filtering".

### Task 11: Second level in the findings tree

**Files:**
- Modify: `src/spectra_flight/app/findings_panel.py`
- Test: `tests/app/test_findings_panel.py`

**Interfaces:**
- `TUNING_GROUPS = {"rate": "Rate", "attitude": "Attitude", "velocity": "Velocity",
  "position": "Position", "oscillation": "Oscillation", "limits": "Limits", "noise": "Noise"}`,
  keyed by the finding id's second part; ids with another second part go in a group titled
  with that part capitalised. Other jobs keep one level. A group row shows its worst level.
- `first_needing_attention` and `select_finding` work at any depth.

- [ ] **Step 1: Failing tests:** `test_tuning_findings_are_grouped_by_loop` (findings
  `tuning.rate.roll.tracking`, `tuning.oscillation.roll` give groups Rate and Oscillation
  under Tuning); `test_group_rows_show_the_worst_level`;
  `test_first_needing_attention_finds_a_nested_failure`; `test_summary_findings_stay_one_
  level_deep`.
- [ ] **Step 2:** Run the new tests; expect failures.
- [ ] **Step 3:** Implement to the Interfaces above.
- [ ] **Step 4:** Run the task's test files, then the full suite and ruff; expect pass.
- [ ] **Step 5:** Commit: "Group tuning findings by loop in the findings tree".

### Task 12: Real logs, level check, and the record

**Files:**
- Modify: `tests/conftest.py` (five fixtures from Shared facts), every
  `tests/engine/test_tuning_*.py` (one `reallog` test each), `README.md` (what works today,
  the logging profile to use), `docs/plans/2026-11-20-tuning-multicopter.md` (amendments)

- [x] **Step 1: Regression tests (`reallog`):**
  - `fifo_clean_path`: rate step fitted on roll and pitch; no oscillation warning on any axis;
    noise findings on all three axes.
  - `fifo_vibrating_path` and `fifo_unstable_path`: an oscillation warning on roll or pitch.
  - `fifo_unstable_path`: `tuning.limits.motors` warning.
  - `fifo_octo_path`: analysis completes; no kept step window overlaps a dropout; position
    loop not applicable (no setpoint logged).
  - `fifo_octo_quiet_path`: rate step gated by input on at least one axis.
  - `quad_log_path` (50 Hz): rate step gives "logged too slowly" on every axis.
  - `octo_log_path`: completes; values recorded as regression numbers with tolerances.
- [x] **Step 2:** Run them. Where a level starting point contradicts a row above (for
  example the clean log warns), adjust the constant, record old and new value and the reason
  under Amendments in this plan; never adjust the test to fit.
- [ ] **Step 3** (left for Daniel, see Amendments): Open `bf15f2d3` and `fe53b4ce` on Flight Review and compare its rate step
  response plots with the app's by eye; note differences under Amendments.
- [x] **Step 4:** Full suite and ruff; `graphify update .`.
- [x] **Step 5:** Commit the tests, conftest, README and plan: "Tuning: regression on the
  public high-rate logs; record level changes".

## Amendments made during execution

These supersede the task text above where they differ.

### Step response

- Task 5: the estimator is **time-domain regularised least-squares deconvolution**, not the
  per-window frequency-domain Wiener deconvolution of approach A. On the synthetic doublets
  the Wiener method gave delays 8 to 38 ms early and overshoot 12 to 22 points high, from the
  taper and the edges of 1.5 s windows, although the fit to its curve was good. The new method
  uses the same kept windows: each regression row takes y[k] on x[k] .. x[k-N+1] only where
  that history lies inside the window (covariance method, no taper, no window-edge bias), the
  normal equations of all kept windows are summed and solved with a ridge of
  `REGULARISATION` (1e-3) times the mean diagonal. The output is the same kind of thing: a step
  curve with its spread from the windows with stick input, then the second-order-plus-delay
  fit. Synthetic errors after the change: delay -0.06 to -0.21 ms, overshoot within 0.25
  points, rise time within 0.8 %. The anti-goal (a step response that looks precise and is
  not) outranked the method detail. The app's curves and numbers therefore differ from Flight
  Review's by design.
- Task 5: each window starts on the first measurement sample at or after its nominal start.
  A start between samples biased the delay by up to half a sample period.
- Task 5: the spread is a **block bootstrap**: it resamples blocks of consecutive kept
  windows, block size max(4, ceil(candidate windows / 200)), whose normal equations are
  summed as windows are accepted. Windows overlap (four at a hop of 0.25 cover one window of
  new data), so single windows are not independent; the blocks also bound memory to about
  200 N x N matrices. `StepCurve.curves` holds one bootstrap curve per row. `fit_step` fits the
  mean curve and takes the parameter spread from refitting each bootstrap curve; when more
  than half of the refits never reach 90 % the spread is unknown and `StepFit.note` says why.
- Task 6: a **variance-accounted-for gate**, `MIN_VAF` 0.5, over the kept windows' regression
  rows: VAF = 1 - sum((y - Xh)^2) / sum((y - mean y)^2). Below it the curve is refused ("the
  measured rate follows its setpoint too loosely ... the model explains N %"). It was added
  because a noise-dominated synthetic case published overshoot 0 +- 2 % against a true 9.5 %
  and a wrong "logged too slowly" reason. Measure `<loop>.<axis>.step_vaf`; not applied to
  differenced loops.
- Task 8: a **skill gate** on every loop, `MIN_SKILL` 0.5: skill = 1 - SSE(model) /
  SSE(a model with no dynamics, measured = setpoint), over the kept windows on the loop's level
  signal (angles for differenced loops, residuals detrended per window). Angle VAF passed
  trivial models (0.95 to 0.9998), and the 286 Hz octo's yaw, whose setpoint PX4 regenerates
  from the heading, was published as rise 86 ms, overshoot 16 %, delay 0. Below the gate:
  "follows its setpoint without measurable dynamics ... (skill N %)". Measure `step_skill`; the
  detail reads "model explains N % of what the setpoint alone does not".
- Ruling 2, revised in Task 6: `fit_step` checks the fit residual (`MAX_NRMSE` 0.1) first,
  then too slow (rise under `MIN_RISE_SAMPLES` 5 samples). A nonsense fit never produces a
  too-slow reason; with the VAF gate upstream a coarse but clean log still reaches the
  too-slow gate.
- Tasks 8 and 9: attitude and position are **differenced** loops (`Loop.differenced`): they
  are deconvolved on their sample-to-sample changes. A linear system commutes with
  differencing; the offset drops out, so heading offset and drift no longer bias the attitude
  delay (13 ms against a true 20 ms) or break yaw near 180 degrees. Rate and velocity are not
  differenced.
- Task 9: the setpoint is **held** (zero order) for rate, attitude and velocity, whose
  setpoints are step-like, and **interpolated** for position (`Loop.hold_setpoint` False):
  PX4's 10 Hz position setpoint is a smooth trajectory, and holding it lagged it by about half
  a sample and biased the delay.
- Task 9: in-air spans are cut where the setpoint is NaN (an axis the flight mode does not
  control) **before** windows are laid, so a finite run is not lost to the hop grid. When at
  least one window length is missing the reason says the setpoint is missing for N s.
- Task 12: when no window fits in the air at all (and the setpoint is not missing for a
  window length), the reason no longer says "only 0 windows have enough setpoint input", which
  blamed a stick that was never looked at (both octo FIFO logs showed it). It says "no in-air
  span between logging dropouts holds one 1.5 s window (the longest is 0.15 s)" when the
  dropouts are why (the air time held a window before they cut it, and holds none after), and
  "no unbroken in-air span holds one 20 s window (the longest is 12 s)" otherwise, a short
  flight say (review fix round 1). `deconvolve` takes the in-air spans before the dropouts cut
  them (`in_air`) to tell the two apart.
- Task 12, review fix round 1 (controller ruling): an **inverse-response gate** in `fit_step`,
  for every loop. When the mean step curve's minimum before it first reaches 10 % of its final
  value (the median of its last fifth) is below -`MAX_INVERSE` (0.2) of that final value, the
  curve is refused with "the step response first moves the wrong way (to -0.43 of its final
  value): the rate setpoint follows the measured attitude in this mode (closed loop), so the
  step cannot be separated; fly in Acro or with sharp stick inputs". The curve is still
  plotted. It runs before the fit: a closed-loop curve is not evidence of a loop shape either
  way. The synthetic tests are unaffected.
- Task 12, review fix round 2: the cause is named from the flight mode the kept windows
  spend most time in (`ctx.segments.modes`, from `status.nav_state`), and only when the mode
  implies it: rate in any mode but Acro; attitude in position-holding modes (POSCTL,
  POSITION_SLOW, OFFBOARD, ORBIT, AUTO_*); velocity and position in those and ALTCTL.
  Otherwise, and when the mode is unknown, the reason is neutral: "the setpoint reacts to the
  measured motion, or an oscillation masks the response (closed loop), so the step cannot be
  separated; fly with sharp stick inputs". (Round 1 told the unstable quad, flown in ALTCTL
  where the sticks drive the attitude setpoint, that its attitude setpoint followed the
  measured velocity or position.) The curve counts as having reached 10 % only once it stays
  there `REACHED_SAMPLES` (3) samples, so a one-sample noise crossing does not end the search;
  and a curve whose final value is under `MIN_FINAL_OF_RANGE` (0.1) of its range is not judged
  by this gate (no steady response to compare with; the printed fraction is then at most 10 in
  size) and falls through to the fit. The controller suggested 0.25 as an example; at 0.25 the
  unstable quad's attitude roll (final value 0.24 of its range) would fall through and publish
  68 % overshoot and a 112 ms delay again, so 0.1, the "near zero" the minor was about.
- Task 6: the overshoot measure (`<loop>.<axis>.overshoot`) is a fraction of the gain; the
  finding value is in %. Only the rate loop has an overshoot level (30 %).

### Findings and plots

- Ruling 1: Task 8 renamed the analyzer `rate_tracking` to `loop_tracking`.
- Task 6 ruling: a step finding without a curve points at the in-air hull window, so every
  finding has a window to click; a fitted or refused curve points at the window with the most
  stick input.
- Task 1 (accepted deviation): some summary helpers live in `flight.py`, not where the task
  text put them, to avoid a circular import.
- Task 2 (accepted deviation): `_on_analysed` moved to `TasksMixin`, so the tests' patch of
  `load_ulog` reaches it.
- Ruling 3: a missing data source (topic or parameter absent) is a not-applicable entry;
  data present but inadequate (too slow, too little input, poor fit, no setpoint in flight) is
  a finding with value None and the reason. So "position loop not applicable" on the octo FIFO
  log reads as position step and tracking findings with value None and "no position setpoint
  in flight (likely not controlled in the modes flown)"; a setpoint stale throughout the
  flight is a value-None finding too.
- Task 3 ruling, built in Task 10: a plot without a time panel (lag or frequency only) leaves
  the timeline alone: `show_plot` and `fit_all` keep the range and emit nothing.
- Task 7 ruling: a motor at a limit for 5 s of the synthetic 102 s air time is 4.9 %, so it is
  `info` under the spec's "more than 5 %" rule; a 10 s test covers the warning.

### Noise and the raw gyro FIFO

- Task 10: `sensor_gyro_fifo.timestamp_sample` is the newest sample of the batch (PX4 driver
  source); the batch is unrolled backwards from it at `dt`.
- Task 10: the raw FIFO is split into unbroken runs at steps longer than 1.5 median sample
  periods, because message holes outside `log.dropouts` (39 % coverage on the octo) were
  interpolated over and moved motor-noise power into a false 20 to 100 Hz floor. Spectra use
  only runs that hold a 1 s segment; when none does the finding has value None and names the
  share of missing samples.
- Task 10: raw and filtered RMS are compared over the band both show (`raw_rms_common`, from
  the low cutoff up to the filtered rate's Nyquist); the full raw RMS is reported beside it.

### Real logs (Task 12)

Level constants: **none changed**. Every level row that the logs can test holds at the
starting points, so no constant has evidence for a change. (The inverse-response gate of fix
round 1 is a new gate, not a level.) Margins, as dB above the 15-bin
median floor (gate `PEAK_PROMINENCE_DB` 10): clean quad, highest local maxima 8.7 (roll
44 Hz), 7.4 (pitch 18 Hz), 4.9 (yaw 44 Hz); vibrating quad pitch 18 Hz at 30.2, roll 2 Hz at
9.8 (the low-frequency edge, 0.2 dB under a false warning, see Deferred); unstable quad
20.8 / 22.1 / 20.6 at 40 to 42 Hz; 286 Hz octo at most 7.8. Motors at a limit: unstable
quad 43.8 % against `LIMIT_PCT` 5, clean quad 1.2 %.

Rows that differ from Step 1, and what the tests assert instead:

- `fifo_clean_path`, "rate step fitted on roll and pitch": **refused** on every axis. The
  deconvolved roll and pitch curves pass the VAF and skill gates but swing to about -0.7 in
  their first 25 ms before rising (-1.09 and -1.82 of their final values; yaw ends near 0, 3 %
  of its range, and is refused by the fit residual, 33 %). Shifting the setpoint by -30 to +15 ms does not remove the dip, so it is
  not a time-stamp offset: in ALTCTL with little stick the rate setpoint is mostly the
  attitude controller's reaction to the measured motion, and the regression picks up that
  reverse path (closed-loop bias). First refused by the fit gate (residual 10 %, 12 %, 33 %);
  `MAX_NRMSE` stays 0.1. Since fix round 1 the inverse-response gate refuses roll and pitch
  with the reason that names the cause. The attitude steps on this log fit on roll and pitch.
- Axes changed by the inverse-response gate on the public logs, after fix round 2 (fitted
  before, refused now): vibrating quad rate roll (curve to -0.90 of its final value; it had
  published overshoot 16 +- 19 %, delay 23 +- 16 ms); unstable quad attitude roll (-0.71: its
  42 Hz oscillation keeps the curve near -0.3 for 100 ms; it had published 68 % overshoot,
  112 ms delay; neutral wording, ALTCTL); 286 Hz octo rate pitch (-0.31: the curve sits between
  -0.05 and -0.3 for about 140 ms before rising; it had published rise 101 ms, overshoot 44 %,
  delay 91 ms, a warning, the only overshoot warning on the public logs); 286 Hz octo rate
  roll (-0.25, since round 2: its first sample, +0.12, was a one-sample crossing of 10 % that
  ended the search in round 1; the curve then sits near -0.1 to -0.25 for about 80 ms before
  rising; it had published rise 117 ms, overshoot 0, delay 56 ms). Threshold not loosened.
  Refused before and now refused for this reason instead of the fit residual: clean quad rate
  roll and pitch; vibrating quad rate pitch (-2.49); unstable quad rate pitch (-2.89). Clean
  quad rate yaw and unstable quad rate roll end near 0 (3 % and 4 % of their ranges) and stay
  refused by the fit residual. Nothing else changes: every other fitted attitude axis and the
  48 Hz quad's rate yaw still fit, and no velocity or position step fitted before. The only
  rate step with numbers on the public logs is now the 48 Hz quad's yaw.
- `fifo_octo_path`, "no kept step window overlaps a dropout": the log drops data 809 times
  (511 of them over 0 ms), and no in-air span between dropouts is longer than 0.15 s, so no
  window is kept on any loop, and no 1 s spectrum segment exists for oscillation or noise. The
  tests assert the dropout reason and that the whole tuning job completes without raising.
- `fifo_octo_quiet_path`, "rate step gated by input on at least one axis": the same dropouts
  (636, longest span 0.095 s) mean the stick input is never looked at. The test asserts the
  dropout reason; the input gate on real data is tested on the 48 Hz quad's roll attitude
  (21 min, one dropout: no 3 s window moves 0.02 rad).
- `quad_log_path`, "logged too slowly on every axis" (Task 6 ruling): the spec's gate fires
  only when the fitted rise is under five samples. Roll and pitch are refused by the VAF gate
  (40 % and 32 %); yaw fits with rise 194 ms, 9 samples at 48 Hz. The test asserts each axis is
  either refused with a reason or rises over at least five samples.
- `octo_log_path`: completes; the regression values are those recorded in Tasks 6 and 8,
  except rate roll and pitch (above). Rate: roll and pitch first move the wrong way (-0.25,
  -0.31); yaw does not fit.
  Attitude (the tests assert a fit with skill at least 0.5 on roll and pitch, yaw refused by
  skill): roll 285 ms, 3.6 %, 53 ms; pitch 262 ms, 20 %, 56 ms. No oscillation peak, no
  limit reached, noise not applicable (no raw gyro).
- `fifo_octo_path` motors at a limit 17.6 % (warning, motor 5, almost all at zero): not an
  in-flight limit. From 31 s motors 2 and 5 sit at zero through the descent and touchdown, and
  the land detector reports ground contact only at 37.5 s, when the log ends, so those 6 s
  count as air time (the land-detector item under Deferred). Pinned as is.
- Every analyzer has a `reallog` test on each public log where it runs, with values and
  tolerances: tracking on all seven, step on all seven, oscillation and limits on all seven,
  noise on the five FIFO logs and the not-applicable reason on the two without FIFO.

Step 3, the comparison with Flight Review, is **left for Daniel**: Flight Review draws its
plots in the browser, out of reach of the agent that ran Task 12. Open
https://logs.px4.io/plot_app?log=bf15f2d3-34b1-43b2-883f-41e83f98993c and
https://logs.px4.io/plot_app?log=fe53b4ce-501f-4772-9b26-0740dc411402 beside the app's rate
step plots. Expect differences by design: Flight Review uses the frequency-domain Wiener
deconvolution, the app time-domain least squares; and on these two logs the app withholds
most rate numbers (above).

Step 4: `graphify update .` is skipped (Ruling 4: the project has no `graphify-out/`).

### Final fix wave (whole-branch review)

- Rulings (controller, binding):
  - A fitted step result is **withheld** when the bootstrap spread of the delay exceeds the
    delay (`MAX_DELAY_SPREAD` 1.0) or that of the rise time exceeds half the rise time
    (`MAX_RISE_SPREAD` 0.5): value None, info, no fitted measures, the curve still plotted
    without the fitted line, and the reason "the response varies too much between windows to
    give a number (delay 52 ± 76 ms)". The 48 Hz quad's yaw rate step, which published
    "delay 52 ± 76 ms, overshoot 0 ± 31 %", now reads that. The vibrating quad's attitude
    roll (rise 184 ± 8 ms, overshoot 6 ± 2 %, delay 3.0 ± 3.4 ms) is withheld too, by the
    letter of the ruling: its delay is near zero, so any spread exceeds it (see Deferred).
  - Rate tracking keeps the warning level it had before this milestone,
    max(0.15 rad/s, 25 % of the setpoint RMS), **carried over from the engine-core plan**
    (2026-11-19, Task 5, rate loop tracking); for Daniel to confirm. On the clean reference quad
    (bf15f2d3) it gives two rate-tracking warnings: pitch 0.236 rad/s and yaw 0.169 rad/s.
- Evidence windows no longer land on slivers. `split_spans` ignores dropouts shorter than
  `MIN_DROPOUT_S` (1 ms): ULog stores dropout durations in whole milliseconds, and a 0 ms one
  lost under a millisecond, at most one sample of a loop signal logged at up to 1 kHz (the raw
  FIFO finds its own holes). Callers cutting at their own gaps pass `min_s=0`. Tracking's
  `_worst_window` and `spectrum.strongest_window` look only at spans of at least
  min(window, longest span) (`loops.evidence_spans`), falling back to every span when none of
  those holds a valid sample; the worst window's last start is flush with the span's end and
  both ends are inclusive, which removes the assert on a valid sample sitting on a span end.
  Before, the unstable quad's rate roll and yaw tracking warnings pointed at 0.5 ms, pitch at
  4.2 ms, the clean quad's rate yaw at 11.9 ms, the unstable quad's attitude roll at 15.9 ms.
- A setpoint that **stops being published** is missing, not held or interpolated. PX4
  publishes `vehicle_local_position_setpoint` only while position control runs; in Stabilized
  or Acro the topic stops rather than turning NaN. `loops.setpoint_silences`: before the first
  sample, after the last, and inside every gap longer than `STALE_PERIODS` (5) median sample
  periods (0.5 s at 10 Hz, the attitude loop's `HOLD_MAX_S`). Held, a silence starts five
  periods after the last sample; interpolated, at that sample. Tracking excludes it like NaN;
  `_setpoint_gaps` cuts it, so the step's missing-setpoint reason names it ("the velocity
  setpoint is missing for N s"). One rule for every canonical loop, k = 5 rather than per-loop
  constants. On the public logs it only cuts the rate setpoint where the logger lost messages
  (they line up with the dropouts): rate tracking RMS moves by at most 1.4 % (octo quiet FIFO
  pitch 0.2201 to 0.2231 rad/s), no rate step outcome changes, and step windows start a few
  milliseconds later after a dropout. The reviewer's case (setpoint silent 20 to 60 s while
  the vehicle drifts 5 m) went from velocity north 0.45 to 2.72 m/s and position north 1.49
  to 13.99 m with refused steps ("skill 3 %"); now 0.47 m/s and 1.52 m, and every velocity
  and position step fits.
- `StepFit.std` also holds the bootstrap spread of `zeta` and `wn`; measures
  `<loop>.<axis>.damping_std` and `natural_freq_rad_s_std`.
- Oscillation and noise name the logging dropouts when they are why no 1 s spectrum segment
  fits, with the step analyzer's wording (`loops.no_room`): "no in-air span between logging
  dropouts holds a 1 s spectrum segment (the longest is 0.15 s)". Noise adds the FIFO's own
  missing share after it ("the raw gyro also misses 43 % of its samples outside the
  dropouts"); without dropouts the FIFO-hole reason stands.
- The noise detail lists `IMU_GYRO_DNF_HMC`, `IMU_GYRO_DNF_BW` and `IMU_GYRO_DNF_MIN` after
  `IMU_GYRO_DNF_EN` when the log has them (not named when absent).
- Percent in every tuning detail is whole percent with a space, "40 %", never "-0 %"
  (`loops.percent`).
- `derived.npz` stores a time vector several derived signals share identically once
  (`__time_of__`, name to the name holding the vector); files without it still read. The 228 MB
  octo log's file went from 45.8 MB to 24.1 MB.
- Helpers consolidated in `loops.py` without behaviour change: `hull`, `AXES` (topic_map's),
  `NED_AXES`, `N_MOTORS`, `motor_number`, `RATE_HINT`, `longest`; `spectrum.band_rms` replaces
  the two `_band_rms`; `spectrum.sample_rate` is gone (`loops.median_rate`). The noise band
  keeps its exact 20 Hz edge (`lo_tol=0`), see Deferred.
- App: a finding without a plot draws its signals in one panel labelled with their own unit
  ("[rad]" for derived attitude angles) or nothing, never the finding's "%"; the findings tree
  orders axes roll, pitch, yaw and north, east, down within a group, then the rest (motors,
  torque), failures first.
- Real-log pins moved: the 48 Hz quad's rate yaw step (withheld), the vibrating quad's
  attitude roll step (withheld, later published again by the floor), the clean quad's rate roll inverse fraction -1.09 to -1.08 and
  the unstable quad's attitude roll -0.71 to -0.65 (both from the setpoint silences: windows
  after a dropout start on the setpoint's first sample), octo FIFO rate tracking 0.385, 0.3269,
  0.1087 to 0.3882, 0.3300, 0.1091 and octo quiet FIFO roll and pitch 0.2452, 0.2201 to
  0.2464, 0.2231 (setpoint no longer interpolated across logging gaps), the octo FIFO logs'
  oscillation and noise reasons (dropouts), and VAF wording "40 %". New pin: the shortest
  tracking window on each FIFO log.
- Residual fix, worst-window fallback: when none of the floored evidence spans holds a valid
  sample, `tracking._worst_window` re-applies the floor (`evidence_spans`) to the spans that do
  hold one, and only then falls back to the longest span, so a sliver never beats a longer span
  with data (spans (0, 20) all NaN, (30, 39), (40, 40.004) gave a 4 ms window).
- Residual fix, delay-spread floor: the withholding rule compares the delay's spread with
  max(delay, 1 / fs) (one sample period of the measured signal), `step._too_spread(fit, fs)`;
  the rise-time rule and the reason text are unchanged. The vibrating quad's attitude roll
  (rise 184 ± 8 ms, overshoot 6 ± 2 %, delay 3.0 ± 3.4 ms at 250 Hz) is published again; no
  other public-log axis changes.

## Deferred

Found in review or on the real logs and left for later, roughly by value:

- Closed-loop identification: done for the rate loop in Stabilized and Altitude by the
  closed-loop rate plan ([design](../design/2026-11-20-tuning-closed-loop-rate.md),
  [plan and Amendments](2026-11-20-tuning-closed-loop-rate.md)): the response is separated
  through the stick as an instrumental variable, and `bf15f2d3` roll and pitch now give
  numbers. What remains: the rate loop in Position mode (POSCTL), missions (AUTO) and
  offboard flight, which still run the setpoint least squares, biased there; and the attitude
  loop in POSCTL, whose setpoint the velocity controller computes. See that plan's Deferred.
- Oscillation at the low-frequency edge: the median floor sags at bins 1 and 2 (up to 7 dB on a
  monotone spectrum); the vibrating log's roll stands 9.8 dB above the floor at 2 Hz, 0.2 dB
  under a false warning. Short bursts are diluted by the air-time-averaged PSD, and air time of
  one or two Welch segments has about a 10 % false-peak chance: needs a minimum segment count.
- Velocity holds its setpoint, which cannot be checked against PX4's smooth 10 Hz velocity
  trajectory (possible half-sample bias), hidden today because real velocity steps are refused
  by the skill gate. Tracking error interpolates the setpoint for every loop while the step
  response holds it: two setpoint models.
- The overshoot level uses the point value, not value minus spread. ("0 +- 31 %" is gone:
  that fit is now withheld by the spread ruling.)
- The 48 Hz quad's roll and pitch lost their logging-rate hint to the VAF reason, which could
  add an fs-aware hint on slow logs.
- Noise: the FIFO instance is not matched by `device_id` to the gyro the filter uses;
  `SENS_BOARD_*_OFF` trims are not applied; narrow lines between 800 Hz and Nyquist are
  counted but never named; the FIFO-hole test passes the old code's failure by only about 0.8
  points; the wording when the filtered spectrum is missing. The 20 Hz lower band edge is
  exact (`band_rms(..., lo_tol=0)`), so a bin a float rounding under 20 Hz stays out; the
  oscillation band tolerates 1e-9 Hz. Making it inclusive moves the vibrating quad's pitch raw
  RMS by 1.4 % (0.2736 to 0.2773 rad/s); kept as it was in the consolidation.
- Limits: the land detector's lag counts spool-down as motors at zero (the octo FIFO log's
  17.6 % motor warning is 6 s of descent and touchdown before ground contact); NaN torque samples count
  as allocated; the slow-log detail should name the actual Nyquist; "strongest 5 s" when the
  span is shorter; the motor-topic choice (normalised against raw outputs) is repeated in
  `oscillation.py` and `limits.py`.
- Step math: the last bootstrap block can be partial (unequal weights); 1 to 50 % failed
  refits drop silently from the spread; the rate-path skill can round to "100 %" on synthetic
  data; the n_resp < 2 reason lacks the profile hint; tests check `fit.std` only for >= 0, and
  the spread against `curves.std` is near-tautological.
- Loops and attitude: `uniform_pair` on an empty signal raises an unhelpful error; NaN
  timestamps are not filtered; a no-overlap tracking finding keeps a limit with value None; gimbal lock near +-90 degrees
  pitch is undocumented; the quaternion maths runs six times per analysis; the missing-setpoint
  time is summed across spans and its below-threshold wording is not asserted.
- App tests: adding a signal to a lag-only plot does not assert the emitted range; the findings
  tree has no tests for the loose path (ids under three parts), a failing group row, a click on
  a group row, or a later job's failure outranking a tuning warning.
- Whitespace and blank-line nits from Tasks 1 and 2.
- High-rate scaling of the step deconvolution: at 2 kHz over 15 min it takes 9.4 s per axis
  and about 300 MB more memory, growing as 200 x n_resp^2 x 8 bytes (the bootstrap blocks'
  normal equations, n_resp = response_s x fs). Decimating to a few hundred Hz before the
  rate loop's deconvolution, or fewer blocks, would bound it.

Resolved or moot:

- Task 8, "bf15 rate roll skill 0.561 near the gate": moot. That curve is refused upstream of
  any fit by the inverse-response gate (-1.09), whatever its skill.
