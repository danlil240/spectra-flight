# Engine core and app shell: implementation plan

Spec: `docs/design/design.md` (binding authority; sections Architecture, The five jobs,
Vehicle types, How Spectra is used, Left to the builder). `docs/design/physics-model.md` is
not needed for this plan.

Goal: the first two build steps of the design's order of work.

- Engine core: reader, topic map, vehicle type detection, flight segmentation, results file,
  command line, flight summary, plus a first rate-loop tracking measure so the app has
  tuning evidence to show.
- App shell: open a log, see findings, click one and get its plots at the right time window;
  timeline and signal browser.

Out of scope here: check files (YAML), drag, the vehicle model, crash investigation,
fixed-wing and VTOL analyzers, HTML report.

## Global Constraints

- Package `spectra_flight`, src layout (`src/spectra_flight/`), Python 3.10+. Engine
  dependencies: numpy, scipy, pyulog, pyyaml only. App adds PySide6 and Spectra.
- The engine never imports the app (`spectra_flight.app`), PySide6 or Spectra. The app shows
  only what the engine produced: every verdict and number on screen comes from the results
  file; the app computes none.
- Time base: seconds from the start of the log (`ulog.start_timestamp`), float64, converted
  once in the reader from microsecond timestamps. Signals keep their native sample times;
  analyzers resample only where they compare two signals.
- Every finding points at the signals and the time window it came from (window may be null
  only for whole-log facts such as firmware version).
- An analyzer that does not apply to the vehicle class, or lacks a topic it needs, is
  reported as not applicable with a reason. Never as a pass, never as a crash.
- Nothing leaves the machine: no network calls anywhere in the package.
- Only public PX4 topics, PX4 1.14 and later. Topic and field names go through
  `engine/topic_map.py`; analyzers use canonical names, not raw topic strings.
- Units are SI and stated on every measured value (rad/s, m, m/s, V, s, Hz, %).
- Every analyzer has unit tests on synthetic signals with a known answer, plus one
  regression test per public log (marked `reallog`, skipped when the log is absent).
  No `.ulg` file is committed.
- OS-neutral code: `pathlib`, no shell-outs in the engine. Development machine is Windows 11;
  Linux is the first supported platform.
- Style: ruff clean (`ruff check src tests`), type hints on public functions, dataclasses
  for data, no classes where a function does. No new dependencies without a plan change.
- Run tools through the project venv: `.venv/Scripts/python.exe -m pytest`,
  `.venv/Scripts/python.exe -m ruff check src tests`.
- Commit only files this task names (plus their tests). Never `git add -A`; the folder holds
  untracked files that are not part of the project.

## Shared facts

- Public test logs (not committed): `spike/logs/47d788e6-2ce2-44d3-a9ff-fc62a00c3a3f.ulg`
  (60 MB, 21 min quadrotor, default logging profile) and
  `spike/logs/34d336ff-3d61-4b6f-a03f-a285c1ffca82.ulg` (228 MB, 30 min octorotor, high-rate
  profile). `tests/conftest.py` (Task 2) exposes them as fixtures `quad_log_path` and
  `octo_log_path` that skip when the file is missing. Directory override:
  env `SPECTRA_FLIGHT_TEST_LOGS`. Inspect these logs with pyulog to confirm real field names
  before relying on memory of PX4 message definitions.
- `spike/spike_roll_rate.py` is the working reference for pyulog loading and for embedding
  Spectra in PySide6 (linked axes, jump to a window, shaded window stand-in).
- Spectra is used from a source checkout: `SPECTRA_ROOT` (default `../Spectra` relative to
  the repository root), Python package at `<root>/python`, embed library at
  `<root>/build-win/spectra_embed.dll` (Windows) passed through env `SPECTRA_EMBED_LIB`.
  Spectra is read-only for this plan: do not edit that checkout.

## File structure

```
src/spectra_flight/
  __init__.py            __version__
  cli.py                 Task 6
  engine/
    __init__.py
    signals.py           Task 1   Signal, LogMessage, FlightLog
    results.py           Task 1   Finding, PlotSpec, Results, JSON + npz I/O
    topic_map.py         Task 2   canonical name -> (topic, field) candidates
    reader.py            Task 2   load_ulog, list_logged_topics
    vehicle.py           Task 3   detect_vehicle
    segments.py          Task 3   segment_flight
    analyzers/
      __init__.py        Task 4   registry
      base.py            Task 4   Analyzer, AnalysisContext, AnalyzerOutput
      summary.py         Task 4   flight summary job
      rate_tracking.py   Task 5   tuning job, rate loop tracking
    pipeline.py          Task 6   analyze()
  app/
    __init__.py
    __main__.py          Task 8
    spectra_loader.py    Task 7
    plot_panel.py        Task 7
    worker.py            Task 8
    findings_panel.py    Task 8
    main_window.py       Task 8 (Task 9 adds docks)
    timeline.py          Task 9
    signal_browser.py    Task 9
tests/
  conftest.py            Task 2
  synth.py               Task 2   synthetic FlightLog builders
  engine/test_*.py
  app/test_*.py
```

## Task 1: Core data types and the results file

Files: `src/spectra_flight/__init__.py`, `src/spectra_flight/engine/__init__.py`,
`src/spectra_flight/engine/signals.py`, `src/spectra_flight/engine/results.py`,
`tests/engine/test_signals.py`, `tests/engine/test_results.py`.

First, install the package in editable mode: `.venv/Scripts/python.exe -m pip install -e ".[app,dev]"`.

`signals.py`

```python
@dataclass(frozen=True)
class Signal:
    name: str            # signal reference, see "Signal references"
    t: np.ndarray        # seconds from log start, float64, strictly increasing
    y: np.ndarray        # same length as t
    unit: str = ""

    def window(self, t0: float, t1: float) -> "Signal": ...   # samples with t0 <= t <= t1
    def at(self, t: np.ndarray) -> np.ndarray: ...            # linear interpolation, NaN outside the signal's span

@dataclass(frozen=True)
class LogMessage:
    t: float
    level: str           # "emergency","alert","critical","error","warning","notice","info","debug"
    text: str

@dataclass
class FlightLog:
    path: Path | None
    duration_s: float
    start_time_utc: str | None                    # ISO 8601 from GPS time if the log has it
    topics: dict[tuple[str, int], dict[str, np.ndarray]]   # (topic, multi_id) -> field -> array; includes "timestamp" in seconds from log start
    logged_topics: list[tuple[str, int]]          # every topic the log contains, loaded or not
    params: dict[str, float]                      # initial parameter values
    default_params: dict[str, float]              # firmware defaults when the log carries them, else {}
    changed_params: list[tuple[float, str, float]]  # (t, name, new value) changed during the log
    messages: list[LogMessage]
    info: dict[str, str]                          # ULog info messages (ver_sw, sys_name, ver_hw, ...)
    dropouts: list[tuple[float, float]]           # (t, duration_s)

    def has(self, topic: str, multi_id: int = 0) -> bool: ...          # loaded and non-empty
    def fields(self, topic: str, multi_id: int = 0) -> list[str]: ...
    def signal(self, ref: str) -> Signal: ...     # KeyError with the ref in the message when absent
```

Signal references are strings and are the only way signals are named in the results file:
`"<topic>.<field>"` for instance 0, `"<topic>#<multi_id>.<field>"` for other instances
(example `"vehicle_angular_velocity.xyz[0]"`, `"battery_status#1.voltage_v"`), and
`"derived:<name>"` for signals an analyzer computed. `FlightLog.signal` resolves the first
two forms. Put parsing in one function `parse_ref(ref) -> (kind, topic, multi_id, field)`.

`results.py` — the results file is the contract between engine and every front end.

```python
SCHEMA_VERSION = 1
LEVELS = ("fail", "warning", "info", "pass")      # display order: failures first
JOBS = ("summary", "tuning", "crash", "commands", "drag")

@dataclass
class Finding:
    id: str                       # stable, unique within a file, e.g. "tuning.rate.roll.tracking"
    job: str                      # one of JOBS
    level: str                    # one of LEVELS
    title: str
    detail: str = ""              # one plain sentence reading the measurement
    value: float | None = None
    unit: str = ""
    limit: float | None = None
    limit_kind: str | None = None # "max" | "min" | None
    window: tuple[float, float] | None = None
    signals: list[str] = field(default_factory=list)   # signal references
    plot: str | None = None       # id of a PlotSpec

@dataclass
class PlotPanel:
    ylabel: str
    signals: list[str]            # signal references
    labels: list[str] = field(default_factory=list)    # same length as signals, or empty

@dataclass
class PlotSpec:
    id: str
    job: str
    title: str
    panels: list[PlotPanel]       # stacked, sharing the time axis
    window: tuple[float, float] | None = None

@dataclass
class Segment:
    kind: str                     # "armed" | "in_air" | "mode" | "abnormal_end"
    name: str                     # mode name for kind "mode", else same as kind
    t0: float
    t1: float

@dataclass
class Results:
    log: dict                     # {"path", "duration_s", "start_time_utc"}
    vehicle: dict                 # VehicleInfo as a dict (Task 3)
    segments: list[Segment]
    findings: list[Finding]
    plots: list[PlotSpec]
    measures: dict[str, float]    # the measure catalogue values, e.g. "rate.roll.tracking_error_rms"
    summary: dict[str, dict]      # key -> {"label","value","unit"}; value is number or string
    not_applicable: list[dict]    # {"analyzer","reason"}
    events: list[dict] = field(default_factory=list)   # {"t","kind","text"} for the timeline
    derived_file: str | None = None                     # file name beside the JSON
    schema_version: int = SCHEMA_VERSION
    engine_version: str = ""

    def worst_level(self) -> str: ...   # "pass" when there are no findings
```

Functions:

- `write_results(results, json_path, derived: dict[str, Signal] | None = None) -> None`:
  writes UTF-8 JSON (indent 2, NaN and infinity written as null) and, when `derived` is
  non-empty, `<json stem>.derived.npz` beside it (`np.savez_compressed`; for each derived
  name two arrays `"<name>/t"` and `"<name>/y"`, units in a `"__units__"` JSON string array)
  and sets `derived_file`. Result path convention: `<log stem>.results.json`.
- `read_results(json_path) -> Results`: raises `ValueError` naming both versions when
  `schema_version` is newer than `SCHEMA_VERSION`. Validates `job` and `level` values.
- `read_derived(json_path) -> dict[str, Signal]`: `{}` when there is no derived file;
  names come back as `"derived:<name>"` signal references in `Signal.name`.

Tests: round trip of a `Results` with every field populated (equality after read); NaN to
null; newer schema rejected; invalid level rejected; derived round trip preserves arrays
exactly and units; `Signal.window`, `Signal.at` (inside, outside, unsorted query), `parse_ref`
on all three forms and on malformed input; `FlightLog.signal` on instance 0 and instance 1.

## Task 2: Reader, topic map and synthetic test logs

Files: `src/spectra_flight/engine/reader.py`, `src/spectra_flight/engine/topic_map.py`,
`tests/conftest.py`, `tests/synth.py`, `tests/engine/test_reader.py`,
`tests/engine/test_topic_map.py`.

`reader.py`

- `load_ulog(path, topics: Iterable[str] | None = None) -> FlightLog`. `topics=None` loads
  every topic; otherwise only the named topics (all instances). Uses pyulog. Converts every
  `timestamp` (and any `timestamp_sample` field) to seconds from `start_timestamp`. Fills
  every `FlightLog` field: params from `initial_parameters`, defaults from pyulog's default
  parameter support when present, `changed_parameters`, logged text messages with level
  names, `msg_info_dict` values as strings, dropouts, `duration_s` from last minus start
  timestamp, `start_time_utc` from pyulog's GPS/UTC information when available else None.
- `logged_topics` must list every topic in the file even when `topics` filters the load.
  If pyulog cannot give that without loading everything, do one cheap extra pass or read
  the subscription messages yourself; document which in a comment. Measure on the 228 MB
  log and report the load times (all topics, and a five-topic subset) in your report.
- `ensure_topics(log, topics) -> None`: loads any of `topics` not yet in `log.topics` from
  `log.path` in one pass and merges them. No-op when all are present.
- Errors: a missing file raises `FileNotFoundError`; a file pyulog cannot parse raises
  `ValueError` with the path and the original message. A truncated log (common after a
  crash) must still load whatever pyulog recovered.

`topic_map.py` — one table from canonical signal names to candidate `(topic, field)` pairs,
tried in order, so PX4 renames are handled in one place.

- `CANONICAL: dict[str, list[str]]` mapping canonical name to candidate signal references.
  Minimum set (confirm each field against the real logs):
  `rate.{roll,pitch,yaw}.measured` (vehicle_angular_velocity xyz), `rate.{roll,pitch,yaw}.setpoint`
  (vehicle_rates_setpoint), `attitude.q{0..3}`, `attitude_setpoint.q{0..3}` (q_d),
  `position.{x,y,z}`, `velocity.{x,y,z}` (vehicle_local_position, NED),
  `position.{xy,z}_valid`, `position.dist_bottom`, `battery.voltage`, `battery.current`,
  `battery.remaining`, `battery.discharged_mah`, `motors.output{0..11}` (actuator_motors
  control[i], with actuator_outputs output[i] as a fallback candidate),
  `status.nav_state`, `status.arming_state`, `status.vehicle_type`, `status.is_vtol`,
  `status.failsafe`, `land.landed`, `imu.accel_clipping{0..2}` and vibration metrics from
  vehicle_imu_status, `gps.fix_type`, `gps.satellites`, `gps.eph`, `rc.signal_lost` or the
  equivalent in the logs, `estimator.reset counters` available in vehicle_local_position /
  vehicle_attitude (`*_reset_counter`).
- `resolve(log, canonical) -> str | None`: first candidate reference present in the log.
- `get(log, canonical) -> Signal | None`: resolved `Signal`, None when absent.
- `topics_for(canonicals) -> set[str]`: every topic any candidate names, for filtered loads.
- `NAV_STATES: dict[int, str]` for PX4 1.14+ `vehicle_status.nav_state` (MANUAL, ALTCTL,
  POSCTL, AUTO_MISSION, AUTO_LOITER, AUTO_RTL, ACRO, OFFBOARD, STAB, AUTO_TAKEOFF,
  AUTO_LAND, ...; take the numbers from PX4's `VehicleStatus.msg`, and name unknown values
  `"NAV_<n>"`).

`tests/synth.py` — builders that return an in-memory `FlightLog` with known answers, used by
every later task. No ULog file is written.

- `quad_hover_log(duration_s=120.0, rate_hz=250.0, seed=1, **overrides) -> FlightLog`:
  a quadrotor that arms at 5 s, takes off at 8 s, flies POSCTL then AUTO_MISSION (switch at
  60 s), lands at 110 s and disarms at 112 s. Contains every topic the canonical minimum
  set names, with physically plausible values: rate setpoints made of steps, measured rate
  equal to the setpoint through a second-order response (natural frequency 40 rad/s,
  damping 0.6) delayed by a known `rate_delay_s=0.020` plus small noise; battery sagging
  from 16.4 V to 14.9 V; four motor outputs around 0.5; local position consistent with
  velocity; `vehicle_status`, `vehicle_land_detected`; params including `SYS_AUTOSTART`,
  `MAV_TYPE`, `CA_ROTOR_COUNT=4`, `CA_ROTOR{i}_PX/PY`; info `ver_sw_release`/`sys_name`.
  Overrides let a test change one thing (for example `rate_delay_s`, `end_in_air=True`,
  `vehicle_type`).
- Keep generators vectorised (no per-sample Python loops over long arrays; use
  `scipy.signal.lfilter` for the second-order response).

`tests/conftest.py`: fixtures `quad_log_path`, `octo_log_path` (skip when missing), marker
registration is already in `pyproject.toml`; a session-scoped `quad_log` fixture that loads
the 60 MB log once with the topics the canonical set needs.

Tests: unit tests for `topic_map` on the synthetic log (resolve, fallback candidate order,
missing canonical, `topics_for`); synth self-checks (strictly increasing time, declared
events at the declared times); `reallog` tests on both public logs: loads, duration within
1 s of the known flight length (quad about 21 min, octo about 30 min; record exact values
in the test), time starts near 0, every canonical name in the minimum set resolves on at
least one of the two logs (list in your report any that resolve on neither), filtered load
gives the same arrays as a full load for one topic, `logged_topics` is the same for filtered
and full loads, missing file and garbage file raise the stated errors.

## Task 3: Vehicle detection and flight segmentation

Files: `src/spectra_flight/engine/vehicle.py`, `src/spectra_flight/engine/segments.py`,
`tests/engine/test_vehicle.py`, `tests/engine/test_segments.py`.

`vehicle.py`

```python
VEHICLE_CLASSES = ("multicopter", "fixed_wing", "vtol", "helicopter", "rover", "boat", "underwater", "airship", "unknown")

@dataclass
class VehicleInfo:
    vehicle_class: str
    is_vtol: bool
    airframe_id: int | None            # SYS_AUTOSTART
    rotor_count: int | None            # CA_ROTOR_COUNT
    rotor_positions_m: list[tuple[float, float, float]]   # CA_ROTOR{i}_PX/PY/PZ, body frame
    firmware: str                      # e.g. "v1.14.3"
    hardware: str
    sys_name: str
    source: str                        # which evidence decided the class, e.g. "vehicle_status.vehicle_type"

def detect_vehicle(log: FlightLog) -> VehicleInfo: ...
REQUIRED_TOPICS: set[str]
```

Evidence order, per the design's Vehicle types section: `vehicle_status.is_vtol` and
`vehicle_type` (most common value while armed), then `CA_AIRFRAME` / `MAV_TYPE` params, then
`"unknown"`. Firmware below 1.14 is still analysed; the pipeline adds a warning (Task 6).

`segments.py`

```python
@dataclass
class FlightSegments:
    armed: list[Segment]
    in_air: list[Segment]
    modes: list[Segment]               # kind "mode", name from NAV_STATES, covering armed time
    takeoff_t: float | None
    landing_t: float | None
    abnormal_end: Segment | None       # the last seconds before an abnormal end
    def all(self) -> list[Segment]: ...           # flat, sorted by t0
    def in_mode(self, name: str) -> list[Segment]: ...

def segment_flight(log: FlightLog) -> FlightSegments: ...
REQUIRED_TOPICS: set[str]
ABNORMAL_END_WINDOW_S = 10.0
```

- Armed from `vehicle_status.arming_state`; in air from `vehicle_land_detected.landed`
  (falling back to armed when the topic is absent); modes from `nav_state` changes, clipped
  to armed spans. Segments shorter than 0.2 s are merged into the previous one.
- Abnormal end: the log ends while armed and in the air (within 1 s of the last sample), or
  `vehicle_status.failsafe` is set while in the air, or an attitude failure flag is raised
  (`failsafe_flags.attitude_failure` / the field the real logs carry; skip quietly when
  absent). `abnormal_end` spans `ABNORMAL_END_WINDOW_S` before that moment (clipped to 0)
  and is named by cause: `"log_ends_in_air"`, `"failsafe"`, `"attitude_failure"`.
- A log with no arming at all returns empty lists and None fields, not an exception.

Tests: synthetic log gives armed 5 to 112 s, in air 8 to 110 s, modes POSCTL then
AUTO_MISSION with the switch at 60 s (tolerance one sample period); `end_in_air=True` yields
`abnormal_end` named `log_ends_in_air` with the 10 s window; never-armed log; mode flicker
shorter than 0.2 s merged; vehicle detection on synthetic quad, on overrides for fixed-wing
and VTOL, and with status topic missing (falls back to params); `reallog`: quad log detects
`multicopter` with 4 rotors, octo log `multicopter` with 8 (if the logs' params lack
`CA_ROTOR_COUNT`, report what they carry and assert on that instead), each has at least one
armed and one in-air segment and takeoff before landing.

## Task 4: Analyzer framework and the flight summary job

Files: `src/spectra_flight/engine/analyzers/__init__.py`,
`src/spectra_flight/engine/analyzers/base.py`,
`src/spectra_flight/engine/analyzers/summary.py`, `tests/engine/test_analyzer_base.py`,
`tests/engine/test_summary.py`.

`base.py`

```python
@dataclass
class AnalysisContext:
    log: FlightLog
    vehicle: VehicleInfo
    segments: FlightSegments

@dataclass
class AnalyzerOutput:
    findings: list[Finding] = field(default_factory=list)
    plots: list[PlotSpec] = field(default_factory=list)
    measures: dict[str, float] = field(default_factory=dict)
    summary: dict[str, dict] = field(default_factory=dict)
    events: list[dict] = field(default_factory=list)
    derived: dict[str, Signal] = field(default_factory=dict)   # key is the name after "derived:"

class NotApplicable(Exception):
    """Raised by an analyzer that cannot run on this log; the message is the reason."""

@dataclass(frozen=True)
class Analyzer:
    name: str
    job: str
    vehicle_classes: tuple[str, ...]          # ("*",) for all
    canonicals: tuple[str, ...]               # canonical signals it may read (drives filtered loading)
    run: Callable[[AnalysisContext], AnalyzerOutput]

def run_analyzers(ctx, analyzers) -> tuple[AnalyzerOutput, list[dict]]: ...
```

`run_analyzers` runs each analyzer whose `vehicle_classes` matches, merges outputs, and
returns the not-applicable list (`{"analyzer", "reason"}`) for class mismatches and
`NotApplicable`. Any other exception inside an analyzer becomes a `warning` finding
(`id "engine.<name>.error"`, job of that analyzer, title "Analyzer <name> failed", detail =
exception type and message) so one broken analyzer never loses the rest. Duplicate finding
ids, plot ids or measure names across analyzers raise `ValueError` (a programming error).

`analyzers/__init__.py`: `ALL: list[Analyzer]` built from explicit imports (no plugin
discovery), and `required_topics(analyzers) -> set[str]`.

`summary.py` — the design's Flight summary job, analyzer name `"summary"`, all vehicle
classes. Produces:

- `summary` entries (label, value, unit): vehicle class, firmware, hardware, airframe id,
  duration, flight time (in air), distance flown (integrated horizontal speed in air),
  max horizontal speed, max altitude above takeoff, max tilt (from the attitude
  quaternion), battery used (mAh and percent), minimum battery voltage under load.
- Findings, each with level, measured value, limit, window and signals:
  - vibration level (from `vehicle_imu_status`; warning above 30 m/s², fail above 60 as
    PX4's guidance for the accel vibration metric; confirm the field and its unit),
  - accelerometer clipping (count during flight; warning when > 0, with the window around
    the first clip),
  - estimator resets (position and attitude reset counter increments while in the air),
  - GPS quality (worst fix type, minimum satellites, worst eph while in the air),
  - RC and data-link loss (from the fields the logs carry),
  - dropped log samples (count and total duration from `log.dropouts`; warning when total
    exceeds 0.5 s),
  - minimum battery voltage (info, window ±5 s around the minimum),
  - parameters changed from default (info, count in value, names in detail, capped at 20
    names then "and N more"; only when the log carries defaults),
  - an `info` finding per abnormal end segment with its window.
  Each health topic that is missing produces no finding and one not-applicable style note
  inside the summary detail, not an exception.
- Thresholds are module-level named constants with a comment giving the source.
- `events` for the timeline: arming, takeoff, landing, disarm, each mode change, each
  logged message of level warning or worse (`kind` = "event" | "mode" | "message").
- One `PlotSpec` `"summary.overview"`: panels altitude, horizontal speed, battery voltage;
  window = first takeoff to last landing. Health findings reference their own small
  `PlotSpec` showing the signal they measured.
- Measures: `summary.flight_time_s`, `summary.distance_m`, `summary.max_speed_m_s`,
  `summary.max_altitude_m`, `summary.max_tilt_deg`, `summary.battery_min_v`,
  `summary.vibration_max_m_s2`, `summary.accel_clip_count`, `summary.dropout_total_s`.

"Parameters changed since the previous log of the same vehicle" is not in this task.

Tests: framework (class filtering, NotApplicable, exception isolation, duplicate id);
summary on the synthetic log with known answers (flight time 102 s, min voltage 14.9 V,
distance and max speed from the synthetic trajectory within 2%, max tilt, zero clipping
gives no warning; an override injecting clipping at a known time gives a warning whose
window contains that time; injected dropouts; missing `vehicle_imu_status` does not raise);
`reallog` regression on both logs asserting the measured values stay within a tolerance of
the values you record at implementation time.

## Task 5: Rate loop tracking (tuning job, first cut)

Files: `src/spectra_flight/engine/analyzers/rate_tracking.py`,
`src/spectra_flight/engine/analyzers/__init__.py` (register),
`tests/engine/test_rate_tracking.py`.

Analyzer `"rate_tracking"`, job `tuning`, vehicle classes `("multicopter",)`. Per axis
(roll, pitch, yaw), over in-air time only:

- Tracking error: setpoint interpolated onto the measured-rate sample times minus measured
  rate. Saved as derived signal `rate.<axis>.error` (rad/s).
- Measures `rate.<axis>.tracking_error_rms` (rad/s) and `rate.<axis>.delay_s`: delay from
  setpoint to response as the lag maximising the cross-correlation of the two signals
  resampled to a uniform grid at the measured rate's median sample rate, searched over 0 to
  0.3 s, refined by parabolic interpolation of the peak. When the setpoint has too little
  excitation (standard deviation below 0.05 rad/s in air) the delay is not reported and the
  finding says so; never report a number from noise.
- One finding per axis `tuning.rate.<axis>.tracking`: title "Roll rate tracking", value =
  RMS error, detail such as "Roll rate follows its setpoint with 0.08 rad/s RMS error and
  24 ms delay". Level: `info` by default; `warning` when RMS error exceeds
  `max(0.15 rad/s, 25% of setpoint RMS)`. The window is the 10 s span with the largest RMS
  error (sliding, 1 s step), so clicking the finding lands on the worst tracking.
- One `PlotSpec` per axis `tuning.rate.<axis>`: top panel setpoint and measured, bottom
  panel `derived:rate.<axis>.error`; window = the finding's window.
- Raises `NotApplicable` naming the missing canonical when setpoint or measured rate is
  absent, or when there is no in-air time.

Step response, oscillation, saturation and noise spectra come in the tuning milestone, not
here.

Tests on the synthetic log: recovered delay within 3 ms of an injected 20 ms and of a
second value (50 ms); RMS error within 5% of the value computed directly from the generator's
arrays; an override adding a 14 Hz oscillation between 30 and 40 s puts the worst window on
it and raises the level to warning; flat setpoint gives no delay number; missing setpoint
topic raises NotApplicable; `reallog` regression on both logs.

## Task 6: Pipeline and command line

Files: `src/spectra_flight/engine/pipeline.py`, `src/spectra_flight/cli.py`,
`tests/engine/test_pipeline.py`, `tests/test_cli.py`.

- `analyze_log(log: FlightLog, analyzers=ALL) -> tuple[Results, dict[str, Signal]]`: detect
  vehicle, segment, run analyzers, assemble `Results` (segments flattened, events sorted by
  time, findings sorted by job order then level order then id). Adds a `warning` finding
  `engine.firmware.unsupported` when the firmware version parses and is below 1.14, and an
  `info` finding `engine.vehicle.unknown` when the class is unknown.
- `analyze(path, out_dir: Path | None = None, analyzers=ALL, progress: Callable[[str, float], None] | None = None) -> Path`:
  loads only `required_topics(analyzers)` plus the vehicle and segment modules' topics,
  runs `analyze_log`, writes `<out_dir or log folder>/<log stem>.results.json` and the
  derived file, returns the JSON path. `progress(stage, fraction)` is called at
  "load", "segment", each analyzer, "write".
- `cli.py`, entry point `spectra-flight` (and `python -m spectra_flight.cli`):
  - `spectra-flight analyze LOG [--out DIR] [--quiet] [--progress-json]`.
  - Prints a plain table of findings grouped by job (level, title, value with unit, limit,
    window) and the summary block; `--quiet` prints only the results path.
    `--progress-json` prints one JSON object per line on stdout for each progress call
    (`{"stage","fraction"}`) and a final `{"done": "<results path>"}`; nothing else on
    stdout in that mode (the app's worker reads it).
  - Exit codes: 0 no failing finding, 1 at least one finding of level `fail`, 2 usage or
    input error (missing file, unreadable log) with the message on stderr.
  - `spectra-flight --version`.
  - argparse only; output must be plain ASCII-safe on a Windows console.

Tests: `analyze_log` on the synthetic log (schema fields, ordering, firmware warning with an
old version override, analyzer subset); CLI through `main(argv)` with `capsys` using a
monkeypatched loader that returns the synthetic log (exit 0; exit 1 when a stub analyzer
emits a fail; exit 2 on a missing file; `--progress-json` lines all parse and end with
done); `reallog`: end to end on the quad log writes both files, `read_results` and
`read_derived` load them, every signal reference in every finding and plot resolves through
`FlightLog.signal` or the derived file.

## Task 7: Spectra loader and the linked plot panel

Files: `src/spectra_flight/app/__init__.py`, `src/spectra_flight/app/spectra_loader.py`,
`src/spectra_flight/app/plot_panel.py`, `tests/app/__init__.py`, `tests/app/conftest.py`,
`tests/app/test_plot_panel.py`.

Read `spike/spike_roll_rate.py` first; it is the proven approach.

`spectra_loader.py`: `load_spectra() -> module` returning
`spectra.backends.backend_qtagg`. Uses an importable `spectra` when its embed library is
found; otherwise `SPECTRA_ROOT` (default `<repo>/../Spectra`), adding `<root>/python` to
`sys.path` and setting `SPECTRA_EMBED_LIB` (Windows `build-win/spectra_embed.dll`; Linux
`build/libspectra_embed.so`) and `QT_API=pyside6` when unset. Raises
`SpectraNotFound(RuntimeError)` whose message lists every place it looked and how to set
`SPECTRA_ROOT`. Import of Spectra happens only inside this function.

`plot_panel.py`

```python
class PlotView(QWidget):
    time_range_changed = Signal(float, float)

    def __init__(self, resolve: Callable[[str], engine.signals.Signal], parent=None): ...
    def show_plot(self, spec: PlotSpec, highlight: tuple[float, float] | None = None) -> None
    def add_signal(self, ref: str) -> None            # append to the last panel, or a new panel when empty
    def set_time_range(self, t0: float, t1: float) -> None
    def time_range(self) -> tuple[float, float]
    def fit_all(self) -> None                         # whole log
    def clear(self) -> None
```

- (The widget is `PlotView`; `PlotPanel` is the results dataclass.) One Spectra canvas per `PlotSpec` panel, stacked, time axes linked both ways (the
  view-changed callback with a re-entrancy guard, as in the spike). `show_plot` replaces
  the canvases, sets y limits from the data in each panel with 5% padding, shades
  `highlight` and zooms to `spec.window` padded by 25% (whole signal span when None).
- Shaded window: Spectra has no span primitive yet. Keep the translucent-bar stand-in in
  one private function `_shade(axes, t0, t1, y_lo, y_hi)` with a comment pointing at the
  Spectra follow-up, so it is replaced in one place later.
- A signal reference that `resolve` cannot find shows a one-line notice in that panel's
  place ("signal not in this log: <ref>") instead of raising.
- Labels: last panel shows "time since log start (s)"; each panel its `ylabel` and a legend
  when it has more than one series.
- Canvases are closed and deleted when replaced; no surface leak across 50 `show_plot` calls.

`tests/app/conftest.py`: session fixture that calls `load_spectra()` and skips the module's
tests (marker `gui`) when it raises `SpectraNotFound`; sets `QT_QPA_PLATFORM=offscreen`
unless already set, if the embed surface renders correctly offscreen on this machine (check
and report; otherwise use the default platform).

Tests (pytest-qt): three-panel spec builds three canvases; `set_time_range` reaches every
canvas (drive one canvas with the surface scroll calls used in the spike's link test and
assert the others report the same range); `show_plot` with a window lands on the padded
window; unknown reference shows the notice; 50 consecutive `show_plot` calls leave exactly
the current canvases alive; `time_range_changed` emitted once per programmatic change, not
recursively.

## Task 8: Main window, findings list and the analysis worker

Files: `src/spectra_flight/app/worker.py`, `src/spectra_flight/app/findings_panel.py`,
`src/spectra_flight/app/main_window.py`, `src/spectra_flight/app/__main__.py`,
`tests/app/test_findings_panel.py`, `tests/app/test_worker.py`,
`tests/app/test_main_window.py`.

- `worker.py`: `AnalysisWorker(QObject)` runs the engine in a separate process with
  `QProcess`: `sys.executable -m spectra_flight.cli analyze LOG --out DIR --progress-json`.
  Signals `progress(str, float)`, `finished(Path)`, `failed(str)` (stderr text and exit
  code; exit code 1 is not a failure, it means a failing finding). `cancel()` kills the
  process. Results go to a per-user cache directory
  (`QStandardPaths.CacheLocation/results/<log stem>-<size>-<mtime_ns>/`), never beside the
  log, so read-only log folders work; when that directory already holds a results file of
  the current schema and engine version, `finished` is emitted without running.
- `findings_panel.py`: `FindingsPanel(QWidget)` with a `QTreeView` over the results:
  top-level rows are jobs in `JOBS` order (only jobs that have findings, each showing its
  worst level), children are findings sorted failures first. Columns: title, value with
  unit, limit. Level shown by a small colored marker plus the level word (not color
  alone). Signal `finding_selected(Finding)`. A "Not applicable" group at the bottom lists
  `not_applicable` entries with their reasons. A summary block above the tree shows the
  `summary` entries as a two-column form.
- `main_window.py`: `MainWindow(QMainWindow)`: findings panel left, `PlotView` center, a
  status bar with progress. File > Open (Ctrl+O) and drag and drop of a `.ulg`; opening
  starts the worker, shows progress, then loads results (`read_results`, `read_derived`)
  and the log's plotted topics lazily: the resolver given to `PlotView` resolves
  `derived:` references from the derived file and others through `reader.ensure_topics` on
  a `FlightLog` loaded with no topic data at first. Selecting a finding shows its `PlotSpec`
  with the finding's window highlighted and zoomed; a finding without a plot shows its
  signals in one panel. A failed analysis shows the error text in the center, and the
  window stays usable. "Whole flight" action (Home key) calls `fit_all`.
  Loading a topic for plotting must not freeze the window for long logs: do the
  `ensure_topics` call in a `QThread`/`QThreadPool` task and show a busy cursor.
- `__main__.py`: `main(argv=None) -> int`; `spectra-flight-app [LOG]` opens the log when
  given. When Spectra is not found, a message box shows the `SpectraNotFound` text and the
  app exits with code 3.
- Look: plain engineering look with few colors, system palette, no custom stylesheet beyond
  the level markers.

Tests (pytest-qt, synthetic `Results` objects; no real engine run except one): findings
ordering and grouping; selection emits the right `Finding`; not-applicable group; worker
against the real CLI on the quad log (`reallog`) emits progress then finished and the cache
is reused on the second run; worker with a missing file emits `failed`; main window fed a
prepared results file selects the first failing finding and the plot panel shows its window.

## Task 9: Timeline, signal browser and hand-off to spectra-px4

Files: `src/spectra_flight/app/timeline.py`, `src/spectra_flight/app/signal_browser.py`,
`src/spectra_flight/app/main_window.py` (add the docks and wiring),
`tests/app/test_timeline.py`, `tests/app/test_signal_browser.py`.

- `timeline.py`: `TimelineWidget(QWidget)`, bottom dock. Custom-painted strip over the whole
  log: a band of mode segments (labelled when wide enough, colors from a fixed small
  palette keyed by mode name), a band for armed and in-air spans, tick marks for events and
  logged messages (warning or worse drawn stronger), the abnormal-end window shaded, and a
  bracket showing the plot panel's current time range. Below the strip, a table of events
  and messages (time, kind, text). Clicking the strip or a table row emits
  `time_selected(float)`; dragging on the strip emits `range_selected(float, float)`.
  `set_results(results)`, `set_view_range(t0, t1)`. Main window wiring: a click centres the
  plots on that time keeping the current span; a drag sets the range; plot panel range
  changes move the bracket.
- `signal_browser.py`: `SignalBrowser(QWidget)`, right dock. Tree of `log.logged_topics`
  (topic, instance) with fields as children, loaded lazily on expand through
  `ensure_topics`; a filter line edit matching topic or field substrings. Double click or
  Enter on a field emits `signal_activated(ref)`; the main window calls
  `PlotView.add_signal`. Non-numeric and padding fields (`_padding*`) are hidden.
- "Open in spectra-px4" action (Tools menu and toolbar): starts `spectra-px4 --ulog FILE`
  detached (`QProcess.startDetached`), looking on PATH and then under `SPECTRA_ROOT`'s build
  folders; when not found the action is disabled with a tooltip saying where it looked.
- View menu toggles for both docks.

Tests: timeline geometry (time to x and back, click on a mode segment emits its time, drag
emits an ordered range, bracket follows `set_view_range`); table rows match
`results.events`; browser lists topics of the synthetic log, filter narrows them,
activation emits the right signal reference including a non-zero instance (`topic#1.field`);
spectra-px4 lookup with a monkeypatched PATH (found, not found).

## Amendments made during execution

These supersede the task text above where they differ.

- Task 3: a failsafe is not an abnormal end (a normal RTL failsafe followed by a safe landing
  was being flagged). Abnormal end is `log_ends_in_air` or `attitude_failure`
  (`vehicle_status.failure_detector_status` roll or pitch bit while in the air), the latter
  taking precedence. Failsafes are timeline events.
- Task 4: battery used sums all battery instances; minimum voltage is taken in the air across
  instances; estimator resets are `info` with per-kind counts and warn only on an xy or vxy
  reset in the air more than 30 s from every takeoff and landing; repeated messages (same
  text and level, gap under 60 s) collapse into one event with `count` and `t_last`.
- Task 5: the delay tests compare against the generator's noise-free reference lag, because
  the correlation lag includes the response's own phase lag. A delay is reported only when
  the correlation peak passes a quality gate (coefficient at least 0.5, prominence at least
  0.1, not at the edge of the 0 to 0.3 s range). Neither public log reports a delay.
- Task 6: exit code 3 is an internal error; 2 stays input or usage error.
- Task 7: the widget is `PlotView`. Shaded windows use a translucent bar with its baseline at
  min(y_lo, 0), because Spectra draws nothing for a bar whose baseline is above zero.
- Task 8: the first `fail`, else the first `warning`, finding is selected after load. Whole
  flight is Ctrl+Home. Results are cached atomically; development versions add a fingerprint
  of the engine sources to the cache key; File > Re-analyse (F5) bypasses the cache.
- Number formatting is shared by the CLI and the app (`engine/formatting.py`).

## Cleanup pass, 2026-11-20

Four of the deferred items below were fixed after the plan was done:

- `read_results` ignores keys it does not know, since optional additions keep the schema
  version. A missing or ill-typed entry raises ValueError naming the file, and the main window
  shows it.
- Each analysis run writes into a temporary folder of its own. A cancelled run's folder is
  removed again once its process has really ended, because on Windows it can still hold files
  just after the kill.
- After analysis the log loads with the topics the findings and plots refer to, in the same
  single pass. On the 228 MB log that adds 0.4 s and 63 MB to opening, and the first click
  on a finding no longer re-parses the log (about 2 s each time before).
- Rate tracking measures every axis it can. An axis without data is listed as not
  applicable, through the new `AnalyzerOutput.not_applicable`.

## Deferred

Found in review and left for later, roughly by value:

- Rate-loop delay needs a better estimator (deconvolution or whitened correlation); it comes
  with the step-response work in the tuning milestone.
- Vibration verdict uses a single-sample peak; a percentile or time above the limit would be
  steadier. Distance on a hover is integrated velocity noise.
- On a pyulog without the private subscription hook, a filtered load lists only the
  requested topics, so the signal browser would be incomplete (pinned to pyulog 1.3 to 2).
- Vehicle fallbacks behind `vehicle_status`: MAV_TYPE 3 is a coaxial helicopter, default
  `CA_AIRFRAME` 0 reads as multicopter, `CA_ROTOR_COUNT` 0. Failure-detector bit meanings
  are from memory of `VehicleStatus.msg`; no public log exercises them.
- The derived file stores the same time array once per rate axis. The results cache is
  never pruned.
- Timeline: a click near the ends does not clamp the view to the log; the browser filter
  misses fields of topics not yet expanded.
- `summary.py` and `main_window.py` are large; split them when the tuning milestone adds code.
- Spectra follow-ups: shaded span primitive, bars with a baseline above zero, an axes-limit
  getter, sparse x ticks with a bar present, legend placement, idle rendering at 60 fps,
  light theme to match Qt widgets.
