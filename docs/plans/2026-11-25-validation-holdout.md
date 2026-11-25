# Validation and export, plan 1 of 3: hold-out validation

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Score a model file on flights, or parts of flights, it was not fitted on: per axis
and per regime, over 1 s windows, at the level of the predicted acceleration and of the rate
the model reaches when integrated. Deliver it as `spectra-flight validate`, as a `validation`
job of `analyze --model`, and prove it on synthetic flights and the SIH logs already kept.

**Architecture:** The design's build-order steps 1 to 3.

- `engine/model_file.py` goes to version 2 (per flight: `thr_mdl_fac`, `holdout_s`).
- `analyzers/model/samples.py` gets the hold-out spans and the cut of samples to them;
  `build.py` and the `model` command leave them out of the fit.
- `analyzers/model/fit.py` exposes one flight's prediction at given coefficients (`predict`).
- `engine/validation.py` is the scoring (pure numerics on a `Prediction`) and the multi-log
  report; `engine/analyzers/validation/` is the job that turns one log's score into findings,
  measures and plots.

Plans 2 (export, replay, compare on SIH) and 3 (Gazebo, real flights, the app item, README)
follow; each stands on the one before.

**Tech Stack:** Python 3.10+, NumPy, SciPy (`signal.sosfiltfilt`), PyYAML, pyulog. No SITL
flight is needed: Task 8 reads the logs already in `spike/sitl-logs`.

**Spec:** `docs/design/2026-11-25-validation-export-multicopter.md` (binding), sections
"Model file, version 2" and "Validation". The model it scores is defined in
`docs/design/2026-11-22-vehicle-model-multicopter.md`, "Model and fit".

## Global Constraints

- **Code rules:** the engine never imports the app; canonical names go through
  `engine/topic_map.py`; ruff clean; no new package dependencies; tools run through
  `.venv/Scripts/python.exe`; commit only the files a task names, never `git add -A`. Run
  `graphify update .` after each task's code change (the project's rule).
- **Compatibility:** results `SCHEMA_VERSION` stays 1 (`validation` is an optional block).
  Exit codes unchanged: 0, 1, 2 (usage or input, now also an unusable model file), 3. A bad
  validation score is never an exit code.
- **Model file:** the writer writes `version: 2`; the reader takes 1 and 2. Version 1's
  contract is unchanged: a version 1 file with `thr_mdl_fac` or `holdout_s` is rejected.
- **Hold-out:** blocks of `HOLDOUT_BLOCK_S = 20.0` s of in-air time; `--holdout-every N`,
  N ≥ 2, leaves the Nth, 2Nth, … block out.
- **Windows:** `WINDOW_S = 1.0`, `WINDOW_STEP_S = 0.5`, `SETTLE_S = 0.5` (skipped at the
  start of each stretch).
- **Regimes**, first that applies: `aggressive` (tilt over 25°, or body rate RMS over
  1 rad/s); `climb_descent` (|mean vertical speed| over 1 m/s); `forward` (mean horizontal
  speed over 5 m/s); `hover` (mean horizontal speed under 1 m/s and |vertical| under
  0.5 m/s); `other`. Fewer than `MIN_WINDOWS = 10` windows: "too few windows (n)", no grade.
- **Grades** (starting values; Task 8 may move them and records it): roll, pitch, yaw and drag
  on the normalised error, A ≤ 0.2, B ≤ 0.4, C ≤ 0.7, else none; thrust on |bias|, A ≤ 2 %,
  B ≤ 5 %, C ≤ 10 %, else none. In-sample scores are capped at C.
  2026-11-25, Task 8 (the record's R-11, R-12, the controller's rulings): roll, pitch, yaw a
  scale by meaning, A ≤ 0.1, B ≤ 0.2, C ≤ 0.3 (the rule of setting them between the SIH floors
  is withdrawn: SIH leaves no room for it); thrust stays A ≤ 2 %, B ≤ 5 %, C ≤ 10 %; drag keeps
  A ≤ 0.2, B ≤ 0.4, C ≤ 0.7 in its own table (`GRADE_DRAG_ERROR`), not set from any floor.
- **Findings:** job `validation`; `info`, except a **warning** when an axis grades none while
  the model's coefficient for it is graded A or B. No default checks. Every measure has
  `selection="flight"`.
- **Tests:** the task's own test files while working; the full suite
  (`.venv/Scripts/python.exe -m pytest -q`, about 11 minutes) before the commits of Tasks 2,
  6 and 7. Synthetic flights come from `tests/synth.py` (`model_flight_log`,
  `drag_flight_log`); build tests monkeypatch `pipeline.load_ulog` by path, as
  `tests/engine/test_model_file.py` does.

## Review Focus

Inputs the spec implies and no acceptance test of its own covers; each has a test in the task
named.

1. **A model of another vehicle** (the model has 4 rotors, the log 8, or the rotor positions
   differ by more than `POSITION_TOLERANCE_M`): the job is not applicable with that reason;
   `validate` exits 2 naming the log. No crash, no score. (Task 6, Task 7)
2. **A coefficient the model does not have** (`eff_x` null, or all of drag): that axis is "not
   scored: the model has no roll effectiveness", the others are scored, and no NaN reaches
   the integration. (Task 4)
3. **Nothing to score** (hold-out spans shorter than a window after the settle time, or every
   held-out sample saturated): zero windows, the reason in `validation.scope`, exit 0.
   (Task 4, Task 7)
4. **A low-rate log** (motors at 10 Hz): rotational axes "not scored: logged at 10 Hz", thrust
   bias still scored. (Task 4)
5. **A fitted log under another name or path**: matched by `sha256`, so it still scores its
   hold-out spans, or in-sample, never as a new flight. (Task 7)

---

### Task 1: Model file version 2

**Files:**
- Modify: `src/spectra_flight/engine/model_file.py`,
  `src/spectra_flight/engine/analyzers/model/build.py` (use `file_sha256`; write the new keys)
- Test: `tests/engine/test_model_file.py`

**Interfaces:**
- Produces:
  - `MODEL_VERSION = 2`; `MODEL_VERSIONS = (1, 2)` (what the reader takes).
  - Each entry of `ModelFile.flights` always has `thr_mdl_fac: float | None` and
    `holdout_s: list[tuple[float, float]]` in memory (`None` and `[]` when read from
    version 1). Written after `w_z_source`, in that order; `holdout_s` as a flow list of
    two-number lists.
  - `file_sha256(path: Path) -> str` (64 hex, of the file's bytes), moved from
    `build._sha256`.
  - `ModelFile.flight(sha256: str) -> dict | None`: the flights entry of that log.

- [ ] **Step 1: Failing tests.**
  - `test_version_2_round_trip`: a model whose flight has `thr_mdl_fac: 0.3` and
    `holdout_s: [(60.0, 80.0), (140.0, 160.0)]` writes and reads back equal; the text holds
    `version: 2` and `holdout_s: [[60.0, 80.0], [140.0, 160.0]]`.
  - `test_version_1_still_reads`: the version 1 text of the existing fixture reads; its
    flights have `thr_mdl_fac is None` and `holdout_s == []`.
  - `test_version_1_rejects_the_new_keys`: version 1 text with `holdout_s` raises
    `ModelFileError` naming `flights[0].holdout_s`.
  - `test_holdout_spans_are_checked`: each of `[[80, 60]]`, `[[60, 80], [70, 90]]`,
    `[[60]]`, `[["a", 2]]`, `[[60, 80], [20, 40]]` raises `ModelFileError` naming
    `flights[0].holdout_s`; `version: 3` raises naming `version`.
  - `test_flight_by_sha256`: `model.flight(sha)` is the entry; an unknown hash gives `None`.
  - `test_file_sha256`: equals `hashlib.sha256(bytes).hexdigest()` of a temporary file.
- [ ] **Step 2: Run** `pytest tests/engine/test_model_file.py -q`; the new tests fail.
- [ ] **Step 3: Implement.** Spans must be finite, each `t0 < t1`, ascending and not
  overlapping. `build._flights` writes `thr_mdl_fac` from `f.samples.thr_mdl_fac` and
  `holdout_s: []`; the module docstring states the version 2 contract.
- [ ] **Step 4: Run** `tests/engine/test_model_file.py tests/test_cli.py`; pass.
- [ ] **Step 5: Commit** `Validation: model file version 2 (thr_mdl_fac, holdout_s)`.

### Task 2: Hold-out in the model build and the `model` command

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/model/samples.py`,
  `src/spectra_flight/engine/analyzers/model/build.py`, `src/spectra_flight/cli.py`
- Test: `tests/engine/test_model_samples.py`, `tests/engine/test_model_file.py`,
  `tests/test_cli.py`

**Interfaces:**
- Consumes: Task 1's flight keys.
- Produces, in `samples.py`:
  - `HOLDOUT_BLOCK_S = 20.0`
  - `holdout_spans(in_air: Sequence[tuple[float, float]], every: int, block_s: float =
    HOLDOUT_BLOCK_S) -> list[tuple[float, float]]`: the in-air time, taken span after span,
    is cut into consecutive blocks of `block_s` (a block ends early at the end of an in-air
    span; the last block may be short); blocks are numbered from 1 and those whose number is
    a multiple of `every` are returned, in log time. `every < 2` raises `ValueError`.
  - `within(s: ModelSamples, spans: Sequence[tuple[float, float]]) -> ModelSamples` and
    `without(s, spans) -> ModelSamples`: the samples with `t0 <= t < t1` for some span, or
    for none. `stretch` is renumbered from 0 so that a new stretch starts wherever the kept
    samples are not consecutive in `s`. Every per-sample array is cut alike; the scalars are
    kept.
- Produces, in `build.py`:
  - `build_model(paths, vehicle_data, progress=None, *, holdout_every: int | None = None,
    holdout_logs: Sequence[Path] = ()) -> tuple[ModelFile, list[str]]`.
  - `build._Flight` gains `in_air: list[tuple[float, float]]` (from `ctx.segments`).
- CLI: `spectra-flight model … [--holdout-every N] [--holdout-log LOG]…`.

- [ ] **Step 1: Failing sample tests.**
  - `test_holdout_spans_every_fourth`: `holdout_spans([(10.0, 110.0)], 4)` is
    `[(70.0, 90.0)]`; with `[(10.0, 50.0), (100.0, 190.0)]` and `every=2` it is
    `[(30.0, 50.0), (120.0, 140.0), (160.0, 180.0)]`; `every=1` raises `ValueError`.
  - `test_within_and_without_partition`: on `model_samples` of a `model_flight_log()`,
    `len(within.t) + len(without.t) == len(s.t)`; every `within.t` lies in a span; no stretch
    of either holds two samples that were not consecutive in `s`.
- [ ] **Step 2: Failing build and CLI tests.**
  - `test_holdout_every_is_recorded`: `build_model([log], None, holdout_every=4)` gives
    `flights[0]["holdout_s"] == holdout_spans(in_air, 4)`.
  - `test_the_fit_does_not_see_the_holdout`: build once from `model_flight_log()` and once
    from the same flight with `vehicle_angular_velocity.xyz_derivative` and the specific
    force replaced by noise inside the hold-out spans only; every coefficient's `value` and
    `interval` is equal to 1e-9 relative.
  - `test_a_held_out_log`: `build_model([a, b], None, holdout_logs=[b])`: `b` is in `flights`
    with `holdout_s` equal to its in-air spans, `trim_rad_s2 is None`, `v_ref is None`; the
    coefficients equal those of `build_model([a], None)`.
  - `test_nothing_left_to_fit`: every log held out raises `ModelBuildError` ("no log is left
    to fit: every log is held out").
  - CLI: `--holdout-every 1` exits 2 (argparse); `--holdout-every 4` exits 0 and the file
    has the spans; `--holdout-log` of a file that does not exist exits 2 naming it.
- [ ] **Step 3: Implement.** A held-out log is loaded and checked like the others (vehicle
  class, geometry against the fitted logs) but takes no part in the single or joint fits. A
  log named by `--holdout-log` need not be among `LOG`; given in both places it is held out.
  The drag job still runs on each whole log (the spec's call). The `model` command's report
  adds one line per flight with hold-out: `held out: 60 s in 3 spans`.
- [ ] **Step 4: Run** the three test files, then the full suite.
- [ ] **Step 5: Commit** `Validation: leave hold-out spans and logs out of the model fit`.

### Task 3: One flight's prediction, public

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/model/fit.py`
- Test: `tests/engine/test_model_fit.py`

**Interfaces:**
- Produces:

```python
@dataclass(frozen=True, eq=False)
class Prediction:
    t: np.ndarray                      # (n,) s, the fit's time base (decimated samples)
    stretch: np.ndarray                # (n,) int, gap-free pieces
    dynamic: bool                      # False: only "z" is present below
    measured: dict[str, np.ndarray]    # CHANNELS present -> (n,), filtered as the fit sees it
    predicted: dict[str, np.ndarray]   # same keys, same filters; rotational ones include
                                       # damping on the measured rate and the trim
    drive: np.ndarray | None           # (3, n) rad/s^2: eff_i * regressor_i, through the
                                       # zero-phase FIT_BAND_HZ low-pass only (no derivative
                                       # filter, no damping, no trim); nan row where eff is nan
    rate: np.ndarray | None            # (3, n) rad/s, measured, same zero-phase low-pass
    command_sum: np.ndarray            # (n,) summed effective command per rotor (unfiltered)

def predict(s: ModelSamples, g: RotorGeometry, values: Mapping[str, float],
            trim: Sequence[float] | None = None, v_ref: float | None = None,
            fit_rate_hz: float = FIT_RATE_HZ) -> Prediction
```

  `values` has `KEYS`; a `nan` or missing rotational or thrust value drops that channel from
  `measured` and `predicted`. `tau_d`, `tau_m` nan are taken as 0 with `lag_total` as the lag
  when that is finite; `a`, `c` nan as the samples' `thr_mdl_fac` and 0. `trim` None: zeros.
  `v_ref` None: the samples' median voltage, as the fit takes it.
- `_Flight.__init__` gains `v_ref: float | None = None`.
- `ModelFit.curves` is now built from `predict` (one code path); `_curves` goes.

- [ ] **Step 1: Failing tests.**
  - `test_predict_matches_the_fit_curves`: for `fit_model([(s, g)])`, `predict(s, g,
    fit.values, fit.trims[0])` gives `measured` and `predicted` equal to `fit.curves` to
    1e-12 on every channel.
  - `test_predict_drive_integrates_to_the_rate`: on `model_flight_log(gyro_feedback_noise=0,
    wdot_noise=0)` with the true coefficients, integrating `drive[i] − d_i·ω + b_i` from
    `rate[i]` at a stretch's start over 1 s stays within 0.02 rad/s of `rate[i]` on each
    axis.
  - `test_predict_without_a_coefficient`: `values` with `eff_x = nan` has no `"x"` key and a
    nan `drive[0]`; `"y"`, `"yaw"`, `"z"` are unchanged.
  - `test_predict_takes_v_ref`: with `v_ref` 5 % above the samples' median and `c = 1`, the
    predicted `"z"` is 5 % smaller in size (to 0.5 %).
- [ ] **Step 2: Run**; fail.
- [ ] **Step 3: Implement** `predict` on `_Flight.filtered` and a second pass of
  `effective_command` through `_zero_phase` only for `drive`.
- [ ] **Step 4: Run** `tests/engine/test_model_fit.py tests/engine/test_model.py`; pass.
- [ ] **Step 5: Commit** `Validation: the fit's prediction for one flight, public`.

### Task 4: The scoring

**Files:**
- Create: `src/spectra_flight/engine/validation.py`
- Test: `tests/engine/test_validation.py`

**Interfaces:**
- Consumes: `fit.predict`, `Prediction` (Task 3); `samples.within` (Task 2).
- Produces:

```python
WINDOW_S, WINDOW_STEP_S, SETTLE_S, MIN_WINDOWS = 1.0, 0.5, 0.5, 10
REGIMES = ("aggressive", "climb_descent", "forward", "hover", "other")
AXES = ("roll", "pitch", "yaw", "thrust", "drag")       # channels x, y, yaw, z, and Task 5's
GRADE_ERROR = (("A", 0.2), ("B", 0.4), ("C", 0.7))
GRADE_BIAS_PCT = (("A", 2.0), ("B", 5.0), ("C", 10.0))
EXCITED_RATE_RAD_S = 0.05     # pooled RMS of the rate about its window start below this:
                              # "not excited"
EXCITED_COMMAND_SPAN = 0.1    # summed command per rotor, 1st to 99th percentile

@dataclass(frozen=True)
class Flow:                   # what the regimes are told from, on Prediction.t
    tilt_deg: np.ndarray; rate_rad_s: np.ndarray       # (n,), (n,) the norm of the body rate
    speed_h: np.ndarray; speed_v: np.ndarray           # (n,) m/s, v_z positive down

@dataclass(frozen=True)
class Windows:
    t0: np.ndarray; t1: np.ndarray                     # (w,) s
    regime: list[str]                                  # (w,) of REGIMES
    accel_err: dict[str, np.ndarray]                   # axis -> (w,) level 1 RMS error
    rate_err: dict[str, np.ndarray]                    # roll, pitch, yaw -> (w,) level 2 RMS
    rate_end_err: dict[str, np.ndarray]                # -> (w,) error at the window's end
    dv_err: np.ndarray                                 # (w,) m/s, body z, level 2

@dataclass(frozen=True)
class AxisScore:
    windows: int
    accel_error: float | None      # level 1 normalised
    error: float | None            # what the grade is taken from (level 2 normalised for
                                   # roll, pitch, yaw; level 1 for drag; None for thrust)
    bias_pct: float | None         # thrust only
    grade: str                     # "A" | "B" | "C" | "none"
    note: str                      # "", "not excited", "too few windows (n)", "not scored: …"

@dataclass(frozen=True)
class Score:
    scope: str                     # "holdout" | "new_flight" | "in_sample"
    scope_note: str                # one sentence: what was scored, and the per-flight terms
    scored_s: float
    spans: list[tuple[float, float]]
    trim: tuple[float, float, float]; trim_source: str   # "model file" | "this flight"
    axes: dict[str, AxisScore]                           # AXES, all windows
    regimes: dict[str, dict[str, AxisScore]]             # regime -> axis -> score
    windows: Windows
    prediction: Prediction

def regime_of(tilt_deg, rate_rms, speed_h, speed_v) -> str
def score_prediction(p: Prediction, flow: Flow, values: Mapping[str, float],
                     in_sample: bool = False) -> tuple[Windows, dict, dict]
def score_log(ctx: AnalysisContext, model: ModelFile, log_sha256: str | None) -> Score
```

  `score_log` raises `NotApplicable` (base.py's) with the reason when the model is of another
  vehicle (Task 6 adds that check; here: no samples, not a multicopter).

**Numerics the signatures do not fix:**

- Level 1 normalised error of an axis over a set of windows: the RMS of `predicted −
  measured` over all samples of those windows, over the RMS of `measured` about its mean
  over the same samples.
- Level 2: per window and axis, `ω̂(t0) = rate(t0)`, then step by step with the exact
  solution for a held drive, `ω̂ₖ₊₁ = ω̂ₖ·e^(−d·Δt) + (driveₖ + b)·(1 − e^(−d·Δt))/d` (`Δt`
  for `d = 0`; `d` the model's damping, taken as 0 when nan). `rate_err` is the RMS of
  `ω̂ − rate` over the window. Normalised over a set: `√Σ rate_err² / √Σ ref²`, `ref` the RMS
  of `rate − rate(t0)` over the window. `√(Σ ref²/w) < EXCITED_RATE_RAD_S`: "not excited".
- Thrust: `bias_pct = 100 · mean(predicted − measured) / mean(measured)` over the scored
  samples (the signed mean, as the spec says: positive when the model has more thrust than
  the flight; amended 2026-11-25, the first text divided by the absolute value); `dv_err` per window is the integral of `predicted − measured`. `accel_error` is
  given only when the command span reaches `EXCITED_COMMAND_SPAN`.
- Per-flight terms. A flight in the model file: its entry's `trim_rad_s2` and `v_ref`
  (passed to `predict`). A flight not in it, or held out whole (both null): `v_ref` the
  samples' median voltage, and the trim per rotational channel the mean of `measured −
  predicted` at zero trim over the scored samples.
- A window lies in one stretch of `Prediction.stretch`, starts at least `SETTLE_S` after the
  stretch's start, and holds every sample from `t0` to `t0 + WINDOW_S`.
- `Flow` comes from the canonical `attitude.q0…3`, `velocity.x/y/z` and the samples' body
  rate, interpolated to `Prediction.t`; a regime's value is the mean (tilt: the maximum; rate:
  the RMS) over the window.

- [ ] **Step 1: Failing unit tests** (arrays, no log).
  - `test_regime_order`: `regime_of(30, 0.1, 0, 0) == "aggressive"`; `(5, 1.2, 8, 2)` →
    `"aggressive"`; `(5, 0.1, 8, 2)` → `"climb_descent"`; `(5, 0.1, 8, 0)` → `"forward"`;
    `(5, 0.1, 0.5, 0.2)` → `"hover"`; `(5, 0.1, 3, 0)` → `"other"`.
  - `test_windows_stay_inside_stretches`: two stretches of 3.0 s and 1.2 s at 100 Hz give
    windows starting at 0.5, 1.0, 1.5, 2.0 s of the first and none of the second.
  - `test_grades`: errors 0.2, 0.21, 0.4, 0.7, 0.71 grade A, B, B, C, none; biases 2, −4.9,
    10, −10.1 % grade A, B, C, none; `in_sample=True` turns A and B into C.
- [ ] **Step 2: Failing flight tests** on `model_flight_log()` and a model file built from
  its true coefficients (a helper `true_model(**knobs) -> ModelFile` in the test file).
  - `test_the_true_model_scores_at_the_floor`: roll, pitch, yaw grade A with `error` under
    0.15; thrust `|bias_pct|` under 1.
  - `test_a_wrong_effectiveness_shows_on_its_axis`: `eff_x` 20 % high: roll's `error` at
    least twice the true model's and its grade worse; pitch and yaw `error` within 0.02 of
    the true model's.
  - `test_a_wrong_lag_shows_in_level_2`: `tau_m` 30 ms high: roll `error` rises by more than
    0.05 while roll `accel_error` rises by less than half as much.
  - `test_a_wrong_thrust_is_a_bias`: `thrust_per_kg` 6 % high: thrust `bias_pct` between 5
    and 7, grade C.
  - `test_holdout_scope`: a model whose flight entry has `holdout_s` scores only windows
    inside those spans, `scope == "holdout"`, trim source "model file"; the same model with
    `holdout_s == []` gives `scope == "in_sample"` and no grade above C; a model without the
    log gives `scope == "new_flight"`, trim source "this flight", and the recovered trim
    within 0.05 rad/s² of the flight's `(0.3, -0.2, 0.1)`.
  - `test_regimes_on_the_model_flight`: the doublets' windows are `aggressive`, the altitude
    steps' hold `climb_descent` windows, and `hover` has at least `MIN_WINDOWS`.
  - **Review Focus 2**, `test_a_missing_coefficient_is_not_scored`: `eff_x` null: roll's note
    starts "not scored: the model has no roll effectiveness", its grade is none, pitch, yaw
    and thrust are as with the true model, and no array of the score holds a nan outside
    roll.
  - **Review Focus 3**, `test_nothing_to_score`: `holdout_s == [(60.0, 61.0)]`: every axis has
    0 windows and grade none, `scored_s == 0`, and `scope_note` says no window fits the
    held-out spans.
  - **Review Focus 4**, `test_a_low_rate_log`: `model_flight_log(motor_rate_hz=10)`: roll,
    pitch, yaw notes "not scored: logged at 10 Hz"; thrust `bias_pct` is a number.
- [ ] **Step 3: Run**; fail.
- [ ] **Step 4: Implement** `validation.py` to the interfaces and numerics above. Drag is
  filled by Task 5; until then its `AxisScore` is `windows 0, "not scored: drag scoring"`.
- [ ] **Step 5: Run** `tests/engine/test_validation.py`; pass.
- [ ] **Step 6: Commit** `Validation: window scores, regimes and grades`.

### Task 5: The drag score

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/drag/fit.py`,
  `src/spectra_flight/engine/validation.py`
- Test: `tests/engine/test_drag_fit.py`, `tests/engine/test_validation.py`

**Interfaces:**
- Produces, in `drag/fit.py`:

```python
@dataclass(frozen=True, eq=False)
class HeldDrag:
    wind_ne: np.ndarray        # (2,) m/s, solved with the coefficients held
    bias: np.ndarray           # (2,) m/s^2, body x, y, solved with them
    measured: np.ndarray       # (n, 2) m/s^2, body x, y specific force
    predicted: np.ndarray      # (n, 2)

def held_drag(s: DragSamples, k: np.ndarray, mcoef: float) -> HeldDrag
```

  The drag model and its wind search as `fit_drag` has them, with `k` (1/BCOEF per axis,
  0 for an axis the model does not have) and `mcoef` fixed; only the wind and the bias are
  solved.
- `score_log` fills `axes["drag"]`: `error` is the level 1 normalised error of the two axes
  together over the drag samples inside the scored spans. Its `note` is "in-sample: the drag
  job fits the whole log" (grade capped at C) whenever the log is in the model's flights,
  whatever the hold-out spans; "not scored: …" with the drag job's reason when
  `prepare_samples` gives none, or when `mcoef` and both `bcoef` are null ("the model has no
  drag").

- [ ] **Step 1: Failing tests.**
  - `test_held_drag_recovers_the_wind`: on `drag_flight_log()` with its true `k` and
    `mcoef`, `wind_ne` is within 0.2 m/s of the flight's and `predicted` explains at least
    as much as `fit_drag(...).r2 − 0.02`.
  - `test_drag_score_of_a_new_flight`: a model with the drag flight's true `bcoef_*` and
    `mcoef`, scored on a second `drag_flight_log(seed=1)` not in the model: drag grade A or
    B, `scope == "new_flight"`.
  - `test_drag_score_of_a_fitted_flight_is_in_sample`: the same log listed in the model with
    hold-out spans: the drag note starts "in-sample" and the grade is not above C, while
    roll's scope stays hold-out.
  - `test_no_drag_in_the_model`: all three null: "not scored: the model has no drag".
- [ ] **Step 2: Run**; fail. **Step 3: Implement.** **Step 4: Run** both files; pass.
- [ ] **Step 5: Commit** `Validation: score the drag with the wind solved, coefficients held`.

### Task 6: The `validation` job and `analyze --model`

**Files:**
- Create: `src/spectra_flight/engine/analyzers/validation/__init__.py`
- Modify: `src/spectra_flight/engine/analyzers/__init__.py`,
  `src/spectra_flight/engine/analyzers/base.py`, `src/spectra_flight/engine/pipeline.py`,
  `src/spectra_flight/engine/results.py`, `src/spectra_flight/cli.py`,
  `src/spectra_flight/engine/validation.py` (the other-vehicle check)
- Test: `tests/engine/test_validation_job.py`, `tests/engine/test_pipeline.py`,
  `tests/engine/test_results.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: `score_log`, `Score` (Tasks 4, 5); `ModelFile.flight`, `file_sha256` (Task 1).
- Produces:
  - `AnalysisContext.model: ModelFile | None = None`, `.model_sha256: str | None = None`,
    `.log_sha256: str | None = None`.
  - `AnalyzerOutput.validation: dict | None = None`; `Results.validation: dict | None = None`
    (written when not None; read back; older files read as None).
  - `results.JOBS = ("summary", "tuning", "crash", "commands", "drag", "model",
    "validation")`.
  - `analyzers.WITH_MODEL: list[Analyzer] = [*ALL, validation.ANALYZER]`; `catalogue()`
    defaults to it, so check files and `spectra-flight measures` know the validation
    measures. `ALL` is unchanged.
  - `pipeline.build_context(log, vehicle_data=None, model=None, model_sha256=None,
    log_sha256=None)`; `analyze_log(log, analyzers=ALL, checks=None, vehicle_data=None,
    model=None, model_sha256=None, log_sha256=None)`; `analyze(path, out_dir=None,
    analyzers=ALL, progress=None, checks=None, vehicle_data=None, model=None,
    model_sha256=None)`. With a model and `analyzers is ALL` the validation analyzer is
    appended; `analyze` hashes the log file itself; the CLI hashes the model file.
  - `validation.ANALYZER = Analyzer("model_validation", "validation", ("multicopter",),
    CANONICALS, run, MEASURES)`.
  - Measures (all `selection="flight"`): `validation.roll_error`, `.pitch_error`,
    `.yaw_error`, `.roll_accel_error`, `.pitch_accel_error`, `.yaw_accel_error`,
    `.thrust_bias_pct`, `.thrust_error`, `.drag_error`, `.windows`. Absent when not scored.
  - Findings: `validation.scope` (info; title "What was scored"; detail = `scope_note`),
    `validation.roll`, `.pitch`, `.yaw`, `.thrust`, `.drag`. Value: the axis's `error`
    (thrust: `bias_pct`, unit `%`). Window: the worst window of the worst graded regime.
    Level **warning** with the detail ending "the model does not predict this flight" when
    the grade is none, the axis was scored, and the model's coefficient (`eff_x`, `eff_y`,
    `eff_z`, `thrust_per_kg`, `mcoef`) is graded A or B.
  - Derived signals and plots: `derived:validation.{x,y,yaw,z}.{measured,predicted}`,
    `derived:validation.{roll,pitch,yaw}.rate_error` (each window's end error at its end
    time) and `derived:validation.scored` (1 inside the scored spans, 0 outside, as steps).
    `PlotSpec` has no shaded spans, so the scored spans are a bottom panel "scored" in both
    plots: `validation.rates` (three measured-against-predicted panels, then the three rate
    errors in one panel, then scored) and `validation.thrust` (specific force, scored).
  - Results block: `{"model_sha256", "scope", "scope_note", "scored_s", "spans", "trim",
    "trim_source", "axes": {axis: {...AxisScore}}, "regimes": {regime: {axis: {...}}}}`.
    `model_sha256` is `ctx.model_sha256` (None when the caller gave none).
  - CLI: `spectra-flight analyze LOG --model FILE`; an unreadable or invalid model file
    exits 2 with `ModelFileError`'s message.
  - **Review Focus 1**: `score_log` raises `NotApplicable` "the model file is of another
    vehicle: it has 4 rotors, the log 8", or "…: rotor 2 is at (0.20, −0.20) m in the model
    and (0.25, −0.25) m in the log" beyond `build.POSITION_TOLERANCE_M`, comparing the
    model's `geometry.rotors` with `rotor_geometry(log.params, ctx.vehicle_data)`.

- [ ] **Step 1: Failing job tests** (`analyze_log` on synthetic flights).
  - `test_without_a_model_nothing_changes`: `analyze_log(log)` has no `validation` finding,
    measure or `not_applicable` entry and `results.validation is None`.
  - `test_findings_measures_and_block`: with the true model: six findings in the order
    above, all info; `validation.roll_error` equals the block's `axes.roll.error`; the two
    plots exist and every signal they name is in the derived signals.
  - `test_a_model_that_does_not_predict_warns`: a model with `eff_x` 60 % high and graded A:
    `validation.roll` is a warning whose detail ends "the model does not predict this
    flight"; pitch stays info.
  - `test_a_weak_coefficient_does_not_warn`: the same with `eff_x` graded C: info.
  - **Review Focus 1**, `test_a_model_of_another_vehicle`: an 8-rotor model on the quad
    flight: `not_applicable` holds `{"analyzer": "model_validation", "reason": …"it has 8
    rotors, the log 4"}`, no validation finding, the other jobs' findings unchanged.
  - `test_a_check_can_limit_a_validation_measure`: a check file with `validation.roll_error`
    max 0.1 loads, and fails on the 60 % model.
- [ ] **Step 2: Failing results, pipeline and CLI tests.** The block round-trips through
  `write_results` and `read_results`; a results file without it reads; `spectra-flight
  analyze LOG --model M.yaml` exits 0 and prints a `validation` section; `--model missing`
  and `--model not-a-model.yaml` exit 2 with the path in stderr; `spectra-flight measures`
  lists `validation.roll_error`.
- [ ] **Step 3: Run**; fail. **Step 4: Implement.**
- [ ] **Step 5: Run** the four test files, then the full suite (the app's tests read results
  files: none may change).
- [ ] **Step 6: Commit** `Validation: the validation job and analyze --model`.

### Task 7: `spectra-flight validate` and the validation file

**Files:**
- Modify: `src/spectra_flight/engine/validation.py`, `src/spectra_flight/cli.py`
- Test: `tests/engine/test_validation.py`, `tests/test_cli.py`

**Interfaces:**
- Produces:

```python
VALIDATION_FORMAT, VALIDATION_VERSION = "spectra-flight-validation", 1

class ValidationError(ValueError): ...       # a log or file that cannot be used; names it

@dataclass(frozen=True)
class Report:
    model_sha256: str
    created: str                             # ISO 8601 UTC
    engine_version: str
    logs: list[dict]      # {"log", "sha256", "scope", "scope_note", "scored_s", "axes",
                          #  "regimes"} per log, POSIX paths
    axes: dict[str, AxisScore]               # pooled over the logs' windows
    regimes: dict[str, dict[str, AxisScore]]
    scope: str            # "holdout" when every log is holdout or new_flight, else "in_sample"

def validate_logs(model: ModelFile, model_sha256: str, paths: Sequence[Path],
                  vehicle_data: VehicleData | None = None,
                  progress: Callable[[str, float], None] | None = None) -> Report
def write_validation(report: Report, path: Path) -> None     # JSON, fixed key order, atomic
def read_validation(path: Path) -> Report                    # ValidationError naming the key
def validation_path(model_path: Path) -> Path                # M.yaml -> M.validation.json
def format_validation(report: Report, path: Path) -> list[str]
```

  Pooling: the windows of all logs together, scored as one set (not a mean of the logs'
  scores). A log that is `in_sample` is listed and scored but left out of the pooled scores
  when at least one other log is not; the table says so.
- CLI: `spectra-flight validate MODEL LOG [LOG …] [--vehicle FILE] [--mass-kg KG]
  [--out FILE] [--quiet]`. Progress on stderr unless `--quiet`. stdout: the table, axis by
  regime with the window count, both errors and the grade, then one line per log with its
  scope. `--quiet` prints the file's path only. Exit 0 written; 2 for a model, log or vehicle
  file that cannot be used, or `--out` naming the model or a log; 3 internal error.

- [ ] **Step 1: Failing tests.**
  - `test_report_pools_windows`: two synthetic flights of one vehicle not in the model: the
    pooled `windows` is the sum of the two logs'; the pooled roll `error` lies between the
    two logs' own.
  - `test_in_sample_logs_stay_out_of_the_pool`: one in-sample log and one new flight:
    `report.scope == "holdout"`, pooled windows equal the new flight's, both logs listed.
  - `test_all_in_sample`: `report.scope == "in_sample"` and no pooled grade above C.
  - `test_validation_file_round_trip`: `read_validation(write…)` equals the report; `format`
    other than `spectra-flight-validation`, `version` 2 and a missing `model_sha256` each
    raise `ValidationError` naming the key.
  - **Review Focus 5**, `test_a_fitted_log_under_another_name`: the fitted log copied to
    `renamed.ulg` is scored on its hold-out spans (`scope == "holdout"`), not as a new
    flight.
  - **Review Focus 1**, `test_another_vehicles_log_is_refused`: an 8-rotor log raises
    `ValidationError` naming the log and "another vehicle"; the CLI exits 2 and writes no
    file.
  - **Review Focus 3**, `test_a_log_with_nothing_to_score`: exit 0; the file is written with
    0 windows for that log and its `scope_note` gives the reason.
  - CLI: exit 0, `M.validation.json` beside the model, the table on stdout names every axis;
    `--out` elsewhere writes there; `--out` equal to the model path exits 2; a missing log
    exits 2 naming it.
- [ ] **Step 2: Run**; fail. **Step 3: Implement.**
- [ ] **Step 4: Run** both files, then the full suite.
- [ ] **Step 5: Commit** `Validation: spectra-flight validate and the validation file`.

### Task 8: SIH hold-out runs, the thresholds and the record

**Files:**
- Create: `docs/design/2026-11-25-validation-export-multicopter-record.md`
- Modify: `tests/engine/test_sitl_logs.py`, `src/spectra_flight/engine/validation.py` (the
  thresholds, if the runs move them), `README.md` (the `validate` command and `--model`,
  `--holdout-every`, `--holdout-log`), the spec (dated amendments for every value changed)
- Test: `tests/engine/test_sitl_logs.py` (marker `sitllog`)

**Interfaces:**
- Consumes: the `model` and `validate` commands; the logs `model-stock`, `model-changed`,
  `stock-1`, `stock-2`, `stock-3`, `bad_rate_gain`, `weak_position_gain` in
  `spike/sitl-logs`, with `examples/sitl-gate/vehicles/sih-stock.yaml` and
  `sih-changed.yaml`.

- [ ] **Step 1: Run and record** (no test yet; commands and tables go in the record).
  - `model model-stock --vehicle sih-stock.yaml --holdout-every 4` → `stock.model.yaml`;
    `model model-changed --vehicle sih-changed.yaml --holdout-every 4` →
    `changed.model.yaml`.
  - `validate stock.model.yaml` on: `model-stock` (its hold-out); `stock-1`, `stock-2`,
    `stock-3`, `bad_rate_gain`, `weak_position_gain` (new flights of the same physics).
  - `validate changed.model.yaml` on `model-changed` (hold-out) and on the same five stock
    flights (the wrong vehicle: thrust 7 against 5 N, inertia 0.04, 0.05, 0.06 against 0.025,
    0.025, 0.03 kg·m², lag 78 against 48 ms).
  - Record per run: windows, both errors and the grade per axis and regime, the thrust bias,
    the time each command took.
- [ ] **Step 2: Set the thresholds from the two floors.** For each of roll, pitch, yaw: the
  right model's `error` on the stock flights (floor) and the wrong model's (ceiling). The A
  and B limits must sit above every floor value; the "none" limit must sit below every
  ceiling value on the axes whose physics changed. If the starting values (0.2, 0.4, 0.7;
  2, 5, 10 %) already do, keep them and record that. If a floor and a ceiling overlap on an
  axis, do not move a threshold to hide it: record the overlap as a limit of the method
  (expected candidates: the gate flights' gentle roll and yaw, where the rate is "not
  excited"), and say which regimes separate.
- [ ] **Step 3: Failing `sitllog` tests**, with the recorded numbers as bounds.
  - `test_the_stock_model_validates_on_its_holdout`: every scored axis graded C or better.
  - `test_the_stock_model_validates_on_the_stock_flights`: per axis, the grade recorded, and
    `thrust_bias_pct` within the recorded band.
  - `test_the_changed_model_does_not_validate_on_the_stock_flights`: thrust graded none
    (the bias is near +40 %), and roll, pitch at least one grade below the stock model's on
    the same flight wherever both are excited.
  - `test_validation_stays_in_budget`: `analyze stock-1 --model` adds under 5 s to the
    analysis without it.
- [ ] **Step 4: Run** `pytest -m sitllog tests/engine/test_sitl_logs.py -q`, then the full
  suite.
- [ ] **Step 5: Write the record**, in the form of the model milestone's record: what was run,
  the tables, each ruling (R-1 …) with its reason, "Not done, and open". Amend the spec where
  a value changed, with the date.
- [ ] **Step 6: Commit** `Validation: SIH hold-out runs, thresholds and the record`.

## After this plan

Plan 2 (export, replay and compare on SIH) starts from this plan's branch: it reads
`thr_mdl_fac` from the model file, `M.validation.json` for the export manifest, and reuses
the two SIH model files of Task 8.
