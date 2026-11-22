# Vehicle model, multicopter: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** From one or several multicopter logs, identify the reduced-form vehicle model
(thrust per kg and curve shape, motor lag and delay, control effectiveness, damping, body-z
drag, inertia when a mass and trusted geometry allow it), grade every coefficient, report it
per log in a new `model` job, and write a versioned model file with `spectra-flight model`.
Prove it on synthetic logs and PX4 SIH.

**Architecture:** A new job package, `engine/analyzers/model/`, mirrors `drag/`:

- `samples.py`: log to fit samples (motor commands, angular rate and acceleration, body-z
  specific force, voltage) on the angular-velocity time base, split into gap-free stretches;
- `fit.py`: pure numerics: effective command (delay + first-order lag), matched filtering, a
  linear inner solve per channel inside a bounded outer search over `(τ_d, τ_m, a, c)`,
  block-bootstrap intervals, several flights stacked;
- `grade.py`: grades, excitation, what to fly, the hover and inertia checks;
- `__init__.py`: findings, measures, plots, proposals and the results file's `model` block;
- `build.py`: the multi-log fit behind `spectra-flight model`.

Rotor geometry is `engine/rotors.py`; the model file is `engine/model_file.py`.

**Tech Stack:** Python 3.10+, NumPy, SciPy (`signal.butter`, `signal.sosfilt`,
`signal.sosfiltfilt`, `optimize.minimize` Nelder–Mead), PyYAML, pyulog. SITL: Docker, PX4
v1.15.4 SIH, MAVSDK 3.17.4 (as `examples/sitl-gate` already uses).

**Spec:** `docs/design/2026-11-22-vehicle-model-multicopter.md` (binding). Read its "What the
logs showed first": the spike numbers there are what the tests must beat.

## Global Constraints

- **Code rules:** the engine never imports the app; canonical names go through
  `engine/topic_map.py`; ruff clean; no new package dependencies; tools run through
  `.venv/Scripts/python.exe`; commit only the files a task names, never `git add -A`.
- **Compatibility:** results `SCHEMA_VERSION` stays 1 (`model` is an optional block, as
  `vehicle_file` was). Exit codes unchanged: 0, 1, 2 (usage, input, check-file, vehicle-file
  or model error), 3.
- **The model, verbatim from the spec:**
  - `τ_m · dū_i/dt = u_i(t − τ_d) − ū_i`; `f_i = (1 − a)·ū_i + a·ū_i²`;
    `g_i = f_i · (V/V_ref)^c`, `V_ref` the in-air median battery voltage per flight.
  - `f_z = −(T_max/m)·Σ g_i − μ_z · w_z`
  - `ω̇_x = (T_max/I_xx)·Σ(−y_i·g_i) − d_x·ω_x + b_x`
  - `ω̇_y = (T_max/I_yy)·Σ( x_i·g_i) − d_y·ω_y + b_y`
  - `ω̇_z = (T_max·κ/I_zz)·Σ( s_i·g_i) − d_z·ω_z + b_z`, `s_i = sign(CA_ROTORn_KM)`.
  - No constant term in `f_z`. `b` is per flight.
- **Bounds:** `τ_d ∈ [0, 0.1] s`, `τ_m ∈ [0, 0.3] s`, `a ∈ [0, 1]`, `c ∈ [0, 3]`.
- **Constants:** `MIN_DYNAMIC_RATE_HZ = 100`, `GAP_S = 0.1`, `EDGE_TRIM_S = 3.0`,
  `SATURATION_S = 0.05`, `FIT_BAND_HZ = 8.0`, `BLOCK_S = 2.0`, `BOOTSTRAP = 200`,
  `A_MIN_SPAN = 0.4`, `TILTED_ROTOR_DEG = 5.0`, `LAG_SPLIT_MS = 10.0`.
- **Grades:** A ≤ 10 % interval half-width and R² ≥ 0.8; B ≤ 25 % and R² ≥ 0.6; C ≤ 50 %;
  otherwise none.
- **Findings:** job `model`, all `info` except `model.hover_check` (warning over 10 %) and
  `model.inertia_check` (warning over 20 %). No default checks. Every measure has
  `selection="flight"`.
- **Proposals:** `THR_MDL_FAC` and `MPC_THR_HOVER`, only at grade A or B.
- **Model file:** `format: spectra-flight-model`, `version: 1`, fixed key order.
- **Tests:** full suite about 11 minutes (`.venv/Scripts/python.exe -m pytest -q`); run the
  task's own test files while working, the full suite before each commit of tasks 6 to 8.
  Public logs in `spike/logs/`, SITL logs in `spike/sitl-logs/`.

## Review Focus

1. **`actuator_motors` with NaN or unused channels.** PX4 logs 12 controls; channels past
   `CA_ROTOR_COUNT` are NaN, and all are NaN while disarmed. Expected: channels past the rotor
   count are ignored; a sample with a NaN in a used channel is dropped, never zero-filled (the
   spike's `nan_to_num` would invent thrust). Test in Task 2.
2. **Octorotors and coaxial pairs** (two rotors at one position, opposite spin). Expected: the
   same fit works for any rotor count; coaxial rotors add in roll and pitch and cancel in yaw by
   spin. Test with an 8-rotor coaxial synthetic flight in Task 4.
3. **No battery voltage, or a constant one** (SIH, a bench supply). Expected: `c` is not
   determined ("no battery voltage" / "the voltage did not change"), `V_ref` is None, no
   division by zero, everything else fits. Test in Task 4.
4. **A vehicle file whose rotor positions disagree with the log** (count differs from
   `CA_ROTOR_COUNT`). Expected: the model analyzer is not applicable with that reason; the rest
   of the analysis runs. Test in Task 2 (geometry) and Task 6 (analyzer).
5. **`spectra-flight model` given one unusable log among good ones** (missing file, not a
   multicopter, no `actuator_motors`). Expected: exit 2 naming that log and why; no partial
   model file is written. Test in Task 7.

---

### Task 1: Vehicle file fields and the form

**Files:**
- Modify: `src/spectra_flight/engine/vehicle_file.py`
- Modify: `src/spectra_flight/app/vehicle_form.py`
- Test: `tests/engine/test_vehicle_file.py`, `tests/app/test_vehicle_form.py`

**Interfaces:**
- Produces: `VehicleData` gains `rotor_positions_m: tuple[tuple[float, float], ...] = ()`,
  `torque_to_thrust_m: float | None = None`, `inertia_xx_kg_m2`, `inertia_yy_kg_m2`,
  `inertia_zz_kg_m2: float | None = None`. File keys: top-level `inertia_kg_m2: {xx, yy, zz}`;
  `propulsion.rotor_positions_m: [[x, y], ...]`; `propulsion.torque_to_thrust_m`.
  `as_results_block` includes them under `values` like the others.

- [ ] **Step 1: Failing engine tests** in `test_vehicle_file.py`:
  - `test_the_model_fields_load`: the spec's example (`rotor_positions_m` of four pairs,
    `torque_to_thrust_m: 0.016`, `inertia_kg_m2: {xx: 0.021, yy: 0.022, zz: 0.040}`) loads into
    the new fields, positions as a tuple of float pairs.
  - `test_the_model_fields_are_checked`, parametrised, each raising `VehicleFileError` whose
    message contains the key: a position that is not a pair (`[0.1]`), a non-number
    (`[0.1, "a"]`), positions count 3 with `rotor_count: 4` ("rotor_positions_m"),
    `torque_to_thrust_m: 0`, `inertia_kg_m2: {xx: -1}`, `inertia_kg_m2: {xy: 1}` (unknown key).
  - Also pin the deferred minors the drag record listed for this file: `rotor_count: 0`,
    `rotor_count: true`, throttle 1.5, a non-rising curve, a nested unknown key
    (`propulsion: {blades: 2}`).
- [ ] **Step 2: Run them, expect failures** on the new keys:
  `.venv/Scripts/python.exe -m pytest tests/engine/test_vehicle_file.py -q`.
- [ ] **Step 3: Implement** the keys in `parse_vehicle_file` with the existing helpers
  (`_positive`, `_unknown`, `_mapping`); positions may be negative or zero but must be finite.
- [ ] **Step 4: Failing form tests** in `test_vehicle_form.py`:
  - `test_the_model_fields_are_in_the_form`: labels `Torque per thrust [m]`,
    `Inertia xx [kg·m²]`, `Inertia yy [kg·m²]`, `Inertia zz [kg·m²]`; a rotor positions table
    with headers `x [m]` and `y [m]`.
  - `test_rotor_positions_round_trip`: loading the spec's example and saving it gives a file
    that `load_vehicle_file` reads back equal (as the existing round-trip test does).
  - `test_a_positions_count_that_differs_from_rotors_is_marked`: four rotors, three rows →
    `"rotor_positions" in form.problems()`, its message names `rotor_positions_m`, and Save is
    off.
- [ ] **Step 5: Implement** in `vehicle_form.py`: three `_Field`s
  (`inertia_kg_m2.xx` etc., `propulsion.torque_to_thrust_m`), an "Inertia" group, and a
  positions table built like the thrust-curve table, checked by the engine the same way (the
  table is its own single-key document; the count check needs `rotor_count`, so the whole-file
  check reports it under `"rotor_positions"`). `_ORDER` becomes `vehicle, type, mass_kg,
  inertia_kg_m2, reference_area_m2, propulsion, wing`; `_KNOWN` gains the new keys.
- [ ] **Step 6: Run both test files**, expect pass; then `tests/app` and `tests/test_cli.py`.
- [ ] **Step 7: Commit** `Model: vehicle file inertia, rotor positions and torque per thrust`.

### Task 2: Rotor geometry, signals and samples

**Files:**
- Create: `src/spectra_flight/engine/rotors.py`
- Create: `src/spectra_flight/engine/analyzers/model/__init__.py` (empty `ANALYZERS = []`
  until Task 6), `src/spectra_flight/engine/analyzers/model/samples.py`
- Modify: `src/spectra_flight/engine/topic_map.py`
- Test: `tests/engine/test_rotors.py`, `tests/engine/test_model_samples.py`,
  `tests/engine/test_topic_map.py`

**Interfaces:**
- Produces:
  - `class GeometryError(ValueError)`; `@dataclass(frozen=True, eq=False) class
    RotorGeometry: x: np.ndarray; y: np.ndarray; spin: np.ndarray; source: str` with
    `count` property; source `"log_parameters"` or `"vehicle_file"`.
  - `rotor_geometry(params: dict[str, float], data: VehicleData | None) -> RotorGeometry`.
  - Canonicals `angular_accel.{x,y,z}` ← `vehicle_angular_velocity.xyz_derivative[i]`,
    `hover_thrust` ← `hover_thrust_estimate.hover_thrust`, `hover_thrust.valid` ←
    `hover_thrust_estimate.valid`.
  - `@dataclass(frozen=True, eq=False) class ModelSamples`: `t (n,)`, `u (n, N)`,
    `w (n, 3)`, `wdot (n, 3)`, `f_z (n,)`, `w_z (n,)`, `voltage (n,) | None`,
    `stretch (n,) int`, `rate_hz: float`, `motor_rate_hz: float`, `dynamic: bool`,
    `dgyro_cutoff_hz: float | None`, `accel_cutoff_hz: float | None`, `w_z_source: str`
    (`"ground velocity"` or `"wind"`), `thr_mdl_fac: float`, `hover_thrust: float | None`
    (median of valid estimates in the kept spans).
  - `model_samples(ctx: AnalysisContext, wind_ne: tuple[float, float] | None = None)
    -> ModelSamples | None`; raises `NotApplicable` with the reason for: no
    `actuator_motors` (naming the PWM fallback as not usable), no angular velocity, a
    `GeometryError`.

- [ ] **Step 1: Failing geometry tests** (`test_rotors.py`): the SIH stock parameters
  (`CA_ROTOR_COUNT 4`, `PX/PY = ±1`, `KM = ±0.05`) give x, y of ±1 and spin of `sign(KM)`,
  source `log_parameters`; a vehicle file's positions replace x, y and set source
  `vehicle_file`, spin still from KM; `CA_ROTOR0_AX = 0.2` (11° tilt) raises `GeometryError`
  mentioning "tilted"; a vehicle file with 3 positions and `CA_ROTOR_COUNT 4` raises
  mentioning "rotor_positions_m"; no `CA_ROTOR_COUNT` raises mentioning it.
- [ ] **Step 2: Run, expect import failure.**
- [ ] **Step 3: Implement `rotors.py`** (tilt is the angle between `(AX, AY, AZ)` and
  `(0, 0, −1)`; missing `AX/AY/AZ` count as `(0, 0, −1)`).
- [ ] **Step 4: Failing sample tests** (`test_model_samples.py`) on `quad_hover_log()`
  (already logs `actuator_motors` at 250 Hz; add `xyz_derivative` to its angular velocity
  topic, filtered rate derivative, and `CA_ROTOR*` parameters to its params if absent):
  - samples lie inside the in-air spans less 3 s at each end and above the minimum height;
  - `u.shape[1] == 4` though the topic logs 12 controls;
  - a NaN injected into control 2 for 1 s drops those samples (none zero-filled);
  - a 0.2 s hole in `vehicle_angular_velocity` gives two stretch ids;
  - motors pinned at 1.0 for 0.1 s drop those samples, pinned for 0.03 s keep them;
  - `rate_hz = 50` gives `dynamic is False` and `motor_rate_hz ≈ 50`;
  - a log without `actuator_motors` raises `NotApplicable` whose reason names
    `actuator_motors`.
- [ ] **Step 5: Implement `model_samples`** reusing `drag.samples.min_height` and the
  `_common` helpers; `f_z` from `specific_force.z`, interpolated; `w_z` from the body-z
  component of `R_bnᵀ·(v − wind)`; cutoffs from `IMU_DGYRO_CUTOFF` and `IMU_ACCEL_CUTOFF`.
- [ ] **Step 6: Run** the three test files, expect pass.
- [ ] **Step 7: Commit** `Model: rotor geometry, signals and fit samples`.

### Task 3: The synthetic model flight

**Files:**
- Modify: `tests/synth.py`
- Test: `tests/engine/test_synth.py`

**Interfaces:**
- Produces: `MODEL_KNOBS: dict` and `model_flight_log(**overrides) -> FlightLog`
  (`TypeError` on an unknown knob, as `drag_flight_log`). Knobs and defaults:
  `t_max_n 5.0, mass_kg 1.0, a 0.3, thr_mdl_fac_param 0.3, volt_exp 1.0, v_start 16.8,
  v_end 14.8, voltage True, tau_m 0.04, tau_d 0.012, inertia (0.025, 0.028, 0.045),
  kappa 0.016, damping (0.8, 0.8, 0.5), mu_z 0.6, trim (0.3, -0.2, 0.1),
  positions ((0.2, 0.2), (-0.2, -0.2), (0.2, -0.2), (-0.2, 0.2)), spins (1, 1, -1, -1),
  rate_hz 250.0, motor_rate_hz 250.0, duration_s 300.0, doublets True, vertical_steps True,
  hover_thrust_error 0.0, dgyro_cutoff_hz 30.0, wdot_noise 0.5, fz_noise 0.3, seed 1`.
  `KM` is logged as `spin · 0.05` (PX4's allocation value, not κ).

- [ ] **Step 1: Failing truth tests** in `test_synth.py`:
  - the logged `xyz_derivative` equals the true ω̇ through a 2nd-order Butterworth at
    `dgyro_cutoff_hz` to within 4·`wdot_noise` RMS;
  - mean summed command over hover equals `f⁻¹(g·m / (N·T_max))` within 1 %;
  - attitude stays within 30° of level; altitude above 3 m between takeoff and landing;
  - the battery voltage falls from `v_start` to `v_end`, and `voltage=False` logs no
    `battery_status`;
  - `hover_thrust_estimate.hover_thrust` equals the true hover command times
    `1 + hover_thrust_error`.
- [ ] **Step 2: Implement `model_flight_log`.** Simulate at 1 kHz with the global model:
  rigid-body rotation `I·ω̇ = τ − D·ω` (diagonal; no gyroscopic term, matching the reduced
  form) plus trims, vertical channel `m·a_z` from thrust and `μ_z`, attitude kept level by a
  PD loop on attitude and an altitude loop on collective, the allocator inverting the global
  model's mixing. Doublets: 0.5 s each sign, on roll, pitch, yaw in turn every 6 s; vertical
  steps ±2 m every 20 s. Log at `rate_hz` / `motor_rate_hz` with the topic set the samples need
  (reuse the helpers that build `vehicle_status`, `vehicle_land_detected`,
  `vehicle_local_position`, `vehicle_attitude`).
- [ ] **Step 3: Run** `tests/engine/test_synth.py`, expect pass.
- [ ] **Step 4: Commit** `Model: synthetic model flight with known coefficients`.

### Task 4: The fit

**Files:**
- Create: `src/spectra_flight/engine/analyzers/model/fit.py`
- Test: `tests/engine/test_model_fit.py`

**Interfaces:**
- Consumes: `ModelSamples`, `RotorGeometry`.
- Produces:
  - `effective_command(u: np.ndarray, t: np.ndarray, stretch: np.ndarray, tau_d: float,
    tau_m: float) -> np.ndarray` (exact first-order discretisation per step, restarting at
    each stretch; the delay by interpolation in time).
  - `@dataclass(frozen=True, eq=False) class ModelFit`: `values: dict[str, float]`,
    `intervals: dict[str, tuple[float, float]]`, `r2: dict[str, float]` (keys `z, x, y,
    yaw`), `held: dict[str, str]` (coefficient → why it is not fitted), `trims:
    list[np.ndarray]`, `v_ref: list[float | None]`, `lag_split: bool`, `curves: dict[str,
    tuple[np.ndarray, np.ndarray, np.ndarray]]` (channel → (t, measured, predicted),
    filtered, for plots; first flight only).
  - Coefficient keys: `thrust_per_kg, a, c, tau_d, tau_m, lag_total, eff_x, eff_y, eff_z,
    damp_x, damp_y, damp_z, mu_z`.
  - `fit_model(flights: Sequence[tuple[ModelSamples, RotorGeometry]], *, bootstrap: int =
    BOOTSTRAP, seed: int = 0) -> ModelFit`.

- [ ] **Step 1: Failing tests** (`test_model_fit.py`), fits on `model_flight_log()` cached per
  module:
  - `test_coefficients_come_back_inside_their_intervals`: for every key, the true value
    (from the knobs: `thrust_per_kg = t_max_n/mass_kg`, `eff_x = t_max_n/inertia[0]`, …,
    `eff_z = t_max_n·kappa/inertia[2]`, `damp_x = damping[0]`, …) lies in its interval, and
    the value is within 5 % (lags within 5 ms);
  - `test_r2_is_high_on_the_default_flight`: every channel R² ≥ 0.8;
  - `test_without_voltage_c_is_held`: `voltage=False` → `"c" in held`, reason mentions
    "voltage"; constant voltage (`v_end = v_start`) → reason "did not change";
  - `test_a_narrow_command_range_holds_a`: `vertical_steps=False, doublets=False` →
    `held["a"]` mentions `THR_MDL_FAC`, `values["a"] == thr_mdl_fac_param`;
  - `test_low_rate_leaves_only_the_thrust_balance`: `motor_rate_hz=50` → held contains every
    rotational key and `tau_d`, `tau_m`; `thrust_per_kg` is still within 5 %;
  - `test_an_octorotor_with_coaxial_pairs_fits`: positions duplicated pairwise with opposite
    spins (8 rotors) → coefficients within 5 %;
  - `test_two_flights_share_coefficients_and_keep_their_trims`: two flights with different
    `trim` and `seed` → one `thrust_per_kg`, two trims each within 0.05 rad/s² of truth;
  - `test_bootstrap_zero_and_a_fixed_seed`: `bootstrap=0` gives intervals equal to the value;
    two runs with one seed give identical results;
  - `test_matched_filtering_matters`: fitting with the derivative filter switched off (a
    module-level flag the test monkeypatches) gives `eff_x` R² below the filtered fit's by at
    least 0.2 (pins the spike's finding).
- [ ] **Step 2: Run, expect import failure.**
- [ ] **Step 3: Implement** per the spec's "Model and fit": second-order sections from
  `scipy.signal.butter(..., output="sos")`; the derivative filter causal (`sosfilt`) at
  `dgyro_cutoff_hz`, applied to the prediction only; the common band zero-phase
  (`sosfiltfilt`) at `FIT_BAND_HZ` on both sides, per stretch; the specific-force
  prediction passes a causal 2nd-order low-pass at `accel_cutoff_hz` first when the log gives
  one; inner least squares with trims
  as per-flight indicator columns; outer Nelder–Mead on `(τ_d, τ_m, a, c)` from the best of a
  coarse grid, bounds by clipping; `a` fitted only when the summed command spans
  `A_MIN_SPAN·N` (else held at `samples.thr_mdl_fac`); `c` only with voltage that spans at
  least 2 %; block bootstrap over `BLOCK_S` blocks within stretches, restarting the outer
  search from the optimum; `lag_split` True when both `τ_d` and `τ_m` intervals are narrower
  than `LAG_SPLIT_MS`.
- [ ] **Step 4: Run** the test file, expect pass; time the default fit (target under 5 s;
  record it in the commit message).
- [ ] **Step 5: Commit** `Model: the fit with matched filtering and block-bootstrap
  intervals`.

### Task 5: Grades, excitation and the checks

**Files:**
- Create: `src/spectra_flight/engine/analyzers/model/grade.py`
- Test: `tests/engine/test_model_grade.py`

**Interfaces:**
- Consumes: `ModelFit`, `ModelSamples`.
- Produces:
  - `@dataclass(frozen=True) class CoefficientGrade: grade: str; reason: str | None`
    (`grade` one of `"A", "B", "C", "none"`).
  - `grade_fit(fit: ModelFit) -> dict[str, CoefficientGrade]` (same keys as `fit.values`;
    `lag_total` graded on the sum; `tau_d` and `tau_m` none with the spec's "fixes the total,
    not the split" reason when `not fit.lag_split`).
  - `WHAT_TO_FLY: dict[str, str]` keys `thrust_curve, roll, pitch, yaw, lag_split`, the
    spec's sentences.
  - `hover_command(thrust_per_kg: float, a: float, n_rotors: int) -> float` (inverse of `f`
    at `g / (N·thrust_per_kg)`; `G = 9.80665`).
  - `hover_check(fit: ModelFit, samples: ModelSamples, n_rotors: int) -> tuple[float,
    float] | None` (model's hover command, percent difference to `samples.hover_thrust`;
    None without an estimate).
  - `inertia(fit: ModelFit, mass_kg: float | None, geometry: RotorGeometry, kappa: float |
    None) -> dict[str, tuple[float | None, str]]` (`xx, yy, zz` → value or None and the
    reason).
  - `excitation(fit: ModelFit, samples: Sequence[ModelSamples], geometry: RotorGeometry) -> dict[str,
    float]`: `thrust` = summed-command spread (5th to 95th percentile) over `N`; `roll`,
    `pitch`, `yaw` = standard deviation of the axis's filtered torque regressor over the RMS of
    its filtered angular-acceleration residual at the optimum. Shown in the findings and
    stored per flight in the model file.

- [ ] **Step 1: Failing tests:** the default synthetic fit grades every coefficient A and its
  `excitation` is above that of `doublets=False` on every axis and above that of
  `vertical_steps=False` for thrust;
  `doublets=False` grades `eff_x, eff_y, eff_z, damp_*` none with the roll/pitch/yaw what-to-
  fly text; `hover_command(5.0, 0.0, 4) == pytest.approx(0.4903, abs=1e-4)`;
  `hover_command(5.0, 0.3, 4)` inverts `f`; `hover_thrust_error=0.2` → `hover_check` percent
  ≈ 20 (±2); `inertia` with mass 1.0, vehicle-file geometry and κ returns the knobs' inertia
  within 5 %; without κ, `zz` is None with "torque_to_thrust_m" in the reason; with
  log-parameter geometry the reason for `xx` says the positions come from the log's
  allocation parameters.
- [ ] **Step 2–4: Run (fail), implement, run (pass).**
- [ ] **Step 5: Commit** `Model: grades, what to fly, hover and inertia checks`.

### Task 6: The `model` analyzer

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/model/__init__.py`,
  `src/spectra_flight/engine/analyzers/__init__.py` (register after drag),
  `src/spectra_flight/engine/analyzers/base.py` (`AnalyzerOutput.model: dict | None`, merged
  like `proposals`), `src/spectra_flight/engine/results.py` (`JOBS` gains `"model"` after
  `"drag"`; `Results.model: dict | None = None`, written and read, validated as a mapping),
  `src/spectra_flight/engine/pipeline.py` (pass the block through)
- Test: `tests/engine/test_model.py`, `tests/engine/test_results.py`,
  `tests/app/test_findings_panel.py`

**Interfaces:**
- Consumes: Tasks 2, 4, 5.
- Produces: `ANALYZER = Analyzer("vehicle_model", "model", ("multicopter",), CANONICALS, run,
  MEASURES)`; finding ids `model.thrust, model.motor, model.roll, model.pitch, model.yaw,
  model.hover_check, model.inertia_check`; plot ids `model.rates` (three panels: measured and
  predicted angular acceleration per axis) and `model.thrust` (body-z specific force measured
  and predicted; summed command); derived signals `derived:model.<channel>.measured` and
  `.predicted`; the measures the spec lists; proposals `THR_MDL_FAC`, `MPC_THR_HOVER`;
  `output.model` = `{key: {"value", "interval", "grade", "source", "unit", "note"}}`.

- [ ] **Step 1: Failing tests** (`test_model.py`, on `analyze_log(model_flight_log(),
  vehicle_data=...)`):
  - findings present with job `model`, all `info`; `model.thrust` detail contains the thrust
    per kg to 2 significant figures and, with mass 1.0, newtons;
  - `results.model["eff_x"]["grade"] == "A"`, `["source"] == "identified"`;
  - measures `model.thrust_per_kg` within 5 % and `model.inertia_xx` within 5 % with a
    vehicle file giving mass and positions, absent without mass;
  - proposals `THR_MDL_FAC ≈ 0.3` (±0.05) and `MPC_THR_HOVER` = the hover command (±0.01);
    with `doublets=False, vertical_steps=False` no `THR_MDL_FAC` proposal and a note why;
  - `hover_thrust_error=0.2` → `model.hover_check` is a warning; a measured inertia 30 % off
    → `model.inertia_check` warning;
  - a vehicle file with 3 positions → `not_applicable` entry for `vehicle_model` whose reason
    names `rotor_positions_m`, and the drag and tuning findings are still there;
  - a fixed-wing synthetic log → not applicable as not a multicopter;
  - `quad_hover_log()` (no doublets) → rotational findings say what to fly.
- [ ] **Step 2: Failing results and app tests:** a results file with a `model` block round-
  trips; a file without one reads with `model is None`; the findings panel shows a "Model"
  group after "Drag".
- [ ] **Step 3: Implement**; the plots use the derived signals from `fit.curves`.
- [ ] **Step 4: Run** the three test files, then the public-log tests
  (`tests/engine/test_pipeline.py`, `tests/engine/test_sitl_logs.py`): the existing 2 s budget
  per public log must hold; if the model analyzer breaks it, cap the bootstrap for `analyze`
  at what fits and record the number.
- [ ] **Step 5: Full suite**, expect pass. **Commit** `Model: the model analyzer, its
  findings, plots, measures and proposals`.

### Task 7: The model file and `spectra-flight model`

**Files:**
- Create: `src/spectra_flight/engine/model_file.py`,
  `src/spectra_flight/engine/analyzers/model/build.py`
- Modify: `src/spectra_flight/engine/pipeline.py` (`build_context`),
  `src/spectra_flight/cli.py` (the `model` subcommand)
- Test: `tests/engine/test_model_file.py`, `tests/test_cli.py`

**Interfaces:**
- Produces:
  - `class ModelFileError(ValueError)`; `MODEL_FORMAT = "spectra-flight-model"`,
    `MODEL_VERSION = 1`.
  - `@dataclass(frozen=True) class Coefficient: value: float | None; unit: str; grade: str;
    source: str; interval: tuple[float, float] | None = None; note: str = ""`; sources
    `identified, measured, vehicle_file, log_parameter, default, not_determined`.
  - `@dataclass(frozen=True) class ModelFile: vehicle: str; type: str; engine_version: str;
    created: str; flights: list[dict]; geometry: dict; coefficients: dict[str,
    Coefficient]; not_modelled: list[str]`.
  - `write_model_file(model: ModelFile, path: Path) -> None`; `read_model_file(path: Path)
    -> ModelFile`.
  - `pipeline.build_context(log: FlightLog, vehicle_data: VehicleData | None = None) ->
    AnalysisContext`.
  - `build_model(paths: Sequence[Path], vehicle_data: VehicleData | None, progress:
    Callable[[str, float], None] | None = None) -> tuple[ModelFile, list[str]]` (the model
    and its warnings); raises `ModelBuildError` (a `ValueError` naming the log and the
    reason). With two or more logs it also fits each log alone and warns for every shared
    coefficient whose single-log interval does not overlap the joint one.
  - CLI: `spectra-flight model LOG [LOG ...] --out FILE [--vehicle FILE] [--mass-kg KG]
    [--quiet]`.

- [ ] **Step 1: Failing file tests:** write then read gives an equal `ModelFile`; the written
  text has the keys in the spec's order; `format` other than `spectra-flight-model`, `version`
  2, a coefficient without `unit`, an unknown `source` each raise `ModelFileError` naming the
  key; a `not_determined` coefficient has `value: null` and a non-empty note.
- [ ] **Step 2: Failing build and CLI tests:**
  - `build_model` takes paths, so the tests monkeypatch `pipeline.load_ulog` to return
    synthetic `FlightLog`s by path (placeholder files on disk give the hashes);
  - the built model's `thrust_per_kg` is within 5 % and its flights list has both logs with a
    `sha256` of the file bytes;
  - two flights with different `t_max_n` (5.0 and 6.0) give a warning naming the second log
    ("its own fit disagrees with the joint one"), printed by the CLI on stderr; two flights
    of one vehicle give none;
  - the drag coefficients are `not_determined` with the drag job's reason for the model
    flights (they fly no drag legs); with a `drag_flight_log()` among the logs they come from
    the drag fit (grade A or B);
  - CLI: exit 0 and the file exists; `--quiet` prints only the path; one log that does not
    exist → exit 2, stderr names it, no file written; a log of a fixed-wing → exit 2 naming
    it; `--mass-kg` without `--vehicle` gives `thrust_max` in N.
- [ ] **Step 3: Implement.** `build_model` loads each log with the analyzers' topics, builds
  its context, collects samples (after a drag fit per log to get the wind when graded A or B),
  fits all flights with `fit_model`, grades, and fills every coefficient including mass
  (source `vehicle_file` or `override`), inertia (per `inertia()`), κ from the vehicle file
  (`measured`), the drag coefficients, and `not_modelled` from the spec's non-goals.
- [ ] **Step 4: Run** both test files, then the full suite.
- [ ] **Step 5: Commit** `Model: the model file and spectra-flight model`.

### Task 8: SIH runs, acceptance and the record

**Files:**
- Modify: `examples/sitl-gate/fly.py` (`--pattern model`), `examples/sitl-gate/README.md`,
  `README.md` ("Vehicle model (multicopter)" section; "What works today"; "What does not work
  yet")
- Create: `examples/sitl-gate/params/model-changed.params`,
  `examples/sitl-gate/vehicles/sih-stock.yaml`, `examples/sitl-gate/vehicles/sih-changed.yaml`,
  `docs/design/2026-11-22-vehicle-model-multicopter-record.md`
- Test: `tests/engine/test_sitl_logs.py`

**Interfaces:**
- Consumes: everything above. SITL runs go to `spike/sitl-logs/model-stock` and
  `spike/sitl-logs/model-changed` (`FLY_ARGS="--pattern model"`, `VEHICLE=` the matching file).

- [ ] **Step 1: The flight pattern.** `fly.py --pattern model`: take off to 10 m, hover 10 s,
  then in offboard attitude-rate mode with thrust: doublets of 0.5 s each sign on roll, pitch
  and yaw rate (amplitude enough to reach 20° on roll and pitch), five of each; vertical steps
  by thrust ±15 % for 1 s; return to position mode, land. About 5 minutes.
- [ ] **Step 2: The parameter and vehicle files** per the spec (changed: `SIH_T_MAX 7`,
  `SIH_IXX 0.04`, `SIH_IYY 0.05`, `SIH_IZZ 0.06`, `SIH_Q_MAX 0.15`, `SIH_T_TAU 0.08`; vehicle
  files with `mass_kg` = `SIH_MASS`, positions at `±SIH_L_ROLL`/`±SIH_L_PITCH` in the
  airframe's `CA_ROTORn` order and signs, `torque_to_thrust_m = SIH_Q_MAX/SIH_T_MAX`).
- [ ] **Step 3: Fly both runs** with `examples/sitl-gate/run_sitl.sh` (about 15 minutes
  each; background them).
- [ ] **Step 4: Acceptance tests** in `test_sitl_logs.py`, skipped when the runs are absent,
  each reading truth from the log's own `SIH_*` parameters: the spec's tolerances (5 %
  effectiveness and thrust per kg, 10 % inertia, 30 % damping, lag sum within 10 ms, `a`
  within 0.05 of 0, `c` held or its interval holding 0), the changed run's coefficients differ
  from stock by the parameter ratios within those tolerances, and `stock-1` (no doublets)
  gives `thrust_per_kg` within 5 % with the rotational parts graded what they grade (pin the
  observed grades).
- [ ] **Step 5: Run** the acceptance tests; when a tolerance fails, find the cause before
  touching a tolerance, and record any ruling as R-n in the record, as the drag record did.
- [ ] **Step 6: Public-log smoke:** `spectra-flight analyze` on the seven public logs;
  record per log what the model job reported, the hover check's percent, and the time.
- [ ] **Step 7: Docs:** README sections; the record (what was built, the numbers, calls to
  review, not done and open); update the main design's order-of-work line only if a duration
  or scope changed.
- [ ] **Step 8: Full suite**, then **commit** `Model: SIH runs, acceptance tests and the
  record`.
