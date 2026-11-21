# Drag, multicopter, Part 1 (engine): implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** From an ordinary multicopter log, fit EKF2's drag model with a steady wind solved
jointly, grade the result, propose `EKF2_*` drag parameters, and prove it on synthetic logs and
PX4 SIH.

**Architecture:** A vehicle data file (`engine/vehicle_file.py`) reaches the analyzers through
`AnalysisContext.vehicle_data`. A new job package, `engine/analyzers/drag/`, splits the work
into four modules:

- `samples.py`: log to fit samples;
- `fit.py`: pure numerics, variable projection over the wind, block-bootstrap intervals;
- `grade.py`: the grade;
- `__init__.py`: findings, measures, plots and proposals.

Plots over airspeed reuse the non-time panel path that `"lag"` uses.

**Tech Stack:** Python 3.10+, NumPy, SciPy (`optimize.lsq_linear`, `optimize.minimize`),
PyYAML, pyulog. For the SITL example only: Docker, PX4 v1.15.4 SIH, MAVSDK 3.17.4.

**Spec:** `docs/design/2026-11-21-drag-multicopter.md` (binding), Part 1 only: the
power curve and the app form are later plans.

## Global Constraints

- **Code rules:**
  - The engine never imports the app.
  - Canonical names go through `engine/topic_map.py`.
  - ruff clean.
  - No new package dependencies.
  - Tools run through `.venv/Scripts/python.exe`.
  - Commit only the files a task names, never `git add -A`.
- **Compatibility:**
  - `SCHEMA_VERSION` stays 1. `vehicle_file` and `proposals` are optional additions, as
    `checks` was.
  - Exit codes are unchanged: 0, 1, 2 (usage, input, check-file or vehicle-file error), 3.
- **Drag model**, in EKF2's exact form, per body axis i ∈ {x, y}:
  `a_i = b_i − ½·ρ·k_eff·u_i·|u| − μ·√(ρ/1.225)·u_i`. Here:
  - `k_eff = |(k_x·u_x, k_y·u_y)| / |(u_x, u_y)|`, `k_i = 1/BCOEF_i`, `μ = MCOEF`, and `b_i`
    is the bias;
  - `u = R_bnᵀ·(v − (w_n, w_e, 0))`, with `|u|` its 3D norm;
  - `a` is the body specific force.
  - *2026-11-22, final review (R-25, R-26):* PX4 v1.15.4 `src/modules/ekf2/EKF/drag_fusion.cpp`
    (`Ekf::fuseDrag`) takes `|u|` as `rel_wind_body.norm()`, the 3D body norm; this
    constraint said "the norm of the body-frame horizontal pair", which was wrong. It also
    blends BCOEF_X and _Y into `k_eff` for both axes whenever both are above 1, which they
    always are once proposed; this constraint had `k_i` per axis. The fit takes
    `(k_x, k_y) = κ·(cos φ, sin φ)` with φ searched with the wind.
- **Drag findings and measures:**
  - Every drag finding is in job `drag` and is `info`, except the two warnings the spec names
    (`drag.ekf2` mismatch, `drag.tilt_check` disagreement).
  - No default drag checks.
  - Every drag measure has `selection="flight"`.
- **Not separated:** with low yaw spread the wind is "not separated from sensor bias" and the
  grade is at most C. The words "assumed calm" are never used.
- **Proposals:** `EKF2_*` values are proposed only at grade A or B.
- **Tests:** the full suite takes about 5 minutes (`.venv/Scripts/python.exe -m pytest -q`).
  Public logs are in `spike/logs/`, SITL logs in `spike/sitl-logs/`.

## Review Focus

1. **A slow or hovering flight** (all seven public logs). It gets `drag.not_measured` with the
   reason and the flying advice. No numbers, no exception, and it runs fast (no bootstrap).
   Pinned in Task 4 (`test_public_logs_are_not_measured`).
2. **A log without `vehicle_air_data.rho` or without `vehicle_acceleration`.** It falls back
   to ρ = 1.225 or to `sensor_combined`, the grade drops to at most B, and the finding says
   why. Pinned in Task 3 (`test_density_and_accel_sources_cap_the_grade`).
3. **A NaN or a gap in velocity or attitude mid-flight** (an EKF reset). The samples around it
   are dropped, never interpolated across the gap. Pinned in Task 2
   (`test_gaps_are_not_bridged`).
4. **A vehicle file given for a fixed-wing log, or a check file naming another vehicle.** Each
   gives a warning finding, and the analysis still runs. Pinned in Task 1
   (`test_mismatches_warn`).
5. **`--mass-kg` without `--vehicle`.** It works: CdA appears and Cd does not, with the missing
   field named. Pinned in Task 1 (`test_mass_without_file`) and Task 4
   (`test_outputs_follow_vehicle_data`).

---

### Task 1: The vehicle data file

**Files:**
- Create: `src/spectra_flight/engine/vehicle_file.py`
- Modify: `src/spectra_flight/engine/analyzers/base.py` (`AnalysisContext`),
  `src/spectra_flight/engine/pipeline.py` (`analyze_log`, `analyze`),
  `src/spectra_flight/engine/results.py` (`Results.vehicle_file`), `src/spectra_flight/cli.py`
- Test: `tests/engine/test_vehicle_file.py`, `tests/test_cli.py`

**Interfaces:**
- Produces:
  - `VehicleFileError(ValueError)`.
  - `@dataclass(frozen=True) VehicleData` with fields: `vehicle: str = ""`,
    `type: str | None = None`, `mass_kg: float | None = None`,
    `mass_source: str | None = None` (`"file"` | `"override"`),
    `area_front_m2 / area_side_m2 / area_top_m2: float | None = None`,
    `rotor_count: int | None = None`, `prop_diameter_m: float | None = None`,
    `thrust_curve: tuple[tuple[float, float], ...] = ()`, `wing_area_m2`, `wing_span_m`,
    `source: str = ""`.
  - `load_vehicle_file(path: Path) -> VehicleData`.
  - `with_mass(data: VehicleData | None, mass_kg: float) -> VehicleData`. It sets
    `mass_source="override"`, and makes a bare `VehicleData` when `data` is None.
  - `as_results_block(data: VehicleData) -> dict` gives
    `{"file", "vehicle", "mass_kg", "mass_source", "values": {...every non-None field}}`.
  - `AnalysisContext.vehicle_data: VehicleData | None = None`.
  - `analyze_log(..., vehicle_data=None)` and `analyze(..., vehicle_data=None)`.
  - `Results.vehicle_file: dict | None = None`.
  - CLI: `analyze --vehicle FILE --mass-kg X`.

- [ ] **Step 1: Write the failing tests** in `tests/engine/test_vehicle_file.py`:
  - `test_loads_the_design_example`: the YAML block of the main design's "Vehicle data file"
    section, written to `tmp_path`, loads to `mass_kg == 2.10`, `area_front_m2 == 0.045`,
    `prop_diameter_m == 0.254`, and `thrust_curve[1] == (0.5, 7.4)`.
  - `test_every_field_is_optional`: `vehicle: x` alone loads with every value None.
  - `test_rejects`, parametrized. Each case raises `VehicleFileError` whose message names the
    key:
    - an unknown key `mas_kg`;
    - `mass_kg: -1`;
    - `mass_kg: heavy`;
    - `reference_area_m2: {front: 0}`;
    - `thrust_curve: [{throttle: 0.5}]`;
    - `type: blimp`;
    - a YAML syntax error;
    - a file that is not a mapping.
  - `test_mass_without_file`: `with_mass(None, 1.5)` gives `mass_kg == 1.5` and
    `mass_source == "override"`.
  - `test_mismatches_warn`. `analyze_log(synth.quad_hover_log(vehicle_type=2),
    vehicle_data=VehicleData(type="multicopter"))` holds a `warning` finding
    `summary.vehicle_file.type`. A check set with `vehicle="a"` and a vehicle file with
    `vehicle: b` give `summary.vehicle_file.name`.

  In `tests/test_cli.py`:
  - `test_vehicle_file_errors_exit_2`: a bad file exits 2, with stderr naming the key.
  - `test_vehicle_block_in_results`: `--vehicle f --mass-kg 1.7` gives `results.vehicle_file`
    with `mass_kg == 1.7` and `mass_source == "override"`.

- [ ] **Step 2: Run them and see them fail**

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_vehicle_file.py tests/test_cli.py -q`

  Expected: FAIL (`ModuleNotFoundError: spectra_flight.engine.vehicle_file`).

- [ ] **Step 3: Implement**

  - **Keys** follow the design's YAML: `vehicle`, `type`, `mass_kg`,
    `reference_area_m2: {front, side, top}`,
    `propulsion: {rotor_count, prop_diameter_m, thrust_curve}`, `wing: {area_m2, span_m}`.
  - **Allowed `type` values:** `vehicle.VEHICLE_CLASSES`.
  - **Mismatch findings** are added in `analyze_log` after `run_analyzers`, in job `summary`,
    level `warning`:
    - `summary.vehicle_file.type`: the file's `type` against `vehicle.vehicle_class` (skipped
      when either is unknown);
    - `summary.vehicle_file.name`: when the check set and the file both name a vehicle and
      the names differ.
  - **CLI:** `CLI --mass-kg` without `--vehicle` uses `with_mass(None, x)`.
    `VehicleFileError` joins the exit-2 errors.
  - **Results:** `Results.vehicle_file = as_results_block(data)` when there is data.
  - **Reader:** `read_results` accepts the key being absent.

- [ ] **Step 4: Run Task 1's tests and the whole suite**

  Run: `.venv/Scripts/python.exe -m pytest -q`

  Expected: all pass, and `levels_*.json` are unchanged.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/vehicle_file.py src/spectra_flight/engine/analyzers/base.py src/spectra_flight/engine/pipeline.py src/spectra_flight/engine/results.py src/spectra_flight/cli.py tests/engine/test_vehicle_file.py tests/test_cli.py
git commit -m "Drag: the vehicle data file, --vehicle and --mass-kg"
```

### Task 2: Drag signals, fit samples, and the synthetic drag flight

**Files:**
- Modify: `src/spectra_flight/engine/topic_map.py`, `tests/synth.py`
- Create: `src/spectra_flight/engine/analyzers/drag/__init__.py` (empty `ANALYZERS = []` for
  now), `src/spectra_flight/engine/analyzers/drag/samples.py`
- Test: `tests/engine/test_drag_samples.py`, `tests/engine/test_synth.py`

**Interfaces:**
- Produces:
  - **Canonical names:**
    - `specific_force.{x,y,z}`: candidates `vehicle_acceleration.xyz[i]`, then
      `sensor_combined.accelerometer_m_s2[i]`;
    - `air.rho` ← `vehicle_air_data.rho`;
    - `wind.north` and `wind.east` ← the estimator's `wind` topic. Field names are taken from
      PX4 v1.15.4 `msg/Wind.msg` and recorded in the table's comment.
  - **`DragSamples`**, a frozen dataclass:
    - `t`, `v_ned (n,3)`, `r_bn (n,3,3)` (body to NED), `yaw`, `f_xy (n,2)` (body specific
      force x and y), `f_z`, `rho (n)`, `tilt`;
    - `rho_source: "logged" | "default"`, `accel_source: "vehicle_acceleration" |
      "sensor_combined"`;
    - `stretches: list[tuple[float, float]]` (the in-air pieces kept);
    - `autopilot_wind: np.ndarray | None` (n,2), and `wind_fusion: "airspeed" | "drag" | None`.
  - **`prepare_samples(ctx: AnalysisContext) -> tuple[DragSamples | None, str]`.** Returns the
    samples, or None and the reason.
  - **Constants in `samples.py`:**
    - `FIT_RATE_HZ = 10.0`;
    - `EDGE_TRIM_S = 3.0`;
    - `MIN_HEIGHT_M = 3.0`, used without a propeller diameter, else `2 × prop_diameter_m`
      (but at least 1.0);
    - `MAX_RATE_RAD_S = 1.0`;
    - `GAP_S = 0.5`: a velocity or attitude gap longer than this splits a stretch.
  - **`synth.drag_flight_log(**overrides) -> FlightLog`.** It takes:
    - `bcoef=(40.0, 50.0)`, `mcoef=0.15`, `wind_ne=(3.0, -2.0)`, `wind_turn_deg=0.0` (the
      direction rotates linearly over the flight);
    - `bias_xy=(0.0, 0.0)`, `board_tilt_deg=0.0` (rotates the accelerometer about body y);
    - `rho=1.18`, `log_rho=True`, `accel_topic="vehicle_acceleration"`;
    - `speeds=(3, 6, 9, 12)`, `yaws_deg=(0, 90, 180, 270)`;
    - `noise=0.15` (m/s², white, at 100 Hz);
    - `params={}` (merged into `FlightLog.params`), `autopilot_wind=None` (`"airspeed"` |
      `"drag"`: adds a `wind` topic carrying the true wind, and the matching
      `EKF2_ARSP_THR` / `EKF2_DRAG_CTRL`);
    - `seed=1`.

- [ ] **Step 1: Write the failing tests**

  `tests/engine/test_synth.py::test_drag_flight_specific_force_is_the_drag`: on the noiseless
  flight (`noise=0`), `f_xy` equals the model's `a_i` (computed from the true `u`) within
  1e-3 m/s².

  `tests/engine/test_drag_samples.py`:
  - `test_samples_keep_the_legs`: every kept time is above 3 m and away from takeoff and
    landing. The kept yaws cover the four values within 2°.
  - `test_gaps_are_not_bridged`: NaNs in `vehicle_local_position.vx` over 2 s mid-flight
    split one stretch into two, and no sample lies within 0.25 s of the gap.
  - `test_fallbacks`:
    - without `vehicle_air_data`, `rho_source == "default"` and `rho == 1.225`;
    - with `accel_topic="sensor_combined"`, `accel_source == "sensor_combined"`.
  - `test_hover_has_reason`: `quad_hover_log()` (no legs) still returns samples. Speed
    judgments belong to the grade, so the only None reasons are "no in-air time above N m",
    "no attitude" and "no specific force".
  - `test_autopilot_wind`: `autopilot_wind="drag"` sets `wind_fusion == "drag"` and fills
    `autopilot_wind`.

- [ ] **Step 2: Run them and see them fail**

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_drag_samples.py tests/engine/test_synth.py -q`

  Expected: FAIL (`AttributeError: drag_flight_log`).

- [ ] **Step 3: Implement `drag_flight_log`.** The attitude comes from force balance, so that
  the body x and y specific force is exactly the drag. Per sample at 100 Hz:

```python
# v(t): smooth legs (cosine ramps 2 s, 5 s steady) per (yaw, line N-S/E-W, speed, out/back),
# 10 m height, constant-velocity transits between legs at 2 m/s; yaw slews between blocks.
a_kin = d/dt v                                  # NED
for _ in range(3):                              # fixed point: drag depends on the attitude
    u = R.T @ (v - wind)                        # body air velocity (z part ignored by drag)
    d_body = model(u, rho)                      # (dx, dy, 0) from the global model
    f_ned = a_kin - g_ned                       # g_ned = (0, 0, 9.80665)
    thrust_dir = -(f_ned - R @ d_body); thrust_dir /= |thrust_dir|   # body -z in NED
    R = attitude_from(thrust_dir, yaw)          # body z = -thrust_dir, heading = yaw
specific_force_body = R.T @ f_ned + bias + noise   # x,y equal d_body + bias by construction
```

  The log also carries `vehicle_status` (rotary wing, OFFBOARD, armed), `vehicle_land_detected`,
  `vehicle_local_position` (50 Hz), `vehicle_attitude` and `vehicle_acceleration` (100 Hz), and
  `vehicle_air_data` (10 Hz). `board_tilt_deg` rotates the measured specific force about body
  y before the bias is added.

- [ ] **Step 4: Implement the canonical names and `prepare_samples`.**
  - Take in-air spans from `_common.air(ctx)`. Trim `EDGE_TRIM_S` from each end and keep
    height above takeoff (−z relative to the first in-air sample) ≥ the minimum height.
  - Resample to `FIT_RATE_HZ`. Specific force is the mean of the raw samples in each bin;
    velocity and attitude are interpolated.
  - Drop bins with |angular rate| > `MAX_RATE_RAD_S`, where the rate is from
    `rate.*.measured` when present.
  - Split at gaps.
  - `wind_fusion` reads `EKF2_ARSP_THR > 0`, then `EKF2_DRAG_CTRL > 0`, from `log.params`.

- [ ] **Step 5: Run them and see them pass**

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_drag_samples.py tests/engine/test_synth.py tests/engine/test_topic_map.py -q`

  Expected: PASS.

- [ ] **Step 6: Commit**

```bash
git add src/spectra_flight/engine/topic_map.py src/spectra_flight/engine/analyzers/drag/ tests/synth.py tests/engine/test_drag_samples.py tests/engine/test_synth.py
git commit -m "Drag: fit samples, drag signals and a synthetic drag flight"
```

### Task 3: The fit and the grade

**Files:**
- Create: `src/spectra_flight/engine/analyzers/drag/fit.py`,
  `src/spectra_flight/engine/analyzers/drag/grade.py`
- Test: `tests/engine/test_drag_fit.py`

**Interfaces:**
- Consumes: `DragSamples` from Task 2.
- Produces:
  - **`DragFit`**, a frozen dataclass:
    - `k (2,)`, `mcoef`, `bias (2,)` (None in offset mode), `offset (2,)` (None unless offset
      mode);
    - `wind_ne (2,) | None`, `wind_mode: "solved" | "autopilot" | "not_separated"`;
    - `interval: dict[str, tuple[float, float]]` (95 %; keys `k_x k_y mcoef wind_n wind_e
      bias_x bias_y`);
    - `resolved: dict[str, bool]` for `k_x`, `k_y`;
    - `predicted (n,2)`, `residual_rms`, `r2` (on `f_xy` minus its mean);
    - `yaw_spread` = `1 − |mean(exp(iψ))|` over samples with airspeed > 2 m/s;
    - `airspeed_p95 (2,)` (|u_x|, |u_y|);
    - `wind_windows: list[tuple[float, float, float, float]]` (t0, t1, w_n, w_e),
      `wind_changing: bool`.
  - **`fit_drag(s: DragSamples, *, bootstrap: int = 100, seed: int = 0) -> DragFit`.**
  - **`@dataclass(frozen=True) Grade`:**
    - `letter: "A" | "B" | "C" | "none"`, `score: int` (3 / 2 / 1 / 0);
    - `limiting: str` (the part that set it), `parts: dict[str, str]` (part → letter);
    - `reason: str` (one plain sentence for the finding).
  - **`grade(fit: DragFit, s: DragSamples) -> Grade`.**
  - **Constants in `fit.py`:** `SEPARATION_SPREAD = 0.25`, `BLOCK_S = 10.0`, `WINDOW_S = 120.0`,
    `WIND_CHANGE_MS = 1.0`.
  - **Constants in `grade.py`:** each starts at the value below, and the tests pin outcomes,
    not values.

| Part | A | B | C | none |
|---|---|---|---|---|
| speed (max of `airspeed_p95`) | ≥ 8 m/s | ≥ 5 | ≥ 3 | < 3 |
| wind (`wind_mode`, `wind_changing`) | solved and steady, or airspeed | solved and changing | not separated | — |
| interval (relative half-width, `mcoef` and resolved `k`) | ≤ 15 % | ≤ 30 % | ≤ 60 % | more |
| residual (`r2`) | ≥ 0.8 | ≥ 0.6 | ≥ 0.3 | less |
| density (`rho_source`) | logged | default | — | — |
| accel (`accel_source`) | vehicle_acceleration | sensor_combined | — | — |

- [ ] **Step 1: Write the failing tests** in `tests/engine/test_drag_fit.py`. All use
  `prepare_samples` on `synth.drag_flight_log`:
  - `test_recovers_the_truth`: on the default flight, `BCOEF_x`, `BCOEF_y` and `MCOEF` are each
    within 10 % of `(40, 50, 0.15)` and inside their intervals. The wind is within 0.3 m/s of
    `(3, -2)`, and the grade is A.
  - `test_board_tilt_is_a_bias`: `board_tilt_deg=1` gives `bias_x` within 0.03 of
    `9.80665·sin(1°)`. The coefficients are still within 10 %.
  - `test_one_yaw_is_not_separated`: `yaws_deg=(0,)` gives
    `wind_mode == "not_separated"`, `bias is None`, the grade at most C, and `limiting == "wind"`.
  - `test_turning_wind_lowers_the_grade`: `wind_turn_deg=120` gives `wind_changing` and the
    grade B or lower.
  - `test_linear_only_drag_is_not_resolved`: `bcoef=(1e9, 1e9)` with `mcoef=0.3` gives
    `resolved == {k_x: False, k_y: False}` and `mcoef` within 10 %. The grade is A or B, so an
    unresolved term does not count.
  - `test_slow_flight_is_none`: `speeds=(1, 2)` gives the grade `none` with `limiting == "speed"`.
  - `test_density_and_accel_sources_cap_the_grade`: `log_rho=False` or
    `accel_topic="sensor_combined"` gives at most B, and the limiting part is named.
  - `test_autopilot_wind_used_only_with_airspeed`:
    - `autopilot_wind="airspeed"` gives `wind_mode == "autopilot"`;
    - `"drag"` gives `"solved"`.
  - `test_fit_time`: the default flight (about 520 s) fits in under 10 s with
    `bootstrap=100`.

- [ ] **Step 2: Run them and see them fail**

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_drag_fit.py -q`

  Expected: FAIL (`ModuleNotFoundError`).

- [ ] **Step 3: Implement `fit_drag`.**
  - **Inner solve:** for a fixed wind, stack the x and y rows into one bounded linear
    least-squares problem (`scipy.optimize.lsq_linear`). The columns are
    `[−½ρ·u_x|u|, 0, −√(ρ/1.225)·u_x, 1, 0]` and `[0, −½ρ·u_y|u|, −√(ρ/1.225)·u_y, 0, 1]`.
    The bounds are `k ≥ 0`, `μ ≥ 0`, and the biases free.
  - **Outer solve:** `minimize(method="Nelder-Mead")` over `(w_n, w_e)`, starting from 0 and
    from the four compass points at 5 m/s. Keep the best.
  - **Offset mode:** when `yaw_spread < SEPARATION_SPREAD`, fix the wind at 0 and report the
    free constants as `offset`.
  - **Autopilot mode:** with `wind_fusion == "airspeed"`, use the autopilot's time-varying wind
    and skip the outer solve.
  - **Intervals:** a moving-block bootstrap over `BLOCK_S` blocks of each stretch, with
    `bootstrap` resamples. Each resample is warm-started at the optimum, and its outer solve
    starts from the optimum only. The 2.5 / 97.5 percentiles give the interval.
  - **Resolved:** `k_i` is resolved when its interval's lower end > 0.
  - **Wind steadiness:** re-solve only the wind, with the coefficients held, on consecutive
    `WINDOW_S` windows whose own `yaw_spread ≥ SEPARATION_SPREAD`. `wind_changing` is set when
    any window differs from the global wind by more than `WIND_CHANGE_MS` and by more than its
    own bootstrap half-width.

- [ ] **Step 4: Implement `grade`.** Each part gives a letter, and the result is the worst of
  them. `limiting` is the first part, in table order, that has the worst letter. `reason`
  names the part and its number: "airspeed reached only 2.1 m/s".

- [ ] **Step 5: Run them and see them pass**

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_drag_fit.py -q`

  Expected: PASS. If a threshold has to move, move the constant, and note the change in the
  Task 7 record.

- [ ] **Step 6: Commit**

```bash
git add src/spectra_flight/engine/analyzers/drag/fit.py src/spectra_flight/engine/analyzers/drag/grade.py tests/engine/test_drag_fit.py
git commit -m "Drag: EKF2-form fit with a jointly solved wind, intervals and grade"
```

### Task 4: The drag analyzer: findings, measures and plots over airspeed

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/drag/__init__.py`,
  `src/spectra_flight/engine/analyzers/__init__.py` (`ALL` gains `*drag.ANALYZERS`),
  `src/spectra_flight/engine/results.py` (`PANEL_X` gains `"airspeed"`),
  `src/spectra_flight/app/plot_panel.py` (`_X_LABELS["airspeed"] = "airspeed (m/s)"`),
  `tests/engine/data/levels_public_logs.json`, `tests/engine/data/levels_synth.json`
- Test: `tests/engine/test_drag.py`, `tests/app/test_plot_panel.py`

**Interfaces:**
- Consumes: `prepare_samples`, `fit_drag`, `grade`, and `AnalysisContext.vehicle_data`.
- Produces:
  - **Analyzer:** `ANALYZER = Analyzer("drag_fit", "drag", ("multicopter",), CANONICALS, run,
    MEASURES)`.
  - **Finding ids:** `drag.fit`, `drag.body.x`, `drag.body.y`, `drag.momentum`,
    `drag.not_measured`.
  - **Measures:**
    - `drag.bcoef_x`, `drag.bcoef_y` (kg/m²), `drag.mcoef` (1/s);
    - `drag.cda_x_m2`, `drag.cda_y_m2`, `drag.cd_x`, `drag.cd_y`;
    - `drag.wind_speed_ms`, `drag.airspeed_max_ms`, `drag.fit_rms_ms2`;
    - `drag.grade` (score).
  - **Derived signals** (`derived:` prefix):
    - `drag.f_x.measured`, `drag.f_x.predicted`, `drag.f_y.measured`, `drag.f_y.predicted`,
      `drag.airspeed` (time series);
    - `drag.curve_x.binned`, `drag.curve_x.fitted`, `drag.curve_y.binned`,
      `drag.curve_y.fitted` (`t` = airspeed along that axis, signed, sorted).

- [ ] **Step 1: Write the failing tests** in `tests/engine/test_drag.py`:
  - `test_registered_for_multicopters_only` and
    `test_the_job_is_registered_and_its_measures_declared`, copying the pattern of
    `test_commands.py`.
  - `test_default_flight`: on `drag_flight_log()`:
    - `drag.fit` has value `3` (grade A) and a detail naming the wind (speed and direction it
      comes from) and "solved";
    - `drag.body.x` has value ≈ 40 (±10 %), unit `kg/m²`;
    - `drag.momentum` has value ≈ 0.15;
    - all levels are `info`;
    - every measure name is in the catalogue.
  - `test_outputs_follow_vehicle_data`:
    - with `VehicleData(mass_kg=2.0, area_front_m2=0.05)`: `drag.cda_x_m2 ≈ 2.0/40` and
      `drag.cd_x ≈ (2.0/40)/0.05`, and `drag.cd_y` is absent, with the `drag.body.y` detail
      naming `reference_area_m2.side`;
    - with `with_mass(None, 2.0)`: CdA is present and Cd is absent.
  - `test_large_bias_names_board_alignment`: `board_tilt_deg=1` gives a `drag.fit` detail
    containing "SENS_BOARD". The threshold is |bias| > 0.1 m/s², about 0.6°. The default
    flight's detail does not contain it.
  - `test_unresolved_body_drag`: `bcoef=(1e9, 1e9)` gives a `drag.body.x` detail containing
    "not resolved at the speeds flown (above", and the measure `drag.bcoef_x` is absent.
  - `test_slow_flight_says_what_to_fly`: `speeds=(1, 2)` gives only `drag.not_measured`, whose
    detail contains "nose first" and "two perpendicular lines", and no `drag.*` measures.
  - `test_public_logs_are_not_measured`: every public log has `drag.not_measured` at `info`
    and no other `drag.*` finding. The run time of `drag_fit` on each is under 2 s.
  - `test_plots`:
    - `drag.fit`'s plot has time panels for measured and predicted x and y with airspeed;
    - `drag.body.x`'s plot has one panel with `x == "airspeed"`, whose derived signals exist
      in `derived`.

  In `tests/app/test_plot_panel.py`: `test_airspeed_panel_is_not_linked_to_time`, copying the
  `"lag"` test.

- [ ] **Step 2: Run them and see them fail**

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_drag.py tests/app/test_plot_panel.py -q`

  Expected: FAIL.

- [ ] **Step 3: Implement `run`.**
  - **No numbers:** when the samples are None or the grade is `none`, give one
    `drag.not_measured` finding: the reason, then "To measure drag, fly straight legs at
    several speeds, out and back on two perpendicular lines, nose first, on a calm day, above
    10 m." Do not raise `NotApplicable`: the finding is the answer.
  - **Otherwise** give `drag.fit` (value = score, unit "", window = the samples' hull), and
    `drag.body.x`, `drag.body.y` and `drag.momentum`, each with its interval in the detail.
  - **CdA and Cd:** CdA = `mass_kg / BCOEF`, and Cd = CdA / `area_front_m2` (x) or
    `area_side_m2` (y).
  - **Drag in N** at 5 and 10 m/s is `½·1.225·CdA·V² + mass·μ·V`, and appears only with mass.
  - **Unresolved BCOEF:** it is shown as "not resolved at the speeds flown (above N kg/m²)",
    with N = 1/`interval["k_i"][1]`, and no measure is published.
  - **Binned curves:** 0.5 m/s bins with at least 20 samples each.
  - **Levels:** put the new findings in `levels_public_logs.json` and `levels_synth.json`. The
    synthetic quad hovers, so it gets `drag.not_measured: info`. Add these keys by hand, one
    per log entry: no other key may change.

- [ ] **Step 4: Run the full suite**

  Run: `.venv/Scripts/python.exe -m pytest -q`

  Expected: all pass. The diff of the two pin files adds only `drag.*` keys.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/analyzers/drag/__init__.py src/spectra_flight/engine/analyzers/__init__.py src/spectra_flight/engine/results.py src/spectra_flight/app/plot_panel.py tests/engine/data/levels_public_logs.json tests/engine/data/levels_synth.json tests/engine/test_drag.py tests/app/test_plot_panel.py
git commit -m "Drag: the drag_fit analyzer, its measures and plots over airspeed"
```

### Task 5: Proposed EKF2 parameters

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/base.py` (`AnalyzerOutput.proposals`, and
  `_merge` raises on a repeated name), `src/spectra_flight/engine/results.py`
  (`Results.proposals: dict[str, float] | None = None`), `src/spectra_flight/engine/pipeline.py`,
  `src/spectra_flight/engine/analyzers/drag/__init__.py`, `src/spectra_flight/cli.py`
  (`format_results`), `README.md`
- Test: `tests/engine/test_drag.py`, `tests/test_cli.py`

**Interfaces:**
- Produces:
  - The `drag.ekf2` finding.
  - `results.proposals`, e.g. `{"EKF2_BCOEF_X": 40.0, "EKF2_BCOEF_Y": 50.0, "EKF2_MCOEF":
    0.15, "EKF2_DRAG_CTRL": 1}`.
  - `EKF2_LIMITS: dict[str, tuple[float, float]]` in `drag/__init__.py`, copied from PX4
    v1.15.4's EKF2 parameter definitions (file and line recorded in a comment).

- [ ] **Step 1: Write the failing tests** in `tests/engine/test_drag.py`:
  - `test_proposal_at_a_or_b`: the default flight's proposals are rounded:
    - BCOEF to 3 significant figures, MCOEF to 0.01;
    - `EKF2_DRAG_CTRL` is 1;
    - each value is clamped into `EKF2_LIMITS`.
  - `test_no_proposal_below_b`: `yaws_deg=(0,)` (grade C) gives `proposals` empty and a
    `drag.ekf2` detail saying why.
  - `test_unresolved_proposes_the_upper_limit`: `bcoef=(1e9, 1e9)` proposes
    `EKF2_LIMITS["EKF2_BCOEF_X"][1]`, and the detail says why.
  - `test_mismatch_warns_only_with_drag_fusion_on`. With
    `params={"EKF2_DRAG_CTRL": 1, "EKF2_BCOEF_X": 100, "EKF2_BCOEF_Y": 100,
    "EKF2_MCOEF": 0.15}`, `drag.ekf2` is a `warning` (100 > 2 × 40). With `EKF2_DRAG_CTRL: 0`,
    the same values give `info`.
  - `test_unresolved_mismatch_compares_with_the_bound`: on the linear-only flight, a flown
    `EKF2_BCOEF_X` under half the bound warns, and one above it does not.
  - `test_autopilot_wind_shown_with_drag_fusion`: `autopilot_wind="drag"` gives a `drag.fit`
    detail containing both the solved and the autopilot's wind.

  In `tests/test_cli.py`, `test_report_prints_param_set_lines`: the report of a drag-flight
  results file contains `param set EKF2_MCOEF 0.15` under a heading "Proposed parameters".

- [ ] **Step 2: Run them and see them fail.** Then implement, then run them and see them pass.

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_drag.py tests/test_cli.py -q`

  Expected: PASS.

- [ ] **Step 3: Write the README section.** Add "Drag (multicopter)", following the commands
  section's style. It covers:
  - what to fly;
  - `--vehicle` and `--mass-kg`, with the vehicle file format;
  - the grade, and what "not separated from sensor bias" means;
  - pasting the `param set` lines.

- [ ] **Step 4: Run the full suite and ruff**

  Run: `.venv/Scripts/python.exe -m pytest -q && .venv/Scripts/python.exe -m ruff check src tests`

  Expected: all pass, ruff clean.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/analyzers/base.py src/spectra_flight/engine/results.py src/spectra_flight/engine/pipeline.py src/spectra_flight/engine/analyzers/drag/__init__.py src/spectra_flight/cli.py README.md tests/engine/test_drag.py tests/test_cli.py
git commit -m "Drag: proposed EKF2 drag parameters and the mismatch warning"
```

### Task 6: The tilt cross-check

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/drag/__init__.py`
- Create: `src/spectra_flight/engine/analyzers/drag/tilt.py`
- Test: `tests/engine/test_drag.py`

**Interfaces:**
- Consumes: `DragSamples`, `DragFit`.
- Produces:
  - `tilt_check(s: DragSamples, fit: DragFit) -> TiltCheck | None`.
  - `@dataclass(frozen=True) TiltCheck`: `agreement_pct`, `interval_pct (lo, hi)`,
    `samples: int`.
  - The `drag.tilt_check` finding.

- [ ] **Step 1: Write the failing tests:**
  - `test_tilt_check_agrees`: on the default flight, the agreement is within 10 % and the
    level is `info`.
  - `test_tilt_check_flags_a_scaled_accelerometer`: the synthetic flight with the specific
    force scaled by 1.5 (a new override, `accel_scale=1.5`) gives a `warning`. The tilt sees
    the true drag and the fit sees 1.5×.
  - `test_tilt_check_absent_without_steady_level_flight`: with `speeds=(3,)` and legs of 2 s
    steady, the finding is absent and nothing raises.

- [ ] **Step 2: Implement.**
  - **Steady level samples:** |kinematic acceleration| < 0.3 m/s², |climb rate| < 0.3 m/s,
    and rotation rate below `MAX_RATE_RAD_S`.
  - **Drag from tilt:** horizontal drag per unit mass is `g·tan(tilt)`, along the horizontal
    air-velocity direction, from `R_bn` and `v − wind`.
  - **Drag from the fit:** the fit's prediction at the same samples.
  - **Agreement:** the median ratio, minus 1, in %.
  - **Interval:** a bootstrap over blocks, as in Task 3.
  - **Level:** `warning` when the interval excludes 0 and |agreement| > 20 %.

  Add `accel_scale` to `drag_flight_log`.

- [ ] **Step 3: Run them and see them pass**

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_drag.py -q`

  Expected: PASS.

- [ ] **Step 4: Commit**

```bash
git add src/spectra_flight/engine/analyzers/drag/ tests/synth.py tests/engine/test_drag.py
git commit -m "Drag: the tilt cross-check"
```

### Task 7: SIH drag runs, acceptance, and the record

**Files:**
- Modify: `examples/sitl-gate/fly.py` (`--pattern gate|drag`), `examples/sitl-gate/run_sitl.sh`
  (`FLY_ARGS` env passed to `fly.py`; the analysis gets `--vehicle` when `VEHICLE` is set),
  `examples/sitl-gate/README.md`, `tests/engine/test_sitl_logs.py`
- Create: `examples/sitl-gate/params/drag_kdv015.params` (`SIH_KDV 0.15`, `SIH_MASS 1.0`),
  `examples/sitl-gate/params/drag_kdv030.params` (`SIH_KDV 0.30`, `SIH_MASS 1.0`),
  `docs/design/2026-11-21-drag-multicopter-record.md`

**Interfaces:**
- Consumes: everything above. The runs land in `spike/sitl-logs/drag-kdv015/` and
  `spike/sitl-logs/drag-kdv030/`.

- [ ] **Step 1: Add the drag pattern to `fly.py`.**
  - Take off to 15 m.
  - Fly offboard `VelocityNedYaw` legs at 2, 4, 6, 8 and 10 m/s, out and back, on the N–S
    line, then the E–W line.
  - Each leg is 6 s at speed, with a 2 s hold between legs.
  - The whole set is flown at yaw 0, 90, 180 and 270°.
  - Then return and land.

  The default pattern stays the gate flight, unchanged.

- [ ] **Step 2: Fly both runs locally.**

```bash
FLY_ARGS="--pattern drag" ./examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/drag_kdv015.params spike/sitl-logs/drag-kdv015
FLY_ARGS="--pattern drag" ./examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/drag_kdv030.params spike/sitl-logs/drag-kdv030
```

  Expected: both logs exist, and `check_params` passes.

- [ ] **Step 3: Write the acceptance tests** in `tests/engine/test_sitl_logs.py`. They skip
  when the logs are absent. Per run:
  - `drag.mcoef` is within 10 % of `SIH_KDV / SIH_MASS / √(ρ̄/1.225)`, where ρ̄ is the mean
    logged rho;
  - `drag.body.x` and `drag.body.y` say "not resolved";
  - `drag.wind_speed_ms < 0.5`;
  - |bias| < 0.1 m/s²;
  - the grade is A or B, and `proposals["EKF2_MCOEF"]` is present.

  Also, `stock-2` (the gate flight) gives a result or `drag.not_measured`, and never an error.

- [ ] **Step 4: Run them and see them pass**

  Run: `.venv/Scripts/python.exe -m pytest tests/engine/test_sitl_logs.py -q`

  Expected: PASS, not skipped.

- [ ] **Step 5: Write the record.** Include:
  - the SITL README section;
  - the record, in the style of `2026-11-21-commands-job.md`:
    - what was built;
    - the SIH numbers;
    - every threshold that moved from this plan's starting values;
    - the PX4 limits used;
    - "Not done, and open": Part 2 power curve, Part 3 app form, a real flight, and vertical
      drag.

- [ ] **Step 6: Run the full suite and ruff**

  Run: `.venv/Scripts/python.exe -m pytest -q && .venv/Scripts/python.exe -m ruff check src tests`

  Expected: all pass, ruff clean.

- [ ] **Step 7: Commit**

```bash
git add examples/sitl-gate/fly.py examples/sitl-gate/run_sitl.sh examples/sitl-gate/README.md examples/sitl-gate/params/drag_kdv015.params examples/sitl-gate/params/drag_kdv030.params tests/engine/test_sitl_logs.py docs/design/2026-11-21-drag-multicopter-record.md
git commit -m "Drag: SIH drag runs, acceptance tests and the record"
```
