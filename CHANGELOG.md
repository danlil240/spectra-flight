# Changelog

All notable changes to `spectra-flight` are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project
adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

Changes of 2026-12-25. `benchmarks/baseline.json` and `benchmarks/BASELINE.md` were regenerated
from this code on the i9 the same day (all three suites, 8 synthetic seeds, 60 bootstrap draws).
Details and open points are in the
[roadmap](docs/plans/2026-12-13-dynamics-and-identification-roadmap.md), section "Wiring and
estimation fixes (2026-12-25)".

### Added
- **Transport delay `tau_d` in simulation and MATLAB/Simulink export.** `Physical` carries
  `tau_d_s` and `tau_m_s`. `MulticopterDynamics` and the VTOL hover rotors keep the pure motor
  lag as the ODE state, and `simulate()` delays the motor commands by `tau_d` with linear
  interpolation, holding `u(0)` until `t = tau_d`. The MATLAB export writes `p.tau_d` and
  `build_<name>_simulink.m` wires a Transport Delay block. A direct call to
  `<name>_dynamics.m` expects an input that is already delayed.
- **`servo_lag` in simulation, linearization and MATLAB export.** When a fixed-wing or VTOL
  cruise model holds `servo_lag > 0`, the dynamics add three first-order surface states
  (`delta_a`, `delta_e`, `delta_r`). The state dimension goes from 13 to 16 for fixed-wing and
  from `13 + N` to `13 + N + 3` for VTOL. Trim, `linearize_reduced` and `analyze_modes` carry
  them. With `servo_lag` absent or 0 the dimensions are unchanged.
- **Per-axis over-damping guard in the output-error refinement** (`MAX_OE_R2_DROP = 0.05`). When
  the refinement raises an axis's damping and its training acceleration `R²` falls more than
  0.05 below the Level-1 value while staying above the 0.15 floor, that axis's damping,
  effectiveness, speed stability and trims are bisected back toward Level-1 until the drop is
  within 0.05. The model's warnings say which axis was bounded and from what value.
- **Validation states an unresolved delay split.** When a model file holds `lag_total` without
  `tau_d` and `tau_m`, `nuisance.tau_d.source` reads
  `split unresolved: lag_total taken as first-order motor lag`.

- **An inertia from an assumed thrust curve says so.** When `a` is held (not fitted), every derived
  inertia in the findings and the model file notes that it can be 25 % or more off, and the
  warning about a difference from `inertia_kg_m2` names the assumed curve as a possible cause.

### Changed
- **`not_modelled` follows the fit.** A multicopter or VTOL model file no longer lists "rotor
  inertia" when `yaw_inertia` is identified, or "asymmetric motor response" when `tau_m_up` and
  `tau_m_down` are identified. "gyroscopic terms" stays listed.
- **An unresolved delay split is kept, ungraded.** When `lag_total` is graded and the intervals
  of `tau_d` and `tau_m` are too wide to split, the model file now keeps the fitted `tau_d` and
  `tau_m` with `grade: none` and `source: held`, provided `tau_m > 2 ms`. Validation, simulation
  and the exports then use the same split the fit used. Before, they took `lag_total` as one
  first-order lag.
- **The thrust curve from `esc_status` RPM is fitted on `omega^2`.** With a command span wide
  enough, `omega_max_rad_s` and `a` come from a non-negative fit of
  `omega^2 = c1 u + c2 u^2`. Before, a concave quadratic in `omega` could be extrapolated to
  `u = 1` and give a wrong `omega_max`. `sitl:vtol_sih` thrust bias goes from `-29.6 %` to
  `-8.1 %`.
- **Strict validation keeps the model's fixed-wing trim on unseen flights.** It uses the median
  trim of the fitted flights, scaled to the reference airspeed, where it used zero before.
  Nothing is fitted on the scored flight. The trim source reads `model file (median)`. Strict
  roll / pitch error goes from `16.2 / 93.9 %` to `11.2 / 60.3 %` on `sitl:fw_sih` and from
  `64.7 / 166.5 %` to `15.5 / 50.7 %` on `sitl:vtol_sih`.
- **Gazebo time constants include `tau_d`** when the model has separate spin-up and spin-down
  lags: `timeConstantUp = tau_m_up + tau_d`, `timeConstantDown = tau_m_down + tau_d`.
- **Linearized `A` and `B` hold the motor lag without the delay** when the model has a split.
  The delay is a pure input delay of `tau_d` that the user adds in loop analysis.
- **Effect of the over-damping guard and the lag fixes on the benchmark.**
  `real:eschmann_holdout_65` damping goes from `3.39 / 3.67` to `1.96 / 1.82 1/s` (roll /
  pitch). Its strict error rises from `70.5 / 53.4 / 92.9 %` to `83.1 / 61.1 / 92.8 %`, and its
  conditional error goes from `55.8 / 45.0 / 90.5 %` to `57.0 / 42.2 / 90.4 %`. The higher strict
  error is accepted, because the old damping hid a trim shift between flights.
  `sitl:gazebo_x500` is unchanged, and `sitl:sih_stock` moves from `14.6 / 8.3 / 5.2 %` to
  `14.4 / 8.2 / 5.2 %`.

### Fixed
- **`tau_d` was dropped when the model had asymmetric motor lag.** `dynamics.py` and the MATLAB
  and Gazebo exports took `tau_m_up` and `tau_m_down` alone. When the split is not in the model
  file, `physical()` now takes `tau_d = lag_total - (tau_m_up + tau_m_down) / 2`.
- **The core matrices lost the control paths that go through motor or servo states.** `B_core`
  was zero for those inputs, so `spectra-flight stability` reported a controllable multicopter as
  rank-deficient, and would have done the same for a fixed-wing model with `servo_lag`. The
  9-state core now takes these lags at their steady-state gain.
- **The VTOL Simulink builder left out the motor delay.** `build_<name>_simulink.m` now delays the
  lift-rotor commands by `p.hover.tau_d`. Surface, pusher and tilt commands are not delayed.
- **The VTOL export views dropped optional coefficients** (`tau_m_up`, `tau_m_down`,
  `yaw_inertia`, `speed_x_vx`, `speed_y_vy`, `servo_lag`).
- **The delay and lag search could stay at `tau_m = 0`.** `_outer_fit` warm-starts from a nearby
  optimum. When that start is far from the coarse-grid optimum, it now also searches from the
  grid optimum and keeps the lower cost. Reported on the Eschmann logs: `[63, 64, 66]` goes from
  `40.2 ms` delay and `0 ms` lag to `26.5 ms` and `17.3 ms`.
- **The motor lag read short on flights without rate setpoints.** The rate loop feeds gyro noise
  back into the commands, which biases the lag of the axes fitted by least squares, and they share
  one lag with the thrust. The total lag now comes from the thrust channel, which is in no rate
  loop, when that channel fixes it well and all channels together fit a shorter one. Synthetic
  flights with a true lag of `52 ms` go from `48.5-50.3 ms` to `51.7-52.2 ms`. Fits with usable
  setpoints are unchanged, and so is every benchmark case.

## [0.3.1] - 2026-12-21

### Added
- **ESC RPM telemetry ingestion, direct motor ID, and health checks (M6.3):**
  - Reads `>= 50 Hz` `esc_status` per-motor RPM, voltage, current, and temperature using
    `actuator_function` slot mapping and per-ESC fresh timestamp extraction (`esc_motor.py`).
  - Directly identifies transport delay `tau_d`, asymmetric motor lag (`tau_m_up`, `tau_m_down`),
    and the `u -> omega` curve, with `omega^2` thrust/torque regressors in `fit.py`, a
    `MIN_ESC_RPM_LAG_S = 3 ms` guard rejecting un-lagged simulator command-echoes (e.g., Gazebo
    `gz_bridge`), and `summary.esc_dropouts` / `summary.esc_rpm_tracking` health checks.
- **Closed-loop 2SLS rate-setpoint IV and gated `servo_lag` for fixed-wing & VTOL cruise:**
  - Added Cragg-Donald-gated two-stage least squares IV with block-sum bootstrap and
    `min(R²_iv, R²_rate)` grading to `fixed_wing.py`, improving `sitl:fw_sih` roll hold-out error
    from `19.62% / 15.75%` (C/C) to `16.23% / 11.17%` (A/A) and identifying pitch across both
    `sitl:fw_sih` and `sitl:vtol_sih`.
  - Added gated first-order `servo_lag` identification (`FW_OPTIONAL_COEFFICIENTS = ("servo_lag",)`),
    applied in `predict_fw` and persisted in model files.
- **Gated angular-momentum rotor spin-up yaw inertia (M4.5):**
  - Identifies optional `yaw_inertia` ($J_r \omega_{\max} / I_{zz}$, `rad/s`) via a gated yaw-only
    output-error probe integrated without differentiation ($h = r - k_{\text{spin}} M_{\text{spin}}$),
    wired end-to-end through `ModelFile`, `validation.py`, `Physical`, `dynamics.py`, and MATLAB
    exports (GNU Octave `< 1e-11` exact).
  - Cuts `sitl:gazebo_x500` strict 1 s yaw hold-out error from `8.45%` to `3.24%` (`2.80%`
    conditional), stays silent on zero-inertia `sitl:sih_stock` (`5.20%`), and improves real
    quadrotor yaw accuracy (`eschmann_holdout_65`, `mc_sysid`, and excited yaw `R²: 0.37 -> 0.87`).

### Changed
- **Default `R²`-guarded Level-2 output-error refinement:** enabled by default (`refine_oe=True`,
  `use_fit_priors=True`, `--refine-oe` / `--no-refine-oe` CLI, checked by default in the GUI;
  skipped on `esc_rpm` fits), with an acceleration `R²` collapse guard that keeps the Level-1 fit
  if a valid rotational channel drops below `0.15`. Cuts `sitl:gazebo_x500` strict pitch error from
  `34.68%` to `18.5%`, `real:eschmann_holdout_65` from `128.3 / 94.3 / 101.2%` to
  `70.5 / 53.4 / 92.9%`, and `real:mc_sysid` from `65.8 / 85.5 / 90.7%` to `33.9 / 46.6 / 82.6%`.
- **Faster output-error refinement (`3.7–17.4×` speedup):** decimates high-rate shooting segments
  to `max_rate_hz=100.0` with step-averaged motor commands, 2nd-order exponential midpoint
  integration, `(tau_d, tau_m_up, tau_m_down)` torque caching, and per-axis damping factor caching.

### Fixed
- **Multicopter & Gazebo accuracy:** normalized `SIM_GZ_EC_MIN` motor floor, added gated
  cross-axis speed stability (`speed_x_vx`, `speed_y_vy`), mean-preserving asymmetric motor lag
  probing, `damp=0` consistency refit when unconstrained damping is negative, hover-retaining `z`
  weights, yaw-only exclusion in per-log delay search, zero-weight trim preservation in OE, and
  tightened rigid-body coupling gates (`COUPLING_MIN_DR2`, `COUPLING_MAX_UNCONSTRAINED`).
- **Fixed-wing & PX4 compatibility:** added PX4 v1.12 `actuator_controls_0` fallback,
  `CA_SV_CS*_TYPE=15` single-channel aileron mapping, causal `IMU_DGYRO_CUTOFF` matched filtering,
  `NaN` stopped-motor glide detection, fixed-wing airframe classification guard (`CA_AIRFRAME=1` /
  `is_vtol=0` overriding stale `vehicle_type=1`), and cleaner IV weak-instrument / all-NaN airspeed
  diagnostics.
- **CI Octave job:** install `pytest` without `pytest-qt` in the headless GNU Octave workflow.

## [0.3.0] - 2026-12-18

### Added
- **Unified 6-DOF dynamics engine (`engine/dynamics.py`):** authoritative Python 6-DOF nonlinear
  dynamics for multicopters, fixed-wing aircraft, and component-based VTOLs (including tailsitter
  90° frame rotation), RK4 simulation, and GNU Octave export verification (`pytest -m octave`,
  < 1e-9 relative error across 200 random states for all vehicle types and VTOL subtypes, plus a
  dedicated Octave CI job).
- **Automatic trim, 3-parameter attitude linearization & stability analysis (`engine/stability.py`,
  `spectra-flight stability`):** equilibrium trim solver (hover, cruise, climb, coordinated turn
  in wind), 3-parameter attitude-error linearization `(A, B)`, modal decomposition & classification
  (refusing Dutch roll/spiral when sideslip derivatives are absent), controllability rank, Bode /
  disk stability margins, LQR synthesis, JSON output (`--out`/`--json`), and linearized `p.linear`
  matrices exported directly in MATLAB `_params.m`.
- **Extended fixed-wing aerodynamics & component-based VTOL transition:** wind-aware air-relative
  angle of attack and sideslip (`engine/air_velocity.py`), evidence-gated 6-component lateral and
  longitudinal derivatives (`CL_q`, `CL_de`, `CD_beta`, `CY_*`, `Cl_*`, `Cn_*`), continuous
  component-based VTOL transition (rotor slipstream + post-stall wing/tail strips) in Python and
  as `--vtol-model component` in `--to matlab` (keeping `--vtol-model blended` as default).
- **Higher-fidelity multicopter identification & observability:**
  - Multi-flight motor lag identification with per-flight transport delays (`tau_d_per_flight`),
    shared motor lag (`tau_m`), BIC-gated asymmetric spin-up/spin-down lag (`tau_m_up`, `tau_m_down`),
    and lag diagnostics (`lag_diagnostics.py`).
  - Rigid-body Euler cross-coupling (`coupling.py`) projected onto the physical inertia manifold.
  - Level-2 multiple-shooting nonlinear output-error refinement (`spectra-flight model --refine-oe`).
  - Parameter observability diagnostics (scaled sensitivity SVD, Fisher information, joint
    bootstrap correlation matrix, excitation SNR) and short-flight IV/CI calibration.
  - Strict vs. conditional validation modes (`--mode strict|conditional`, `--wind`) with
    multi-horizon (1, 2, 5, 10 s) rate errors and structured nuisance provenance.
- **3-tier regression benchmark suite & baseline (`benchmarks/baseline.json`,
  `scripts/benchmark_regression.py`):** synthetic ground-truth, SITL (SIH + Gazebo x500), and real
  flight logs (Eschmann 2024 + public PX4 logs) with CI baseline comparison (`--baseline
  benchmarks/baseline.json --fail-on-regression`).
- **Pre-flight vehicle model assembly (`spectra-flight preflight`) & dynamic propulsion (M6.1–6.2):**
  - Assemble exportable SIH/Gazebo/MATLAB models from hardware catalog specs before first flight.
  - Expanded built-in propulsion catalog across multicopter, fixed-wing, and VTOL hardware.
  - APC `.dat` importer now preserves full advance-ratio curves (`C_T(J)`, `C_Q(J)`) as
    `advance_curve`, `spectra-flight catalog solve --airspeed` solves cruise equilibrium and
    zero-thrust pitch speed `V_0`, and fixed-wing / VTOL models support airspeed-dependent pusher
    thrust (`pusher_v_zero_m_s`) in Python and MATLAB exports.
- **Desktop GUI (`spectra-flight-app`) catch-up:** added `--refine-oe` toggle in **Identify
  vehicle model**, strict/conditional mode & wind inputs in **Validate model**, VTOL MATLAB
  blended/component selector in **Export model**, and new **Tools → Assemble pre-flight model...**
  and **Tools → Trim & stability analysis...** dialogs.
- **Flights in logs without arming or land detector data:** the flight is now found from the
  motor commands and the height, and the summary says so. Such logs used to
  be reported as having no flight, and `spectra-flight model` refused them. Nothing is inferred
  for a log that starts with its motors already running.
- **Speed stability in the multicopter model:** roll and pitch now include the moment of the air
  flowing across the rotors (`speed_x`, `speed_y`). Without it, a strong moment turns the fitted
  rate damping negative. It needs a flight that moves at several m/s: the fit keeps as much of it
  as the logs support, and when they do not show it the fit is the same as before. The
  MATLAB/Simulink export includes it. SIH and Gazebo have no place for it, and their manifests
  list it as dropped. The multicopter model job takes longer, up to
  three times as long on a short log.

### Changed
- **`analyze` now fits the multicopter model on the whole flight at the full rate**, as
  `spectra-flight model` does, instead of on at most 240 s at 100 Hz. Damping and yaw are more
  accurate. A long flight takes longer, up to about a minute. `--fit fast`, or **File → Fast model
  fit** in the app, gives the old quick fit.
- **Model files are now version 3**, with the two new coefficients. Versions 1 and 2 still read,
  validate and export as before. Earlier releases cannot read version 3 files.
- **Held-linear thrust curve grading (M4.0d):** when motor command span is below `0.40` and the
  thrust curve `a` is held rather than fitted, `thrust_per_kg` is now capped at grade C with an
  explicit note (instead of grading A/B as if the curve were known).

### Fixed
- **Gazebo fixed-wing export pitch & yaw stiffness (M1.5):** horizontal and vertical tail
  `AdvancedLiftDrag` surfaces now receive calibrated `CLa` from identified `pitch_alpha`
  (`M_alpha`) and `cn_beta` (`N_beta`) while reducing wing `CLa` by `(S_ht / S) * CLa_ht` to keep
  total aircraft lift slope exact, with honest manifest notes when omitted or clamped.
- **Logs with both motor commands and PWM outputs:** when `actuator_motors` logged fewer outputs
  than the code asked for, the missing ones were read from `actuator_outputs` (PWM, in
  microseconds, on another clock). Finding a flight without arming data then failed, and the
  vertical drag fit and the crash model check could mix the two. Motor commands now come from
  one topic only; a lift motor that topic lacks makes the vertical drag fit say so.
- **Trim in a turn with wind** (`stability.solve_trim`): a steady turn was solved as steady
  over the ground, so a constant wind changed the bank, pitch and controls of the same
  air-relative turn (a 5 m/s wind took a 0.50 rad bank to 0.38). It is now solved as steady
  in the air. Nothing in the engine calls it in a turn yet.
- **Benchmark comparison (`scripts/benchmark_regression.py --baseline`)** compared only the
  synthetic summary, so a regression on a real or SITL flight, a case that stopped running or a
  metric that came back empty all passed. It now compares every case's metrics too:
  - a metric or case missing from a suite that ran counts as a regression;
  - a suite the candidate did not run is listed as not run, neither passed nor failed;
  - real and SITL delays (`lag_total_ms`, `tau_m_ms`), which have no truth, are flagged when they
    move more than 5 ms either way.
  The Markdown report adds a per-case table.
- **Per-flight transport delays are kept in the model file.** When the logs' delays differ, the
  multicopter fit takes one per flight, but the file kept only the shared `tau_d`. Each fitted
  flight now carries its own `tau_d_s`, and validating a flight of the model predicts it with
  that delay; a new flight takes the shared one. The validation report says which it used.
  Releases before this one cannot read a file that has `tau_d_s`.
- **Strict validation of fixed-wing and VTOL models** no longer fits anything on the flight it
  scores. Fixed-wing ignored `--mode strict` and estimated each trim the model file lacks on the
  scored flight. VTOL did the same for its hover and cruise trims and V_ref, solved the hover
  drag's wind and accelerometer bias there, and ignored `--wind`. A missing trim is now 0 in
  strict mode and V_ref comes from the model file, as for multicopters. The report lists each of
  these terms and where it came from. Strict fixed-wing and VTOL errors on a new flight are now
  larger and honest; expect the pitch error to rise most, since part of its trim belongs to the
  airframe.
- **Strict validation without a V_ref in the model file** no longer normalises the battery
  voltage by the scored flight's own median: the voltage compensation is switched off instead.
- **`model --refine-oe`:**
  - A refined coefficient's interval, fit quality (R², residual RMS), curves and bootstrap draws
    now follow the refined value; before, the Level-1 ones were kept, so a refined value could
    sit outside its own interval. The interval keeps the Level-1 width about the refined value;
    when the refinement leaves the Level-1 interval, the coefficient says so and is graded C.
  - The refinement is used only when its solver converged and it lowered the trajectory cost;
    otherwise the Level-1 fit is kept with a warning.
  - Excitation weights apply per axis. A flight that only excites yaw now refines yaw (it was
    dropped), and a flight gated out of an axis adds nothing to that axis's residuals.
  - A model with asymmetric motor lag is refined with that lag, the one the saved model and
    validation use, rather than with a symmetric one.
- **Fixed-wing and VTOL model files written before the extended aerodynamic derivatives**
  (cd_beta, cl_q, cy_*, roll_beta, ...) load again, with those coefficients not determined.
  Before, reading them failed with `coefficients.cd_beta is missing`.
- **Multicopter model intervals** now always hold the fitted value. The delay's could miss it by a
  few microseconds, or by milliseconds on a log the model fits badly.

## [0.2.3] - 2026-12-13

### Fixed
- **MATLAB/Simulink export, fixed-wing and VTOL cruise:** the identified rate damping was added
  instead of subtracted, so roll, pitch and yaw rates were amplified rather than damped. Regenerate
  fixed-wing and VTOL exports made with `--to matlab` before this fix. Multicopter exports and the
  VTOL hover damping were not affected.

## [0.2.2] - 2026-12-13

### Fixed
- Fixed a startup crash on PySide6 6.10.2 when adding the Timeline and Signals toggles
  to the View menu. The main window now keeps the original menu alive.
- Disabled mouse-wheel scroll picking (`NoWheelComboBox`) on propulsion catalog and vehicle form
  dropdowns so scrolling the Vehicle form never accidentally changes selected hardware or type.

### Added
- **Engineer-first desktop UX & offline guidance (`spectra-flight-app`):**
  - Offline 3-tab **Quick Guide & Shortcuts** dialog (`Workflow`, `Shortcuts & Controls`,
    `Vehicle & Propulsion`, plus online docs link), bound to `F1` and the toolbar **Help** button.
  - Welcome screen 3-step workflow strip, **Vehicle & Propulsion** quick action, and **Quick Guide
    & Shortcuts** footer button.
  - Contextual empty-state hints in **Findings**, **Timeline**, and **Signals** panels before a
    flight log is loaded.
  - Main toolbar **Vehicle** action, descriptive tooltips across toolbar & header config chips,
    and quick-action popup menus when clicking the `Checks:`, `Vehicle:`, or `Model:` chips.
  - Guided **Vehicle File Form** with intro strip, per-section unlock hints, **Propulsion**
    promoted under **Vehicle**, realistic placeholders, PX4 FRD `CA_ROTORn` coordinate reminder,
    and smart **Wing** visibility (hidden for multicopters unless populated).
- **Spec-driven Propulsion Hardware Catalog Picker (`catalog_browser.py`, `propulsion_builder.py`):**
  - One-click **Bench combo** quick picker with smart power-pack handling (keeps compatible
    batteries within ±15%, sets nominal cells or exact bench voltage such as `47.0 V` without
    spurious out-of-range warnings).
  - Tabbed, searchable, numeric-sortable **Propulsion Hardware Catalog** browser dialog
    (**Bench Combos**, **Motors**, **ESCs**, **Propellers**, **Batteries**) with role filter chips,
    cell/voltage-bound and solver-backed compatibility filtering, `★ Bench` pinning, datasheet
    inspector, and pusher-isolated browsing (**Browse Pusher...**).
  - Spec-rich searchable inline dropdowns and scannable live preview card with solver-tier pill
    (**Bench Table** / **Physics Solver** / **Partial Specs**) and 4 KPI tiles (**Max Thrust**,
    **TWR / Hover**, **Peak Current**, **Hardware Mass**).

## [0.2.1] - 2026-12-01

Modern obsidian dark desktop UI overhaul, usability/layout upgrades, Help menu, and interactive
GitHub Pages documentation site.

### Added
- **Obsidian dark desktop UI & vector icons (`spectra-flight-app`):**
  - Cohesive obsidian-dark Qt 6 design system matched to Spectra's `night` plot canvas, with
    installed-font detection for UI and monospace stacks and 2× HiDPI `QPainter` vector icons.
  - Welcome / empty-state canvas with interactive drag-and-drop card, quick workflow actions,
    and persisted recent flights (`QSettings`).
  - Top flight overview header bar with verdict pill, clickable config chips (`Checks`,
    `Vehicle`, `Model`), and 4 live telemetry KPI cards (**Flight Time**, **Distance**,
    **Max Speed**, **Max Altitude / Min Battery**).
  - Dedicated finding detail banner above Spectra plots with level pill, measured value vs.
    limit, full detail text, and quick **Finding Window** / **Whole Flight** zoom buttons.
  - Live finding search bar, clickable severity filter chips with counts (`All`, `Fail`,
    `Warn`, `Info`, `Pass`), and rounded semantic status pill badges in the findings tree.
  - Dark-palette interactive timeline with rounded jewel-toned mode pills, hover cursor time
    readout, event filter chips, and color-coded event table.
  - Dark-mode semantic colors across all tool and vehicle dialogs.
- **Help menu & interactive GitHub Pages documentation:**
  - **Help → Documentation (GitHub Pages)** (`F1`), **Help → Feature Guides** section jump
    links, toolbar Help button, and obsidian **About** dialog.
  - Comprehensive standalone GitHub Pages documentation portal (`docs/site/index.html`) with
    interactive workspace blueprint, instant search, install tabs, copyable snippets, and
    automated Pages deployment workflow (`.github/workflows/pages.yml`).

### Fixed
- Wired GUI menu/toolbar actions for HTML report export, two-log diff, model identification,
  validation, simulator export, and closed-loop replay into `spectra-flight-app`.

## [0.2.0] - 2026-11-30

Major expansion adding crash investigation, fixed-wing and VTOL flight analysis/model/export,
multicopter power curve and vertical drag, MATLAB/Simulink export, standalone HTML reports,
and general two-log comparison.

### Added
- **Crash investigation (`spectra-flight crash` & `analyze` job `crash`):**
  - Two-stage onset detection with backtracking (`t_onset` vs `t_event`), pre-incident
    timeline, and 9 evidence-backed suspects with temporal causality (`after_onset`
    downgraded to `secondary`), including fixed-wing `stall_airspeed` and VTOL
    `vtol_transition_failure` suspects.
  - Unfiltered physical model residual and per-rotor failure counterfactuals (`--model`),
    ranked `FindingsPanel` ordering, and SITL `--pattern crash` failure-injection harness.
- **Fixed-wing support (Phase 1 & 2):**
  - PX4 fixed-wing canonicals (`airspeed_validated`, `tecs_status`, `actuator_servos`),
    summary airspeed & stall margin, TECS tuning (`tecs_tuning`), `FW_*` configured limits,
    built-in `checks_fixed_wing.yaml`, and energy-rate glide ratio & parabolic drag polar
    (`C_D0`, `k`, Oswald `e`, `(L/D)_max`, `V_bg`, `V_ms`).
  - Fixed-wing rotational aerodynamic derivative model ID (`type: fixed_wing`), hold-out
    validation, and PX4 v1.15.4 Gazebo (`gz_advanced_plane` with 4 `AdvancedLiftDrag` +
    `JointPositionController` surfaces) & SIH (`10041`) exporters.
- **VTOL support (Phase 1 & 2 — standard/quadplane, tiltrotor, tailsitter):**
  - Subtype detection (`vtol_vehicle_status`, `tiltrotor_extra_controls`), hover /
    transition / cruise phase segmentation, tailsitter $+90^\circ$ cruise body-frame
    adapter, standard VTOL hover pusher masking, `vtol_transition` analyzer,
    `when: phase == ...` check selection, built-in `checks_vtol.yaml`, and phase-colored
    `TimelineWidget`.
  - Unified hover + cruise `type: vtol` physical model with cross-phase inertia transfer
    (including tailsitter $I_{xx} \leftrightarrow I_{zz}$ swap), per-phase hold-out
    validation, and PX4 v1.15.4 Gazebo (`gz_standard_vtol 4004`) & SIH (`10042` tailsitter /
    `10043` standard) exporters.
- **Multicopter power curve & vertical drag:**
  - `power_curve` analyzer: multi-pack steady-level electric power binned by airspeed
    (solved/autopilot wind or ground-speed fallback), momentum-theory fit with disk-loading
    or variable-projection $v_h$, 95 % block-bootstrap intervals, hover power,
    non-extrapolated best-endurance and best-range speeds, and `x="airspeed"` plots.
  - `vertical_drag` analyzer: axial climb/descent body-$z$ drag with low-horizontal-speed
    guard, three-tier thrust cascade (`--model` -> `vehicle.yaml` `thrust_curve` -> joint
    self-fit fallback), honest `BCOEF_Z`/`mu_z` resolution, `CdA_z`/`Cd_z` via
    `reference_area_m2.top`, and VTOL hover phase support.
- **MATLAB & Simulink exporter (`--to matlab`):**
  - Exports multicopter, fixed-wing, and VTOL models to `<name>_params.m`, `%#codegen`
    6-DOF `<name>_dynamics.m`, programmatic `build_<name>_simulink.m` (`.slx` builder),
    standalone `simulate_<name>.m`, and `README.md` with full manifest provenance.
- **Standalone offline HTML report (`spectra-flight report` & `analyze --html`):**
  - Single-file, zero-dependency HTML5 report built from `.results.json` + `.derived.npz`
    (+ optional `.ulg` raw topics), featuring SVG flight timeline, level-filterable
    findings, copyable `param set` proposals, checks/crash/model/validation sections, and
    peak-preserving decimated vector SVG plots across all `PANEL_X` axes.
- **General two-log comparison (`spectra-flight diff`):**
  - Compares any two `.ulg` or `.results.json` flights across PX4 parameter changes, check
    regressions/improvements, finding level shifts, and every catalogue measure (`delta` &
    `%`), with terminal tables, versioned JSON (`--out`), offline HTML diff (`--html`), and
    CI regression gating (`--fail-on-regression`).

### Fixed
- Tailsitter VTOL cruise inertia override in `vtol_physical.py` now always applies the
  $I_{xx} \leftrightarrow I_{zz}$ swap, and Gazebo VTOL export preserves rigid-body
  triangle-inequality margins when sizing child links.

## [0.1.0] - 2026-11-27

First public multicopter release of `spectra-flight`.

### Added
- **Local Python engine & CLI (`spectra-flight`):**
  - PX4 ULog reader (`pyulog`, PX4 v1.14+) with version-tolerant topic mapping, vehicle type
    detection, flight segmentation (armed, in-air, modes, abnormal end), versioned JSON
    results (`schema_version: 1`), and NumPy derived-signal storage (`.derived.npz`).
  - **Flight summary** (all vehicles): duration, distance, max speed/altitude/tilt, battery
    use across packs, vibration, accelerometer clipping, estimator resets, GPS quality,
    RC/data-link losses, logging dropouts, changed parameters, and deduplicated log timeline.
  - **PID tuning** (multicopters): rate, attitude, velocity, and position tracking error;
    closed-loop step responses (rise time, overshoot, delay, spread, and stick-instrumented
    rate response); gyro/motor oscillation peaks; motor, torque, and integrator saturation;
    and pre-/post-filter gyro noise spectra.
  - **Command checks & YAML check files:** command acknowledgements, mode mismatch / failsafe
    detection, setpoint tracking per mode, offboard stream rate/gaps/jumps, `MPC_*` limit
    checks, versioned YAML check files with `when` segment/sample filters and
    `min_duration_s`, built-in default checks, and CI-friendly exit codes (`0`/`1`/`2`/`3`).
  - **Drag & aerodynamics** (multicopters): PX4 EKF2 ballistic and momentum drag fit with
    steady wind separation, quality grades (A–C), tilt cross-check, optional vehicle data
    file (`--vehicle` / `--mass-kg`), and copy-paste `param set` proposals for
    `EKF2_BCOEF_X`, `EKF2_BCOEF_Y`, `EKF2_MCOEF`, and `EKF2_DRAG_CTRL`.
  - **Vehicle model & hold-out validation** (multicopters): reduced-form thrust, thrust curve
    `a`, battery voltage exponent `c`, motor delay/lag, roll/pitch/yaw control effectiveness
    and damping, inertia (with mass and κ), closed-loop instrumental-variables fitting on
    rate setpoints, 90 % block-bootstrap intervals, multi-flight `spectra-flight model`
    (model file `version: 2`), and hold-out validation (`--holdout-every`, `--holdout-log`,
    `spectra-flight validate`, `analyze --model`).
  - **Simulator export, closed-loop replay & compare** (multicopters): plug-in exporter
    registry (`spectra_flight.exporters`), built-in PX4 v1.15.4 SIH (`--to sih`) and Gazebo
    gz-garden (`--to gazebo`) exporters with provenance manifests (`manifest.json`,
    `MANIFEST.md`), `spectra-flight replay-plan` (`version: 2` with yaw feed-forward), and
    `spectra-flight compare` (pooled attitude/rate verdicts, thrust fit, tuning measures).
- **Desktop Qt 6 app (`spectra-flight-app`):**
  - Embedded [Spectra](https://github.com/danlil240/Spectra) plots with linked time axes and
    smooth zooming on high-rate logs, findings grouped by job, flight timeline dock, raw
    signal browser, check/vehicle/model file pickers, vehicle data form editor, per-log mass
    override, and per-user analysis cache.
  - Out-of-the-box Linux install via `pip install "spectra-flight[app]"` (bundles
    `spectra-plot>=0.4.2`).
- **Examples & CI workflows:**
  - `examples/pipeline/` log-gating example and `examples/sitl-gate/` end-to-end PX4 v1.15.4
    Docker SITL gate (SIH and Gazebo).
  - GitHub Actions CI (`ci.yml`) and PyPI Trusted Publishing (`release.yml`).

### Known limitations
- Multicopters only for tuning, drag, vehicle model, validation, and export (fixed-wing and
  VTOL logs currently receive flight summary and generic command checks).
- Closed-loop export + replay is proven on simulated vehicles (PX4 SIH and Gazebo `gz_x500`);
  no real vehicle has yet been replayed on an identified model of itself.
- Desktop app wheel install is Linux-first (`spectra-plot` does not yet ship Windows/macOS
  embed-library wheels; CLI works on Linux, Windows, and macOS).
- Drag power curve, vertical drag, crash investigation, HTML report export, and Sphera /
  MATLAB-Simulink exporters are planned for later releases.
