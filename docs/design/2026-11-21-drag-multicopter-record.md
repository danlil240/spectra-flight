# Drag, multicopter: record

2026-11-21. What was built for Part 1 of the [drag design](2026-11-21-drag-multicopter.md)
(the engine, the airspeed plots, the synthetic and SIH proof), the numbers it gave, and what
moved on the way. Built in seven tasks on the branch `drag-multicopter`, each reviewed. The
rulings taken while building are Claude's; each one that changes a reading of the design or
the plan is listed under "Calls to review". Updated 2026-11-22 with the final review's fixes,
rulings R-24 to R-29 (below, "The final review").

## What was built

- **Vehicle data file.** `engine/vehicle_file.py` loads the main design's format, every field
  optional, and rejects an unknown key, a wrong type, a mass or area that is not above 0, or a
  `thrust_curve` that is not rising `{throttle, thrust_n}` pairs (`VehicleFileError`, exit 2
  naming the key). `analyze --vehicle FILE` and `--mass-kg X` (which overrides the file's
  mass) pass it in. The results file gains a `vehicle_file` block (file, mass and where it came
  from, the values used). A `type` or `name` that does not match the log or the check file is a
  warning finding, `summary.vehicle_file.type` / `.name`.
- **Signals.** `specific_force.{x,y,z}` (`vehicle_acceleration`, else `sensor_combined`
  without bias correction), `air.rho` (`vehicle_air_data.rho`), `wind.north` / `wind.east`
  (`wind.windspeed_north` / `_east`, the field names checked in a v1.15.4 SITL log and in the
  newer public logs).
- **Samples** (`drag/samples.py`). 10 Hz bins over the in-air spans less 3 s at each end, above
  3 m (or 2 propeller diameters, at least 1 m, with a vehicle file that gives one); bins with
  a body rotation over 1 rad/s are dropped, and a velocity or attitude gap over 0.5 s splits a
  stretch. The specific force is the mean of the raw samples in each bin.
- **Fit** (`drag/fit.py`). EKF2's exact form (PX4 v1.15.4 `drag_fusion.cpp`),
  `a_i = b_i − ½·ρ·k_eff·u_i·|u| − μ·√(ρ/1.225)·u_i`, with `|u|` the 3D body airspeed and
  `k_eff = |(k_x·u_x, k_y·u_y)| / |(u_x, u_y)|` on both axes, EKF2's blend whenever both
  BCOEF are above 1 (final review, R-25 and R-26). With `(k_x, k_y) = κ·(cos φ, sin φ)` and a
  given wind and φ, the four linear unknowns (κ, μ held non-negative, two free biases) are
  solved exactly from the normal equations on each of the four faces of the box; the wind and
  φ (clipped to [0, π/2], so an axis without drag lands at exactly 0) are found by
  Nelder–Mead, coarsely from calm and from the four compass points at 5 m/s, then the best
  refined. The 95 % intervals come from a moving-block bootstrap (10 s blocks within each
  stretch, 100 resamples), k_x and k_y taken from each resample's κ and φ. The wind is re-solved on consecutive windows of at least 120 s, each grown in
  10 s steps until it has its own yaw spread, to see whether it changed.
  - **Yaw spread** is `1 − |mean(e^{iψ})|` over the samples above 2 m/s airspeed, the airspeed
    taken with the solved wind. Below 0.25 the wind is "not separated from sensor bias": the
    wind is still solved in the world frame (so the speed-squared term sees the air velocity),
    the biases become free offsets per axis, the wind is not reported and the grade is at most
    C.
  - The autopilot's wind replaces the solve only when EKF2 fused airspeed. With drag fusion
    only, it is shown beside the solved wind.
- **Grade** (`drag/grade.py`). The worst of six parts, the first part with that letter named:
  airspeed (95th percentile along each body axis ≥ 8, 5, 3 m/s for A, B, C, the worse axis
  counting; an axis under 3 m/s was not flown, R-24), the wind (not
  separated: C; changing: B), the relative half-width of the intervals (≤ 0.15, 0.30, 0.60;
  MCOEF and the resolved BCOEFs only, see below), the R² of the fit (≥ 0.8, 0.6, 0.3), the density
  source (assumed: B) and the accelerometer source (`sensor_combined`: B).
- **The analyzer** `drag_fit` (job `drag`, multicopters): `drag.fit` (the grade, the wind and
  how it was handled, airspeed, residual, biases, a board-alignment hint for a large bias),
  `drag.body.x` / `.y` (BCOEF, with the mass CdA and the drag in N at 5 and 10 m/s, with an
  area Cd; "not resolved at the speeds flown (above N kg/m²)" when the interval reaches 0,
  and "not resolved for EKF2" when the whole BCOEF interval lies above 200 kg/m², the largest
  `EKF2_BCOEF_X|Y`: the drag is below what EKF2 can represent),
  `drag.momentum`, `drag.ekf2`, `drag.tilt_check`, and `drag.not_measured` with what to fly.
  Measures `drag.bcoef_x|y`, `drag.mcoef`, `drag.cda_x|y_m2`, `drag.cd_x|y`,
  `drag.wind_speed_ms`, `drag.airspeed_max_ms`, `drag.fit_rms_ms2` and `drag.grade` (0 when
  not measured), all over the flight. A flight the fit cannot support is decided first by a
  fit without the bootstrap, so the public logs stay under 2 s.
- **Plots over airspeed.** `PANEL_X` gains `"airspeed"` (binned measured specific force against
  the fitted curve per body axis); the app's plot panel labels it. `SCHEMA_VERSION` stays 1.
- **Proposed EKF2 parameters**, at grade A or B only: `EKF2_BCOEF_X|Y` to 3 significant
  figures, `EKF2_MCOEF` to 2 (R-29), each held inside PX4's limits; an unresolved BCOEF is
  proposed at its upper limit, and the detail says why. `results.proposals` holds them and
  `results.proposal_notes` the grade and a sentence for each value that is not simply the
  fit's (an optional addition; `SCHEMA_VERSION` stays 1). The CLI report prints the notes as
  `#` comment lines and the values as `param set` lines under "Proposed parameters", and shows
  the drag grade beside every drag number in the findings table (R-28). `drag.ekf2` is
  a warning when drag fusion is on in the log and a flown value is more than a factor of 2
  from the proposal.
- **Resolved, for EKF2** (`drag/limits.py`, R-22). The fit calls a body term resolved when its
  95 % interval clears 0. A term whose whole BCOEF interval lies above PX4's largest
  `EKF2_BCOEF` (200 kg/m², `EKF2_LIMITS`) is real but too small for EKF2, so `body_resolved`
  counts it as not resolved for the grade's interval part, the BCOEF, CdA and Cd measures and
  the proposal (200), in that one place. So does an axis that was not flown (R-24): its body
  finding says so, and its flown BCOEF is not compared with the proposal.
- **Tilt cross-check** (`drag/tilt.py`). On steady level samples (kinematic acceleration
  under 0.3 m/s², climb rate under 0.3 m/s), the body x, y drag the attitude shows, gravity's
  body component `e = −g·R_bn[2, 0:2]` (`g·sin(tilt)` in size), against the fit's drag `d`
  (its prediction less its bias): per sample the signed projection `d·e / |e|²`, the median
  less 1, in %, with a block-bootstrap interval (R-27; it compared magnitudes with
  `g·tan(tilt)` before). A warning when the interval excludes 0 and the disagreement is over
  20 %.
- **Synthetic flight** (`tests/synth.drag_flight_log`): legs out and back at five speeds on two
  lines at four yaws with known BCOEF, MCOEF, wind, biases, board tilt, accelerometer scale,
  ρ and noise; the attitude solved from the force balance per sample. Its drag is EKF2's
  exact model, 3D norm and blend included, so the tests see both; `nose_first` flies only the
  line along each heading.
- **SIH drag pattern** (`examples/sitl-gate/fly.py --pattern drag`, below; how to fly it is in
  the SITL example's [README](../../examples/sitl-gate/README.md#the-drag-pattern)).
  `run_sitl.sh` passes `FLY_ARGS` to `fly.py`, allows the drag pattern 1800 s
  (`FLY_TIMEOUT`), and gives the analysis `--vehicle` when `VEHICLE` is set.

## The SIH numbers

PX4 v1.15.4 SIH (`sihsim_quadx`), `fly.py --pattern drag`: take off to 15 m; Offboard
velocity legs at 2, 4, 6, 8 and 10 m/s, out and back on the north–south line, then the
east–west line, 6 s at speed and a 2 s hold between legs; the whole set at yaw 0, 90, 180 and
270°; return and land. About 14.5 minutes in the air, 13 of them on legs. SIH's drag is
`−SIH_KDV·v / SIH_MASS` on the inertial velocity, so the expected MCOEF is
`SIH_KDV / SIH_MASS / √(ρ̄/1.225)`, with ρ̄ = 1.219 kg/m³ logged.

| Run | `SIH_KDV` | MCOEF (95 %) | Expected | Error | Wind | Biases x, y | BCOEF | R² | Grade |
|---|---|---|---|---|---|---|---|---|---|
| `drag-kdv015-first` | 0.15 | 0.1440 (0.138 to 0.147) | 0.1503 | −4.2 % | 0.35 m/s | −0.013, −0.023 m/s² | x above 723; y 372 to 6011 kg/m², beyond EKF2 | 0.624 | B (residual) |
| `drag-kdv015` | 0.15 | 0.1449 (0.141 to 0.147) | 0.1503 | −3.6 % | 0.36 m/s | −0.004, −0.041 m/s² | above 2252, 833 kg/m² | 0.617 | B (residual) |
| `drag-kdv030` | 0.30 | 0.2914 (0.285 to 0.294) | 0.3007 | −3.1 % | 0.23 m/s | +0.029, +0.047 m/s² | above 990, 609 kg/m² | 0.844 | A |

After the final review's fixes (R-24 to R-29). Before them (the fit per axis with the
horizontal pair): MCOEF 0.1441, 0.1448, 0.2913 with intervals from 0.132, 0.140, 0.282; BCOEF x
above 460, 1333, 557 and y 321 to 4814 (beyond EKF2), above 818, 544 kg/m²; the same grades.

`drag-kdv015-first` and `drag-kdv015` are two flights with the same file, and all three runs
pass the same acceptance. All propose `EKF2_BCOEF_X` 200, `EKF2_BCOEF_Y` 200 (not resolved, so
the upper limit), `EKF2_MCOEF` 0.14, 0.14 and 0.29, and `EKF2_DRAG_CTRL` 1. The tilt
cross-check reads −10.2 %, −10.9 % and −7.7 % (info; −9.3, −10.2 and −9.6 % with `g·tan(tilt)`
before R-27).

What the numbers say about SIH and about the fit:

- **MCOEF is 3 to 4 % low, and its interval misses the truth** (R-23, a known limit). The fit
  uses the estimator's velocity, which runs 1 to 2.5 % fast on the long legs against SIH's
  ground truth. With the ground-truth velocity in its place the same samples give 0.1478,
  0.1489 and 0.2996 (−1.7, −0.9 and −0.4 %). The interval covers the fit's noise, not the
  estimator's error.
- **The residual is SIH's accelerometer noise**: 0.5, 1.7 and 1.4 m/s² per sample (x, y, z)
  in `sih.cpp`, through the 30 Hz filter and logged at 20 Hz, about 0.6 m/s² per 10 Hz bin on
  body y. At `SIH_KDV` 0.15 the drag reaches 1.5 m/s², so R² is 0.617 and 0.624, two
  hundredths above the B threshold of 0.6 (R-23, a known limit).
- **The wind and the biases come from the estimator's accelerometer bias correction**
  (`vehicle_acceleration`): on `sensor_combined`'s raw accelerometer the wind is under
  0.04 m/s and the biases under 0.004 m/s².
- **The first flight with `SIH_KDV` 0.15 led to R-22.** Its body-y speed-squared term came out
  statistically "resolved": the interval just clears 0, as a BCOEF 321 to 4814 kg/m², ±132 %
  wide. With ground-truth velocity it is not resolved, so the term is the velocity estimate's
  error, not drag. Before R-22 its width graded the flight none; a second flight with the same
  file passed. Since R-22 the term counts as not resolved (all of it is above 200), the flight
  grades B like the second one, and both pass the same acceptance.
- **The tilt cross-check reads −10.2, −10.9 and −7.7 %** (the signed projection, R-27),
  inside the 20 % warning margin. Most of it lies between SIH's accelerometer and its
  attitude, not in the fit: on the same steady samples the bias-corrected accelerometer
  itself reads −7.6, −7.5 and −4.8 % against `−g·R_bn[2, 0:2]`, worst on the slowest legs
  (−10 to −31 % at 0 to 3 m/s ground speed, where the drag is a few tenths of a m/s² and a
  difference of a few hundredths, which in SIH varies with heading, up to 0.06 m/s², is a
  large share). The fit's steady-state prediction adds 2.6 to 3.4 points, about its MCOEF's
  3 to 4 % error. Holding the wind at 0 changes the agreement by under 1 point (−10.1, −11.3,
  −7.7 %), so the spurious 0.2 to 0.4 m/s solved wind is not the cause. Likely cause: an
  attitude error of the estimator, or a heading-dependent accelerometer error, of a few
  hundredths of a m/s², which a constant body bias cannot absorb (R-23, a known limit).
- **The gate's stock flight** (`stock-2`, `SIH_KDV` 1.0) is not measured: its mission flies
  nose first, so body y was not flown (1.3 m/s at the 95th percentile, R-24). Before R-24 it
  graded none on a ±99 % BCOEF_X interval (16 to 309 kg/m²) instead.

## Values that moved

From the plan's starting values:

| What | Plan | Built | Why |
|---|---|---|---|
| Synthetic legs | 2 s cosine ramps, about 520 s | ramps of max(2 s, v / 4 m/s²), 580 s | a 12 m/s reversal in 2 s needed 19 m/s² and made the attitude solve fail silently; it now raises when it cannot solve |
| Wind steadiness windows | fixed 120 s windows, the ones with yaw spread used | consecutive, at least 120 s, grown in 10 s steps to a yaw spread of 0.25 | the fixed windows left one window to decide a turning wind |
| Not separated | wind held at 0, free offsets | wind solved in the world frame, free offsets (R-14) | with the wind at 0 the speed-squared term saw the ground speed: BCOEF 58/86 against a true 40/50 on one yaw in a 3.6 m/s wind; now 40.3/50.2 |
| Yaw spread | over the samples above 2 m/s airspeed, the wind for it not stated | the airspeed taken with the solved wind, so the wind is always solved first (R-11) | taken with no wind (ground speed), a slow four-yaw flight in wind was called "not separated" |
| The slow-flight test | `speeds=(1, 2)` gives none | the same in calm air; in a 3.6 m/s wind it is honestly C by airspeed (R-10) | the grade is on airspeed, as the design says |
| `drag.grade` when not measured | absent | 0 (R-17) | the design's measure list defines 0 = none |
| Quick path | one fit | a fit without the bootstrap first; the bootstrap only when the flight can be graded (R-15) | the 2 s budget on the public logs |
| Resolved BCOEF | the interval clears 0 | and its whole BCOEF interval is not above 200 kg/m² (R-22) | a tiny term from the velocity estimate's error graded an SIH flight none |
| Unresolved BCOEF mismatch | flown under half the flight's bound warns | flown under half of min(bound, 200) warns (R-20) | PX4 cannot hold more than 200, so the literal bound flagged every legal value |
| Tilt check minimum | about 50 samples | 600 samples (60 s), and only samples whose tilt drag is at least 0.2 m/s² (R-21) | 50 let a flight with 2 s legs through; 60 s is six bootstrap blocks |
| Drag model | `k_i` per axis, `|u|` the horizontal pair | EKF2's blend `k_eff` on both axes, `|u|` the 3D norm (R-25, R-26) | PX4 v1.15.4 `drag_fusion.cpp`; on the synthetic flight, whose drag is now EKF2's exact model, the per-axis fit gives BCOEF 35.6 / 42.7 kg/m² for a true 40 / 50 (the new one 40.0 / 50.1), and 28.4 / 63.3 for a true 30 / 80 (30.0 / 80.1) |
| Outer solve | Nelder–Mead over the wind, five cold starts | over the wind and φ, five coarse cold starts (to 0.05 m/s and rad, 1e-5 (m/s²)²) and the best refined | keeps the public logs' quick path as fast as before (0.91 s for the seven against 1.10 s); the default synthetic flight's analyzer takes 1.7 s against 1.3 s |
| Speed part | the faster body axis | the slower one; under 3 m/s that axis was not flown (R-24) | the design says "per body axis"; a nose-first flight graded A and proposed BCOEF_Y 200 |
| Tilt check | `g·tan(tilt)` against the fit, magnitudes | the signed projection on `−g·R_bn[2, 0:2]` (R-27) | `g·tan` is the world-frame horizontal force; on the synthetic flight it read −1.9 %, the projection reads under 0.1 % |
| `EKF2_MCOEF` | 0.01 steps | 2 significant figures (R-29) | 0.01 steps proposed 0 under 0.005, which turns momentum drag off |
| Wind from airspeed fusion | `EKF2_ARSP_THR` > 0 | and airspeed data in the log (`air.true_airspeed`: `airspeed_validated`, else `airspeed`) (R-29) | the parameter alone does not mean a sensor was there |
| Full test suite | about 5 minutes | 10.5 minutes: 898 tests in 633 s after the final review (634 s, 887 tests, before it) | measured |
| SITL flight limit | `timeout 900` | 1800 s for the drag pattern (`FLY_TIMEOUT`) | the pattern flies for about 14.5 minutes |

Not moved: every grade threshold (`SPEED_MS`, `INTERVAL_REL`, `R2`; R-24 changes which axis
`SPEED_MS` is read on, not its values), every fit constant (`SEPARATION_SPREAD` 0.25,
`BLOCK_S` 10 s, `WINDOW_S` 120 s, `WIND_CHANGE_MS` 1.0 m/s) and every sample constant (10 Hz,
3 s trim, 3 m, 1 rad/s, 0.5 s). The SIH runs passed on them as they were, before and after
the final review's fixes. New: φ starts at π/4 with a 0.3 rad step (0.1 from the optimum).

## The final review

The whole-branch review found one critical and four important problems; each is fixed, with
a test that fails without the fix.

- **R-24, the speed part per body axis.** A calm nose-first flight (yaw following the track)
  graded A, proposed `EKF2_BCOEF_Y` 200 and warned on a correct flown 50; with a 0.36 m/s wind
  it "resolved" `k_y` from the side air (grade B, BCOEF_Y 36.7 against 50). The speed part
  now takes the slower axis, and an axis under 3 m/s (grade C's speed) was not flown: no
  number, no mismatch check, and the flight grades none. The reviewer's nose-first case now
  grades none on speed (body y 0.02 m/s); before, A. `WHAT_TO_FLY` and the READMEs ask for the
  air along both body axes, never "nose first".
- **R-25, the 3D norm.** `|u|` is `rel_wind_body.norm()` in `drag_fusion.cpp`, vertical
  included. The fit and the synthetic flight use it.
- **R-26, EKF2's blend.** Both BCOEF above 1 are blended into one `k_eff` for both axes, and
  the proposals always set both, so the fit fits `(k_x, k_y) = κ·(cos φ, sin φ)` with φ in
  the outer search. The reviewer's elliptic case (true 30 / 80, wind (3, −2), four yaws, both
  lines) gives 30.1 / 81.0 kg/m², before 32.8 / 67.7. Its script cuts the samples into 12 s
  stretches, shorter than two 10 s bootstrap blocks, so its intervals hold almost no
  resampling (30.1 to 30.2, 80.5 to 81.8); with the stretches one per heading, as the samples
  would give, they are 29.7 to 30.3 and 79.1 to 83.2, both holding the truth. On the
  synthetic flight 30 / 80: 30.0 / 80.1, inside its intervals.
- **R-27, the tilt check** compares the signed projection on `−g·R_bn[2, 0:2]`; the synthetic
  flight agrees to 0.001 %, the test to 1 %, and the gate's two sides are tested.
- **R-28, the CLI** shows the drag grade beside every drag number and prints the proposals'
  grade and notes as comment lines.
- **R-29, minors:** the README's "what does not work yet" no longer lists the tilt check;
  airspeed fusion needs airspeed data in the log; MCOEF has 2 significant figures; a
  low-yaw-spread flight's findings say "not separated from sensor bias", and no drag text says
  "assumed calm"; a test covers a BCOEF above 200 held at the upper limit; the full suite's
  time is measured.

## PX4 limits used

| Limit | Value | Where |
|---|---|---|
| `EKF2_BCOEF_X`, `EKF2_BCOEF_Y` | 0 to 200 kg/m² | v1.15.4 `src/modules/ekf2/module.yaml`; the proposal for an unresolved BCOEF |
| `EKF2_MCOEF` | 0 to 1 1/s | same file |
| `EKF2_DRAG_CTRL` | 0 or 1 | same file; proposed as 1 |
| `MPC_XY_VEL_MAX` | 12 m/s (default) | the drag pattern's fastest leg, 10 m/s, stays under it |
| `MPC_TILTMAX_AIR` | 45° (default) | the pattern's velocity steps reach 48° for a moment; the fit drops bins rotating faster than 1 rad/s |
| SIH drag | `−SIH_KDV · v` on the inertial velocity, `SIH_MASS` | v1.15.4 `sih.cpp`; no quadratic term, no wind |
| EKF2 drag model | `|u|` the 3D body norm; `1/BCOEF` blended to `|(u_x/BCOEF_x, u_y/BCOEF_y)| / |(u_x, u_y)|` when both BCOEF > 1; MCOEF used above 0.001 | v1.15.4 `src/modules/ekf2/EKF/drag_fusion.cpp`, `Ekf::fuseDrag` |

## Calls to review

- **Biases are unknowns, and the wind is solved, not assumed** (design calls). On SIH the
  biases come back under 0.05 m/s² and the wind under 0.4 m/s, both traced to the
  estimator's accelerometer bias correction.
- **R-22, resolved for EKF2.** A BCOEF interval wholly above 200 kg/m² counts as not
  resolved. It hides a real but weak body drag (the finding gives its interval), which EKF2
  could not use anyway.
- **R-14, not separated.** The world-frame wind solve with free offsets is better than the
  body-frame offset the plan asked for on the synthetic one-yaw flight; it has not met a real
  single-heading log.
- **R-11, yaw spread on airspeed.** Physically right, but it means the decision rests on a wind
  solved before it is known to be separable.
- **R-20, the unresolved BCOEF bound** capped at PX4's 200.
- **R-21, the tilt check's minimum** of 60 s of steady level flight and 0.2 m/s² of tilt drag:
  set on statistical grounds, not from a real log. Since R-27 it compares signed projections,
  so a sign error in the fit would show.
- **R-24, an axis not flown.** A nose-first flight is not measured at all, MCOEF included,
  though its MCOEF could be read from body x alone.
- **R-26, the blend.** With both coefficients blended, a weak `k_y` next to a strong `k_x`
  enters only squared, so a small one is hard to resolve; and a side wind on body-x legs lets
  a strong `k_y` swamp a weak `k_x` (the synthetic test of R-22 is flown in calm air for
  that reason).
- **The SIH acceptance reads the biases from a fit on the loaded log** (R-2): no measure holds
  them, and none was added.

## Part 3, the app (2026-11-22)

Built on `main` after the final review.

- **The form** (`app/vehicle_form.py`, File > Edit vehicle file...): every field of the
  vehicle file with its unit, grouped as the file is (vehicle, reference areas, propulsion
  with a thrust-curve table, wing). Each field is checked as it is typed by parsing a vehicle
  file that holds only that field with the engine's `parse_vehicle_file`, so the form and
  `--vehicle` apply one set of rules; a wrong field is outlined in red with the engine's
  message as its tooltip, and Save is off while anything is wrong. Several wrong fields are
  marked at once. It opens an existing file (also one the engine refuses, so it can be fixed
  there; keys the form cannot show are listed as dropped on save) or makes a new one, and
  saves YAML in the documented key order. Overwriting a file with comments asks first, once
  per file.
- **Choosing the file** (File > Vehicle file..., File > No vehicle file): remembered like the
  check file. A file saved from the form becomes the vehicle file, and the open log is
  analysed again.
- **Mass for this log** (File > Mass for this log...): a dialog that shows the vehicle file's
  mass and takes an override, sent as `--mass-kg`. Claude's call: it is remembered per log
  file (by its resolved path), not per vehicle file.
- **Cache**: the results folder name gains `-v<digest>` for the vehicle file (path and
  content) and `-m<digest>` for the mass. The check file is now keyed by its content too, not
  its size and mtime: under load, an edit of the same size inside Windows' ~15 ms file-time
  tick kept the old key (a test caught it). Each digest carries its role, so the check file
  and the vehicle file never share a key; existing check-file caches are analysed once more.
- The status bar names the vehicle file and a mass given for the log after the findings count.
- Tests: `tests/app/test_vehicle_form.py`, `tests/app/test_main_window_vehicle.py` and three
  in `test_worker.py`. Checked end to end on the SIH `drag-kdv030` log: a file made in the
  form and a 2.5 kg override reach the results file (`mass_source: override`).

## Not done, and open

- **Part 2, the power curve.** SIH logs no battery current (`current_a` is −1), so it needs a
  real flight or another simulator.
- **A real flight.** Everything here is proven on synthetic logs and SIH, whose drag is linear
  with no quadratic term and no wind. BCOEF has never been resolved on anything but the
  synthetic flight, and the wind-steadiness check, the tilt check and the board-alignment hint
  have met no real air.
- **Vertical drag**: it needs the thrust model of the vehicle-model milestone.
- **Known limits (R-23):**
  - MCOEF intervals leave out the velocity estimate's error (1 to 2.5 % on SIH against its
    ground truth), so they miss the truth by about that much;
  - at `SIH_KDV` 0.15 the grade is B by R² 0.617 and 0.624, two hundredths above the 0.6
    threshold, set by SIH's accelerometer noise and the 20 Hz `vehicle_acceleration` log rate;
  - the tilt cross-check's −8 to −11 % on SIH, mostly between SIH's accelerometer and its
    attitude (above).
- **A BCOEF statistically resolved but reaching into EKF2's range with a wide interval**
  (`stock-2`: 16 to 309 kg/m², ±99 %) still grades none. That is the rule as designed; whether
  the velocity estimate's error is behind it there too was not looked into.
- **Deferred minors worth a follow-up** (the review notes, summarised):
  - samples: the height is measured from the first takeoff for every span (a log with flights
    from different elevations); specific-force gaps neither split a stretch nor mark a bin;
    rate gaps are bridged by interpolation; the autopilot wind is held constant outside its
    topic's coverage;
  - the bootstrap blocks (fit and tilt check) are contiguous in sample index, so a block can
    span bins the rotation filter dropped, and the tilt interval is slightly optimistic;
  - wording: a calm wind reads "0.0 m/s from 180°" (say "calm"); "yaw spread was only 0.00"
    has no scale for the user; the window wind is said to differ "from its mean" but is
    compared with the global wind;
  - tests: the board-alignment hint held back under a changing wind is not pinned; the 2 s
    budget on the public logs can flake under load; the tilt check's kinematic acceleration
    across stretch boundaries is not unit-tested; the vehicle file's rejection tests miss a few cases (`rotor_count`,
    throttle above 1, a non-rising curve, a nested unknown key); no test for drag fusion absent
    with a BCOEF mismatch;
  - the synthetic flight's spikes in `vehicle_angular_velocity` at takeoff and landing (other
    analyzers see them) and its kept samples up to 63° of tilt on the fastest reversals;
  - small code duplications: `cli._param_value` and `drag._param`, the sample DCM in
    `test_synth`, the "stretch differed by" text.
