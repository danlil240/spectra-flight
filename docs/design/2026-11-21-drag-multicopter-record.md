# Drag, multicopter: record

2026-11-21. What was built for Part 1 of the [drag design](2026-11-21-drag-multicopter.md)
(the engine, the airspeed plots, the synthetic and SIH proof), the numbers it gave, and what
moved on the way. Built in seven tasks on the branch `drag-multicopter`, each reviewed. The
rulings taken while building are Claude's; each one that changes a reading of the design or
the plan is listed under "Calls to review".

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
- **Fit** (`drag/fit.py`). EKF2's exact form per body axis,
  `a_i = b_i − ½·ρ·k_i·u_i·|u| − μ·√(ρ/1.225)·u_i`. For a given wind the five linear unknowns
  (`k_x`, `k_y`, `μ` held non-negative, two free biases) are solved exactly from the normal
  equations on each of the eight faces of the box; the wind is found by Nelder–Mead over the
  two wind components, started from calm and from the four compass points at 5 m/s. The 95 %
  intervals come from a moving-block bootstrap (10 s blocks within each stretch, 100
  resamples). The wind is re-solved on consecutive windows of at least 120 s, each grown in
  10 s steps until it has its own yaw spread, to see whether it changed.
  - **Yaw spread** is `1 − |mean(e^{iψ})|` over the samples above 2 m/s airspeed, the airspeed
    taken with the solved wind. Below 0.25 the wind is "not separated from sensor bias": the
    wind is still solved in the world frame (so the speed-squared term sees the air velocity),
    the biases become free offsets per axis, the wind is not reported and the grade is at most
    C.
  - The autopilot's wind replaces the solve only when EKF2 fused airspeed. With drag fusion
    only, it is shown beside the solved wind.
- **Grade** (`drag/grade.py`). The worst of six parts, the first part with that letter named:
  airspeed (95th percentile per body axis ≥ 8, 5, 3 m/s for A, B, C), the wind (not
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
  figures, `EKF2_MCOEF` to 0.01, each held inside PX4's limits; an unresolved BCOEF is
  proposed at its upper limit, and the detail says why. `results.proposals` holds them, and
  the CLI report prints them as `param set` lines under "Proposed parameters". `drag.ekf2` is
  a warning when drag fusion is on in the log and a flown value is more than a factor of 2
  from the proposal.
- **Resolved, for EKF2** (`drag/limits.py`, R-22). The fit calls a body term resolved when its
  95 % interval clears 0. A term whose whole BCOEF interval lies above PX4's largest
  `EKF2_BCOEF` (200 kg/m², `EKF2_LIMITS`) is real but too small for EKF2, so `body_resolved`
  counts it as not resolved for the grade's interval part, the BCOEF, CdA and Cd measures and
  the proposal (200), in that one place.
- **Tilt cross-check** (`drag/tilt.py`). On steady level samples (kinematic acceleration
  under 0.3 m/s², climb rate under 0.3 m/s), the drag per unit mass from the tilt, `g·tan(tilt)`,
  against the fit's; the median ratio less 1, in %, with a block-bootstrap interval. A warning
  when the interval excludes 0 and the disagreement is over 20 %.
- **Synthetic flight** (`tests/synth.drag_flight_log`): legs out and back at five speeds on two
  lines at four yaws with known BCOEF, MCOEF, wind, biases, board tilt, accelerometer scale,
  ρ and noise; the attitude solved from the force balance per sample.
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
| `drag-kdv015-first` | 0.15 | 0.1441 (0.132 to 0.147) | 0.1503 | −4.1 % | 0.35 m/s | −0.013, −0.023 m/s² | x above 460; y 321 to 4814 kg/m², beyond EKF2 | 0.624 | B (residual) |
| `drag-kdv015` | 0.15 | 0.1448 (0.140 to 0.147) | 0.1503 | −3.7 % | 0.36 m/s | −0.004, −0.041 m/s² | above 1333, 818 kg/m² | 0.617 | B (residual) |
| `drag-kdv030` | 0.30 | 0.2913 (0.282 to 0.294) | 0.3007 | −3.1 % | 0.23 m/s | +0.029, +0.047 m/s² | above 557, 544 kg/m² | 0.844 | A |

`drag-kdv015-first` and `drag-kdv015` are two flights with the same file, and all three runs
pass the same acceptance. All propose `EKF2_BCOEF_X` 200, `EKF2_BCOEF_Y` 200 (not resolved, so
the upper limit), `EKF2_MCOEF` 0.14, 0.14 and 0.29, and `EKF2_DRAG_CTRL` 1. The tilt
cross-check reads −9.3 %, −10.2 % and −9.6 % (info).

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
- **The tilt cross-check reads −9 to −10 %**: the fit's drag is below `g·tan(tilt)` by more
  than the MCOEF's 3 to 4 %. Inside the 20 % warning margin, and not explained (R-23, a known
  limit).
- **The gate's stock flight** (`stock-2`, `SIH_KDV` 1.0) is not measured: its BCOEF_X comes
  out statistically resolved with a ±99 % interval, 16 to 309 kg/m², which reaches into
  EKF2's range, so R-22 does not apply and the width grades none. Body y was barely flown
  (1.3 m/s at the 95th percentile).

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
| Full test suite | about 5 minutes | about 15 minutes (R-4) | measured: 869 tests before this task |
| SITL flight limit | `timeout 900` | 1800 s for the drag pattern (`FLY_TIMEOUT`) | the pattern flies for about 14.5 minutes |

Not moved: every grade threshold (`SPEED_MS`, `INTERVAL_REL`, `R2`), every fit constant
(`SEPARATION_SPREAD` 0.25, `BLOCK_S` 10 s, `WINDOW_S` 120 s, `WIND_CHANGE_MS` 1.0 m/s) and every
sample constant (10 Hz, 3 s trim, 3 m, 1 rad/s, 0.5 s). The SIH runs passed on them as they
were.

## PX4 limits used

| Limit | Value | Where |
|---|---|---|
| `EKF2_BCOEF_X`, `EKF2_BCOEF_Y` | 0 to 200 kg/m² | v1.15.4 `src/modules/ekf2/module.yaml`; the proposal for an unresolved BCOEF |
| `EKF2_MCOEF` | 0 to 1 1/s | same file |
| `EKF2_DRAG_CTRL` | 0 or 1 | same file; proposed as 1 |
| `MPC_XY_VEL_MAX` | 12 m/s (default) | the drag pattern's fastest leg, 10 m/s, stays under it |
| `MPC_TILTMAX_AIR` | 45° (default) | the pattern's velocity steps reach 48° for a moment; the fit drops bins rotating faster than 1 rad/s |
| SIH drag | `−SIH_KDV · v` on the inertial velocity, `SIH_MASS` | v1.15.4 `sih.cpp`; no quadratic term, no wind |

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
  set on statistical grounds, not from a real log. It compares magnitudes only, so a sign
  error in the fit would not show.
- **The SIH acceptance reads the biases from a fit on the loaded log** (R-2): no measure holds
  them, and none was added.
- **`EKF2_MCOEF` is proposed to 0.01**, so a fit under 0.005 would propose 0, which turns the
  momentum drag model off, without a note.

## Not done, and open

- **Part 2, the power curve.** SIH logs no battery current (`current_a` is −1), so it needs a
  real flight or another simulator.
- **Part 3, the app**: the vehicle data file form and the "mass for this log" field. The
  engine takes `--vehicle` and `--mass-kg` today; the app has neither.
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
  - the tilt cross-check's −9 to −10 % on SIH, beyond the MCOEF's own error, is not
    explained.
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
  - tests: the not-separated wording and the board-alignment hint held back under a changing
    wind are not pinned; the 2 s budget on the public logs can flake under load; the tilt
    gate's two sides and its kinematic acceleration across stretch boundaries are not
    unit-tested; the vehicle file's rejection tests miss a few cases (`rotor_count`,
    throttle above 1, a non-rising curve, a nested unknown key); no test for drag fusion absent
    with a BCOEF mismatch;
  - the synthetic flight's spikes in `vehicle_angular_velocity` at takeoff and landing (other
    analyzers see them) and its kept samples up to 63° of tilt on the fastest reversals;
  - small code duplications: `cli._param_value` and `drag._param`, the sample DCM in
    `test_synth`, the "stretch differed by" text.
