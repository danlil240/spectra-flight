# Validation and export, multicopter: record

2026-11-25. What was built for the hold-out validation half of the
[validation and export design](2026-11-25-validation-export-multicopter.md) (the plan:
[docs/plans/2026-11-25-validation-holdout.md](../plans/2026-11-25-validation-holdout.md); build
order steps 1 to 3), the numbers it gave on PX4 SIH, the grade limits and where those numbers
fall on them, and what moved on the way. Built in eight tasks on the branch `validation-holdout`, each reviewed.
The rulings taken while building are Claude's; those that change a reading of the design or the
plan are R-n below, each with its reason. Export, replay and compare are the next plan's
([docs/plans/2026-11-25-export-replay-compare.md](../plans/2026-11-25-export-replay-compare.md)),
built in eight tasks on the branch `export-replay-compare` (build order steps 4 to 6) and
recorded in the second part, "Export, replay and compare" (R-22 to R-36, and the whole-branch
review's R-37 to R-39). The third plan's, yaw in the replay, Gazebo and real flights, is
recorded in the third part, "Yaw, Gazebo and real flights" (its calls C-1 to C-8 and the
rulings R-40 to R-55; build order steps 7 to 10). "Not done, and open", at the end, is what
the three plans leave.

**The headline.** The roll, pitch and yaw grades are a scale by meaning (R-11): A ≤ 0.1,
B ≤ 0.2, C ≤ 0.3, "about 10, 20, 30 % off"; the thrust keeps the spec's 2, 5, 10 % (R-12).
On it, over all windows of each flight, the model of the vehicle that flew grades A or B on
roll, pitch and yaw on the four gate flights flown with stock rate gains (0.041 to 0.151) and
C on roll and pitch on the one with tripled rate gains (0.262, 0.259); its thrust grades A, or
B on two flights (+2.03 and +2.34 %: its `mu_z` is 0.871 against SIH's 1.0; `stock-1`'s on
the B side of the 2 % limit and `stock-3`'s +1.95 % on the A side, both on the line). The model of the
changed vehicle (40 % more thrust, 12.5 %, 30 % and 25 % less roll, pitch and yaw
effectiveness, a lag 30 ms longer) grades none on all four over all windows of the same
flights, with one case on the line (`stock-1`'s roll, 0.2998, C); per regime it still gets a
C in some sets ("Where the changed model still gets a grade"), one more on the line there
(`stock-2`'s hover yaw, 0.3003, none). On the stock-gain flights the gyro's noise sets the
floor: with SIH's noise-free rates in place of the logged ones the right model's level 2
error is 0.02 to 0.06 (the synthetic floor) on `stock-1` and the two hold-outs, the flights
that check was run on, against 0.04 to 0.15 logged. On the tripled
gains it is 0.15 to 0.18 even noise-free, against 0.26 logged: more than half of that floor
is a model miss not explained here. Two things were found on the way: `--holdout-every 4` on the stock SIH run leaves its lag not determined, and validation then
predicted with no lag and said nothing (fixed: the axis now says "lag taken as 0", R-10); and a
hold-out span where roll moves only 2.5 times its noise grades the right model none (recorded,
not hidden: R-13).

## What was built

- **Model file version 2** (Task 1, `676dadb`): per flight `thr_mdl_fac` and `holdout_s`; the
  reader takes 1 and 2, the writer writes 2, version 1 with either key is refused.
- **The hold-out in the fit** (Task 2, `b153e10`, `dbfdfdd`): `model --holdout-every N` leaves
  every Nth 20 s block of each log's in-air time out, `--holdout-log LOG` a whole log; a guard
  of 0.1 s beside each span (R-1); a held-out log gives nothing to the drag coefficients.
- **The fit's prediction, public** (Task 3, `655e163`): `fit.predict` gives one flight's
  measured and predicted channels at given coefficients, with the drive and the band-filtered
  rate level 2 integrates.
- **The scoring** (Task 4, `16448c7`, `c122692`, `414834b`, `67e529c`): 1 s windows stepping
  0.5 s, the regimes, level 1 and level 2, the thrust bias (R-2), the grades; an axis without
  damping scored with it as 0 (R-4).
- **The drag score** (Task 5, `e92e401`): the wind solved on the scored samples with the drag
  coefficients held, in-sample for a flight the drag coefficients could have come from (R-5);
  a log without model samples still has its drag scored (R-6).
- **The `validation` job and `analyze --model`** (Task 6, `e352b9e`): findings, measures,
  plots, the results file's `validation` block; a model of another vehicle refused.
- **`spectra-flight validate`** (Task 7, `4bf73a2`, `d0f7cba`): logs scored and pooled, the
  table, `MODEL.validation.json`; the report's scope from the pooled logs (R-7); the same log
  twice refused (R-8).
- **The SIH runs, the grade limits and this record** (Task 8): below; the scoring now says when
  it took the lag as 0 (R-10); `GRADE_ERROR` a scale by meaning (R-11), `GRADE_BIAS_PCT` the
  spec's (R-12), `GRADE_DRAG_ERROR` split off at the starting values; the `sitllog`
  tests of validation; the README's "Validation (multicopter)".
- **The final review's fix wave**: a log with nothing predicted no longer breaks the pool; one
  log under two names refused (R-16); a missing `mu_z` taken as 0 (R-17); the drag's
  excitation (R-18); `in_sample` per axis and the `validation.in_sample` measure (R-19, R-20);
  the model file's `fitted` (R-21); a file trim used per axis; the drag warning on the best
  graded drag coefficient; the reference motion in each rotational finding; `validate
  --mass-kg` removed (it had no effect); `validation_file.py` split out of the scoring (the
  file I/O, importing nothing of the analyzers). The SIH numbers above did not move (the
  models carry no drag and have `mu_z`).

## The SIH runs

The logs are the ones the model milestone and the gate already had in `spike/sitl-logs` (PX4
v1.15.4 SIH, `sihsim_quadx`, 250 Hz lockstep; see the
[model record](2026-11-22-vehicle-model-multicopter-record.md), "The SIH runs", for how each
was flown and for SIH's truth):

- `model-stock`, `model-changed`: the model pattern (doublets on each axis, vertical steps),
  with the stock and the changed `SIH_*` values. Changed: `SIH_T_MAX` 7 (5), `SIH_IXX` 0.04
  (0.025), `SIH_IYY` 0.05 (0.025), `SIH_IZZ` 0.06 (0.03), `SIH_Q_MAX` 0.15 (0.1),
  `SIH_T_TAU` 0.08 (0.05); mass, arms, `SIH_KDV` 1.0 and `SIH_KDW` 0.025 stock.
- The gate flights, stock physics: `stock-1`, `stock-2`, `stock-3` (stock gains),
  `bad_rate_gain` (rate gains tripled), `weak_position_gain` (position gain a third): the gate's
  scripted flight (a hover, then a mission), 271 to 341 windows each.

**What changes between the two vehicles, as the model sees it** (R-14). The effectiveness is
thrust over inertia: `T_MAX/I_xx`, `T_MAX/I_yy` per metre of arm and `Q_MAX/I_zz`. So the
changed vehicle's roll effectiveness is 175 against 200 (12.5 % less), pitch 140 against 200
(30 % less), yaw 2.5 against 3.33 (25 % less); its thrust per kg is 40 % more, its damping
`KDW/I` 0.63, 0.5, 0.42 against 1.0, 1.0, 0.83 1/s, its lag 78 against 48 ms (SIH's Euler lag in
the model's convention). The inertia alone is 37.5 %, 50 % and 25 % less on the stock flights,
but the 40 % more thrust takes most of that back on roll.

**Commands** (from the repository root; the model files and validation files are kept in
`spike/sitl-logs`, outside git, for the next plan; the driver is
`spike/sitl-logs/validation/run.py`):

```
spectra-flight model spike/sitl-logs/model-stock/flight.ulg --vehicle examples/sitl-gate/vehicles/sih-stock.yaml \
    --holdout-every 5 --out spike/sitl-logs/stock.model.yaml
spectra-flight model spike/sitl-logs/model-changed/flight.ulg --vehicle examples/sitl-gate/vehicles/sih-changed.yaml \
    --holdout-every 4 --out spike/sitl-logs/changed.model.yaml
spectra-flight model spike/sitl-logs/model-stock/flight.ulg --vehicle examples/sitl-gate/vehicles/sih-stock.yaml \
    --holdout-every 4 --out spike/sitl-logs/stock-every4.model.yaml          # the plan's command (R-10)
spectra-flight validate spike/sitl-logs/stock.model.yaml spike/sitl-logs/model-stock/flight.ulg \
    --vehicle examples/sitl-gate/vehicles/sih-stock.yaml --out spike/sitl-logs/validation/stock__model-stock.json
spectra-flight validate spike/sitl-logs/stock.model.yaml spike/sitl-logs/stock-1/flight.ulg \
    --vehicle examples/sitl-gate/vehicles/sih-stock.yaml --out spike/sitl-logs/validation/stock__stock-1.json
#   ... the same for stock-2, stock-3, bad_rate_gain, weak_position_gain, and for each model file;
#   each log validated alone, with the vehicle file of the vehicle that flew it (R-15)
```

The fits took 4.5 s (`stock-every4`), 5.3 s (`stock`) and 5.2 s (`changed`); each `validate`
of one log 1.3 to 1.6 s (the time of the whole command, log loading included).

The models: `stock` (every 5th block held out: 120.9 to 140.9 s, 220.9 to 240.9 s, 320.9 to
339.1 s) has thrust per kg 5.00 (truth 5.0), `eff_x`, `eff_y` 204.5 and 205.2 (200), `eff_z`
3.40 (3.33), damping 0.98, 0.95, 0.84 (1.0, 1.0, 0.83), lag 50.1 ms (47.97), `mu_z` 0.871 (1.0);
`changed` (every 4th: 98.8 to 118.8 s, 178.8 to 198.8 s, 258.8 to 278.8 s) thrust per kg 6.96
(7.0), `eff_x` 171 (175), `eff_y` 138 (140), `eff_z` 2.47 (2.5), damping 0.62, 0.50, 0.37
(0.63, 0.5, 0.42), lag 79.0 ms (77.98), `mu_z` 0.935 (1.0).

### Per flight, all windows

Roll, pitch and yaw: the level 2 normalised error / the level 1 normalised error, and the
grade (R-11). Thrust: the bias / level 1 (given where the summed command
varied enough) and the grade. The drag is "not scored: the model has no drag" everywhere (the
model pattern flies no drag legs). s: the command's time.

| model | log | scope | windows | roll | pitch | yaw | thrust (bias / level 1) | s |
|---|---|---|---|---|---|---|---|---|
| stock | model-stock | holdout | 97 | 0.442 / 0.77 none | 0.064 / 0.34 A | 0.037 / 0.28 A | +1.0 % / 0.99 A | 1.6 |
| stock | stock-1 | new_flight | 281 | 0.150 / 0.45 B | 0.085 / 0.28 A | 0.054 / 0.49 A | +2.03 % / 0.74 B (on the line) | 1.3 |
| stock | stock-2 | new_flight | 280 | 0.145 / 0.44 B | 0.091 / 0.28 A | 0.053 / 0.48 A | +2.3 % / 0.74 B | 1.3 |
| stock | stock-3 | new_flight | 282 | 0.151 / 0.46 B | 0.088 / 0.28 A | 0.054 / 0.50 A | +1.95 % / 0.74 A (on the line) | 1.4 |
| stock | bad_rate_gain | new_flight | 271 | 0.262 / 0.37 C | 0.259 / 0.42 C | 0.060 / 0.52 A | +1.9 % / 0.73 A | 1.3 |
| stock | weak_position_gain | new_flight | 341 | 0.150 / 0.45 B | 0.106 / 0.33 B | 0.041 / 0.39 A | +1.5 % / 0.72 A | 1.4 |
| changed | model-changed | holdout | 114 | 0.216 / 0.70 C | 0.085 / 0.43 A | 0.085 / 0.52 A | −2.1 % / 0.75 B | 1.6 |
| changed | stock-1 | new_flight | 281 | 0.2998 / 0.55 C (on the line) | 0.393 / 0.52 none | 0.318 / 0.58 none | +45.0 % / 5.14 none | 1.3 |
| changed | stock-2 | new_flight | 280 | 0.308 / 0.54 none | 0.391 / 0.52 none | 0.320 / 0.57 none | +45.4 % / 5.23 none | 1.4 |
| changed | stock-3 | new_flight | 282 | 0.302 / 0.55 none | 0.388 / 0.52 none | 0.319 / 0.59 none | +45.0 % / 5.16 none | 1.4 |
| changed | bad_rate_gain | new_flight | 271 | 0.418 / 0.51 none | 0.411 / 0.61 none | 0.313 / 0.60 none | +44.9 % / 5.05 none | 1.4 |
| changed | weak_position_gain | new_flight | 341 | 0.302 / 0.55 none | 0.383 / 0.55 none | 0.313 / 0.50 none | +43.8 % / 5.43 none | 1.4 |
| stock-every4 | model-stock | holdout | 114 | 0.361 / 1.15 none | 0.291 / 0.88 C | 0.225 / 0.64 C | −1.2 % / 0.71 A | 1.6 |
| stock-every4 | stock-1 | new_flight | 281 | 0.432 / 0.94 none | 0.409 / 0.82 none | 0.110 / 0.53 B | +1.4 % / 0.73 A | 1.4 |
| stock-every4 | stock-2 | new_flight | 280 | 0.443 / 0.93 none | 0.451 / 0.82 none | 0.108 / 0.52 B | +1.7 % / 0.73 A | 1.4 |
| stock-every4 | stock-3 | new_flight | 282 | 0.432 / 0.96 none | 0.401 / 0.81 none | 0.105 / 0.54 B | +1.3 % / 0.73 A | 1.5 |
| stock-every4 | bad_rate_gain | new_flight | 271 | 0.904 / 1.55 none | 0.669 / 1.56 none | 0.114 / 0.55 B | +1.3 % / 0.72 A | 1.4 |
| stock-every4 | weak_position_gain | new_flight | 341 | 0.428 / 0.95 none | 0.425 / 0.84 none | 0.104 / 0.43 B | +0.9 % / 0.72 A | 1.4 |

`stock-every4` is the stock model fitted with `--holdout-every 4`: its lag is not determined,
so every axis carries "lag taken as 0: the model has none" (R-10). Its yaw stays B (0.104 to
0.114, against 0.041 to 0.060 with the lag): 48 ms of missing lag costs the slow yaw little.

### Per regime

The stock model (the floor) and the changed model (the ceiling) on each flight; "few (n)" is a
regime of fewer than 10 windows, "(n.e.)" not excited; forward flight (a mean ground speed
over 5 m/s) never reaches 10 windows on these flights.

| log | regime | windows | stock: roll | pitch | yaw | thrust | changed: roll | pitch | yaw | thrust |
|---|---|---|---|---|---|---|---|---|---|---|
| model-* | hover | 88 / 103 | 0.548 none | 0.062 A | 0.035 A | +1.2 % A | 0.234 C | 0.083 A | 0.082 A | −2.1 % B |
| stock-1 | aggressive | 101 | 0.155 B | 0.067 A | 0.055 A | +3.6 % B | 0.334 none | 0.405 none | 0.345 none | +51.4 % none |
| stock-1 | climb, descent | 12 | 0.343 none | (n.e.) | (n.e.) | +0.4 % A | 0.435 none | (n.e.) | (n.e.) | +40.5 % none |
| stock-1 | hover | 77 | 0.179 B | 0.160 B | 0.067 A | +1.3 % A | 0.325 none | 0.339 none | **0.261 C** | +40.7 % none |
| stock-1 | other | 91 | 0.127 B | 0.087 A | 0.046 A | +1.0 % A | **0.259 C** | 0.379 none | 0.314 none | +41.8 % none |
| stock-2 | aggressive | 97 | 0.140 B | 0.079 A | 0.055 A | +3.3 % B | 0.328 none | 0.420 none | 0.355 none | +50.9 % none |
| stock-2 | climb, descent | 12 | 0.315 none | (n.e.) | (n.e.) | +1.2 % A | 0.420 none | (n.e.) | (n.e.) | +41.5 % none |
| stock-2 | hover | 75 | 0.208 C | 0.151 B | 0.070 A | +1.3 % A | 0.364 none | 0.323 none | 0.3003 none (on the line) | +40.6 % none |
| stock-2 | other | 95 | 0.121 B | 0.082 A | 0.043 A | +2.1 % B | **0.273 C** | 0.368 none | **0.298 C** | +43.4 % none |
| stock-3 | aggressive | 99 | 0.143 B | 0.072 A | 0.054 A | +3.2 % B | 0.328 none | 0.402 none | 0.338 none | +51.1 % none |
| stock-3 | hover | 80 | 0.185 B | 0.232 C | 0.073 A | +1.3 % A | 0.323 none | 0.378 none | **0.242 C** | +40.7 % none |
| stock-3 | other | 94 | 0.137 B | 0.085 A | 0.045 A | +0.8 % A | **0.264 C** | 0.365 none | 0.325 none | +41.4 % none |
| bad_rate_gain | aggressive | 92 | 0.287 C | 0.263 C | 0.073 A | +3.7 % B | 0.443 none | 0.407 none | 0.320 none | +52.7 % none |
| bad_rate_gain | hover | 78 | 0.291 C | 0.358 none | 0.078 A | +0.9 % A | 0.454 none | 0.463 none | **0.251 C** | +40.1 % none |
| bad_rate_gain | other | 92 | 0.223 C | 0.215 C | 0.046 A | +0.7 % A | 0.382 none | 0.396 none | 0.324 none | +41.3 % none |
| weak_position_gain | aggressive | 109 | 0.166 B | 0.119 B | 0.051 A | +1.9 % A | 0.331 none | 0.419 none | 0.324 none | +48.7 % none |
| weak_position_gain | hover | 123 | 0.130 B | 0.127 B | 0.038 A | +1.6 % A | **0.273 C** | 0.382 none | 0.312 none | +41.2 % none |
| weak_position_gain | other | 102 | 0.161 B | 0.083 A | 0.038 A | +1.0 % A | 0.317 none | 0.363 none | 0.308 none | +41.4 % none |

The first row is each model on its own run's hold-out (stock 88 hover windows, changed 103);
the other regimes there have under 10 windows. The gate flights' climbs and descents are under
10 windows on `stock-3`, `bad_rate_gain` and `weak_position_gain`.

### Floors and ceilings

Per axis, the right model's largest error on the five gate flights (floor) and the changed
model's smallest (ceiling), over graded sets only:

| set | roll floor / ceiling | pitch | yaw | thrust bias |
|---|---|---|---|---|
| all windows | 0.262 / 0.300 | 0.259 / 0.383 | 0.060 / 0.313 | 2.3 / 43.8 % |
| aggressive | 0.287 / 0.328 | 0.263 / 0.402 | 0.073 / 0.320 | 3.7 / 48.7 % |
| climb, descent | 0.343 / 0.420 | not excited | not excited | 1.2 / 40.5 % |
| hover | **0.291 / 0.273** | **0.358 / 0.323** | 0.078 / 0.242 | 1.6 / 40.1 % |
| other | 0.223 / 0.259 | 0.215 / 0.363 | 0.046 / 0.298 | 2.1 / 41.3 % |

Without `bad_rate_gain` the floors over all windows are 0.151, 0.106, 0.054 and 2.3 %.

**Where they overlap.** Within each set the floor and the ceiling separate except in hover, on
roll (the tripled gains' 0.291 against `weak_position_gain`'s changed 0.273) and on pitch (the
tripled gains' 0.358 against `stock-2`'s changed 0.323; the tripled gains' hover holds pitch at
0.067 rad/s, little over its noise). Across sets they overlap on roll: the right model's
climbs and descents (0.315, 0.343) score worse than the changed model's "other" windows (0.259
to 0.273), because the reference differs between regimes (roll moves 0.10 to 0.12 rad/s in the
climbs against 0.29 to 0.33 in "other").

**Where the changed model still gets a grade.** One table serves every axis and regime, so the
changed model passes (C) in sets where its error sits under 0.3 although it is well above the
right model's: roll in "other" on `stock-1`, `stock-2`, `stock-3` (0.259, 0.273, 0.264) and in
hover on `weak_position_gain` (0.273); yaw in hover on `stock-1`, `stock-3`, `bad_rate_gain`
(0.261, 0.242, 0.251) and in "other" on `stock-2` (0.298). In bold in the table. Yaw's errors
separate the two models everywhere by a factor 3 or more (floor 0.078 at most); its grades do
not. Over all windows of each flight the changed model grades none on every axis but
`stock-1`'s roll, 0.2998, on the C limit. The thrust separates by a factor 10 in every set.

## Why the floor is above the synthetic one: mostly the gyro's noise

On the synthetic flight the true model scores 0.05 to 0.07 at level 2 and about 0.31 at level
1; on SIH the right model scores 0.04 to 0.26 at level 2 (0.44 on one hold-out) and 0.28 to 0.77
at level 1. Before reading grades on that, the scoring was checked against SIH's
noise-free truth: the same samples with `vehicle_angular_velocity_groundtruth` (and its
differences) in place of the logged rates (and angular acceleration), scored by the same code
(`spike/sitl-logs/validation/truth_swap.py`):

| log | model | logged rates: roll, pitch, yaw (level 2) | ground-truth rates | ground truth, level 1 |
|---|---|---|---|---|
| model-stock (hold-out) | stock | 0.442, 0.064, 0.037 | 0.053, 0.036, 0.023 | 0.07, 0.05, 0.03 |
| model-changed (hold-out) | changed | 0.216, 0.085, 0.085 | 0.040, 0.030, 0.027 | 0.04, 0.03, 0.03 |
| stock-1 | stock | 0.150, 0.085, 0.054 | 0.049, 0.055, 0.018 | 0.05, 0.06, 0.02 |
| stock-1 | changed | 0.300, 0.393, 0.318 | 0.287, 0.405, 0.320 | 0.38, 0.48, 0.36 |
| bad_rate_gain | stock | 0.262, 0.259, 0.060 | 0.152, 0.181, 0.019 | 0.08, 0.09, 0.02 |
| bad_rate_gain | changed | 0.418, 0.411, 0.313 | 0.410, 0.409, 0.314 | 0.45, 0.54, 0.36 |

With the noise taken out the right model is at the synthetic floor on `stock-1` and the two
hold-outs (0.02 to 0.06; the other stock-gain flights were not swapped), and the changed model
barely moves: there the method
separates the two vehicles by a factor 6 to 18 (`stock-1`), and what narrows the gap on the
logged signals is the noise. On the tripled gains the right model stays at 0.15 and 0.18 on
roll and pitch even noise-free (logged 0.26): more than half of that floor is not noise but
something the model misses there, not explained here (below, and "Not done, and open"); the
factor there is 2.3 to 17.

SIH's gyro noise through the fit's 8 Hz band, measured as the logged rate minus the ground
truth through the same filter, is 0.033 to 0.039 rad/s on roll, 0.017 to 0.020 on pitch and
0.007 on yaw (on every run); on the stock-gain flights the right model's level 2 error is about
that noise over how far the rate moves in a window. The level 1 error of 0.3 to 0.8 is the
noise in the logged angular acceleration (with the ground truth it is 0.02 to 0.09).

The thrust bias of the right model, +1.5 to +2.3 % per flight and up to +3.7 % in aggressive
windows, is the model's `mu_z` (0.871 against SIH's 1.0; the model record's "`μ_z` 6 to 14 %
low"): with `mu_z` set to 1.0 the bias on `stock-1` is +0.6 % (aggressive +0.1 %), on
`bad_rate_gain` +0.4 % (−0.2 %). Validation sees a real error of the fit there, small.

## Rulings

Those from the build's ledger that changed what the spec or the plan said, in this record's
numbering (the ledger's in brackets), then Task 8's own.

- **R-1, a guard beside each hold-out span** (ledger R-4, Task 2). The fit leaves out 0.1 s
  (`HOLDOUT_GUARD_S`) on each side of every span; the model file records the spans unwidened,
  and validation scores strictly inside them. Reason: the samples interpolate slower topics
  (the motor commands, the specific force) onto the angular velocity's times, so a fitted
  sample beside a span could carry a held-out sample's value; the spec's "no filter runs
  across a block edge" covers interpolation too. Cost: 0.2 s of fit data per span. The spec is
  amended ("Model file, version 2").
- **R-2, the thrust bias's sign** (ledger R-6, Task 4). The bias is 100 × mean(predicted −
  measured) / mean(measured), over the signed mean, so it is positive when the model predicts
  more thrust than was flown (body z specific force is negative in flight). Reason: the spec's
  words say so; the plan's formula divided by the absolute mean, which made too much thrust a
  negative bias and contradicted the plan's own "near +40 %" for the 7 N model. Measured here:
  +43.8 to +45.4 %. The spec is amended with the sign stated.
- **R-3, validation's `w_z` is the ground velocity** (ledger R-5, Task 4). Validation takes the
  model samples with the ground velocity for the body z air speed and no wind, whatever the
  model's flights had; the scope note says so. Reason: a held-out or new flight has no drag fit
  of its own to give a wind, and the model job of `analyze` takes it the same way. Cost: the
  thrust score carries the wind's body z component, small at ordinary tilts (SIH has no wind).
  The spec is amended ("What is scored").
- **R-4, an axis without damping is scored with damping 0** (ledger R-7, Task 4). When the
  model has an axis's effectiveness but not its damping, both levels predict with the damping
  taken as 0, the trim is estimated as usual, and the axis's note says "damping taken as 0: the
  model has none". Reason: the export gives a missing damping the same treatment, and the
  score then shows what that costs; the alternative, "not scored", would hide a usable
  effectiveness.
- **R-5, the drag score is in-sample only for a flight the drag coefficients could have come
  from** (ledger R-9, Task 5): one listed in the model's flights and not held out whole. A log
  held out whole (`--holdout-log`) took no part in the drag coefficients (Task 2), so its drag
  score is a hold-out. Reason: the spec's reason for marking the drag in-sample (the drag job
  fits a whole log) does not apply to a log the build never fitted. The spec said "a flight that
  is in the model file is always marked in-sample"; amended.
- **R-6, scoring what can be scored** (ledger R-10, Task 5). When the log has no model samples
  but has drag samples, roll, pitch, yaw and thrust are "not scored: <the reason>" and the drag
  is scored; only a log with neither (or a vehicle that is not a multicopter) raises not
  applicable. Reason: the main design's rule that the engine reports what it can with what it
  has and names what is missing. The spec is amended ("What is scored").
- **R-7, the report's scope from the pooled logs** (ledger R-11, Task 7). In-sample logs stay out
  of the pool when any log is not, and the report says "in_sample" only when every pooled log
  is. Reason: the plan's sentence ("holdout when every log is holdout or new_flight")
  contradicted its own test, whose intent is that a pooled score on unseen data is not diluted
  by data the fit saw. The spec is amended ("Outputs").
- **R-8, the same log twice is refused** (ledger, Task 7): `validate` exits 2 naming both paths
  when two LOGs have one SHA-256. Reason: pooling a log twice double-weights its windows; a user
  who meant it gets an error with an obvious fix. The spec is amended ("Outputs").
- **R-9, what level 2 shows of a wrong lag** (ledger R-8, Tasks 4 and 8). The spec said level 2
  "shows what the fit's own criterion does not: a lag or delay that is wrong". Measured, a lag
  30 ms too long raises both levels by about the same absolute amount: on the synthetic flight
  level 1 by +0.057 and level 2 by +0.051; on SIH (the stock model with its lag set to the
  changed vehicle's 80 ms, `spike/sitl-logs/validation/lag_effect.py`) on `stock-1` roll level 1
  +0.048 and level 2 +0.068, pitch +0.077 and +0.111, yaw +0.011 and +0.027; on the stock
  hold-out pitch +0.057 and +0.070, yaw +0.035 and +0.056, roll (barely excited) no change.
  Against each level's own floor level 2 rises 1.45 to 2.5 times (synthetic 2.1) and level 1
  1.0 to 1.3 times (synthetic 1.18): level 1's floor is the noise in the measured angular
  acceleration, level 2's far lower. With SIH's noise-free rates both rise 4 to 6 times. So
  neither level is blind to a lag; level 2 is the one that tells it from the noise. The test
  (Task 4) states it in relative form; the spec's sentence is amended with these numbers.
- **R-10, the stock SIH model is fitted with `--holdout-every 5`, and a model without a lag
  says so** (Task 8). The plan's command, `--holdout-every 4`, gives `model-stock` a lag that is
  not determined: the point estimate is 50.2 ms (SIH's is 47.97), but over 5 % of the bootstrap's
  resamples put the delay at the search's edge, so the interval was widened to the bound
  (0.044 to 0.151 s, 213 % of the value) and the file writes no lag. Every other hold-out
  (every 3, 5 or 6 blocks, and none) determines it within 2 ms of 50 ms
  (`spike/sitl-logs/validation/lag_probe.py`); `model-changed` determines it at every 4. Scored
  without a lag, `fit.predict` takes none, and the stock model then scored roll and pitch
  worse on the stock flights (0.43, 0.41) than the changed vehicle's model (0.30, 0.39), with no
  word why. Two changes: the scoring now adds "lag taken as 0: the model has none" to every
  axis the commands drive when the model has neither the delay and lag nor their total
  (`validation._assumed`, `test_a_missing_lag_is_taken_as_zero_and_said`), and the floor is
  taken from the stock model fitted every 5th block (lag 50.1 ms). Reason: a model without its
  lag is a floor of the missing lag, not of the method, and reading grades on it would have
  made the right model look like the wrong one. The bootstrap's edge on the delay is the model
  milestone's code and is left open (below). The spec's Proof is amended.
- **R-11, the roll, pitch and yaw grade limits: a scale by meaning** (the controller's
  ruling, fix round 1). `GRADE_ERROR` is A ≤ 0.1, B ≤ 0.2, C ≤ 0.3. The plan's rule (A and B
  above every floor, "none" below every ceiling) is withdrawn: SIH leaves no room for it. Its
  floors are 0.041 to 0.151 on the stock-gain flights, 0.262 on the tripled gains and 0.442 on
  a hold-out with roll at 2.5 times its noise; its ceilings 0.300 to 0.418 over all windows and
  down to 0.242 per regime. A first version of this task fitted the limits into that gap (A
  0.2, B 0.27, C 0.29), which made the B and C bands 0.07 and 0.02 wide, fitted to seven flights.
  Reason for the scale: the level 2 normalised error is about the relative error of the model's
  gain (synthetic: 20 % wrong 0.185, 60 % wrong 0.50), so A, B and C read "about 10, 20, 30 %
  off", and "none" means worse than a B-graded coefficient's 25 % interval promises, which is
  when the warning should fire. No limit is placed between two measured values. Where SIH's two
  populations fall on it (the tables above): the right model A or B on the stock-gain flights,
  C on roll and pitch with the tripled gains (and none on the hold-out's barely moved roll,
  R-13); the changed model none on every axis over all windows of every flight, but for
  `stock-1`'s roll at 0.2998, on the C limit (the test pins it by its value, not by a grade),
  `stock-2`'s hover yaw at 0.3003 just over it (none), and C in eight regime sets ("Where the changed model still gets a grade"). In-sample scores
  are capped at C as before, so an in-sample error above 0.3 grades none. The drag keeps the
  spec's starting values in its own table (`GRADE_DRAG_ERROR`, 0.2, 0.4, 0.7), not set from any
  measured floor: the SIH model runs have no drag. The spec's Grade table and the plan's Global
  Constraints are amended.
- **R-12, the thrust limits stay the spec's** (the controller's ruling, fix round 1).
  `GRADE_BIAS_PCT` is A ≤ 2 %, B ≤ 5 %, C ≤ 10 %. The first version moved A to 2.5 % so that
  the right model's +2.0 and +2.3 % on `stock-1` and `stock-2` graded A; a limit moved so that a
  result passes is what the design's anti-goal forbids. The right model grades B on those two
  flights, and that is right: its `mu_z` is 0.871 against SIH's 1.0 (above), so it predicts too
  little drag in fast windows, +3.2 to +3.7 % in aggressive ones on four of the five flights
  (`weak_position_gain` +1.9 %). `stock-1`'s +2.03 % and `stock-3`'s +1.95 % sit on the 2 %
  limit, so the tests pin them by value, not by grade. In-sample, a thrust bias over
  10 % grades none.
- **R-13, a weakly excited axis is not hidden** (Task 8). The stock model's own hold-out (every
  5th block) holds roll at a pooled 0.082 rad/s about the window starts, 2.5 times SIH's roll
  noise in the band (0.033 rad/s); the right model's level 2 error there is 0.442, none (0.053
  with the ground truth). Raising `EXCITED_RATE_RAD_S` from 0.05 to 0.1 rad/s would have called
  it not excited, and was tried: it also made the synthetic flight's yaw not excited (its yaw is
  graded A at 0.05 with low noise), because one absolute value cannot be right for axes whose
  noise differs by a factor 5. So `EXCITED_RATE_RAD_S` stays 0.05, the hold-out test pins roll
  none with its error, and the spec says the rule is absolute, not relative to the log's noise.
- **R-14, the changed vehicle's effectiveness** (Task 8). The plan's brief called the changed
  vehicle's effectiveness 37.5 %, 50 % and 25 % low; that is its inertia. The effectiveness is
  thrust over inertia, 12.5 %, 30 % and 25 % low (above), and the roll's 12.5 % is why roll
  separates least.
- **R-15, the vehicle file is the flight's** (Task 8). Each log is validated with the vehicle
  file of the vehicle that flew it: the stock flights with `sih-stock.yaml` under either model,
  `model-changed` with `sih-changed.yaml`. Reason: the vehicle file gives the flight's mass and
  rotor positions (which validation checks against the model's), not the model's; both files
  have mass 1 kg and the same arms, so either would score the same here.

The final review's fix wave (the controller's rulings):

- **R-16, one log once** (I-2). `model` refuses two loaded logs of one SHA-256 (fitted or held
  out, under two names), naming both paths, and the model file refuses two flights of one
  `sha256`, naming the key. Reason: `model copy.ulg a.ulg --holdout-log copy.ulg` listed the
  hash twice, the held-out entry first, and validation then scored `a.ulg` as a hold-out, graded
  uncapped, on data the fit used.
- **R-17, a missing `mu_z` is taken as 0** (I-3). Thrust per kg without `mu_z` is scored with
  `mu_z` 0 and says "body z drag taken as 0: the model has none", as a missing damping (R-4) or
  lag (R-10); a missing thrust per kg stays "not scored". Reason: `mu_z` is the coefficient a
  hover-heavy flight is least likely to determine, and the thrust bias is what a simulator's
  hover depends on.
- **R-18, the drag's excitation is the drag job's rule** (I-4). The drag job calls a body axis
  flown when its air speed reaches `FLOWN_MS` (3 m/s, 95th percentile; `analyzers/drag/limits.py`,
  `flown`); it has no minimum sample count for it. Validation applies that function to the air
  speed with the wind `held_drag` solved: neither axis flown is "not excited: the air speed
  reached only X m/s", ungraded, no warning, and left out of the pooled drag; one flown is
  scored on that axis alone, and the note says so. Reason: with the true coefficients, calm
  synthetic drag flights at 1 and 2, 0.5 and 1, and 0.3 m/s graded B, C and none (0.284, 0.534,
  0.862), and `analyze --model` warned "the model does not predict this flight" against a right
  model; at 3 to 12 m/s it grades A (0.036). The model flight's hover, with drag in the model,
  is "not excited" too.
- **R-19, `in_sample` is a field** (I-5). Every axis score carries `in_sample`, true when it is
  on data the fit saw (every axis of an in-sample log, the drag of a flight the drag job
  fitted), in the results block and the validation file (`VALIDATION_VERSION` stays 1: no file
  of it was released); the CLI reads it, not the note's "in-sample" prefix (the note stays).
  Reason: the next plan's export manifest copies grades per axis without notes. The measure
  `validation.in_sample` (1 or 0) lets a check file require a hold-out.
- **R-20, a log that cannot be matched is in-sample** (M-2). `analyze --model` on a log it
  cannot hash scores it as a new flight with the note that it may be in-sample, and now also
  caps its grades at C and marks it `in_sample`. Reason: it may be a fitted flight; err to the
  safe side.
- **R-21, the model file says a log was held out whole** (M-10). Version 2 (unreleased) gains a
  required per-flight `fitted: true | false` (false: `--holdout-log`), written after `holdout_s`;
  a version 1 file reads as `fitted: true`. Validation uses it for the drag's in-sample rule
  (R-5) in place of inferring it from the in-air spans (a 1e-6 s tolerance, now gone). Reason:
  the next plan's "the flights' `thr_mdl_fac` when they agree" would otherwise count held-out
  logs, and the inference depended on the segmentation matching the build's.

Other calls of the build that changed the plan but not the spec: `format_validation` lives in
`cli.py` beside `format_model` (presentation belongs with the CLI); the atomic write became one
helper, `model_file.write_text_atomic`, used by both writers.

## The tests

`tests/engine/test_sitl_logs.py` (marker `sitllog`), on model files and validation files built
in a module-scoped temporary folder (not the kept ones):

- `test_the_model_validates_on_its_holdout[stock, changed]`: the lag determined; each scored
  axis graded as pinned (stock: pitch, yaw, thrust A; changed: roll C, pitch, yaw A, thrust B),
  except the stock model's roll, pinned by its value: none, 0.35 to 0.55 (R-13).
- `test_the_stock_model_validates_on_the_stock_flights[five]`: the grades of the table (roll B,
  pitch and yaw A or B, thrust A or B on the stock-gain flights; roll and pitch C on the tripled
  gains), the bias between +1 and +3 %.
- `test_the_changed_model_does_not_validate_on_the_stock_flights[five]`: thrust none with a bias
  of +40 to +50 %; roll, pitch, yaw none over all windows, but `stock-1`'s roll pinned by its
  value (0.295 to 0.305); in every set where both models are graded the changed error is the
  larger, and a grade lower wherever the stock model has a grade to lose (at least 12 sets per
  flight).
- `test_validation_stays_in_budget`: `analyze stock-1 --vehicle sih-stock.yaml --model` against
  the same without `--model`: measured 0.1 to 0.25 s more, of about 10 s (under 5 s required).

`tests/engine/test_validation.py`: `test_a_missing_lag_is_taken_as_zero_and_said` (R-10), the
grade edges of the tables (the in-sample cap included), and the 20 % wrong effectiveness
(0.185, B against the true model's A) where a test wants "worse than the true model".

## Export, replay and compare

2026-11-26. The second plan
([docs/plans/2026-11-25-export-replay-compare.md](../plans/2026-11-25-export-replay-compare.md)):
the SIH exporter, the replay plan, the replay flown in the gate, the comparison, and the proof on
PX4 SIH. Built in eight tasks on the branch `export-replay-compare`, each reviewed, then
reviewed whole and fixed in one wave (R-37 to R-39, "The final review" below); the ledger's
rulings P-1 to P-16 are numbered on here from R-22 (P-13, yaw, P-14 and P-16, the thrust fit, and
P-15, the thresholds, are Task 7's: R-31 and R-33 to R-35).

**The headline.** Three replays of `stock-1`'s plan by the stock SIH vehicle agree with the real
flight on every compared signal (roll 0.131 to 0.135, pitch 0.050 to 0.052, roll rate 0.241 to
0.250, pitch rate 0.173 to 0.193, normalised; `AGREE` 0.3). A vehicle with 1.6, 2 and 2 times the
inertia differs on roll rate (0.542) and pitch rate (0.727), and still agrees on the roll and
pitch angles (0.243, 0.131): on roll and pitch the rates are what separates. Yaw and yaw rate are
not compared on this flight, in any run: without the samples where the real flight fed yaw
forward, which an Offboard attitude replay cannot carry, the real yaw moves 0.53° RMS and its
rate 0.014 rad/s, under `QUIET`'s 1° and 0.05 rad/s (R-34, R-37). So the yaw axis is not tested
in closed loop here at all, and the inertia run is caught by roll and pitch rate alone. (Task 7
read yaw as agreeing for the same vehicle, 0.135 to 0.162, and differing for the inertia run,
0.470: the whole-branch review found both rested on a turn inside the samples left out, R-37.)
The export of the fitted stock model, flown, lands on the floor (every compared signal inside
the same-vehicle runs' range, thrust +0.62 %). The 40 % stronger vehicle reads +46.2 % thrust
(6.2 points over, every segment over 40, not explained) and its export (+39.1 %) +41.4 %; the
same vehicle +0.4 to +0.7 %. Three things the plan did not
expect were found and changed: the real flight's yaw feed-forward, which an Offboard attitude
replay cannot carry, made the same vehicle's yaw "differ" (0.50), and those samples are now left
out (R-34); yaw is compared absolute, not relative to the segment's start (R-33); and the
thrust measure is one fit of the speed difference over all segments, because the per-segment fit
the plan's Task 6 built scattered from +22 to +71 % for one +40 % vehicle (R-31). Not one segment
was cut short in any run: SIH's vertical drag holds even the +40 % climb near 4 m/s (R-32).

### What was built

- **The model's ratios as physical values** (Task 1, `19f1f3b`, `8befa9d`): `export/physical.py`
  (mass nominal 1 kg when not measured, `T_max`, inertia from the effectiveness, κ nominal
  0.016 m, the lag) and `export/curve.py` (the simulation's `THR_MDL_FAC`); a thrust curve
  nobody determined (`a` null and no flown `THR_MDL_FAC`) is exported as "assumed", not as
  flown (the review's one Important finding).
- **The exporter interface, the manifest and `spectra-flight export`** (Task 2, `d458027`):
  the registry under `spectra_flight.exporters`, loaded lazily by name (R-24's P-5);
  `manifest.json` and `MANIFEST.md` with the values, their sources and grades, what was assumed
  and dropped, and the validation summary.
- **The SIH exporter** (Task 3, `78a82ed`): `vehicle.params` in SIH's rotor order; the "when they
  apply" notes at 1 % (R-24).
- **`replay-plan`** (Task 4, `3787c23`, `9b757a1`): attitude and thrust setpoint segments at
  50 Hz and the controller's parameters, resolved against PX4 v1.15.4's own parameter list
  (R-25); above the fit's minimum height only (R-26); no `--model`, no `--vehicle` (R-22).
- **The replay in the gate** (Task 5, `93cabd7`): `run_sitl.sh` with `EXPORT` and `PLAN`,
  `fly.py --pattern replay`, `replay_lib.py`; paced by the autopilot's clock (R-28).
- **`spectra-flight compare`** (Task 6, `07fd8e4`): segments placed by their setpoints, the
  signals, the vertical measure, the tuning measures side by side; the rates low-passed (R-30).
- **The SIH proof, the thresholds and this part** (Task 7): yaw absolute (R-33) and without the
  real flight's yaw feed-forward (R-34); the thrust as one fit (R-31); the simulated rate's
  filter ended at what was flown (R-36); `AGREE`, `QUIET` and `RATE_LOWPASS_HZ` kept (R-35,
  R-30); `params/inertia-changed.params`; the `sitllog` tests below; the gate's README.
- **The whole-branch review's fixes** (one wave): yaw's motion without what is left out (R-37,
  which turns yaw into "not compared" on `stock-1`); a measured inertia with the nominal mass
  (R-38); a cut-short segment as the spec reads (R-39); and the smaller fixes listed in "The
  final review" below.

### The SIH replays

The plan: `replay-plan spike/sitl-logs/stock-1/flight.ulg --to sih --out
spike/sitl-logs/plans/stock-1`, 10 segments (nine of 15 s and one of 6.6 s, 46.0 to 187.6 s of
the log: the gate's hover and mission, above 3 m). The exports: `export
spike/sitl-logs/stock.model.yaml --to sih` and the same for `changed.model.yaml` (plan 1's
models, every 5th and every 4th block held out), into `spike/sitl-logs/exports/`. Each run
flown one at a time by `spike/sitl-logs/replay-batch.sh`, from the repository root:

| run | parameter file | export |
|---|---|---|
| `replay-smoke` (Task 5), `replay-same-1`, `replay-same-2` | `params/stock.params` | none |
| `replay-inertia` | `params/inertia-changed.params` (`SIH_IXX` 0.04, `SIH_IYY` 0.05, `SIH_IZZ` 0.06; the rest stock) | none |
| `replay-changed` | `params/model-changed.params` (also `SIH_T_MAX` 7, `SIH_Q_MAX` 0.15, `SIH_T_TAU` 0.08) | none |
| `replay-export-stock` | `params/stock.params` | `exports/stock` |
| `replay-export-changed` | `params/stock.params` | `exports/changed` |

Each exited 0, about 7 minutes; every `fly.log` has the ten segments flown (nine at 15.0 s,
the last at 6.6 s), none cut short, and `compare` places all ten in every run (121.6 s
compared). Each run's `applied.params` holds its file's values. The tables come from
`spike/sitl-logs/replay/` (`run.py`, the comparison of every run as `compare` makes it, at a
given low-pass and vertical start; `yaw_probe.py`, `yaw_trace.py`, `yaw_mask.py` for yaw;
`vertical.py`, `output_error.py`, `pooled_debug.py` for the thrust; `export_truth.py`); their
outputs are the `.txt` files beside them.

**Step 1, the exports against SIH's truth** (stock: `stock-1`'s logged parameters; changed:
`model-changed`'s, `model-changed.params` over them):

| parameter | stock: exported / truth | changed: exported / truth |
|---|---|---|
| `SIH_MASS`, `SIH_L_ROLL`, `SIH_L_PITCH` | 1, 0.2, 0.2 (exact) | 1, 0.2, 0.2 (exact) |
| `SIH_T_MAX` | 5.00195 / 5 (+0.04 %) | 6.95712 / 7 (−0.6 %) |
| `SIH_Q_MAX` | 0.100039 / 0.1 (+0.04 %) | 0.149081 / 0.15 (−0.6 %) |
| `SIH_IXX` | 0.0244617 / 0.025 (−2.2 %) | 0.0406897 / 0.04 (+1.7 %) |
| `SIH_IYY` | 0.0243711 / 0.025 (−2.5 %) | 0.0504915 / 0.05 (+1.0 %) |
| `SIH_IZZ` | 0.02945 / 0.03 (−1.8 %) | 0.0602639 / 0.06 (+0.4 %) |
| `SIH_T_TAU` | 0.052115 / 0.05 (+4.2 %) | 0.0810266 / 0.08 (+1.3 %) |
| `SIH_KDV` | 0.870976 / 1.0 (−12.9 %) | 0.935466 / 1.0 (−6.5 %) |
| `SIH_KDW` | 0.0239397 / 0.025 (−4.2 %) | 0.0242327 / 0.025 (−3.1 %) |
| `THR_MDL_FAC` | 0 / 0 | 0 / 0 |

Thrust within 0.6 % and inertia within 2.6 % (`SIH_IYY` −2.52 %), inside the model milestone's
acceptance (5 % and 10 %): the fit's accuracy, as the spec's Proof says, not the mapping's. `SIH_KDV` is `mu_z`
times the mass, and `mu_z` is the model record's "6 to 14 % low"; the lag is the fit's 50.1 and
79.0 ms through SIH's Euler step.

**Pooled, rates low-passed at 5 Hz** (normalised: the RMS difference over the real signal's RMS
about its segment means, or about each contiguous run of kept samples where some are left out,
R-37; "agrees" at 0.3 or less; yaw and yaw rate without the samples where the real flight fed
yaw forward, 22 % of them, R-34; regenerated at the final review):

| run | roll | pitch | yaw: RMS difference, verdict | roll rate | pitch rate | yaw rate | thrust % (drag 1/s) |
|---|---|---|---|---|---|---|---|
| replay-smoke | 0.135 | 0.051 | 0.355°, not compared | 0.247 | 0.187 | not compared | +0.44 (0.65) |
| replay-same-1 | 0.132 | 0.052 | 0.298°, not compared | 0.250 | 0.193 | not compared | +0.69 (0.76) |
| replay-same-2 | 0.131 | 0.050 | 0.298°, not compared | 0.241 | 0.173 | not compared | +0.71 (0.77) |
| replay-inertia | 0.243 | 0.131 | 1.03°, not compared | **0.542** | **0.727** | not compared | +0.32 (0.57) |
| replay-changed | 0.193 | 0.122 | 0.440°, not compared | **0.584** | **0.801** | not compared | +46.24 (1.16) |
| replay-export-stock | 0.134 | 0.050 | 0.327°, not compared | 0.242 | 0.174 | not compared | +0.62 (0.92) |
| replay-export-changed | 0.200 | 0.129 | 0.528°, not compared | **0.611** | **0.858** | not compared | +41.42 (0.98) |

In bold, "differs". Yaw and yaw rate are "not compared" in every run: once the feed-forward's
samples are left out, the real yaw moves 0.534° RMS about each contiguous stretch of kept
samples, under `QUIET`'s 1°, and its rate 0.0136 rad/s, under 0.05 (R-34, R-37). Task 7's
version of this table read yaw against its motion about each segment's mean (2.20°): 0.135 to
0.162 for the same vehicle, 0.470 ("differs") for `replay-inertia`, 0.200 and 0.240 for the
changed vehicle and its export, 0.149 for the round trip (the yaw section, below). The same
vehicle's three runs agree with each other to 0.004 on roll and pitch and 0.02 on the rates;
their yaw RMS differences are 0.298 to 0.355°. Every signal per segment is in
`run-5hz-skip0.5.txt`.

Per segment the verdicts overlap: the same vehicle's roll rate is 0.14 to 0.65 per segment, the
inertia run's 0.44 to 0.85; only the pooled verdict separates them (a limit, below).

**The measures side by side** (the tuning job on the compared spans): the same vehicle's rate
rise times are within 0.002 s of the real flight's (0.112 and 0.113 s, spread 0.001), overshoot
within 0.007; `replay-inertia` 0.176 and 0.227 s, overshoot 0.010 and 0 against 0.038 and
0.044; `replay-changed` 0.127 and 0.157 s, overshoot 0.127 and 0.088. The yaw rate's tracking
error is 0.084 rad/s simulated against 0.126 real, and the yaw attitude's 0.074 against 0.040,
for the same vehicle: the feed-forward again (R-34), in a table that does not leave it out.

**The rates' low-pass** (R-30), pooled roll rate / pitch rate:

| cutoff | the same vehicle (smoke, same-1, same-2, export-stock) | replay-inertia | replay-changed |
|---|---|---|---|
| 5 Hz | 0.241 to 0.250 / 0.173 to 0.193 | 0.542 / 0.727 | 0.584 / 0.801 |
| 8 Hz | 0.297 to 0.307 / 0.199 to 0.217 | 0.568 / 0.733 | 0.613 / 0.810 |
| 10 Hz | 0.325 to 0.336 / 0.212 to 0.229 | 0.582 / 0.735 | 0.626 / 0.812 |
| none (Task 6) | 0.59 / 0.36 (`replay-smoke`) | | |

At 8 and 10 Hz the same vehicle's roll rate goes over 0.3; at 5 Hz it is 0.05 under. Roll's
floor is the gyro's noise (SIH's 0.033 to 0.039 rad/s in an 8 Hz band, plan 1's "Why the floor
is above the synthetic one") against this flight's small roll motion (0.19 rad/s RMS).

### Yaw

As built by Task 6, yaw (relative to each log's yaw 2 s into the segment) read 0.497 to 0.504
for the same vehicle, "differs", and yaw rate 0.335 to 0.337. Where it comes from
(`yaw_probe.py`, `yaw_trace.py`, per segment of `replay-same-1`):

- It sits in the five segments where the real setpoint turned (3, 4, 5, 7, 8: yaw spans of 21 to
  109°, 1.7 to 6.3° RMS of difference), not in the other five (0.09 to 0.46°). The two
  same-vehicle runs agree with each other to 0.1° per segment: it is systematic.
- `stock-1`'s `vehicle_attitude_setpoint.yaw_sp_move_rate` is set on 9031 of its 25 107 samples
  (up to 0.785 rad/s, 45°/s, `MPC_YAWRAUTO_MAX`'s); in every replay it is NaN in Offboard. PX4
  v1.15.4 adds it to the rate setpoint as a feed-forward about the world z axis
  (`mc_att_control_main.cpp:296`, `AttitudeControl.cpp:100`).
- In a turn (segment 3) the setpoint ramps at 45°/s; the real vehicle follows within about 1°,
  the simulated one lags 17 to 18° throughout. A P attitude loop lags a ramp by its rate over
  its gain: 45 / `MC_YAW_P` 2.8 = 16.1°. Both PX4s received the same setpoint: the simulated
  log's `yaw_body` matches the real one's to 0.2° at the aligned time.
- The method added to it: with yaw taken relative to its value at 2 s, a segment whose 2 s mark
  falls in a turn carries that instant's difference over all of it (segment 7: 16.3° against
  4.9° absolute; segment 6: 2.2 against 0.46). The two logs' yaw frames agree (the absolute
  difference's mean is 0.1° off the turns).

Pooled, normalised (`yaw_mask.py`; "without the feed-forward": the samples more than 2 s after
the last real feed-forward over 0.01 rad/s, 78 % of them):

| run | yaw, relative (Task 6) | yaw, absolute | yaw, absolute, without the feed-forward | yaw rate | yaw rate, without |
|---|---|---|---|---|---|
| replay-smoke | 0.504 | 0.290 | 0.162 | 0.336 | quiet |
| replay-same-1 | 0.504 | 0.287 | 0.136 | 0.337 | quiet |
| replay-same-2 | 0.497 | 0.285 | 0.135 | 0.335 | quiet |
| replay-inertia | 0.720 | 0.360 | 0.470 | 0.577 | quiet |
| replay-changed | 0.542 | 0.274 | 0.201 | 0.388 | quiet |
| replay-export-stock | 0.503 | 0.288 | 0.149 | 0.339 | quiet |
| replay-export-changed | 0.550 | 0.277 | 0.241 | 0.400 | quiet |

(The probe's "without" column matched `compare`'s pooled yaw as Task 7 built it to 0.001. Its first version timed
the feed-forward by the ULog's raw timestamps, 0.284 s off the engine's time base (the log's
start), and read 0.140 to 0.226 there, 0.017 under `compare` on `replay-changed` and 0.014 on
`replay-export-changed`; those first numbers went into Task 7's first report, not here.) With the
feed-forward in, yaw's floor (0.29) and the inertia run (0.36) are too close to set anything on
and the changed vehicle (0.27) sits under the floor; without it Task 7 read yaw as separating the
inertia run (0.47 against 0.14 to 0.16), a reading the final review withdrew (the next
paragraph). Yaw rate off the turns is 0.0137 rad/s RMS, under `QUIET`: on this flight yaw's rate
is only excited where the replay cannot follow it.

**Corrected at the final review (R-37): yaw is not compared on this flight either.** The
"without" column took the real yaw's spread about the mean of all kept samples of a segment. In
segment 8 those samples sit on two levels, 344° before the turn and 358° after it: the 14° step
happened entirely inside the samples left out, and that one segment gave 94 % of the pooled
denominator (the real yaw's RMS about its kept mean 6.65° there, 0.07 to 1.05° in the other
nine, 2.20° pooled). About the mean of each contiguous run of kept samples the pooled real yaw
moves 0.534°, under `QUIET`'s 1° (`yaw_runs.py`, `yaw_runs.txt`):

| run | yaw RMS difference | normalised, as Task 7 built it | segment 8 alone, as built |
|---|---|---|---|
| replay-same-1 | 0.298° | 0.136 | 0.021 |
| replay-inertia | 1.03° | 0.470 | 0.143 |
| replay-changed | 0.440° | 0.200 | 0.074 |

Per segment, as built, the same vehicle read 0.29 to 1.27 in nine of the ten segments and 0.021
in segment 8 (`replay-same-1`). So "the same vehicle agrees on yaw" passed because the test was
weak, and "the inertia run's yaw differs (0.470)" was judged on the same inflated base. The yaw
axis is not tested in closed loop on `stock-1` at all, its angle or its rate; the inertia run is
caught by roll and pitch rate; R-34's option A (the feed-forward in the replay) is the first
thing plan 3 needs for yaw (done there: R-40, yaw and yaw rate judged on `stock-1`). Regenerated with the drivers here: of `run-5hz-skip0.5.txt`,
`run-8hz-skip0.5.txt`, `run-10hz-skip0.5.txt`, `run-5hz-skip0.txt` and `run-5hz-skip1.txt`
(the earlier ones kept in `replay/before-final/`), only the pooled yaw and yaw rate entries
(yaw "not compared"; the real yaw rate's RMS 0.0136 rad/s, not 0.0137) and segment 8's yaw
cell ("-", not 0.017 to 0.024) changed; every other number is the same.

### The vertical measure

Task 6 built P-1's fit per segment (two unknowns, the thrust error and the drag, in the
equation's integral form, from 0.5 s into the segment) and reported their mean over the
segments. On `replay-changed` (+40 %) its segments read +22.3 to +70.9 % (mean +44.5 %), and the
thrust followed the fitted drag (segment 8: drag 1.77, +70.9 %; segment 7: 0.54, +22.3 %):
after about 1 / μ the speed difference settles at −ε·a_T / μ and only the first second tells ε
from μ. With the drag held at SIH's 1.0 every segment read +37 to +43 % (`vertical.py`). The
controller's ruling: one ε and one μ over all segments, with the real vehicle's vertical thrust
acceleration, g − v̇_z,real, as the forcing (R-31). The order of events: the pooled fit was
first built as ruled, in the equation's integral form, and read `replay-changed` as +11.4 %; the
fit to the speed difference itself (output error) was chosen after that, and checked on a
constructed speed difference with a known truth (R-31, the test below). On the runs it reads
`replay-changed` as +46.2 % (6.2 points, 15 %, over its +40, every segment over 40) and
`replay-export-changed` as +41.4 % (truth +39.1) (`output_error.py`, `pooled_debug.py`):

| run (truth) | integral form, from 0 / 0.5 / 1 s | as built (output error), from 0 / 0.5 / 1 s | drag, as built, 0 / 0.5 / 1 s | per segment, as built, from 0.5 s |
|---|---|---|---|---|
| replay-smoke (0) | | +0.59 / +0.44 / +0.31 | 0.81 / 0.65 / 0.49 | −1.8 to +1.9 |
| replay-same-1 (0) | +0.37 / +0.20 / +0.06 | +0.72 / +0.69 / +0.55 | 0.79 / 0.76 / 0.61 | −1.6 to +1.9 |
| replay-same-2 (0) | +0.37 / +0.20 / +0.06 | +0.74 / +0.71 / +0.58 | 0.79 / 0.77 / 0.63 | −1.5 to +2.0 |
| replay-inertia (0) | +0.28 / +0.21 / +0.12 | +0.39 / +0.32 / +0.26 | 0.71 / 0.57 / 0.47 | −1.3 to +1.2 |
| replay-changed (+40) | +21.5 / +11.4 / +3.9 | +40.3 / +46.2 / +45.0 | 1.01 / 1.16 / 1.13 | +42.4 to +49.6 |
| replay-export-stock (+0.04) | +0.11 / +0.05 / −0.05 | +0.65 / +0.62 / +0.35 | 0.96 / 0.92 / 0.58 | −2.8 to +3.4 |
| replay-export-changed (+39.1) | +23.5 / +15.7 / +8.4 | +37.1 / +41.4 / +38.3 | 0.87 / 0.98 / 0.90 | +33.7 to +44.2 |

Per segment: that segment's thrust error with the drag held at the pooled value, a diagnostic
of the spread. SIH's vertical drag is 1.0 1/s on both vehicles. The integral form compares the
integrated equation, d(t) − d(t₀) = −ε ∫a_T − μ ∫d, and any small mismatch of ε/μ (the steady
difference on `replay-changed` is −4.2 m/s where 0.4 g / 1.0 gives −3.9) grows over the segment
into metres per second; the late samples outweigh the rest and the fit lowers μ to cut the
growth (μ 0.23, ε +11 %). The output-error form compares the speed difference the model makes,
d(t₀) e^(−μτ) − ε ∫ e^(−μ(t−s)) a_T ds, where such a mismatch stays a bounded offset.

`VERTICAL_SKIP_S` stays 0.5 s: no reading of the table gives another value a reason that is not
"it reads closer to 40" (0 s does, for `replay-changed`). It is a limit: from 0 to 0.5 s
`replay-changed` moves 5.9 points (13 % of its value) and `replay-export-changed` 4.3 (11 %),
more than a tenth. The same vehicle reads +0.3 to +0.7 % at every start, a small positive bias
not explained here (the real vehicle's own drag term, left out of a_T, is one candidate,
probed and kept in the third plan, C-5 and R-42, after which the same vehicle reads +0.17 to
+0.20 %). The fitted drag on the same vehicle (0.49 to 0.81) is not SIH's 1.0: with the
two vehicles alike the speed difference barely moves, and μ is weakly determined; it does not
matter to ε there.

The synthetic replay pair reads a +40 % thrust (`t_max_n` 7 against 5) as +30.7 % in either
form, and +33 % even with its body z drag set to 0, and +20 % as +16.4: the synthetic vehicle's
own thrust in Offboard is not 1 + ε times the real one's at large ε (11 % of the simulated flight's
motor samples are at 1). Not looked into further; the synthetic tests keep the plan's +5 %
(it reads +5.08 %), and the fit itself is tested on a speed difference solved from its own
equation (below).

### Rulings, export, replay and compare

The ledger's (in brackets), then Task 7's own.

- **R-22, `replay-plan` takes no model and no vehicle file** (P-3, P-11). A plan belongs to a
  log; the same plan is flown against the stock simulator for the floors and against any
  export. The allocation geometry written is the log's own, so a vehicle file had nothing to
  drive. Cost if wrong: an option to add back. The spec's "How the pieces connect" is amended.
- **R-23, `--to` must be a registered exporter** (P-4): `replay-plan --to NAME` exits 2 listing
  the targets otherwise, as `export` does. Reason: a target nobody can export to has no
  simulator to replay in. Cost: a private simulator without an exporter needs a one-line change.
- **R-24, the SIH exporter's "when they apply"** (P-6, P-5): per-axis damping is dropped-noted
  when a determined axis's `KDW / I` differs from its `damp_*` by over 1 %; rotors off the
  rectangle when the spread of |x| or |y| is over 1 % of its mean; "the drag not written" when
  both `mcoef` and `mu_z` are determined. Exporters load lazily by name. Cost: a note more or
  less in a manifest.
- **R-25, the allow-list against the pinned build's own list** (P-7): `controller.params`'s
  allow-list is resolved against PX4 v1.15.4's `parameters.json` (1885 names, read from the
  build volume) into `IN_TARGET`; a log's allow-listed name not in it is left out and noted.
  Reason: a hand-kept list of what v1.15.4 lacks would drift. Cost: a rename.
- **R-26, replayable time is above the fit's minimum height** (P-10): in the air and above
  `min_height` (3 m on SIH); the stretch below is skipped with "below N m: taking off or
  landing". Reason: replaying a takeoff's thrust (0.12 to 0.3 of full, against a hover's 0.49)
  at 60 m drops the simulated vehicle while the real one stood on the ground (`stock-1`'s first
  plan had 11 segments, its first holding the takeoff's ramp down to 0.16). Cost: a few seconds
  of every flight not replayed. The spec's "Replay plan" is amended. Corrected at the final
  review: the cost is the whole flight for a low one. Of the seven public logs, four have
  nothing above 3 m to replay (the table in "Not done, and open"); the 3 m is the fit's
  ground-effect rule, more than a takeoff ramp or a touchdown needs. The rule is not changed
  here; what "replayable" means for a low flight is plan 3's.
- **R-27, the synthetic flight's angle doublets** (P-9): `model_flight_log`'s doublets are rate
  setpoints after its attitude loop, which an attitude replay cannot reproduce; a knob
  `angle_doublets` makes them steps of the attitude setpoint, and `replay_pair` uses that flight
  as the real one. Cost: a synthetic knob.
- **R-28, the replay is paced by the autopilot's clock** (Task 5). PX4 SIH in Docker runs about
  2 % slower than real time; paced by the wall clock, every Offboard span came out 0.31 s short
  of 15 s (`replay-smoke-wallclock`, 14.68 to 14.70 s); by the attitude telemetry's timestamps
  each lasts its segment within 0.04 s (15.012 to 15.036 s). The sample sent is the one held at
  that time, never a count of sends. Between segments the vehicle repositions over the takeoff
  point at 60 m facing the segment's start heading, in Hold. The spec's "Flying a replay" is
  amended.
- **R-29, the plans and runs are kept under `spike/sitl-logs/`** (P-8), git-ignored, commands
  from the repository root, as plan 1's logs.
- **R-30, the body rates are low-passed, at 5 Hz** (P-12, and Task 7). Both logs' rates go
  through a zero-phase 2nd-order Butterworth at `RATE_LOWPASS_HZ` before they are differenced;
  the angles are not filtered. Reason: unfiltered, two flights of one vehicle differ on their
  independent gyro noise (0.59, 0.36, 0.36 on `stock-1` against `replay-smoke`). 5 Hz is kept:
  it leaves the widest gap between the floor and the inertia run, and at 8 and 10 Hz the same
  vehicle's roll rate is over 0.3 (table above). Cost if wrong: a model error that shows only
  above 5 Hz, the rate loop's own bandwidth, is not seen by the direct difference; the measures
  (rise time, overshoot) still show it. A doubled roll inertia is worth 0.31 in closed loop on
  the synthetic pair (the rate loop gives most of it back), so the synthetic verdict test uses
  three times the inertia and another test pins what twice is worth.
- **R-31, the thrust: one fit of the speed difference over all segments** (P-1, the
  controller's ruling in Task 7, and Task 7's form of it). `thrust_pct` is 100·ε and `drag_1_s`
  μ of one least-squares fit over every compared segment of d(t) = d(t₀) e^(−μ(t−t₀)) −
  ε ∫ e^(−μ(t−s)) a_T(s) ds, each segment from its own t₀ = `VERTICAL_SKIP_S` (0.5 s) after its
  start, a_T = g − v̇_z,real (the thrust that was commanded, 0.37 to 0.65 of full on `stock-1`),
  0 ≤ μ ≤ 5 1/s; ε linear at each μ, μ by a bounded scalar search. Per segment the file keeps
  `dv_diff_m_s` (the spec's plain difference) and that segment's ε with μ held at the pooled
  value. Assumptions, in the docstring: the same vertical drag on both vehicles; the real
  vehicle's own drag term μ·v_z,real left out of a_T. Reason: per segment the two unknowns are
  not separable (above); over all segments they are, and both are the vehicle's. The ruling
  wrote the fit in the equation's integral form. It was built that way first and read
  `replay-changed` as +11.4 %; after that the output-error form (the same model, unknowns,
  forcing, pooling and start) was chosen, checked on a constructed speed difference with a
  known truth, and ratified by the controller. That form reads `replay-changed` as +46.2 % and
  the constructed +40 % as +39.1 % (the integral form: +35.2 %; the test below). The
  constructed case tells the two forms apart because it holds the μ·v_z,real term `compare`
  leaves out of the forcing: on data that obeys the fitted model exactly both forms read
  exactly (ε 0 and 0.4 with the real vehicle level, both). Cost if wrong: the vertical code
  reworked once more; the integral form's numbers are in the table to compare with.
- **R-32, cut segments as flown** (P-2). The plan expected `replay-changed` to leave the height
  band; with SIH's vertical drag (1.0 1/s at 1 kg) its +40 % climb settles near 4 m/s, about
  55 m in 15 s from 60 m, under 150 m. No segment of any run was cut; the test pins that. The
  spec's Risk "Replay drift" is amended with the climb with drag. Its reading of the spec's
  "cut short ... is reported and left out" is the final review's R-39.
- **R-33, yaw is the absolute difference, wrapped** (Task 7, the controller's ruling). `compare`
  takes simulated minus real yaw wrapped to (−180, 180], not each relative to its value at
  `SKIP_S`. Reason: the replayed yaw setpoint is absolute and each PX4 tracks it in its own
  estimate, whose frames agree; relative to the start, a transient at 2 s became an offset for
  the whole segment (segment 7: 16.3° against 4.9°). Cost if wrong: a log whose yaw estimate
  drifted from the simulator's frame reads as a yaw difference; none here. The spec's
  "Compare" is amended.
- **R-34, the real flight's yaw feed-forward is left out** (Task 7, the controller's ruling:
  option B now, A for plan 3). The samples where the real log's
  `vehicle_attitude_setpoint.yaw_sp_move_rate` (canonical `attitude_setpoint.yaw_sp_move_rate`,
  NaN read as 0) was over `YAW_FF_MIN_RAD_S` 0.01 rad/s, each sample held until the next, and
  `YAW_FF_SETTLE_S` 2 s after, are left out of yaw and yaw rate; the note gives the share and
  the reason ("22 % of the samples left out: the real flight's yaw feed-forward, which an
  Offboard attitude replay does not carry"); what is left is compared, or "not compared" under
  `QUIET`. A log without the field leaves nothing out. Roll, pitch and their rates untouched.
  The limit: a feed-forward of 0.01 rad/s leaves a lag of 0.2° at `MC_YAW_P` 2.8, under
  `QUIET`'s 1°; the settle time: the lag decays with about 1 / `MC_YAW_P` (0.36 s), so 2 s
  leaves under 1 % of the 17° measured. Reason: the replay cannot follow it (option A below),
  and the floor must not be made to "agree" by a threshold above what a changed vehicle scores.
  Why not A now: a new plan format, a `fly.py` rework on a MAVSDK path not used here before,
  and six re-flights; plan 3 is written after this and can take it with the public logs in
  hand. Cost if wrong: yaw's part of an exported model (`eff_z`, κ, `I_zz`) is checked in
  closed loop only where the vehicle was not fed forward; on `stock-1` that is the yaw angle
  alone, and yaw's rate is not tested in closed loop at all. Corrected by R-37: on `stock-1`
  neither is; what is left after the feed-forward barely turns.
- **R-35, `AGREE` 0.3 and `QUIET` (1°, 0.05 rad/s) stay** (Task 7, by the brief's Step 3 rule).
  Every same-vehicle run agrees on every compared signal, the largest 0.250 (roll rate, 0.05
  under); `replay-inertia` differs on roll rate and pitch rate (0.542, 0.727). Its inertia
  changed on all three axes and the brief's Step 3 asks for the rates of all three, but yaw
  rate is not compared on this flight (R-34), and since the final review neither is the yaw
  angle (R-37; Task 7 had it differ at 0.470): the yaw axis is not judged on this flight. No
  threshold lies between overlapping values: the pooled floor and the inertia run do not
  overlap on roll rate or pitch rate. One value serves angles and rates; the
  angles do not separate the inertia run (roll 0.243, pitch 0.131) and are not asked to. Cost if
  wrong: `AGREE` rests on one flight of one simulator, and the roll-rate floor is 0.05 under it
  (below).
- **R-36, the simulated rate's filter ends at what was flown** (Task 6's review, fixed in Task
  7). The rates' filtered stretch starts 1 s before the compared span on both sides and reaches
  1 s past its end on the real side only: on the simulated side that second is Hold (the vehicle
  levelling), which the zero-phase filter carried back into the span's last 0.1 s. Measured
  effect: under 0.001 on every pooled rate (roll rate 0.240 to 0.241 on `replay-same-2`, pitch
  rate 0.175 to 0.174 on `replay-export-stock`).

The whole-branch review's (2026-11-26):

- **R-37, a signal's motion is taken about each contiguous run of kept samples** (I-1, the
  controller's ruling). The spread of the real signal, the denominator of `normalised` and
  `QUIET`'s test, is summed about the mean of each contiguous run of the samples kept, not about
  the segment's mean; with nothing left out the run is the segment, so roll, pitch and their
  rates do not move (the regenerated tables match Task 7's on them to the digit). The numerator
  is unchanged. Reason: a turn inside the samples left out for the feed-forward (R-34) moves the
  level between the runs, and that is motion the method itself leaves out; on `stock-1` it was
  94 % of yaw's pooled denominator (the yaw section). Result: yaw is "not compared" in every run
  of `stock-1`, yaw rate as before. Cost if wrong: on a flight that turns only under the
  feed-forward, yaw says nothing; a real yaw error of 1° RMS, as the inertia run's, goes
  unjudged. The spec's "Compare" and the plan are amended.
- **R-38, a measured inertia is exported only with a mass that is not nominal** (I-2, the
  controller's ruling). With the nominal mass (neither `--mass-kg` nor the model's `mass`) every
  inertia comes from the effectiveness, and a measured one is listed under `assumed` as not
  used, with its value ("inertia_xx 0.03 kg m^2 (measured) not used: the mass is nominal, and
  with it a measured inertia would break the ratios; taken from the effectiveness"). With a
  given or modelled mass it is exported as measured, as before. Reason: the simulation keeps
  the vehicle's motion only through its ratios; a measured inertia beside a nominal mass gave
  `T_max / I_xx` of 100 for an `eff_x` of 200 (the reviewer's probe), while the manifest said
  motion was the vehicle's. Cost if wrong: a measured inertia that was right is not used with a
  nominal mass; the export still keeps the vehicle's motion through the effectiveness, and the
  manifest names it. The spec's "Ratios to physical values" is amended.
- **R-39, a segment cut short is compared over what was flown** (I-6, the controller's ruling).
  The spec's "Alignment" says a segment that "was cut short, is reported and left out"; as
  built (the plan's Task 6, its test `test_a_cut_segment_is_reported`) it is reported and
  compared from `SKIP_S` to where it ended, when `MIN_COMPARED_S` or more is left. The built
  behaviour stands. Reason: a segment that left the height band did so because its thrust
  differed, the result the anti-goal ("no height controller hides a thrust error") wants
  reported, and its attitude and rates until then are as good as any. Cost if wrong: a cut
  segment's last seconds, a vehicle leaving the band, weigh in the pooled values; on SIH no
  segment was cut (R-32). The spec's "Alignment" is amended.

### The final review

The whole branch was reviewed after Task 7 (no Critical finding; seven Important, fixed in one
wave with the minor ones a user meets). Besides R-37 to R-39:

- **`export` refuses what it cannot use** (exit 2, nothing written, the value named): a mass
  that is not a positive number (`--mass-kg -1` had written `SIH_MASS -1`; 0 was an internal
  error, `ZeroDivisionError`), a required coefficient that is not positive (an effectiveness
  of 0 was the same), and a `--thr-mdl-fac` outside 0 to 1 (2 was read as 1 while the note
  printed 2).
- **The manifest says what the export does.** With only `mu_z` determined it said the
  horizontal drag was taken as 0 while `SIH_KDV` (mass · mu_z) acts in every direction; with
  damping determined on some axes it said "taken as 0 on those axes" while `SIH_KDW` acts on all
  three. The SIH exporter now replaces those notes with its own (`SIH_KDV ... acts in every
  direction, the horizontal included`; the undetermined axes with the damping SIH gives them,
  `KDW / I`). When the fitted flights' `THR_MDL_FAC` disagree by more than 0.01 the note says so
  with their values, not "no fitted flight carries" it. The grade C note names what was
  exported (an `eff_x` replaced by a measured inertia is not named). `MANIFEST.md` leaves out a
  validation value that is not there ("bias - %").
- **The seam between the engine and the gate has a test**
  (`tests/test_sitl_gate_scripts.py::test_the_engine_and_the_gate_agree_on_the_plan_and_the_parameters`):
  a plan written by `write_plan` loads with `replay_lib.load_plan`, whose rate, format and
  version are the engine's (each file still states them, the gate cannot import the engine),
  `setpoint` gives the engine's samples, and an SIH export's `vehicle.params` and a written
  `controller.params` merge into lines `run_sitl.sh`'s rule accepts.
- **`replay-plan`**: a log whose motor outputs are not `actuator_motors` (or has none) gets a
  plan note that a saturated motor was not looked for; an 8-rotor log reads "the log has 8
  rotors", not "the model"; a remnant under one 50 Hz sample is not listed as a stretch
  ("31.0-31.0 s shorter than 4 s" on `0e913883`), and log times print without "-0.0".
- **`compare`**: the thrust fit's first-order response is a recursion whose factors are at
  most 1 (the closed form overflowed past about 142 s at μ = 5, and `--segment-s` is bounded only
  by `--max-s`); when no segment has `MIN_COMPARED_S` to compare the notes say so, not "not in
  both logs"; a segment whose roll and pitch setpoints do not move says why it was not found;
  the printed thrust carries its per-segment range, and `comparison.json` records
  `vertical_skip_s` and `max_drag_1_s`; both logs print by the paths given (a replay's log and
  often the real one are both `flight.ulg`).
- Smaller: the CLI's exit-code text names `export`, `replay-plan` and `compare`; an exporter's
  file name with ":" (`C:x`) is refused; two tests matched the folder's name instead of the
  refusal, one read text where only bytes show a CR.

Other calls that changed the plan but not the spec: the synthetic yaw test uses a yaw doublet of
0.13 rad, the largest that pins no motor (0.14 does; the pair's default 0.1 leaves yaw at
0.80°, under `QUIET`); the comparison file records `yaw_feed_forward` (its limit and settle
time) and its per-segment vertical entries lost `drag_1_s` (one drag per comparison).

### The tests

`tests/engine/test_compare.py` (synthetic): `test_the_same_vehicle_agrees_on_yaw` (the 0.13 rad
yaw doublet, 1.03° RMS, agrees at 0.091, nothing left out), `test_yaw_is_the_absolute_difference_wrapped`
(one degree across the wrap reads 1°; a 10° spike at `SKIP_S` stays a spike),
`test_the_yaw_feed_forward_is_left_out` (`yaw_sp_move_rate` 0.3 rad/s over 3 s of the first
segment: 5 s of it left out, 38 %, said in the note of yaw and yaw rate; roll, pitch and the
other segments unchanged), `test_the_thrust_fit_reads_the_speed_difference_itself` (ten spans
solved from d' = −ε a_T − μ d with the real vehicle's whole a_T, its speed swinging ±0.5 m/s: ε
0.4 read within 0.015, μ 1.0 within 0.05; the integral form read 0.352; at ±1.5 m/s 0.355, the
cost of leaving the real vehicle's drag out), and `test_a_thrust_error_is_vertical` (+5 %
within 4 to 6, every segment within 3 to 7). `tests/engine/test_sitl_logs.py` (marker
`sitllog`; the plan, the exports and the comparisons made in a temporary folder):

- `test_the_same_vehicle_is_the_floor[replay-smoke, replay-same-1, replay-same-2]`: every
  segment flown in full, every compared signal agrees under its bound (roll 0.16, pitch 0.06,
  roll rate 0.28, pitch rate 0.22: each at least a tenth over the largest measured), thrust
  +0.2 to +1.0 %. Since the final review yaw and yaw rate are pinned "not compared" in every
  run: the real yaw's RMS 0.48 to 0.59° (0.534 measured), its note "22 % of the samples left
  out", yaw rate "too little motion", and yaw's RMS difference in a band a tenth either side of
  each run's measured value (0.355, 0.2985, 0.2976, 1.033, 0.4402, 0.3272, 0.5277°). Task 7's
  version had yaw "agrees" at 0.19 or less.
- `test_a_changed_vehicle_is_caught`: `replay-inertia` flown in full, roll rate and pitch rate
  "differ" at 0.45 and 0.6 or more and at least twice the largest value of the three
  same-vehicle runs (0.542 against 0.250, 0.727 against 0.193), roll and pitch angles agree,
  yaw not compared, thrust 0 to +1 %; `replay-changed` and `replay-export-changed` flown in full
  (none cut), thrust +43 to +49 % and +38 to +45 %, drag 0.9 to 1.3, both rates "differ". Task
  7's version had the yaw angle "differ" at 0.4 or more (0.470).
- `test_the_exported_fit_flies_like_the_vehicle`: `replay-export-stock` agrees on every signal
  that agrees at the floor, within 0.03 of the three floor runs' range, yaw not compared, thrust
  +0.2 to +1.0 %.
- `test_the_exported_parameters_are_near_the_truth[stock, changed]`: the fits made here,
  exported: mass and arms exact, thrust and yaw torque within 1 %, inertia within 4 %, lag and
  damping within 6 % (each a quarter or more over the largest measured, inside the model
  milestone's acceptance), `SIH_KDV` 0.86 to 0.88 and 0.93 to 0.94, `THR_MDL_FAC` 0.

The final review's tests: `test_a_step_inside_the_left_out_samples_is_not_motion` (R-37: kept
yaw on two levels 14° apart with the step inside the left-out stretch reads its ripple, 0.07°,
not the step, and "not compared"; with nothing left out the spread is about the segment's
mean, to 1e-12), `test_the_thrust_response_cannot_overflow` (290 s at μ = 5: finite, no
warning; on 15 s the closed form's value to 1e-9), `test_nothing_compared_says_why`,
`test_a_segment_with_still_setpoints_says_why_it_is_not_found`; in `test_export_physical.py`
the nominal mass with a measured inertia (R-38), the grade C note, a mass and a required
coefficient that cannot be used, the fitted flights that disagree; in `test_export_sih.py` the
drag and damping notes; in `test_replay.py` the saturation note, the remnant under one sample,
the log's rotors, `span_text`; in `test_cli.py` the options that cannot be used, the exit-code
text, the paths printed; the gate's contract test above.

## Yaw, Gazebo and real flights

2026-11-26. The third plan
([docs/plans/2026-11-26-yaw-gazebo-real-flights.md](../plans/2026-11-26-yaw-gazebo-real-flights.md)):
the yaw feed-forward in the replay, low flights, the Gazebo target, the public logs and real
flights, and the app's model file. Built in eleven tasks (0 to 10) on the branch
`yaw-gazebo-real-flights`, each reviewed; Task 10 (2026-11-27) closed this part. The plan's
calls C-1 to C-8 are Claude's, made while writing the plan ("The plan's calls, and what the
runs showed" below); the rulings taken while building it are R-40 to R-55.

**The headline.** The yaw axis is tested in closed loop now: with the real flight's yaw
feed-forward sent as `SET_ATTITUDE_TARGET` (C-4), three SIH replays of `stock-1` on the stock
vehicle agree on yaw (0.050 to 0.053) and yaw rate (0.123 to 0.130), and the vehicle with twice
the yaw inertia differs on both (0.461, 0.780), with no overlap pooled (R-40). Flights are
replayable above 1 m (C-1): four of the seven public logs get an SIH plan (two did at 3 m), and
two of the three 8-rotor ones a Gazebo plan (C-2). Gazebo runs headless at real time in the gate
(R-43); the x500's truth run (`gz-model-step`) fits its SDF's thrust per kg to −0.28 % and its
roll, pitch and yaw effectiveness to +3.5, +4.0 and −0.6 %, with one lag of 23.15 ms between the
motor's 12.5 ms up and 25 ms down; the x500 replayed on itself agrees on every signal, under
SIH's floor on all but one pitch; its export agrees on every signal on a plan of the curve it
holds (thrust −0.06 %, yaw rate 2.6 times its floor: no rotor drag) and reads the x500's own
curve as −10.9 % on the stock flight's plan (R-50). The real vehicle's vertical drag in the
thrust fit is kept (C-5, R-42): the +40 % SIH vehicle reads +44.1 % (plan 2: +46.2), its export
+43.6 % for +39.1; the over-read is smaller and not explained, and on Gazebo, with no vertical
drag at all, −10.9 % for −9.8 says it is not the drag. PX4's hover thrust estimate reads the
+40 % vehicle as +61 % (C-6), so it does not cross-check the fit. The four quadrotor public logs
flew on SIH with their own gains, every segment placed within 12 ms (R-51); the search for a log
at grade B was not made (C-7, R-52), and the fallback, the octorotor `34d336ff` at grade C, gave
an inertia Gazebo cannot load (R-53): no real flight has been replayed on a model of its own
vehicle (R-54). No threshold, grade limit or Gazebo bound moved on any of these flights (R-40,
R-48, R-49, R-55). The app scores the open log against a model file.

### What was built

- **Shared helpers and the small open items** (Task 0, `af2d9e0`, `b7cde38`): `engine/filters.py`
  (`lowpass`, `zero_phase`, moved out of the model fit with their bodies unchanged: `compare` on
  the synthetic pair gives the values pinned before the move to 1e-12); `replay.euler_deg`,
  `held` and `setpoints`, `drag.samples.stacked` and `model.samples.saturated_spans` public;
  `formatting.sig6` and `text6` behind the five copies of the six-figure formatter (a number
  that is not finite now raises there); `manifest.json` version 2 lists its `files`, and an
  export into a reused folder removes what the previous manifest listed and this one does not
  write, nothing else; an exporter that fails to load exits 2 naming it; a rate topic at 10 Hz
  or less, left unfiltered, says "at N Hz: not low-passed".
- **Plan format version 2 and low flights** (Task 1, `93db244`; C-1, C-3): per segment
  `yaw_rate_deg_s` (the log's `yaw_sp_move_rate`, held, 0 where NaN or absent) and
  `min_height_m`; per plan `sample_hz`, `fit_min_height_m`, `engine_version` and
  `controller_notes`; replayable above `REPLAY_MIN_HEIGHT_M` 1.0, with the note "N of M
  segments go under 3 m: their thrust is not judged"; a version 1 plan reads (no yaw rate,
  50 Hz, every segment at 3 m), another version is refused naming it, and so (Task 3) is a
  `sample_hz` or `fit_min_height_m` that is not a positive number; `replay_lib.py` reads both
  versions and takes the rate from the plan; `replay-plan` prints each segment's lowest height.
- **`compare` version 2** (Task 3, `f6da382`; R-34's option A, C-1, C-5, C-6):
  `feed_forward_replayed` (the plan's yaw rate found in the simulated log's `yaw_sp_move_rate`
  within `FF_CARRIED` 0.5 of its RMS: then nothing is left out of yaw; otherwise R-34's rule,
  and the note says the simulated log does not hold the feed-forward); segments under the
  plan's `fit_min_height_m` out of the thrust fit (`vertical.left_out`; with none left "thrust:
  not judged, no segment stayed above 3 m", never 0); the forcing with the real vehicle's own
  vertical drag; `vertical.hover_thrust_pct`; `comparison.json` version 2 with `engine_version`
  and `plan_notes`; the synthetic pair (`tests/synth.py`'s `replay_pair`) with a yaw turn, a
  feed-forward flown or not, and a thrust scale per segment, its default output unchanged.
- **The app's "Model file..."** (Task 9, `647f8ff`): `app/window_model.py`'s `ModelMixin`, in
  the shape of the vehicle file's: the choice remembered (QSettings `model_file`), the open log
  analysed again with `--model`, the results cached per model file (`-d<digest>`), a file the
  CLI refuses shown by the window's failure path and kept chosen, "No model file" beside it.
- **The yaw feed-forward flown** (Task 2, `5306800`; C-4): `fly.py`'s replay sends each sample
  as `SET_ATTITUDE_TARGET` through MAVSDK 3.17.4's `mavlink_direct` (`type_mask` 3, to system
  1, component 1) and never touches MAVSDK's Offboard plugin; Offboard is entered with
  `MAV_CMD_DO_SET_MODE` after 0.5 s of the first sample, the segment's clock starts at PX4's
  `COMMAND_ACK` and Offboard must be reported within 5 s; a telemetry rate that cannot be set
  fails the flight. `replay-smoke`: every Offboard span within +0.012 to +0.036 s of its
  segment, `yaw_sp_move_rate` off the plan's yaw rate by an RMS of 0.060 of the plan's
  (`ff_check.txt` in the run). Plan 2's plan and runs moved to `spike/sitl-logs/plans-v1/` and
  `replay-v1/`; the gate's own flight after the change (`stock-check`) passed.
- **The SIH replays with yaw** (Task 4, `ee8e53e`, `247da70`): the seven runs below, the
  `sitllog` tests moved onto them; R-40 to R-42.
- **Gazebo in the gate** (Task 5, `57d9004`): `run_sitl.sh`'s `SIM=gz` (R-43);
  `replay_lib.py export-target` and `export-model`; an export or a plan for the other simulator
  exits 2 naming both, before Docker starts; `params/gz-truth.params` (R-44) and
  `vehicles/gz-x500.yaml`; the x500 truth run and R-45.
- **The Gazebo exporter** (Task 6, `068a70f`): `engine/export/gazebo.py` and
  `gazebo_template.sdf` (the x500 base link's air pressure, IMU and navsat sensors, copied as
  read at PX4-gazebo-models `d754381a`): `model/<name>/model.sdf` (a base link, and a link,
  joint and `MulticopterMotorModel` per rotor, the frame converted once), `model.config`,
  `vehicle.params` (`CA_ROTOR*`, `SIM_GZ_EC_*`, `THR_MDL_FAC` for Gazebo's `u²`) and a
  `README.md`; the rotor mass rule and the eight outputs (the spec's dated line);
  `replay-plan --to gazebo` writes the log's `CA_ROTOR_COUNT` and geometry in the log's order.
- **Gazebo, closed loop** (Task 7, `6ff182e`, `0d9e4f5`, `d4faa40`): `fly.py --step` for the
  model pattern (R-46); a Gazebo export's `vehicle.params` writes `FD_ESCS_EN` 0 (R-47); the
  flights below; R-46 to R-50.
- **The public logs and the real-flight case** (Task 8, `2c1f31a`, `8c82a0d`): the replays
  below; a Gazebo export refuses an inertia no rigid body has (R-53); R-51 to R-55.
- **The close** (Task 10): the README's "Export, replay and compare (multicopter)", with one
  output of each command re-run on 2026-11-27 into `spike/sitl-logs/readme-outputs/` (the
  stock fit's SIH export, its `vehicle.params` the same as `exports/stock`'s to the byte;
  `replay-plan` of `stock-1`, its `plan.json` and `controller.params` the same as
  `plans/stock-1`'s; `compare` of `replay-same-1`, every value as in the table below); this
  part's calls, tests and the open list; the spec's last dated lines; `design.md`'s export
  order.

### The SIH replays with yaw (Task 4)

The plan: `replay-plan spike/sitl-logs/stock-1/flight.ulg --to sih --out
spike/sitl-logs/plans/stock-1`, format version 2 (Task 1): 10 segments, nine of 15 s and one of
12.2 s, 44.3 to 191.5 s of the log, above 1 m (C-1). Segments 0 and 9 go under 3 m (their lowest
1.01 m), so they are kept out of the thrust fit and their attitude and rates are compared; the
other eight's lowest is 9.0 to 10.1 m above the takeoff point. Every sample carries the
real flight's yaw feed-forward (`yaw_rate_deg_s`), which `fly.py` now sends as
SET_ATTITUDE_TARGET (Task 2). Plan 2's plan and runs are kept in `spike/sitl-logs/plans-v1/` and
`spike/sitl-logs/replay-v1/`. The exports are plan 2's, in `spike/sitl-logs/exports/`
(exported again from `stock.model.yaml` and `changed.model.yaml` with this branch: the same
`vehicle.params` to the byte).

`replay-smoke` is Task 2's run of this plan; the other six were flown one at a time by
`spike/sitl-logs/replay-batch.sh` (plan 2's script adapted: the new plan, and a run folder that
exists is not flown over), from the repository root, with the parameter files and exports of
plan 2's table ("The SIH replays" above). Each exited 0, 7 to 8 minutes for the stock and
inertia runs and 13 for the two +40 % runs (their repositions after a climb). Every `fly.log`
has the ten segments flown (nine at 15.0 s, the last at 12.2 s), none cut short; `compare`
places all ten in every run (127.2 s compared, 127.185 on `replay-smoke`, whose segment 3 was
placed 0.015 s short) and reads the feed-forward as carried in every run
(`yaw_feed_forward.replayed` true), so no yaw sample is left out. The comparisons are in each
run's folder (`RUN.comparison.json`); the drivers are in `spike/sitl-logs/replay-yaw/`
(`run.py`, the comparison of every run as built and with the real vehicle's own drag taken out
of the thrust fit's forcing; `overlap.py`, the ranges; `tilt_probe.py`; `hover_probe.py`), their
outputs the `.txt` files beside them.

**Pooled, rates low-passed at 5 Hz** (each cell: RMS difference, in degrees for the angles and
rad/s for the rates / normalised; in bold, "differs"; every other cell "agrees"; plan 2's
values, its version 1 plan flown without the feed-forward, on the line under each run, compared
again with this branch's `compare`):

| run | roll | pitch | yaw | roll rate | pitch rate | yaw rate | thrust % (drag 1/s) | hover thrust % |
|---|---|---|---|---|---|---|---|---|
| replay-smoke | 0.241 / 0.076 | 0.182 / 0.030 | 0.393 / 0.052 | 0.0446 / 0.250 | 0.0259 / 0.151 | 0.0171 / 0.124 | +0.17 (0.41) | +1.29 |
| plan 2 | 0.490 / 0.135 | 0.361 / 0.051 | 0.355, not compared | 0.0464 / 0.247 | 0.0333 / 0.187 | not compared | +0.43 (0.64) | +0.71 |
| replay-same-1 | 0.231 / 0.073 | 0.170 / 0.028 | 0.405 / 0.053 | 0.0431 / 0.242 | 0.0243 / 0.141 | 0.0180 / 0.130 | +0.20 (0.42) | +1.14 |
| plan 2 | 0.482 / 0.132 | 0.370 / 0.052 | 0.298, not compared | 0.0469 / 0.250 | 0.0344 / 0.193 | not compared | +0.67 (0.74) | +0.64 |
| replay-same-2 | 0.224 / 0.071 | 0.178 / 0.029 | 0.378 / 0.050 | 0.0424 / 0.238 | 0.0258 / 0.150 | 0.0170 / 0.123 | +0.17 (0.40) | +1.26 |
| plan 2 | 0.475 / 0.131 | 0.354 / 0.050 | 0.298, not compared | 0.0453 / 0.241 | 0.0309 / 0.173 | not compared | +0.69 (0.75) | +0.64 |
| replay-inertia | 1.39 / **0.439** | 0.864 / 0.142 | 3.49 / **0.461** | 0.0958 / **0.538** | 0.121 / **0.703** | 0.108 / **0.780** | +0.16 (0.45) | +1.12 |
| plan 2 | 0.882 / 0.243 | 0.926 / 0.131 | 1.03, not compared | 0.102 / **0.542** | 0.130 / **0.727** | not compared | +0.32 (0.56) | +0.21 |
| replay-changed (+40) | 0.731 / 0.231 | 0.746 / 0.122 | 1.48 / 0.196 | 0.100 / **0.564** | 0.127 / **0.739** | 0.0583 / **0.421** | +44.13 (1.09) | +61.46 |
| plan 2 | 0.703 / 0.193 | 0.861 / 0.122 | 0.440, not compared | 0.110 / **0.584** | 0.143 / **0.801** | not compared | +41.23 (1.03) | +62.10 |
| replay-export-stock | 0.229 / 0.072 | 0.163 / 0.027 | 0.368 / 0.049 | 0.0438 / 0.246 | 0.0240 / 0.140 | 0.0169 / 0.122 | +0.39 (0.50) | +1.05 |
| plan 2 | 0.487 / 0.134 | 0.352 / 0.050 | 0.327, not compared | 0.0455 / 0.242 | 0.0311 / 0.174 | not compared | +0.60 (0.89) | +0.83 |
| replay-export-changed (+39.1) | 0.776 / 0.245 | 0.795 / 0.130 | 1.57 / 0.207 | 0.105 / **0.592** | 0.136 / **0.793** | 0.0616 / **0.445** | +43.59 (1.04) | +59.38 |
| plan 2 | 0.728 / 0.200 | 0.916 / 0.129 | 0.528, not compared | 0.115 / **0.611** | 0.153 / **0.858** | not compared | +40.34 (0.95) | +59.65 |

The thrust is as built (C-5 in, R-42); plan 2's lines read its runs with this branch's fit, so
they differ from its own table (+46.2 and +41.4 % there, without the real vehicle's drag): the
table under "The vertical" below has both. Plan 2's roll, pitch and rates are its table's to
the digit.

What moved, and why:

- **Yaw and yaw rate are compared now, and the same vehicle agrees on both** (yaw 0.050 to
  0.053, yaw rate 0.123 to 0.130 on its three runs; 0.049 and 0.122 on `replay-export-stock`).
  The feed-forward is in the replay, so nothing is left out, and the real yaw's motion is the
  whole flight's turns: 7.6° RMS about the segments' means (`replay-same-1`: 0.405° / 0.0535),
  against plan 2's 0.534° once 22 % was left out.
- **The same vehicle's roll and pitch angles halved** (roll 0.131 to 0.135 → 0.071 to 0.076;
  pitch 0.050 to 0.052 → 0.028 to 0.030), and it is the difference that halved, not the real
  motion that grew: roll's RMS difference 0.475 to 0.490° → 0.224 to 0.241°, the real roll's
  spread 3.6 → 3.2° (`replay-same-1`). The roll and pitch angles are ZYX Euler angles, taken
  about the vehicle's own heading; plan 2's replays lagged the mission's turns by 17 to 18° in
  yaw (R-34), and a heading that lags turns a tilt of the same direction in the world into
  another roll and pitch. With the yaw followed, that is gone (segments 3 and 6 read 0.297 and
  0.280 on roll in plan 2's `replay-same-1`, 0.092 and 0.127 now; the two plans' segments start
  1.7 s apart). The rates moved less (roll rate 0.241 to 0.250 → 0.238 to 0.250; pitch rate
  0.173 to 0.193 → 0.141 to 0.151): the body rates do not go through the heading.
- **`replay-inertia`'s roll angle differs now (0.439, plan 2 0.243), and it is its yaw error**
  (R-41). `tilt_probe.py`, per segment of `replay-inertia`: in segments 4 to 6, flown at 31° of
  pitch, roll differs by 1.9 to 2.8° RMS and yaw by 5.0 to 5.7°, while the angle between the
  two vehicles' body z axes (the tilt, which no heading enters) is 0.43 to 0.47°, against 0.26 to
  0.30° for `replay-same-1`; holding the real tilt and giving it the simulated heading reproduces
  the roll difference to 0.02° (2.82 for 2.80, 1.96 for 1.94, 1.90 for 1.91). Its doubled yaw
  inertia lets the yaw lag the feed-forward's turns by about 5°; at 31° of pitch that is about
  31 · sin 5.5° = 3° of roll. The changed vehicle's roll rose the same way, under `AGREE` (0.231,
  0.245, segments 4 to 6 at 0.47 to 0.67).
- **The two low segments** (0 and 9, the takeoff's climb from 1 m and the descent to it) are
  compared on attitude and rates and, with too little motion, read "not compared" on most
  signals; their roll rate is compared (0.41 to 0.50 on the same vehicle, "differs" per segment;
  pooled it agrees). 127.2 s is compared, against plan 2's 121.6 s.
- **The thrust**: the same vehicle reads +0.17 to +0.20 % with a drag of 0.40 to 0.43 1/s
  (plan 2's runs, the same fit: +0.43 to +0.69 %, drag 0.64 to 0.75), now over the eight
  segments above 3 m. The +40 % runs read +44.1 and +43.6 % (the next section).
- **Hover thrust** reads +1.05 to +1.29 % for the stock vehicle and its export (plan 2's runs
  +0.64 to +0.83 %) and +59 to +61 % for the +40 % vehicle and its export (below, R-42).

**Yaw, floor against the inertia run** (Step 3 of the task; `overlap.py`; "the floor": the same
vehicle's three runs and `replay-export-stock`):

| signal | the floor, pooled | per segment | replay-inertia, pooled | per segment | replay-changed, pooled | per segment |
|---|---|---|---|---|---|---|
| yaw | 0.049 to 0.053 | 0.011 to 0.177 | **0.461** | 0.244 to 2.656 | 0.196 | 0.103 to 1.079 |
| yaw rate | 0.122 to 0.130 | 0.031 to 0.169 | **0.780** | 0.351 to 2.011 | **0.421** | 0.169 to 1.149 |
| roll rate | 0.238 to 0.250 | 0.117 to 0.587 | **0.538** | 0.485 to 0.806 | **0.564** | 0.509 to 1.059 |
| pitch rate | 0.140 to 0.151 | 0.072 to 0.309 | **0.703** | 0.345 to 0.780 | **0.739** | 0.344 to 0.835 |

Yaw is compared in six segments of ten (3 to 8: the turns and what follows them; in 0, 1, 2 and 9
the real yaw moves under `QUIET`'s 1°), yaw rate in the same six. The floor and `replay-inertia`
do not overlap on either yaw signal, pooled (0.053 against 0.461, 0.130 against 0.780: 8.6 and
6.0 times) or per segment (0.177 against 0.244, 0.169 against 0.351). So the inertia run is now
caught on four signals (five with its roll, R-41), the yaw axis among them, as the plan expected for a yaw inertia of 0.06
against 0.03. The changed vehicle (yaw torque and inertia both changed, their ratio 25 % less)
differs on yaw rate (0.421, and 0.445 for its export) and agrees on the yaw angle (0.196, 0.207):
on yaw as on roll and pitch, the rate separates and the angle, which the closed loop holds, does
not. Per segment its yaw rate's lowest (0.169, segment 3) equals the floor's highest to the
third digit: a limit, as roll rate's per-segment overlap is (the floor's roll rate reaches
0.587 per segment and `replay-inertia`'s falls to 0.485, 4 of its 10 segments at or under the
floor's highest; R-35's limit, unchanged). `AGREE` is not moved (R-40).

**The vertical, with and without the real vehicle's own drag** (C-5; `run.py`; "without": the
same fit with v_z,real set to 0 in the forcing, as the fit was in plan 2; segments' range with
the drag held at the pooled value):

| run (truth %) | with (as built): thrust % (drag) | segments | without: thrust % (drag) | segments | plan 2's run, with / without |
|---|---|---|---|---|---|
| replay-smoke (0) | +0.172 (0.41) | −1.6 to +1.7 | +0.177 (0.42) | −1.6 to +1.7 | +0.43 / +0.44 |
| replay-same-1 (0) | +0.198 (0.43) | −1.3 to +1.6 | +0.203 (0.43) | −1.3 to +1.6 | +0.67 / +0.69 |
| replay-same-2 (0) | +0.166 (0.40) | −1.6 to +1.7 | +0.170 (0.41) | −1.6 to +1.7 | +0.69 / +0.71 |
| replay-inertia (0) | +0.163 (0.45) | −1.7 to +1.8 | +0.168 (0.46) | −1.7 to +1.8 | +0.32 / +0.32 |
| replay-changed (+40) | +44.13 (1.09) | +41.7 to +47.3 | +46.51 (1.16) | +44.0 to +49.8 | +41.23 / +46.24 |
| replay-export-stock (+0.04) | +0.390 (0.50) | −2.0 to +1.8 | +0.398 (0.51) | −2.0 to +1.8 | +0.60 / +0.62 |
| replay-export-changed (+39.1) | +43.59 (1.04) | +40.6 to +47.0 | +44.87 (1.07) | +42.0 to +47.8 | +40.34 / +41.42 |

With the real vehicle's drag in the forcing, every +40 % reading is nearer its truth than the
same run without it: on the new runs by 2.4 points (`replay-changed`, 6.5 → 4.1 over) and 1.3
(`replay-export-changed`, 5.8 → 4.5 over); on plan 2's runs by 5.0 (6.2 → 1.2) and 1.1 (2.3 →
1.2). The same vehicle moves by 0.03 points or less and stays within +1 % (+0.16 to +0.39 %
here, +0.32 to +0.69 % on plan 2's runs). The task's test, "nearer than +46.2 and +41.4 %", is
met by `replay-changed` (+44.1) and not by `replay-export-changed` (+43.6 against plan 2's
+41.4): its reading moved by the runs, not by C-5 (+44.9 without the term, against plan 2's
+41.4 without it). C-5 is kept (R-42). The over-read is smaller and still there, and on these
runs larger than on plan 2's: +4.1 and +4.5 points (10 and 12 %), every segment over the truth
(+41.7 to +47.3, +40.6 to +47.0). Why the new runs read 0.3 and 3.5 points higher than plan 2's
without the term (the 1 m plan's other segment bounds, the yaw now followed in the turns, or the
flights' spread) is not known. The ratio ε/μ stays near the truth's 0.4 (0.441 / 1.094 = 0.403
on `replay-changed`, 0.436 / 1.037 = 0.420 on `replay-export-changed` against 0.391): ε and μ are
again high together. The stock-thrust runs' fitted drag (0.40 to 0.50 here, 0.56 to 0.89 on plan 2's
runs) is weakly determined, as plan 2 found.

**Hover thrust** (C-6; reported, not judged): `hover_thrust_pct` reads +61.46 % on
`replay-changed` and +59.38 on `replay-export-changed` (+62.10 and +59.65 on plan 2's runs)
against their +40 and +39.1 %, and +1.05 to +1.29 % for the stock vehicle. It is PX4's hover
thrust estimate that reads this, not the vehicle (`hover_probe.py`): hovering in Hold (in the
air, |v_z| under 0.2 m/s, |a_z| under 0.3 m/s²), `replay-changed`'s motors run at a median 0.351
of full, what a linear thrust gives (the real vehicle's estimate 0.4926 · 5 / 7 = 0.352), while
its estimate is 0.313 at those times and 0.305 over the flight (`compare`'s median); the stock
vehicle's motors run at 0.513 there and its estimate reads 0.488. `THR_MDL_FAC` is 0 in every
log here, so Task 3's reading, the estimate in non-linear thrust units through `THR_MDL_FAC`,
does not apply on SIH. Why the estimator reads the +40 % vehicle 11 to 13 % under its motors was
not looked into (its slower motor, `SIH_T_TAU` 0.08, and the estimator's own gating in the
replay's climbs are guesses). As a cross-check of `thrust_pct` it does not work on this
simulator: it reads 61 where the fit reads 44 and the truth is 40.

### Gazebo in the gate, and the x500 truth run (Task 5)

**The spike (Step 1).** In a throwaway container of the gate's image with the build volume
`spectra-flight-px4-v1.15.4`, `HEADLESS=1 make px4_sitl gz_x500` built nothing (the volume's
`px4_sitl` already has `gz_bridge`: the image's `gz-transport12` was found when the gate first
built) and started `gz sim` 7.7.0 (Garden) as a server only (`gz sim --verbose=1 -r -s
.../worlds/default.sdf`, no GUI under `HEADLESS`). PX4 was ready for takeoff within 25 s. The
gate's flight by hand (`fly.py`, `stock.params` through `px4-rc.params`) exited 0 in 158 s, and
its log (`spike/sitl-logs/gz-spike/`) holds 179.5 s for the 180 s of wall clock from the
logger's start to the landing: Gazebo runs at real time here, as SIH does (`stock-1`'s same
flight took 202 s). Nothing had to be set beyond `HEADLESS=1`, which the SIH path sets already.
So a 10 minute flight takes 10 minutes: `gz-drag`'s 13.9 minutes of flight took 15 minutes for
the whole run, start and analysis included. Gazebo runs headless on Docker Desktop on Windows.

**Where PX4 v1.15.4 looks for a model** (`ROMFS/px4fmu_common/init.d-posix/px4-rc.simulator`
and `src/modules/simulation/gz_bridge/` in the volume): the startup sources `gz_env.sh`, which
appends PX4's own `Tools/simulation/gz/models` and `worlds` to the `GZ_SIM_RESOURCE_PATH` it
inherits, starts `gz sim -s` with that environment, and `gz_bridge` asks the world to create
`<model>/model.sdf`, which Gazebo finds on the resource path. The `gz_<model>` make targets
exist only for the airframes named `*_gz_*`, and `rcS` looks a model up by such a file unless
`PX4_SYS_AUTOSTART` names the airframe. So `run_sitl.sh` puts a Gazebo export's `model/<name>`
in a folder of its own on `GZ_SIM_RESOURCE_PATH` (no copy beside PX4's models) and starts the
PX4 binary as the make target does, with `PX4_SYS_AUTOSTART=4001` and
`PX4_SIM_MODEL=gz_<name>` (R-43). Tried in the spike: a copy of the x500 renamed `x500_copy`, in
`/tmp/sitl/models` on the resource path, spawned and reached "Ready for takeoff" on airframe
4001 (`gz-spike/px4-x500_copy.log`).

**`gz-stock-1`** (the gate's flight on the x500, `SIM=gz run_sitl.sh params/stock.params`): exit
0; the checks were set on SIH and are not changed. All seven of `checks.yaml` pass: Hover hold
0.051 m (limit 0.6), Mission tracking 0.321 m (1.5), Roll and Pitch rate overshoot 0 (0.20), Roll
rate oscillation 0 and Pitch rate oscillation 0.00017 rad/s (0.05), Every command answered 0. The
built-in "Flight commands accepted" warns on one rejected command (Mission refused once after the
upload; `fly.py` tried again, as on SIH). Yaw rate overshoot is not measured, as on SIH.

**The x500's truth, read from the container** (`Tools/simulation/gz/models/x500_base/model.sdf`
and `x500/model.sdf` at PX4-gazebo-models `d754381a`): `base_link` 2.0 kg, inertia 0.0216667,
0.0216667, 0.04 kg·m² at its origin; four rotor links of 0.016076923 kg each at (±0.174, ±0.174,
0.06) m from it (Gazebo's forward-left-up: `rotor_0` at (0.174, −0.174), `ccw`), each with its
own inertia 3.846e-7, 2.612e-5, 2.650e-5 kg·m²; per rotor `motorConstant` 8.54858e-06,
`momentConstant` 0.016, `timeConstantUp` 0.0125 s, `timeConstantDown` 0.025 s, `maxRotVelocity`
1000, `rotorDragCoefficient` 8.06428e-05, `rollingMomentCoefficient` 1e-06,
`rotorVelocitySlowdownSim` 10. So (`spike/sitl-logs/gz-x500-truth.py`): whole mass 2.064308 kg,
its centre 1.87 mm above the base's origin; `T_max` 8.54858 N per rotor; thrust per kg 4.14114 m/s²; whole inertia about the centre
0.023891, 0.023891, 0.044000 kg·m² (the rotors' x and y inertia averaged, as they spin; 0.023839
and 0.023942 as posed); effectiveness `T_max/I` 357.8, 357.8 rad/s²/m and `T_max·κ/I_zz` 3.1086
rad/s²; hover rotor speed 769.4 rad/s (command 0.7694 on `u²`); the rotors' drag at hover
4·769.4·8.06428e-05 = 0.24820 N per m/s, `mcoef` 0.12023 1/s; and from the same drag on the
rotors' in-plane speed a yaw damping of 4·769.4·8.06428e-05·2·0.174²/0.0440 = 0.342 1/s, with no
roll, pitch or vertical damping in the model file's sense. **The plan's truth values are
corrected here** (the plan file is not edited): thrust per kg 4.14114, not 4.1418 (that is
8.54858/2.064); whole inertia 0.02389, 0.02389, 0.04400, not 0.0236, 0.0236, 0.0439 (those take
the rotors as 0.016 kg points in the base's plane; the SDF's rotor links are 0.016077 kg, 0.06 m
above it, with an inertia of their own); the rotor link mass 0.016077 kg. Mass 2.064, `T_max`,
κ, the two time constants and `mcoef` stand. As points in the plane the effectiveness would be
362.0, 362.0 and 3.1161 (1.2 and 0.2 % higher): Task 6's mapping test, which uses the plan's
values, is consistent in itself and not affected.

Gazebo's motor model does not lose thrust with speed (`spike/sitl-logs/gz-speed-thrust.py`; a
check, since its classic predecessor
scales the force by 1 − |v|/25): in `gz-stock-1` the mean motor command in level flight at 7 to
9 m/s squared is 0.9915 of the hover's (that scaling would need 1.46), and `gz-spike` reads the
same (0.9908).

**The truth run (Step 5).** `params/gz-truth.params` sets `SIM_GZ_EC_MIN1` to `4` at 0, so that
the thrust is `T_max·u²`, the model's curve at `a` = 1. Two more lines had to be set (R-44): the
first try, `spike/sitl-logs/gz-model`, was disarmed by PX4 0.3 s after arming
(`fd_esc_arming_failure`: the bridge reports a motor whose speed is 0 as an ESC not armed, and at
idle with no minimum speed two motors had a command of 0), so `FD_ESCS_EN` is 0; and
`MPC_THR_HOVER` is 0.77, the hover command on that curve, which the model pattern takes as its
trim (the airframe's 0.60 is for its own curve). The kept run is `gz-model-2`:

```
SIM=gz FLY_ARGS="--pattern model" VEHICLE=examples/sitl-gate/vehicles/gz-x500.yaml \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/gz-truth.params spike/sitl-logs/gz-model-2
spectra-flight model spike/sitl-logs/gz-model-2/flight.ulg --vehicle examples/sitl-gate/vehicles/gz-x500.yaml \
    --holdout-every 5 --out spike/sitl-logs/gz.model.yaml
spectra-flight validate spike/sitl-logs/gz.model.yaml spike/sitl-logs/gz-model-2/flight.ulg \
    --vehicle examples/sitl-gate/vehicles/gz-x500.yaml --out spike/sitl-logs/validation/gz__gz-model-2.json
spectra-flight validate spike/sitl-logs/gz.model.yaml spike/sitl-logs/gz-stock-1/flight.ulg \
    --vehicle examples/sitl-gate/vehicles/gz-x500.yaml --out spike/sitl-logs/validation/gz__gz-stock-1.json
```

`gz-model-2` flew the whole pattern (312.8 s of log) and exited 1 on the gate's Hover hold and
Mission tracking, which this pattern does not fly (as `model-stock` on SIH). On the `u²` curve the
±15 % thrust steps double the thrust's swing, and the pattern's height loop, linear in the
thrust, swung the vehicle from 4.5 to 19.6 m during the steps (its trim read 0.996 after round 1
and 0.979 at the end, from 0.766): the summed command spans 0.46 per rotor (1st to 99th
percentile, 0.486 to 0.950), over the 0.40 `a` needs, so `a` is determined and no `--step` was
added. `gz-drag` (the drag pattern on the same parameters) measures `mcoef`, which the model
pattern cannot (its airspeed reaches 0.6 m/s).

| | truth (SDF) | `gz.model.yaml` (every 5th block held out) | `analyze`'s fit of `gz-model-2` |
|---|---|---|---|
| Thrust per kg, m/s² | 4.14114 | 4.12764 (C), −0.33 % | 4.13390, −0.17 % |
| `a` | 1 | 0.9805 (A; 0.978 to 0.985) | 0.9823 |
| Roll effectiveness, rad/s²/m | 357.8 | 380.1 (C), +6.2 % | 367.3, +2.6 % |
| Pitch effectiveness, rad/s²/m | 357.8 | 407.9 (C), +14.0 % | 368.8, +3.1 % |
| Yaw effectiveness, rad/s² | 3.1086 | 3.0668 (C), −1.3 % | 3.0838, −0.8 % |
| Inertia xx, yy, zz, kg·m² | 0.02389, 0.02389, 0.04400 | 0.02242, 0.02089, 0.04445 (−6.2, −12.6, +1.0 %) | |
| Delay plus lag, ms | 12.5 up, 25 down | not determined (the fit's point: 17.6, all delay) | 24.7 (7.1 + 17.6) |
| Damping x, y, 1/s | none | not determined (the fit's point: −1.09, −1.39) | not determined (−0.77, −0.79) |
| Damping z, 1/s | 0.342 (rotor drag) | 0.347 (C), +1.6 % | 0.417, +22 % |
| `mu_z`, 1/s | none | not determined (point −0.004) | not determined |
| `mcoef`, 1/s | 0.12023 | not determined (no airspeed) | `gz-drag`: 0.1633 (A) at sea level, 0.1169 at the logged density, −2.8 % |

- **Thrust per kg and `a`**: within 0.33 % and 0.02 of the truth. With `a` 0.98 the curve at the
  hover command (0.77) is 0.6 % above `u²`, so the thrust at hover is right to 0.3 %. The first
  vehicle in this project whose curve is not linear: the fit finds it.
- **Effectiveness**: yaw within 1.3 %; roll +6.2 % and pitch +14.0 % in the model file, against
  +2.6 and +3.1 % from `analyze`'s fit of the same log. The two differ in the samples, not the fit's
  rate or `c` (`spike/sitl-logs/gz-fit-probe.py`, on the samples the `model` command loads: all
  of them at 250 Hz or 100 Hz, or with `c` held, give 375 to 380 and 400 to 408; `analyze`'s 240 s
  of the most active windows at 100 Hz give 367 and 369). On the whole flight the fit puts the
  motor's response all into delay (17.6 ms, no lag) and roll and pitch damping at −1.1 and −1.4
  1/s, where the truth has none: a negative damping and a higher effectiveness trade against each
  other. What in the whole flight pulls them (the vertical steps' 15 m swings, the motor's
  separate up and down time constants, which one lag cannot hold) was not looked into.
- **Lag**: one value cannot be 12.5 and 25 ms; `analyze`'s 24.7 ms sits at the slower one, and the
  model file leaves the lag undetermined at `--holdout-every 5` (over 5 % of the resamples' optima
  at the bootstrap search's edge, R-10's open item), so `gz.model.yaml` has no lag, no roll or
  pitch damping and no `mu_z`.
- **`mcoef`**: the drag pattern's fit (grade A, R² 0.98, wind 0.1 m/s) is 0.1633 referred to sea
  level with the logged air density, 0.628 kg/m³. That density is wrong: Gazebo's barometer gives
  the temperature in kelvin (288.15) and PX4 logs it as degrees Celsius, so ρ comes out at about
  half. Gazebo's rotor drag does not depend on ρ, so the fit's drag at the flight's density is
  0.1633·√(0.628/1.225) = 0.1169, 2.8 % under the rotor drag's 0.1202 (SIH's drag runs read 3 to
  4 % low, the README's drag table). A Gazebo flight's fitted `mcoef`, exported back to Gazebo,
  would carry the factor 1/0.716 = 1.40 unless the density is taken out. The tilt cross-check reads
  −10.3 %, as on SIH.
- **Validation.** On its own hold-out (60 s in 3 spans): thrust +0.1 % (A), yaw 0.025 (A); roll
  1.69 ("not excited" in the held-out spans) and pitch 0.574 graded none, with "damping taken as
  0" and "lag taken as 0": a model without a lag predicts the doublets' angular acceleration too
  early. On `gz-stock-1`, flown on the airframe's own curve (`SIM_GZ_EC_MIN` 150, thrust
  `(0.15 + 0.85·u)²`): thrust −10.2 %, which that curve predicts against `u²` at its hover
  command 0.729 (0.592 against 0.531 of `T_max`, −10.3 %), yaw 0.088 (A), roll 1.57 and pitch 5.05
  (none). `gz-stock-1` is another vehicle to this model: it is scored here because the brief asks,
  not as a check of the fit.

The Gazebo acceptance is set from this run (R-45).

### Gazebo, closed loop (Task 7)

2026-11-27. Every flight below was flown by `run_sitl.sh` with `SIM=gz` from the repository root,
one at a time, into `spike/sitl-logs/<run>/`; the drivers and their outputs are in
`spike/sitl-logs/gz-replay/` (`run.py`, the comparisons as built and without the real vehicle's
own drag; `overlap.py`; `sdf_table.py`; `curve.py`) and `spike/sitl-logs/gz-lag-probe/`
(`probe.py`).

**The lag first.** `gz.model.yaml` (Task 5) has no lag, and `export spike/sitl-logs/gz.model.yaml
--to gazebo` exits 2: "lag_total is not determined, and the export needs it: the interval is
1824 % of the value wide". `physical()`'s contract is not changed (R-46). By the controller's
ruling one more truth run was flown, with wider vertical steps: `fly.py`'s model pattern takes
`--step FRACTION` now (the steps' size against the trim, 0.15 by default, at most 0.5; Task 5's
brief named the option), and `gz-model-step` flew it at 0.2:

```
SIM=gz FLY_ARGS="--pattern model --step 0.2" VEHICLE=examples/sitl-gate/vehicles/gz-x500.yaml \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/gz-truth.params spike/sitl-logs/gz-model-step
spectra-flight model spike/sitl-logs/gz-model-step/flight.ulg --vehicle examples/sitl-gate/vehicles/gz-x500.yaml \
    --holdout-every 5 --out spike/sitl-logs/gz-step.model.yaml
```

It flew the whole pattern (317.7 s of log) and exited 1 on the gate's Hover hold and Mission
tracking, as `gz-model-2` did, and on the built-in Pitch rate step response. The steps it flew
were not ±20 % of the hover command (`spike/sitl-logs/gz-replay/steps.py`, `steps.txt`: a step is
the only span where the thrust setpoint is held constant). `fly.py` takes each step from the
height loop's trim at that moment (`trim·(1 ± step)`, the output clipped to 0.05 to 0.95), and
that trim swings: after each down step the loop's command sits at the 0.95 clip for 1.6 to 2.6 s
while the vehicle is below its target, the integrator runs on (it has no anti-wind-up) and winds
up, the vehicle overshoots to 18 to 23 m (15.1 and 15.2 m after each round's last step), and the
integrator winds down again over the 4 s hold.
So in each round the first up step was 0.897 and 0.944 and the other eight were clipped at 0.95,
and the down steps were 0.545, 0.510, 0.491, 0.460, 0.501 (round 1) and 0.537, 0.526, 0.509, 0.484,
0.459 (round 2): 29 to 40 % under the hover command 0.77, from trims of 0.57 to 0.68 (on
`gz-model-2`, at 15 %: 0.539 to 0.608, 21 to 30 % under, the up steps clipped the same way). The
"trim thrust 1.147" `fly.log` prints at round 2's start (0.996 on `gz-model-2`) is the
integrator's value right after round 1's last recovery (0.95 for 2.4 s from 162.6 s), next to its
±0.5 g clamp; it unwound in round 2's 75 s of doublets, and round 2's first step was taken from a
trim of 0.787. The vehicle swung from 0.6 to 22.7 m in the steps (4.4 to 19.6 m on `gz-model-2`)
and touched the ground twice, each time after the deepest down step of its round (0.460 at
151.6 s, 0.459 at 286.2 s): at 153.5 and 288.2 s of the log, coming down at 3.5 and 3.1 m/s (the
accelerometer's z reads −447 m/s² at the second); the land detector did not trip and the pattern
flew on. `gz-export-model` flew the same way (down steps 0.487 to 0.548) and touched once, at
287.5 s, after its deepest (0.487 at 285.2 s). The model fit
takes no sample under 3 m (the drag job's minimum height), so neither touch is in the fit.

`gz-step.model.yaml` has the lag: 23.15 ms (20.7 to 25.0, grade A), split into a delay of 5.64 ms
and a lag of 17.51 ms, between the motor's 12.5 ms up and 25 ms down. It is the fit Task 7
exports; `gz.model.yaml` is kept as it was. Both runs together (`model gz-model-2 gz-model-step
--holdout-every 5`, `spike/sitl-logs/gz-both.model.yaml`) give 23.44 ms (A).

Why one flight determines the lag and the other did not was probed (`probe.py`: the fit with its
bootstrap on the samples of the doublets only, of the vertical steps only, and of both):

| run | both (the model file's samples) | the steps only | the doublets only |
|---|---|---|---|
| `gz-model-2` (steps of 0.15, the default) | not determined (point 17.6 ms, all delay) | 23.5 ms (21.1 to 24.8) | 27.5 ms (26.9 to 28.5) |
| `gz-model-step` (`--step` 0.2) | 23.1 ms (21.1 to 24.8) | not determined (point 17.6) | 27.7 ms (26.5 to 29.0) |
| `gz-export-model` (`--step` 0.2, the export: one 23.15 ms lag per motor) | not determined (point 28.1) | | |

So the lag is determined on one model-pattern flight of three, and on the third, the export,
whose motors have the one lag the model assumes, it is not. The wider step is not shown to be
why `gz-model-step`'s is: in its own sub-fits the steps alone leave the lag undetermined. It is
R-10's bootstrap edge again (over 5 % of the resamples' optima at the search's reach), flight to
flight.

| | truth (SDF) | `gz.model.yaml` (`gz-model-2`) | `gz-step.model.yaml` (`gz-model-step`) | both runs | `analyze` of `gz-model-step` |
|---|---|---|---|---|---|
| Thrust per kg, m/s² | 4.14114 | 4.12764, −0.33 % | 4.12959 (A), −0.28 % | 4.132, −0.22 % | 4.131, −0.25 % |
| `a` | 1 | 0.9805 | 0.9827 (A; 0.979 to 0.986) | 0.9832 | |
| Roll effectiveness, rad/s²/m | 357.8 | 380.1, +6.2 % | 370.3 (A), +3.5 % | 368.5, +3.0 % | 370.3, +3.5 % |
| Pitch effectiveness, rad/s²/m | 357.8 | 407.9, +14.0 % | 372.0 (A), +4.0 % | 370.3, +3.5 % | 371.8, +3.9 % |
| Yaw effectiveness, rad/s² | 3.1086 | 3.0668, −1.3 % | 3.0900 (A), −0.6 % | 3.087, −0.7 % | 3.091, −0.6 % |
| Inertia xx, yy, zz, kg·m² | 0.02389, 0.02389, 0.04400 | 0.02242, 0.02089, 0.04445 | 0.02302, 0.02292, 0.04414 (−3.7, −4.1, +0.3 %) | 0.02315, 0.02304, 0.04421 | |
| Delay plus lag, ms | 12.5 up, 25 down | not determined | 23.15 (5.64 + 17.51) | 23.44 (6.15 + 17.29) | 24.0 |
| Damping x, y, 1/s | none | not determined | not determined (negative) | | |
| Damping z, 1/s | 0.342 (rotor drag) | 0.347, +1.6 % | 0.4166 (A), +21.8 % | 0.4178, +22.2 % | |
| `mcoef`, 1/s | 0.1202 | not determined | not determined (no airspeed) | | |

Validation of `gz-step.model.yaml` (`spike/sitl-logs/validation/gz-step__*.json`): on its own
hold-out (60 s in 3 spans) thrust +0.16 % (A), yaw 0.039 (A), roll 1.37 (none, "not excited") and
pitch 0.50 (none); on all of `gz-model-2` thrust −0.1 % (A), yaw 0.038 (A), roll 0.513 and pitch
0.54 (none); on `gz-stock-1` thrust −10.2 % (the x500's own curve, as Task 5 found), yaw 0.092
(A), roll 1.47 and pitch 4.6 (none). The lag did not lift roll and pitch to a grade: the fit
still finds their damping negative and `validate` takes it as 0 ("damping taken as 0: the model
has none").

**Step 1: export and look.** `spectra-flight export spike/sitl-logs/gz-step.model.yaml --to
gazebo --out spike/sitl-logs/exports/gz-step` (exit 0); after R-47's fix the same command into
`exports/gz-step-2`, which differs only by `FD_ESCS_EN` 0 and its notes, and which every flight
below used. The SDF against the x500's (`sdf_table.py`; the x500's values are Task 5's):

| | x500 (SDF) | export of `gz-step.model.yaml` | difference |
|---|---|---|---|
| Whole mass, kg | 2.064308 | 2.06431 (the vehicle file's) | 0 |
| `base_link` mass, kg | 2.0 | 2.00031 | |
| `base_link` inertia, kg·m² | 0.0216667, 0.0216667, 0.04 | 0.0210789, 0.0209773, 0.0402634 | |
| Rotor links | 0.016076923 kg at (±0.174, ±0.174, 0.06) m, own inertia 3.8e-07 to 2.6e-05 | 0.016 kg at (±0.174, ±0.174, 0) m, own inertia 6.4e-07 | the rotors in the base's plane |
| Whole inertia about the centre, kg·m² | 0.023891, 0.023891, 0.044000 | 0.0230191, 0.0229175, 0.0441413 | −3.65, −4.07, +0.32 % |
| `motorConstant` (`T_max`/1000²) | 8.54858e-06 | 8.52475e-06 | −0.28 % |
| Thrust per kg, m/s² | 4.14114 | 4.12959 | −0.28 % |
| `momentConstant` | 0.016 | 0.016 (the vehicle file's) | 0 |
| Effectiveness `T_max/I`, rad/s²/m; `T_max·κ/I_zz`, rad/s² | 357.8, 357.8, 3.1086 | 370.33, 371.98, 3.0900 | +3.50, +3.96, −0.60 % |
| `timeConstantUp`, `timeConstantDown`, s | 0.0125, 0.025 | 0.0231489, 0.0231489 | +85, −7.4 % |
| `maxRotVelocity`, rad/s | 1000 | 1000 | 0 |
| `rotorDragCoefficient` | 8.06428e-05 | 0 (`mcoef` not determined) | no rotor drag, so no yaw damping (0.342 1/s on the x500) and no horizontal drag |
| `rollingMomentCoefficient` | 1e-06 | 0 | |
| `rotorVelocitySlowdownSim` | 10 | 10 | |
| Rotor order, positions (FLU), spin | `rotor_0` (0.174, −0.174) ccw, `rotor_1` (−0.174, 0.174) ccw, `rotor_2` (0.174, 0.174) cw, `rotor_3` (−0.174, −0.174) cw | the same | |
| `vehicle.params` | (the airframe: `SIM_GZ_EC_MINn` 150) | `CA_ROTOR` at ±0.174, `KM` ±0.016, `SIM_GZ_EC_MINn` 0, `MAXn` 1000, `FD_ESCS_EN` 0, `THR_MDL_FAC` 0.0152 | |

Every value is the fit's or the exporter's documented choice: thrust and yaw torque within 0.6 %
of the SDF, roll and pitch inertia 3.7 and 4.1 % low (the fit's effectiveness 3.5 and 4.0 % high),
one lag for the motor's two, and no rotor drag because a model-pattern fit has no `mcoef`
(`gz-drag`'s is at PX4's wrong air density, Task 5, and is not in this model file).
`THR_MDL_FAC` 0.0152 is the curve rule's for the fitted `a` 0.983 on Gazebo's `u²`.

**The flights.**

| run | command (all `SIM=gz`) | exit | what |
|---|---|---|---|
| `gz-replay-same` | `PLAN=plans/gz-stock-1`, `params/stock.params` | 0 | 10 segments flown in full |
| `gz-model-step` | `FLY_ARGS="--pattern model --step 0.2" VEHICLE=vehicles/gz-x500.yaml`, `params/gz-truth.params` | 1 | the gate's checks; whole pattern, two ground touches |
| `gz-export-arming` | `EXPORT=exports/gz-step` (the gate's flight), `params/stock.params`, `FLY_TIMEOUT=240` | 4 | the model spawned from the resource path; disarmed by failsafe right after arming (R-47) |
| `gz-replay-export` | `EXPORT=exports/gz-step-2 PLAN=plans/gz-stock-1`, `params/stock.params` | 0 | segments 0 to 8 cut short at 9.2 to 9.9 s, height 14.8 to 15.0 m; segment 9 flown (5.2 s) |
| `gz-export-model` | `EXPORT=exports/gz-step-2 FLY_ARGS="--pattern model --step 0.2" VEHICLE=vehicles/gz-x500.yaml`, `params/gz-truth.params` | 1 | the gate's checks; whole pattern, one ground touch at 287.5 s |
| `gz-truth-gate` | the gate's flight, `params/gz-truth.params` | 0 | 7 of 7 checks pass (Hover hold 0.051 m, Mission tracking 0.351 m) |
| `gz-replay-truth-same` | `PLAN=plans/gz-truth-gate`, `params/gz-truth.params` | 0 | 10 segments flown in full |
| `gz-replay-truth-export` | `EXPORT=exports/gz-step-2 PLAN=plans/gz-truth-gate`, `params/gz-truth.params` | 0 | 10 segments flown in full |

The plans: `replay-plan spike/sitl-logs/gz-stock-1/flight.ulg --to gazebo --out
spike/sitl-logs/plans/gz-stock-1` (10 segments, 140.2 s: nine of 15 s and one of 5.2 s, 12.9 to
153.1 s of the log; segments 0 and 9 under 3 m) and the same for `gz-truth-gate` (10 segments,
142.0 s, the last 7.0 s); each writes the log's own `CA_ROTOR` geometry (the airframe's 0.13 /
0.22 m), which the replay applies last. `run_sitl.sh`'s Gazebo `EXPORT` path (the tar copy into
`/tmp/sitl/models` and `GZ_SIM_RESOURCE_PATH`) ran through the script for the first time in
`gz-export-arming`: the bridge spawned `gz_x500` from it ("simulation model: gz_x500"). Every
replay carried the feed-forward (`yaw_feed_forward.replayed` true) and every log held its applied
parameters.

`gz-truth-gate` and its two replays are not among the brief's four flights. `gz-replay-export`
replays a flight of the x500 on its own curve, `(0.15 + 0.85·u)²`, with an export of the truth
run, which was fitted (and is exported) on `u²`: the round trip there measures the two curves
before the export (below). A plan of the same flight flown on `gz-truth.params` is the round
trip on the curve the export holds (R-50). `gz-replay-sih-plan` (optional) was not flown.

**Pooled, rates low-passed at 5 Hz** (as Task 4's tables: RMS difference, degrees or rad/s /
normalised; every cell "agrees"; SIH's `replay-same-1` for scale):

| run | roll | pitch | yaw | roll rate | pitch rate | yaw rate | thrust % (drag 1/s) | hover thrust % |
|---|---|---|---|---|---|---|---|---|
| SIH `replay-same-1` | 0.231 / 0.073 | 0.170 / 0.028 | 0.405 / 0.053 | 0.0431 / 0.242 | 0.0243 / 0.141 | 0.0180 / 0.130 | +0.20 (0.42) | +1.14 |
| `gz-replay-same` | 0.193 / 0.0634 | 0.176 / 0.0363 | 0.355 / 0.0115 | 0.0259 / 0.169 | 0.0185 / 0.118 | 0.0110 / 0.0468 | −0.22 (0.044) | −0.34 |
| `gz-replay-export` | 0.157 / 0.0770 | 0.164 / 0.0456 | 0.421 / 0.0179 | 0.0137 / 0.107 | 0.0144 / 0.0929 | 0.0168 / 0.116 | −10.88 (0.012) | −4.78 |
| `gz-replay-truth-same` | 0.0665 / 0.0215 | 0.101 / 0.0210 | 0.196 / 0.0066 | 0.00859 / 0.0634 | 0.00817 / 0.0589 | 0.00681 / 0.0274 | −0.16 (0.42) | +0.52 |
| `gz-replay-truth-export` | 0.134 / 0.0432 | 0.121 / 0.0253 | 0.458 / 0.0153 | 0.0111 / 0.0817 | 0.00659 / 0.0476 | 0.0176 / 0.0711 | −0.06 (0.000) | +0.66 |

`gz-replay-same` and `gz-replay-truth-same` compare 120.2 and 122.0 s; `gz-replay-export` 71.6 s
(its cut segments). Without the real vehicle's own drag in the forcing (C-5's other reading) the
thrust moves by 0.006 points or less on every run: on Gazebo the real vehicle's fitted drag is
near nothing.

**The floors against the exports, per segment** (`overlap.py`; pooled, then the per-segment
range and the number of segments compared):

| signal | `gz-replay-same` | `gz-replay-truth-same` | `gz-replay-truth-export` | `gz-replay-export` |
|---|---|---|---|---|
| yaw | 0.0115; 0.002 to 0.036 (5) | 0.0066; 0.004 to 0.008 (5) | 0.0153; 0.010 to 0.027 (5) | 0.0179; 0.012 to 0.554 (2) |
| yaw rate | 0.0468; 0.014 to 0.069 (5) | 0.0274; 0.017 to 0.030 (5) | 0.0711; 0.056 to 0.081 (5) | 0.116; 0.081 to 0.393 (2) |
| roll rate | 0.169; 0.018 to 0.334 (7) | 0.0634; 0.042 to 0.073 (7) | 0.0817; 0.029 to 0.148 (7) | 0.107; 0.046 to 0.117 (2) |
| pitch rate | 0.118; 0.026 to 0.195 (7) | 0.0589; 0.035 to 0.076 (7) | 0.0476; 0.036 to 0.059 (7) | 0.0929; 0.033 to 0.122 (5) |

Segments 0, 1 and 9 move under `QUIET` on every signal on Gazebo (0.3° and 0.015 rad/s RMS: the
x500 holds its hover more tightly than SIH's quad), so attitude and rates are compared in seven
segments of ten and yaw in five.

**The three answers.**

1. **`AGREE` 0.3 holds on Gazebo's floor.** Every same-vehicle signal agrees, the largest roll
   rate's 0.169 (`gz-replay-same`) and 0.063 (`gz-replay-truth-same`), under SIH's 0.238 to 0.250
   (every signal is under SIH's floor but `gz-replay-same`'s pitch, 0.0363 against 0.028 to 0.030);
   in absolute terms the rate differences are 0.6 to 0.76 of SIH's (roll rate 0.0259 against
   0.0431 rad/s, `replay-same-1`) and the angles' alike or smaller, as a quieter gyro and a
   tighter loop would give. Pooled, nothing on Gazebo comes near 0.3. Per segment,
   `gz-replay-same`'s roll rate reaches 0.334 in segment 6 (its verdict there "differs"): that is the limit the spec's
   "Thresholds from one simulator" names, a per-segment one, as on SIH (R-35's 0.65); the pooled
   verdict stands. Why the two Gazebo floors differ by 2.7 times on roll rate (0.169 against
   0.063) is not known: two flights, two thrust curves, two plans; `gz-replay-same`'s segment 6
   alone is 0.334. No threshold is moved on these flights (R-49).
2. **The export lands near the floor, not on it, and reads its curve.** On the plan of the curve
   it holds (`gz-replay-truth-export`, every segment in full) it agrees on every signal, its thrust
   at −0.06 % against the floor's −0.16 %; it sits over its floor by 0.004 to 0.022 on roll, pitch,
   yaw and roll rate, under it on pitch rate (0.048 against 0.059), and over it by 0.044 on yaw
   rate (0.071 against 0.027), where every one of its segments (0.056 to 0.081) is above every
   segment of the floor (0.017 to 0.030). The likeliest reason, not tested: the export has no
   rotor drag (`mcoef` is not in a model-pattern fit), so none of the x500's yaw damping, 0.342
   1/s (`gz-export-model`'s fit finds no yaw damping, rightly). On `gz-stock-1`'s plan
   (`gz-replay-export`) attitude and rates agree, under 0.12, and the thrust reads −10.88 %
   (segments −10.1 to −11.7) with every segment but the last cut short at 9.2 to 9.9 s: the export
   flies `u²` and the plan's x500 flew `(0.15 + 0.85·u)²`, which on the plan's demands gives the
   export 9.8 % less thrust (`curve.py`). That is the exporter's documented reach (Gazebo's `r₀` is
   taken as 0; the x500's own curve is not of the model's form), not an error of the fit. The
   export's own thrust at the hover demand is +0.4 % of the x500's by the two SDFs (`T_max`
   −0.28 %, `THR_MDL_FAC` 0.0152 for the fitted `a`), and it reads −0.06 % against the floor's
   −0.16.
3. **The missing vertical drag does nothing to `thrust_pct` on Gazebo's own vehicles; the drift
   the spec feared is there.** Gazebo has no vertical drag on either side (the motor model's drag
   acts across the rotor axis), so the fit's drag has nothing to find and reads 0.044, 0.42,
   0.000 and 0.012 1/s on the four replays (weakly determined where the two vehicles are alike, as
   on SIH), and C-5's term moves no reading by more than 0.006 points. The same vehicle reads
   −0.22 and −0.16 %. With no drag to slow it, the −9.8 % export sinks 7.4 to 8.3 m/s more than the
   real vehicle per segment and leaves the band after 9.2 to 9.9 s in nine segments of ten, where
   SIH's +40 % vehicle, held near 4 m/s by its 1.0 1/s of drag, stayed in (R-32): the spec's risk,
   measured. Its reading, −10.9 % for −9.8 %, is 1.1 points (11 %) over in size; SIH's +40 % runs
   read +44.1 and +43.6 % (10 to 12 % over), with drag. So the over-read is not the vertical drag.
   A real vehicle, which has vertical drag, replayed on a Gazebo export (no `mu_z` there): not
   flown here.

**R-45 re-read** (R-48; the truth run's fit is `gz-step.model.yaml`; the export's flight
`gz-export-model`'s fit, `spike/sitl-logs/gz-export.model.yaml`, is against the export's SDF):

| R-45 bound | `gz-model-2` (`gz.model.yaml`) | `gz-model-step` | `gz-export-model` against the export | kept |
|---|---|---|---|---|
| thrust per kg within 1 % | −0.33 % | −0.28 % | −0.15 % (4.12357 for 4.12959) | yes |
| `a` within 0.03 of 1 | 0.981 | 0.983 | 0.988 | yes |
| yaw effectiveness within 5 % | −1.3 % | −0.6 % | +1.3 % (3.130 for 3.0900) | yes |
| roll, pitch effectiveness within 15 % | +6.2, +14.0 % | +3.5, +4.0 % | +9.4, +9.5 % (405.3, 407.2) | yes |
| inertia zz within 5 %, xx and yy within 15 % | +1.0; −6.2, −12.6 % | +0.3; −3.7, −4.1 % | −1.4; −8.8, −8.8 % | yes |
| yaw damping within 30 % of 0.342 | +1.6 % | +21.8 % | none found (the export has none) | yes |
| `mcoef` within 5 % of 0.1202, at the flight's air density | `gz-drag`: 0.1169 (−2.8 %) | no new drag run | | yes (tested since the fix round) |
| the lag | not determined | 23.15 ms, between 12.5 and 25 | not determined (point 28.1; the export's 23.15) | held now when determined (R-48) |
| hold-out thrust bias within 1 %, yaw grade A | +0.1 %, A | +0.16 %, A; yaw 0.039, A | | yes (tested since the fix round) |
| hold-out roll and pitch grades | none | none (damping taken as 0) | | not held |

`gz-export-model`'s fit: thrust per kg 4.124 (C), `a` 0.988, effectiveness 405.3, 407.2 and 3.130
(C), inertia 0.0210, 0.0209 and 0.04351, no lag, no damping on any axis; `analyze` of the same log
gives 415.2, 428.7 and 3.081 with no motor response. Its roll and pitch read 9.4 and 9.5 % over
the export's, nearer R-45's 15 % than the truth run's 3.5 and 4.0 %: the fit without a lag puts
roll and pitch high, as on `gz-model-2` (+6.2, +14.0). No R-45 bound moves on these runs: the
readings of the same bound overlap across runs, and only the lag gets one, from the truth's own
two time constants, not from a reading.

### The public logs replayed, and the real-flight case (Task 8)

2026-11-27. The seven public logs in `spike/logs` and nothing else: no log was searched for or
fetched. Every flight below was flown by `run_sitl.sh` from the repository root, one at a time,
into `spike/sitl-logs/<run>/`; the plans are in `spike/sitl-logs/plans/public-<id>` (SIH) and
`plans/public-<id>-gz` (Gazebo), and the outputs of every command, the flight script
(`fly-sih.sh`) and the comparison driver (`run.py`: `compare` as built, then where each segment
was placed) in `spike/sitl-logs/public-logs/`.

**The plans.** `replay-plan LOG --to sih --out spike/sitl-logs/plans/public-<id>` on the seven
logs, and `--to gazebo` on the three 8-rotor ones (C-2). They are Task 1's measurement again,
to the segment:

| log | rotors | `--to sih` | `--to gazebo` |
|---|---|---|---|
| `47d788e6` | 4 | exit 0: 20 segments, 298.7 s (nineteen of 15 s, one of 13.7 s), 15.7 to 1259.8 s of the log; segment 0 under 3 m (lowest 1.0 m), the others 4.8 to 9.2 m | |
| `0e913883` | 4 | exit 0: 1 segment of 15.0 s at 14.8 s, lowest 2.4 m | |
| `bf15f2d3` | 4 | exit 0: 3 segments, 30.9 s (15.0, 10.8 and 5.1 s at 9.7, 24.7 and 70.2 s), each lowest 1.0 m | |
| `fe53b4ce` | 4 | exit 0: 1 segment of 12.2 s at 121.8 s, lowest 1.0 m | |
| `5bb11f24` | 8 | exit 2: "nothing to replay" (on the ground, then below 1 m: taking off or landing) | exit 2, the same |
| `e8a25ffb` | 8 | exit 2: "SIH needs one rotor in each quadrant (four rotors): the log has 8 rotors" | exit 0: 1 segment of 7.7 s at 15.4 s, lowest 1.0 m |
| `34d336ff` | 8 | exit 2, the same | exit 0: 20 segments of 15 s, 300.0 s, 458.1 to 1482.1 s; lowest 3.4 to 5.2 m, none under 3 m |

Every one of the seven logs flew with `MC_BAT_SCALE_EN` 0 (its initial parameters, not changed
in the log), so the 0 every plan writes is the log's own, and Step 3's open question (what the
replayed thrust means when the real vehicle scaled it by its battery) does not arise for them.

**Step 1: the replay itself, on every public log SIH can fly.** Four logs, four flights, each
`PLAN=spike/sitl-logs/plans/public-<id> examples/sitl-gate/run_sitl.sh
examples/sitl-gate/params/stock.params spike/sitl-logs/public-<id>` (the stock SIH vehicle, the
plan's `controller.params`: the log's own attitude and rate gains and its rotor positions in
SIH's slots), compared with `spectra-flight compare spike/logs/<log>.ulg
spike/sitl-logs/public-<id>/flight.ulg --plan spike/sitl-logs/plans/public-<id>/plan.json`:

| run | exit | `fly.log` | placed by `compare` | where (the start against the Offboard span's; the span against the segment) | the yaw feed-forward |
|---|---|---|---|---|---|
| `public-0e913883` | 0 | 1 of 1 flown, 15.0 s | 1 of 1, 15.0 s flown, 13.0 s compared | −0.005 s; +0.012 s | in the plan (16.2°/s at most), replayed; nothing left out |
| `public-fe53b4ce` | 0 | 1 of 1 flown, 12.2 s | 1 of 1, 12.2 s, 10.2 s compared | −0.005 s; +0.020 s | none in the plan (the real flight fed none forward): `replayed` false, and nothing to leave out |
| `public-bf15f2d3` | 0 | 3 of 3 flown, 15.0, 10.8 and 5.1 s | 3 of 3, in full, 24.9 s compared | −0.001 to +0.005 s; +0.012 to +0.044 s | in segment 2 only (1.8°/s at most), replayed; nothing left out |
| `public-47d788e6` | 0 | 20 of 20 flown (nineteen 15.0 s, one 13.7 s) | 20 of 20, in full, 258.7 s compared | −0.012 to +0.003 s; +0.012 to +0.036 s | in segment 17 only (39.6°/s at most), replayed; nothing left out |

No segment was cut short and none went unplaced. Each log's own gains flew the stock SIH
vehicle through every segment, so no flight was repeated with a `controller.params` of comments
only. Each segment starts within 12 ms of its Offboard span and each span outlasts its segment
by 12 to 44 ms, near what Task 2 measured on `stock-1`'s plan (+0.012 to +0.036 s; `bf15f2d3`'s
+0.044 s is over it).

What `compare` reads (pooled, normalised, the body rates low-passed at 5 Hz; `d` differs, `a`
agrees; thrust over the segments above 3 m):

| run | roll | pitch | yaw | roll rate | pitch rate | yaw rate | vertical |
|---|---|---|---|---|---|---|---|
| `public-0e913883` | 0.635 d | 0.237 a | 0.600 d | 0.846 d | 0.456 d | 1.04 d | thrust not judged (its one segment under 3 m); Δv +1.37 m/s; hover thrust +9.7 % |
| `public-fe53b4ce` | 0.257 a | 0.335 d | 1.16 d | 0.648 d | 0.357 d | 1.08 d | not judged; Δv −0.089 m/s; hover −1.1 % |
| `public-bf15f2d3` | 0.266 a | 0.346 d | 0.842 d | 0.537 d | 0.508 d | 1.08 d | not judged (three under 3 m); Δv −0.342 m/s; hover +2.1 % |
| `public-47d788e6` | not compared (0.386° RMS) | not compared (0.345°) | 0.248 a | not compared (0.0148 rad/s) | not compared (0.0129) | not compared (0.0438) | thrust +0.74 % (19 segments; −0.24 to +1.99 % each), drag 4.5e-5 1/s; Δv −0.19 m/s; hover +22.6 % |

**What these say, and what they do not.** They test the replay: on four logs of two vehicles
(`0e913883`, `bf15f2d3` and `fe53b4ce` are one quadrotor, `47d788e6` another), plans of 1 to 20
segments, 12.2 to 298.7 s, from 1.0 m up, were flown in full on SIH with each log's own gains,
placed and aligned as on `stock-1`'s plan, the feed-forward carried where the plan has one. They
say nothing about those vehicles' models: no model of them was fitted, exported or flown; the
vehicle flown is SIH's stock quadrotor, and the "differs" above is SIH's quadrotor against each
real vehicle, which no one expected to be alike. `47d788e6`'s calm hover moved roll, pitch and
the rates too little to compare (under `QUIET`); its yaw agrees. Its thrust reads within 1 % at
the start and rises with the flight's time (−0.24 % at 60.7 s, +0.98 at 660.7 s, +1.99 at
1230.7 s) while the log's battery fell from 23.2 to 19.3 V (`battery_status` at 20 and 1250 s)
with `MC_BAT_SCALE_EN` 0: the real vehicle's thrust per command falling with its voltage, against
SIH's, which has no battery, would read so; not tested further. That the first segments read
within 1 % is two vehicles' thrust per command lying close, not a fit. `hover thrust` is PX4's
estimate (R-42).

**Step 2: the candidates (C-7).** `spike/logs/candidates/` did not exist when this task started.
The search for public logs is Daniel's (the spec marks it so) and was not made: no candidate was
fitted and there is no candidate row. **Step 3** (a log at grade B or better on thrust and all
three axes) was therefore not reached.

**Step 4: the octorotor `34d336ff`, grade C.** The real-flight case rests on a grade C model of
one vehicle, and goes no further than its export:

```
spectra-flight model spike/logs/34d336ff-3d61-4b6f-a03f-a285c1ffca82.ulg --holdout-every 4 \
    --out spike/sitl-logs/public-34d336ff.model.yaml                                 # exit 0
spectra-flight validate spike/sitl-logs/public-34d336ff.model.yaml spike/logs/34d336ff-...ulg  # exit 0
spectra-flight export spike/sitl-logs/public-34d336ff.model.yaml --to gazebo \
    --out spike/sitl-logs/exports/public-34d336ff                                    # exit 0 (before R-53's check;
    # with it, the same into exports/public-34d336ff-fixed exits 2 and writes nothing)
spectra-flight replay-plan spike/logs/34d336ff-...ulg --to gazebo --out spike/sitl-logs/plans/public-34d336ff-gz
SIM=gz EXPORT=spike/sitl-logs/exports/public-34d336ff PLAN=spike/sitl-logs/plans/public-34d336ff-gz \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params spike/sitl-logs/public-34d336ff-gz  # exit 4
```

- **The fit** (`public-34d336ff.model.yaml`, no vehicle file: no mass, inertia or torque per
  thrust; 215 s held out in 11 spans): thrust per kg 3.163 m/s² (C); `a` held at the log's
  `THR_MDL_FAC` 0 (not determined: the summed command spans 0.05 of its range, 0.40 needed);
  `c` 0 (C); the lag 35.79 ms (C), all of it delay; effectiveness 4.894 (roll), 1.915 (pitch)
  rad/s²/m and 1.548 rad/s² (yaw), all C, roll and pitch with the note that the rate setpoints are
  weak instruments (first-stage F 69.9 and 33.4, 100 needed); yaw damping 0.386 1/s (C), roll
  and pitch damping not determined (negative), no `mu_z`, no drag. These are the model record's
  numbers for this log (thrust 3.17, roll 4.14, pitch 1.77, yaw 1.55, 35.8 ms, all C). The lag's
  printed interval, 35.851 to 35.942 ms, does not hold its value, 35.792 ms; found, not looked
  into.
- **Validation on its hold-out** (378 windows, all hover or "other"; none aggressive, climbing
  or forward): thrust +0.3 % (A; hover +0.5 %, other +0.1 %, body z drag taken as 0); yaw 0.435
  (none; hover 0.339, other 0.535); roll 1.35 (none, "not excited") and pitch 1.09 (none), their
  damping taken as 0. The model holds the octorotor's thrust and none of its rotation.
- **The export, as first written** (exit 0): `assumed` — the mass, 1 kg nominal ("forces,
  torques and energies in this simulation are not the vehicle's; motion is"); torque per thrust,
  0.016 m nominal; grade C for thrust per kg, the lag, the three effectivenesses and the yaw
  damping; the geometry from the log's parameters (eight rotors at ±0.35 m, two at each corner,
  `airframe_12001`); rotor mass 0.003336 kg; `maxRotVelocity` 1000 rad/s; no rotor drag (`mcoef`
  not determined); `FD_ESCS_EN` 0. `dropped` — the delay folded into the lag (both time
  constants 35.8 ms), separate spin-up and spin-down, the yaw damping (0.386 1/s; the motor
  model has none), speed-squared and body-z drag, the voltage effect. `THR_MDL_FAC` 1 (the curve
  rule for `a` 0 on Gazebo's `u²`). The base link's inertia: ixx 0.643092, iyy 1.64894, izz
  0.0261574 kg·m².
- **The flight** (exit 4): Gazebo refused the model's base link, "Error Code 19: A link named
  base_link has invalid inertia" (`px4.log`); the bridge found `airframe_12001` and spawned it
  without its sensors, PX4's preflight checks reported accelerometer, gyro, barometer and
  compass missing and EKF2 without data, and `fly.py` failed with "ready to arm: not within 180
  s". There is no log, so nothing to compare. The run folder is kept.
- **Why** (R-53): iyy 1.649 is more than ixx + izz, 0.669, and no rigid body's principal moments
  do that. The fit puts pitch 2.56 times harder to turn than roll (eff_x over eff_y) on a frame
  whose rotors sit at ±0.35 m on both axes, and izz, from the nominal torque per thrust, is small.
  Only izz could close it: the base link's would have to be 1.006 kg·m² or more, a torque per thrust
  of about 0.5 m at the fitted yaw effectiveness, which no propeller has. So it is the fit's roll and
  pitch, the axes its own notes flag, not the nominal values. The export now refuses such an
  inertia (exit 2, naming the moments: `export ... --out spike/sitl-logs/exports/public-34d336ff-fixed`
  exits 2 and writes nothing), and the chain stops there.
- **`e8a25ffb`**, the other 8-rotor log with a plan (`--to gazebo`, 1 segment of 7.7 s, under
  3 m), was not flown: a Gazebo replay needs an 8-rotor Gazebo vehicle of that log's layout,
  which only an export of its own model would give, and its log has no model (the model record:
  "not applicable", no stretch of at least 1 s to fit); the brief does not ask for one. Flying it
  on another vehicle's export would replay one vehicle's commands on another's model. Per C-2 it
  is recorded as not replayed. `5bb11f24` has nothing to replay on either target.

So the real-flight case is: a grade C model of one octorotor, whose hold-out grades its thrust A
and no axis of its rotation, and whose export Gazebo cannot load. No real flight has been
replayed on a model of its own vehicle. No threshold or bound moves on these flights (R-55).

### The plan's calls, and what the runs showed

The plan's calls C-1 to C-8 (Claude's, made while writing the plan; each that changed the spec
has its dated line there), then the rulings taken while building, R-40 to R-55.

- **C-1, a flight is replayable above 1 m, and the thrust is judged above the fit's height**
  (Task 1, Task 3). Built as called (`REPLAY_MIN_HEIGHT_M` 1.0; a segment under the plan's
  `fit_min_height_m`, 3 m, is compared on attitude and rates and kept out of the thrust fit).
  `stock-1`'s plan now runs 44.3 to 191.5 s (46.0 to 187.6 at 3 m), its segments 0 and 9 going
  down to 1.01 m; on them most signals read "not compared" (too little motion) and roll rate is
  compared (Task 4). Of the public logs, `bf15f2d3` (3 segments) and `fe53b4ce` (1) got the SIH
  plans they lacked at 3 m, every segment of both under 3 m, so their thrust is not judged;
  `0e913883`'s one segment (from 14.8 s) goes down to 2.4 m, so its thrust is not judged
  either (Task 8). `5bb11f24` never rises above 1 m (0.7 m at most) and has no plan
  on either target. Nothing in the runs gave 1 m a reason to move.
- **C-2, a log SIH cannot fly is not replayed on SIH** (Task 8, R-51). Of the three 8-rotor
  logs, `5bb11f24` has nothing to replay; `e8a25ffb` has a Gazebo plan (1 segment of 7.7 s) and
  was not flown, there being no Gazebo vehicle of its layout without a model of it; `34d336ff`
  has a Gazebo plan (20 segments, 300 s), and its replay on its own export did not fly: Gazebo
  could not load the export (R-53). The spec's sentence is "every public log SIH can fly".
- **C-3, plan format version 2 keeps degrees** (Task 1). Built as called. Plan 2's kept runs
  with their version 1 plan still compare as they did (yaw "not compared", "22 % of the samples
  left out", roll, pitch and their rates to 0.001: `test_a_replay_flown_before_still_compares`).
- **C-4, the feed-forward goes out through `mavlink_direct`** (Task 2). The plugin could send it
  in the container (`MavlinkMessage(name, system, component, target system, target component,
  fields as JSON)`), so the stop condition was not reached. PX4 took it: on `replay-smoke` the
  logged `yaw_sp_move_rate` is off the plan's yaw rate by an RMS of 0.060 of the plan's, and
  `compare` reads it as carried in every SIH and Gazebo replay with a yaw rate in its plan.
  One deviation from the plan's wording: the segment's clock starts at PX4's `COMMAND_ACK`,
  not at the reported flight mode, which comes with the 1 Hz `HEARTBEAT` (the spec's dated
  line in "Flying a replay").
- **C-5, the thrust fit gets the real vehicle's own vertical drag** (Task 3, Task 4: R-42).
  Kept: on the same runs every +40 % reading is nearer its truth with the term than without
  it (by 1.1 to 5.0 points, four readings on two plans), and the same vehicle stays within
  +1 %. The +40 % vehicle reads +44.1 % and its export +43.6 % (+39.1 true); the over-read is
  smaller and still there, and the plan's own test against plan 2's +41.4 % is not met by the
  export's run, whose reading moved by the flight, not the term. On Gazebo, where neither side
  has vertical drag, the term moves no reading by more than 0.006 points (Task 7).
- **C-6, hover thrust is reported beside `thrust_pct`, not judged** (Task 3). It reads +1.05 to
  +1.29 % for the stock SIH vehicle and its export, but +61.46 and +59.38 % for the +40 %
  vehicle and its export: PX4's estimate reads that vehicle 11 to 13 % under its motors (R-42).
  On Gazebo it reads −0.34 % on the x500 replayed on itself, +0.52 and +0.66 % on the
  same-vehicle and round-trip replays of the `u²` plan, and −4.78 % where the export flies 9.8 % less thrust (`gz-replay-export`; the fit reads
  −10.88). So where the thrust differs it is far from the truth on both simulators; reported,
  never a check.
- **C-7, the search for public logs is Daniel's** (Task 8, R-52). `spike/logs/candidates/` did
  not exist when Task 8 started; no log was looked for or fetched, and the spec's fallback (the
  octorotor `34d336ff`) was taken.
- **C-8, not in this plan.** None of its items was taken up; each stays in "Not done, and open"
  with what this plan's runs added to it: the bootstrap's edge on the delay (on Gazebo the lag
  is determined on one model-pattern flight of three, R-46; this machine's
  `test_stock_1_gives_the_thrust_and_grades_the_rest`), `QUIET` absolute (Gazebo's segments 0,
  1 and 9 and `47d788e6`'s calm hover are under it), per-segment verdicts (Gazebo's same-vehicle
  roll rate reaches 0.334 in one segment; the changed SIH vehicle's yaw rate meets the floor at
  0.169 in another), `--max-s` ranking by yaw (the turns it favours are compared now, not left
  out).

Other calls that changed the plan but not the spec: `comparison.json`'s `engine_version` is the
comparing engine's (the plan's is in the plan); hover thrust takes every in-air sample of a
log that has no `valid` flag (PX4 logs one); a low segment's change of vertical speed stays in
`dv_diff_m_s` and `per_segment`, its thrust there null; `replay_pair` keeps its default output
by planning above 3 m unless asked (`min_height_m`, Task 1); Task 2's first flight, with the
clock at the command (`replay-smoke-command-clock`, a ratio of 0.103), and plan 2's gate flight
(`stock-check-v1`) are kept beside the new runs; Task 7 flew three runs beyond its brief's four
(R-50); `e8a25ffb`'s Gazebo plan was not flown (C-2).

### Rulings, yaw, Gazebo and real flights

- **R-40, the thresholds stay; the yaw axis is judged on `stock-1`** (Task 4, by the brief's
  Step 3 rule). `AGREE` 0.3, `QUIET` (1°, 0.05 rad/s), `RATE_LOWPASS_HZ` 5, `YAW_FF_MIN_RAD_S`
  0.01, `YAW_FF_SETTLE_S` 2, `FF_CARRIED` 0.5 and `VERTICAL_SKIP_S` 0.5 are not moved. With the
  feed-forward replayed, every same-vehicle run agrees on every signal, yaw and yaw rate
  included (the largest 0.250, roll rate, `replay-smoke`); `replay-inertia` differs on roll rate,
  pitch rate, yaw and yaw rate (0.461 the least of them), and no pooled value of the floor and
  the inertia run overlap, so nothing gives a threshold a place between them. Every run
  reads as carrying the feed-forward under `FF_CARRIED` (Task 2 measured 0.060 of the plan's RMS
  on `replay-smoke`).
  `VERTICAL_SKIP_S` was not measured again at other starts. Cost if wrong: as R-35, one flight
  of one simulator; the floor's roll rate is still 0.05 under 0.3.
- **R-41, the roll and pitch angles carry the heading's error** (Task 4; recorded, the method
  not changed). `compare`'s roll and pitch are ZYX Euler angles, taken about each vehicle's own
  heading; a simulated vehicle whose yaw lags by ψ while it holds the real tilt reads a roll
  difference of about the pitch times sin ψ. On `replay-inertia` that is 1.9 to 2.8° of roll in
  segments 4 to 6 (31° of pitch, 5 to 5.7° of yaw) against a tilt error of 0.43 to 0.47°, and it
  turns its pooled roll into "differs" (0.439). The verdict is right (the vehicle differs) on
  the wrong axis: a yaw error reads as roll. Plan 2's floor carried the same thing from the
  missing feed-forward (roll 0.131 to 0.135, now 0.071 to 0.076). Not changed here: comparing the
  tilt (the body z axis) and the heading in place of three Euler angles is a change to
  `compare`'s signals and to every recorded number. Cost: a vehicle with a yaw problem flown
  pitched over reads a roll problem as well; the yaw and yaw rate verdicts beside it say where
  it comes from. Open, below.
- **R-42, C-5 is kept: the thrust fit's forcing has the real vehicle's own vertical drag**
  (Task 4, by the plan's C-5 and the brief's Step 4). On the same runs, with the term every +40 %
  reading is nearer its truth than without it (four readings, two plans: by 1.1 to 5.0 points),
  and the same vehicle stays within +1 % (moved by 0.03 points or less). The brief's comparison
  with plan 2's own +41.4 % for `replay-export-changed` is not met (+43.6): that run's reading
  moved +3.5 points between plan 2's flight and this one without the term, which C-5 cannot
  cause and does not undo; the ruling compares the fit with and without the term on the same
  flights. The fit, its test (`test_the_thrust_fit_holds_the_real_vehicles_drag`) and the spec's
  line stand. The over-read on SIH is smaller and not explained (+4.1 and +4.5 points here).
  Cost if wrong: the term is the forcing's, `a_T = g − v̇_z,real − μ·v_z,real`; reverting it is
  the term and its test. `hover_thrust_pct` is recorded beside each run (above): on SIH it reads
  the +40 % vehicle as +61 %, PX4's estimate and not the vehicle, so it does not cross-check the
  fit here.

- **R-43, `SIM=gz` starts the PX4 binary on airframe 4001, and an export's model goes on the
  resource path** (Task 5, from `px4-rc.simulator` in the build volume). `run_sitl.sh` runs what
  `make px4_sitl gz_x500` runs, the binary with `PX4_SIM_MODEL=gz_<model>`, and names the airframe
  (`PX4_SYS_AUTOSTART=4001`), because a model without an airframe file of its own has no make
  target and no autostart by name. A Gazebo export's `model/<name>` is copied into the container
  as `/tmp/sitl/models/<name>` and that folder is put on `GZ_SIM_RESOURCE_PATH`; PX4's
  `gz_env.sh` appends its own models after it, and the bridge spawns `<name>/model.sdf` from the
  path (tried with a renamed x500 in the spike). No copy beside PX4's models. An export or a plan
  whose target is not `SIM`'s (`sih` for `SIM=sih`, `gazebo` for `SIM=gz`) exits 2 naming both,
  before Docker is called (Review Focus 5). Cost if wrong: a later PX4 that changes how
  `gz_bridge` finds a model needs the copy instead; the exit 2 says nothing then, the flight
  fails with exit 4 and `px4.log` names the model.
- **R-44, the truth run's parameters are `SIM_GZ_EC_MINn` 0, `FD_ESCS_EN` 0 and
  `MPC_THR_HOVER` 0.77** (Task 5; the brief names the first). With no minimum rotor speed the
  bridge reports an idle motor as an ESC not armed and PX4 disarms 0.3 s after arming
  (`spike/sitl-logs/gz-model`, the first try), so the ESC failure check is off for this run; and
  the model pattern's trim is `MPC_THR_HOVER`, so it is set to the hover command of the `u²`
  curve. Neither changes the vehicle. Cost if wrong: an ESC failure would not be caught in this
  run, where nothing fails an ESC.
- **R-45, the Gazebo acceptance**, for the x500 truth run's fit (`model --holdout-every 5` of
  the model pattern on `gz-truth.params`, against the SDF's values as read above), set from
  `gz-model-2` and `gz-drag`: thrust per kg within 1 % (−0.33 %); `a` within 0.03 of 1 (0.981);
  yaw effectiveness within 5 % (−1.3 %) and roll and pitch within 15 % (+6.2, +14.0 %: the spec's
  5 % is met by `analyze`'s windowed fit, +2.6 and +3.1 %, not by the model file's whole-flight
  fit); inertia zz within 5 % (+1.0 %), xx and yy within 15 % (−6.2, −12.6 %); yaw damping within
  30 % of the rotor drag's 0.342 (+1.6 %); `mcoef` from the drag pattern within 5 % of 0.1202 at
  the logged density (−2.8 %). Not held: the lag (not determined at `--holdout-every 5`; one
  value cannot be 12.5 and 25 ms, and `analyze` reads 24.7), roll and pitch damping and `mu_z`
  (the truth has none; not determined is right), and the hold-out's roll and pitch grades (none:
  the model file has no lag). The hold-out's thrust bias within 1 % (+0.1 %) and its yaw grade A
  are held. These are Task 7's bounds for `test_gazebo_fit_is_near_the_sdf`. Cost if wrong: one
  flight of one Gazebo vehicle, and the roll and pitch bound is wide; it is what the fit gave.
- **R-46, the lag comes from one more truth run, and `physical()` keeps it required** (Task 7,
  by the controller's ruling). `gz.model.yaml` has no lag and its export exits 2; no lag is
  assumed and the export's contract is not changed. `fly.py`'s model pattern gained `--step
  FRACTION` (default 0.15, at most 0.5; `test_fly_py_model_pattern_step`), and `gz-model-step`
  (0.2) gives `gz-step.model.yaml` with a lag of 23.15 ms (A), which is exported; `gz.model.yaml`
  stays as it was and both fits are in the table above. The lag is determined on one
  model-pattern flight of three (`gz-model-2` and `gz-export-model` not), and the wider step is
  not shown to be the cause (`probe.py`). Nor was the step 20 % as flown: `fly.py` takes each
  step from the height loop's current trim, and the loop's integrator, which runs on while its
  output is clipped at 0.95, swung that trim from 0.57 to 0.79 at the steps, so eight of ten up
  steps were clipped at 0.95 and the down steps went 29 to 40 % under the hover command
  (`steps.py`; 21 to 30 % on `gz-model-2` at 15 %). Cost: the x500 touched the ground twice
  (`gz-model-step`) and the export once (`gz-export-model`) at about 3 m/s, each after the
  deepest down step of a round (0.459 to 0.487); the samples under 3 m are not fitted. The
  pattern's height loop, not the step size alone, sets how deep a step goes; it is recorded, not
  changed here. If the lag had not come out, the export steps would not have been flown.
- **R-47, a Gazebo export turns PX4's ESC check off** (Task 7, P-6: the defect the first flight
  of an export showed). With `SIM_GZ_EC_MINn` 0 a motor at idle turns at 0 rad/s, which PX4
  v1.15.4's bridge reports as an ESC not armed; `gz-export-arming` (the gate's flight on
  `exports/gz-step`) was disarmed by failsafe right after arming, as Task 5's `gz-model` was
  (R-44). `vehicle.params` now writes `FD_ESCS_EN` 0, says so under `assumed` and in the
  export's README (commit "Export: Gazebo's vehicle.params turns the ESC check off";
  `test_the_esc_check_is_off_for_a_motor_that_idles_at_zero`, which fails without it). Cost: no
  ESC failure is detected in a flight of an export, where nothing fails one.
- **R-48, R-45 re-read: no bound moves; the lag is held when it is determined** (Task 7, by the
  controller's ruling on R-45). Every R-45 bound holds on `gz-model-step` and on
  `gz-export-model` against the export's SDF (the table above), and each bound's readings across
  the runs overlap, so none is moved to a value between them; roll and pitch stay at 15 % (+3.5,
  +4.0 % now, +6.2, +14.0 on `gz-model-2`, +9.4, +9.5 on the export's flight), yaw damping at 30 %
  (+21.8 % now, +1.6 before). The lag, "not held" in R-45, is held now as the model's one value
  between the motor's 12.5 ms up and 25 ms down when the fit determines it (`gz-model-step`
  23.15 ms; `analyze` 24.0 and 24.7 ms): a bound from the truth, not from a reading. `mcoef` is
  compared at the flight's air density (0.1169 against 0.1202, `gz-drag`, Task 5; no drag run
  here). R-45's two hold-out bounds and its drag bound are tested now and none fails on the kept
  runs: `gz-step.model.yaml` on its own hold-out (60 s in 3 spans, 95 windows) has a thrust bias
  of +0.16 % graded A (within 1 %) and yaw 0.039 graded A
  (`test_gazebo_fit_holds_its_holdout`); `gz-drag`'s `mcoef`, 0.16326 1/s referred to sea level
  through PX4's logged density (0.6277 kg/m³), is 0.16326·√(0.6277/1.225) = 0.11686 at the
  flight's density, −2.8 % of 0.12023 (within 5 %;
  `test_gazebo_drag_gives_mcoef_at_the_flights_density`). Cost: the roll and pitch bound is
  still wide; it is what the fits without a lag give.
- **R-49, the thresholds stay on Gazebo** (Task 7, by the brief's Step 3). `AGREE` 0.3, `QUIET`,
  `RATE_LOWPASS_HZ`, `YAW_FF_MIN_RAD_S`, `YAW_FF_SETTLE_S`, `FF_CARRIED` and `VERTICAL_SKIP_S`
  are not moved. Gazebo's two same-vehicle floors are under SIH's on every signal but
  `gz-replay-same`'s pitch (0.0363 against 0.028 to 0.030; roll rate 0.169 and 0.063 against
  0.238 to 0.250) and nothing pooled comes near 0.3; per segment
  `gz-replay-same`'s roll rate reaches 0.334 (segment 6, "differs"), recorded as the per-segment
  limit, as on SIH. The floors are two flights of one simulator each; no threshold changes on
  them. Cost if wrong: as R-40; a vehicle 0.3 off on Gazebo is further from its floor than on SIH.
- **R-50, the round trip is also flown on a plan of the curve the export holds** (Task 7; two
  replays and a gate flight beyond the brief's four). The x500's own curve, `(0.15 + 0.85·u)²`,
  is not of the model's form; the truth run was fitted on `u²` and the exporter writes Gazebo's
  `r₀` as 0, so `gz-replay-export` (on `gz-stock-1`'s plan) measures the curves' 9.8 % before the
  export: it reads −10.9 % and is cut short in nine segments. `gz-truth-gate` (the gate's flight
  on `gz-truth.params`, 7 of 7 checks) gives a plan on `u²`, flown on the x500
  (`gz-replay-truth-same`) and on the export (`gz-replay-truth-export`): the round trip proper,
  every segment in full, every signal agreeing, the thrust −0.06 %. Both are recorded and
  tested. Cost: three more flights (25 minutes); none changes a threshold or a bound.
- **R-51, every public log SIH can fly is replayed on SIH; the others are recorded** (Task 8, by
  the plan's C-2). The spec's Proof asked for a replay of every public log on the stock SIH
  vehicle; its sentence is now "every public log SIH can fly" (a dated line there). The four
  quadrotor logs were flown on SIH (`public-47d788e6`, `public-0e913883`, `public-bf15f2d3`,
  `public-fe53b4ce`), every segment flown and placed. Of the three 8-rotor logs, which have no
  SIH allocation: `5bb11f24` has nothing to replay on either target (below 1 m throughout);
  `e8a25ffb` has a Gazebo plan and was not flown (no 8-rotor Gazebo vehicle of its layout: its
  log has no model to export); `34d336ff`'s Gazebo replay on its own export did not fly (R-53).
  Each log's own gains flew SIH, so no comments-only `controller.params` was needed. Cost: the
  replay is tested on two quadrotors of public logs, not on an 8-rotor one.
- **R-52, the search was not made** (Task 8, by C-7). `spike/logs/candidates/` did not exist
  when the task started; the search is Daniel's, and none was made here. No log was looked for
  or fetched, and the spec's fallback (Step 4) was taken. Cost: the real-flight case below is the
  fallback's, a grade C model, and stays so until a log at grade B or better is found.
- **R-53, a Gazebo export refuses an inertia that is not a rigid body's** (Task 8: the defect the
  first flight of a real vehicle's export showed). Gazebo loads a link only when each principal
  moment of its inertia is at most the sum of the other two. `34d336ff`'s export wrote the base
  link at iyy 1.649 over ixx + izz 0.669 kg·m² (exit 0); Gazebo refused the link ("invalid
  inertia"), the model came up without its sensors and PX4 never got ready to arm
  (`public-34d336ff-gz`, exit 4). `export --to gazebo` now exits 2 naming the moments, checked
  on the base link's values as written (commit "Export: Gazebo refuses an inertia that is not a
  rigid body's"; `test_an_inertia_gazebo_cannot_load_is_refused`, which fails without it). No
  inertia is assumed or adjusted in its place, and `physical()` is not changed: the moments are
  the fit's (its roll and pitch effectiveness 2.56 apart on a square frame, both weak instruments)
  and no nominal torque per thrust under about 0.5 m makes them a rigid body's. The SIH exporter
  is not changed (SIH takes any three moments). Cost: a model whose roll, pitch and yaw do not
  make a rigid body cannot be flown on Gazebo at all, where before it was written and failed in
  the simulator with exit 4 and a line in `px4.log`.
- **R-54, the real-flight case rests on a grade C model of one vehicle** (Task 8, by the spec's
  Real flights item 3). `34d336ff` fitted with `--holdout-every 4` grades C on thrust, the lag
  and the three effectivenesses; on its hold-out its thrust grades A (+0.3 %) and no rotational
  axis grades (yaw 0.435, roll and pitch over 1). Its export cannot be loaded by Gazebo (R-53),
  so no real flight was replayed on a model of its own vehicle and there is no comparison of
  one. The public logs' SIH replays (R-51) say nothing about those vehicles' models. Cost: the
  method is proven in closed loop on simulated vehicles only (SIH and Gazebo, R-40 to R-50).
- **R-55, nothing moves on these flights** (Task 8). No threshold of `compare` (`AGREE`,
  `QUIET`, `RATE_LOWPASS_HZ`, the feed-forward and vertical constants) and no grade limit or
  Gazebo bound is changed: the public logs' replays are of other vehicles on SIH's quadrotor
  (no floor and no changed vehicle to put a threshold between), and the octorotor's chain gave no
  comparison. Cost: none on the method; the thresholds rest on R-40 and R-49 as they did.

### The tests (Tasks 0 to 3, 5, 6 and 9)

None needs a simulator or a kept log.

- **Task 0**: `test_six_figures` (`text6` never prints −0, raises on NaN); in `test_compare.py`
  `test_the_filters_did_not_change` (every pooled `normalised` of the default synthetic pair to
  1e-12 of the values before the move), `test_a_slow_rate_topic_is_noted`,
  `test_the_simulated_rate_filter_ends_at_what_was_flown` (R-36: a jump of 1 rad/s at the
  span's end moves its last 0.1 s by under 0.001) and
  `test_a_segment_never_flown_with_later_ones_placed` (the last two pass on plan 2's code too:
  they pin its behaviour); in `test_export.py` `test_a_reused_folder_keeps_no_stale_file`, a
  stale file in a folder the user also used, a version 1 manifest, a manifest that names a path
  outside its folder (not obeyed) and `test_an_exporter_that_cannot_load_is_an_export_error`;
  in `test_cli.py` `test_an_exporter_that_cannot_load_exits_2`.
- **Task 1**, `test_replay.py`: `test_the_yaw_rate_is_the_logs_feed_forward` (0.3 rad/s is
  17.1887°/s, 0 elsewhere and without the field), `test_a_low_flight_is_replayable` (a hover at
  2 m has segments between 1 and 3 m and the note; at 0.8 m, "below 1 m"),
  `test_a_version_1_plan_reads`, `test_plan_file_round_trip` (key order, LF); the gate's
  contract test extended (both versions through `replay_lib.load_plan`, five values from
  `setpoint`); the CLI's lowest-height column.
- **Task 3**, `test_compare.py`: `test_a_replayed_feed_forward_is_compared` (nothing left out,
  yaw 0.034 and yaw rate 0.197, `replayed` true), `test_a_feed_forward_not_flown_is_left_out`
  (38 % of the segment's samples, the note naming the missing feed-forward),
  `test_a_version_1_plan_compares_as_before`, `test_low_segments_are_not_in_the_thrust_fit`
  (+5 % read within 4 to 6 beside a +20 % segment at 2 m left out, +9.6 % with it in; both low:
  null and "not judged"), `test_hover_thrust_reads_the_ratio` (0.50 against 0.45: +11.1 %),
  `test_hover_thrust_takes_only_the_valid_samples_in_the_air`,
  `test_the_thrust_fit_holds_the_real_vehicles_drag` (C-5: ε 0.4 read within 0.015 with the
  real vehicle swinging ±1.5 m/s, 0.355 without the term); in `test_replay.py`
  `test_a_plan_with_an_unusable_rate_or_height_is_refused` (eight values); in `test_cli.py`
  `test_compare_with_every_segment_low_judges_no_thrust_and_exits_0` and
  `test_compare_reads_the_hover_thrust`.
- **Task 2**, `tests/test_sitl_gate_scripts.py` (no Docker): `test_attitude_target` (yaw 90°
  gives q (0.707107, 0, 0, 0.707107); roll 10°, pitch −5°, yaw 30° against SciPy's ZYX
  rotation; 57.2958°/s gives a body yaw rate of 1.0), `test_offboard_command` (176, 1, 6), and
  `test_fly_py_parses` extended: no replay function names `drone.offboard`.
- **Task 5**: `test_replay_lib_reads_an_exports_target` and
  `test_run_sitl_refuses_the_wrong_simulator` (an SIH plan under `SIM=gz` and a Gazebo export
  under `SIM=sih` exit 2 before a stub `docker`, which fails, is called; skipped without `sh`).
- **Task 6**, `test_export_gazebo.py`: `test_x500_truth_exports_the_x500` (the x500's
  `motorConstant`, `momentConstant`, base mass and inertia and `rotorDragCoefficient` to 1e-3),
  `test_the_frame_is_converted_once` (the x500's own layout), `test_small_and_odd_vehicles` (a
  0.25 kg quad, a hexarotor, no mass: the SDF parses, every mass and inertia positive, base plus
  rotors the model's mass and inertia), `test_the_rotor_mass_rule`,
  `test_the_parameters_are_a_gate_parameter_file`,
  `test_more_rotors_than_gazebos_outputs_are_refused`, `test_a_linear_vehicle_gets_a_curve_near_1`,
  `test_what_gazebo_cannot_hold_is_said`, `test_the_files_are_named_for_the_vehicle` (the
  manifest lists the four files), `test_the_template_brings_the_x500s_sensors`,
  `test_the_registry_loads_this_exporter`; in `test_replay.py`
  `test_replay_plan_to_gazebo_writes_an_octorotor_in_the_logs_order`.
- **Task 9**: in `tests/app/test_worker.py` `test_cli_command_with_a_model`,
  `test_the_cache_follows_the_model_file` and `test_a_worker_passes_the_model_file_on`; in
  `tests/app/test_main_window_model.py` (marker `gui`, skipped where Spectra cannot be loaded,
  as on this machine; run once with Spectra's loader stubbed, all six passed)
  `test_choosing_a_model_analyses_again`, `test_the_model_file_is_remembered`,
  `test_no_model_file_clears_it`, `test_the_model_dialog_sets_the_file`,
  `test_a_refused_model_file_is_said` and `test_validation_findings_show_with_the_others`.

### The tests (Task 4)

`tests/engine/test_sitl_logs.py` (marker `sitllog`), moved onto this plan's runs: the plan is
written in a temporary folder from `stock-1` as the runs flew it (above 1 m: Task 1's patch of
`REPLAY_MIN_HEIGHT_M` to 3 m retired), the comparisons made there from the kept logs.

- `test_the_same_vehicle_is_the_floor[replay-smoke, replay-same-1, replay-same-2]`: every
  segment flown in full (127.2 s compared), the feed-forward replayed, nothing left out of yaw,
  segments 0 and 9 out of the thrust fit; every signal agrees under its bound (roll 0.085, pitch
  0.033, yaw 0.059, roll rate 0.28, pitch rate 0.17, yaw rate 0.145: each a tenth or more over
  the largest measured); thrust 0 to +0.5 % (+0.39 the largest, `replay-export-stock`).
- `test_a_changed_vehicle_is_caught`: `replay-inertia` differs on roll rate, pitch rate, yaw
  and yaw rate at 0.48, 0.63, 0.41 and 0.70 or more (a tenth or more under 0.538, 0.703, 0.461,
  0.780) and at least twice the floor's largest; its pitch agrees; thrust 0 to +0.5 %.
  `replay-changed` and `replay-export-changed` flown in full, thrust +39.7 to +48.5 and +39.2 to
  +48.0 % (a tenth of 44.13 and 43.59 either side), drag 0.9 to 1.3, roll rate, pitch rate and
  yaw rate "differ".
- `test_the_exported_fit_flies_like_the_vehicle`: `replay-export-stock` agrees on all six
  signals, within 0.03 of the floor's range, thrust in the floor's band.
- `test_a_replay_flown_before_still_compares` (the plan's Review Focus 1): plan 2's
  `replay-v1/replay-same-1` with `plans-v1/stock-1` gives yaw and yaw rate "not compared" with
  "22 % of the samples left out" and no "does not hold" (a version 1 plan carries no yaw rate),
  `replayed` false, 121.6 s compared, roll, pitch and their rates plan 2's 0.1324, 0.0524,
  0.2495 and 0.1930 to 0.001 and yaw's RMS difference 0.2985°.

### The tests (Task 7)

`tests/engine/test_sitl_logs.py` (marker `sitllog`; the plans are written in a temporary folder
from `gz-stock-1` and `gz-truth-gate`, the comparisons and fits made there from the kept logs):

- `test_gazebo_same_vehicle[gz-replay-same, gz-replay-truth-same]`: every segment flown in full
  (120.2 and 122.0 s compared), the feed-forward replayed, nothing left out of yaw, segments 0 and
  9 out of the thrust fit; every signal agrees under its bound, a tenth or more over the run's own
  value (`gz-replay-same`: roll 0.07, pitch 0.04, yaw 0.013, roll rate 0.19, pitch rate 0.13, yaw
  rate 0.052; `gz-replay-truth-same`: 0.024, 0.024, 0.0075, 0.07, 0.065, 0.031); thrust −0.25 to
  0 % (−0.22 the largest).
- `test_gazebo_export_flies_like_the_x500`: `gz-replay-truth-export` flown in full, every signal
  agreeing under its bound (0.048, 0.028, 0.017, 0.09, 0.053, 0.079), thrust in the floor's band,
  its yaw rate at least twice its floor's (0.071 against 0.027); `gz-replay-export` agrees on
  every signal, segments 0 to 8 "cut short" and 9 flown (71.6 s compared), thrust −11.97 to −9.79 %
  (a tenth of −10.88 either side), each of its eight judged segments under 0.
- `test_gazebo_fit_is_near_the_sdf[gz-model-step-*, gz-export-model-*]`: `model --holdout-every
  5` of the truth run against the x500's SDF (thrust per kg, effectiveness on three axes, inertia,
  yaw damping), and of the export's flight against the export's SDF (no yaw damping there), within
  R-45's bounds (R-48).
- `test_gazebo_fit_lag_and_curve`: the truth run's lag determined and between 12.5 and 25 ms
  (23.15), `a` within 0.03 of 1 on both runs, and no yaw damping found on the export's flight.
- `test_gazebo_fit_holds_its_holdout` (R-45's hold-out bounds, R-48): the truth run's fit,
  validated on its own hold-out, thrust bias within 1 % graded A (+0.16 %), yaw graded A (0.039).
- `test_gazebo_drag_gives_mcoef_at_the_flights_density` (R-45's drag bound, R-48): `gz-drag`'s
  `mcoef` at the density PX4 logged (0.628 kg/m³) within 5 % of 0.12023 (0.11686, −2.8 %).

`tests/test_sitl_gate_scripts.py::test_fly_py_model_pattern_step` (fly.py loaded with MAVSDK
stubbed): `--step` reaches the model pattern, 0.15 by default, refused outside (0, 0.5].
`tests/engine/test_export_gazebo.py::test_the_esc_check_is_off_for_a_motor_that_idles_at_zero`
(R-47).

### The tests (Task 8)

- `tests/engine/test_replay.py::test_the_public_logs_plans` (marker `reallog`; skipped where the
  public logs are absent): per log and target the exit code and segment count of `replay-plan`
  as recorded above, with what a refusal names: `--to sih` 1, 20, 3 and 1 segments for
  `0e913883`, `47d788e6`, `bf15f2d3` and `fe53b4ce`; exit 2 for the three 8-rotor logs ("nothing
  to replay" for `5bb11f24`, "the log has 8 rotors" for `e8a25ffb` and `34d336ff`); `--to
  gazebo` exit 2 for `5bb11f24`, 1 segment for `e8a25ffb`, 20 for `34d336ff`.
- `tests/engine/test_export_gazebo.py::test_an_inertia_gazebo_cannot_load_is_refused` (R-53):
  a model with iyy over ixx + izz exits with the moments named; iyy twice ixx, within the sum,
  exports.

### The full suite

At the third plan's close (Task 10, 2026-11-27, with the kept logs in `spike/logs` and
`spike/sitl-logs`, so the `sitllog` and `reallog` tests ran): 1525 passed, 107 skipped (the
`gui` tests among them: Spectra cannot be loaded on this machine), 1 failed, in 28 minutes. The one failure is `test_stock_1_gives_the_thrust_and_grades_the_rest`,
which fails the same on plan 2's code on this machine (the bootstrap's edge, in "Not done, and
open").

2026-11-27, before the merge, on the machine the earlier plans were built on (a Ryzen 9
9950X3D), with the third plan's runs copied into its `spike/sitl-logs` (561 files, each of the
size it has on the 12900): 1636 passed, 3 skipped, none failed, in 14 minutes, one process with
two BLAS threads. The `gui` tests run there, and `test_stock_1_gives_the_thrust_and_grades_the_rest`
passes (the processor, in "Not done, and open"). So every test passes on one of the two
machines, and all of them on this one.

## Not done, and open

What the three plans leave, as of the third plan's close (2026-11-27). The third plan closed
what is listed first, taken off the lists below; the rest is open, grouped by where it bites,
each item with what the third plan learned about it. C-8 names the items the third plan left
open on purpose.

### Closed by the third plan

- **The yaw feed-forward in the replay** (R-34's option A): sent as `SET_ATTITUDE_TARGET`
  through `mavlink_direct` (C-4); yaw and yaw rate are compared on `stock-1` and judge the yaw
  axis (R-40).
- **A changed inertia caught by the roll and pitch rates only, its doubled yaw inertia "not
  judged at all on this flight: yaw is not compared"** (the second part's item): `replay-inertia`
  differs on yaw (0.461) and yaw rate (0.780) as well, and the changed vehicle, with 25 % less
  yaw effectiveness, on yaw rate (0.421); its yaw angle agrees (0.196): on yaw, as on roll and
  pitch, the rate separates and the angle the loop holds does not (R-40).
- **The real vehicle's own vertical drag, "the first thing to probe"** for the same vehicle's
  +0.3 to +0.7 % and one of the "candidates not checked" for the +40 % vehicle's over-read:
  probed and kept (C-5, R-42). The same vehicle reads +0.17 to +0.20 %; the over-read is
  smaller and stays open (below).
- **Hover thrust compared directly**: reported beside the thrust since Task 3 (C-6); it does not
  cross-check the thrust (below).
- **The Gazebo target** (build order 7 and 8): `SIM=gz` runs headless at real time (R-43), the
  x500 truth run and its acceptance (R-44, R-45, R-48), the exporter, and its closed-loop runs
  (R-46 to R-50).
- **Most public logs cannot get a plan** (the final review; R-26's cost). With C-1's 1 m and
  C-2's Gazebo plans (Task 8's table):

  | log | rotors | in the air | highest | above 3 m | `replay-plan --to sih`, plan 2 (3 m) | the third plan (1 m) |
  |---|---|---|---|---|---|---|
  | `47d788e6` | 4 | 1276.4 s | 9.9 m | 99 % | 20 segments, 294.6 s | 20 segments, 298.7 s |
  | `0e913883` | 4 | 26.2 s | 6.9 m | 58 % | 1 segment, 15.0 s | 1 segment, 15.0 s (lowest 2.4 m) |
  | `bf15f2d3` | 4 | 59.1 s | 2.5 m | 0 % | exit 2, nothing to replay | 3 segments, 30.9 s |
  | `fe53b4ce` | 4 | 25.3 s | 3.4 m | 11 % | exit 2, nothing to replay | 1 segment, 12.2 s |
  | `5bb11f24` | 8 | 22.2 s | 0.7 m | 0 % | exit 2, nothing to replay | exit 2 on both targets: nothing above 1 m |
  | `e8a25ffb` | 8 | 36.3 s | 3.1 m | 1 % | exit 2, nothing to replay | `--to sih` exit 2 (8 rotors); `--to gazebo` 1 segment, 7.7 s |
  | `34d336ff` | 8 | 884.7 s | 5.4 m | 95 % | exit 2: "SIH needs one rotor in each quadrant (four rotors): the log has 8 rotors" | `--to sih` the same; `--to gazebo` 20 segments, 300.0 s |

  The four quadrotor logs were replayed on SIH (R-51); of the 8-rotor ones none was flown
  (below).
- **The plan and comparison files' format change**: `plan.json` version 2 states its
  `sample_hz` and `engine_version` and keeps the controller's notes; `comparison.json` version 2
  carries `engine_version` and the plan's notes (Tasks 1 and 3).
- **`run_sitl.sh` checks the plan's target, not the export's**: it checks both, and a mismatch
  with `SIM` exits 2 naming both (Task 5).
- **Private helpers across modules** and the six-figure formatter written five times (Task 0:
  `filters`, `formatting`, the helpers public).
- **A rate topic at 10 Hz or less left unfiltered with no note**: "at N Hz: not low-passed"
  (Task 0).
- **The smaller items of plan 2's task reviews**: stale files in a reused `--out` folder and a
  manifest that lists no files (the manifest lists them, and the next export removes what it
  does not write again); an exporter that fails to load (exit 2); a telemetry rate that cannot
  be set (it fails the flight, Task 2); R-36's unit test; a segment never flown with later ones
  placed (tested). Task 0's, but for the telemetry rate.
- **The public logs' replay and the app's "Model file..."** (build order 9 and 10): done (R-51;
  Task 9). The search for public logs is not (below).

### Open: the fit and validation

- **"Not excited" relative to the log's noise** (C-8). The spec's rule is "below its noise"; as
  built it is an absolute 0.05 rad/s. A per-log, per-axis estimate of the rate's noise in the
  band would let a weakly moved axis (R-13) say "not excited" without making a quiet axis
  ungraded.
- **The drag's excitation as built** (R-18) is the drag job's absolute 3 m/s on the air speed's
  95th percentile, not the size of the drag signal against the accelerometer's noise; a windy
  hover reaches it on the wind alone (the synthetic drag flight at 0.3 m/s in a 3.6 m/s wind is
  flown, and grades A).
- **The bootstrap's edge on the delay** (R-10; C-8). At `--holdout-every 4` on `model-stock` the
  delay's resamples reach the search's edge and the lag is not determined, where the point
  estimate is right; the model milestone's bootstrap (`fit._bootstrap`) is where to look. The
  third plan met it three times more. On Gazebo the model pattern's fit determines the lag on
  one flight of three: `gz-model-step` gives 23.15 ms (A), `gz-model-2` (point 17.6 ms, all
  delay; "the interval is 1824 % of the value wide") and `gz-export-model` (point 28.1 ms, on
  an export whose motors have the model's one lag) do not, while the steps or the doublets of
  each run alone give 23 to 28 ms (R-46, `probe.py`); the Gazebo export rests on the one flight
  that gave it. On the machine the third plan was built on (an i9-12900K; numpy 2.5.5, scipy
  1.18.1) `test_stock_1_gives_the_thrust_and_grades_the_rest` fails, on plan 2's code as on this
  plan's: `stock-1`'s fit grades thrust C, the lag none, and the effectiveness and damping C,
  where the test pins C, B, A, A, B, A, A, B, with the note "the bootstrap search's edge cut
  short tau_d". The bootstrap is seeded, so it is not chance. 2026-11-27, checked on the machine
  the grades were pinned on (a Ryzen 9 9950X3D): the test passes there at `81f347b` with the
  same Python 3.12.10, numpy 2.5.5 and scipy 1.18.1 (OpenBLAS 0.3.34), so it is not the
  libraries' versions either. What differs is the processor. OpenBLAS picks its kernels by
  processor (SkylakeX's on the Ryzen, Haswell's on the 12900K, which has no AVX-512; each read
  with `OPENBLAS_VERBOSE=2`), so the likely cause is rounding that differs between kernels and
  moves a resample across the search's edge. Not
  confirmed: forcing another kernel on the Ryzen (`OPENBLAS_CORETYPE`) crashes in OpenBLAS. As
  it stands, `stock-1`'s grades depend on the machine that fits it. And `34d336ff`'s lag prints an interval,
  35.851 to 35.942 ms, that does not hold its value, 35.792 ms (Task 8): found, not looked into.
  **Closed 2026-11-27** (pre-release fixes for `0.1.0`, `docs/plans/2026-11-27-prerelease-model-fit-fixes.md`):
  probing the five logs found three bugs in `engine/analyzers/model/fit.py`.
  (1) In `_bootstrap`, setting `wanted = 3.0 * step` when `low | high` held and checking
  `ratio < 3` with `ratio = wanted / step` broke early whenever IEEE 754 rounded `(3.0 * x) / x`
  to `2.9999999999999996 < 3.0`, which differed across OpenBLAS kernels and stopped
  `model-stock --holdout-every 4` and `stock-1` (on the 12900K) on pass 1 while `high > 0.05`.
  (2) In `_outer_fit`, bounds-by-clipping inside `cost` collapsed Nelder-Mead's simplex onto
  the flat `tau_m = 0` or `c = 0` plane (`gz-model-2` stalled at `tau_d = 17.6 ms, tau_m = 0`,
  cost `7.09488`, missing `tau_d = 6.8 ms, tau_m = 16.9 ms`, cost `7.031`).
  (3) At `tau_m = 0` (`34d336ff`), fitting a parabola to `[0, 0.2, 0.4] ms` inside the flat
  `exp(-dt / tau_m)` dead zone placed a spurious interior vertex near `0.1 ms` for every
  resample. Fixing all three (native `bounds=` + constant-lag diagonal boundary-escape polish
  and `_NO_LAG` zero canonicalization in `_outer_fit`; exact `can_grow` check, `_STENCIL_PASSES
  = 5`, discrete-lag step floor near `tau_m = 0`, and lower-boundary monotone clamp in
  `_bootstrap`): `stock-1` grades `C, B, A, A, B, A, A, B` with zero dependence on `(3*x)/x`;
  `model-stock --holdout-every 4` determines `lag_total = 50.15 ms (48.2 to 51.9 ms)` C with no
  edge caveat; `gz-model-2` jumps to grade A across thrust, `a`, `lag_total = 23.72 ms`,
  `eff_x = 366.4` (+2.4 %), `eff_y = 368.7` (+3.0 %), `eff_z = 3.082` (−0.9 %), `damp_z = 0.417`;
  `gz-export-model` determines `lag_total = 28.06 ms (26.0 to 29.9 ms)` grade A with no edge
  caveat; and on `34d336ff` every coefficient holds its own value inside its interval
  (`tau_m = 0.0` at bound, `lag_total = 39.49 ms`, interval `39.49 to 39.54 ms`). Slow
  calibration (`SPECTRA_FLIGHT_SLOW=1`): quadratic surrogate matches exact Nelder-Mead on every
  resample (PASS); 20-seed Monte Carlo has 12 of 13 keys at 15 to 20 of 20 inside (`eff_z`
  14 of 20 with `se/sd = 0.78`, `bias/sd = 0.02`, one draw on the 90 % binomial edge).
- **One grade table for every axis and regime** (C-8). The changed model still grades C in eight
  regime sets (roll in "other" and one hover, yaw in hover and one "other"), and `stock-1`'s
  roll over all windows sits on the C limit at 0.2998: the scale reads an error's size, not how
  far it is from that axis's and regime's floor, which differs by a factor 4 between yaw and
  roll and between regimes. Per regime roll's floor and ceiling overlap. Whether the scale holds
  on a quieter gyro the third plan did not answer: on Gazebo the truth run's hold-out grades
  roll and pitch none for another reason (their damping, next item), and the public octorotor's
  hold-out grades no axis of rotation.
- **Roll and pitch damping fitted negative on Gazebo** (Tasks 5 and 7). `gz.model.yaml` and
  `gz-step.model.yaml` leave roll and pitch damping not determined (negative) where the x500 has
  none, and `validate` takes it as 0 and grades their hold-out none even with the lag in the
  model (`gz-step.model.yaml`: roll 1.37, "not excited", pitch 0.50). The whole flight's fit
  puts roll and pitch effectiveness high where it has no lag (+6.2 and +14.0 % on `gz-model-2`,
  +9.4 and +9.5 % on `gz-export-model` against the export's) against +2.6 and +3.1 % from
  `analyze`'s 240 s of `gz-model-2`: a negative damping and a higher effectiveness trade against
  each other. What in the whole flight pulls them (the vertical steps' swings, the motor's two
  time constants, which one lag cannot hold) was not looked into; R-45's 15 % on roll and pitch
  is wide because of it. (2026-12-14: most of it was the missing speed stability, the rotors' drag
  above the centre of mass. With it in the fit `gz-model-step` gives 0.02 and −0.33 1/s instead of
  −0.65 and −0.90; pitch is still negative. The model record's "Speed stability".)
- **PX4's air density is wrong on Gazebo**: the barometer's 288.15 K is logged as degrees
  Celsius, so `vehicle_air_data.rho` is 0.628 kg/m³ and the drag fit's `mcoef`, referred to sea
  level through it, reads 1.40 times the drag (`gz-drag`: 0.1633 against 0.1169 at the flight's
  density). A Gazebo-fitted `mcoef` exported back to Gazebo would carry that factor.
- **The tripled-gain flight's floor**: 0.15 and 0.18 on roll and pitch with noise-free rates,
  against 0.02 to 0.06 on the stock-gain flights, so more than half of its logged 0.26 is a
  model miss, not noise. What the model misses there was not looked into (its oscillation near
  the fit's band, brief motor saturation, are guesses).
- **Drag validation on SIH** (C-8): no model run has drag; the drag runs (`drag-kdv015`,
  `drag-kdv030`) were not fitted into a model and validated. The drag's grade table is the
  spec's starting values.
- **The thrust's level 1 is not graded** and on SIH is 0.7 to 1.0 for the right model (the 20 Hz
  specific force's noise, the model record's R-9): the bias carries the thrust grade.

### Open: replay and compare

- **`AGREE` rests on two simulators' floors.** On SIH the same vehicle's roll rate is 0.250 at
  most, 0.05 under 0.3: the gyro's noise against `stock-1`'s small roll motion (0.19 rad/s RMS)
  through the 5 Hz low-pass; a quieter gyro or a livelier flight moves it. Gazebo's floors are
  under SIH's on every signal but one pitch (roll rate 0.169 and 0.063, R-49). The public logs'
  replays could say nothing on it: they fly other vehicles on SIH's quadrotor (R-55). Whether
  the 50 Hz hold of the replayed setpoint (half a sample, 10 ms, of delay) is part of the floor
  is a hypothesis, not measured. `AGREE` was measured through `filters.lowpass` and
  `zero_phase` (the model fit's, moved in Task 0 with their bodies unchanged): a change there
  moves it.
- **The two Gazebo floors differ 2.7 times on roll rate** (0.169 on `gz-stock-1`'s plan, 0.063
  on `gz-truth-gate`'s; `gz-replay-same`'s segment 6 alone 0.334): two flights, two thrust
  curves, two plans. Not looked into.
- **Per-segment verdicts overlap** (C-8). Per segment the same SIH vehicle's roll rate reaches
  0.587 (0.65 on plan 2's runs) and `replay-inertia`'s falls to 0.485, 4 of its 10 segments at
  or under the floor's highest; the changed vehicle's lowest yaw rate (0.169, `replay-changed`'s
  segment 3) equals the floor's highest to the third digit; on Gazebo the x500's roll rate
  reaches 0.334 in one segment ("differs"). Only the pooled verdict separates them; a
  per-segment verdict is reported but means little on its own.
- **A yaw error reads as roll** (R-41). The roll and pitch angles are ZYX Euler angles about
  each vehicle's own heading; `replay-inertia`'s 5° of yaw lag at 31° of pitch reads as 1.9 to
  2.8° of roll while its tilt is 0.43 to 0.47° off. Comparing the tilt (the body z axis) and the
  heading would put each error on its axis; it changes `compare`'s signals and every recorded
  number.
- **The thrust's over-read, not explained.** With C-5 (R-42) the +40 % SIH vehicle reads
  +44.1 % (every segment over 40: +41.7 to +47.3) with a fitted drag of 1.09 against SIH's 1.0,
  and its export (+39.1 %) +43.6 % (+40.6 to +47.0): 4.1 and 4.5 points over, 10 and 12 % of
  the truth. These runs read 0.3 and 3.5 points higher than plan 2's without the term, for
  reasons not known (the 1 m plan's other segment bounds, the yaw now followed in the turns, the
  flights' spread). The ratio ε/μ stays near the truth's 0.4 (0.403 on `replay-changed`, 0.420
  on `replay-export-changed` against 0.391): ε and μ come out high together and the steady speed
  difference is right. On Gazebo, with no vertical drag on either side, the export with 9.8 %
  less thrust reads −10.9 % (11 % over in size, `gz-replay-export`): so the vertical drag is not
  the cause. Candidates not checked: the changed SIH vehicle's slower motor (`SIH_T_TAU` 0.08
  against 0.05), the two vehicles' tilt differing in the climb; the third the second part
  named, the real vehicle's own drag, was checked and kept (C-5).
- **The vertical measure's start.** `thrust_pct` moved by 11 to 13 % of its value between a
  start of 0 and 0.5 s on plan 2's two +40 % runs (`replay-changed` +40.3 and +46.2 % then);
  0.5 s is kept, not chosen, and was not measured again on the third plan's runs (R-40). The
  fitted drag is weakly determined where the two vehicles are alike (0.40 to 0.50 1/s for SIH's
  1.0 on the third plan's runs; 0.044 and 0.42 on Gazebo's two same-vehicle replays, where
  there is none). The vertical entry needs `MIN_COMPARED_S` past `SKIP_S`.
- **PX4's hover thrust estimate does not cross-check the thrust** (C-6). On SIH it reads the
  +40 % vehicle and its export as +61.46 and +59.38 %: the estimate reads that vehicle 11 to
  13 % under its motors (0.305 over the flight, 0.313 hovering in Hold, the motors 0.351; the
  stock vehicle 0.488 against 0.513), and `THR_MDL_FAC` is 0 in every log there, so a reading
  through `THR_MDL_FAC` does not explain it. On Gazebo it reads −4.78 % where the fit reads
  −10.88 and the curves differ by 9.8 % (`gz-replay-export`). Why the estimator reads so (SIH's
  slower motor, its gating in the replay's climbs) was not looked into.
- **`QUIET` is absolute** (1°, 0.05 rad/s; C-8); the spec says "the real signal's RMS under its
  noise". On Gazebo the x500 holds its hover so tightly that segments 0, 1 and 9 are under it
  on every signal (0.3° and 0.015 rad/s RMS), and `47d788e6`'s calm hover leaves roll, pitch and
  the three rates "not compared" on SIH.
- **`--max-s` ranks by summed setpoint variance with yaw unwrapped** (C-8), so turns dominate
  the choice. Since the feed-forward is replayed the turns are compared, not left out; what
  stays is that a long flight's plan leans to its turns.
- **A span under about 2 s reads "not found", not "cut short"** (C-8).
- **The synthetic pair at large thrust errors** (C-8). It reads +40 % as +30.7 % (+33 % with no
  drag) and +20 % as +16.4: its Offboard thrust is not 1 + ε times the real one's there, and
  11 % of its motor samples sit at 1. Not looked into; the synthetic tests stay at +5 %.

### Open: export and Gazebo

- **The export's reach.** The SIH exporter is checked on two vehicles that SIH's own model
  produced (thrust within 0.6 %, inertia within 2.6 %); `SIH_KDV` carries `mu_z`'s 6 to 13 %
  low, the lag is the fit's; per-axis damping, speed-squared drag, the thrust curve beyond
  `THR_MDL_FAC`, the voltage effect and the delay as a delay are dropped (the manifest says so).
  A vehicle with a thrust curve that is not linear has been exported and flown on Gazebo (the
  x500 on `u²`, `a` 0.983: R-50); on SIH none with a real curve or real drag has. An export with
  a nominal mass has been written (`34d336ff`, to Gazebo) and never flown (R-53).
- **A model-pattern fit has no `mcoef`, so its Gazebo export has no rotor drag**: no yaw damping
  (the x500's 0.342 1/s) and no horizontal drag. The round trip's yaw rate is 2.6 times its floor
  (0.071 against 0.027, every segment above), the likeliest cause, not tested. Fitting the drag
  pattern into the same model file would bring `mcoef` at PX4's wrong air density on Gazebo, 1.40
  times the drag (above).
- **The x500's own curve cannot be exported**: the exporter takes Gazebo's `r₀` as 0, so an
  export flies `u²` whatever the vehicle flew; a replay of a flight on `(0.15 + 0.85·u)²` reads
  the curves' difference (−10.9 % for −9.8 %, `gz-replay-export`, cut short in nine segments of
  ten).
- **The model pattern's height loop sets the steps' depth, and they reach the ground**
  (`gz-model-step` twice, `gz-export-model` once, at about 3 m/s, each after the deepest down
  step of a round). Each step is taken from the loop's current trim, and its integrator runs on
  while the output is clipped at 0.95 (no anti-wind-up): the trim at the steps swung from 0.57
  to 0.79, so with `--step 0.2` eight of ten up steps were clipped at 0.95 and the down steps
  went 29 to 40 % under the hover command (21 to 30 % at 15 % on `gz-model-2`), and the vehicle
  swung from 0.6 to 22.7 m. `fly.py`'s "trim thrust" line at a round's start is the integrator
  just then, not the trim that round's steps were taken from. `fly.py` is not changed.
- **A model whose inertia is no rigid body's cannot fly on Gazebo** (R-53): the export refuses
  it, and nothing is assumed in its place. The refusal names the fit's roll and pitch as the
  cause, as on `34d336ff`; near the bound the rotors' share of the inertia could tip it instead
  (the review's note), and it is tested in the engine, not through the CLI's exit 2.
- **Not flown**: `gz-replay-sih-plan` (optional in Task 7); a real vehicle on a Gazebo export
  (R-53, R-54).

### Open: real flights

- **No real flight has been replayed on a model of its own vehicle** (R-54). The search for a
  public log that fits at grade B or better on thrust and all three axes (the spec's Real
  flights item 1, Daniel's: C-7) was not made (R-52). The fallback, `34d336ff` at grade C, holds
  its thrust on its hold-out (A, +0.3 %) and none of its rotation (yaw 0.435, roll and pitch over
  1), and its export cannot be loaded by Gazebo (R-53). The method is proven in closed loop on
  simulated vehicles only (SIH and Gazebo, R-40 to R-50). `e8a25ffb`'s Gazebo plan (1 segment of
  7.7 s) waits for a model of its vehicle, which its log cannot give ("not applicable" in the
  model record), and the replay is tested on two quadrotors of public logs, not on an 8-rotor one
  (R-51).
- **`MC_BAT_SCALE_EN` on a real flight.** The replay writes it 0 (the simulators have no sag).
  All seven public logs flew with it at 0, so the question did not arise there; a log flown
  with it on has not been replayed. `47d788e6`'s thrust reads within 1 % at its start and rises
  with the flight's time to +1.99 % at 1230.7 s while its battery falls from 23.2 to 19.3 V: the
  real vehicle's thrust per command falling with its voltage, against SIH's, which has no
  battery, would read so; not tested.

### Smaller, from the third plan's task reviews

- `replay-plan` prints the count of segments under the fit's height twice (under the segments
  and in the notes).
- `compare`: hover thrust takes every in-air sample of a log with no `valid` flag;
  `vertical.left_out` lists only the segments that gave a vertical span; the note "the simulated
  log does not hold the plan's yaw feed-forward" is on the signals with samples left out only.
- `fly.py`: PX4's system and component ids are fixed at 1 and 1; the acknowledgement is matched
  on the command's id only; MAVSDK prints "Received ack for not-existing command: 176" on each
  segment.
- The Gazebo exporter: on a layout that is not symmetric the rotors' mass moves the centre of
  gravity by r·Σ(x, y)/m; `replay-plan --to gazebo` writes a `CA_ROTOR_COUNT` over 8 where the
  export refuses one; the comments in `gazebo.py` and its test cite R-44 and R-46 for the ESC
  check, which is R-47.
- The app: a refused model file shows the window's generic failure status beside the CLI's
  message; `window_model.py` mirrors `window_vehicle.py`'s set and choose code (one helper if a
  third file appears).
- The `sitllog` tests: `test_a_changed_vehicle_is_caught` does not assert `replay-inertia`'s
  roll (it differs, R-41); `replay-changed`'s thrust band ends at 48.5 where a tenth over 44.13
  is 48.54; the Gazebo floors' thrust band (−0.25 to 0 %) is one-sided;
  `test_fly_py_model_pattern_step` does not test `--step`'s way into the pattern, and `--step`
  is range-checked for every pattern though only the model pattern uses it.
- `test_public_logs_run_in_the_time_budget` can fail on a loaded machine (a timing test; it
  passes alone).

### The kept files

All under `spike/sitl-logs/` (git-ignored, R-29). The model files: plan 1's `stock.model.yaml`
(every 5th block, with its lag; the one the SIH tables and exports rest on), `changed.model.yaml`
(every 4th) and `stock-every4.model.yaml` (the plan's command, no lag; not for export),
regenerated after plan 1's final review (with `fitted`); the third plan's `gz.model.yaml`
(`gz-model-2`, no lag), `gz-step.model.yaml` (`gz-model-step`, the one exported, into
`exports/gz-step-2`), `gz-both.model.yaml` (both runs), `gz-export.model.yaml` (the export's
own flight) and `public-34d336ff.model.yaml`. The per-log validation files are in
`validation/` (and `pool.json`, the stock model on `stock-1` and `stock-2`), and
`stock.model.validation.json`, `changed.model.validation.json` and
`public-34d336ff.model.validation.json` beside their models (the changed one with
`sih-changed.yaml`, which scores the same as `sih-stock.yaml` here, R-15). The plans are in
`plans/` (plan 2's in `plans-v1/`), the exports in `exports/`, each comparison in its run's
folder (`RUN.comparison.json`; plan 2's runs in `replay-v1/`), and the drivers with their
outputs in `replay/`, `replay-yaw/`, `gz-replay/`, `gz-lag-probe/` and `public-logs/`. The
README's three outputs are in `readme-outputs/`.
