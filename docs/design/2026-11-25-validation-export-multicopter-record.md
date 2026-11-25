# Validation and export, multicopter: record

2026-11-25. What was built for the hold-out validation half of the
[validation and export design](2026-11-25-validation-export-multicopter.md) (the plan:
[docs/plans/2026-11-25-validation-holdout.md](../plans/2026-11-25-validation-holdout.md); build
order steps 1 to 3), the numbers it gave on PX4 SIH, the grade limits and where those numbers
fall on them, and what moved on the way. Built in eight tasks on the branch `validation-holdout`, each reviewed.
The rulings taken while building are Claude's; those that change a reading of the design or the
plan are R-n below, each with its reason. Export, replay and compare are the next plan's
([docs/plans/2026-11-25-export-replay-compare.md](../plans/2026-11-25-export-replay-compare.md)).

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

## Not done, and open

- **"Not excited" relative to the log's noise.** The spec's rule is "below its noise"; as built
  it is an absolute 0.05 rad/s. A per-log, per-axis estimate of the rate's noise in the band
  would let a weakly moved axis (R-13) say "not excited" without making a quiet axis ungraded.
  The noise-relative excitation test for rotation is the next plans'.
- **The drag's excitation as built** (R-18) is the drag job's absolute 3 m/s on the air speed's
  95th percentile, not the size of the drag signal against the accelerometer's noise; a windy
  hover reaches it on the wind alone (the synthetic drag flight at 0.3 m/s in a 3.6 m/s wind is
  flown, and grades A).
- **The bootstrap's edge on the delay** (R-10): at `--holdout-every 4` on `model-stock` the
  delay's resamples reach the search's edge and the lag is not determined, where the point
  estimate is right. The model milestone's bootstrap (`fit._bootstrap`) is where to look.
- **One grade table for every axis and regime.** The changed model still grades C in eight
  regime sets (roll in "other" and one hover, yaw in hover and one "other"), and `stock-1`'s
  roll over all windows sits on the C limit at 0.2998: the scale reads an error's size, not how
  far it is from that axis's and regime's floor, which differs by a factor 4 between yaw and
  roll and between regimes. Per regime roll's floor and ceiling overlap. Whether the scale holds
  on a quieter gyro is for the public logs and Gazebo (the design's "Thresholds from one
  simulator" risk).
- **The tripled-gain flight's floor**: 0.15 and 0.18 on roll and pitch with noise-free rates,
  against 0.02 to 0.06 on the stock-gain flights, so more than half of its logged 0.26 is a
  model miss, not noise. What the model misses there was not looked into (its oscillation near
  the fit's band, brief motor saturation, are guesses).
- **Drag validation on SIH**: no model run has drag; the drag runs (`drag-kdv015`,
  `drag-kdv030`) were not fitted into a model and validated. The drag's grade table is the
  spec's starting values.
- **The thrust's level 1 is not graded** and on SIH is 0.7 to 1.0 for the right model (the 20 Hz
  specific force's noise, the model record's R-9): the bias carries the thrust grade.
- **The kept model files** for the next plan: `spike/sitl-logs/stock.model.yaml` (every 5th
  block, the one the tables rest on, with its lag), `changed.model.yaml` (every 4th), and
  `stock-every4.model.yaml` (the plan's command, no lag; not for export), regenerated after the
  final review (with `fitted`). The per-log validation files are in
  `spike/sitl-logs/validation/` (and `pool.json`, the stock model on `stock-1` and `stock-2`);
  `stock.model.validation.json` and `changed.model.validation.json` beside the models pool each
  model's own run and the five gate flights (the changed one with `sih-changed.yaml`, which
  scores the same as `sih-stock.yaml` here, R-15).
- **Wording left by the final review's re-check** (no grade or number is wrong; for the start of
  the next plan):
  - the drag finding's first sentence always says "on body x and y specific force … grade
    none", also for a drag that is "not excited" and for one scored on body x only
    (`analyzers/validation/__init__.py`);
  - a log that could not be matched to the model's flights (R-20) gets the drag note
    "in-sample: the drag job fits the whole log", which is assumed for it, not known;
  - `validate` prints "its drag left out of the pooled drag (in-sample)" for a fitted flight
    whose drag is "not excited" (it is left out because it was not excited);
  - the pooled drag does not carry a log's "body x only" note (the per-log entries do);
  - the comment in `results.py` listing a score's keys lacks `in_sample`.
