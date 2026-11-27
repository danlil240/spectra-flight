# Validation and export, multicopter: design

2026-11-25. The next step in the [main design's](design.md) order of work, after the
[vehicle model](2026-11-22-vehicle-model-multicopter.md): "Hold-out replay with error per axis
and regime. Export to PX4 SIH and Gazebo, and a closed-loop comparison of real and simulated
flights." Daniel made two decisions in the conversation, marked **(Daniel)** below. Every other
call is Claude's and says so where it is not already in the main design.

## Intent

The model file says what the vehicle is. This milestone answers the two questions that decide
whether anyone can use it:

1. **How well does it predict a flight it was not fitted on?** Measured, per axis and per kind
   of flying, before anything is exported.
2. **Does a simulator flying the exported model behave like the real vehicle?** Measured by
   flying the same setpoints in simulation with real PX4 in the loop, and comparing the two
   logs with this app's own analysis.

The first release needs both: a model with a number on how far it can be trusted, and two
public simulators it runs in.

## What was checked first

Read on 2026-11-25 from the repository, the logs in `spike/` and the public PX4 source at
`v1.15.4`.

- **The model file holds ratios unless measurements were given.** `thrust_per_kg`, `eff_x`,
  `eff_y`, `eff_z`, `damp_*`, `mu_z`, `tau_d`, `tau_m` are always there when identified;
  `thrust_max`, `mass`, `inertia_*` and `torque_to_thrust` only with a mass, trusted rotor
  positions and a measured κ or yaw inertia. SIH and Gazebo need kilograms, newtons and
  kg·m².
- **SIH's multicopter is the model's reduced form** (`sih.cpp`, lines 302 to 308): thrust
  `SIH_T_MAX·u` per motor, moments `SIH_L_ROLL·SIH_T_MAX`, `SIH_L_PITCH·SIH_T_MAX` and
  `SIH_Q_MAX` on fixed sign patterns of the four commands, a first-order lag `SIH_T_TAU`,
  drag `−SIH_KDV·v` on the inertial velocity, damping `−SIH_KDW·ω` with one constant for all
  three axes. Quadrotor only in v1.15.4; the rotor order and spin directions are fixed in the
  code. No transport delay, no thrust curve, no voltage effect.
- **Gazebo's motor model works on rotor speed.** The x500 model PX4 v1.15.4 pins
  (`PX4-gazebo-models` at `d754381a`): `x500_base` has mass 2.0 kg, inertia 0.02167, 0.02167,
  0.04 kg·m², rotors at (±0.174, ±0.174) m with 0.016 kg each; each rotor has a
  `MulticopterMotorModel` plugin with `motorConstant` 8.54858e-06 (thrust per (rad/s)²),
  `momentConstant` 0.016 m, `timeConstantUp` 0.0125 s, `timeConstantDown` 0.025 s,
  `maxRotVelocity` 1000 rad/s, `rotorDragCoefficient` 8.06428e-05. PX4 scales the motor command
  0 to 1 onto `SIM_GZ_EC_MIN` to `SIM_GZ_EC_MAX` (150 to 1000 rad/s in airframe 4001). So the
  x500's own thrust curve is `(0.15 + 0.85·u)²` of full thrust, which has thrust at zero
  command and so is not of the model's form; with `SIM_GZ_EC_MINn` at 0 it is `u²`, the model's
  curve at `a` = 1 exactly: the first vehicle in this project with a known curve that is not
  linear.
- **The pinned container already has Gazebo.** `px4io/px4-dev-simulation-jammy` installs
  `gz-garden`, and `run_sitl.sh` already fetches the `Tools/simulation/gz` submodule. Whether
  `gz_x500` runs headless in it on Docker Desktop was not tried (Docker was stopped).
- **Every log can be replayed at attitude level.** All seven public logs and the SIH runs
  carry `vehicle_attitude_setpoint` (20 to 125 Hz), whose `thrust_body` is the collective
  thrust an Offboard attitude setpoint also sets.
- **The public logs are four vehicles, and none of them fits well enough to export.** A quad
  with three short flights (`bf15f2d3`, `fe53b4ce`, `0e913883`; 34 to 174 s), an octorotor
  with two (`e8a25ffb`, `5bb11f24`; under 40 s), the 21-minute quad `47d788e6` (motors at
  10 Hz) and the 30-minute octorotor `34d336ff`. The model record's table: three are "not
  applicable", three give thrust at C and no rotational part, and only `34d336ff` gives
  effectiveness on all three axes, at C. SIH is the only vehicle with several good flights.
- **The gate is run by hand.** `examples/sitl-gate/github-workflow.yml` is a template for a
  vehicle repository; this repository has no CI. The `sitllog` tests read logs kept in
  `spike/sitl-logs`.
- **The fit already predicts what replay needs.** `fit._curves` gives measured and predicted
  angular acceleration and body-z specific force for one flight at given coefficients,
  filtered as the fit saw them; `fit.effective_command` is the delayed, lagged command.

## Goals

- **`spectra-flight validate`**: score a model file on flights or parts of flights it was not
  fitted on. Error per axis and per regime, over windows of one second, at two levels: the
  acceleration the model predicts from the motor commands, and the rate and vertical speed it
  reaches when integrated over the window.
- **A hold-out inside one flight**, because most vehicles have one log: the `model` command
  can leave spans out of the fit and record them, and `validate` scores those.
- **`analyze --model`**: the same scores as findings and plots for one log, in a new
  `validation` job, so the app shows predicted against measured on the timeline.
- **`spectra-flight export`**: turn a model file into a PX4 SIH parameter file or a Gazebo
  model for PX4, with a manifest that says where every exported number came from, what was
  assumed and what the target cannot represent.
- **Exporters as plug-ins**, so the private Sphera exporter is a separate package that reads
  the public model file.
- **Replay of any log in simulation (Daniel)**: `spectra-flight replay-plan` turns a log into
  attitude and thrust setpoint segments plus that log's controller parameters; a new `fly.py`
  pattern flies them in offboard mode.
- **`spectra-flight compare`**: a real log against its simulated replay. The difference in
  attitude and rate per segment, and the tuning measures of both side by side.
- **Proof**, recorded as the earlier milestones did:
  - synthetic flights with known coefficients;
  - SIH round trips where the truth is the parameter file;
  - the Gazebo x500, where the truth is its SDF;
  - the public quadrotor logs as the real-flight case, with no truth.

## Non-goals

- Fixed-wing, VTOL, tilted rotors: the model file is multicopter with flat rotors only.
- Sphera and MATLAB/Simulink exporters. The plug-in interface is in; Sphera is a private
  package later.
- Replaying rate-controlled stretches (Acro, offboard body rates): a rate replay has no
  attitude loop to keep the simulated vehicle upright. Those stretches are skipped with the
  reason. The SIH model pattern is re-flown by `fly.py` itself, not replayed.
- Replaying position, velocity or mission setpoints. Wind and the estimator's position differ
  between the flight and the simulation, and the comparison would measure those.
- A simulator inside the engine, or a command that starts Docker itself. Both were weighed
  (Approaches).
- Rotor speed as a model input, the battery model and the terms the model file lists under
  `not_modelled`.
- App changes beyond a "Model file…" item beside "Vehicle file…" and the findings and plots
  the existing panels show. Validation of several logs, export, replay and compare are
  command-line jobs in this milestone.
- An SIH export for anything but a quadrotor. PX4 v1.15.4's SIH has no other multicopter.

## Anti-goals

- **A score on data the fit saw, presented as a hold-out.** `validate` knows which flights and
  spans the model used (by `sha256` and the recorded spans) and says "in-sample" when that is
  what it scored.
- **An export that looks complete and is not.** A coefficient the flights did not determine
  is never written as if they had. The manifest lists each exported value with its source and
  grade, and each assumed or dropped part.
- **A comparison that passes because the test is weak.** Every agreement threshold is set
  against two measured floors on SIH: the difference between two flights of the same vehicle
  (the least it can be) and the difference to a vehicle with changed physics (what it must
  catch).
- **Hiding the thrust error behind a height controller.** The replay feeds the logged thrust
  as flown. If the simulated vehicle climbs or sinks, that is a result and is reported.
- **A copied PX4 controller.** The closed loop is always real PX4.

## Constraints

- The earlier milestones' code rules: the engine never imports the app, canonical names go
  through `engine/topic_map.py`, ruff clean, NumPy and SciPy only, no new package
  dependencies. Entry points come from the standard library (`importlib.metadata`).
- The engine never starts a simulator, Docker or a network connection. Everything that does
  lives in `examples/sitl-gate`.
- PX4 1.14 and later for logs; the exports target PX4 `v1.15.4`, the version the gate pins,
  and say so in the manifest.
- `SCHEMA_VERSION` of the results file stays 1: a `validation` block is an optional addition.
- The model file becomes **version 2** (two optional keys per flight, below). The reader
  takes versions 1 and 2; the writer writes 2.
- Employer limits as in the main design: public PX4 topics, public logs and simulation only.

## Approaches

Three ways to build the closed-loop part were laid out. The hold-out replay and the exporters
are the same in all three.

1. **Real PX4 in the existing Docker gate (chosen, Daniel).** The engine gets pure commands
   (`validate`, `export`, `replay-plan`, `compare`) that never start a simulator.
   `examples/sitl-gate` does the flying: `run_sitl.sh` takes the exported files and a replay
   plan, `fly.py` gets a replay pattern. The real PX4 controllers and estimator fly the
   exported model, so the test covers the export itself, and it reuses the gate that already
   exists. It needs Docker, a run takes minutes, and the runs are made by hand and recorded.
2. **A simulator built into the engine.** Python integrates the model and a copy of PX4's rate
   and attitude loops with the log's gains. No Docker, seconds per run, usable in the app. But
   a copied controller never matches PX4 exactly (filters, allocation, anti-windup, the
   estimator), and it tests the model against itself, never the exported files. Its open-loop
   half is what `validate` does.
3. **One `spectra-flight simulate` command that drives Docker itself.** The same as 1 from the
   user's side, in a single step. Docker orchestration moves into the package and is hard to
   test on Windows and Linux. It can be added later as a wrapper over 1.

On which flights the closed-loop comparison must work, three choices were laid out: SIH
flights only (re-fly the scripted pattern), any log by replaying its setpoints, or Daniel's
own vehicle on a scripted mission. **Any log by replay was chosen (Daniel)**; the SIH re-fly
stays as its truth test.

For the hold-out score, equation error alone (predicted against measured acceleration on
unseen samples) would reuse the fit's code unchanged, but it is the quantity the fit
minimised and it cannot show a lag or delay error building up. Integration alone hides which
sample went wrong. Both are computed (Claude's call).

## The design

### How the pieces connect

```text
spectra-flight model LOGS --holdout-every 4 --out M.yaml     fit, leaving spans out
spectra-flight validate M.yaml LOGS                          M.validation.json, a table
spectra-flight analyze LOG --model M.yaml                    job "validation" in the results
spectra-flight export M.yaml --to sih|gazebo --out EXPORT/   vehicle.params (+ model/), manifest
spectra-flight replay-plan LOG --model M.yaml --to sih --out PLAN/
                                                             plan.json, controller.params
EXPORT=EXPORT/ PLAN=PLAN/ ./run_sitl.sh                      PX4 flies the plan: sim.ulg
spectra-flight compare LOG sim.ulg --plan PLAN/plan.json     comparison.json, a table
```

2026-11-26, Task 7 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-22): `replay-plan` takes no `--model` (and no
`--vehicle`): `spectra-flight replay-plan LOG --to sih --out PLAN/`. A plan belongs to a log, as
"Replay plan" says.

### Model file, version 2

Two optional keys per entry of `flights`:

```yaml
flights:
  - log: flights/2026-11-20-a.ulg
    sha256: …
    thr_mdl_fac: 0.0            # the THR_MDL_FAC this flight was flown with
    holdout_s: [[60.0, 80.0], [140.0, 160.0]]   # spans left out of the fit, log time in s
```

- `spectra-flight model … --holdout-every N` (N ≥ 2, default off) cuts each flight's in-air
  time into consecutive 20 s blocks and leaves every Nth out of the fit (the Nth, 2Nth, …).
  Interleaved blocks, not the flight's last part, so that the held-out data spans the same
  battery state and the same kinds of flying as the fitted data (Claude's call). A stretch of
  samples ends at a block edge, so no filter runs across one.
  2026-11-25, Task 2 (the [record](2026-11-25-validation-export-multicopter-record.md)'s
  R-1): the fit also leaves out 0.1 s (`HOLDOUT_GUARD_S`) on each side of every span, so that no fitted sample is interpolated from
  a held-out sample of a slower topic; the file records the spans unwidened, and validation
  scores strictly inside them.
- `--holdout-log LOG` (repeatable) names a whole log to keep out; it is listed in `flights`
  with `holdout_s` covering its whole in-air time and contributes nothing to the fit.
- A version 1 file reads as one with neither key. The contract otherwise stays as the model
  milestone's final review left it.
- 2026-11-25, final review (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-16, R-21): a third required key per flight,
  `fitted: true | false` (false for a log held out whole with `--holdout-log`), written after
  `holdout_s`; a version 1 file reads as `fitted: true`. No two flights may share a `sha256`
  (the reader and the writer refuse it), and `model` refuses one log given twice (under two
  names), fitted or held out.

### Validation

`engine/validation.py` (the scoring) and `engine/analyzers/validation/` (the job). One function
scores one log against one model; the command and the analyzer both call it.

**What is scored.** The log's model samples (`model_samples`, as the fit takes them: in the
air, above the minimum height, unsaturated, split at gaps), restricted to:

- the spans in `holdout_s` when the log's `sha256` is in the model's `flights`;
- the whole flight when it is not;
- when the log is in `flights` with no `holdout_s`, the whole flight, marked **in-sample**: the
  findings and the table say so and the grade is capped at C.

2026-11-25, Task 4 (the record's R-3): the samples take the ground velocity for `w_z` (no wind),
whatever the model's flights had: a held-out flight has no drag fit of its own to give a wind.
The scope note says so. Task 5 (R-6): a log without model samples still has its drag scored;
roll, pitch, yaw and thrust are then "not scored" with the reason. Task 8 (R-10): an axis whose
effectiveness the model has without its damping is scored with the damping as 0 (Task 4, R-4),
and a model with no lag (neither the delay and lag apart nor their total) is predicted with no
lag; the axis's note says which was taken. Final review (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-17, R-20): thrust per kg
without `mu_z` is scored with `mu_z` taken as 0 ("body z drag taken as 0"), not "not scored";
a log that cannot be matched to the model's flights (no SHA-256) is scored as a new flight but
capped at C and marked in-sample.

**Per-flight terms.** The model's trims and `V_ref` are per flight. For a flight in the model
file they are the file's. For a new flight the trim is the mean residual of each rotational
channel over the scored samples and `V_ref` its in-air median voltage; the output says these
three numbers were taken from the scored flight (Claude's call: a centre-of-gravity offset
changes between flights and is not the vehicle's dynamics).

**Windows.** 1 s long, stepping 0.5 s, each inside one gap-free stretch, after the first
0.5 s of the stretch (the filters' settling).

**Level 1, acceleration.** Predicted against measured angular acceleration (x, y, z) and
body-z specific force, through the same matched filters as the fit (`fit._curves`, made
public). Per window: the RMS error. Per axis over a set of windows: RMS error, and that error
over the RMS of the measured signal about its mean (the normalised error; 0 is perfect, 1 is
no better than a constant).

**Level 2, integrated.** From the measured body rate at the window's start, integrate the
model over the window: the unfiltered predicted angular acceleration, with the damping acting
on the model's own rate, not the measured one. Compare with the measured rate through the same
low-pass. Per window: the rate error at 1 s and its RMS over the window, rad/s. For body z:
the integral of predicted minus measured specific force over the window, m/s (a velocity
error along body z; it needs no attitude). This level shows what the fit's own criterion does
not: a lag or delay that is wrong, and the closed-loop bias the record's R-8 left.
2026-11-25, Task 8 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-9):
measured, a lag 30 ms too long raises both levels by about the same absolute amount (synthetic: level 1 +0.057, level 2 +0.051; SIH, the
stock model with the changed vehicle's 80 ms on `stock-1`: pitch level 1 +0.077, level 2 +0.111);
level 2 shows it against a far lower floor (synthetic 2.1 times its floor against level 1's
1.18; SIH 1.45 to 2.5 times against 1.0 to 1.3, the hold-out's barely excited roll not at
all), because level 1's floor is the noise in the measured angular acceleration; with SIH's
noise-free rates in place of the logged ones both rise 4 to 6 times. Neither level is blind to
a wrong lag; level 2 is the one that tells it from the noise.

**Thrust.** Level 1 on body-z specific force, and a bias: the mean of predicted minus measured
specific force over the mean measured, in per cent (2026-11-25, Task 4, the record's R-2: over
the signed mean, so the bias is positive when the model predicts more thrust than was flown;
body-z specific force is negative in flight). The bias is what a simulator's hover
depends on, and in a hover the specific force barely varies, so the normalised error alone
would say little.

**Horizontal drag.** When the model's `mcoef` or `bcoef_*` are determined and the log has what
the drag job needs: solve only the wind (two numbers) on the scored samples with the drag
coefficients held, then score predicted against measured body x and y specific force as in
level 1. Otherwise "not scored", with the drag job's reason. The drag job fits a whole log
(`build._drag`), hold-out spans included, so the drag score of a flight that is in the model
file is always marked in-sample; only a flight the model never saw gives a hold-out drag
score (2026-11-25, Task 5, the record's R-5: a flight in the model's `flights` that was held
out whole, `--holdout-log`, gave nothing to the drag coefficients either, so its drag score is
a hold-out). The wind the drag job hands the fit for `w_z` is two numbers from the whole flight
too; that is stated, not changed (Claude's call: restricting the drag job to spans is a change
to the drag job for a small gain). 2026-11-25, final review (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-18, R-21): the drag is
scored only over the body axes the drag job would call flown (its `FLOWN_MS`, 3 m/s on the air
speed's 95th percentile, with the wind solved here); neither is "not excited", ungraded, with no
warning. Whether the flight was held out whole is the model file's `fitted`, not inferred.

**Regimes.** Each window gets one label, the first that applies (thresholds are Claude's
starting values, tuned on the logs and recorded):

| Regime | Rule over the window |
|---|---|
| aggressive | tilt over 25°, or body rate RMS over 1 rad/s |
| climb or descent | mean vertical speed over 1 m/s either way |
| forward flight | mean horizontal speed over 5 m/s |
| hover | mean horizontal speed under 1 m/s and vertical under 0.5 m/s |
| other | the rest (slow translation) |

A regime with fewer than 10 windows is reported as "too few windows (n)" with no grade.

**Grade**, over all scored windows and per regime. Roll, pitch and yaw: from the level 2
normalised error (the window's rate error RMS over the measured rate's RMS about its start
value), with the level 1 normalised error shown beside it. Thrust: from the size of the bias,
with the level 1 normalised error shown and used only where the summed command varied enough
to be called excited. Drag: from the level 1 normalised error.

| Grade | Normalised error (roll, pitch, yaw, drag) | Thrust bias |
|---|---|---|
| A | ≤ 0.2 | ≤ 2 % |
| B | ≤ 0.4 | ≤ 5 % |
| C | ≤ 0.7 | ≤ 10 % |
| none | above, or not scored | above |

These are starting values. The builder sets them from the two SIH floors (the model of the
vehicle that flew, and the model of the changed vehicle scored on the stock flights) and
records the numbers. An axis whose measured signal is below its noise in every window (a hover
with no rate) is "not excited", not graded.

2026-11-25, Task 8 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-11
and R-12, the controller's rulings): the builder does not set the limits between the SIH
floors, which leave no room for it (the right model scores 0.041 to 0.151 per flight on the
stock-gain flights, 0.262 with tripled rate gains, 0.442 on a hold-out with roll at 2.5 times
its noise; the changed vehicle's model 0.300 to 0.418 over all windows, down to 0.242 per
regime). Roll, pitch and yaw take a scale by meaning instead; the thrust keeps the values
above; the drag keeps them too, not set from any measured floor (no SIH model has drag):

| Grade | Normalised error (roll, pitch, yaw) | Thrust bias | Drag |
|---|---|---|---|
| A | ≤ 0.1 | ≤ 2 % | ≤ 0.2 |
| B | ≤ 0.2 | ≤ 5 % | ≤ 0.4 |
| C | ≤ 0.3 | ≤ 10 % | ≤ 0.7 |
| none | above, or not scored | above | above |

The level 2 normalised error is about the relative error of the model's gain (synthetic: 20 %
wrong 0.185, 60 % wrong 0.50), so A, B, C read "about 10, 20, 30 % off", and none is worse
than a B-graded coefficient's interval promises. In-sample scores are capped at C as before,
so an in-sample error over 0.3 (or bias over 10 %) grades none. On SIH, over all windows of
each flight, the right model grades A or B on the stock-gain flights and C on roll and pitch
with the tripled gains, its thrust A or B (+1.0 to +2.3 %: its `mu_z` 13 % under SIH's); the
changed vehicle's model none on every axis but `stock-1`'s roll, 0.2998, on the C limit, and C
in eight regime sets. "Not excited", as built (Task 4): the rate's pooled RMS about its window
starts under 0.05 rad/s; it is not relative to the log's noise, and a set excited 2.5 times
SIH's roll noise grades the right model none (R-13).

**Outputs.**

- Job `validation` (after `model` in `JOBS`; runs only when a model file is given): findings
  `validation.roll`, `.pitch`, `.yaw`, `.thrust`, `.drag` (info, or **warning** at grade none
  when the model's coefficient for that axis was graded A or B: "the model does not predict
  this flight"), and `validation.scope` (what was scored: hold-out spans, a new flight, or
  in-sample). Each finding's window is the worst regime's worst window. Plots: measured
  against predicted per axis over time, with the scored spans shaded, and the integrated rate
  error per window.
- Measures, `selection="flight"`: `validation.{roll,pitch,yaw}_error` (level 2 normalised),
  `validation.{roll,pitch,yaw}_accel_error` (level 1), `validation.thrust_bias_pct`,
  `validation.thrust_error` and `validation.drag_error` (both level 1 normalised),
  `validation.windows`. A check file can set limits on them.
- Results file: an optional `validation` block (per axis and regime: windows, both errors,
  grade; the scope; the model's `sha256`).
  2026-11-25, final review (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-19): every axis score in the block and in the validation
  file carries `in_sample` (true when it is on data the fit saw: every axis of an in-sample or
  unmatched log, the drag of a flight the drag job fitted), and the measure
  `validation.in_sample` (1 or 0) is published whenever the job runs, so a check can require a
  hold-out. The plots' scored spans are a bottom "scored" panel, not shading.
- `spectra-flight validate MODEL LOG [LOG …] [--vehicle FILE] [--out FILE] [--quiet]`: scores
  every log, pools the windows, prints a table (axis by regime) and writes
  `MODEL.validation.json` beside the model (or `--out`): the model's `sha256`, each log's
  `sha256` and scope, the pooled and per-log scores. Exit 0 written, 2 for a file or option
  that cannot be used, 3 internal error. A bad score is not an exit code; checks are for that.
  2026-11-25, Task 7 (the record's R-7, R-8): in-sample logs stay out of the pool when any log
  is not, and the report's scope is "in_sample" only when every pooled log is; the same log
  given twice (one `sha256`) exits 2 naming both paths.
- App: "Model file…" beside "Vehicle file…" picks a model file; the open log is analyzed
  again with it and the validation findings appear with the others.

### Export

`engine/export/`: `__init__.py` (the interface, the registry, the manifest),
`physical.py` (ratios to physical values), `sih.py`, `gazebo.py`.

**Interface.** An exporter is a callable registered under the entry-point group
`spectra_flight.exporters`; `sih` and `gazebo` are registered by this package's own
`pyproject.toml` the same way a private package would register `sphera`.

```python
def export(model: ModelFile, options: ExportOptions) -> Export: ...

@dataclass
class Export:
    files: dict[str, str]        # relative POSIX path -> text
    values: list[Exported]       # target name, value, unit, from which coefficient, its grade
    assumed: list[Note]          # what was not in the model and what was taken instead
    dropped: list[Note]          # what the target cannot represent, and its effect
```

`spectra-flight export MODEL --to NAME --out DIR [--mass-kg KG] [--thr-mdl-fac F] [--list]`
writes the files and `manifest.json` plus `MANIFEST.md` (the same content, readable): the
model's `sha256`, the engine version, the target and its version, `values`, `assumed`,
`dropped`, and the validation summary when `MODEL.validation.json` is beside the model and
names that `sha256`, else the line "not validated: no hold-out score for this model". It
prints the assumed and dropped parts on stdout. Exit 0, 2 or 3 as elsewhere; `--list` prints
the registered targets. 2026-11-26, final review: a mass (`--mass-kg` or the model's) or a
required coefficient that is not a positive number, and a `--thr-mdl-fac` outside 0 to 1, exit
2 naming the value, nothing written (`--mass-kg -1` wrote `SIH_MASS -1`, 0 was an internal
error).

**Ratios to physical values** (`physical.py`, shared by both exporters). A simulated vehicle
moves the same for any mass when every ratio is kept, so a missing measurement is replaced by
a stated nominal value and the ratios are honoured exactly (Claude's call):

| Physical value | From the model | When missing |
|---|---|---|
| mass `m` | `--mass-kg`, else `mass` | nominal 1.0 kg, assumed |
| `T_max` per rotor | `thrust_per_kg · m` | required |
| rotor positions | `geometry.rotors` | required (always in the file); a `log_parameters` source is noted as unvouched |
| `I_xx`, `I_yy` | `T_max / eff_x`, `T_max / eff_y` | required |
| κ | `torque_to_thrust` | nominal 0.016 m, assumed |
| `I_zz` | `T_max · κ / eff_z` | required |
| lag | `lag_total` (delay plus lag as one first-order lag) | required |
| rotational damping | `damp_* · I_*` | 0, assumed |
| drag | `mcoef`, `bcoef_*`, `mu_z` | 0, assumed |

- **Required** means the export stops with exit 2, names the coefficient and repeats the
  model file's note on what would determine it. Nothing fills a missing thrust, effectiveness
  or lag.
- A coefficient graded C is exported and flagged in the manifest and on stdout.
- With a nominal mass the manifest says: forces, torques and energies in this simulation are
  not the vehicle's; motion is.
- Measured inertia in the model (`source: measured`) is exported as measured, and the
  effectiveness then fixes `T_max · arm` consistency only through the model's own check.
  2026-11-26, final review (the [record](2026-11-25-validation-export-multicopter-record.md)'s
  R-38): only with a given or modelled mass. With the nominal mass every inertia comes from the
  effectiveness, and a measured one is listed under `assumed` as not used, with its value: with
  a nominal mass it would break `T_max / I_xx = eff_x`, the ratio the simulation must keep.

**The thrust curve.** Neither target has the model's curve `f(u) = (1 − a)·u + a·u²`. SIH's
rotor is linear in the command; Gazebo's is `(r₀ + (1 − r₀)·u)²` with `r₀` the ratio of
`SIM_GZ_EC_MIN` to `SIM_GZ_EC_MAX`. PX4's own `THR_MDL_FAC` sits between the thrust demand
and the command, so the exporter chooses the simulation's `THR_MDL_FAC` (and for Gazebo `r₀`,
taken as 0) so that thrust against demand in the simulation is as close as it can be to the
vehicle's, `f_a(f_F⁻¹(d))` with `F` the vehicle's flown `THR_MDL_FAC`: a least-squares fit over
`d` from 0.05 to 1, with the largest difference stated under `dropped`. `F` is
`--thr-mdl-fac`, else the model's flights' `thr_mdl_fac` when they agree, else the model's
`a` (a vehicle tuned to its own curve). When `a` is not determined the curve is taken as the
flown `THR_MDL_FAC`, as the model file itself holds it. The voltage exponent `c` is dropped by
both targets: thrust is exported at `V_ref`.

**SIH** (`--to sih`, quadrotor only; other rotor counts exit 2 with the reason). Files:
`vehicle.params`, `NAME VALUE` lines as `examples/sitl-gate/params/*.params`:

| Parameter | Value |
|---|---|
| `SIH_MASS` | `m` |
| `SIH_T_MAX` | `T_max` |
| `SIH_L_ROLL`, `SIH_L_PITCH` | the rotors' mean distance from the body x axis and from the body y axis |
| `SIH_IXX`, `SIH_IYY`, `SIH_IZZ` | `I_xx`, `I_yy`, `I_zz` |
| `SIH_Q_MAX` | `T_max · κ` |
| `SIH_T_TAU` | `dt / (1 − e^(−dt/τ))` with τ the lag and `dt` SIH's 4 ms step: SIH's lag is a per-step Euler update, whose exact time constant is `−dt/ln(1 − dt/SIH_T_TAU)` (the model record; 50 ms flies as 47.97 ms) |
| `SIH_KDW` | one constant for three axes: the least-squares value over the determined `damp_* · I_*` |
| `SIH_KDV` | one constant for all directions: `m · mcoef` at sea-level density when `mcoef` is determined, else `m · mu_z` when that is, else 0 |
| `THR_MDL_FAC` | from the thrust curve rule above |
| `CA_ROTOR0…3_PX`, `_PY` | the model's arms, in SIH's own rotor order and signs (a default; a replay overrides it, see Replay plan) |

Dropped, each stated with its size where it has one: the transport delay as a delay (folded
into the lag); per-axis damping (the spread of the three against the one constant); speed
squared drag `bcoef_*`; the difference between horizontal and body-z drag (one of `mcoef` and
`mu_z` is written for all directions, and the manifest says which); the thrust curve
beyond `THR_MDL_FAC`; the voltage effect; rotors that are not at the corners of a rectangle
(the spread of the rotor distances). SIH's rotor order and spin directions are fixed in its
code, so the allocation geometry is written in SIH's order, not the vehicle's: the control
allocation normalises its matrix, so what carries over is the arms' proportions.

**Gazebo** (`--to gazebo`, any rotor count the model file allows). Files:

- `model/<name>/model.sdf` and `model.config`: a self-contained model, no meshes (boxes and
  cylinders). A base link with `m` less the rotors' mass, and an inertia chosen so that the
  whole model's inertia about its centre of gravity (base plus the rotor links at their arms)
  is the model file's: on the x500 the four 0.016 kg rotors add about 9 % to the base link's
  roll and pitch inertia. One rotor link, revolute joint and `MulticopterMotorModel` plugin per rotor, at the model's positions and
  spin directions (PX4's body axes are forward-right-down, Gazebo's forward-left-up; the
  exporter converts once and a test pins it against the x500's own layout); the x500's IMU,
  barometer, magnetometer and navigation sensors copied as a template.
- Per rotor: `maxRotVelocity` 1000 rad/s (assumed; the model has no rotor speed),
  `motorConstant = T_max / maxRotVelocity²`, `momentConstant = κ`, `timeConstantUp` and
  `timeConstantDown` both the lag, `rotorDragCoefficient` so that the rotors' summed drag at
  hover speed equals `m · mcoef` per m/s (0 when not determined),
  `rollingMomentCoefficient` 0.
- `vehicle.params`: `CA_ROTOR_COUNT`, `CA_ROTORn_PX/PY/KM` from the model,
  `SIM_GZ_EC_FUNCn`, `SIM_GZ_EC_MINn` 0, `SIM_GZ_EC_MAXn` 1000, `THR_MDL_FAC` from the thrust
  curve rule.
- `README.md`: how to start PX4 with it (`PX4_SYS_AUTOSTART=4001`, `PX4_SIM_MODEL=gz_<name>`,
  the model directory on `GZ_SIM_RESOURCE_PATH`).

Dropped: rotational damping (the motor model has none of its own; stated with the model's
values); `bcoef_*` and `mu_z`; separate spin-up and spin-down times; the delay as a delay; the
voltage effect; the thrust curve beyond `THR_MDL_FAC`.
2026-11-26, Task 6 of plan 3: the rotor mass is `r = min(ROTOR_MASS_KG, 0.01·m, 0.2·I_xx / Σy²,
0.2·I_yy / Σx², 0.2·I_zz / Σ(x² + y²))` with `ROTOR_MASS_KG` 0.016 kg (the x500's): the
x500's own where it fits, each rotor never over 1 % of the mass, and small enough that the rotors carry at
most a fifth of any axis's inertia, so the base link's (`I − r·Σ`) stays positive on a small
vehicle (a 0.25 kg quad with 0.06 m arms gets 1.7 g). A rotor link is a point at its arm in
the base's plane plus the inertia of a 1 cm solid sphere of its mass (Gazebo wants a positive
inertia; 6.4e-07 kg·m² at 16 g, the x500's rotor has 3.8e-07 to 2.6e-05), which the base link
gives up too and which is in each sum above (it keeps a sum of 0 finite); base plus rotors is
the model file's mass and inertia. `CA_ROTORn_KM = spin · κ` (spin +1 is `ccw`, PX4's positive
`KM`); `motorNumber` and `SIM_GZ_EC_FUNC(n+1) = 101 + n` follow the model's rotor order. PX4
v1.15.4's Gazebo bridge has eight ESC outputs (`SIM_GZ_EC_FUNC1…8`): a model of more rotors is
refused (exit 2). The motor plugins keep the x500's `commandSubTopic`, `motorType` velocity and
`rotorVelocitySlowdownSim` 10; the sensors are the x500's base link's (air pressure, IMU,
navsat; it has no magnetometer of its own), copied as they are into `gazebo_template.sdf`.
`replay-plan --to gazebo` writes `CA_ROTOR_COUNT` with the log's `CA_ROTORn_PX/PY/KM`, so a
log of any rotor count replays in the log's own order.
2026-11-27, Task 7 of plan 3 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-47): `vehicle.params` also writes `FD_ESCS_EN` 0.
With `SIM_GZ_EC_MINn` 0 a motor at idle turns at 0 rad/s, which PX4 v1.15.4's bridge reports as an ESC not
armed, and PX4 disarmed the first export flown right after arming (`spike/sitl-logs/gz-export-arming`).
2026-11-27, Task 8 of plan 3 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-53): an inertia that is not a
rigid body's is refused (exit 2, naming the moments). Gazebo loads a link only when each principal moment
of its inertia is at most the sum of the other two; the octorotor `34d336ff`'s fit gave the base link
iyy 1.649 over ixx + izz 0.669 kg·m², and Gazebo refused it ("invalid inertia") and the vehicle never armed.

### Replay plan

`engine/replay.py`, `spectra-flight replay-plan LOG --to NAME --out DIR [--segment-s 15]
[--max-s 300]` writes (it takes no model: a plan belongs to a log, and the same plan is flown
against the stock simulator for the floors and against an export):

- `plan.json`: `format: spectra-flight-replay`, `version: 1`, the log's `sha256`, and the
  segments. Each segment: its start and end in log time, the heading at its start, and
  samples at 50 Hz of roll, pitch and yaw setpoint (degrees, from
  `vehicle_attitude_setpoint.q_d`) and the collective thrust (0 to 1, from its
  `thrust_body`, the value an Offboard attitude setpoint sets).
- `controller.params`: the log's values of the parameters that shape the attitude and rate
  loops, from an allow-list in `replay.py` (`MC_*RATE_*`, `MC_ROLL_P`, `MC_PITCH_P`,
  `MC_YAW_P`, `MC_YAW_WEIGHT`, `MC_*RATE_MAX`, `IMU_GYRO_CUTOFF`, `IMU_DGYRO_CUTOFF`,
  `IMU_GYRO_NF*`, `MC_AIRMODE`, and the like; the builder completes it against PX4 v1.15.4).
  Also the log's allocation geometry, `CA_ROTORn_PX/PY`, so that the simulated PX4 splits
  roll and pitch between the motors as the real one did: the physical arms are in the
  simulator's physics (`SIH_L_*`, the SDF), and the two differ whenever the vehicle file gave
  the real rotor positions. `--to` decides the rotor order they are written in: for `sih`,
  each rotor goes to SIH's slot in the same quadrant and `CA_ROTORn_KM` stays the SIH
  airframe's (its spin directions are fixed in its code); for `gazebo`, the log's own order
  and `KM`. `run_sitl.sh` applies this file after the export's, so it wins.
  Not the simulator's physics or `THR_MDL_FAC`: those belong to the export.
  `MC_BAT_SCALE_EN` is written as 0 and noted when the log flew with it on (the simulators
  have no sag to compensate). A parameter the log has and v1.15.4 does not is left out and
  listed.

2026-11-26, Task 7 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-22, R-25): no vehicle file either (the allocation
geometry written is the log's own); the allow-list is resolved against PX4 v1.15.4's own
parameter list (its `parameters.json`, 1885 names) into `IN_TARGET`, and a log's allow-listed
name not in it is left out and noted.

Segments: in-air time where the vehicle was in a mode that produces attitude setpoints and no
motor was saturated, cut into pieces of `--segment-s`; when they exceed `--max-s`, the pieces
with the most setpoint activity are kept, in time order (as `analyze` chooses its model
windows). A stretch without attitude setpoints is skipped with its reason in the plan.
2026-11-26, Task 7 (the record's R-26): replayable time is in the air and above the fit's
minimum height (`min_height`, 3 m on SIH); the stretch below is skipped with "below N m: taking
off or landing". Replaying a takeoff's thrust (0.12 to 0.3 of full against a hover's 0.49) at
60 m drops the simulated vehicle while the real one stood on the ground.
2026-11-26, Task 1 of plan 3 (C-1): a flight is replayable above 1 m
(`REPLAY_MIN_HEIGHT_M = 1.0`), not the fit's 3 m: a flight that never rose above 3 m (the
SIH hover at 2 m, a low flight of a real vehicle) has a plan. Each segment records its lowest
height above the takeoff point (`min_height_m`; null when the log has no height), the plan
records the fit's minimum height (`fit_min_height_m`, `min_height(ctx)`, 3 m by default), and
the plan's notes say how many segments go under it ("N of M segments go under 3 m: their
thrust is not judged"). Compare (a later task) keeps a segment that went under the fit's
minimum height out of the thrust fit.
2026-11-26, Task 1 of plan 3 (C-3): plan format version 2 keeps degrees: the yaw rate is
`yaw_rate_deg_s`, beside `yaw_deg`, samples at `sample_hz` of the log's
`vehicle_attitude_setpoint.yaw_sp_move_rate` held as the controller holds it (0 where NaN or
absent). The key order is `format`, `version`, `engine_version`, `log`, `sha256`, `target`,
`sample_hz`, `fit_min_height_m`, `segments` (`t0`, `t1`, `heading_deg`, `min_height_m`,
`roll_deg`, `pitch_deg`, `yaw_deg`, `yaw_rate_deg_s`, `thrust`), `skipped`, `notes`,
`controller_notes` (also the comments of `controller.params`). A version 1 plan still reads, as
one with no yaw rate at 50 Hz (`min_height_m` and `fit_min_height_m` 3, no engine version, no
controller notes); another version is refused naming it. `replay_lib.py` reads both and takes
the rate from the plan.

### Flying a replay

In `examples/sitl-gate`:

- `run_sitl.sh` takes `EXPORT=DIR` (applies `vehicle.params`; for a Gazebo export, puts the
  model on the resource path and starts `gz_<name>` instead of `sihsim_quadx`) and `PLAN=DIR`
  (applies `controller.params` after it, copies `plan.json` in, flies `--pattern replay`, and
  skips the gate's checks: the comparison is run by hand or by the caller).
  `SIM=gz` without an export flies the stock `gz_x500`, for the truth runs.
- `fly.py --pattern replay --plan FILE`: take off to 60 m (Claude's call: room for the thrust
  to be wrong by several per cent over 15 s), then for each segment: Hold, turn to the
  segment's start heading, 3 s to settle, Offboard with `set_attitude` at 50 Hz through the
  segment's samples, back to Hold, climb or descend back to 60 m. A segment is cut short when
  the height leaves 15 to 150 m, and `fly.log` says which and when. Then return and land.
- The simulated vehicle starts each segment from a hover, the real one did not, so the first
  2 s of every segment are flown but not compared.
- 2026-11-26, Task 7 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-28): the replay is paced by the autopilot's clock
  (the attitude telemetry's timestamps), not the wall clock's: PX4 SIH in Docker runs about 2 %
  slower than real time, and paced by the wall clock every Offboard span came out 0.31 s short
  of 15 s; by the autopilot's each lasts its segment within 0.04 s. Between segments the vehicle
  repositions over the takeoff point at 60 m facing the segment's start heading, in Hold.
- 2026-11-26, Task 2 of plan 3 (C-4, the record's option A of R-34): the replay sends the yaw
  feed-forward. Each sample goes out as `SET_ATTITUDE_TARGET` through MAVSDK's `mavlink_direct`
  (`type_mask` 3: attitude, body yaw rate and thrust used; `q` the w, x, y, z of the ZYX Euler
  angles; `body_yaw_rate` the plan's `yaw_rate_deg_s` in rad/s), to system 1, component 1, at
  the plan's rate; PX4 puts the body yaw rate in `vehicle_attitude_setpoint.yaw_sp_move_rate`.
  MAVSDK's Offboard plugin is not used for the replay (no yaw rate in its `Attitude`, and it
  re-sends its own last setpoint). Offboard is entered with the first sample for 0.5 s, then
  `MAV_CMD_DO_SET_MODE` (176, param1 1, param2 6) as `COMMAND_LONG`; the segment's clock starts
  at PX4's `COMMAND_ACK` of it, and the reported flight mode must be Offboard within 5 s, else
  the flight fails (started at the command, every span ran 16 to 24 ms ahead of PX4's switch;
  started at the 1 Hz `HEARTBEAT`'s report, up to 1 s late). Leaving is `action.hold()`. A
  telemetry rate that cannot be set fails the flight. On SIH's `stock-1` plan every Offboard
  span lasted its segment within +0.036 s, and `yaw_sp_move_rate` differed from the plan's yaw
  rate by an RMS of 0.060 of the plan's (0.002 to 0.108 per span with a turn; single samples
  at the 45°/s steps); `compare` reads it as carried and yaw agrees at 0.39° RMS.

### Compare

`engine/compare.py`, `spectra-flight compare REAL SIM --plan PLAN.json [--out FILE]
[--quiet]`.

- **Alignment.** Each segment is found in the simulated log by its own attitude setpoints
  (the plan's samples against the simulated log's `vehicle_attitude_setpoint` in Offboard
  mode, by cross-correlation within the Offboard span). A segment that cannot be placed, or
  was cut short, is reported and left out. 2026-11-26, final review (the record's R-39): a
  segment cut short is reported and compared over what was flown, from 2 s in, when at least
  3 s of it is left (`MIN_COMPARED_S`); only a segment that cannot be placed, or has less than
  that, is left out. A segment that left the height band is the thrust result the anti-goal
  wants reported, not a sample to drop.
- **Direct difference**, per segment and pooled, after the first 2 s: RMS difference between
  the real and the simulated roll, pitch and yaw (degrees; yaw relative to each segment's
  start; 2026-11-26, Task 7: yaw absolute and wrapped, below) and body rates (rad/s), and each over the RMS of the real signal about its mean.
  2026-11-26, final review (the record's R-37): where samples are left out (yaw's
  feed-forward, below), about the mean of each contiguous run of kept samples, so that a turn
  inside the left-out samples does not count as motion; with nothing left out that is the
  segment's mean.
  Vertical: the difference in the change of vertical speed over the segment (m/s), and the
  per cent of thrust it corresponds to. This is the closed-loop measure of the thrust model.
- **Measures side by side.** The tuning job runs on both logs restricted to the compared
  spans; rate and attitude tracking error, and the step response measures where both logs
  give them, are listed with their difference against the measures' own spread (`_std`).
- **Verdict** per axis: agrees, differs, or not compared (too little motion on that axis:
  the real signal's RMS under its noise). The thresholds are set on SIH from the two floors
  (Anti-goals) and recorded; starting value, a normalised difference of 0.3.
- Output: a table and `comparison.json`. Exit 0, 2, 3 as elsewhere.

2026-11-26, Task 7 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-30 to R-36):

- **Yaw** is the absolute difference, wrapped to (−180, 180], not relative to each segment's
  start: the replayed yaw setpoint is absolute and each PX4 tracks it in its own estimate, and
  relative to the start a transient at 2 s became an offset for the whole segment (16.3° against
  4.9° on one SIH segment) (R-33). The samples where the real log's attitude setpoint carried a
  yaw feed-forward (`yaw_sp_move_rate` over 0.01 rad/s, and 2 s after) are left out of yaw and
  yaw rate, and the signal's note says how many and why: an Offboard attitude replay does not
  carry it, and PX4's yaw loop alone lags a 45°/s turn by 17 to 18° (R-34). On SIH's `stock-1`
  that leaves out 22 % of the samples, and yaw rate is then too quiet to compare.
  2026-11-26, final review (R-37): so is yaw. Its real motion was taken about each segment's
  mean, and in one segment the kept samples sit 14° apart on either side of a turn left out;
  about each kept run's mean the real yaw moves 0.53° RMS, under `QUIET`'s 1°, and yaw is "not
  compared" in every run of `stock-1`: neither yaw's angle nor its rate is tested in closed
  loop on that flight.
- **The body rates** of both logs go through a zero-phase low-pass at 5 Hz before they are
  differenced (the gyros' independent noise made one vehicle differ from itself: 0.59 on roll
  rate unfiltered); the angles are not filtered (R-30, R-36).
- **The vertical**: the change of vertical speed per segment as above, and one relative thrust
  error and one vertical drag fitted over all segments to the speed difference itself, d(t) =
  d(t₀) e^(−μ(t−t₀)) − ε ∫ e^(−μ(t−s)) a_T(s) ds, with the real vehicle's vertical thrust
  acceleration a_T = g − v̇_z,real, from 0.5 s into each segment; `thrust_pct` = 100·ε, and per
  segment ε with μ held (R-31). With drag the speed difference settles at −ε·a_T / μ, so the
  plain difference over a segment cannot give the thrust.
- **The thresholds** stay at `AGREE` 0.3, `QUIET` 1° and 0.05 rad/s, measured against the two
  floors (R-35): the same vehicle agrees on every compared signal (0.250 at most, roll rate);
  a vehicle with 1.6, 2 and 2 times the inertia differs on roll and pitch rate (0.542, 0.727);
  its roll and pitch angles still agree (0.243, 0.131). 2026-11-26, final review (R-37): yaw
  and yaw rate are not compared on this flight (the yaw angle's "differs, 0.470" of Task 7
  rested on a turn inside the samples left out), so the yaw axis is not judged here.

2026-11-26, Task 3 of plan 3 (the record's R-34, option A): when the plan carries a yaw rate
(over `YAW_FF_MIN_RAD_S` somewhere in the placed segments) and the simulated log's
`yaw_sp_move_rate`, read at the plan's sample times, differs from it by an RMS of at most
`FF_CARRIED = 0.5` of the plan's RMS, the replay carried the feed-forward and no sample is left
out of yaw and yaw rate (`yaw_feed_forward.replayed` true). Otherwise R-34's rule holds as
built, and when the plan carried a yaw rate the note adds "the simulated log does not hold the
plan's yaw feed-forward" (a `fly.py` that did not send it). `comparison.json` version 2 also
carries `engine_version` and `plan_notes` (the plan's notes, then its controller notes).
2026-11-26, Task 3 of plan 3 (C-1): a segment whose lowest height (`min_height_m`) is under the
plan's `fit_min_height_m` (3 m by default) is kept out of the thrust fit, listed in
`vertical.left_out` with "under 3 m: ground effect in its thrust"; its attitude and rates are
compared as any other's, and its change of vertical speed stays in `dv_diff_m_s` and
`per_segment` (its `thrust_pct` there null). A segment with no height is in the fit; a version 1
plan reads as all at 3 m. With no segment left, `thrust_pct` and `drag_1_s` are null and the
report reads "thrust: not judged, no segment stayed above 3 m", never a thrust of 0.
2026-11-26, Task 3 of plan 3 (C-5): the thrust fit's forcing takes the real vehicle's own
vertical drag, a_T = g − v̇_z,real − μ·v_z,real, at each μ of the search (ε stays linear at each
μ): the term the fit above left out. On the constructed case of the real vehicle swinging
±1.5 m/s it reads +40 % within 1.5 points, against +35.5 % without it. Task 4 decides whether it
stays: kept only if its SIH replays read nearer the truth with it, otherwise reverted and the
record says what it did. 2026-11-26, Task 4 of plan 3 (the record's R-42): kept. On the same
runs every +40 % reading is nearer its truth with the term than without it (`replay-changed`
+44.1 against +46.5 %, `replay-export-changed` +43.6 against +44.9 % for +39.1; plan 2's runs
+41.2 against +46.2 and +40.3 against +41.4), and the same vehicle stays within +1 %.
2026-11-26, Task 3 of plan 3 (C-6): `vertical.hover_thrust_pct` = 100·(h_real / h_sim − 1), each
h the median of the log's `hover_thrust_estimate.hover_thrust` where it is valid and the
vehicle is in the air; null when either log has none. Positive: the simulated vehicle hovers on
less thrust. A second reading of thrust per kg that needs no fit, printed beside the thrust as
"hover thrust +N %", with no verdict.

### Proof

**Synthetic** (`tests/synth.py`'s `model_flight_log`, plus a flight with hover, climb, forward
and aggressive parts):

- the true coefficients score at the noise floor on every axis; grade A;
- an effectiveness 20 % wrong grades that axis worse and no other; a lag 30 ms wrong shows in
  level 2 and barely in level 1;
- `--holdout-every 4` leaves exactly the recorded spans out (the fit's sample count, and the
  fit unchanged when the held-out blocks are corrupted); `validate` on that log scores only
  those spans; a log in the file without spans scores in-sample and says so;
- the regime labels on the staged flight;
- a version 1 model file reads; version 2 writes and reads back.

**Export mapping** (no simulator):

- a model file written from SIH's stock truth (the airframe's `SIH_*` defaults, as the stock
  logs' parameters hold them, with the lag as the model sees it, 47.97 ms) exports exactly
  those `SIH_*` values, and from the changed truth `model-changed.params`'; the same from the
  x500's SDF values back to its `motorConstant`, `momentConstant`, mass and whole-model
  inertia;
- ratios only (no mass, no κ): the exported vehicle keeps every ratio and the manifest lists
  the nominal values;
- a missing required coefficient exits 2 naming it; an octorotor to SIH exits 2;
- the thrust curve rule returns `THR_MDL_FAC` 0 for a linear vehicle on SIH and close to 1
  for one on Gazebo, with the stated difference.

**SIH** (`sitllog` tests on logs kept in `spike/sitl-logs`, and the record):

1. Fit `model-stock` with `--holdout-every 4`; validate on its hold-out, on `stock-1` to
   `stock-3` and the gate flights. Fit `model-changed`; validate it on the stock flights: it
   must grade worse on the axes whose physics changed. These two set the grade thresholds.
   2026-11-25, Task 8 (the record's R-10): `model-stock` with `--holdout-every 5`; at 4 its lag
   comes out not determined (a bootstrap artefact), and a model without its lag is no floor.
2. Export both fits to SIH; the parameters land within the model milestone's acceptance of
   the truth (5 % thrust and effectiveness, 10 % inertia), which is the fit's accuracy, not
   the mapping's.
3. The floors: replay `stock-1` in SIH with the stock parameters (the same vehicle: the least
   difference the method can show) and with `model-changed.params` (it must show).
4. The round trip: replay `stock-1` with the export of the `model-stock` fit: at or near the
   same-vehicle floor.

2026-11-26, Task 7 (the [record](2026-11-25-validation-export-multicopter-record.md)'s "Export, replay and compare"): what the runs showed.
Item 2: thrust and yaw torque within 0.6 %, inertia within 2.6 % (corrected at the final
review from 2.5 %: `SIH_IYY` is −2.52 %), the lag within 4.2 %;
`SIH_KDV` 12.9 and 6.5 % low (the fits' `mu_z`). Item 3: three stock replays agree on every
compared signal; a vehicle with only its inertia changed (`params/inertia-changed.params`)
differs on roll rate and pitch rate (and, Task 7 had it, the yaw angle: not since the final
review's R-37, below); `model-changed.params` (+40 % thrust)
differs on the rates and reads +46.2 % thrust (6.2 points over, not explained), no segment cut;
its export +41.4 % (truth +39.1 %). Item 4: the
export of the stock fit lands inside the same-vehicle runs' range on every signal, thrust
+0.62 % (the same vehicle +0.4 to +0.7 %). Yaw rate is not compared on this flight (R-34);
2026-11-26, final review (R-37): nor is yaw, so the yaw axis of an export is not checked in
closed loop by this flight.
2026-11-26, Task 4 of plan 3 (the record's "Yaw, Gazebo and real flights", R-40 to R-42): with
the yaw feed-forward replayed and the plan above 1 m, the seven runs flown again. Item 3: the
stock replays agree on every signal, yaw (0.050 to 0.053) and yaw rate (0.123 to 0.130)
included; the inertia-only vehicle differs on roll rate, pitch rate, yaw and yaw rate (0.538,
0.703, 0.461, 0.780; its roll angle too, 0.439, through its yaw error: R-41);
`model-changed.params` differs on the three rates and reads +44.1 % thrust, its export +43.6 %
(+39.1), no segment cut. Item 4: the export of the stock fit agrees on every signal, yaw
included, inside the same-vehicle runs' range or under it by 0.0015 at most, thrust +0.39 % (the
same vehicle +0.17 to +0.20 %).
The thresholds do not move (R-40).

**Gazebo:**

1. Run `gz_x500` headless in the container with the model pattern and `SIM_GZ_EC_MINn` 0, so
   that its curve is the model's form with `a` = 1; fit; compare the identified thrust per kg,
   effectiveness, lag and `a` with the SDF's values (the whole model's mass and inertia, rotor
   links included). If the ±15 % thrust steps still span too little command to fit `a`, the
   pattern gets wider steps for this run. Recorded; the acceptance is set from what the run
   shows.
2. Export that fit to Gazebo, fly the model pattern and a replay of the stock x500 flight
   with it, compare.

2026-11-27, Task 7 of plan 3 (the [record](2026-11-25-validation-export-multicopter-record.md)'s "Gazebo, closed loop", R-46 to R-50): what the
runs showed. Item 1: the 15 % steps' fit (`gz-model-2`) has no lag, so it cannot be exported;
one more truth run with 20 % steps (`fly.py --step 0.2`, `gz-model-step`) gives 23.15 ms, between
the motor's 12.5 and 25 ms, thrust per kg −0.28 %, effectiveness +3.5, +4.0 and −0.6 %, and that
fit is exported. Item 2: the x500 replayed on itself agrees on every signal, under SIH's floor
but for one pitch (roll rate 0.169 and 0.063 on two plans, the largest); the export agrees on every signal, on a
plan of its own `u²` curve in full with thrust −0.06 % (yaw rate 0.071 against the floor's
0.027: it has no rotor drag), and on the stock x500's plan reads −10.9 % thrust, the stock
curve against `u²` (−9.8 %), cut short in nine segments of ten. The model pattern on the export
gives effectiveness within 9.5 % of the export's and no lag. The thresholds do not move (R-49).
2026-11-27, Task 10 of plan 3 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-44, R-45 and R-48): the Gazebo
acceptance, set from the truth run as item 1 says and re-read on Task 7's runs without a bound moving, for
`model --holdout-every 5` of the model pattern against the SDF's whole-model values: thrust per kg within 1 %,
`a` within 0.03 of 1, yaw effectiveness within 5 % and roll and pitch within 15 % (5 % is met by `analyze`'s
windowed fit, not by the model file's whole-flight fit, which puts them high where it has no lag), inertia zz
within 5 % and xx and yy within 15 %, yaw damping within 30 % of the rotor drag's 0.342 1/s, `mcoef` from the
drag pattern within 5 % of 0.1202 1/s at the flight's air density, the lag, when the fit determines it,
between the motor's 12.5 ms up and 25 ms down, and on the fit's own hold-out a thrust bias within 1 % and yaw
at grade A. The hold-out's roll and pitch grades are not held (their damping is fitted negative). The truth
run also needs `FD_ESCS_EN` 0 and `MPC_THR_HOVER` 0.77 beside `SIM_GZ_EC_MINn` 0 (R-44): with no minimum
rotor speed PX4 disarms an idle motor as an ESC not armed, and the model pattern trims on `MPC_THR_HOVER`.

**Real flights** (no truth, recorded). None of the seven public logs fits well enough to
export (What was checked first), so the real-flight case starts with a search **(Daniel)**:

1. About one evening on PX4 Flight Review for one or two public quadrotor logs that the
   `model` command fits at grade B or better on thrust and all three axes: stick doublets or
   other sharp manoeuvres, `actuator_motors` and the angular velocity at 100 Hz or more, PX4
   1.14 or later. The record lists every log tried with what its fit gave. Logs kept go to
   `spike/logs`, outside git, as the others.
2. With such a log: fit with `--holdout-every 4`, validate, export to SIH with the nominal
   mass, replay, compare.
3. Without one: the octorotor `34d336ff` (grade C) through `validate` and, if the Gazebo
   runs work, a Gazebo export and replay; the record says the real-flight case rests on a
   grade C model of one vehicle.

In either case every public log gets `replay-plan` and a replay on the stock SIH vehicle as a
test of the replay itself (segments placed, flown and aligned), which says nothing about those
vehicles' models.
2026-11-27, Task 8 of plan 3 (C-2; the [record](2026-11-25-validation-export-multicopter-record.md)'s "The public logs replayed,
and the real-flight case", R-51 to R-55): every public log SIH can fly gets the replay on the stock SIH
vehicle; a log SIH cannot fly (no SIH allocation for 8 rotors) gets a Gazebo plan, flown when there is a
Gazebo vehicle of its own to fly it on, and is recorded as not replayed otherwise. What the runs showed:
the four quadrotor logs flew on SIH with their own gains, every segment flown, placed within 12 ms of its
Offboard span, the yaw feed-forward carried where the plan has one; of the 8-rotor ones `5bb11f24` has
nothing above 1 m, `e8a25ffb` has no model to export and was not flown, and `34d336ff` (item 3; the search
of item 1 was not made, C-7) fits grade C, grades thrust A and no rotational axis on its hold-out, and its
Gazebo export could not be loaded (R-53), so no real flight was replayed on a model of its own vehicle.
The thresholds do not move (R-55).

## Build order

1. Model file version 2 and the `model` command's hold-out options.
2. Validation scoring, the regimes, the `validation` job and `spectra-flight validate`;
   synthetic tests.
3. SIH hold-out runs on the logs already in `spike/sitl-logs`; thresholds; the record begins.
4. `physical.py`, the exporter interface and registry, the SIH exporter, the manifest;
   mapping tests.
5. `replay-plan`, `fly.py --pattern replay`, `run_sitl.sh` with `EXPORT` and `PLAN`.
6. `compare`; the SIH floors and the round trip.
7. Gazebo in the container: `SIM=gz`, the x500 truth run.
8. The Gazebo exporter and its closed-loop run.
9. The real flights: the search for public logs, then the fit, export, replay and compare on
   what it finds.
10. The app's "Model file…" item; README; the record; the main design's open question on
    export order closed.

Steps 1 to 6 stand alone as a milestone if Gazebo does not run headless in the container.
In that case step 8's exporter still ships with its mapping tests, and its closed-loop run
goes to the record as not done (Claude's call).
2026-11-27, Task 10 of plan 3: steps 1 to 10 are built. Gazebo ran headless, so step 8's closed-loop run was
flown; step 9's search was not made (C-7), and its fallback, the octorotor `34d336ff`, ended at an export
Gazebo cannot load (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-53, R-54).

## Risks

- **Gazebo in Docker Desktop.** Not tried. The server needs no rendering for the x500 (no
  camera), but the lockstep with PX4 and the run time are unknown.
  2026-11-27, Task 10 of plan 3 (Task 5's spike, the [record](2026-11-25-validation-export-multicopter-record.md)'s R-43): it runs. `gz sim`
  7.7.0 (Garden) starts headless as a server only in the pinned container on Docker Desktop on Windows, with
  nothing set beyond `HEADLESS=1`, at real time: a 10 minute flight takes 10 minutes.
- **Replay drift.** A thrust error of 3 % moves the simulated vehicle about 33 m in 15 s. The
  60 m start, the height band and the 15 s segments are sized for that; a model whose thrust is
  about 4 % low or 8 % high (before drag slows it) cuts segments short, and that is reported
  as the result it is.
  2026-11-26, Task 7 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-32): drag does slow it. On SIH (vertical drag
  1.0 1/s at 1 kg) a +40 % thrust climbs at about 4 m/s at most, about 55 m in 15 s from 60 m:
  no segment of the +40 % replay of `stock-1` was cut.
- **Vertical drag in Gazebo.** The motor model's drag acts across the rotor axis only, so
  `mu_z` has no home there and a Gazebo replay drifts vertically more than an SIH one for the
  same thrust error.
  2026-11-27, Task 7 of plan 3 (the [record](2026-11-25-validation-export-multicopter-record.md)'s "Gazebo, closed loop"): it does. With no vertical
  drag on either side, the fit's drag reads 0 to 0.42 1/s and `thrust_pct` is not moved by it (the
  same vehicle −0.22 and −0.16 %); an export 9.8 % low sinks out of the band after 9.2 to 9.9 s
  in nine segments of ten, where SIH's +40 % vehicle stayed in. A real vehicle on a Gazebo
  export was not flown.
- **The setpoints carry the real flight's disturbances.** In a position-controlled flight the
  attitude setpoints fought the real wind. Replayed without wind the simulated vehicle
  translates differently, which is why only attitude, rate and the vertical speed change are
  compared.
- **Parameter differences between PX4 versions.** A log from 1.14 or 1.16 replayed on 1.15.4:
  the allow-list and `check_params.py` catch names and values that do not apply.
- **Thresholds from one simulator.** The grade and agreement thresholds come from SIH, whose
  noise and physics are simple. The public logs and Gazebo show whether they hold; the record
  says what they showed.
  2026-11-27, Task 7 of plan 3 (the [record](2026-11-25-validation-export-multicopter-record.md)'s R-49): on Gazebo they hold. Its same-vehicle
  floors are under SIH's on every signal but one pitch (0.036 against 0.028 to 0.030; roll rate
  0.169 and 0.063 pooled, against 0.238 to 0.250); per segment one roll rate reaches 0.334 (`gz-replay-same`'s segment 6), the per-segment
  limit as on SIH.
  2026-11-27, Task 10 of plan 3 (the record's R-55): the public logs' replays cannot show it. They fly other
  vehicles' setpoints on SIH's stock quadrotor, with no floor of the same vehicle and no changed one to set a
  threshold between, and no real flight was replayed on a model of its own vehicle (R-54).

## Left to the builder

- The regime thresholds, the grade and verdict thresholds (from the SIH floors), the
  integration scheme of level 2, the low-pass used on both sides.
- The parameter allow-list for `controller.params`.
- The SDF template's sensor and collision details, and the frame conversion's test.
- How `run_sitl.sh` selects the simulator and passes the plan in, as long as the gate's
  existing calls keep working.
- The wording of findings, the manifest and the tables, within the rules above.
- The nominal κ and `maxRotVelocity`, if the x500's are a poor default.
