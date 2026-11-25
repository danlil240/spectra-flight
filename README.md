# spectra-flight

PX4 flight log analysis: an engine that turns a ULog into findings with evidence, and a
Qt 6 app that shows them on [Spectra](https://github.com/danlil240/Spectra) plots.

Status: early development. Design: [docs/design/design.md](docs/design/design.md),
physics model: [docs/design/physics-model.md](docs/design/physics-model.md).

## What works today

- Flight summary: vehicle class, firmware and hardware, flight time, distance, maximum speed,
  altitude and tilt, battery used (all packs) and lowest voltage, plus health findings for
  vibration, accelerometer clipping, estimator resets, GPS quality, RC and data-link loss,
  logging dropouts and parameters changed from default. Repeated log messages are collapsed
  into one timeline event with a count.
- Tuning for multicopters: tracking error for the rate, attitude, velocity and position
  loops; oscillation peaks in the body rates and motor commands; time at motor, torque and
  integrator limits; gyro noise before and after filtering. Findings are grouped by loop under
  Tuning; step responses and spectra are plotted over lag and frequency.
- Step responses (rise time, overshoot and delay, each with its spread, and the curve against
  the fitted model), estimated from the flight's own stick input. What to expect:
  - Attitude: works from ordinary stabilised flight with some stick input.
  - Rate: in Stabilized and Altitude the rate setpoint mostly comes from the attitude loop
    reacting to the measured motion, so the response is separated through the pilot's stick
    (the part of the setpoint the stick explains, `rate.<axis>.step_instrument`). It needs
    stick inputs on that axis. Acro gives the rate loop a direct setpoint. In Position mode and
    missions the setpoint is still used directly, which is biased there, and the curve is
    usually refused (it first moves the wrong way).
  - Velocity and position: rarely measurable from ordinary flight; none of the public test
    logs gives one.
  - A refused measure gives no number and says why (too little input, a stick that explains
    too little of the setpoint, logged too slowly, closed loop, poor fit, a rate response that
    does not settle at its setpoint, dropouts, windows that disagree); the curve is still shown
    when there is one.
- The step-response measure `<loop>.<axis>.overshoot` is a fraction of the gain
  (`<loop>.<axis>.step_gain`, the level the response settles at); the finding's value is the
  same overshoot in %.
- The app: open a log, see the summary and the findings grouped by job, click a finding to
  get its plots at the right time window, a timeline of modes, flights and messages, and a
  signal browser for adding any logged signal to the plot. A form for the vehicle data file,
  and a take-off mass per log.

- Commands, for every vehicle: flight commands against their acknowledgements (accepted,
  refused, unanswered, how long the answer took), and the time in the air the vehicle was not
  in the mode that was asked for, which is what a failsafe looks like. For multicopters also:
  the distance from the position, altitude and velocity setpoints (RMS, worst moment, RMS per
  mode); the offboard setpoint stream (longest gap, rate, largest setpoint step); and speed,
  tilt, climb rate, descent rate and horizontal acceleration against the limits in the
  vehicle's own parameters. What to expect:
  - The logger does not keep every command and acknowledgement. Refusals are counted from the
    acknowledgements; a command with no answer in the log is reported but is not a warning.
  - Requests for information that a ground station repeats are counted apart from flight
    commands: a denied one is normal.
  - The offboard rate is the rate in the log, a lower bound on the rate sent. No public test
    log flies Offboard, so that analyzer is checked on synthetic flights only.
  - Acro and Offboard are left out of the limits: no MPC parameter bounds an attitude or rate
    commanded directly.
- Check files: the limits behind every warning and failure are checks in a YAML file, not
  constants in the code. A built-in set runs by default; a file of your own tightens, relaxes
  or adds limits and gates a pipeline through the exit code. See "Check files" below.
- Drag, for multicopters: EKF2's drag coefficients (`EKF2_BCOEF_X`, `EKF2_BCOEF_Y`,
  `EKF2_MCOEF`) and the wind, fitted from a flight, graded, and proposed as `param set` lines.
  See "Drag (multicopter)" below.
- Vehicle model, for multicopters: thrust per kg at full command, the thrust curve, the motor
  delay and lag, the roll, pitch and yaw control effectiveness and damping, and with a mass
  the thrust in newtons and the inertia, each with an interval and a grade; per log in
  `analyze` (job `model`, with `THR_MDL_FAC` and `MPC_THR_HOVER` proposals), and as a model
  file from one or more logs with `spectra-flight model`. Proven on PX4 SIH, with limits: see
  "Vehicle model (multicopter)" below.
- Validation of a vehicle model on flights or parts of flights it was not fitted on: the
  `model` command leaves spans or whole logs out of the fit, and `spectra-flight validate` (or
  `analyze --model`) scores the model on them per axis and kind of flying, graded A to none.
  See "Validation (multicopter)" below.

## What does not work yet

The drag power curve, vertical drag, export of the vehicle model (SIH, Gazebo) and a
closed-loop comparison of real and simulated flights, crash investigation, fixed-wing and VTOL analyzers, and the HTML report. The
vehicle model needs the rate setpoints in the log to fit the roll, pitch and yaw without the
bias the rate loop's feedback of sensor noise gives; without them those parts grade C at best
(see its section). Logs from fixed-wing and
VTOL vehicles get the flight summary only; the tuning analyzers report themselves as not
applicable.

## Logging for tuning

The default logging profile records the loops at about 50 Hz, too slowly for oscillations or
a step response. Set `SDLOG_PROFILE` to 273 (default, bit 4 high rate, and bit 8 raw gyro
FIFO) before the flight; bit 4 alone (value 17 with the default) gives everything except the
noise analysis, which needs the raw gyro. Fly with some stick input on each axis (windows
without it are not used for the step response), and with sharp inputs or in Acro for the
rate step. The raw gyro FIFO is heavy: with an 8 kHz IMU
the logger can drop data hundreds of times a flight, and the analyses need unbroken stretches
(1.5 s for a rate step, 1 s for a spectrum), so check the logging-dropouts finding.

## Command line

```
spectra-flight analyze LOG [--checks FILE] [--out DIR] [--vehicle FILE] [--mass-kg KG]
                       [--model FILE] [--quiet | --progress-json]
spectra-flight measures [LOG]
spectra-flight model LOG [LOG ...] --out FILE [--vehicle FILE] [--mass-kg KG]
                     [--holdout-every N] [--holdout-log LOG ...] [--quiet]
spectra-flight validate MODEL LOG [LOG ...] [--vehicle FILE] [--out FILE] [--quiet]
```

`model` is described under "Vehicle model (multicopter)", `validate` and `--model` under
"Validation (multicopter)".

Reads the ULog `LOG`, runs the analyzers and prints a table of the summary and the findings.
It writes `<log name>.results.json` (the findings, plots, measures, summary and timeline
events) and, when there are derived signals, `<log name>.results.derived.npz` beside it, into
`DIR` (default: the log's folder). `--quiet` prints only the path of the results file.
`--progress-json` prints one JSON object per line, progress first and `{"done": path}` last;
the app uses this. Nothing is sent over the network.

Exit codes:

- 0: the analysis finished and no finding failed.
- 1: the analysis finished and at least one finding has level `fail`: a check of level `fail`
  does not hold.
- 2: usage or input error, such as a missing or unreadable log, or a check file that is not
  valid.
- 3: internal error.

## Check files

A check names a measure, a limit and the level a finding takes when the limit does not hold.
Keep the file beside the vehicle's parameters and pass it with `--checks`:

```yaml
vehicle: quad_x500        # optional, shown with the results
defaults: extend          # extend (default): the built-in checks run too; replace: only these
checks:
  - name: Roll rate overshoot
    measure: rate.roll.overshoot
    max: 0.20             # in the measure's unit; `min` works the same way
    level: fail           # fail (default) or warning
  - name: Roll step response was measured
    measure: rate.roll.overshoot
    required: true        # a flight that did not give the measure breaks the check
```

- `spectra-flight measures` lists every measure with its unit and what its `when` may select
  (below). `spectra-flight measures LOG`
  adds its value on that log, or "not measured".
- A check (without `when`) on a measure the built-in file also checks replaces the built-in
  one, so a limit is relaxed by restating it. The built-in checks are in
  [`engine/checks_default.yaml`](src/spectra_flight/engine/checks_default.yaml), each with the
  source of its limit.
- A check sets the level and the limit of the finding that shows its measure. A check on a
  measure no finding shows gets a row of its own. A finding that is compared with nothing is
  `info`.
- A measure the flight did not give is "not measured" and breaks no check, unless the check
  says `required: true`.
- A file with an unknown key, an unknown measure or a limit that is not a number is refused
  (exit code 2) with the file, the check and the reason.
- Only a check of level `fail` changes the exit code. All the built-in checks are warnings
  except vibration above 60 m/s².
- The limits on speed, tilt, climb and descent are ratios: the largest value in the air over
  the parameter that limits it, allowed up to 1.1. The finding shows the value in its own
  unit and the limit as 1.1 times the parameter.

### Holding a check over part of the flight: `when`

```yaml
checks:
  - name: Roll overshoot while hovering in Position mode
    measure: rate.roll.overshoot
    max: 0.15
    when: mode == POSITION
    min_duration_s: 20    # less selected time than this: not measured
  - name: Commands sent on the ground
    measure: commands.sent_count
    max: 4
    when: in_air == false
```

`when` is one or more conditions joined by `and` (no `or`, `not` or parentheses):

| Name | Kind | Meaning |
|---|---|---|
| `mode` | span | the flight mode flown: `==`, `!=` or `in [MISSION, HOLD]` |
| `in_air` | span | `==` or `!=` with `true` or `false`; not in the air only for the event measures |
| `speed_setpoint` | sample | horizontal speed asked for (`trajectory_setpoint` velocity), m/s |
| `speed` | sample | horizontal ground speed, m/s |
| `height_m` | sample | height above the takeoff point, m |
| `climb_setpoint` | sample | vertical speed asked for (`trajectory_setpoint` velocity), m/s, up positive |

`speed_setpoint` and `climb_setpoint` are the demand: what the sticks, the mission or the
offboard stream ask of the position controller. They are not the controller's own velocity
setpoint (`vehicle_local_position_setpoint`), which adds its correction of the position error,
so a condition on them does not cut off the error a hover check measures. PX4 leaves the
demand's velocity unset where it asks for a position only, in Hold and in a position-only
offboard stream; that time is never selected by these names (the check is "not measured",
with that reason), so select Hold and position-only offboard with `mode ==` alone.

Sample names compare with `== != < <= > >=` and a number. Modes are PX4's `nav_state` names
(`POSCTL`, `ALTCTL`, `AUTO_MISSION`, `OFFBOARD`, ...) or `POSITION`, `ALTITUDE`, `STABILIZED`,
`MISSION`, `HOLD`, `LOITER`, `RTL`, `LAND`, `TAKEOFF`.

What a measure takes is its selection kind, the `selection` column of
`spectra-flight measures`:

- `flight`: no `when` (the `summary.*` numbers).
- `mode`: span conditions within the air time (the tuning measures, mode mismatch, offboard,
  limits).
- `sample`: span and sample conditions (the setpoint-response measures
  `commands.position.*`, `commands.altitude_*`, `commands.velocity.*`).
- `event`: span conditions over the whole log, `in_air == false` included, so commands on the
  ground count (`commands.sent_count` and the other command counts).

A check with `when` is evaluated by running the analyzers again on the selected time only. It
gets a finding of its own, named after the check, with the value over the selection and the
selected seconds; the whole-flight finding of the same measure, and the checks on it, are not
changed, and a built-in check on the measure still runs. A selection that matches nothing,
holds less than `min_duration_s` (default 0), or gives the analyzer too little to measure is
"not measured" with the reason, never a pass; with `required: true` it takes the check's
level. The report lists each such check with `over <when> (<seconds> s)`, and its row in the
results file's `checks.results` has `when` and `selected_s`.

[`examples/pipeline`](examples/pipeline) gates a simulation run on a log with a check file.
[`examples/sitl-gate`](examples/sitl-gate) does it end to end: it flies a scripted flight in
PX4 SIH in the PX4 development container (Docker), with a parameter file applied, and checks
the log with `when`-selected checks on the hover, the mission and the rate loops. Stock
parameters pass; tripled rate gains or a third of the position gain fail, and the tests marked
`sitllog` keep it so on its logs (`spike/sitl-logs/` or `SPECTRA_FLIGHT_SITL_LOGS`; skipped
when absent).

## Drag (multicopter)

```
spectra-flight analyze LOG [--vehicle FILE] [--mass-kg KG]
```

Fits EKF2's multirotor drag model to the flight: per body axis x and y, the ballistic
coefficient (`EKF2_BCOEF_X`, `EKF2_BCOEF_Y`, kg/m²) and the momentum drag coefficient
(`EKF2_MCOEF`, 1/s), in the form EKF2 uses them, with one steady wind and the accelerometer
biases solved together with them. Each coefficient has a 95 % interval. The form is PX4
v1.15.4's (`drag_fusion.cpp`): the speed is the 3D body airspeed, and with both BCOEF set EKF2
blends them by the direction of the air in the body x-y plane, so the fit does too.

What to fly: straight legs at several speeds, out and back on two perpendicular lines, at
several headings (or with sideways legs too), so the air moves along both body axes, on a calm
day, above 10 m. The headings also let the wind be told from accelerometer bias. A nose-first
flight puts all the air on body x: body y is then not flown and the drag is not measured.
Grade A needs an airspeed of 8 m/s along each body axis (95th percentile); under 3 m/s along
either, that axis was not flown. A flight that cannot support a fit gives one finding, "Drag
not measured", with the reason and what to fly.

`--vehicle FILE` names a YAML file of the vehicle's physical data; every field is optional.
With the mass, the body drag findings add the drag area CdA and the drag in N at 5 and
10 m/s; with the reference areas, the drag coefficient Cd. `--mass-kg` gives the take-off mass
of this flight and overrides the file's.

```yaml
vehicle: quad_x500
type: multicopter
mass_kg: 2.10
reference_area_m2: {front: 0.045, side: 0.050, top: 0.110}
propulsion:
  rotor_count: 4
  prop_diameter_m: 0.254   # sets the height above which samples count
```

The fit's grade is A, B or C, the worst of its parts: the airspeed reached along the worse
body axis, how the wind was handled, the width of the intervals, the residual, the air
density source and the accelerometer source. The "Drag fit" finding names the part that set
it, and the CLI report shows the grade beside every drag number.

- The wind and a constant accelerometer bias look the same while the vehicle keeps one
  heading. With too little change of heading the wind is "not separated from sensor bias":
  the fit solves one offset per axis in place of both, the coefficients still come from how
  the drag changes with speed, and the grade is at most C.
- A body axis flown too slowly to show drag that grows with the square of the airspeed is
  "not resolved at the speeds flown (above N kg/m²)". It does not lower the grade. Nor does
  one whose whole BCOEF interval lies above 200 kg/m², the largest `EKF2_BCOEF_X|Y`: that drag
  is below what EKF2 can represent, and it is "not resolved for EKF2".

The "Tilt cross-check" finding compares the fit's drag with the drag the attitude shows. In
steady level flight the thrust is along body z, so the body x, y specific force is all drag
and equals gravity's body x, y component, −g·R_bn[2, 0:2] (g·sin(tilt) in size), which does
not use the accelerometer. The fit's drag (less its bias) is projected on it, signed, per
steady sample; the agreement is the median less 1, in %, with a 95 % interval. It is a warning
when the interval excludes 0 and they differ by more than 20 %: the accelerometer scale or the
fit is off. It needs 60 s of steady level flight.

At grade A or B the report lists the proposed values after the findings, ready to paste into
the PX4 console (the MAVLink shell, or the MAVLink Console in QGroundControl), after a comment
line with the grade and one for each value that is not simply the fit's:

```
Proposed parameters
# From the drag fit, grade B.
# EKF2_BCOEF_Y is its upper limit, 200: the body y drag was not resolved at the speeds flown (above 833 kg/m²).
param set EKF2_BCOEF_X 40
param set EKF2_BCOEF_Y 200
param set EKF2_MCOEF 0.15
param set EKF2_DRAG_CTRL 1
```

BCOEF is given to 3 significant figures and MCOEF to 2, each within the range PX4 accepts;
an unresolved BCOEF is proposed at its upper limit, 200. The notes are also in the results
file, under `proposal_notes`. `EKF2_DRAG_CTRL 1` turns drag fusion
on, so EKF2 estimates the wind from these coefficients. The "EKF2 drag parameters" finding
shows the proposal next to the values the log flew with. It is a warning when drag fusion was
on and a flown value is more than a factor of 2 from the proposal (an unresolved BCOEF: when
the flown value is under half the bound), since that skews the wind EKF2 estimates. At grade C
nothing is proposed, and the finding says why. The proposals are also in the results file,
under `proposals`.

## Vehicle model (multicopter)

```
spectra-flight analyze LOG [--vehicle FILE] [--mass-kg KG]
spectra-flight model LOG [LOG ...] --out FILE [--vehicle FILE] [--mass-kg KG]
                     [--holdout-every N] [--holdout-log LOG ...] [--quiet]
```

Identifies what the vehicle is, physically, from its flight logs: the reduced-form model the
[physics model](docs/design/physics-model.md) names for thin data
([design](docs/design/2026-11-22-vehicle-model-multicopter.md)). The input is the ESC command
(`actuator_motors`, undone through the logged `THR_MDL_FAC`), not rotor speed, which logs
almost never hold.

- **Thrust**: one rotor's thrust at full command per kg of the vehicle (`T_max/m`), the thrust
  curve `f(u) = (1 − a)·u + a·u²` (PX4's `THR_MDL_FAC` form) and a battery voltage exponent
  `c`; the body z drag, so the thrust is not biased. No thrust offset is fitted.
- **Motor response**: a delay then a first-order lag; their sum always, the two apart only
  when the flight fixes each to within 10 ms.
- **Roll, pitch, yaw**: control effectiveness (`T_max/I_xx` and `T_max/I_yy` per metre of
  arm, `T_max·κ/I_zz`), rate damping (1/s) and a per-flight trim.
- **With a mass** (`mass_kg` in the vehicle file, or `--mass-kg`): `T_max` in newtons and
  the roll and pitch inertia; **with `torque_to_thrust_m`** (κ, from a thrust stand) also the
  yaw inertia. A measured inertia in the vehicle file (`inertia_kg_m2`) is checked against the
  identified one instead (a warning over 20 % apart).

Every coefficient has a 90 % interval (a block bootstrap), a grade (A, B, C from the
interval's width and the channel's R²; none when not determined) and a source. A part the
flight did not excite is "not determined" with what to fly for it. A negative damping is not
physical and grades none.

**Closed loop.** The rate controller turns gyro noise into motor commands, so the noise in the
measured angular acceleration is correlated with the torque the commands predict, and a least
squares fit comes out low on the effectiveness, the damping and the motor lag (on SIH up to
15 %, 54 % and 17 ms, at grade A or B: an interval covers the fit's scatter, not a bias). The
roll, pitch and yaw are therefore fitted by instrumental variables: the logged rate setpoints
(`vehicle_rates_setpoint`), which drive the loop but which the noise does not, delayed 0.10 to
0.20 s (a setpoint the attitude loop computed from the noisy attitude carries some noise of
its own near the sample). The findings say so, with the instruments' first-stage F. Without
the setpoints in the log, or with too weak a link to the motion (first-stage F under 100, as
on most axes of gentle Position-mode flights: fly stick doublets), an axis falls back to least
squares and its effectiveness and damping, and the motor delay and lag, say "closed-loop bias
possible" and grade C at best. The effectiveness and damping of an axis the fit explains
worse than its mean (R² below 0) grade none.

What it needs:

- **High-rate logging**: `actuator_motors` and `vehicle_angular_velocity` at 100 Hz or more
  (`SDLOG_PROFILE` bit 4, high rate, or bit 3, system identification). At the default 10 Hz
  only the thrust balance is fitted; motor response, effectiveness and damping are not
  determined.
- **A flight that excites it**: doublets on each axis (Stabilized, Acro or Offboard rates) and
  hard climbs and descents. A hover or a gentle mission gives the thrust and little else; the
  thrust curve's `a` needs the summed command to span 0.4 of its range per rotor, else it is
  held at the flown `THR_MDL_FAC`.
- **The mass** for anything in newtons or kg·m².
- **The rotor positions**: the log's `CA_ROTORn_PX/PY` (PX4's allocation geometry), unless
  the vehicle file gives `propulsion.rotor_positions_m` (body FRD, metres, PX4's rotor order).
  The allocation geometry is often not the physical one (SIH allocates with rotors at ±1 m
  and flies 0.2 m arms), and the inertia scales with it; the Roll, Pitch and Yaw model
  findings say which was used. Positions, spins or an order that do not match the motors give
  a negative effectiveness: it grades none and a Rotor geometry check warns.
- **κ** (`propulsion.torque_to_thrust_m`) for the yaw inertia.

```yaml
vehicle: quad_x500
type: multicopter
mass_kg: 2.10
propulsion:
  rotor_count: 4
  rotor_positions_m: [[0.175, 0.175], [-0.175, -0.175], [0.175, -0.175], [-0.175, 0.175]]
  torque_to_thrust_m: 0.016
inertia_kg_m2: {xx: 0.021, yy: 0.022, zz: 0.040}   # optional: measured, to check against
```

**In `analyze`** the job `model` gives the findings Thrust, Motor response, Roll, Pitch and
Yaw model, and a hover cross-check: the model's hover command against PX4's own
`hover_thrust_estimate` (a warning over 10 % apart), the one check of honesty a log without
known truth allows. Plots of measured against predicted angular acceleration and body z
specific force follow the timeline. To keep `analyze` quick it fits at most 240 s of the
flight (the 20 s windows with the most motor activity) at 100 Hz; the finding says so. The
results file holds every coefficient in its `model` block. At grade A or B it proposes
`THR_MDL_FAC` (the thrust curve's `a`) and `MPC_THR_HOVER` (the hover thrust demand), with a
note when the flown value differs.

**`spectra-flight model`** fits all the logs together (shared coefficients, a trim per
flight; one mass for all of them) at the full rate, with no time limit, and writes the model
file: YAML, `format: spectra-flight-model`, `version: 2` (version 1 files still read), with
each coefficient's value, interval, grade, source and note, the flights (with the SHA-256 of
each log, its `THR_MDL_FAC` and the spans held out of the fit), the rotor
geometry, the drag job's coefficients when a log graded A or B, and what is not modelled. With
two or more logs it also fits each alone and warns when one disagrees with the joint fit
beyond both intervals. It prints its progress (each log loaded and fitted) on stderr unless
`--quiet`, and will not write over one of its logs. Exit codes: 0 written (also when nothing
could be determined; it says so), 2 a log, vehicle file or option that cannot be used (an
`--out` that is one of the logs too), 3 an internal error.

```yaml
format: spectra-flight-model
version: 2
vehicle: sih_quadx_stock
type: multicopter
coefficients:
  thrust_per_kg: {value: 4.99279, interval: [4.97697, 5.00664], unit: m/s^2, grade: C, source: identified}
  lag_total: {value: 0.0501118, interval: [0.0483848, 0.0517048], unit: s, grade: C, source: identified}
  eff_z: {value: 3.35225, interval: [3.29699, 3.38805], unit: rad/s^2, grade: A, source: identified}
  # ...
```

**Proven on PX4 SIH** (`examples/sitl-gate`, `fly.py --pattern model`, stock and changed
`SIH_*` values; the numbers are in the
[record](docs/design/2026-11-22-vehicle-model-multicopter-record.md)). The limits it showed:

- **Sensor noise fed back through the rate loop** biased the least squares fit low (SIH's
  gyro noise is large, 0.14, 0.07, 0.03 rad/s per sample: pitch effectiveness 9 to 15 % low,
  damping 14 to 54 %, delay plus lag 3 to 17 ms short). With the instrumental variables every
  acceptance check passes on both runs, in `analyze` and in the model file: thrust per kg and
  effectiveness within 4 %, inertia within 4 %, damping within 8 %, delay plus lag within
  4 ms, as the same samples fitted on SIH's noise-free ground truth give. The price is lower
  grades (mostly B and C on SIH where least squares gave A and B): the residual keeps the
  noise least squares fitted away, so the R² is lower.
- **`μ_z` comes out 6 to 14 % low on SIH**: the body z velocity is the estimator's, whose
  error (0.18 m/s rms against SIH's ground truth) attenuates it; with the ground truth it is
  within 3 %.
- **The thrust grades C on SIH's stock run**: `vehicle_acceleration` is logged at 20 Hz with
  SIH's large accelerometer noise, so the body z channel's R² is 0.5 to 0.6, about B's 0.6,
  although the thrust per kg is within 0.2 %. The changed run's `analyze` reaches B (R² 0.61)
  and proposes its `MPC_THR_HOVER`, SIH's own hover command.
- **Not modelled**: rotor inertia, asymmetric motor response, inflow, ground effect, gyroscopic
  terms, products of inertia, the battery, rotor aerodynamics beyond the reduced form. The
  model file lists them.

## Validation (multicopter)

```
spectra-flight model LOG [LOG ...] --out MODEL [--vehicle FILE] [--holdout-every N] [--holdout-log LOG ...]
spectra-flight validate MODEL LOG [LOG ...] [--vehicle FILE] [--out FILE] [--quiet]
spectra-flight analyze LOG --model MODEL [--vehicle FILE]
```

How well does a vehicle model predict a flight it was not fitted on? Measured per axis and per
kind of flying, before the model is used anywhere
([design](docs/design/2026-11-25-validation-export-multicopter.md)).

**Holding data out of the fit.** Most vehicles have one log, so the hold-out can be inside it:
`--holdout-every N` (N of 2 or more) cuts each log's in-air time into consecutive 20 s blocks
and leaves every Nth out of the fit (the Nth, 2Nth, and so on: interleaved, so the held-out
data spans the same battery and the same kinds of flying as the rest), with 0.1 s more on each
side. `--holdout-log LOG` (repeatable) keeps a whole log out; it need not be among the fitted
LOGs. The model file records both under each flight's `holdout_s`, and a log held out whole
as `fitted: false`. A log too short for one block at that N warns that nothing of it is held
out, and one log given twice (one SHA-256, under two names) is refused.

**`spectra-flight validate`** scores every LOG against the model file: the held-out spans of a
log the model was fitted on (matched by SHA-256), the whole of a log it never saw, and the
whole of a log it was fitted on with nothing held out, marked **in-sample** and graded C at
best. A new flight's trims and battery reference voltage are taken from that flight, and the
output says so. The scored samples are cut into 1 s windows, each labelled aggressive, climb or
descent, forward, hover or other, and scored at two levels:

- **level 1**: the angular acceleration and body z specific force the model predicts from the
  motor commands, against the measured;
- **level 2**: the model integrated over the window from the measured rate at its start,
  against the measured rate (roll, pitch, yaw).

Thrust is published as its bias and its level 1 error.

Roll, pitch and yaw are graded on the level 2 error over the RMS of the measured rate's change
in its windows (0 is perfect, 1 no better than standing still); thrust on its **bias**, the mean
predicted minus measured specific force over the mean measured (positive: the model has more
thrust than was flown), which a simulator's hover depends on; drag (when the model has it) on
level 1 with the wind solved on the scored samples, over the body axes the air moved along: by
the drag job's own rule, an axis whose air speed (95th percentile) stays under 3 m/s was not
flown, so a flight where neither was is "not excited" for the drag (no grade, no warning), and
one flown along a single axis is scored on that axis.

| Grade | roll, pitch, yaw | thrust bias | drag |
|---|---|---|---|
| A | ≤ 0.1 | ≤ 2 % | ≤ 0.2 |
| B | ≤ 0.2 | ≤ 5 % | ≤ 0.4 |
| C | ≤ 0.3 | ≤ 10 % | ≤ 0.7 |

The roll, pitch and yaw error is about the relative error of the model's gain (a 20 % wrong
effectiveness scores about 0.19), so A, B and C read "about 10, 20, 30 % off". A log the model
was fitted on, with nothing held out, is capped at C, so there an error over 0.3 grades none;
so is a log that cannot be matched to the model's flights (one `analyze` cannot hash), which
may be one. Every score says whether it is on data the fit saw (`in_sample`, in the validation
file and the results file).
The drag's limits are the design's starting values, not yet checked against a flight.

A regime with fewer than 10 windows is "too few windows", and an axis whose rate barely moves
"not excited": neither is graded. A missing damping, lag or body z drag (`mu_z`) is taken as 0
and the axis says so ("damping taken as 0", "lag taken as 0", "body z drag taken as 0"); a
missing effectiveness or thrust per kg leaves its axis not scored. The windows of all the logs are pooled into one
table (axis by regime), printed and written to `MODEL.validation.json` beside the model (or
`--out`) with each log's own scores and scope; in-sample logs stay out of the pool when another
log is not. A log of another vehicle (other rotor positions) is refused, and so is the same log
given twice. Exit codes: 0 written (a bad score is not an exit code: check files are for that),
2 a log, model file, vehicle file or option that cannot be used, 3 an internal error.

```
Validation: spike/sitl-logs/stock.model.validation.json
Scope: holdout (2 logs; the pooled scores are on data the fit did not see)

  axis    regime         windows  error   level 1  grade  note
  roll    all            561      0.147   0.444    B
  roll    climb descent  24       0.328   0.611    none
  roll    forward        1        0.437   0.614    none   too few windows (1)
  ...
```

**`analyze LOG --model MODEL`** runs the same scoring on the one log as the job `validation`:
the findings Roll, Pitch, Yaw, Thrust and Drag prediction (a warning when an axis grades none
while the model's own coefficient for it graded A or B; for the drag, the best graded of
`mcoef`, `bcoef_x` and `bcoef_y`) and What was scored; each rotational finding also gives how
far the measured rate moved (the level 2 reference), to tell a wrong model from an axis that
barely moved; plots of measured against predicted over time with a bottom "scored" panel
marking the scored spans; the measures
`validation.{roll,pitch,yaw}_error`, `validation.{roll,pitch,yaw}_accel_error`,
`validation.thrust_bias_pct`, `validation.thrust_error`, `validation.drag_error`,
`validation.windows` and `validation.in_sample` (1 when the scores are on data the fit saw: a
check of `max: 0` requires a hold-out) for check files; and a `validation` block in the results file. Give the
same `--vehicle` as for the fit: the rotor positions must match the model's.

**Proven on PX4 SIH** (the numbers are in the
[record](docs/design/2026-11-25-validation-export-multicopter-record.md)). The model of the
stock vehicle grades A or B on roll, pitch and yaw on the gate's three stock flights and the
weak-position-gain flight, C on roll and pitch with tripled rate gains, and its thrust A or B
(its fitted vertical drag is 13 % low). The model of a vehicle with 40 % more thrust, 12 to 30 %
less effectiveness and a 30 ms longer lag grades none on all four over all windows of the same
flights, one case on the C limit (roll, 0.2998). The limits it showed:

- **Sensor noise sets most of the floor.** SIH's gyro noise, through the fit's 8 Hz band, is
  0.035, 0.019 and 0.007 rad/s on roll, pitch and yaw. On the stock-gain flights a right
  model's level 2 error (0.04 to 0.15) is that noise over how much the rate moves: 0.02 to
  0.06 with SIH's noise-free rates (checked on `stock-1` and the two models' hold-outs). With
  tripled rate gains it is 0.26 logged and still 0.15 to 0.18 noise-free: a model miss there,
  not explained yet. Where the rate moves little (the
  stock model's hold-out holds roll at 2.5 times its noise) the right model grades none: 0.44,
  against 0.05 noise-free. Level 1's error is 0.3 to 0.8 for the right model on SIH: the noise
  in the measured angular acceleration.
- **One table for every axis and regime.** Roll separates narrowly (the right model 0.26 at
  worst per flight, the changed one 0.30 at best): its effectiveness changed least. Per regime
  the changed model still grades C in some sets (roll in "other", yaw in hover), and on roll
  its regimes overlap the right model's.
- **A model without its lag scores badly**, and says "lag taken as 0": fitted with
  `--holdout-every 4`, the stock SIH run's lag came out not determined (fitted every 5th block,
  it is 50 ms, SIH's).

## App

```
spectra-flight-app [LOG]
```

Opens the window, and `LOG` when one is given. A log can also be opened with File > Open
(Ctrl+O) or by dropping a `.ulg` file on the window. The analysis runs in a separate process;
the app only displays what the results file holds.

File > Checks file... chooses a check file; the app remembers it and analyses every log with
it until File > Use default checks. Results are cached per check file.

File > Vehicle file... chooses a vehicle data file the same way (File > No vehicle file
stops using it). File > Edit vehicle file... opens a form with every field and its unit,
checked as it is typed by the same rules as `--vehicle`; it opens an existing file or makes a
new one, and saves YAML. A file saved from the form becomes the vehicle file and the open log
is analysed again. The form does not keep comments in a hand-written file, and asks before
overwriting one that has them. File > Mass for this log... gives the open log its own
take-off mass, like `--mass-kg`, for a flight with a different payload or battery; the app
remembers it per log file. Results are cached per vehicle file and per mass, and the status
bar names the vehicle file and a mass given for the log.

The app needs Spectra's Python package and embed library. Until a wheel with the embed
library is published, point `SPECTRA_ROOT` at a Spectra source checkout that has been built
(default: `../Spectra`, library at `<root>/build-win/spectra_embed.dll` or
`<root>/build/libspectra_embed.so`). `SPECTRA_EMBED_LIB` names the embed library file when it
is somewhere else. When Spectra cannot be found the app shows a message and exits with
code 3.

Results are cached per user, so reopening a log is instant. The cache folder is the
application's cache location (on Windows
`%LOCALAPPDATA%\spectra-flight\spectra-flight\cache\results\`), one folder per log, keyed by
file name, size and modification time. While the version is a development version
(`0.1.0.dev0`) the key also includes a fingerprint of the engine sources, so an engine change
is not hidden by stale results. File > Re-analyse (F5) runs the analysis again for the open
log and ignores the cache.

## Development setup

```
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[app,dev]"     # Linux: .venv/bin/python
.venv/Scripts/python -m pytest
.venv/Scripts/python -m ruff check src tests
```

The app tests are marked `gui` and run with `QT_QPA_PLATFORM=offscreen` (the test setup sets
it), so they open no windows; they are skipped when Spectra cannot be loaded.

Tests marked `reallog` use public PX4 logs from Flight Review; put them in `spike/logs/` or
set `SPECTRA_FLIGHT_TEST_LOGS`. They are skipped when the logs are absent.
