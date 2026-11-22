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

## What does not work yet

The drag power curve, vertical drag, the identified vehicle model, crash
investigation, fixed-wing and VTOL analyzers, and the HTML report. Logs from fixed-wing and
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
spectra-flight analyze LOG [--checks FILE] [--out DIR] [--quiet | --progress-json]
spectra-flight measures [LOG]
```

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
