# Vehicle model, multicopter: design

2026-11-22. The next step in the [main design's](design.md) order of work, after drag:
"Thrust and torque curves, inertia, motor response and delays, each with uncertainty and
source. Model file. Tested first on simulated logs where the true values are known." Daniel
asked for the milestone to be planned and chose to skip the questions ("just dive in"), so
every call below is Claude's and says so where it is not already in the main design or the
[physics model](physics-model.md).

## Intent

Answer "what is this vehicle, physically?" from its flight logs: how much thrust a motor
command makes, how fast the motors follow, how hard each axis is to rotate, and how the air
damps it. The answer goes into one versioned model file per vehicle, each number with its
interval, its source and the flights behind it. The next milestone (validation and export)
replays held-out flights through this file and turns it into SIH, Gazebo and Sphera models;
crash investigation later uses the gap between the model and a flight. So the file has to be
honest first and complete second: a number the flights cannot support is marked "not
determined" with what would determine it, never filled with a confident guess.

## What the logs showed first

Checked on the seven public logs in `spike/logs` and the SIH runs in `spike/sitl-logs`
before designing.

- **Rotor speed is almost never logged.** One public log (the octorotor `34d336ff`) has
  `esc_status` rpm, at 7 Hz. `DSHOT_TEL_CFG` is 0 in all. The model's input is therefore the
  motor command (`actuator_motors.control[i]`, 0 to 1), not rotor speed.
- **Motor commands are usually fast.** Five of the seven public logs and every SIH run log
  `actuator_motors` and `vehicle_angular_velocity` at 250 to 800 Hz (the high-rate and
  default-plus-rate logging profiles). The 21-minute quad `47d788e6` logs motors at 10 Hz:
  enough for a steady thrust balance, not for motor dynamics.
- **Every log carries the autopilot's angular acceleration** (`vehicle_angular_velocity.
  xyz_derivative[3]`) and the filter it passed through (`IMU_DGYRO_CUTOFF`, 15 to 30 Hz
  here), the rotor geometry PX4 allocates with (`CA_ROTOR_COUNT`, `CA_ROTORn_PX/PY/PZ`,
  `CA_ROTORn_KM`), `THR_MDL_FAC` (0 in all seven) and `MPC_THR_HOVER`, and most carry
  `hover_thrust_estimate`.
- **Battery current is in three of the seven**; SIH has none (−1).
- **SIH's truth is in its parameters.** PX4 v1.15.4 SIH, multicopter: thrust per motor
  `SIH_T_MAX · u` (linear in the command), roll and pitch moments `SIH_L_ROLL · SIH_T_MAX`
  and `SIH_L_PITCH · SIH_T_MAX` per unit command difference, yaw `SIH_Q_MAX` per unit,
  first-order motor lag `SIH_T_TAU`, linear drag `−SIH_KDV · v` on the inertial velocity and
  angular damping `−SIH_KDW · ω`. Stock: `T_MAX 5 N`, `L_ROLL = L_PITCH = 0.2 m`,
  `Q_MAX 0.1 N·m`, `IXX = IYY 0.025`, `IZZ 0.03 kg·m²`, `T_TAU 0.05 s`, `KDV 1`,
  `KDW 0.025`, `MASS 1 kg`.
- **SIH's allocation geometry is not its physics.** The stock SIH airframe allocates with
  rotors at `(±1, ±1) m`, while the simulated arm is 0.2 m. The log's rotor positions shape
  the fit correctly but scale any inertia derived from them. Real airframes usually enter the
  real geometry, but nothing in a log proves it.
- **A throwaway regression on the stock SIH run** (`stock-1`, gentle position-mode flying)
  shows what the method can do:
  - raw `xyz_derivative` against lagged motor torques: R² 0.07 to 0.28, gains 47, 38, 81
    against the true 40, 40, 67 rad/s² per unit;
  - the same with the logged derivative filter applied to the prediction and one common
    8 Hz low-pass on both sides: R² 0.76 to 0.93, roll and pitch 38.2 and 36.8 (4 to 8 % low),
    yaw 66.9 (0.4 %), damping 0.72, 0.86, 0.83 /s against 1.0, 1.0, 0.83;
  - motor lag plus delay came out 50 ms in total (0.03 + 0.02), the true lag being 0.05 s:
    gentle flying fixes the sum, not the split;
  - thrust per kg from body-z specific force against the summed commands: 4.44 m/s² per unit
    (11 % low); with a body-z drag term 4.96 (1 % low) and drag 0.96 /s against 1.0. With a
    free constant as well, 3.2: the command range was too narrow (Σu from 1.69 to 2.48) to
    separate an offset from a slope.

## Goals

- Identify, from one or several multicopter logs, the reduced form the physics model's
  "Limits of the model" table names for thin data:
  - **Thrust:** per-rotor thrust per unit mass at full command, `T_max/m`, with the thrust
    curve shape `a` of PX4's `THR_MDL_FAC` form, `f(u) = (1 − a)·u + a·u²`, and a battery
    voltage exponent `c`, `T_i = T_max · f(ū_i) · (V/V_ref)^c`.
  - **Motor response:** a first-order lag `τ_m` after a transport delay `τ_d`, from command
    `u` to the effective command `ū`, with their sum reported apart from the split.
  - **Control effectiveness:** roll and pitch `T_max/I_xx`, `T_max/I_yy` per metre of arm,
    and yaw `T_max·κ/I_zz`, κ being the rotor torque-to-thrust ratio in metres.
  - **Damping:** rotational damping per axis, `D_1/I` in 1/s.
  - **Speed stability** (2026-12-14): roll and pitch acceleration per m/s of body y and body x
    air velocity, in rad/s² per m/s ("Model and fit" below).
  - **Body z drag:** linear, in 1/s, needed for an unbiased thrust (above).
- **With mass** (the vehicle file or `--mass-kg`): `T_max` in newtons, and roll and pitch
  inertia when the rotor positions are trusted. **With a measured κ or yaw inertia** in the
  vehicle file: the other one.
- **Every coefficient** carries a 90 % interval, a grade, a source (identified, measured,
  vehicle file, log parameter, default, not determined) and the flights it came from. A
  coefficient that is not determined says which measurement or manoeuvre would determine it.
- **A model file** per vehicle, written by a new `spectra-flight model` command from one or
  more logs. It also carries the drag coefficients of the drag job and the rotor geometry.
- **Per-log findings** in a new `model` job: the identified parts with their grades, how
  much the flight excited each part and what to fly for the rest, predicted against measured
  angular acceleration and body-z specific force, and a hover cross-check against PX4's own
  `hover_thrust_estimate`.
- **Proposals**, as the drag job proposes `EKF2_*`: `THR_MDL_FAC` and `MPC_THR_HOVER`, at
  grade A or B only.
- **Proof** on synthetic logs with known coefficients (including `a > 0`, a voltage
  exponent, separate lag and delay) and on SIH runs with stock and changed `SIH_*` values.

## Non-goals

- Rotor speed as an input (ESC telemetry): the data is almost never there. The fit takes
  rotor speed later as a richer input when it is logged at 50 Hz or more.
- The full physics model's rotor aerodynamics (`C_T(J, μ)`, in-plane force, flapping),
  inflow, ground effect, rotor inertia and gyroscopic terms, asymmetric motor rise and fall
  times, products of inertia, and the centre of gravity beyond a per-flight trim torque.
  These stay in the residual and are listed in the model file as not determined.
- Battery model (`V_oc(s)`, `R_0`, the RC pair): only the thrust's voltage exponent.
- Hold-out validation, open-loop replay and the exporters: the next milestone.
- Fixed-wing and VTOL.
- App changes beyond the findings and plots the existing panels show. Building a model file
  from several logs is a command-line job in this milestone.
- Per-log masses in a multi-log fit: one mass applies to all logs of one `model` run
  (Claude's call; the vehicle file's or `--mass-kg`).

## Anti-goals

- A number the data cannot support, presented as if it could. A ratio stays a ratio until a
  measurement turns it into newtons or kg·m².
- An inertia derived from rotor positions nobody vouched for without saying so.
- A free thrust offset, a free acceleration bias in z, or any term that lets the fit trade
  slope for offset over a narrow command range (the spike's 3.2 instead of 5.0).
- Comparing a prediction with a logged signal that went through a filter the prediction did
  not (the spike's R² 0.25).

## Constraints

- Everything in the drag design's code rules: the engine never imports the app, canonical
  names go through `engine/topic_map.py`, ruff clean, no new package dependencies, NumPy and
  SciPy only.
- PX4 1.14 and later; the field names checked in v1.15.4 SIH and the public logs.
- `SCHEMA_VERSION` of the results file stays 1: a `model` block is an optional addition, as
  `vehicle_file` and `proposals` were.
- The model file is its own format with its own version, `format: spectra-flight-model`,
  `version: 1`.

## Approaches

1. **Equation-error regression on the command, with matched filtering (chosen).** Predict
   angular acceleration and body-z specific force from lagged motor commands, pass the
   prediction through the logged derivative filter, apply one common low-pass to both
   sides, and solve. Every coefficient but the lag, delay, curve shape and voltage exponent
   enters linearly, so the inner solve is linear least squares and the outer search has four
   dimensions. Fast, works on any high-rate log, and the spike shows it lands within a few
   per cent on SIH. Weakness: it does not see slow drift, and the lag/delay split is weak on
   gentle flying.
2. **Output-error fit (simulate and match the angular rate over short windows).** Integrates
   the model, so it uses the lag and delay information better and is less hurt by
   differentiation noise. Several times the cost, needs the closed loop or short windows
   because an open-loop multicopter drifts, and is exactly what the validation milestone's
   replay builds. Kept for then: replay there will show whether approach 1 left anything
   behind.
3. **Rotor-speed-based identification**, as in Eschmann et al. (2024) and ETH's
   data-driven-dynamics, which feed rotor speed into `T = k·Ω²`. Separates motor dynamics
   from airframe dynamics cleanly, but one log in nine has rotor speed, at 7 Hz.
4. **Use ETH's data-driven-dynamics as a dependency.** Its multirotor model is a linear
   regression of forces and moments much like approach 1, but it is built around Gazebo and
   ROS tooling and its own configuration files; the method is borrowed, not the code.

## The design

### Vehicle data file

New optional fields, checked like the others and added to the app's form:

```yaml
propulsion:
  rotor_positions_m:          # in PX4's rotor order (CA_ROTORn), body FRD, metres
    - [0.15, 0.15]
    - [-0.15, -0.15]
    - [0.15, -0.15]
    - [-0.15, 0.15]
  torque_to_thrust_m: 0.016   # κ, rotor torque per thrust, from a thrust stand
inertia_kg_m2: {xx: 0.021, yy: 0.022, zz: 0.040}   # measured (swing test or CAD)
```

- `rotor_positions_m` must have `rotor_count` entries when both are given, and must match the
  log's `CA_ROTOR_COUNT`, or the model analyzer is not applicable with that reason.
- A measured inertia is a measurement: it is stored with source `measured` and the fit then
  turns control effectiveness into a thrust per unit command check instead (a mismatch over
  20 % is a warning finding).

### Signals

New canonical names in `topic_map`:

- `angular_accel.{x,y,z}` ← `vehicle_angular_velocity.xyz_derivative[i]`.
- `hover_thrust` ← `hover_thrust_estimate.hover_thrust`, `hover_thrust.valid` ←
  `hover_thrust_estimate.valid`.

Motors (`motors.output{i}`), rates, specific force, velocity, attitude and battery voltage
already have canonical names. The model uses `actuator_motors` only: the PWM fallback
`actuator_outputs` has other units and is not a model input (the analyzer says so).

### Rotor geometry

`engine/rotors.py` reads `CA_ROTOR_COUNT` and `CA_ROTORn_PX/PY/PZ/KM` (PX4's allocation
geometry: position in body FRD, thrust along `CA_ROTORn_AX/AY/AZ`, `KM` the signed
torque-to-thrust ratio whose sign is the spin direction). The vehicle file's
`rotor_positions_m` replace the positions when given, and the source says which. Spin
directions always come from the sign of `KM`. Rotors tilted more than 5° from body z make the
analyzer not applicable in this milestone.

### Samples

- In-air spans less 3 s at each end, above the drag job's minimum height (ground effect), at
  the angular-velocity topic's own rate.
- The motor command `u` is the ESC command, recovered from `actuator_motors` through the
  logged `THR_MDL_FAC`: `actuator_motors` holds the linear thrust demand `d`, and PX4 sends the
  ESC `u = f_FAC⁻¹(d)` with `f_FAC(u) = (1 − a_FAC)·u + a_FAC·u²`, `a_FAC = THR_MDL_FAC`
  (identity at 0; the stable quadratic root otherwise; clipped to [0, 1], so 0 and 1 keep their
  meaning for the saturation rule below).
  2026-11-22, Task 6: PX4 applies `THR_MDL_FAC` after `actuator_motors` (mixer_module,
  `FunctionMotors::updateValues`), so the logged command is the thrust demand, not the ESC
  command; fitted on it, `a` would be the residual curve and `THR_MDL_FAC = a` right only for
  logs flown at 0. PX4's hover estimate and `MPC_THR_HOVER` are thrust demands too.
- Motor commands are interpolated onto that time base. Commands at a lower rate than
  `MIN_DYNAMIC_RATE_HZ = 100` (either topic) leave only the steady thrust balance: the
  rotational parts and the motor response are not determined, "logged at N Hz; log with the
  high-rate or system-identification profile (`SDLOG_PROFILE` bit 4 or 3)".
- A gap over 0.1 s in either topic splits a stretch; filters restart at each stretch.
  2026-11-22, final review: any dropped sample splits a stretch too (a drop shorter than
  0.1 s, such as a 66 ms saturation, left the lag holding the command from before the hole
  and the filters seeing a jump); the 0.1 s (or 2.5 periods) floor stays for gaps in the
  angular velocity's own time base.
- Samples where any motor command is at 0 or 1 (saturated) for more than 50 ms are dropped:
  a saturated motor's thrust is not `f(u)` of its command.

### Model and fit

Effective command per rotor, a delay then a first-order lag (`τ_m` may be 0), where `u_i` is
the ESC command recovered from `actuator_motors` through `THR_MDL_FAC` (see Samples; 2026-11-22,
Task 6: PX4 applies `THR_MDL_FAC` after `actuator_motors`, so `a` is the vehicle's own curve
only when the fit sees the ESC command; holding `a` at `THR_MDL_FAC` when the command range is
narrow stays right):

```text
τ_m · dū_i/dt = u_i(t − τ_d) − ū_i
f_i = (1 − a)·ū_i + a·ū_i² ,   g_i = f_i · (V/V_ref)^c
```

`V_ref` is the in-air median battery voltage; without voltage, `c` is not determined and
`g_i = f_i`.

Body z specific force and angular acceleration, with `(x_i, y_i)` the rotor positions in
metres and `s_i = sign(KM_i)`:

```text
f_z  = −(T_max/m)·Σ g_i  − μ_z · w_z
ω̇_x = (T_max/I_xx)·Σ(−y_i·g_i) − d_x·ω_x + b_x
ω̇_y = (T_max/I_yy)·Σ( x_i·g_i) − d_y·ω_y + b_y
ω̇_z = (T_max·κ/I_zz)·Σ( s_i·g_i) − d_z·ω_z + b_z
```

`w_z` is the body-z air velocity: the `analyze` analyzer takes the ground velocity (the body-z
component of the wind is small at the tilts of ordinary flight), and the `model` command takes
the drag fit's wind when the drag job graded it A or B; the model file records which; `b_x,y,z` are per-flight trim accelerations (centre
of gravity, a bent arm), reported per flight, not in the model. The yaw sign is the spike's:
against `−Σ KM_i·u_i` SIH's yaw gain came out −66.9 per unit of `|KM|`, so the regressor is
`+Σ s_i·g_i`. The builder pins it on SIH and the synthetic flight.

- **Matched filtering.** The predicted angular acceleration passes through a 2nd-order
  Butterworth low-pass at `IMU_DGYRO_CUTOFF` (as PX4 filters `xyz_derivative`); then
  prediction and measurement both pass one zero-phase 2nd-order low-pass at
  `FIT_BAND_HZ = 8` (Claude's call from the spike; the builder may tune it on SIH and records
  it). Specific force passes the same common low-pass, after `vehicle_acceleration`'s own
  filter is modelled the same way when its cutoff (`IMU_ACCEL_CUTOFF`) is in the log.
- **Inner solve.** For given `(τ_d, τ_m, a, c)` every channel is linear in its coefficients:
  ordinary least squares per channel (`b` per flight, `T_max/m` shared by all flights).
  Rotational channels are normalised by their residual spread so no axis dominates. (Since
  Task 9 the rotational channels are solved by instrumental variables: "Closed-loop bias"
  below.)
- **Outer search.** `(τ_d, τ_m, a, c)` minimise the summed normalised residual. Bounds:
  `τ_d ∈ [0, 0.1] s`, `τ_m ∈ [0, 0.3] s`, `a ∈ [0, 1]`, `c ∈ [0, 3]`. Bounded Nelder–Mead
  from a coarse grid's best, as the drag fit does. `a` is fitted only when the summed command
  spans at least 0.4 of its range per rotor (Σu over `N·0.4`); otherwise `a` is held at the
  log's `THR_MDL_FAC` and marked "not determined, held at the autopilot's value".
- **No offset.** No constant in `f_z`; thrust is zero at zero command (the anti-goal above).
- **Intervals.** Block bootstrap over 2 s blocks (200 resamples, fixed seed), as the drag
  fit; 5th and 95th percentiles. The outer search is restarted from the optimum for each
  resample. 2026-11-22, final review: as built, each resample's optimum comes from a quadratic
  surrogate of that resample's exact cost on a factorial stencil about the full fit's optimum
  (fit.py's docstring), not a Nelder–Mead restart per resample (about 200 times the fit's
  cost); the slow calibration test checks it against the restarts. A parameter at a bound in
  the fit and in every resample (an interval of no width) says so in its note.
- **Several flights.** Samples of all flights are stacked; `T_max/m`, `a`, `c`, `τ_d`, `τ_m`,
  the control effectiveness and damping are shared; trims and `V_ref` are per flight. A
  flight whose own fit disagrees with the joint one by more than its interval is a warning
  in the `model` command's output, not a silent average.
- **Closed-loop bias: instrumental variables** (2026-11-22, Task 9; the plan's ruling R9, the
  record's R-16). The rate loop turns gyro noise into motor commands, so the noise in the
  measured angular acceleration is correlated with the torque regressor and the rate, and
  ordinary least squares is biased (on SIH the effectiveness 4 to 15 % low, the damping up to
  54 %, the lag up to 17 ms short, graded A or B; the record's R-8). Each rotational axis is
  therefore solved by two-stage least squares. Its instruments are the logged rate setpoint
  of that axis (`vehicle_rates_setpoint`, canonical `rate.{roll,pitch,yaw}.setpoint`, held
  from sample to sample) at delays of 0.10, 0.15 and 0.20 s and its derivative at each (six),
  through the measured rate's filters (`IMU_DGYRO_CUTOFF`, then `FIT_BAND_HZ`); the trim is the
  per-flight mean, as before. They drive the loop, and the noise does not drive them, provided
  they start past the band's window: a setpoint computed from the noisy attitude estimate (an
  attitude loop, PX4's or an offboard one) carries the noise too, and with no delay that left
  SIH's damping 20 to 36 % low. The outer criterion for an instrumented channel is its residual
  projected on the instruments over its residual sum of squares (continuously updated GMM with
  the channel's own variance) in place of `log(residual sum of squares)`; the body z channel
  stays least squares (its bias on SIH, `μ_z` 10 to 14 % low, is the estimated velocity's
  error, not feedback). The block bootstrap carries over through per-block sums of `ZᵀZ`,
  `Zᵀ(A, B)`, `Zᵀω` and `Zᵀω̇`. An axis is instrumented only when every flight that fits it logs
  the setpoints and the instruments' first-stage F (Cragg–Donald, on the band's effective
  samples, `2·FIT_BAND_HZ` per second fitted) is at least 100 (an order above the usual
  critical values, as that count is approximate; on the public logs F 23 and 43 gave fits worse
  than the mean), with the body velocity taken out and without: the weaker counts, as the fit may
  keep any share of the speed stability; otherwise it is least squares and its effectiveness and damping (and the
  shared delay and lag) carry the note "closed-loop bias possible: no setpoints to use as
  instruments" (or the weak-instrument reason with its F), and grade no better than C. A
  negative damping is not physical and grades none, and so do the effectiveness and damping
  of a rotational channel with R² below 0 (instruments can do worse than the mean).
- **Speed stability** (2026-12-14; the record's "Speed stability"). Roll's angular acceleration
  gains `speed_x · v_y` and pitch's `speed_y · v_x`, `v` the body air velocity through the rates'
  filters. Left out, a moment of the size the public Eschmann logs show turns the fitted damping
  negative, with instruments too. The velocity is its own instrument (it is the motion's
  integral, which the gyro noise hardly reaches), so it is partialled out of every other signal
  and the two-column solves stay as they were. It is held at 0, with the reason, when the
  velocity varies by under 0.1 m/s RMS, for a VTOL (its wing and tail give moments with the speed
  too), and when its channel's R² is below 0. Otherwise the fit keeps the share `1 − 1/z²` of it, z
  the moment over its uncertainty (the resamples' spread and `0.02 / v`, v the speed's RMS), its
  own or both axes' together. The rate and the speed are correlated in doublets (0.8 on the
  synthetic flight), so the axis's other coefficients go that far with it, and in each resample.
  With no share the fit is the one without the term. A moment past grade C's limit keeps its value
  and grades none, unless the damping could be graded only without it: then it is left out. Its
  sign is not held to a rule, as rotors may sit below the centre of mass.

### Grade

Per coefficient, from the half-width of its 90 % interval relative to its value and the
channel's R² on the filtered signals (Claude's starting thresholds, tuned on SIH and recorded
if changed):

| Grade | Interval half-width | R² |
|---|---|---|
| A | ≤ 10 % | ≥ 0.8 |
| B | ≤ 25 % | ≥ 0.6 |
| C | ≤ 50 % | any |
| none | wider, or the part was not excited | |

- 2026-11-22, final review: `a` and `c` are graded on the absolute half-width of their
  interval against the same 10 / 25 / 50 % read as 0.10 / 0.25 / 0.50 (their natural scale is
  1; `a` lives on [0, 1]), as a width relative to a value near 0 means nothing: a linear
  vehicle's `a` = 0 graded none and `THR_MDL_FAC` was never proposed for it. A negative
  effectiveness whose interval is clear of 0 grades none, "the effectiveness is negative: the
  rotor positions or their order do not match the motors (CA_ROTORn…)", and so does a negative
  `μ_z` ("not physical"), as the negative damping does.
- Lag and delay are graded on their sum; the split is reported only when each part's interval
  is under 10 ms wide, else "the flight fixes the total, not the split; sharp doublets would".
- Excitation per part, in the finding and the model file: thrust from the spread of the
  summed command, each axis from the spread of its torque regressor against the noise of its
  angular acceleration. A part with grade none says what to fly:
  - thrust curve shape: "climb and descend hard: the summed command must span more of its
    range";
  - roll, pitch, yaw: "doublets on each axis in Stabilized or Acro";
  - lag split: "short, sharp doublets".

### Outputs

**Findings, job `model`** (new entry in `JOBS`, after `drag`; every finding `info` except the
two warnings named; 2026-11-22, final review: and `model.rotor_check`, a warning when an
effectiveness is negative clear of 0, the rotor geometry not matching the motors; the roll,
pitch and yaw findings name where the geometry came from):

- `model.thrust`: thrust per kg at full command, the curve shape and voltage exponent, with
  the newtons when the mass is known.
- `model.motor`: lag and delay (or their sum).
- `model.roll`, `model.pitch`, `model.yaw`: control effectiveness, damping, the inertia when
  it follows, the trim.
- `model.hover_check`: the model's hover command, `f⁻¹(g / (N·T_max/m))` (an ESC command),
  as the thrust demand it is under the flown `THR_MDL_FAC` (`f_FAC` of it: PX4's estimate is in
  `actuator_motors`' units; 2026-11-22, Task 6), against the median
  of `hover_thrust_estimate` where valid; over 10 % apart is a **warning** ("the thrust model
  and PX4's hover estimate disagree").
- `model.inertia_check`: with a measured inertia in the vehicle file, identified against
  measured; over 20 % apart is a **warning**.
- `model.not_applicable`-style reasons through the analyzer's existing not-applicable path:
  not a multicopter, no `actuator_motors`, tilted rotors, rotor count mismatch.

**Measures** (all `selection="flight"`): `model.thrust_per_kg`, `model.thrust_max_n`,
`model.thrust_curve_a`, `model.lag_total_s`, `model.motor_tau_s`, `model.delay_s`,
`model.{roll,pitch,yaw}_effectiveness`, `model.{roll,pitch,yaw}_damping`,
`model.inertia_{xx,yy,zz}`, `model.hover_command`, `model.hover_error_pct`. A measure that is
not determined is absent (the checks machinery already reports why).

**Plots:** per axis, measured against predicted angular acceleration (filtered) over time;
body-z specific force measured against predicted; a panel of summed command. They reuse the
time panels, so they follow the timeline.

**Proposals:** `THR_MDL_FAC = a` and `MPC_THR_HOVER` = the hover command as a thrust demand
under the proposed `THR_MDL_FAC` (the flown one when `a` is held at it; 2026-11-22, Task 6:
`MPC_THR_HOVER` is a thrust demand, like `actuator_motors`), only at grade A or B,
with a note when the flown value differs by more than 0.1 (`THR_MDL_FAC`) or 10 %
(`MPC_THR_HOVER`).

**Results file:** an optional `model` block with every coefficient (value, interval, grade,
source, unit, note) for this log. `analyze` writes it; the app does not read it in this
milestone.

### The model file

`spectra-flight model LOG [LOG ...] [--vehicle FILE] [--mass-kg KG] --out FILE` fits all logs
together and writes YAML:

```yaml
format: spectra-flight-model
version: 1
vehicle: quad_x500          # from the vehicle file, else the first log's airframe name
type: multicopter
engine_version: 0.1.0.dev0
created: 2026-11-22T10:00:00Z
flights:
  - log: flights/2026-11-20-a.ulg
    sha256: …                # of the log file, so a model can be traced to its data
    duration_s: 612.4
    mass_kg: 2.1
    mass_source: file
    trim_rad_s2: [0.12, -0.05, 0.01]
    v_ref: 15.8
geometry:
  source: vehicle_file       # or log_parameters
  rotors:
    - {x: 0.15, y: 0.15, spin: 1}
coefficients:
  thrust_per_kg:   {value: 4.96, interval: [4.88, 5.03], unit: m/s^2, grade: A,
                    source: identified}
  thrust_max:      {value: 4.96, interval: [4.88, 5.03], unit: N, grade: A,
                    source: identified, note: "with mass 1.0 kg from the vehicle file"}
  inertia_zz:      {value: null, unit: kg m^2, grade: none, source: not_determined,
                    note: "needs torque_to_thrust_m (thrust stand) or a measured yaw inertia"}
  # … every coefficient of the fit, plus mass, the drag job's bcoef_x, bcoef_y, mcoef and
  # the fixed parts (rotor count, spin directions)
not_modelled: [rotor inertia, asymmetric motor response, inflow, ground effect, …]
```

- 2026-11-22, final review: version 1 is a contract the reader enforces (model_file.py's
  docstring): an integer `version`, the geometry's source, rotor count and rotors, each
  flight's `log` and 64-hex `sha256`, exactly the coefficients the build writes, a grade that
  goes with its source, text units and notes. Paths in it (the flights, the notes) are POSIX.
  The command prints its progress on stderr unless `--quiet`, refuses an `--out` that is one of
  its logs (exit 2), and a drag job that fails leaves the drag not determined with the error
  rather than ending the command.
- 2026-12-14: **version 3** adds `speed_x` and `speed_y` to a multicopter's and a VTOL's
  coefficients. Versions 1 and 2 still read, with the two as `not_determined` and a note that the
  file does not hold them.
- The file is the single source of truth the exporters will read; it is written in a fixed
  key order and reads back into the same structure (`read_model_file`), with its own
  `ModelFileError` naming the key, like the vehicle file.
- The drag coefficients come from running the drag analyzer on each log and taking the best
  graded (A or B) result; otherwise they are `not_determined` with the drag job's reason.
- Exit codes: 0 written; 2 for a log, vehicle file or option that cannot be used; 3 internal
  error. A model with every coefficient not determined is still written (exit 0) and says so
  on stdout.

### Synthetic and SIH proof

**Synthetic.** `tests/synth.py` gains `model_flight_log(**knobs)`: a quad whose rotational
dynamics and vertical channel are simulated at 1 kHz from the equations above, with known
`T_max`, `a`, `c` (battery voltage sagging over the flight), `τ_m`, `τ_d`, inertia, κ,
damping, body-z drag, trims, and rotor geometry in `CA_ROTORn_*`. A simple attitude and
altitude loop flies doublets on each axis and vertical steps, so the commands are realistic
and the vehicle stays within 30° of level. The angular acceleration is logged through the
`IMU_DGYRO_CUTOFF` filter at 250 Hz with noise; specific force at 250 Hz with noise. Tests:

- every coefficient's interval holds its true value; the grades are A on the default flight;
- with `rate_hz = 50` motors only the thrust balance is determined;
- a hover with no doublets grades the rotational parts none and says what to fly;
- a narrow command range holds `a` at `THR_MDL_FAC` and says so;
- a mass turns `T_max/m` into newtons, rotor positions and mass into roll and pitch inertia,
  κ into yaw inertia; a wrong measured inertia warns;
- a `hover_thrust_estimate` 20 % off warns;
- two synthetic flights with different trims fit jointly to the same shared coefficients.

**SIH.** `examples/sitl-gate/fly.py` gains `--pattern model`: hover, then doublets on roll,
pitch and yaw rate and vertical steps, in offboard attitude-rate and thrust mode, about
5 minutes. Two runs: the stock `SIH_*` and a changed set (for example `SIH_T_MAX 7`,
`SIH_IXX 0.04`, `SIH_IYY 0.05`, `SIH_IZZ 0.06`, `SIH_Q_MAX 0.15`, `SIH_T_TAU 0.08`), each
with a vehicle file giving `mass_kg = SIH_MASS`, rotor positions at `±SIH_L_ROLL`,
`±SIH_L_PITCH` and `torque_to_thrust_m = SIH_Q_MAX / SIH_T_MAX`. Acceptance, recorded in a
record file as the drag milestone did:

- `T_max/m`, roll, pitch and yaw effectiveness within 5 % of the truth and inside or within
  2 % of their intervals;
- inertia within 10 %; damping within 30 % (the spike's 15 to 30 %);
- lag plus delay within 10 ms of `SIH_T_TAU` plus SIH's step latency;
- `a` within 0.05 of 0 (SIH is linear); `c` not significant (SIH thrust ignores voltage);
- the changed run's coefficients move with the parameters, not stay at stock;
- the existing `stock-1` run (no doublets) gives the numbers it can and grades the rest.

The public logs are a smoke test: no truth, but the analyzer must run on all seven in the
existing 2 s budget per log or say why it cannot (2026-11-22, final review: the budget
for the model analyzer is 5 s per log, as built and tested; to stay in it `analyze` fits at
most 240 s of the flight, the 20 s windows with the most motor activity, at a 100 Hz floor of
the fit's rate, while the model command fits every sample at the fit's defaults; since
2026-12-14 that is only `--fit fast`, and `analyze` fits as the model command does), and the hover cross-check is the one real
measure of honesty there.

## Build order

1. Vehicle file fields and the form.
2. Rotor geometry, signals and samples.
3. The synthetic model flight.
4. The fit (inner and outer solve, filtering, intervals).
5. Grades, excitation, the hover and inertia checks.
6. The `model` analyzer: findings, measures, plots, proposals, the results block.
7. The model file and the `spectra-flight model` command, with the drag coefficients.
8. SIH runs, acceptance, README and the record.

## Left to the builder

- Fit rate and the common low-pass (start at 8 Hz), the coarse grid, the bootstrap count,
  restart tolerances: tune on SIH and the synthetic flight; record values changed.
- How to integrate the lag on non-uniform timestamps (exact discretisation per step is
  expected).
- The exact wording of findings, within the rules above.
- The SIH flight pattern's amplitudes, as long as the vehicle stays within 30° and above the
  minimum height.
