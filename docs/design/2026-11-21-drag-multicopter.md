# Drag, multicopter: design

2026-11-21. The next step in the [main design's](design.md) order of work, after command
checks: "Vehicle data file and its form, drag fit per axis, wind handling, quality grade,
proposed EKF2 drag parameters, power curve." Daniel's choices so far are marked as his. The
other calls are Claude's, and each one says so.

## Intent

Answer "what are this vehicle's drag numbers?" from an ordinary flight log. The answer should
be good enough to switch on PX4's wind estimation without an airspeed sensor
(`EKF2_DRAG_CTRL`, `EKF2_BCOEF_X/Y`, `EKF2_MCOEF`). It is also the first measured part of the
vehicle model the later milestones build on. The fit must be honest about what the flight can
support. A flight that was too slow, flew at one yaw, or met a wind that could not be
separated from the drag gets a grade that says so, or no number at all.

## What the logs showed first

- **None of the seven public logs can produce a number.** The fastest one reaches 3.4 m/s
  horizontally, and most are hovers. They test the "no number, here is what to fly" path and
  nothing more.
- **No log holds an autopilot wind estimate.** All of them fly with `EKF2_DRAG_CTRL = 0`, and
  none logs `wind`. Solving for the wind is the main path, not the fallback.
- **SIH drag is linear and known.** In PX4 v1.15.4 SIH the drag force is `-SIH_KDV · v` on
  the inertial velocity. There is no quadratic term and no wind. In the gate's stock run,
  `SIH_KDV = 1.0` and `SIH_MASS = 1.0`. A plain least-squares fit of body-x specific force on
  body-x velocity gives 0.991 /s against the true 1.0. The y axis was barely flown (1.7 m/s)
  and gives nonsense. A drag flight needs legs along both body axes.
- **SIH does not simulate battery current.** `battery_status.current_a` is −1 throughout, so
  the power curve cannot be tested on SIH.
- `vehicle_air_data.rho` is logged (1.22 in SIH).

## Goals

- A drag fit per body axis in exactly the form EKF2 uses (`drag_fusion.cpp`). The proposed
  parameters then mean what PX4 means by them:
  `a_i = −½·ρ·u_i·|u|·k_eff − MCOEF·√(ρ/1.225)·u_i`, for i = x, y, with
  `k_eff = |(u_x/BCOEF_x, u_y/BCOEF_y)| / |(u_x, u_y)|` on both axes. Here `u` is the air
  velocity in the body frame: ground velocity minus the horizontal wind, rotated by the
  attitude, and `|u|` its 3D norm. `a` is the body-frame specific force.
  - *2026-11-22, final review (R-25, R-26):* corrected against PX4 v1.15.4
    `src/modules/ekf2/EKF/drag_fusion.cpp` (`Ekf::fuseDrag`). `|u|` is
    `rel_wind_body.norm()`, the norm of the 3D body air velocity, vertical included (this
    text had the horizontal pair). When both BCOEF are above 1, EKF2 blends them: `bcoef_inv`
    becomes `|(u_x/BCOEF_x, u_y/BCOEF_y)| / |(u_x, u_y)|` for both axes (the "elliptic"
    distribution), in place of `1/BCOEF_i`. The proposals always set both, so EKF2 always runs
    blended, and the fit fits the blended form; this text had `1/BCOEF_i` per axis.
- Wind handling, Daniel's choice (joint solve): one steady horizontal wind, solved together with
  the drag terms. The autopilot's estimate is used instead when the log has one and it was
  actually estimating.
- A quality grade on every result, and no number when the flight cannot support one. Instead,
  a note on what to fly.
- Proposed `EKF2_*` drag parameters, compared with the values the log flew with.
- The vehicle data file, with drag area and drag coefficient when it gives mass and areas.
- A power curve against airspeed, with the speeds for best endurance and best range.
- The app form for the vehicle data file.
- Proof on SIH and on synthetic logs first (Daniel's choice), with a real flight later.

## Non-goals

- **Vertical drag.** It rests on a thrust model, which the vehicle-model milestone builds.
  Claude's call: the main design lists it at lower confidence, and doing it now would mean
  half-building that milestone.
- **A wind that changes over the flight.** A filter that tracks it was option 2 and stays a
  later option. In this milestone, a changing wind only lowers the grade.
- Airspeed sensors on multicopters, momentum drag that depends on rotor speed (ESC RPM), a
  center of pressure, and fixed-wing and VTOL drag.
- A `when` selection on drag measures. They are whole-flight numbers (`selection: "flight"`).
- Default drag checks. Drag is a measurement, not pass or fail. A vehicle's own check file may
  still put limits on the drag measures.
- Running SIH in GitHub. As in the SITL gate, done means local runs under Docker.

## Anti-goals

- A drag number shown without its grade and interval, or a confident number from a flight
  whose wind could not be separated from its drag.
- Proposed `EKF2_*` values from a fit that is not good enough to fly on.
- A wind assumption the user is not told about. A wind that is not separated from sensor bias
  is said out loud wherever it applies.
- A drag finding that fails a flight by default.

## Constraints

From the main design: public PX4 topics only, PX4 1.14 and later, fully offline, nothing
employer-specific, and MIT license. Dependencies stay numpy, scipy, pyulog and pyyaml, plus
PySide6 for the app.

## Approaches

Daniel picked option 1.

| | What you get | What it costs |
|---|---|---|
| **1. EKF2's equation, with a steady wind solved jointly (chosen)** | Drop-in `EKF2_*` values, a transparent least-squares fit with intervals, and a grade that falls straight out of it | Assumes one steady wind per flight, so a changing wind only lowers the grade |
| 2. A filter that tracks a slowly changing wind alongside the coefficients | Copes with gusty or long flights | Harder to grade and explain, needs noise tuning, more code |
| 3. Port PX4's `mc_wind_estimator_tuning.py` | Cheap and familiar to PX4 users | Its own docstring says it assumes no wind; it uses a fixed ρ = 1.15 and Nelder–Mead with no uncertainty. Ruled out: it is the anti-goal |

## The design

### Vehicle data file

The format is the main design's "Vehicle data file" section, with every field optional. It is
loaded by `engine/vehicle_file.py` and passed in by `analyze --vehicle FILE`. Errors work as
they do for check files (`VehicleFileError`, exit 2 naming the key):

- an unknown key, a wrong type or unit, or a negative or zero mass or area;
- a `thrust_curve` that is not a list of `{throttle, thrust_n}`;
- a `type` that does not match the log's vehicle class. This is a warning finding, not an
  error.

`thrust_curve` and `wing` are validated now but used only by later milestones. `--mass-kg X`
overrides the file's mass for one log. The results file gains a `vehicle_file` block
(`{"file", "mass_kg", "mass_source": "file" | "override" | null}` and the values used), so a
result can be reproduced. If the check file and the vehicle file both name a vehicle and the
names differ, that is a warning finding. In the app, a "Vehicle file…" item sits next to the
existing "Checks file…" item and is kept the same way (Part 3 adds the form).

### Signals

New canonical names in `topic_map`:

- `specific_force.{x,y,z}` ← `vehicle_acceleration.xyz[i]`. This is the bias-corrected body
  specific force. The fallback is `sensor_combined.accelerometer_m_s2[i]`, which carries no
  bias correction and caps the grade.
- `air.rho` ← `vehicle_air_data.rho`.
- `wind.{north,east}` ← the estimator's `wind` topic. The builder checks the field names in
  PX4 1.14 and 1.15.

Velocity and attitude already have canonical names.

### Samples

- Samples are taken from the in-air spans, minus the first and last few seconds of each.
- Only samples above a minimum height are kept: 2 propeller diameters when the vehicle file
  gives one, a fixed height otherwise. This keeps ground effect out.
- Samples with fast rotation are dropped, because the accelerometer sits away from the center
  of gravity.
- Specific force is averaged between velocity samples, as PX4's script does, which also
  filters vibration.
- Fitting rate, thresholds and filter: builder's call.

### Fit

- **Unknowns:** `k_x = 1/BCOEF_X`, `k_y = 1/BCOEF_Y`, `μ = MCOEF`, a constant bias on each of
  body x and y, and the wind `(w_n, w_e)`.
- **Biases are unknowns** (Claude's call). An IMU mounted 1° off already reads 0.17 m/s²,
  which is as large as the drag at low speed. The fit reports them, and a large one says
  "check board alignment (`SENS_BOARD_*`)".
- **Solve:** for a given wind, the rest is linear. `k` and `μ` are held non-negative and the
  biases are free. The wind is found by minimizing the remaining residual over two variables
  (variable projection).
  - *2026-11-22 (R-26):* with EKF2's blend, `(1/BCOEF_x, 1/BCOEF_y) = κ·(cos φ, sin φ)`,
    φ in [0, π/2]. For a given wind and φ the rest is linear in κ, μ and the biases (κ, μ
    held non-negative); the outer search is over the wind and φ, three variables.
- **Wind and biases need yaw spread** (Claude's call, from the builder check). The wind enters
  the body frame through `R(ψ)ᵀ·w`. With yaw held fixed, its linear part is a constant, the
  same as a bias. Wind and bias come apart only when the same flight is flown at several yaws.
  "Heading spread" in this design therefore means spread in yaw, not in ground track. With
  PX4's default yaw mode ("towards waypoint"), mission legs on different lines give yaw spread
  on their own.
  - **Low yaw spread:** the fit solves one free body-frame offset per axis in place of
    bias + wind. The wind is reported as "not separated from sensor bias", and the grade is at
    most C. `k` and `μ` still come from
    the speed dependence.
- **Autopilot wind** (Claude's call, from the builder check). The fit always solves its own
  wind. With only drag fusion on, EKF2's wind comes from the coefficients the log flew with, so
  fitting against it would hand those coefficients back.
  - The autopilot's wind replaces the solve only when airspeed fusion was on, which is rare on
    a multicopter.
  - When drag fusion was on, the autopilot's wind is shown next to the solved one. A large
    difference is part of the evidence for the `drag.ekf2` warning.
- **Uncertainty:** a 95 % interval per coefficient that does not treat thousands of correlated
  samples as independent. A block bootstrap over legs or stretches of flight is the expected
  method. The exact method is the builder's call.
- **Wind steadiness check:** the wind is also solved on separate stretches of the flight where
  each has enough yaw spread. If they disagree, the grade drops and the finding says the
  wind was changing. The stretch length is the builder's call.
- **Body drag not resolved:** if the flight was too slow for the speed-squared term (`k_x`'s
  interval includes 0), BCOEF is reported as "not resolved at the speeds flown (above N
  kg/m²)". The proposal is then the parameter's upper limit, and the finding says why. SIH is
  this case, because its drag is purely linear.
  - An unresolved term does not count against the grade (Claude's call). The interval-width
    part covers resolved terms only, so SIH can still reach A or B and get a proposal.
  - For an unresolved BCOEF, the `drag.ekf2` mismatch compares the flown value with the
    bound. It warns only when the flown BCOEF is under half the bound, meaning it claims more
    body drag than the flight shows.

### Grade

The grade is **A, B or C**, or **none**. It is the worst of its parts, and the finding names
the part that set it:

- airspeed range flown, per body axis;
  - *2026-11-22 (R-24):* the worse of the two axes sets the part. An axis under C's speed
    was not flown: its drag cannot be read, so it gets no number and no mismatch check, and
    the flight grades none (a nose-first flight puts all the air on body x).
- yaw spread, which decides whether the wind can be solved;
- how the wind was handled: from the autopilot (airspeed fusion), solved and steady, solved
  and changing, or not separated from sensor bias;
- relative width of the intervals;
- residual RMS against the drag signal;
- the density source;
- the accelerometer source.

Rules for each grade:

- **None:** no numbers, only a note on what to fly. The note reads: straight legs at several
  speeds, out and back on two perpendicular lines, at several headings (or with sideways legs
  too), so the air moves along both body axes, on a calm day, above 10 m. (*2026-11-22,
  R-24:* it said "nose first", which leaves body y unflown.)
- **Low yaw spread:** the wind is not separated from sensor bias. The grade is at most C, and
  the finding says so.
- **Proposal:** `EKF2_*` values are proposed only at A or B.

The thresholds are the builder's call. They are set from the synthetic and SIH runs and
pinned in tests.

### Outputs

All findings are in job `drag`. An analyzer `drag_fit` covers multicopters, and `power_curve`
comes in Part 2.

| Finding | Value | Detail and evidence |
|---|---|---|
| `drag.fit` | grade | Wind (speed, direction, how it was handled), airspeed range, residual, biases. Plot: measured and predicted body x and y specific force over time, with airspeed |
| `drag.body.x`, `drag.body.y` | BCOEF, kg/m² | With mass: CdA in m², and drag in N at 5 and 10 m/s. With areas: Cd. Plot over airspeed: binned measured specific force and the fitted curve |
| `drag.momentum` | MCOEF, 1/s | Interval, and the density correction applied |
| `drag.ekf2` | — | Proposed values next to the log's. Printed as pasteable `param set` lines in the CLI report |
| `drag.tilt_check` | agreement, % | From steady level stretches: the body x, y drag per unit mass is gravity's body x, y component, −g·R_bn[2, 0:2] (g·sin(tilt) in size). The fit's drag at the same samples is projected on it, signed. It is independent of accelerometer bias. *2026-11-22 (R-27):* this said g·tan(tilt), which is the horizontal force in the world frame, not the body x, y specific force the fit predicts, and compared magnitudes only |
| `drag.not_measured` | — | The grade is none: why, and what to fly |

Levels:

- Every drag finding is `info`.
- `drag.ekf2` is a `warning` when drag fusion is on in the log and a flown BCOEF or MCOEF is
  more than a factor of 2 from the proposal at grade A or B. Such a mismatch skews the wind the
  autopilot estimates.
- `drag.tilt_check` is a `warning` when the tilt check and the fit disagree by more than the
  intervals allow.

**Measures** (catalogue, all `selection: "flight"`):

- `drag.bcoef_x`, `drag.bcoef_y`, `drag.mcoef`;
- `drag.cda_x_m2`, `drag.cda_y_m2`, `drag.cd_x`, `drag.cd_y`;
- `drag.wind_speed_ms`, `drag.airspeed_max_ms`, `drag.fit_rms_ms2`;
- `drag.grade` (3 = A, 2 = B, 1 = C, 0 = none);
- Part 2 adds `drag.power_hover_w`, `drag.speed_best_endurance_ms` and
  `drag.speed_best_range_ms`.

**Plots over airspeed** need a new `PANEL_X` value, `"airspeed"`. It is drawn like `"lag"`:
a derived signal whose `t` holds airspeed in m/s and which does not follow the timeline. The
app's plot panel gets the axis label. Whether this bumps `SCHEMA_VERSION` is the builder's
call: an older reader rejects the new value.

### Power curve (Part 2)

- Electric power is `battery_status.voltage_v · current_a`, taken from steady, level, in-air
  stretches and binned by airspeed (wind from the fit).
- Reported: hover power, best-endurance speed (minimum power), and best-range speed (minimum
  power over airspeed, the tangent from the origin). Each has an interval.
- A smooth fit through the bins. Its form is the builder's call; a momentum-theory shape is
  preferred over a bare polynomial.
- It needs a minimum number of filled bins, and no current (or SIH's −1) means no power
  curve.
- Without a solved wind, the speeds are flagged as ground speeds.

### App (Part 3)

- A form for the vehicle data file: every field, with its unit, checked as it is typed. It
  opens an existing file or makes a new one, and saves YAML.
- Comments in a hand-written file are not kept. The form says so before overwriting. Claude's
  call: keeping comments would need a new dependency.
- A "mass for this log" field, sent to the engine like `--mass-kg`.
- The drag findings and airspeed plots show up through the existing findings panel and plot
  panel.

### SIH and synthetic proof

**Synthetic.** `tests/synth.py` gains a drag flight with known `k_x`, `k_y`, `μ`, wind,
biases, ρ and noise: legs out and back at several speeds on two perpendicular lines. Tests:

- coefficients and wind come back inside their intervals;
- a hover-only flight gives none;
- one yaw gives at most C, says the wind was not separated, and proposes nothing;
- a wind that turns halfway lowers the grade;
- with legs flown at four yaws, a 1° board tilt comes back as a bias and leaves the
  coefficients and the wind alone;
- an EKF2 mismatch warns;
- the power curve finds its known minimum (Part 2).

**SIH.** `examples/sitl-gate` gains a drag pattern: a `fly.py --pattern drag` option or a
sibling script, builder's call.

- Offboard velocity legs at 2, 4, 6, 8 and 10 m/s, out and back on north–south and east–west
  lines. The whole set is flown at yaw 0°, 90°, 180° and 270°, so the legs cover both body
  axes and the wind separates from the biases.
- Two parameter files: `SIH_KDV` 0.15 (a typical MCOEF) and 0.30, both with `SIH_MASS` 1.0.
- Acceptance:
  - MCOEF within 10 % of `SIH_KDV / SIH_MASS` (density-corrected) in both runs;
  - body drag reported as not resolved;
  - solved wind under 0.5 m/s, and biases near 0.
- The logs are kept outside git and feed tests that skip when the logs are absent, like the
  gate's.

**Public logs.** All seven give `drag.not_measured` with no error. This is pinned as a
regression.

## Build order

Each part is useful on its own:

1. **Engine:** vehicle file, `--vehicle`, `--mass-kg`, the fit, wind, grade, findings,
   measures, plots, the EKF2 proposal and the tilt check. Then the airspeed panel in the app,
   the synthetic and SIH proof, a README section and a record.
2. **Power curve.**
3. **App:** the vehicle-file menu item, the form and the per-log mass.

## Left to the builder

- Sample selection: rates, thresholds and filters.
- The interval method and the wind-steadiness stretch length.
- The grade thresholds, set from synthetic and SIH runs.
- The fixed minimum height used without a vehicle file.
- PX4 1.14 and 1.15 field names for `wind` and its validity, and the `EKF2_BCOEF_*` and
  `EKF2_MCOEF` limits taken from PX4's parameter metadata.
- The power-curve shape.
- Whether `"airspeed"` bumps the results schema version.
- How the drag pattern is added to the SITL example.
