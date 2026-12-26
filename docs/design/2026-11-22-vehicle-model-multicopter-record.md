# Vehicle model, multicopter: record

2026-11-22. What was built for the [vehicle model design](2026-11-22-vehicle-model-multicopter.md)
(the plan: [docs/plans/2026-11-22-vehicle-model-multicopter.md](../plans/2026-11-22-vehicle-model-multicopter.md)),
the numbers it gave on PX4 SIH and the public logs, and what moved on the way. Built in eight
tasks on the branch `vehicle-model-multicopter`, each reviewed, and a ninth added by the
controller's ruling (R-16). The rulings taken while building
are Claude's; those that change a reading of the design or the plan are R-n below, and the ones
to look at again are under "Calls to review".

**The headline.** Since R-16 (Task 9: the roll, pitch and yaw fitted by instrumental
variables on the logged rate setpoints) every acceptance check passes on both SIH runs, in
`analyze` and in the model file: the thrust per kg within 0.2 % and moving with `SIH_T_MAX`
(5 → 7 N), the effectiveness within 4 %, the inertia within 4 %, the damping within 8 %, the
delay plus lag within 4 ms, and the hover command SIH's to the third decimal (the tables under
R-16). The price is in the grades: an instrumented channel's residual keeps the gyro noise
least squares fitted away, so the rotational parts grade mostly B and C, and the thrust per kg
grades C on the stock run (B on the changed run's `analyze`, which proposes `MPC_THR_HOVER`;
R-9). The cause of the miss before was found in R-8 and is not in the code: SIH's gyro noise
is large and PX4's rate loop feeds it into the motor commands, so least squares (Task 8's fit,
whose tables under "The SIH runs" stay as the record of it) came out with the pitch
effectiveness 9 to 15 % low, the damping 14 to 54 % low and the delay plus lag 3 to 17 ms short,
several at grade A or B. Not tested on SIH: the thrust curve's `a` (the flights' steps are too
small to fit it, so it is held at `THR_MDL_FAC` 0) and a real log with known values. The tables
are as measured before the final review's fixes (below, "Final review"); the SIH acceptance
tests pass after them.

## What was built

- **Vehicle file** (Task 1, `2a6c195`, `d532856`): `propulsion.rotor_positions_m` (PX4's rotor
  order, body FRD), `propulsion.torque_to_thrust_m` (κ) and `inertia_kg_m2`, checked like the
  other fields and in the app's form.
- **Rotor geometry, signals, samples** (Task 2, `b892794`, `d21a81d`, `f7a18a4`):
  `engine/rotors.py` reads `CA_ROTOR_COUNT` and `CA_ROTORn_PX/PY/PZ/AX/AY/AZ/KM`; the vehicle
  file's positions replace the log's, spins come from the sign of `KM`, rotors tilted over 5°
  are not applicable. New canonical names `angular_accel.{x,y,z}`
  (`vehicle_angular_velocity.xyz_derivative`) and `hover_thrust(.valid)`. `model/samples.py`:
  the in-air spans less 3 s at each end, above the drag job's minimum height, on the angular
  velocity's time base; a gap over max(0.1 s, 2.5 periods) of either topic splits a stretch;
  motors pinned at 0 or 1 for over 50 ms drop their samples.
- **Synthetic model flight** (Task 3, `b244340`): `tests/synth.py` `model_flight_log(**knobs)`,
  a quad simulated at 1 kHz from the design's equations with known coefficients, doublets and
  altitude steps, flown by a simple controller from the true state; noise is added to the logged
  `xyz_derivative` and specific force only.
- **The fit** (Task 4, `b5f52d5`, `beda191`): equation-error regression with matched filtering
  (the prediction through PX4's `IMU_DGYRO_CUTOFF` and `IMU_ACCEL_CUTOFF` filters, then one
  zero-phase 8 Hz low-pass on both sides), the inner least squares solved exactly per channel,
  `a` profiled out exactly, `(τ_d, τ_m, c)` by bounded Nelder–Mead from a coarse grid; a 2 s
  block bootstrap (200 resamples) whose resample optima come from a quadratic surrogate of each
  resample's exact cost. Logs at k × 250 Hz are fitted at 1/k of their rate after filtering.
- **Grades, excitation, hover and inertia checks** (Task 5, `2849626`).
- **The `model` analyzer** (Task 6, `a047e77`, `b87d0a6`): findings, 17 measures, two plots,
  the `THR_MDL_FAC` and `MPC_THR_HOVER` proposals at grade A or B, and the results file's
  `model` block. Inside `analyze` it fits at most 240 s (the 20 s windows with the most motor
  activity) at 100 Hz, to stay within the per-log budget. R-7 (below): the input is the ESC
  command, `actuator_motors` undone through `THR_MDL_FAC`.
- **Instrumental variables** (Task 9, R-16): the rotational axes solved by two-stage least
  squares on the rate setpoints, with a first-stage strength test and a least squares fallback
  graded C at best; the synthetic flight feeds its gyro noise back.
- **The model file and `spectra-flight model`** (Task 7, `c107c8f`, `56a0beb`): all logs fitted
  together at the full rate, each log alone too (a disagreement beyond both intervals warns),
  the drag job's coefficients when a log graded A or B, YAML `format: spectra-flight-model`,
  `version: 1`, read back by `read_model_file`.
- **SIH runs, acceptance, this record** (Task 8): `examples/sitl-gate/fly.py --pattern model`,
  `params/model-changed.params`, `vehicles/sih-stock.yaml` and `vehicles/sih-changed.yaml`, the
  acceptance tests in `tests/engine/test_sitl_logs.py` (marked `sitllog`), the README sections.

## The SIH runs

PX4 v1.15.4 SIH (`sihsim_quadx`, 250 Hz lockstep), `SDLOG_PROFILE` 17, flown with
`examples/sitl-gate/run_sitl.sh`:

```
FLY_ARGS="--pattern model" VEHICLE=examples/sitl-gate/vehicles/sih-stock.yaml \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params spike/sitl-logs/model-stock
FLY_ARGS="--pattern model" VEHICLE=examples/sitl-gate/vehicles/sih-changed.yaml \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/model-changed.params spike/sitl-logs/model-changed
```

**The pattern** (R-10): take off to 10 m, 10 s in Hold, then Offboard body rates and thrust
(`AttitudeRate`, 50 Hz) from a loop in `fly.py` that holds height, attitude and position
between the manoeuvres; 10 s of trim, then five doublets on each of roll, pitch and yaw rate
(0.5 s each sign, open loop on that axis; 40°/s on roll and pitch, 60°/s on yaw) and five
vertical steps (thrust ±15 % of the trim for 1 s each), 4 s of hold after each; the set twice;
Position mode, land. About 5 minutes in the air (342 and 339 s logged). The largest tilt was
21.0° and 21.5°, the height peaked at 11.4 and 12.5 m, the drift stayed under 15 m. The `checks.yaml`
gate fails Hover hold and Mission tracking (neither is flown), so `run_sitl.sh` exits 1.

**Changed parameters** (`model-changed.params`): `SIH_T_MAX 7`, `SIH_IXX 0.04`,
`SIH_IYY 0.05`, `SIH_IZZ 0.06`, `SIH_Q_MAX 0.15`, `SIH_T_TAU 0.08`; mass, arms, drag and
damping stock. The stock run uses `params/stock.params` (which states only rate and position
gains at their defaults), so its `SIH_*` are the airframe's (R-11). `check_params.py` confirmed
both logs hold their files' values.

**The truth**, read in the tests from each log's own `SIH_*` (`sih.cpp`, v1.15.4): thrust per
motor `SIH_T_MAX·u`; roll moment `SIH_L_ROLL·SIH_T_MAX·(−u0 + u1 + u2 − u3)`, pitch
`SIH_L_PITCH·SIH_T_MAX·(u0 − u1 + u2 − u3)`, yaw `SIH_Q_MAX·(u0 + u1 − u2 − u3)`; per-step
Euler lag `u ← u + dt/SIH_T_TAU·(cmd − u)`; `−SIH_KDV·v`, `−SIH_KDW·ω`. The airframe allocates
with `CA_ROTORn_PX/PY` at ±1 m in the order (1, 1), (−1, −1), (1, −1), (−1, 1) with `KM`
+, +, −, −, which is the sign pattern of those moments; the vehicle files give the positions at
±0.2 m (`SIH_L_ROLL`, `SIH_L_PITCH`) in that order, `mass_kg` = `SIH_MASS` = 1, and
`torque_to_thrust_m` = `SIH_Q_MAX/SIH_T_MAX` (0.02 and 0.0214286). So: thrust per kg
`T_MAX/MASS`; `eff_x = T_MAX/IXX`, `eff_y = T_MAX/IYY` per metre of arm; `eff_z = Q_MAX/IZZ`;
inertia `IXX/IYY/IZZ`; damping `KDW/I`; `mu_z = KDV/MASS`; no delay, and the lag
`−dt/ln(1 − dt/T_TAU)` (below).

**SIH's step latency** (R-12) is 0 in the model's convention. SIH reads the latest
`actuator_outputs_sim` at each 4 ms step, so the command logged at step `t_k` acts from
`t_k + 4 ms`; the fit's lag holds each command over the step it was logged at, which is that
already. Evidence: SIH's own equations, replayed on the logged `actuator_motors` with an extra
latency L and compared with the change of the noise-free `vehicle_angular_velocity_groundtruth`
over each logged interval (both through one 8 Hz low-pass), give R² 0.99997 to 1.00000 on all
three axes and the damping `SIH_KDW/I` to 0.4 % at L = 0, on both runs and on `stock-1`; 2 ms
either way lowers R² (to 0.9992 to 0.9999) and moves the damping by 8 to 18 %
(`test_sih_step_latency_is_the_held_step` replays the two model runs at L = 0 and ±2 ms and
holds R² over 0.9999, the damping within 1 % at 0, and 0 better than ±2 ms on every axis; the
`stock-1` numbers come from the same replay run by hand). `actuator_motors` and the ground truth are on SIH's 4 ms
grid (`timestamp` = `timestamp_sample`).

**SIH's lag in the model's convention** (R-12, corrected in the review's fix round): SIH's
per-step Euler lag, `u ← u + dt/T_TAU·(cmd − u)`, is the model's exact held-step lag
`ub[k] = e·ub[k−1] + (1 − e)·x[k−1]` (`fit.py`) with `e = 1 − dt/T_TAU`, that is with
`τ_m = −dt/ln(1 − dt/T_TAU)`: 47.97 ms for 50 and 77.98 ms for 80 at dt = 4 ms, and no delay.
The tests compute it with dt read from each log (the median step of `actuator_motors`). The
first version of this record and the tests took `SIH_T_TAU` itself; that put the stock run's
`analyze` delay plus lag 0.5 ms outside the 10 ms, where it is 8.5 ms inside.

### The numbers

`analyze` is what `run_sitl.sh` writes (240 s at 100 Hz); `model` is `spectra-flight model` on
the run alone (all samples, 250 Hz). Interval: 90 %. Pass: the spec's acceptance (5 % on thrust
and effectiveness, with the truth inside the interval or within 2 % of it; 10 % on inertia;
30 % on damping; 10 ms on delay plus lag; `c` held or its interval holding 0). The spec's
"`a` within 0.05 of 0" is not tested by these flights: the ±15 % steps span 0.82 of the summed
command against the 1.60 needed, so `a` is held at `THR_MDL_FAC` 0 (the tests pin that it is
held).

**model-stock**

| Coefficient | Truth | `analyze` (90 %) | Grade | Pass | `model` (90 %) | Grade | Pass |
|---|---|---|---|---|---|---|---|
| thrust_per_kg | 5 | 5.002 (4.987 to 5.017) | C | yes (+0.0 %) | 4.992 (4.977 to 5.006) | C | yes (−0.2 %) |
| eff_x | 200 | 188.9 (180.8 to 204.3) | B | no (−5.6 %) | 191.3 (185.5 to 200.2) | B | yes (−4.3 %) |
| eff_y | 200 | 169.2 (165.3 to 179.7) | B | no (−15.4 %) | 177.4 (174.5 to 183.6) | A | no (−11.3 %) |
| eff_z | 3.333 | 3.137 (3.122 to 3.160) | A | no (−5.9 %) | 3.187 (3.175 to 3.214) | A | value yes (−4.4 %), interval no |
| inertia_xx | 0.025 | 0.02648 (0.02441 to 0.02774) | C | yes (+5.9 %) | 0.02609 (0.02485 to 0.02699) | C | yes (+4.4 %) |
| inertia_yy | 0.025 | 0.02956 (0.02776 to 0.03035) | C | no (+18.2 %) | 0.02814 (0.02711 to 0.02869) | C | no (+12.6 %) |
| inertia_zz | 0.03 | 0.03189 (0.03156 to 0.03214) | C | yes (+6.3 %) | 0.03133 (0.03096 to 0.03154) | C | yes (+4.4 %) |
| damp_x | 1 | not determined | none | no | 0.464 (0.186 to 0.585) | C | no (−53.6 %) |
| damp_y | 1 | 0.591 (0.464 to 0.633) | B | no (−40.9 %) | 0.731 (0.659 to 0.771) | A | yes (−26.9 %) |
| damp_z | 0.8333 | 0.673 (0.641 to 0.695) | A | yes (−19.2 %) | 0.720 (0.703 to 0.738) | A | yes (−13.7 %) |
| delay + lag | 47.97 ms | 39.5 ms (39.6 to 40.6) | B | yes (−8.5 ms) | 44.5 ms (44.0 to 45.2) | B | yes (−3.4 ms) |
| mu_z (no criterion) | 1 | 0.887 (0.829 to 0.934) | C | −11 % | 0.862 (0.806 to 0.908) | C | −14 % |
| a | 0 | 0, held at `THR_MDL_FAC` | none | held (not tested) | 0, held | none | held (not tested) |
| c | 0 | 0 | C | yes | 0 | C | yes |

**model-changed**

| Coefficient | Truth | `analyze` (90 %) | Grade | Pass | `model` (90 %) | Grade | Pass |
|---|---|---|---|---|---|---|---|
| thrust_per_kg | 7 | 7.002 (6.980 to 7.022) | C | yes (+0.0 %) | 6.984 (6.963 to 7.002) | C | yes (−0.2 %) |
| eff_x | 175 | 180.7 (171.3 to 201.9) | C | yes (+3.3 %) | 167.8 (162.4 to 177.5) | B | yes (−4.1 %) |
| eff_y | 140 | 127.9 (124.0 to 138.0) | B | no (−8.6 %) | 125.9 (124.1 to 130.6) | B | no (−10.1 %) |
| eff_z | 2.5 | 2.342 (2.315 to 2.361) | A | no (−6.3 %) | 2.343 (2.323 to 2.368) | B | no (−6.3 %) |
| inertia_xx | 0.04 | 0.03874 (0.03457 to 0.04100) | C | yes (−3.1 %) | 0.04161 (0.03923 to 0.04311) | C | yes (+4.0 %) |
| inertia_yy | 0.05 | 0.05473 (0.05058 to 0.05663) | C | yes (+9.5 %) | 0.05547 (0.05332 to 0.05643) | C | no (+10.9 %) |
| inertia_zz | 0.06 | 0.06406 (0.06336 to 0.06500) | C | yes (+6.8 %) | 0.06388 (0.06300 to 0.06459) | C | yes (+6.5 %) |
| damp_x | 0.625 | not determined | none | no | not determined | none | no |
| damp_y | 0.5 | not determined | none | no | not determined | none | no |
| damp_z | 0.4167 | 0.194 (0.133 to 0.228) | B | no (−53.5 %) | 0.195 (0.153 to 0.233) | B | no (−53.2 %) |
| delay + lag | 77.98 ms | 62.4 ms (57.4 to 65.1) | C | no (−15.6 ms) | 61.4 ms (58.5 to 63.8) | B | no (−16.6 ms) |
| mu_z (no criterion) | 1 | 0.904 (0.827 to 0.953) | C | −10 % | 0.857 (0.781 to 0.920) | C | −14 % |
| a | 0 | 0, held at `THR_MDL_FAC` | none | held (not tested) | 0, held | none | held (not tested) |
| c | 0 | 0 | C | yes | 0 | C | yes |

**The changed run against the stock run** (`analyze`, the ratio changed/stock against SIH's):
thrust per kg 1.400 (1.400) yes; eff_x 0.957 (0.875) no, +9 %; eff_y 0.756 (0.700) no, +8 %;
eff_z 0.747 (0.750) yes; inertia 1.46, 1.85, 2.01 (1.6, 2.0, 2.0) yes; damp_z 0.29 (0.50) no;
damp_x, damp_y not determined; delay plus lag +22.9 ms (+30.0 ms) yes. The fit follows the
thrust, the yaw and the inertia; the roll and pitch ratios carry the bias.

**Hover**: the model's hover command 0.490 and 0.350 against SIH's `g/(4·T_MAX/MASS)` 0.490
and 0.350; PX4's `hover_thrust_estimate` reads 3.9 % and 4.0 % higher (info). Nothing is
proposed: the thrust grades C (R-9).

**stock-1** (the gate's flight: hover, an 8 m/s mission, an offboard square; no doublets), with
the stock vehicle file: thrust per kg 4.956 (−0.9 %, C); eff_x 181.5 (−9.2 %), eff_y 175.2
(−12.4 %), eff_z 3.326 (−0.2 %), all C (the bootstrap's edge cut τ_m short); damp_x and the
delay plus lag not determined, damp_y 0.69 C, damp_z 0.82 C; hover −0.4 % from PX4's estimate.
The grades are pinned in the tests (R-15).

**The model command on both runs together** (two different vehicles, `sih-stock.yaml`) writes
a file (exit 0) with thrust per kg 5.665 and twelve warnings, each naming the log and the
coefficient its own fit disagrees on, ending "is it the same vehicle, mass and set-up?", as
designed. On each run alone: 5.5 and 4.8 s; together 19 s.

The stock run's model file (`spectra-flight model spike/sitl-logs/model-stock/flight.ulg
--vehicle examples/sitl-gate/vehicles/sih-stock.yaml --out sih-stock.model.yaml`), excerpt:

```yaml
format: spectra-flight-model
version: 1
vehicle: sih_quadx_stock
type: multicopter
engine_version: 0.1.0.dev0
flights:
- log: spike/sitl-logs/model-stock/flight.ulg
  sha256: 68dc5d01316dc3caa610e6349eda671a6539862b8a4ed62d50d0ac3f127b975a
  duration_s: 342.148
  mass_kg: 1.0
  mass_source: file
  trim_rad_s2: [-0.000171161, -0.000120838, -1.81203e-05]
  v_ref: 15.3
  w_z_source: ground velocity
geometry:
  source: vehicle_file
  rotor_count: 4
  rotors:
  - {x: 0.2, y: 0.2, spin: 1}
  - {x: -0.2, y: -0.2, spin: 1}
  - {x: 0.2, y: -0.2, spin: -1}
  - {x: -0.2, y: 0.2, spin: -1}
coefficients:
  thrust_per_kg: {value: 4.99218, interval: [4.97658, 5.00614], unit: m/s^2, grade: C, source: identified}
  thrust_max: {value: 4.99218, interval: [4.97658, 5.00614], unit: N, grade: C, source: identified, note: with
      mass 1 kg from the vehicle file}
  a: {value: 0.0, unit: '', grade: none, source: log_parameter, note: 'not determined, held at the autopilot''s
      value (THR_MDL_FAC 0): the summed command spans 0.82, 1.60 needed; fly vertical steps'}
  c: {value: 0.0, unit: '', grade: C, source: identified}
  tau_d: {value: 0.0280001, interval: [0.0272541, 0.028334], unit: s, grade: B, source: identified}
  tau_m: {value: 0.0165454, interval: [0.0159554, 0.0177059], unit: s, grade: B, source: identified}
  lag_total: {value: 0.0445455, interval: [0.0439762, 0.0452116], unit: s, grade: B, source: identified}
  eff_x: {value: 191.32, interval: [185.462, 200.238], unit: rad/s^2/m, grade: B, source: identified}
  eff_y: {value: 177.376, interval: [174.505, 183.578], unit: rad/s^2/m, grade: A, source: identified}
  eff_z: {value: 3.18712, interval: [3.17481, 3.21437], unit: rad/s^2, grade: A, source: identified}
  damp_x: {value: 0.463836, interval: [0.185573, 0.584593], unit: 1/s, grade: C, source: identified}
  damp_y: {value: 0.730992, interval: [0.658474, 0.770514], unit: 1/s, grade: A, source: identified}
  damp_z: {value: 0.719462, interval: [0.703198, 0.737586], unit: 1/s, grade: A, source: identified}
  mu_z: {value: 0.862066, interval: [0.805782, 0.907697], unit: 1/s, grade: C, source: identified}
  mass: {value: 1.0, unit: kg, grade: n/a, source: vehicle_file, note: from the vehicle file (examples\sitl-gate\vehicles\sih-stock.yaml)}
  inertia_xx: {value: 0.0260933, interval: [0.0248533, 0.0269928], unit: kg m^2, grade: C, source: identified,
    note: thrust_max_n / eff_x}
  inertia_yy: {value: 0.0281446, interval: [0.0271088, 0.0286877], unit: kg m^2, grade: C, source: identified,
    note: thrust_max_n / eff_y}
  inertia_zz: {value: 0.0313272, interval: [0.0309646, 0.0315367], unit: kg m^2, grade: C, source: identified,
    note: thrust_max_n * torque_to_thrust_m / eff_z}
  torque_to_thrust: {value: 0.02, unit: m, grade: n/a, source: measured, note: the vehicle file's torque_to_thrust_m}
  bcoef_x: {value: null, unit: kg/m^2, grade: none, source: not_determined, note: 'Drag not measured:
      body x was not flown: the airspeed along it reached only 0.4 m/s. ...'}
  # bcoef_y, mcoef: the same
not_modelled: [rotor inertia, asymmetric motor response, inflow, ground effect, gyroscopic terms, products
    of inertia, battery model, rotor aerodynamics beyond the reduced form]
excitation: {thrust: 0.145467, roll: 1.52968, pitch: 2.18997, yaw: 2.32449}
```

## Why the rotational parts miss (R-8)

The cause was found before any tolerance was touched (the design's Step 5):

1. **The model and the fit are right for SIH.** With the logged rates and angular acceleration
   replaced by SIH's ground truth (`vehicle_angular_velocity_groundtruth`, its differences over
   each logged interval, no derivative filter to match), on the same samples and the same code:

   | Run | eff_x | eff_y | eff_z | damp_x, y, z | delay + lag | R² x, y, yaw |
   |---|---|---|---|---|---|---|
   | model-stock | 196.8 (−1.6 %) | 197.6 (−1.2 %) | 3.323 (−0.3 %) | 1.009, 1.003, 0.831 | 45.7 ms (all lag) | 0.999, 0.999, 1.000 |
   | model-changed | 172.9 (−1.2 %) | 138.7 (−0.9 %) | 2.491 (−0.4 %) | 0.640, 0.503, 0.415 | 75.6 ms (all lag) | 0.999, 0.999, 1.000 |

   (`test_sih_ground_truth_swaps`, "rates and derivative": effectiveness within 2 %, damping
   within 3 %, delay plus lag within 5 ms of 47.97 and 77.98 ms.)
2. **The difference is SIH's gyro noise.** `sih.cpp` adds `noiseGauss3f(0.14, 0.07, 0.03)`
   rad/s to the gyro at every 250 Hz step. The logged `xyz_derivative` is the true derivative
   (gain 1.00 to 1.09 against the ground truth through PX4's 30 Hz filter) plus a residual of
   0.92 to 0.94, 0.46 to 0.47 and 0.19 rad/s² rms within the 8 Hz band (x, y, z), what white
   noise of that size gives after differentiation (1.03, 0.51, 0.22). On roll that is as large as the signal
   (0.94 rad/s² rms on model-stock): SIH's roll gyro noise is about 8°/s per sample.
3. **The noise is fed back, so it biases the fit.** Uncorrelated measurement noise would only
   widen the intervals. Keeping the ground-truth rates but the logged derivative reproduces the
   logged fit (eff_x 192, eff_y 178, eff_z 3.20 on stock; 168, 126, 2.35 on changed); keeping
   the logged rates with the ground-truth derivative gives 194, 196, 3.31 and 171, 138, 2.48
   (all within 3.2 %, damping within 2.6 %). Both swaps are tests
   (`test_sih_ground_truth_swaps`: "rates only" keeps pitch over 8 % low and roll damping under
   70 % of SIH's; "derivative only" within 4 % and 3 %), the baseline a closed-loop fix starts
   from. So it is the noise in the measured
   acceleration, and it is correlated with the regressor: PX4's rate loop (P on the noisy rate,
   D on the same filtered derivative) turns that noise into motor commands, whose predicted
   torque is the regressor. Classic closed-loop equation-error bias; it pulls the effectiveness
   low, and with it the damping and the lag, which trade against the effectiveness in the fit.
4. **Why the synthetic flight did not show it.** `model_flight_log` adds its noise to the
   logged `xyz_derivative` after its controller, which flies on the true state: the noise is
   never fed back, so Task 4's calibration was right for that flight and blind to this.
5. **The flight is not the lever.** `stock-1`, whose angular acceleration is twice as large
   (1.83 against 0.94 rad/s² rms on x), is biased as much (eff_x −9 %, eff_y −12 %): the bias
   depends on how much of the regressor's variance the noise drives, not on the signal's size
   alone. Bigger doublets would also break the spec's 30° (the brief asks 20°).
6. **The fit band is.** The noise's derivative grows with frequency, so a lower common band
   cuts it as f³. The same fit (`analyze`'s settings, no bootstrap) with `FIT_BAND_HZ`:

   | Band | Run | eff_x | eff_y | eff_z | damp_x, y, z | delay + lag | R² x, y, yaw |
   |---|---|---|---|---|---|---|---|
   | 8 Hz (now) | stock | 186.4 | 173.5 | 3.169 | 0.41, 0.69, 0.70 | 44.3 ms | 0.70, 0.82, 0.84 |
   | 4 Hz | stock | 188.4 | 192.5 | 3.307 | 0.92, 1.05, 0.89 | 55.3 ms | 0.88, 0.95, 0.97 |
   | 3 Hz | stock | 190.6 | 196.0 | 3.330 | 0.97, 1.06, 0.89 | 55.6 ms | 0.93, 0.97, 0.99 |
   | 2 Hz | stock | 192.2 | 196.7 | 3.324 | 1.00, 1.03, 0.86 | 53.9 ms | 0.97, 0.99, 1.00 |
   | 4 Hz | changed | 165.2 | 132.4 | 2.427 | 0.49, 0.44, 0.39 | 79.0 ms | 0.89, 0.95, 0.96 |
   | 3 Hz | changed | 167.1 | 134.8 | 2.453 | 0.55, 0.48, 0.42 | 81.7 ms | 0.94, 0.97, 0.98 |
   | 2 Hz | changed | 169.6 | 136.9 | 2.478 | 0.58, 0.48, 0.42 | 82.6 ms | 0.96, 0.97, 0.99 |
   | 3 Hz | stock-1 | 193.0 | 193.5 | 3.325 | 0.99, 1.02, 0.83 | 52.6 ms | 0.98, 0.99, 0.98 |

   At 2 Hz every point value meets the acceptance on both runs (eff_x −3.9 and −3.1 %). It was
   not changed here: the band is left to the builder by the design, but lowering it trades away
   the lag and delay resolution a real vehicle with 20 to 40 ms motors needs, would re-pin the
   synthetic tests (Task 4's split and calibration) and every public-log level, and is tuned on
   a simulator whose gyro noise is far above a real IMU's. That is a design call (open, below).

**R-8, the ruling.** The engine is unchanged; the spec's tolerances stand. The acceptance cases
that miss are kept as strict expected failures (`xfail(strict=True)`) with this record as the
reason, so a fix shows (a strict xfail that passes fails the suite) and so does a change that
moves them; each is marked `raises=AssertionError`, so an error of another kind is not taken
for the expected miss: `analyze` on model-stock eff_x, eff_y, eff_z, inertia_yy, damp_x,
damp_y; on model-changed eff_y, eff_z, damp_x, damp_y, damp_z, delay + lag; changed over stock
eff_x, eff_y, damp_x, damp_y, damp_z; the model command on model-stock eff_y, inertia_yy,
damp_x, and its intervals for eff_y and eff_z (22 in all; all pass since R-16, and the
markers are gone). Thin margin: model-changed's
`analyze` inertia_yy passes by 0.5 %, so another machine's floating point could flip it.

**What it means beyond SIH.** A real IMU's gyro noise is one to two orders smaller, but
vibration in the gyro feeds back the same way, and the grade cannot see it: on SIH eff_y came
out 11 % low at grade A. The README says so. (Answered by R-16: instruments where the log's
setpoints are strong enough, else a "closed-loop bias possible" note and C at best.)

## Instrumental variables against the closed-loop bias (R-16, Task 9)

The plan's ruling R9 (Task 9; numbered R-16 here, as this record's R-9 is the thrust's grade).
The rotational axes are now fitted by instrumental variables, and every acceptance check of
Task 8 passes on both runs, in `analyze` and in the model file, at the spec's tolerances and
with `FIT_BAND_HZ` still 8; the 22 strict expected failures are removed.

**What it does.** Least squares (OLS) solves `ω̇ = eff·R − d·ω + b` per axis with the
residual assumed uncorrelated with `R` (the filtered torque regressor) and `ω`. In closed loop
it is not: the gyro's noise reaches the motor commands through the rate controller's P (on the
noisy rate) and D (on the noisy derivative, the very `xyz_derivative` the fit uses), so `R`
carries the noise that is also in `ω̇`. Two-stage least squares replaces the moment condition
`Xᵀe = 0` by `Zᵀe = 0` for instruments `Z` that move with the regressors but not with the
noise: `β = (XᵀP_Z X)⁻¹ XᵀP_Z y`, with `P_Z = Z(ZᵀZ)⁻¹Zᵀ`, per axis, the trim (the
per-flight mean) as before. The outer search's part for an instrumented channel is the
residual's projection on its instruments over its residual sum of squares, `e'P_Z e / e'e`
(continuously updated GMM with the channel's own variance), in place of `log(e'e)`; the z
channel keeps `log(e'e)`. The block bootstrap carries over: per block, `ZᵀZ`, `ZᵀA`, `ZᵀB`
(so `ZᵀR` at any `a`), `Zᵀω`, `Zᵀω̇`, summed with the resample's block counts. `fit.INSTRUMENTS`
False gives the old fit (it reproduces Task 8's tables to the digit).

**The instruments**, per axis: the logged rate setpoint of that axis (`vehicle_rates_setpoint`,
held from each sample to the next as the rate controller holds it) at delays of 0.10, 0.15
and 0.20 s, and the derivative of each, through the measured rate's filters (the derivative
filter, then the 8 Hz band): six, against two regressors. Why each part:

- *The setpoint*: it drives the loop, so it moves the commands and the rates; in Offboard
  rate mode (the SIH pattern's doublets) it is exogenous.
- *The delays*: an attitude loop computes the rate setpoint from the estimated attitude, which
  integrates the noisy gyro, so the setpoint near the sample carries noise correlated with
  the noise in `ω̇` (fly.py's hold loop between the doublets does this on SIH; PX4's attitude
  controller does in Stabilized and Position). Measured on SIH (the noise as logged minus the
  ground truth's derivative, both through the fit's filters), the instruments' correlation
  with it is up to 0.08 at no delay (the derivative) and 0.03 to 0.06 at 100 ms on the model
  runs, and does not vanish within 300 ms (stock-1, mostly in Position mode: up to 0.22),
  against 0.3 to 0.9 with the signal. Small, but what decides is the result: with the
  instruments at 0, 50 and 100 ms the changed run's damping came out 20 to 36 % low (table
  below; `test_sih_instruments_without_the_delay_bias_the_damping`); from 100 ms on it is
  within the acceptance whatever the window (0.1 to 0.2, 0.1 to 0.3 and 0.15 to 0.25 s all
  agree to a few per cent). Starting at 100 ms puts the instruments past most of the 8 Hz
  zero-phase filter's window (about 80 ms either side) around the sample's noise.
- *The derivative*: the torque follows the setpoint's change, the rate its level; with both
  the two regressors are told apart.
- *The filters*: the instruments pass the same derivative filter and band as the measured
  rate, so their spectrum is the regressors' (any function of exogenous signals is a valid
  instrument; the matched filtering only makes them strong).
- *Not the motor lag*: the brief suggested passing the instruments through the effective
  command lag. They are kept fixed instead (independent of `τ_d`, `τ_m`), so `ZᵀZ`, `Zᵀω`,
  `Zᵀω̇` are computed once and the outer criterion compares the same moments at every lag;
  three delays span the lag a regressor can have.

**The first-stage strength test.** Per axis, at the coarse grid's middle point (`τ_d` 20 ms,
`τ_m` 50 ms), the Cragg–Donald statistic: the smallest squared canonical correlation `ρ²`
between the two regressors and the six instruments (per-flight means out), as
`F = (N − k − 1)/k · ρ²/(1 − ρ²)` with `N = 2·FIT_BAND_HZ` per second fitted (the band's
independent samples; the 250 Hz count would overstate it 15-fold). An axis is instrumented
when every flight fitting it logs the setpoints and `F ≥ 100` (`IV_MIN_F`). The threshold is
an order above the textbook weak-instrument critical values (about 10 to 20 for two regressors
and six instruments), because the effective count is approximate, and is set on evidence: on
the public logs, IV at `F` 23 (`34d336ff` roll) and 43 (`0e913883` pitch) gave fits worse
than the channel's mean (R² −3.85 and −0.09; roll effectiveness ten times least squares'), at
561 (`34d336ff` yaw) a sound one; SIH's and the synthetic flight's axes are at 680 to 6800.
Otherwise the axis is least squares, and its effectiveness and damping, and the shared delay
and lag, carry "closed-loop bias possible: no setpoints to use as instruments" or "... the rate
setpoints are weak instruments on this axis (first-stage F 8.2, 100 needed)", and so grade C
at best (a note caps the grade at C). Two grade rules came with it: a negative damping grades
none, "negative damping is not physical" (`fe53b4ce`'s roll, −1.18 at C before); and the
effectiveness and damping of a rotational channel with R² below 0 grade none, "the fit
explains none of the motion" (instruments can do worse than the mean; least squares cannot;
the shared lag keeps its grade from the weakest R², as before).

**The evidence for the instrument set**, the same samples with `bootstrap=0` (relative errors
against SIH; the lag in ms):

| Fit | Run | eff_x | eff_y | eff_z | damp_x | damp_y | damp_z | delay + lag |
|---|---|---|---|---|---|---|---|---|
| OLS, ground-truth rates and derivative | stock | −1.6 % | −1.2 % | −0.3 % | +0.9 % | +0.3 % | −0.3 % | −2.2 |
| OLS, ground-truth rates and derivative | changed | −1.2 % | −0.9 % | −0.4 % | +2.3 % | +0.6 % | −0.4 % | −2.4 |
| OLS, logged (Task 8) | stock | −4.3 % | −11.3 % | −4.4 % | −53.6 % | −26.9 % | −13.7 % | −3.4 |
| OLS, logged (Task 8) | changed | −4.1 % | −10.1 % | −6.3 % | −106 % | −87 % | −53 % | −16.5 |
| IV at 0, 0.05, 0.1 s | stock | +0.3 % | −0.3 % | −0.4 % | −4.8 % | −5.0 % | −5.3 % | +1.4 |
| IV at 0, 0.05, 0.1 s | changed | −1.1 % | −2.6 % | −1.6 % | −30.0 % | −35.5 % | −33.1 % | −1.9 |
| **IV at 0.1, 0.15, 0.2 s** | stock | +1.4 % | +1.4 % | +0.6 % | −2.6 % | −3.3 % | −1.8 % | +2.1 |
| **IV at 0.1, 0.15, 0.2 s** | changed | −0.6 % | −1.0 % | −0.2 % | +0.3 % | −4.2 % | +0.2 % | +2.5 |
| IV at 0.1, 0.2, 0.3 s | stock | +1.1 % | +1.6 % | +0.5 % | −4.3 % | −5.2 % | −2.9 % | +1.6 |
| IV at 0.1, 0.2, 0.3 s | changed | −2.5 % | −2.4 % | −0.8 % | +5.5 % | −0.1 % | −1.7 % | +2.6 |

(All at the model command's settings: every sample, 250 Hz.) IV on the logged signals agrees
with least squares on the ground truth to 3 % on the effectiveness, 5 % on the damping and
5 ms on the lag (`test_sih_instruments_agree_with_the_ground_truth` holds 4 %, 10 % and 6 ms,
and IV within the acceptance). A first version weighted each instrumented channel by
`log(e'P_Z e)`: a channel's projected residual is small and noisy, so its weight was large and
erratic, and the delay plus lag scattered by 4 ms over the synthetic flight's seeds (damping
10 %); the criterion above brought that to 0.6 ms (damping 1.4 to 2 %).

**The z channel is not instrumented.** Its bias on SIH is not feedback: with the ground-truth
body z velocity (from `vehicle_local_position_groundtruth` and the ground-truth attitude) in
place of the estimator's, the same fit gives `μ_z` −1.1 % and +2.8 % (logged: −13 % and
−11 %) and the thrust per kg 0.0 % (−0.1 %): the estimator's velocity error (0.18 m/s rms,
correlation 0.90 with the truth) attenuates `μ_z`. `μ_z` has no criterion; left as is (open).

**The acceptance after** (the same runs and commands as above; `analyze` with the vehicle
file, 240 s at 100 Hz; the model command on the run alone; first-stage F in `analyze`: stock
899, 2954, 1244; changed 1437, 4757, 684):

**model-stock**

| Coefficient | Truth | `analyze` (90 %) | Grade | Pass | `model` (90 %) | Grade | Pass |
|---|---|---|---|---|---|---|---|
| thrust_per_kg | 5 | 5.003 (4.988 to 5.018) | C | yes (+0.1 %) | 4.993 (4.977 to 5.007) | C | yes (−0.1 %) |
| eff_x | 200 | 208.0 (198.3 to 217.5) | C | yes (+4.0 %) | 202.8 (196.1 to 207.0) | C | yes (+1.4 %) |
| eff_y | 200 | 203.9 (196.3 to 208.1) | B | yes (+2.0 %) | 202.7 (197.0 to 206.0) | B | yes (+1.4 %) |
| eff_z | 3.333 | 3.365 (3.304 to 3.413) | A | yes (+0.9 %) | 3.352 (3.297 to 3.388) | A | yes (+0.6 %) |
| inertia_xx | 0.025 | 0.02405 (0.02294 to 0.0253) | C | yes (−3.8 %) | 0.02461 (0.02404 to 0.02553) | C | yes (−1.5 %) |
| inertia_yy | 0.025 | 0.02454 (0.02397 to 0.02556) | C | yes (−1.9 %) | 0.02463 (0.02416 to 0.02542) | C | yes (−1.5 %) |
| inertia_zz | 0.03 | 0.02974 (0.02923 to 0.03037) | C | yes (−0.9 %) | 0.02979 (0.02938 to 0.03037) | C | yes (−0.7 %) |
| damp_x | 1 | 0.924 (0.714 to 1.023) | C | yes (−7.6 %) | 0.974 (0.921 to 1.030) | C | yes (−2.6 %) |
| damp_y | 1 | 0.984 (0.913 to 1.059) | B | yes (−1.6 %) | 0.967 (0.919 to 1.022) | B | yes (−3.3 %) |
| damp_z | 0.8333 | 0.833 (0.771 to 0.882) | A | yes (−0.1 %) | 0.818 (0.760 to 0.865) | A | yes (−1.8 %) |
| delay + lag | 47.97 ms | 51.7 ms (49.5 to 53.9) | C | yes (+3.7 ms) | 50.1 ms (48.4 to 51.7) | C | yes (+2.1 ms) |
| mu_z (no criterion) | 1 | 0.900 (0.850 to 0.948) | C | −10 % | 0.869 (0.812 to 0.915) | C | −13 % |
| a | 0 | 0, held at `THR_MDL_FAC` | none | held (not tested) | 0, held | none | held (not tested) |
| c | 0 | 0 | C | yes | 0 | C | yes |

**model-changed**

| Coefficient | Truth | `analyze` (90 %) | Grade | Pass | `model` (90 %) | Grade | Pass |
|---|---|---|---|---|---|---|---|
| thrust_per_kg | 7 | 7.005 (6.984 to 7.025) | B | yes (+0.1 %) | 6.986 (6.965 to 7.004) | C | yes (−0.2 %) |
| eff_x | 175 | 174.2 (168.5 to 182.0) | C | yes (−0.5 %) | 174.0 (169.0 to 178.6) | C | yes (−0.6 %) |
| eff_y | 140 | 138.1 (134.4 to 142.7) | B | yes (−1.4 %) | 138.6 (134.5 to 142.2) | B | yes (−1.0 %) |
| eff_z | 2.5 | 2.493 (2.455 to 2.549) | A | yes (−0.3 %) | 2.495 (2.450 to 2.534) | B | yes (−0.2 %) |
| inertia_xx | 0.04 | 0.04022 (0.03838 to 0.0417) | C | yes (+0.5 %) | 0.04016 (0.03901 to 0.04145) | C | yes (+0.4 %) |
| inertia_yy | 0.05 | 0.05073 (0.04893 to 0.05227) | B | yes (+1.5 %) | 0.05041 (0.04898 to 0.05206) | C | yes (+0.8 %) |
| inertia_zz | 0.06 | 0.06021 (0.05871 to 0.06132) | B | yes (+0.4 %) | 0.06000 (0.05891 to 0.06126) | C | yes (0.0 %) |
| damp_x | 0.625 | 0.610 (0.444 to 0.716) | C | yes (−2.5 %) | 0.627 (0.546 to 0.697) | C | yes (+0.3 %) |
| damp_y | 0.5 | 0.473 (0.395 to 0.557) | B | yes (−5.5 %) | 0.479 (0.402 to 0.544) | B | yes (−4.2 %) |
| damp_z | 0.4167 | 0.418 (0.349 to 0.496) | B | yes (+0.4 %) | 0.417 (0.339 to 0.484) | B | yes (+0.2 %) |
| delay + lag | 77.98 ms | 81.6 ms (77.7 to 85.7) | C | yes (+3.6 ms) | 80.5 ms (76.8 to 83.9) | C | yes (+2.5 ms) |
| mu_z (no criterion) | 1 | 0.943 (0.883 to 0.999) | B | −6 % | 0.892 (0.814 to 0.953) | C | −11 % |
| a | 0 | 0, held at `THR_MDL_FAC` | none | held (not tested) | 0, held | none | held (not tested) |
| c | 0 | 0 | B | yes | 0 (0 to 0.00005) | C | yes |

The changed run against the stock run (`analyze`, changed/stock against SIH's): thrust per kg
1.400 (1.400); eff_x 0.837 (0.875), eff_y 0.677 (0.700), eff_z 0.741 (0.750); damping 0.66,
0.48, 0.50 (0.625, 0.5, 0.5); delay plus lag +29.9 ms (+30.0): every ratio within its
coefficient's tolerance. The model command on each run alone: 5.7 and 5.8 s (4.4 and 3.8 s
with least squares, measured together).

The price is in the grades. An instrumented channel's residual keeps the noise least squares
fitted away, so its R² is lower (the stock run's roll in `analyze` 0.66 to 0.50; B needs 0.6),
and the yaw effectiveness' interval is 2.5 times wider; the roll and pitch intervals are about
as wide as before, now around the truth. So eff_x grades C where least squares gave B at
−5.6 %: honest, as least squares' A on eff_y at −11 % was the anti-goal. The delay plus lag now comes out 2 to
4 ms long where the ground truth gives 2 ms short; both within the 10 ms. The changed run's
`analyze` now grades the thrust per kg B (body z R² 0.61 against 0.60; the lag it shares moved)
and so proposes `MPC_THR_HOVER` 0.35, SIH's hover command (`test_sih_hover_command_and_check`
pins it per run; the stock run stays C, not proposed).

**stock-1** (Position mode, no doublets; PX4's attitude loop makes the setpoints): eff_x
198.3 (−0.9 %, A), eff_y 196.5 (−1.7 %, A), eff_z 3.334 (0.0 %, B), damping +8.4, +2.8,
+0.4 % (A, A, B), delay plus lag 52.6 ms (+4.7, B), first-stage F 2227, 4423, 1174; before,
eff_x −9.2 % and eff_y −12.4 % at C. The re-pinned grades (R-15): thrust per kg C; delay plus
lag B; eff_x, eff_y A; eff_z B; damp_x, damp_y A; damp_z B.

**The synthetic reproduction.** `model_flight_log` gained `gyro_feedback_noise` (rad/s per
axis, white per logged sample through a 40 Hz low-pass, `IMU_GYRO_CUTOFF`'s default): the
logged rates carry it, `xyz_derivative` carries its differences through the derivative filter,
and the synthetic rate loop flies on both (P on the rate, and a new D term of 2.5 on the
filtered derivative, PX4's D, which feeds the noise back most directly; 3 makes the loop
ring). The vehicle now logs `vehicle_rates_setpoint`. The default, 0.07, 0.07, 0.01 rad/s,
biases least squares at SIH's size; seeds 1 to 5, `bootstrap=0`:

| Fit | eff_x | eff_y | eff_z | damp_x | damp_y | damp_z | delay + lag |
|---|---|---|---|---|---|---|---|
| OLS, no feedback noise (seed 1) | +0.1 % | +0.2 % | +0.3 % | −0.2 % | +1.6 % | −8.9 % | 0.0 ms |
| IV, no feedback noise (seed 1) | +0.7 % | +0.8 % | +0.5 % | +1.3 % | +2.9 % | −7.1 % | +0.5 ms |
| OLS, default noise (seed 1) | −9.7 % | −7.7 % | +0.4 % | −14.8 % | −12.1 % | −6.3 % | +0.1 ms |
| OLS, default noise (mean, sd of 5) | −7.7, 4.0 | −6.1, 3.2 | +0.3, 0.8 | −10.4, 7.3 | −7.7, 6.4 | +3.7, 7.5 | +1.2, 1.5 |
| IV, default noise (seed 1) | +0.1 % | +0.2 % | +0.7 % | 0.0 % | +0.6 % | −6.8 % | −0.2 ms |
| IV, default noise (mean, sd of 5) | 0.0, 0.2 | 0.0, 0.4 | +0.4, 0.7 | −0.1, 1.8 | +0.9, 1.4 | −0.5, 9.5 | −0.1, 0.6 |

The slow Monte Carlo (`test_model_fit_calibration.py`, 20 seeds, the default flight now
closed loop, IV) passes: every coefficient unbiased (bias under 0.6 of its spread), the
intervals 0.73 to 1.67 times the estimates' spread, the truth inside 15 to 20 of 20; and the
bootstrap's quadratic search matches Nelder–Mead on each resample. The default synthetic fit
(200 resamples) takes 3.5 s.

**The public logs** (`analyze`, no vehicle file; the model analyzer alone timed apart):

| Log | Model job now | Instruments (first-stage F) | `analyze` | Model analyzer |
|---|---|---|---|---|
| `0e913883` | thrust 4.67 C; rotational parts, lag, drag not determined (as before) | none: roll 3.0, pitch 42.5, yaw 0.6, all least squares | 1.8 s | 0.29 s |
| `34d336ff` | thrust 3.17 C; roll 4.14 C, pitch 1.77 C (least squares, noted), yaw 1.55 C (was 1.29 B), yaw damping 0.42 C (0.31 B), roll and pitch damping −0.50 and −0.11 none (not physical; not determined before); delay plus lag 35.8 ms C (28.4) | yaw (561); roll 22.8 and pitch 8.2 least squares | 11.0 s | 2.62 s |
| `47d788e6` | thrust 4.40 C only (motors at 10 Hz: no rotational fit) | not asked | 1.4 s | 0.08 s |
| `5bb11f24` | not applicable (as before) | | 0.4 s | 0.01 s |
| `bf15f2d3` | not applicable (as before) | | 4.6 s | 0.02 s |
| `e8a25ffb` | not applicable (as before) | | 0.6 s | 0.01 s |
| `fe53b4ce` | thrust 5.64 C; delay plus lag 63.5 ms C (noted); roll damping −1.18 now none, "negative damping is not physical" | none: roll 4.0, pitch 8.5, yaw 11.6, all least squares | 4.2 s | 0.20 s |

Every log logs `vehicle_rates_setpoint` (at 51 to 223 Hz). On the real logs the setpoints are
weak instruments on most axes: these flights are gentle (Position mode, little stick), and the
rotational fits were weak to start with (R² 0.04 to 0.6); only `34d336ff`'s yaw is
instrumented. The model analyzer stays within the 5 s budget (2.62 s at most).

**What still misses.** Nothing of the acceptance. Not tested, as before: the thrust curve's
`a` (held), and a real log with known values. `μ_z` 6 to 13 % low on SIH (the velocity
estimate; above). On real logs whose setpoints are weak the rotational parts remain least
squares, noted and at C at best: the fix there is a flight with stick doublets (or Offboard
rate doublets), which makes the setpoints strong.

## Speed stability (2026-12-14)

Roll and pitch gained the moment of the air flowing across the rotors: `speed_x · v_y` and
`speed_y · v_x`, in rad/s² per m/s of body air velocity. The reason was four public logs
(Eschmann 2024, 53 to 75 s of flight each) whose damping came out negative on both axes.

**On synthetic flights it works, instruments included.** True damping 0.8 1/s, moment (−2.6,
2.3). Without the term the fit gives −0.77 and −0.59 with instruments, −0.86 and −0.68 without.
With it, over 40 noise seeds, the mean damping and moment are within 0.3 of one seed's spread
of the truth, and the 90 % intervals hold the truth in at least 37 of the 40. On 40
flights without a moment none is kept, and the fit is then the one without the term, to the last
digit. (On 60 and 75 s flights a little of one was kept on 1 and 2 of 48 axes.)

**How much of it the fit keeps.** In doublets the rate and the speed are correlated (0.8 on the
synthetic flight), so a moment and the damping beside it are uncertain together. Kept whole, a
moment that is not there costs the damping's precision. Left out, one that is there biases it. The
first version kept or dropped it whole, at grade C's limit. A moment of 0.2 on a 90 s flight then
came and went with the noise, and the joint fit below kept pitch's at 0.90 and dropped it at 1.1.
Now:

- The fit keeps the share `1 − 1/z²` of the moment (0 below z = 1), z the moment over its
  uncertainty: the positive-part James–Stein weight. The effectiveness, the damping and the trims
  are that far between the fits without it and with it. The outer parameters are those with the
  term whole.
- z is the moment's own or both axes' together, whichever is larger. One rotor drag at one height
  makes both, so over the effectiveness they are equal and opposite.
- Each resample takes its own share, so the damping's interval holds the doubt about the moment.
- The uncertainty is the spread over the resamples and `0.02 / v`, v the RMS of the speed flown.
  The second part is there because the model's own errors look like a moment, and the resamples all
  share them. On 34 simulated runs without a moment the fit found up to 0.063 rad/s² per m/s below
  0.6 m/s and 0.017 above 1.9 m/s (median 0.0006). `0.02 / v` covers 64 of those 68 axes. The other
  4 are on runs with changed rate gains. It is a starting value, set on the same runs it is tested on.
- A moment too uncertain for grade C is written with its value, graded none, because the damping
  was fitted beside it. Its source is `default`, as the format has no word for a part of a fit.
- An ungraded moment may not cost the damping its grade. If the damping grades only without the
  moment, that fit is taken, the damping grades C at most, and its note says why.

Without the second part of the uncertainty the rule failed. SIH's stock model kept −0.034 where the
truth is 0. It was fitted at 0.2 m/s and scored on flights at 2 to 3 m/s, where its pitch error
doubled (0.085 to 0.162 on `stock-1`). Setting the moment alone to 0 gave the old scores back.

24 seeds, both axes, true damping 0.8, about 0.2 m/s of speed:

| Flight, true moment (roll, pitch) | Damping's RMS error: whole or not | By share | Intervals that hold the truth: whole or not | By share |
|---|---|---|---|---|
| 45 s, none | 0.263 | 0.263 | 58 % | 58 % |
| 45 s, (−0.2, 0.2) | 0.343 | 0.343 | 8 % | 8 % |
| 45 s, (−2.5, 2.5) | 1.263 | 0.959 | 29 % | 52 % |
| 60 s, none | 0.193 | 0.193 | 77 % | 77 % |
| 60 s, (−0.2, 0.2) | 0.269 | 0.266 | 2 % | 31 % |
| 60 s, (−2.5, 2.5) | 0.598 | 0.376 | 75 % | 92 % |
| 75 s, none | 0.095 | 0.095 | 92 % | 92 % |
| 75 s, (−0.2, 0.2) | 0.151 | 0.133 | 27 % | 69 % |
| 75 s, (−2.5, 2.5) | 0.233 | 0.142 | 90 % | 94 % |
| 90 s, none | 0.027 | 0.027 | 92 % | 92 % |
| 90 s, (−0.1, 0.1) | 0.073 | 0.066 | 23 % | 52 % |
| 90 s, (−0.2, 0.2) | 0.096 | 0.068 | 54 % | 73 % |
| 90 s, (−0.3, 0) | 0.077 | 0.063 | 81 % | 81 % |
| 90 s, (−0.2, −0.2) | 0.093 | 0.078 | 58 % | 73 % |
| 90 s, (−2.5, 2.5) | 0.052 | 0.053 | 85 % | 85 % |
| default, none | 0.013 | 0.013 | 83 % | 83 % |
| default, (−2.5, 2.5) | 0.022 | 0.023 | 90 % | 92 % |
| default, (−0.1, 0.1) | 0.039 | 0.059 | 67 % | 33 % |

The last row is the price. At 0.2 m/s a moment of 0.1 is within what the model's errors can make,
so most of it is left out, although this synthetic flight has no such errors. At 2 m/s the limit is
a tenth of that.

**On simulated PX4 flights it is close to the truth.** These have strong instruments and a known truth. On
Gazebo's x500 the rotors' drag (0.248 N per m/s at hover) acts 58 mm above the centre of mass,
which makes 0.604 rad/s² per m/s, negative in roll and positive in pitch. `gz-model-step` gives
−0.639 (−0.678 to −0.600) and 0.567 (0.528 to 0.595), and its damping goes from −0.65 and −0.90
to 0.02 and −0.33 1/s where the vehicle has none. So the moment is within 7 %, though the truth
lies just outside pitch's interval. `gz-stock-1`, with no doublets, is further off: −0.548 and
0.712, with damping of −2.6 and −1.7. SIH has no such moment, and both its model runs
leave it out.

**On the four logs it helps where the flight moves enough.** Their logs have no rate setpoints,
so these are least squares fits.
Each log alone, then all four, 8 Hz band, without the propeller diameter, roll / pitch:

| Log | Damping without, 1/s | Damping with, 1/s | Moment, rad/s² per m/s | Delay + lag without | with |
|---|---|---|---|---|---|
| 64 | −1.66 / −1.03 | +0.26 / +0.45 | −3.61 / +2.33 | 29 + 12 ms | 17 + 34 ms |
| 65 | −1.57 / −1.06 | −0.75 / −0.07 | −2.24 (93 %, none) / +2.49 | 24 + 14 ms | 24 + 17 ms |
| 63 | −1.83 / −0.92 | −0.51 / −1.21 | −2.15 / +2.50 (79 %, none) | 57 + 0 ms | 57 + 1 ms |
| 66 | +1.17 / −1.43 | +1.16 / −1.59 | +0.05 (70 %, none) / −0.77 (80 %, none) | 82 + 0 ms | 82 + 0 ms |
| all four | −1.45 / −1.15 | −0.64 / −0.66 | −1.80 / +1.07 (96 %, none) | 38 + 0 ms | 40 + 0 ms |

In brackets: the share kept of a moment that is not graded.

Log 64 is the one flown hardest. Its damping is positive, but its intervals are wide (−0.5 to
1.2 and −4.4 to 2.4), so it still grades none. R² rises from 0.83 to 0.90 and 0.69 to 0.84.

**Held out, it helps, and not enough.** 1 s window error, roll / pitch, each log scored with the
model of the other three (grade C needs 0.3):

| Held out | Without the propeller diameter: kept or dropped whole | By share | With it: kept or dropped whole | By share |
|---|---|---|---|---|
| 64 | 0.796 / 1.32 | 0.749 / 1.32 | 0.919 / 1.62 | 0.715 / 1.43 |
| 65 | 0.538 / 0.600 | 0.536 / 0.558 | 0.656 / 0.697 | 0.659 / 0.634 |

At a fixed delay and lag, every version of the term makes held-out log 66 worse than none (the
part unexplained rises from 2.1 to 2.4 in roll and 1.1 to 1.6 in pitch). It is a quiet log that
neither model explains.

Open:

- **Closed (2026-12-15, `1cc9151`; confirmed 2026-12-26): a flight of about a minute or less gave a
  damping that was too low.** With few doublets the first-stage F stayed below the limit of 100, so
  the axis was fitted by least squares, which closed-loop bias pulls low. At 45 s that was 35 of 48
  axes. The limit is now 20. Without a moment, 24 seeds, both axes, the damping's mean and RMS error
  go from -0.207 and 0.263 to -0.016 and 0.093 at 45 s, from -0.129 and 0.193 to -0.003 and 0.037 at
  60 s, and from -0.028 and 0.095 to -0.004 and 0.028 at 75 s. The old code with its limit at 0 gives
  the same as the new one at 60 and 75 s. The 45, 60 and 75 s rows of the table above are from before
  the change. A log without rate setpoints (Eschmann 2024) is still fitted by least squares.
- **A small moment on a slow flight still biases the damping, and the grade does not show it**
  (the last row of the table above).
- **A moment written with its value and graded none** is used by the export and by validation like
  any other value. The export grades what comes from it none.
- **The fit takes longer.** On the i9-12900K `analyze`'s model job goes from 3.0 to 4.4 s on the
  slowest public log (`34d336ff`), from 2.6 to 2.6 on `model-changed`, 1.7 to 2.8 on `gz-model-2`
  and 0.34 to 0.95 on `fe53b4ce`. The `model` command goes from 27 to 48 s, 6.4 to 6.7, 10 to 15.5
  and 1.1 to 1.9. The 5 s budget no longer holds (Daniel, 2026-12-14: time is not an issue). The evidence is read at the optimum of the fit without the moments, and
  the next search starts from there with the full simplex: a fifth of it stayed at kinks of the
  cost.
- **The delay is flatter than its interval says.** On the four logs together the cost changes by
  0.001 between 37.5 and 40.5 ms, with a minimum near either end, and roll's damping by 0.15 1/s with
  it (−0.76 and −0.61).
- **On `34d336ff` `analyze` publishes moments from a fit that explains 5 to 7 % of the motion**
  (R²). Grade C has no R² condition, for these as for every other coefficient.
- **The term could change how an axis is solved, and no longer does.** On all of `34d336ff` it
  raises the strength of pitch's instruments (first-stage F) from 50 to 131, past the 100 that
  switches from least squares to instruments, and those gave R² −0.63. The weaker of the two F now
  counts, so pitch stays on least squares. It keeps a moment of 0.09 (C), R² goes from 0.03 to
  0.07, and the effectiveness from 1.9 to 4.2, next to roll's 4.9. Whether 100 is the right limit
  was not looked into.
- **`analyze`'s damping is 2 to 3 % low at 100 Hz** and its interval held the truth in 14 of 24
  cases (20 of 24 at the model file's 250 Hz). The same before and after the term; not looked
  into.
- **Not explained:** the missing lag in the joint fit. The quiet logs 63 and 66 ask for 57 to
  82 ms of pure delay and pull the shared time constants.

## `analyze` fits the whole flight (2026-12-14)

`analyze` fitted at most 240 s of a flight, the windows with the most motor activity, at 100 Hz, to
stay in 5 s. Daniel: an analysis is run once in a while, so accuracy comes before time, and the
user may choose. Measured against the truth, RMS error of the value and how many intervals hold it:

| | 100 Hz, 240 s (now `--fit fast`) | 250 Hz, 240 s | 250 Hz, all (now the default) |
|---|---|---|---|
| Roll damping, 24 synthetic flights | 4.0 %, 13 | 2.9 %, 21 | 1.5 %, 22 |
| Pitch damping, the same | 6.5 %, 12 | 4.4 %, 22 | 1.7 %, 18 |
| Yaw effectiveness, 31 SIH runs | 15.4 %, 24 | 15.5 %, 25 | 0.8 %, 24 |
| Yaw damping, the same | 29 %, 26 | 30 %, 27 | 2.4 %, 27 |
| Delay plus lag, the same | 9.4 %, 6 | 7.9 %, 6 | 7.5 %, 5 |
| Roll damping (median error) | 7.8 %, 23 | 6.9 %, 26 | 6.1 %, 25 |
| Pitch damping (median error) | 5.6 %, 27 | 5.4 %, 21 | 4.8 %, 21 |

- The rate corrects the low damping on the synthetic flights. The data corrects yaw: on long SIH
  flights the 240 s chosen can miss the yaw manoeuvres.
- **The cost:** pitch damping's intervals hold the truth less often on SIH (27 to 21 of 31). They get
  narrower, and the error that all the data shares stays. The delay and lag are 5 % long there and
  their intervals rarely hold the truth, at every setting. Not looked into.
- **Time of the fit alone**, on the i9-12900K: 45 s on the slowest public log (`34d336ff`, 892 s usable, 8 rotors)
  against 4.1, about linear in the seconds fitted. Under 2 s on the others.
- The SIH runs were fitted without their vehicle files, so roll and pitch effectiveness, which scale
  with the arm, were not compared.

## Other rulings (Task 8)

- **R-9, the thrust grades C on SIH.** (Superseded in part by R-16: the changed run's `analyze`
  now grades it B and proposes `MPC_THR_HOVER`; the stock run stays C.) The body z channel's
  R² is 0.51 to 0.60 (B needs 0.6):
  `specific_force.z` comes from `vehicle_acceleration`, which SIH v1.15.4 logs at 20 Hz, with
  SIH's accelerometer noise of 1.4 m/s² per sample on z through the 30 Hz filter and aliased by
  the 20 Hz logging; the ±15 % steps move it by about 1.5 m/s². The thrust per kg is still
  within 0.2 % with a ±0.3 % interval. Left as is; so `MPC_THR_HOVER` is not proposed on SIH,
  and the hover test checks the command and the "graded C" note instead of a proposal (R-14).
  `sensor_combined` at 250 Hz would give the channel a better R² (open).
- **R-10, the flight pattern's loop.** Offboard body-rate and thrust mode has no height or
  attitude hold, so `fly.py` closes its own loops between the manoeuvres (height on thrust from
  `MPC_THR_HOVER` with an integrator, attitude P on rates, position as a tilt of at most 11°);
  the manoeuvring axis is open loop during a doublet; the thrust steps hold the integrator.
  The brief's five doublets per axis and five steps take about 2.5 minutes, so the set is
  flown twice for its "about 5 minutes". Since the review's fix round each roll or pitch doublet
  waits until the tilt is under 5° (at most 10 s), and a tilt over 28° stops the pattern and
  lands (`fly.py` exits 1); the two runs here were flown before that change (their largest tilt
  was 21.5°).
- **R-11, the stock run's parameter file** is the existing `params/stock.params`, so stock
  means the airframe's `SIH_*` values (read back from the log in the tests).
- **R-12, SIH's step latency is 0** in the model's convention (above), established from the
  ground truth and pinned by a test; the lag criterion's truth is SIH's Euler lag as the
  model's exact lag, `−dt/ln(1 − dt/SIH_T_TAU)` (47.97 and 77.98 ms), with dt from the log
  (corrected in the review's fix round; it was `SIH_T_TAU`).
- **R-13, where acceptance is read.** On `analyze`'s results with the vehicle file (what
  `run_sitl.sh` writes; 240 s at 100 Hz), per run and coefficient; separately on the model
  file of the stock run (all samples, 250 Hz). The interval criterion is applied to
  `analyze`'s thrust and effectiveness and to the model file's. `c` passes when held, or when
  0 is inside its interval or it has none because it sits at the bound 0. `a` is checked only
  to be held at `THR_MDL_FAC` (source `held`, `log_parameter` in the model file): these flights
  cannot test it.
- **R-14, the hover test** (superseded in part by R-16: the test now pins per run whether
  `MPC_THR_HOVER` is proposed, 0.35 on the changed run's `analyze`, not proposed with the
  "graded C" note on the stock run) checks the model's hover command against SIH's within
  1 %, the hover check (info, under 10 %), and that `MPC_THR_HOVER` is not proposed with the "graded C"
  note, rather than a proposed value (R-9).
- **R-15, stock-1's grades are pinned** (superseded by R-16, which re-pinned them: thrust per
  kg C; delay plus lag B; eff_x, eff_y A; eff_z B; damp_x, damp_y A; damp_z B) as observed:
  thrust per kg C; eff_x, eff_y, eff_z C; damp_y, damp_z C; damp_x and the delay plus lag
  none.

## The public logs (Step 6)

(Task 8's run, least squares; since R-16 the table under R-16.)

`spectra-flight analyze` on the seven logs of `spike/logs` (no vehicle file), on a quiet
machine; the model analyzer's own time measured apart (`run_analyzers` with it alone):

| Log | What | Model job | Hover check | `analyze` | Model analyzer |
|---|---|---|---|---|---|
| `0e913883` | quad, unstable, 34 s | thrust 4.67 m/s² C; rotational parts, lag, drag not determined (intervals 2 to 10 times their value) | −8.1 % (info) | 1.7 s | 0.26 s |
| `34d336ff` | octo, 30 min | thrust 3.17 C; roll 4.06, pitch 1.68 C, yaw 1.29 B (damping 0.31 B); delay 28.4 ms with no lag, C; 225 s of 892 s fitted | +0.2 % (info) | 10.6 s | 2.04 s |
| `47d788e6` | quad, 21 min, motors at 10 Hz | thrust 4.40 C only; `c` 1.29 C; the rest "logged at 10 Hz" | −4.8 % (info) | 1.4 s | 0.08 s |
| `5bb11f24` | octo, little stick | not applicable: no in-air time above 3 m with the motor commands in range and finite | none | 0.3 s | 0.01 s |
| `bf15f2d3` | quad, flies well | not applicable: the same | none | 4.7 s | 0.02 s |
| `e8a25ffb` | octo | not applicable: no stretch of at least 1 s to fit | none | 0.6 s | 0.01 s |
| `fe53b4ce` | quad, vibrating | thrust 5.64 C; delay plus lag 63.5 ms C; roll damping −1.18 1/s C; the rest not determined | no estimate in the log | 4.2 s | 0.20 s |

No warning anywhere; no model finding on any log reaches grade A, and nothing is proposed.
Every model analyzer run is within the 5 s budget (Task 6). `0e913883` exits 1 from another
job's failing check. Two things to look at: `fe53b4ce`'s negative roll damping graded C (a
damping below 0 is not physical; the vibrating quad is the kind of log R-8 warns about), and
the three logs the model never runs on (the octo and quad FIFO logs fly low or in short
stretches).

## Calls to review

- **R-8, the closed-loop bias**: answered by R-16 (instrumental variables; the synthetic flight
  now feeds its noise back). To look at: the instrument set (the setpoint at 0.10 to 0.20 s
  and its derivative) and `IV_MIN_F` 100 were chosen on SIH's two runs and three public axes;
  the real logs here have weak setpoints on most axes, so on them the fit is still least
  squares, noted.
- **The grade does not see a bias.** It still cannot; what changed is that the fit names the
  case where a bias is possible (no setpoints or weak ones) and caps it at C, and the
  coefficients of a channel worse than its mean (R² below 0) or a negative damping grade none.
- **R-9, thrust grade C from `vehicle_acceleration` at 20 Hz** on SIH; whether `sensor_combined`
  should feed the model's specific force.
- **`mu_z` is 10 to 14 % low** on both runs (truth `SIH_KDV/SIH_MASS` = 1); not in the
  acceptance, not looked into (the same 20 Hz specific force, or the estimator's velocity, as
  in the drag record's R-23).
- **The pre-flight rulings** of the plan's ledger (R1 to R6): Task 2 may edit `tests/synth.py`;
  the synthetic flight takes any rotor count; `ModelFit.residual_rms`;
  `MATCH_DERIVATIVE_FILTER`; `tau_d`/`tau_m` graded on the sum unless split; Task 7's drag
  coefficients tested by patching the drag job. And the build's: `V_ref` the median over the
  kept samples; the bootstrap's quadratic surrogate; `analyze` fits 240 s at 100 Hz (so its
  intervals are wider than the model file's); the gap threshold scales with the topic's
  period.
- **R-7, `THR_MDL_FAC` after `actuator_motors`** (Task 6, a spec defect fixed): the model's input
  is the ESC command recovered through `THR_MDL_FAC`, and the hover check and `MPC_THR_HOVER`
  are thrust demands. Every log here flies `THR_MDL_FAC` 0, so it is exercised on the
  synthetic flight only.

## Not done, and open

- **An unbiased rotational fit in closed loop** (R-8): done by R-16 where the log's rate
  setpoints are strong instruments; not on the public logs' gentle flights (least squares,
  noted). `μ_z` stays 6 to 13 % low on SIH: the estimated velocity's error, not feedback (an
  instrument for `w_z` would answer it).
- **The thrust curve's `a` on SIH**: "`a` within 0.05 of 0" is not tested. The pattern's ±15 %
  thrust steps span 0.20 of the command per rotor against the 0.40 needed (Task 8's message
  said 0.82 and 1.60, summed over the four), so `a` is held at `THR_MDL_FAC` 0; a pattern with
  steps over the command's range would test it. The synthetic flight tests it, a linear
  vehicle's `a` = 0 included (final review).
- **A real flight with known values**: the model has met SIH and the public logs only; no log
  with a measured inertia, thrust stand κ or a `THR_MDL_FAC` other than 0.
- **The thrust curve's `a` and the voltage exponent `c` on a log that fixes them**: every SIH
  and public flight here spans too little command to fit `a` (it is held), SIH's thrust ignores
  the voltage, and `c` came out 0.16 and 1.29 (C) on two public logs with nothing to check them
  against.
- **Validation and export** (the next milestone): hold-out replay, which would also show what
  R-8 leaves in the residual.
- **Small things seen**: the stock run's `analyze` lag interval (39.6 to 40.6 ms) does not hold
  its own value (39.5 ms; the interval is the resamples' sum of delay and lag; since 2026-12-14
  every interval is widened to hold its value); `c` at its bound
  0 is written with no interval (since the final review with the note "at its bound (0) in the
  fit and in every resample"); `fe53b4ce`'s negative damping graded C (now none, R-16). On
  the closed-loop synthetic flight `analyze`'s thrust per kg comes out 1.4 % high (0.2 % with
  every sample): its 240 s selection, by command variance, moves with the noise's command
  jitter, and the thrust is at the selection's V_ref.

## Final review

The whole-branch review's findings, fixed (`final-fixes-report.md` in the build's working
notes has the commands and the tests):

- **Grades.** A negative effectiveness clear of 0 (mirrored rotor positions fit eff_x −200 with
  a narrow interval and graded A) now grades none, "the effectiveness is negative: the rotor
  positions or their order do not match the motors", the inertia says so, and
  `model.rotor_check` warns; a negative value whose interval holds 0 is "not distinguishable
  from 0". A negative `μ_z` grades none. `a` is graded on its absolute half-width, as `c` is:
  a linear vehicle's `a` = 0 (0.0005, 90 %: 0 to 0.005) grades A and proposes `THR_MDL_FAC` 0
  (it graded none, "1000 % of the value wide"). A parameter at its bound in the fit and every
  resample says so in its note, without a cap on its grade. The identified inertia carries its
  effectiveness's caveat. The rotational findings name the geometry's source with or without a
  mass. The thrust finding's span and the held `a`'s are one number, per rotor, 1st to 99th
  percentile.
- **Samples.** Any dropped sample splits a stretch (a 66 ms saturation did not).
- **The model file** has a version 1 contract the reader enforces (model_file.py's docstring;
  the grade/source table there), and its notes' paths are POSIX.
- **The model command** survives a failing drag job (the drag is not determined, with the
  error), prints its progress on stderr unless `--quiet`, refuses an `--out` that is one of its
  logs, names the logs without setpoints in the bias note, and computes the excitation with
  each flight's own geometry.
- **Docs.** This headline; R-9, R-14 and R-15 marked as superseded where R-16 changed them;
  the outer criterion `e'P_Z e / e'e` (it had a stray `n`); the design's dated amendments (the
  bootstrap's surrogate, the 5 s budget, the grades, the contract); the README's model file
  example regenerated.
