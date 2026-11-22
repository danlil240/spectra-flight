# Vehicle model, multicopter: record

2026-11-22. What was built for the [vehicle model design](2026-11-22-vehicle-model-multicopter.md)
(the plan: [docs/plans/2026-11-22-vehicle-model-multicopter.md](../plans/2026-11-22-vehicle-model-multicopter.md)),
the numbers it gave on PX4 SIH and the public logs, and what moved on the way. Built in eight
tasks on the branch `vehicle-model-multicopter`, each reviewed. The rulings taken while building
are Claude's; those that change a reading of the design or the plan are R-n below, and the ones
to look at again are under "Calls to review".

**The headline.** On SIH the thrust per kg comes back within 0.2 % and moves with `SIH_T_MAX`
(5 → 7 N: 5.002 → 7.002 m/s²), and the hover command matches SIH's to the third decimal (the
tests hold it to 1 %). The rotational parts do not meet the spec's acceptance: the pitch
effectiveness is 9 to 15 % low, yaw 4 to 6 %, roll −5.6 % on the stock run's `analyze` (within
5 % elsewhere), the stock run's I_yy +13 to +18 %, the damping 14 to 54 % low or not determined,
and the delay plus lag 3 to 17 ms short (beyond the 10 ms on the changed run), several of them
graded A or B. The thrust curve's `a` was not tested: the flights' steps are too small to fit
it, so it is held at `THR_MDL_FAC` 0. The cause is found and is not in the code (R-8): SIH's gyro noise is
large and PX4's rate loop feeds it into the motor commands, so the equation-error fit's
measurement noise is correlated with its regressor. The same samples with SIH's noise-free
ground truth in place of the logged rates and angular acceleration fit within the acceptance
(effectiveness within 2 %, damping within 3 %). The controller ruled (R9 of the plan's ledger)
that a follow-up task adds an instrumental-variables solve for it.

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
damp_x, and its intervals for eff_y and eff_z (22 in all). Thin margin: model-changed's
`analyze` inertia_yy passes by 0.5 %, so another machine's floating point could flip it.

**What it means beyond SIH.** A real IMU's gyro noise is one to two orders smaller, but
vibration in the gyro feeds back the same way, and the grade cannot see it: on SIH eff_y came
out 11 % low at grade A. The README says so.

## Other rulings (Task 8)

- **R-9, the thrust grades C on SIH.** The body z channel's R² is 0.51 to 0.60 (B needs 0.6):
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
- **R-14, the hover test** checks the model's hover command against SIH's within 1 %, the
  hover check (info, under 10 %), and that `MPC_THR_HOVER` is not proposed with the "graded C"
  note, rather than a proposed value (R-9).
- **R-15, stock-1's grades are pinned** as observed: thrust per kg C; eff_x, eff_y, eff_z C;
  damp_y, damp_z C; damp_x and the delay plus lag none.

## The public logs (Step 6)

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

- **R-8, the closed-loop bias** (above): the main open question of the milestone. Choices: a
  lower `FIT_BAND_HZ` (2 to 3 Hz fixes SIH's point values; costs lag resolution; re-pins the
  synthetic tests), instrumental variables (the rate setpoint, which the noise does not drive,
  as the instrument; a design change to the inner solve), or output error (the validation
  milestone's replay). And the synthetic flight should feed its noise back through its
  controller, so the tests can see this at all.
- **The grade does not see a bias.** eff_y graded A on the stock model file at −11 %, damp_z
  B at −53 % on the changed run. A grade is the interval's width and R²; neither sees a
  correlated error. Worth a line in the findings, or a check against a second method.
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

- **An unbiased rotational fit in closed loop** (R-8): the acceptance on SIH is not met for the
  pitch and yaw effectiveness, the roll effectiveness on the stock run's `analyze` (−5.6 %),
  the stock run's I_yy (+18 % in `analyze`, +13 % in the model file), the damping and the
  changed run's lag. A follow-up task adds an instrumental-variables solve (the plan's R9).
- **The thrust curve's `a` on SIH**: "`a` within 0.05 of 0" is not tested. The pattern's ±15 %
  thrust steps span 0.82 of the summed command against the 1.60 needed, so `a` is held at
  `THR_MDL_FAC` 0; a pattern with steps over the command's range would test it.
- **A real flight with known values**: the model has met SIH and the public logs only; no log
  with a measured inertia, thrust stand κ or a `THR_MDL_FAC` other than 0.
- **The thrust curve's `a` and the voltage exponent `c` on a log that fixes them**: every SIH
  and public flight here spans too little command to fit `a` (it is held), SIH's thrust ignores
  the voltage, and `c` came out 0.16 and 1.29 (C) on two public logs with nothing to check them
  against.
- **Validation and export** (the next milestone): hold-out replay, which would also show what
  R-8 leaves in the residual.
- **Small things seen**: the stock run's `analyze` lag interval (39.6 to 40.6 ms) does not hold
  its own value (39.5 ms; the interval is the resamples' sum of delay and lag); `c` at its bound
  0 is written with no interval; `fe53b4ce`'s negative damping graded C.
