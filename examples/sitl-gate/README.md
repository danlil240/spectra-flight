# A SITL gate on PX4 SIH

One script flies a scripted test flight in PX4's simulator, copies the log out and checks it
with `spectra-flight analyze --checks checks.yaml`; its exit code is the result. Fly it with
stock parameters and it passes; fly it with a bad parameter change and it fails, naming the
check. A parameter or firmware change in a vehicle repository can be gated on it the same way.

```
./run_sitl.sh params/stock.params runs/stock               # exit 0
./run_sitl.sh params/bad_rate_gain.params runs/bad          # exit 1: Pitch rate overshoot
./run_sitl.sh params/weak_position_gain.params runs/weak    # exit 1: Hover hold, Mission tracking
```

Files here:

- `run_sitl.sh [PARAM_FILE] [OUT_DIR]`: starts the PX4 development container, builds `px4_sitl`
  once into a named Docker volume, starts `make px4_sitl sihsim_quadx` headless (with
  `SIM=gz`, Gazebo's x500: see [Gazebo](#gazebo-simgz)) with
  `SDLOG_PROFILE` 17 and the parameter file applied, runs `fly.py`, copies the log to
  `OUT_DIR/flight.ulg` (with `fly.log` and `px4.log`), checks that the log holds the
  parameter file's values (`check_params.py`) and runs the analysis. Needs Docker,
  `spectra-flight` on the PATH (or `SPECTRA_FLIGHT` set to the command) and the Python it is
  installed in as `python3` or `python` (or `PYTHON` set to it, for pyulog); POSIX `sh`, so it
  runs on Linux, in WSL and in Git Bash on Windows. `FLY_ARGS` is passed to `fly.py`
  (`FLY_ARGS="--pattern drag"` flies the drag pattern, `"--pattern model"` the model
  pattern), `FLY_TIMEOUT` limits the flight
  (900 s, 1800 s for the drag pattern) and `VEHICLE` gives the analysis a vehicle data file
  (`--vehicle`). `EXPORT=DIR` and `PLAN=DIR` fly an export and a replay plan: see
  [Flying a replay](#flying-a-replay).
- `check_params.py PARAM_FILE LOG`: exit 0 when the log starts with every `NAME VALUE` of the
  file, 2 naming each parameter it does not (a name PX4 does not know, a value it did not
  take).
- `fly.py [--pattern gate|drag|model|replay|crash] [--plan FILE] [--failure motor|battery|gps|rc|kill]`: the flight, with MAVSDK on
  `udpin://0.0.0.0:14540`. The
  default, `gate`: arm, take off to 10 m, 30 s in
  Position mode with centred sticks (manual control input at 20 Hz, then
  `start_position_control`), a four-waypoint mission (an 80 m square) at 8 m/s, 20 s of
  offboard velocity setpoints (a 2 m/s square), return and land. The centred sticks go on until
  the landing, so that no mode sees manual control lost. Exits 1 on any MAVSDK error or a step
  that does not finish in time. `drag`: see [The drag pattern](#the-drag-pattern); `model`:
  see [The model pattern](#the-model-pattern); `replay`: see
  [Flying a replay](#flying-a-replay); `crash`: hovers cleanly for 15 s at 15 m then injects the
  chosen `--failure` (`SYS_FAILURE_EN=1` for `motor`/`battery`/`gps`/`rc`, or mid-air `kill`)
  for testing `spectra-flight crash`.
- `replay_lib.py`: the replay pattern's helpers (reading a plan, the setpoint held at a time
  and its `SET_ATTITUDE_TARGET`, the command that enters Offboard, the height band, merging
  parameter files, the flight's time limit), standard library only.
  `run_sitl.sh` runs it on the host too: `replay_lib.py merge FILE [FILE ...]`,
  `replay_lib.py flight-time PLAN.json`, `replay_lib.py target PLAN.json`,
  `replay_lib.py export-target DIR` (an export's `target`, from its `manifest.json`),
  `replay_lib.py export-model DIR` (a Gazebo export's model: the one folder under `model/`) and
  `replay_lib.py rotor-count PARAMS` (a plan's `CA_ROTOR_COUNT`).
- `requirements.txt`: MAVSDK for `fly.py`, installed into the build volume.
- `checks.yaml`: the checks, with limits set from the runs below.
- `params/*.params`: one `NAME VALUE` per line. `stock.params` states the PX4 defaults of the
  parameters the bad files change; `bad_rate_gain.params` triples `MC_ROLLRATE_P` and
  `MC_PITCHRATE_P`; `weak_position_gain.params` puts `MPC_XY_P` at a third;
  `drag_kdv015.params` and `drag_kdv030.params` set SIH's drag (`SIH_KDV` 0.15 and 0.30,
  `SIH_MASS` 1.0) for the drag pattern; `model-changed.params` changes SIH's thrust, inertia,
  yaw torque and motor lag for the model pattern; `gz-truth.params` puts the x500's
  `SIM_GZ_EC_MINn` at 0 (its thrust then `T_max·u²`, the model's curve at `a` = 1) and
  `MPC_THR_HOVER` at that curve's hover command, 0.77, for the Gazebo truth run.
- `vehicles/sih-stock.yaml`, `vehicles/sih-changed.yaml`: vehicle data files with SIH's own
  physics (mass, arms, torque per thrust) for the model pattern's analysis (`VEHICLE`);
  `vehicles/gz-x500.yaml` the same for Gazebo's x500 (its SDF's whole mass, rotor links and
  `momentConstant`).
- `github-workflow.yml`: the same as a GitHub Actions workflow, for a vehicle repository's
  `.github/workflows/`.

## Exit codes

| Code | Meaning |
|---|---|
| 0 | No check of level `fail` is broken (with `PLAN`, which runs no checks: the replay was flown and its parameters applied) |
| 1 | At least one check of level `fail` does not hold; the table printed names it |
| 2 | The log, the check file, the parameter file, the export or the plan cannot be used, or the log does not hold the parameter file's values |
| 3 | An internal error in spectra-flight |
| 4 | The simulation or the flight failed: there is no log to check (see `fly.log`, `px4.log`) |

## What it runs on

| | |
|---|---|
| PX4 | `v1.15.4`, shallow clone, only the submodules `px4_sitl` uses |
| Container | `px4io/px4-dev-simulation-jammy@sha256:ba6f790b63f8fec427aaf174a7cb6a89950c69083653e7f67543f49b9ce20928` (built 2024-06-12) |
| Simulator | SIH, `sihsim_quadx` (airframe 10040), 250 Hz, real time; with `SIM=gz` Gazebo `gz-garden` (`gz sim` 7.7.0, in the container), `gz_x500` (airframe 4001, PX4-gazebo-models `d754381a`), headless, real time |
| MAVSDK | `mavsdk==3.17.4` (Python, gRPC; `mavsdk` 4 is a different API) |
| Build volume | `spectra-flight-px4-v1.15.4` |

Override them with `PX4_TAG`, `PX4_IMAGE` and `PX4_VOLUME`. The first run clones and builds
into the volume (about 7 minutes on 32 cores, before the flight); a later run takes about
four minutes, of which the flight is about three.

How the parameters get in: PX4's SITL startup script sources the first `px4-rc.params` on the
`PATH` after the airframe defaults and before any module or the logger starts.
`run_sitl.sh` writes one with `param set` lines and puts it first on the `PATH`. Each run
starts from a fresh parameter file and an empty log folder. Each value must be a number, and a
CR at a line's end (a CRLF checkout) is dropped. PX4 reports a parameter it does not know on
its console and boots on, so after the flight `check_params.py` reads the parameters back
from the log and the gate exits 2 on any difference, before the analysis: a file that did not
apply never passes as a stock flight. The repository's `.gitattributes` keeps `*.sh` and
`*.params` LF in every checkout.

## The limits

Three stock flights, one flight of each bad change, and the limit chosen: at least 30 % above
the stock maximum and below the bad value.

| Check | Stock (3 runs) | Tripled rate P | `MPC_XY_P` / 3 | Limit |
|---|---|---|---|---|
| Hover hold, m | 0.42, 0.41, 0.41 | 0.41 | **0.84** | 0.6 |
| Mission tracking, m | 0.97, 1.02, 0.97 | 0.96 | **2.16** | 1.5 |
| Pitch rate overshoot | 0.07, 0.07, 0.11 | **0.34** | 0.04 | 0.20 |
| Roll rate overshoot | -, -, 0.04 | - | - | 0.20 |
| Roll, pitch rate oscillation, rad/s | 0 | 0 | 0 | 0.05 |
| Unanswered commands | 0, 0, 0 | 0 | 0 | 0, required |

- **Hover hold** is `mode == POSITION and speed_setpoint < 0.2`. `speed_setpoint` is the
  demand (`trajectory_setpoint` velocity), at most 0.08 m/s through the centred-stick hover,
  so the whole hover is selected (29.5 to 31.3 s). It is not the position controller's own
  velocity setpoint (`vehicle_local_position_setpoint`), which adds `MPC_XY_P` times the
  position error: `< 0.2` on that one kept only the samples with less than about 0.2 m of
  error (13 s of the 30). In Hold the demand's velocity is unset (position only), so a hover
  in Hold is selected with `mode == HOLD` alone.
- **Roll rate overshoot** is measured in one stock run of three: in the others the analyzer
  reports that the response first moves the wrong way (the rate setpoint follows the attitude
  in these modes). It is not `required`; pitch is.
- **Oscillation**: SIH shows no oscillation peak even with the rate P gains quadrupled
  (`MC_ROLLRATE_P` and `MC_PITCHRATE_P` at 0.60, one run). The checks stay for a vehicle or a
  simulator that does; the tripled rate gain is caught by the pitch overshoot.

## The logs

`run_sitl.sh` writes about 55 MB of log per flight. Keep them outside git: the regression tests
marked `sitllog` read `stock-1`, `stock-2`, `stock-3`, `bad_rate_gain` and `weak_position_gain`
from `spike/sitl-logs/` (or `SPECTRA_FLIGHT_SITL_LOGS`):

```
for n in 1 2 3; do ./run_sitl.sh params/stock.params ../../spike/sitl-logs/stock-$n; done
./run_sitl.sh params/bad_rate_gain.params ../../spike/sitl-logs/bad_rate_gain
./run_sitl.sh params/weak_position_gain.params ../../spike/sitl-logs/weak_position_gain
```

Two flights with the same parameters are not identical (SIH's sensor noise, timing); the
stock values above moved by up to 0.05 m between runs, and Mission mode is sometimes refused
for a moment after the upload (`fly.py` tries again).

## The drag pattern

`fly.py --pattern drag` flies the flight the drag fit (`drag_fit`, job `drag`) needs, so that
the fit can be checked against SIH's own drag:

```
FLY_ARGS="--pattern drag" ./run_sitl.sh params/drag_kdv015.params ../../spike/sitl-logs/drag-kdv015
FLY_ARGS="--pattern drag" ./run_sitl.sh params/drag_kdv030.params ../../spike/sitl-logs/drag-kdv030
```

- Take off to 15 m, then Offboard velocity setpoints (`VelocityNedYaw`, 10 Hz): legs at 2, 4,
  6, 8 and 10 m/s, out and back on the north-south line, then on the east-west line. Each leg
  holds its speed for 6 s, counted from when the velocity along the leg reaches 90 % of it, and
  a 2 s hold at zero velocity follows. The set is flown at yaw 0, 90, 180 and 270°, with 5 s
  at zero velocity after each turn, so that every leg is flown along both body axes in both
  directions and the wind can be told from the accelerometer biases. The down setpoint holds
  15 m (0.5 /s, at most 1 m/s). Then return and land.
- About 14.5 minutes of flight (13 of them legs) and about 18 minutes for the whole run;
  `run_sitl.sh` allows 1800 s for it. The 10 m/s legs stay under `MPC_XY_VEL_MAX` (12 m/s);
  the velocity steps tilt the vehicle to 48° for a moment (`MPC_TILTMAX_AIR` is 45°, the
  attitude overshoots it). No leg was refused or failed to reach its speed.
- SIH v1.15.4's drag is `−SIH_KDV · v` on the inertial velocity, divided by `SIH_MASS`: linear,
  with no speed-squared term and no wind. The fit's MCOEF is referred to sea level
  (`a = −MCOEF·√(ρ/1.225)·u`), so it should come out as
  `SIH_KDV / SIH_MASS / √(ρ̄/1.225)`, with ρ̄ the mean logged `vehicle_air_data.rho` (1.219
  here, so 0.1503 and 0.3007), and BCOEF should be "not resolved": either the interval
  reaches 0, or it lies wholly above 200 kg/m², the largest `EKF2_BCOEF_X|Y`, which EKF2 cannot
  represent.
- The checks of `checks.yaml` are run too and fail Hover hold and Mission tracking (this flight
  has neither mode), so the run exits 1; the drag findings are what it is for.

| Run | MCOEF fitted (95 %) | Expected | Wind | Bias x, y | BCOEF | Grade | Proposed |
|---|---|---|---|---|---|---|---|
| `drag-kdv015-first` | 0.144 (0.138 to 0.147) | 0.150 (−4.2 %) | 0.35 m/s | −0.01, −0.02 m/s² | x: above 723 kg/m²; y: 372 to 6011 kg/m², beyond EKF2 | B (R² 0.62) | `EKF2_BCOEF_X` 200, `EKF2_BCOEF_Y` 200, `EKF2_MCOEF` 0.14 |
| `drag-kdv015` | 0.145 (0.141 to 0.147) | 0.150 (−3.6 %) | 0.36 m/s | −0.00, −0.04 m/s² | above 2252, 833 kg/m² | B (R² 0.62) | `EKF2_BCOEF_X` 200, `EKF2_BCOEF_Y` 200, `EKF2_MCOEF` 0.14 |
| `drag-kdv030` | 0.291 (0.285 to 0.294) | 0.301 (−3.1 %) | 0.23 m/s | +0.03, +0.05 m/s² | above 990, 609 kg/m² | A (R² 0.84) | `EKF2_BCOEF_X` 200, `EKF2_BCOEF_Y` 200, `EKF2_MCOEF` 0.29 |

`drag-kdv015-first` and `drag-kdv015` are two flights with the same file; all three runs pass
the same acceptance tests.

- **The MCOEF comes out 3 to 4 % low, and its interval misses the truth** (a known limit).
  The fit uses the estimator's velocity, which runs 1 to 2.5 % fast on the long legs against
  SIH's ground truth (`vehicle_local_position_groundtruth`); with the ground truth in its place
  the same samples give 0.148, 0.149 and 0.300 (−1.7, −0.9 and −0.4 %). The interval covers the
  fit's own noise, not the velocity estimate's error.
- **The residual is mostly sensor noise.** SIH adds accelerometer noise of 0.5, 1.7 and
  1.4 m/s² (x, y, z) per sample, and `vehicle_acceleration` is logged at 20 Hz after its
  30 Hz filter, so a 10 Hz bin holds about 0.6 m/s² of noise on body y. With `SIH_KDV` 0.15
  the drag reaches only 1.5 m/s², so the fit explains 61 to 62 % of the signal: grade B by the
  residual, with R² 0.617 and 0.624 against the B threshold of 0.6, a margin of two
  hundredths (a known limit). With 0.30, 84 % (A).
- **The wind (0.2 to 0.4 m/s) and the biases (up to 0.05 m/s²)** come from the estimator's
  accelerometer bias correction: the same fit on `sensor_combined`'s raw accelerometer gives a
  wind under 0.04 m/s and biases under 0.004 m/s².
- **A speed-squared term beyond EKF2's range.** In `drag-kdv015-first` the body y term comes
  out statistically "resolved": its interval just clears 0, but as a BCOEF it is 372 to
  6011 kg/m², all above the 200 EKF2 can hold. With ground-truth velocity it
  is not resolved, so it is the velocity estimate's error, not drag. Such a term counts as not
  resolved (the finding says the drag is below what `EKF2_BCOEF_Y` can represent): it does not
  enter the grade, and 200 is proposed. Before that rule this flight graded none.
- **The tilt cross-check reads −10.2, −10.9 and −7.7 %** (the fit's drag projected on the
  attitude's, −g·R_bn[2, 0:2]), inside its 20 % warning margin. Most of it is between SIH's
  accelerometer and its attitude, not in the fit: the bias-corrected accelerometer itself
  reads −7.6, −7.5 and −4.8 % against the attitude on the same steady samples, worst on the
  slowest legs (−10 to −31 % at 0 to 3 m/s, where the drag is a few tenths of a m/s² and an
  offset of a few hundredths, which varies with heading, is a large share of it). The fit
  adds 2.6 to 3.4 points, about its MCOEF's error (3 to 4 %). Solving with the wind held at 0 changes it by
  under 1 point, so the 0.2 to 0.4 m/s solved wind is not the cause.

The tests marked `sitllog` read `drag-kdv015-first`, `drag-kdv015` and `drag-kdv030` as well.

## The model pattern

`fly.py --pattern model` flies the flight the vehicle model (job `model`, and
`spectra-flight model`) needs, so that the fit can be checked against SIH's own physics:

```
FLY_ARGS="--pattern model" VEHICLE=vehicles/sih-stock.yaml \
    ./run_sitl.sh params/stock.params ../../spike/sitl-logs/model-stock
FLY_ARGS="--pattern model" VEHICLE=vehicles/sih-changed.yaml \
    ./run_sitl.sh params/model-changed.params ../../spike/sitl-logs/model-changed
```

- Take off to 10 m and hover 10 s in Hold, then Offboard body-rate and thrust setpoints
  (`AttitudeRate`, 50 Hz) from a loop in `fly.py` that holds the height (thrust, from
  `MPC_THR_HOVER` with an integrator), the attitude and the start position (as a tilt of at
  most about 11°) between the manoeuvres: 10 s to settle the trim, then five doublets on each
  of roll, pitch and yaw rate (0.5 s at +A, 0.5 s at −A, the axis open loop; A is 40°/s on
  roll and pitch, which tilts the vehicle about 20°, and 60°/s on yaw) and five vertical steps
  (the thrust 15 % above the trim for 1 s, then 15 % below; `--step FRACTION` in `FLY_ARGS`
  sets another size, at most 0.5), each followed by 4 s of hold; the whole set twice. Then Position mode, 5 s, and land. About 5 minutes in the air and 8 minutes
  for the whole run.
- The checks of `checks.yaml` fail Hover hold and Mission tracking (this flight has neither),
  so the run exits 1; the model findings are what it is for.
- SIH v1.15.4's multicopter (`sih.cpp`) is the model's reduced form exactly: thrust per motor
  `SIH_T_MAX·u` (linear, so `a` = 0), roll and pitch moments `SIH_L_ROLL·SIH_T_MAX` and
  `SIH_L_PITCH·SIH_T_MAX` per unit command difference, yaw `SIH_Q_MAX` per unit, a first-order
  motor lag `SIH_T_TAU` (Euler, per 4 ms step), drag `−SIH_KDV·v`, damping `−SIH_KDW·ω`,
  inertia `SIH_IXX/IYY/IZZ`, mass `SIH_MASS`, and no voltage effect. The airframe allocates with
  rotors at (±1, ±1) m (`CA_ROTORn_PX/PY`) but SIH's arms are 0.2 m, so the vehicle files give
  the positions at ±`SIH_L_ROLL`, ±`SIH_L_PITCH` in the airframe's rotor order and signs, the
  mass `SIH_MASS` and `torque_to_thrust_m = SIH_Q_MAX / SIH_T_MAX`. The truth is then
  thrust per kg `SIH_T_MAX/SIH_MASS`, effectiveness `SIH_T_MAX/SIH_IXX`, `SIH_T_MAX/SIH_IYY`
  (per metre of arm) and `SIH_Q_MAX/SIH_IZZ`, damping `SIH_KDW/I`, and no delay with a lag of
  `−dt/ln(1 − dt/SIH_T_TAU)` (47.97 and 77.98 ms for 50 and 80 at SIH's dt of 4 ms): SIH
  applies a command from the step after the one it is logged at, which the model's lag already
  counts, and SIH's per-step Euler lag is the model's exact held-step lag with that time
  constant.

`analyze` with the vehicle file, against SIH (the spec's acceptance: 5 % on thrust and
effectiveness, 10 % on inertia, 30 % on damping, 10 ms on the lag):

| | Stock: truth | identified | Changed: truth | identified |
|---|---|---|---|---|
| Thrust per kg, m/s² | 5.0 | 5.002 (C) | 7.0 | 7.002 (C) |
| Roll effectiveness, rad/s²/m | 200 | 188.9 (B), −5.6 % | 175 | 180.7 (C), +3.3 % |
| Pitch effectiveness, rad/s²/m | 200 | 169.2 (B), −15.4 % | 140 | 127.9 (B), −8.6 % |
| Yaw effectiveness, rad/s² | 3.33 | 3.14 (A), −5.9 % | 2.5 | 2.34 (A), −6.3 % |
| Inertia xx, yy, zz, kg·m² | 0.025, 0.025, 0.03 | 0.0265, 0.0296, 0.0319 | 0.04, 0.05, 0.06 | 0.0387, 0.0547, 0.0641 |
| Damping x, y, z, 1/s | 1.0, 1.0, 0.83 | none, 0.59, 0.67 | 0.63, 0.5, 0.42 | none, none, 0.19 |
| Delay plus lag, ms | 48.0 | 39.5 (−8.5) | 78.0 | 62.4 (−15.6) |
| Hover command (PX4's estimate) | 0.490 | 0.490 (+3.9 %) | 0.350 | 0.350 (+4.0 %) |

(The hover command agrees to the third decimal; the tests hold it to 1 %. The thrust curve's
`a` is held at `THR_MDL_FAC` 0, not fitted: the ±15 % steps span too little of the command.)

- **The thrust is right to 0.05 %; the rotational parts mostly come out low.** SIH adds gyro
  noise of 0.14, 0.07 and 0.03 rad/s per sample (x, y, z) and PX4's rate loop feeds it into the motor
  commands, so the noise in the logged angular acceleration is correlated with the torque the
  fit predicts from those commands: the effectiveness, the damping and the lag are biased low,
  with grades of A and B (an interval covers the fit's scatter, not a bias). Replacing the
  logged rates with SIH's noise-free ground truth on the same samples gives every coefficient
  within the acceptance (effectiveness within 2 %, delay plus lag 46 and 76 ms against 48 and
  78). A known limit
  of the fit (the record's R-8), kept in the tests as strict expected failures.
- **The thrust grades C**: `vehicle_acceleration` is logged at 20 Hz, with SIH's accelerometer
  noise (1.4 m/s² per sample on z), so the body z channel's R² is about 0.5 to 0.6. Nothing is
  proposed.
- The numbers, the method and the model file: the
  [record](../../docs/design/2026-11-22-vehicle-model-multicopter-record.md).

The tests marked `sitllog` read `model-stock` and `model-changed` as well, and `stock-1` with
the stock vehicle file.

## Flying a replay

`run_sitl.sh` flies an export of a vehicle model and a replay plan of a real log, for
`spectra-flight compare` (from the repository root; the plan is written once and kept):

```
spectra-flight replay-plan spike/sitl-logs/stock-1/flight.ulg --to sih --out spike/sitl-logs/plans/stock-1
spectra-flight export MODEL.yaml --to sih --out exports/vehicle
PLAN=spike/sitl-logs/plans/stock-1 \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params spike/sitl-logs/replay-smoke
EXPORT=exports/vehicle PLAN=spike/sitl-logs/plans/stock-1 \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params runs/replay-export
```

- `EXPORT=DIR`: the export's `vehicle.params` (`spectra-flight export --to sih`) is applied
  after the parameter file. The folder must be an export as `spectra-flight export` writes it,
  with the `manifest.json` that names its simulator: a folder made by hand with only a
  `vehicle.params` exits 2. `PLAN=DIR`: the plan's `controller.params` (the real vehicle's
  attitude and rate loops and its allocation geometry) is applied after both, `plan.json` and
  `replay_lib.py` are copied in beside `fly.py`, and `fly.py --pattern replay` flies it. With
  either, the files are merged (a later file's value wins, the names in the order first seen)
  into `OUT_DIR/applied.params`, which is what PX4 boots with and what `check_params.py` checks
  the log against: a value of the export or of the plan that PX4 did not take fails the run
  with exit 2. Without either, nothing changes and no `applied.params` is written.
- With `PLAN`, `FLY_ARGS` must be empty, a plan or an export written for another simulator
  than `SIM`'s is refused (exit 2, naming both: `SIM=sih` flies `--to sih`, `SIM=gz`
  `--to gazebo`), `FLY_TIMEOUT` defaults to the
  plan's flight time (`replay_lib.py flight-time`) plus 300 s, and the checks are not run: the
  run exits 0 once the replay was flown with its parameters, 2 and 4 as before.
  The comparison is `spectra-flight compare`'s, run by hand or by the caller.
- `fly.py --pattern replay --plan plan.json`: take off to 60 m; for each segment a reposition
  over the takeoff point at 60 m facing the segment's start heading (Hold, arrived within 3 m
  and 5°, or flown on after 60 s, logged), 3 s to settle, then Offboard attitude, yaw rate and
  thrust setpoints at the plan's rate (`sample_hz`, 50 Hz) through the segment's samples, then
  Hold (`action.hold`). The thrust is the plan's as flown, with no height controller of any
  kind: a simulated vehicle that climbs or sinks is the result the comparison reports. A
  segment is cut short when the height above the takeoff point leaves 15 to 150 m. `fly.log`
  has one line per segment, numbered from 0 as in `plan.json`: `segment 3: flown 15.0 s` or
  `segment 3: cut short at 9.4 s, height 14.8 m`. Then back over the takeoff point, return and
  land.
- **Paced by the autopilot's clock.** The sample sent is the one held at the time since the
  segment started, never a count of sends, and that time is the autopilot's (the attitude
  telemetry's timestamp), not the wall clock's: SIH here runs about 2 % slower than real time.
  Paced by the wall clock, every Offboard span in the log came out 0.31 s short of its 15 s
  segment; paced by the autopilot, each lasts its segment's length within 0.04 s of log time.
- **The yaw feed-forward goes out with the attitude.** Each sample is sent as
  `SET_ATTITUDE_TARGET` through MAVSDK's `mavlink_direct` plugin (`replay_lib.attitude_target`:
  `type_mask` 3, so the body roll and pitch rates are ignored and the attitude, the yaw rate and
  the thrust are used; `q` the w, x, y, z of the ZYX Euler angles; `body_yaw_rate` the plan's
  `yaw_rate_deg_s` in rad/s), to PX4's autopilot (system 1, component 1). PX4 puts the body yaw
  rate in `vehicle_attitude_setpoint.yaw_sp_move_rate`, the attitude controller's yaw
  feed-forward, as the real flight's mission and manual turns had it. MAVSDK's Offboard plugin
  is not used for the replay: its `Attitude` has no yaw rate, and it re-sends its own last
  setpoint. Offboard is entered by hand: the first sample for 0.5 s (`OFFBOARD_PRIME_S`), then
  `MAV_CMD_DO_SET_MODE` (176, param1 1, param2 6: PX4's Offboard main mode) as `COMMAND_LONG`,
  the first sample on until PX4's `COMMAND_ACK` (read through `mavlink_direct` too; PX4's
  commander sends it as it switches). The segment's clock starts at that acknowledgement, and
  the flight mode MAVSDK reports must be Offboard within 5 s of it; a refusal, or no
  acknowledgement or Offboard within 5 s, fails the flight. The flight mode comes with PX4's
  1 Hz `HEARTBEAT`: started when it is reported, a segment would hold its first sample up to
  1 s longer; started at the command, every segment ran 16 to 24 ms ahead of PX4's Offboard
  span (the commander's switch). MAVSDK prints "Received ack for not-existing command: 176" on
  each segment: its own command sender sees an acknowledgement it did not ask for. A
  telemetry rate that cannot be set fails the flight too, since the pacing reads the attitude's
  timestamps.
- **What the yaw feed-forward run gave** (`spike/sitl-logs/replay-smoke`, the `stock-1` plan of
  format version 2, 2026-11-26): all ten segments flown, each Offboard span in the log within
  +0.012 to +0.036 s of its segment's length. `yaw_sp_move_rate` follows the plan's yaw rate:
  read at the middle of each plan sample from the span's start, the RMS of the difference is
  0.0102 rad/s against the plan's 0.170 rad/s (0.060 of it) over the ten spans, 0.002 to 0.108
  per span with a turn (the misses are single samples at the 45°/s steps of the mission's
  turns, the span's start in the log being quantised to the commander's cycle; each span
  shifted by its best lag within ±12 ms reads 0.005 or less). `spectra-flight compare` reads
  the feed-forward as carried (`yaw_feed_forward.replayed` true), so no yaw sample is left
  out, and yaw agrees at 0.393° RMS (normalised 0.052), yaw rate at 0.124.

The `stock-1` plan has 10 segments (nine of 15 s and one of 12.2 s, 44.3 to 191.5 s of the
log, above 1 m; the plan 2 version, above 3 m, had one of 6.6 s and ran 46.0 to 187.6 s); the
replay of it takes about 6 minutes in the air and 8 for the whole run. Every segment was
flown, none cut short: the height changed by −4.2 to +6.6 m over a segment (plan 2's runs).

### The replay runs and what `compare` gives on them

Seven replays of that plan (format version 2, the yaw feed-forward sent), each run like the
commands above into `spike/sitl-logs/<run>`: `replay-smoke` above, the other six one at a time
by `spike/sitl-logs/replay-batch.sh RUN...` (2026-11-26), compared with `spectra-flight compare
spike/sitl-logs/stock-1/flight.ulg spike/sitl-logs/RUN/flight.ulg --plan
spike/sitl-logs/plans/stock-1/plan.json`:

| run | parameter file | `EXPORT` |
|---|---|---|
| `replay-smoke`, `replay-same-1`, `replay-same-2` | `params/stock.params` | |
| `replay-inertia` | `params/inertia-changed.params` (inertia 0.04, 0.05, 0.06 kg·m², the rest stock) | |
| `replay-changed` | `params/model-changed.params` (7 N, inertia, yaw torque, lag) | |
| `replay-export-stock` | `params/stock.params` | `spectra-flight export spike/sitl-logs/stock.model.yaml --to sih` |
| `replay-export-changed` | `params/stock.params` | the same for `changed.model.yaml` |

Every run flew all ten segments; none was cut short, `replay-changed` included (SIH's vertical
drag holds its +40 % climb near 4 m/s), and `compare` reads the feed-forward as carried in each,
so no yaw sample is left out. Pooled, normalised (`agrees` at 0.3 or less), the body rates
low-passed at 5 Hz; the thrust over the eight segments above 3 m:

| run | roll | pitch | yaw | roll rate | pitch rate | yaw rate | thrust |
|---|---|---|---|---|---|---|---|
| the same vehicle (three runs) | 0.071 to 0.076 | 0.028 to 0.030 | 0.050 to 0.053 | 0.238 to 0.250 | 0.141 to 0.151 | 0.123 to 0.130 | +0.17 to +0.20 % |
| `replay-inertia` | 0.439 differs | 0.142 | 0.461 differs | 0.538 differs | 0.703 differs | 0.780 differs | +0.16 % |
| `replay-changed` (+40 %) | 0.231 | 0.122 | 0.196 | 0.564 differs | 0.739 differs | 0.421 differs | +44.1 % |
| `replay-export-stock` | 0.072 | 0.027 | 0.049 | 0.246 | 0.140 | 0.122 | +0.39 % |
| `replay-export-changed` (+39.1 %) | 0.245 | 0.130 | 0.207 | 0.592 differs | 0.793 differs | 0.445 differs | +43.6 % |

The yaw axis is now tested in closed loop: the same vehicle agrees on yaw and yaw rate and the
vehicle with twice the yaw inertia differs on both. `replay-inertia`'s roll reads "differs"
through its yaw error: roll and pitch are Euler angles about each vehicle's own heading, and 5°
of yaw lag at 31° of pitch is about 3° of roll while its tilt is within 0.5°. The same vehicle's
roll and pitch are half plan 2's, for the same reason the other way round: plan 2's replays
lagged the mission's turns by 17° in yaw. `hover thrust`, printed beside the thrust, reads +1 %
for the stock vehicle and +61 % for the +40 % one: PX4's hover thrust estimate on SIH, not the
vehicle (its motors hover at 0.351, what 7 N gives), so it is not a check of the thrust here.

Plan 2's seven runs of its version of that plan (format version 1, above 3 m, no yaw rate sent)
are kept: the runs (and their `replay-batch.sh`) in `spike/sitl-logs/replay-v1/`, the plan in
`spike/sitl-logs/plans-v1/`, compared with `spectra-flight compare
spike/sitl-logs/stock-1/flight.ulg spike/sitl-logs/replay-v1/RUN/flight.ulg --plan
spike/sitl-logs/plans-v1/stock-1/plan.json`. There yaw leaves out the 22 % of samples where
`stock-1`'s mission fed yaw forward, and what is left barely turns (0.53° RMS, under the 1°
below which a signal is "not compared"), so neither yaw nor yaw rate is compared; the same
vehicle read roll 0.131 to 0.135, pitch 0.050 to 0.052, roll rate 0.241 to 0.250 and pitch rate
0.173 to 0.193, `replay-inertia` 0.542 and 0.727 on the rates, and the +40 % vehicle +46.2 %
thrust before the fit took the real vehicle's own drag (+41.2 % with it).
The record's "Export, replay and compare" and "Yaw, Gazebo and real flights"
([docs/design/2026-11-25-validation-export-multicopter-record.md](../../docs/design/2026-11-25-validation-export-multicopter-record.md))
have the tables per run and per segment, the yaw and thrust investigations and the limits.

## Gazebo (`SIM=gz`)

`SIM=gz` flies the same flights on Gazebo's x500 (`gz sim` 7.7.0, Garden, installed in the
container; the `gz_bridge` module is already in the volume's `px4_sitl` build) instead of SIH:

```
SIM=gz examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params spike/sitl-logs/gz-stock-1
SIM=gz FLY_ARGS="--pattern model --step 0.2" VEHICLE=examples/sitl-gate/vehicles/gz-x500.yaml \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/gz-truth.params spike/sitl-logs/gz-model-step
spectra-flight model spike/sitl-logs/gz-model-step/flight.ulg --vehicle examples/sitl-gate/vehicles/gz-x500.yaml \
    --holdout-every 5 --out spike/sitl-logs/gz-step.model.yaml
spectra-flight export spike/sitl-logs/gz-step.model.yaml --to gazebo --out spike/sitl-logs/exports/gz-step-2
spectra-flight replay-plan spike/sitl-logs/gz-stock-1/flight.ulg --to gazebo --out spike/sitl-logs/plans/gz-stock-1
SIM=gz PLAN=spike/sitl-logs/plans/gz-stock-1 \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params spike/sitl-logs/gz-replay-same
SIM=gz EXPORT=spike/sitl-logs/exports/gz-step-2 PLAN=spike/sitl-logs/plans/gz-stock-1 \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params spike/sitl-logs/gz-replay-export
```

- PX4 starts as `make px4_sitl gz_x500` starts it (the binary with `PX4_SIM_MODEL=gz_x500`),
  with `PX4_SYS_AUTOSTART=4001` (the x500's airframe) and `HEADLESS=1`: Gazebo runs as a server
  only, at real time, so a flight takes its own length (the gate's in about 4 minutes for the
  whole run, the drag pattern's 14 minutes in 15). The world is `default` (PX4's home near
  Zurich, not SIH's).
- `EXPORT=DIR` of a Gazebo export (`spectra-flight export --to gazebo`): its `vehicle.params` is
  applied as for SIH, its one model folder `model/<name>` is copied into the container and put
  on `GZ_SIM_RESOURCE_PATH` (PX4 appends its own models after it), and PX4 starts `gz_<name>` on
  airframe 4001 (`replay_lib.py export-model` names the folder). An export or a plan for SIH
  under `SIM=gz`, or a Gazebo one under `SIM=sih`, exits 2 naming both, before Docker starts.
- A Gazebo plan's `controller.params` allocates to the log's rotors in the log's order, so it
  flies on a Gazebo export of the log's vehicle (`EXPORT`). Without `EXPORT` it flies on the
  stock x500: a plan whose `CA_ROTOR_COUNT` is not 4 exits 2 naming the count and the x500,
  before Docker starts (`replay_lib.py rotor-count`), and a plan of 4 rotors flies right only
  when they are the x500's in its layout and order.
- The gate's checks were set on SIH and pass on the x500 too (`gz-stock-1`: Hover hold 0.051 m,
  Mission tracking 0.321 m, no rate overshoot or oscillation, every command answered).
- The x500's own thrust curve is `(0.15 + 0.85·u)²` of full thrust (`SIM_GZ_EC_MINn` 150 rad/s,
  `SIM_GZ_EC_MAXn` 1000), which is not of the model's form. `params/gz-truth.params` puts
  `SIM_GZ_EC_MINn` at 0 so that it is `u²` (`a` = 1), with `FD_ESCS_EN` 0 (a motor at zero speed
  reads as an ESC not armed, and PX4 disarms) and `MPC_THR_HOVER` 0.77 (that curve's hover
  command, the model pattern's trim). The truth run's fit against the SDF (thrust per kg
  −0.33 %, `a` 0.98, yaw effectiveness −1.3 %, roll and pitch +6 and +14 %, no lag at
  `--holdout-every 5`), the drag (`mcoef` −2.8 % once PX4's wrong air density on Gazebo is
  taken out) and the acceptance set from them are in the record's "Yaw, Gazebo and real
  flights" (R-43 to R-45).
- That fit has no lag, so it cannot be exported. The fit that is exported is `gz-model-step`'s,
  the model pattern with `--step 0.2` (above): its lag is 23.2 ms, between the motor's 12.5 ms
  up and 25 ms down. The steps are not ±20 % as flown: each is taken from the height loop's
  current trim, and its integrator runs on while the thrust is clipped at 0.95, so the trim at
  the steps swung from 0.57 to 0.79; eight of the ten up steps were clipped at 0.95 and the down
  steps went 29 to 40 % under the hover command. The vehicle swung from 0.6 to 22.7 m and touched
  the ground twice at about 3 m/s, after the deepest down steps, and flew on (no sample under
  3 m is fitted). The "trim thrust" `fly.py` logs at a round's start is the integrator at that
  moment, not the trim the steps are taken from.
- An export's `vehicle.params` sets `FD_ESCS_EN` 0 beside `SIM_GZ_EC_MINn` 0: a motor idling at
  0 rad/s reads as an ESC not armed, and PX4 would disarm right after arming.
- Replays on Gazebo: the x500 against itself agrees on every signal, near or under SIH's floor
  (`gz-replay-same`: roll rate 0.169 the largest, thrust −0.22 %; on a plan of the same flight
  flown on `gz-truth.params`, 0.063 and −0.16 %). The export agrees on every signal: on that
  `u²` plan in full with thrust −0.06 % and its yaw rate 2.6 times the floor's (it has no rotor
  drag, so no yaw damping); on `gz-stock-1`'s plan it reads −10.9 % thrust, the x500's own
  curve against the `u²` it was fitted and exported on, and sinks out of the band in nine
  segments of ten. The numbers are in the record's "Gazebo, closed loop".

## Replays of public logs

A replay plan is flown the same way for any log `replay-plan` gives one for. The four
quadrotor logs of `spike/logs` were flown on the stock SIH vehicle (2026-11-27), each as:

```
spectra-flight replay-plan spike/logs/<log>.ulg --to sih --out spike/sitl-logs/plans/public-<id>
PLAN=spike/sitl-logs/plans/public-<id> \
    examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params spike/sitl-logs/public-<id>
spectra-flight compare spike/logs/<log>.ulg spike/sitl-logs/public-<id>/flight.ulg \
    --plan spike/sitl-logs/plans/public-<id>/plan.json
```

- Each plan's `controller.params` carries that log's own attitude and rate gains, and each
  flew SIH's quadrotor through every segment (1 to 20 segments, 12.2 to 298.7 s), none cut
  short, every segment starting within 12 ms of its Offboard span and the yaw feed-forward
  carried where the plan had one. `compare`'s "differs" on these runs is SIH's quadrotor
  against another vehicle, which nobody expects to be alike: the runs test the replay, not a
  model.
- An 8-rotor log gets no SIH plan (exit 2: SIH needs one rotor in each quadrant). `--to
  gazebo` gives one, which only a Gazebo export of that vehicle's own model can fly. The one
  tried, the octorotor `34d336ff`'s grade C fit, gave a base link inertia Gazebo cannot load
  (`public-34d336ff-gz`: "invalid inertia" in `px4.log`, the vehicle came up without its
  sensors, exit 4); `spectra-flight export --to gazebo` now refuses such a model (exit 2,
  naming the moments).
- Every public log here flew with `MC_BAT_SCALE_EN` 0, the value every plan writes.

The per-log numbers are in the record's "The public logs replayed, and the real-flight case".
