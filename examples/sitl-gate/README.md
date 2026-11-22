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
  once into a named Docker volume, starts `make px4_sitl sihsim_quadx` headless with
  `SDLOG_PROFILE` 17 and the parameter file applied, runs `fly.py`, copies the log to
  `OUT_DIR/flight.ulg` (with `fly.log` and `px4.log`), checks that the log holds the
  parameter file's values (`check_params.py`) and runs the analysis. Needs Docker,
  `spectra-flight` on the PATH (or `SPECTRA_FLIGHT` set to the command) and the Python it is
  installed in as `python3` or `python` (or `PYTHON` set to it, for pyulog); POSIX `sh`, so it
  runs on Linux, in WSL and in Git Bash on Windows. `FLY_ARGS` is passed to `fly.py`
  (`FLY_ARGS="--pattern drag"` flies the drag pattern), `FLY_TIMEOUT` limits the flight
  (900 s, 1800 s for the drag pattern) and `VEHICLE` gives the analysis a vehicle data file
  (`--vehicle`).
- `check_params.py PARAM_FILE LOG`: exit 0 when the log starts with every `NAME VALUE` of the
  file, 2 naming each parameter it does not (a name PX4 does not know, a value it did not
  take).
- `fly.py [--pattern gate|drag]`: the flight, with MAVSDK on `udpin://0.0.0.0:14540`. The
  default, `gate`: arm, take off to 10 m, 30 s in
  Position mode with centred sticks (manual control input at 20 Hz, then
  `start_position_control`), a four-waypoint mission (an 80 m square) at 8 m/s, 20 s of
  offboard velocity setpoints (a 2 m/s square), return and land. The centred sticks go on until
  the landing, so that no mode sees manual control lost. Exits 1 on any MAVSDK error or a step
  that does not finish in time. `drag`: see [The drag pattern](#the-drag-pattern).
- `requirements.txt`: MAVSDK for `fly.py`, installed into the build volume.
- `checks.yaml`: the checks, with limits set from the runs below.
- `params/*.params`: one `NAME VALUE` per line. `stock.params` states the PX4 defaults of the
  parameters the bad files change; `bad_rate_gain.params` triples `MC_ROLLRATE_P` and
  `MC_PITCHRATE_P`; `weak_position_gain.params` puts `MPC_XY_P` at a third;
  `drag_kdv015.params` and `drag_kdv030.params` set SIH's drag (`SIH_KDV` 0.15 and 0.30,
  `SIH_MASS` 1.0) for the drag pattern.
- `github-workflow.yml`: the same as a GitHub Actions workflow, for a vehicle repository's
  `.github/workflows/`.

## Exit codes

| Code | Meaning |
|---|---|
| 0 | No check of level `fail` is broken |
| 1 | At least one check of level `fail` does not hold; the table printed names it |
| 2 | The log, the check file or the parameter file cannot be used, or the log does not hold the parameter file's values |
| 3 | An internal error in spectra-flight |
| 4 | The simulation or the flight failed: there is no log to check (see `fly.log`, `px4.log`) |

## What it runs on

| | |
|---|---|
| PX4 | `v1.15.4`, shallow clone, only the submodules `px4_sitl` uses |
| Container | `px4io/px4-dev-simulation-jammy@sha256:ba6f790b63f8fec427aaf174a7cb6a89950c69083653e7f67543f49b9ce20928` (built 2024-06-12) |
| Simulator | SIH, `sihsim_quadx` (airframe 10040), 250 Hz, real time |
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
