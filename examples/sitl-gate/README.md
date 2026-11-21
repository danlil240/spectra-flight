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
  runs on Linux, in WSL and in Git Bash on Windows.
- `check_params.py PARAM_FILE LOG`: exit 0 when the log starts with every `NAME VALUE` of the
  file, 2 naming each parameter it does not (a name PX4 does not know, a value it did not
  take).
- `fly.py`: the flight, with MAVSDK on `udpin://0.0.0.0:14540`: arm, take off to 10 m, 30 s in
  Position mode with centred sticks (manual control input at 20 Hz, then
  `start_position_control`), a four-waypoint mission (an 80 m square) at 8 m/s, 20 s of
  offboard velocity setpoints (a 2 m/s square), return and land. The centred sticks go on until
  the landing, so that no mode sees manual control lost. Exits 1 on any MAVSDK error or a step
  that does not finish in time.
- `requirements.txt`: MAVSDK for `fly.py`, installed into the build volume.
- `checks.yaml`: the checks, with limits set from the runs below.
- `params/*.params`: one `NAME VALUE` per line. `stock.params` states the PX4 defaults of the
  parameters the bad files change; `bad_rate_gain.params` triples `MC_ROLLRATE_P` and
  `MC_PITCHRATE_P`; `weak_position_gain.params` puts `MPC_XY_P` at a third.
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
