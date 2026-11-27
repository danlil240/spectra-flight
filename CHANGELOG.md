# Changelog

All notable changes to `spectra-flight` are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project
adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.1.0] - 2026-11-27

First public multicopter release of `spectra-flight`.

### Added
- **Local Python engine & CLI (`spectra-flight`):**
  - PX4 ULog reader (`pyulog`, PX4 v1.14+) with version-tolerant topic mapping, vehicle type
    detection, flight segmentation (armed, in-air, modes, abnormal end), versioned JSON
    results (`schema_version: 1`), and NumPy derived-signal storage (`.derived.npz`).
  - **Flight summary** (all vehicles): duration, distance, max speed/altitude/tilt, battery
    use across packs, vibration, accelerometer clipping, estimator resets, GPS quality,
    RC/data-link losses, logging dropouts, changed parameters, and deduplicated log timeline.
  - **PID tuning** (multicopters): rate, attitude, velocity, and position tracking error;
    closed-loop step responses (rise time, overshoot, delay, spread, and stick-instrumented
    rate response); gyro/motor oscillation peaks; motor, torque, and integrator saturation;
    and pre-/post-filter gyro noise spectra.
  - **Command checks & YAML check files:** command acknowledgements, mode mismatch / failsafe
    detection, setpoint tracking per mode, offboard stream rate/gaps/jumps, `MPC_*` limit
    checks, versioned YAML check files with `when` segment/sample filters and
    `min_duration_s`, built-in default checks, and CI-friendly exit codes (`0`/`1`/`2`/`3`).
  - **Drag & aerodynamics** (multicopters): PX4 EKF2 ballistic and momentum drag fit with
    steady wind separation, quality grades (A–C), tilt cross-check, optional vehicle data
    file (`--vehicle` / `--mass-kg`), and copy-paste `param set` proposals for
    `EKF2_BCOEF_X`, `EKF2_BCOEF_Y`, `EKF2_MCOEF`, and `EKF2_DRAG_CTRL`.
  - **Vehicle model & hold-out validation** (multicopters): reduced-form thrust, thrust curve
    `a`, battery voltage exponent `c`, motor delay/lag, roll/pitch/yaw control effectiveness
    and damping, inertia (with mass and κ), closed-loop instrumental-variables fitting on
    rate setpoints, 90 % block-bootstrap intervals, multi-flight `spectra-flight model`
    (model file `version: 2`), and hold-out validation (`--holdout-every`, `--holdout-log`,
    `spectra-flight validate`, `analyze --model`).
  - **Simulator export, closed-loop replay & compare** (multicopters): plug-in exporter
    registry (`spectra_flight.exporters`), built-in PX4 v1.15.4 SIH (`--to sih`) and Gazebo
    gz-garden (`--to gazebo`) exporters with provenance manifests (`manifest.json`,
    `MANIFEST.md`), `spectra-flight replay-plan` (`version: 2` with yaw feed-forward), and
    `spectra-flight compare` (pooled attitude/rate verdicts, thrust fit, tuning measures).
- **Desktop Qt 6 app (`spectra-flight-app`):**
  - Embedded [Spectra](https://github.com/danlil240/Spectra) plots with linked time axes and
    smooth zooming on high-rate logs, findings grouped by job, flight timeline dock, raw
    signal browser, check/vehicle/model file pickers, vehicle data form editor, per-log mass
    override, and per-user analysis cache.
  - Out-of-the-box Linux install via `pip install "spectra-flight[app]"` (bundles
    `spectra-plot>=0.4.2`).
- **Examples & CI workflows:**
  - `examples/pipeline/` log-gating example and `examples/sitl-gate/` end-to-end PX4 v1.15.4
    Docker SITL gate (SIH and Gazebo).
  - GitHub Actions CI (`ci.yml`) and PyPI Trusted Publishing (`release.yml`).

### Known limitations
- Multicopters only for tuning, drag, vehicle model, validation, and export (fixed-wing and
  VTOL logs currently receive flight summary and generic command checks).
- Closed-loop export + replay is proven on simulated vehicles (PX4 SIH and Gazebo `gz_x500`);
  no real vehicle has yet been replayed on an identified model of itself.
- Desktop app wheel install is Linux-first (`spectra-plot` does not yet ship Windows/macOS
  embed-library wheels; CLI works on Linux, Windows, and macOS).
- Drag power curve, vertical drag, crash investigation, HTML report export, and Sphera /
  MATLAB-Simulink exporters are planned for later releases.
