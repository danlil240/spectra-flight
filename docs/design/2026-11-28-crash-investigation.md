# Crash investigation: design

2026-11-28. The next milestone in the [main design's](design.md) order of work, after the
[first multicopter release (`0.1.0`)](2026-11-27-first-release-multicopter.md): *"Event detection,
timeline, candidate causes with evidence, using the gap between model and flight."*

## Intent

When a PX4 flight ends badly—or suffers an in-flight loss of control, failsafe, or physical
fault—an engineer today opens PlotJuggler or Flight Review and manually correlates twenty signals
across the last ten seconds before impact: failure flags, mode changes, motor outputs, battery
voltage, EKF innovations, GPS/mag health, vibration, sticks, and offboard setpoints.

The **crash investigation** job (`job = "crash"`) automates that workflow offline:

1. **Find the moment things went wrong**—separating the *incident trigger* (attitude failure,
   freefall/impact, loss of control, in-air kill-switch/termination, failsafe, log ending in air,
   or sudden model divergence) from the earlier *physical onset* (`t_onset`), when the vehicle
   actually started departing controlled flight.
2. **Build the pre-incident timeline** of the seconds leading into `t_onset`: mode changes,
   commands, failsafe flags, estimator events, kill-switch/disarm triggers, and autopilot
   warnings/errors.
3. **Test nine standard suspects** with explicit temporal causality (did the anomaly appear
   *before/at* `t_onset`, or *after* `t_onset` as a consequence of tumbling/impact?), and when a
   vehicle model file (`--model`) is supplied, run **physical model residual and per-rotor
   failure counterfactuals** to pinpoint which rotor lost thrust and when.
4. **Output a ranked list of candidate causes with evidence and clickable plots**, plus an
   explicit list of suspects that were checked and ruled out (or could not be checked due to
   missing topics). The engineer decides; the tool never declares a single black-box cause.

## What was checked first

Read on 2026-11-28 from the repository, the PX4 v1.15.4 SITL logs (`spike/sitl-logs/`), and the
seven public PX4 v1.16-era logs (`spike/logs/`):

- **Results schema already reserves `"crash"`.** `results.JOBS` already lists
  `("summary", "tuning", "crash", "commands", "drag", "model", "validation")`, and
  `FindingsPanel` already groups findings by `JOBS`. Adding an optional `crash: dict | None = None`
  block on `Results` and `AnalyzerOutput` keeps `SCHEMA_VERSION = 1` backward compatible.
- **PX4 v1.14–v1.16 crash-relevant topics exist in standard logs:**
  - `vehicle_status`: `failure_detector_status`, `failsafe`, `nav_state`,
    `nav_state_user_intention`, `arming_state`, `latest_disarming_reason`.
  - `failure_detector_status`: `fd_roll`, `fd_pitch`, `fd_alt`, `fd_ext`, `fd_battery`,
    `fd_imbalanced_prop`, `fd_motor`, `motor_failure_mask`, `imbalanced_prop_metric`.
  - `failsafe_flags`: `angular_velocity_invalid`, `attitude_invalid`, `local_altitude_invalid`,
    `local_position_invalid`, `local_velocity_invalid`, `global_position_invalid`,
    `offboard_control_signal_lost`, `manual_control_signal_lost`, `gcs_connection_lost`,
    `battery_warning`, `battery_unhealthy`, `fd_critical_failure`, `fd_motor_failure`,
    `fd_imbalanced_prop`.
  - `control_allocator_status`: `unallocated_torque[0..2]`, `unallocated_thrust[0..2]`,
    `actuator_saturation[0..15]`, `handled_motor_failure_mask`, `torque_setpoint_achieved`,
    `thrust_setpoint_achieved`.
  - `estimator_status` (`mag_test_ratio` in v1.15.4 vs `hdg_test_ratio` in v1.16—`topic_map`
    must list both candidates!), `vel_test_ratio`, `pos_test_ratio`, `hgt_test_ratio`,
    `filter_fault_flags`, `mag_strength_gs`.
  - `estimator_status_flags`: `cs_mag_field_disturbed`, `cs_mag_fault`,
    `cs_inertial_dead_reckoning`, `fs_bad_mag_{x,y,z}`, `fs_bad_hdg`, `fs_bad_acc_clipping`,
    `reject_hor_vel`, `reject_ver_vel`, `reject_hor_pos`, `reject_ver_pos`, `reject_yaw`.
  - `estimator_event_flags`: `gps_data_stopped`, `gps_fusion_timout` (PX4's actual spelling!),
    `gps_quality_poor`, `stopping_mag_use`, `emergency_yaw_reset_mag_stopped`,
    `bad_yaw_using_gps_course`, `height_sensor_timeout`, `stopping_navigation`.
  - `vehicle_land_detected.freefall`, `actuator_armed.manual_lockdown`,
    `manual_control_switches.kill_switch`, `manual_control_setpoint.{roll,pitch,yaw,throttle}`,
    `battery_status.{voltage_v,current_a,remaining,warning,faults}`,
    `vehicle_imu_status.{accel_vibration_metric,accel_clipping[0..2],gyro_clipping[0..2]}`,
    `sensors_status_imu.{accel,gyro}_inconsistency_*`, `estimator_selector_status.instance_changed_count`,
    `vehicle_gps_position` / `sensor_gps` (`fix_type`, `satellites_used`, `eph`, `jamming_state`,
    `spoofing_state`), `vehicle_magnetometer.magnetometer_ga[0..2]`, and `esc_status` (when logged).
- **Subtle `log_ends_in_air` edge case found on public log `e8a25ffb`:** `segments.py` currently
  checks `in_air[-1][1] >= end` (exact equality), so loading an extra high-rate topic whose last
  timestamp is 5 ms after `vehicle_land_detected` flips `ends_in_air` from True to False. Moreover,
  `e8a25ffb` actually ends with an in-air kill-switch disarm (`[commander] Disarmed by kill-switch`,
  `Flight termination active`) while `landed == 0`. Both the tolerance (`end - in_air[-1][1] <= 0.5 s`)
  and explicit in-air kill/termination detection belong in the design.
- **Model identification samples drop crash samples by design.** `model/samples.py:model_samples()`
  trims `EDGE_TRIM_S` from span ends, masks below `min_height` (3 m), and drops any sample where a
  motor saturates for > 50 ms. Crash counterfactuals therefore need a dedicated unfiltered sample
  extractor (`crash_samples`) that preserves span ends, low altitude, and saturated motors while
  reusing `esc_command`, `RotorGeometry`, and `fit.predict()` without duplicating vehicle physics.

## Goals

- **Automatic crash job inside `analyze` (`analyzers.ALL`):** runs on every log with zero noise on
  healthy flights (one `pass` finding: `"No crash or loss of control detected"`).
- **Two-stage onset detection (`t_event` and `t_onset`):** distinguishes the hard trigger from the
  earlier onset of physical divergence, separating root causes from post-crash consequences.
- **Pre-incident timeline:** concise chronological list of mode changes, commands, failsafes,
  estimator events, kill-switch/disarm events, and autopilot warnings/errors in the window before
  onset, surfaced both in `results.crash["timeline"]` and on the app's Timeline dock.
- **Nine evidence-backed suspects, ranked transparently:**
  1. Motor / ESC / propulsion failure (enhanced with per-rotor physical model counterfactuals when
     `--model` is provided)
  2. Battery sag / power loss
  3. Estimator divergence / reset
  4. GPS / magnetometer trouble
  5. Excessive vibration / IMU clipping or failover
  6. RC / GCS link loss
  7. Pilot input / in-air kill-switch or disarm
  8. Offboard setpoint jump or stream loss
  9. Control saturation / tuning instability (oscillation)
- **Model-gap & per-rotor counterfactuals (`--model`):** compare measured angular acceleration and
  body-z specific force against intact `fit.predict()` across the onset window; if the model
  predicted the flight cleanly before `t_onset` and suddenly breaks after `t_onset`, test zeroing
  each rotor `i` (total loss) and halving each rotor `i` (50% partial loss) to identify whether
  a single rotor failure explains the divergence.
- **Dedicated CLI command (`spectra-flight crash`) + `analyze` summary + CI measures:**
  `spectra-flight crash <log> [--model MODEL] [--vehicle VEHICLE] [--out DIR]` prints the full
  incident report (onset, timeline, ranked suspects with evidence, ruled-out suspects, not-checked
  suspects); `analyze` prints a concise Crash Investigation section whenever an incident is
  detected; measures (`crash.incident`, `crash.onset_s`, `crash.suspect_count`,
  `crash.model_residual_ratio`) integrate with `--checks` YAML files.
- **App integration:** `FindingsPanel` displays `"Crash"` findings in ranked order (onset first,
  then supported suspects in rank order, then timeline and ruled-out summary), and clicking any
  suspect jumps Spectra to that suspect's dedicated multi-panel evidence plot and time window.
- **Proof:** comprehensive synthetic physics-simulated crash tests (covering all 9 suspects,
  secondary-consequence rejection, multi-fault ambiguity, per-rotor counterfactuals on quad + octo,
  and zero false positives on all 7 public logs and all kept healthy SIH/Gazebo logs), plus a
  reproducible PX4 SITL failure-injection pattern (`examples/sitl-gate/fly.py --pattern crash`)
  ready to run whenever Docker is available.

## Non-goals

- Declaring a single root cause or printing fabricated percentage probabilities ("87% motor
  failure"). Evidence tiers (`strong`, `possible`, `secondary`, `ruled_out`, `not_checked`) and
  exact measured numbers replace probabilities.
- Fixed-wing and VTOL-specific aerodynamic failure modes (stall, control-surface jam, transition
  failure). Generic triggers and suspects (failsafe, battery, estimator, GPS/mag, vibration, links,
  pilot/offboard, impact) run on all vehicle classes; propulsion saturation, oscillation, and
  per-rotor model counterfactuals are scoped to `multicopter`.
- Fitting a vehicle model from the crash log itself automatically (crash logs are often too short
  or corrupted; `--model` uses an existing validated model file).
- Real-time / onboard fault detection or automatic parameter fixes.

## Anti-goals

- **False alarms on healthy flights.** Aggressive aerobatics, benign brief tracking errors,
  routine takeoff/landing EKF resets, or a normal landing must never trigger a crash report.
- **Consequence-as-cause inversion.** Impact accel spikes, inverted-flight GPS loss, or post-flip
  EKF divergence that begin *after* `t_onset` must be classified `secondary` (consequence), never
  outranking a leading `before_onset` / `at_onset` fault.
- **Silent omissions.** If a suspect could not be evaluated because its topics were not logged
  (e.g., no `battery_status`, no `vehicle_gps_position`, no `--model`), say so explicitly under
  `not_checked` rather than calling it `ruled_out`.

---

## Architecture

### 1. Package layout

```text
src/spectra_flight/engine/analyzers/crash/
├── __init__.py       # ANALYZER registration, CANONICALS, MEASURES, Finding/Plot assembly
├── onset.py          # Two-stage trigger + physical onset back-tracking (t_event, t_onset)
├── timeline.py       # Pre-incident chronological timeline extraction (modes, flags, msgs, cmds)
├── suspects.py       # Suspect dataclass, 9 evidence evaluators, temporal causality & ranking
└── model_gap.py      # Unfiltered crash_samples, intact model residual & per-rotor counterfactuals
```

The engine never imports the app. All new PX4 fields go through `engine/topic_map.py`.

### 2. Segmentation improvement (`engine/segments.py`)

Keep `segments.py` backward compatible while fixing the edge case discovered on `e8a25ffb`:
- Treat `in_air[-1][1] >= end - END_TOLERANCE_S` (`END_TOLERANCE_S = 0.5 s`) as `ends_in_air` so
  a 5 ms topic-timestamp mismatch at EOF does not hide an in-air termination.
- Existing `abnormal_end` stays on `FlightSegments` (consumed by `summary.abnormal_end`); the
  richer multi-trigger detection lives in `analyzers/crash/onset.py` so `segments.py` stays small
  and fast.

### 3. Two-stage onset detection (`onset.py`)

An incident is detected if **any** in-air trigger fires:

| Trigger key | Severity | Rule (while armed & in air, or at end of in-air span) |
|---|---|---|
| `attitude_failure` | `crash` | `failure_detector_status` roll/pitch bit (or `failsafe_flags.fd_critical_failure` / `fd_motor_failure`) |
| `freefall_or_impact` | `crash` | `vehicle_land_detected.freefall == 1` for >= 0.2 s, OR `|specific_force| > 45 m/s^2` (~4.6 g) followed within 2 s by disarm, log end, or loss of control |
| `loss_of_control` | `crash` | Attitude error `> 35 deg` sustained `>= 0.5 s` (in stabilized/alt/pos/auto/offboard modes) OR `|tilt| > 80 deg` in non-acro/manual mode, OR rate error `> 3.0 rad/s` sustained `>= 0.5 s` |
| `in_air_termination` | `crash` | `nav_state == TERMINATION`, `actuator_armed.manual_lockdown == 1`, `manual_control_switches.kill_switch` active in air, or disarm while `landed == 0` with kill-switch/termination message |
| `model_divergence` | `crash` | When `--model` is present with B+ model fit on pre-incident flight: rolling 0.5 s rotational or thrust residual jumps `>= 4x` pre-incident baseline (and `>= 5 rad/s^2` or `>= 4 m/s^2`) sustained `>= 0.3 s` |
| `log_ends_in_air` | `crash` | Last in-air span ends within `0.5 s` of `log.duration_s` (power loss, brownout, impact killing logger) |
| `failsafe` | `incident` | `status.failsafe` rising edge in air (or `failsafe_flags` active causing unrequested mode switch to `AUTO_RTL`/`AUTO_LAND`/`DESCEND`). Marked `severity = "incident"` (`warning`) if the vehicle remained controlled and landed safely; upgraded to `severity = "crash"` (`fail`) if paired with any crash trigger above. |

**Back-tracking to `t_onset`:** starting from the earliest trigger `t_event`, walk backward up to
`LOOKBACK_S = 5.0 s` within the same in-air span to find the earliest sustained physical departure:
- Sustained motor saturation / unallocated torque (`|unallocated_torque| > 0.15` for `>= 0.15 s`
  while at least one motor pins `>= 0.95` or `<= 0.02`),
- Sustained rate tracking divergence (`|rate - rate_sp| > 1.5 rad/s` for `>= 0.25 s`),
- Sustained attitude error divergence (`> 20 deg` for `>= 0.25 s`),
- Intact physical model residual jump (when `--model` is supplied),
- Sudden battery cliff or critical battery warning preceding `t_event`.

`t_onset = min(t_event, earliest_departure)`. Every suspect's earliest anomaly time `first_t` is
classified relative to `t_onset`:
- `before_onset`: `first_t <= t_onset - 0.15 s` (within `[t_onset - PRE_WINDOW_S, t_onset - 0.15]`,
  where `PRE_WINDOW_S = 15.0 s`)
- `at_onset`: `t_onset - 0.15 s < first_t <= t_onset + 0.35 s`
- `after_onset`: `first_t > t_onset + 0.35 s` (likely consequence of tumble/impact — capped at
  `secondary` tier unless no earlier cause exists, and always labeled *"after onset"*).

The primary investigation window is `[max(0.0, t_onset - 10.0), min(log.duration_s, t_event + 3.0)]`.

### 4. Pre-incident timeline (`timeline.py`)

Collects every notable event in `[t_onset - 15.0, t_event + 3.0]` sorted chronologically, each with
`t`, `dt_onset` (`t - t_onset`), `category` (`"mode" | "failsafe" | "estimator" | "command" | "message" | "hardware" | "onset"`), and `text`:
- Mode transitions and user-intention mismatches (`nav_state` vs `nav_state_user_intention`)
- Failsafe activation and individual `failsafe_flags` rising edges
- `failure_detector_status` rising edges (`fd_roll`, `fd_pitch`, `fd_motor`, `fd_battery`, `fd_imbalanced_prop`)
- `estimator_event_flags` / `estimator_status_flags` fault rising edges and mid-air reset counter steps
- External `vehicle_command` + `vehicle_command_ack` rejections
- Kill-switch / `manual_lockdown` / disarming transitions
- Warning-or-worse logged text messages
- Synthetic anchor entries for `Incident onset (t_onset)` and `Incident trigger (t_event)`.

### 5. Nine suspects & evidence rules (`suspects.py`)

Each evaluator inspects signals in `[t_onset - 15.0, t_event + 3.0]`, checks data availability
first (`not_checked` if required signals are missing), and returns a `Suspect`:

```python
@dataclass(frozen=True)
class Suspect:
    key: str            # stable slug, e.g. "motor_failure"
    title: str          # human title, e.g. "Motor / ESC / propulsion failure"
    status: str         # "strong" | "possible" | "secondary" | "ruled_out" | "not_checked"
    score: float        # 0..100 internal deterministic ranking score (not shown as a %)
    first_t: float | None
    timing: str         # "before_onset" | "at_onset" | "after_onset" | "none"
    summary: str        # concise factual sentences with measured values & timestamps
    signals: tuple[str, ...]
    plot_id: str | None
    metrics: dict[str, float | str | None]
```

| # | Suspect key | Primary evidence (`strong`) | Moderate evidence (`possible`) | Dedicated plot (`PlotSpec`) |
|---|---|---|---|---|
| 1 | `motor_failure` *(multicopter)* | PX4 `fd_motor`/`motor_failure_mask` or `handled_motor_failure_mask` != 0, **OR** model counterfactual proves removing rotor `k` cuts post-onset 4-channel residual by `>= 50%` (and beats next-best rotor by `>= 15%`), **OR** asymmetric single-motor (or adjacent pair) pin `>= 0.95` + sustained `unallocated_torque > 0.25` + monotone rate divergence in matching direction | Sustained asymmetric motor spread (`max - min > 0.45`) with unallocated torque `> 0.15` or `fd_imbalanced_prop`, without full counterfactual confirmation | `crash.motor_failure`: motor outputs, unallocated torque, body rates (+ intact vs rotor-out model residual when `--model` given) |
| 2 | `battery_sag` | `battery_status.warning >= 2` / `battery_unhealthy` / `fd_battery`, **OR** voltage drops `>= 20%` below pre-incident cruise median (or below `BAT1_CRIT_THR * n_cells` when params present) before/at onset, **OR** steep voltage cliff (`< -1.5 V/s`) right before `log_ends_in_air` | Moderate voltage sag (`12–20%`) or `battery_status.warning == 1` near onset | `crash.battery_sag`: battery voltage, current, remaining % |
| 3 | `estimator_divergence` | `filter_fault_flags != 0`, `attitude_invalid` / `angular_velocity_invalid` / `local_velocity_invalid`, or `vel`/`pos`/`hgt` test ratio `> 2.0` + mid-air reset *before/at* onset | Test ratio `1.0–2.0`, `cs_inertial_dead_reckoning`, or rejection flags near onset | `crash.estimator`: EKF test ratios (vel/pos/hgt/hdg), reset counters, attitude |
| 4 | `gps_mag` | In a GPS/heading-dependent mode (`POSCTL`/`AUTO_*`/`OFFBOARD`), `gps_data_stopped` / `fix_type < 3` / `eph > 5 m` / `jamming_state >= 2` **OR** `cs_mag_fault` / `stopping_mag_use` / `emergency_yaw_reset_mag_stopped` / `mag_test_ratio > 2.0` / `|B|` jump `> 30%` before/at onset | Same degradation in non-GPS mode, or milder GPS/mag warning (`satellites < 6`, `mag_test_ratio > 1.0`, `cs_mag_field_disturbed`) | `crash.gps_mag`: GPS fix/sats/eph, mag norm & heading/mag test ratio |
| 5 | `vibration_imu` | `accel_vibration_metric > 60 m/s^2`, or `accel_clipping` / `gyro_clipping` incrementing right before onset with `fs_bad_acc_clipping`, or IMU failover (`instance_changed_count` step / `inconsistency > 5 m/s^2`) before/at onset | `accel_vibration_metric` 30–60 m/s^2 or isolated clipping near onset | `crash.vibration_imu`: accel/gyro vibration metric, clipping counters |
| 6 | `link_loss` | `rc.signal_lost` or `gcs_connection_lost` activating before onset and triggering failsafe/mode change (`AUTO_RTL`, `AUTO_LAND`, `DESCEND`, `TERMINATION`) | Link lost before onset without directly causing mode switch | `crash.link_loss`: RC lost, GCS lost, nav_state |
| 7 | `pilot_input` | `kill_switch` / `manual_lockdown` / kill-switch disarm in air, **OR** extreme manual stick input (`|roll| > 0.85`, `|pitch| > 0.85`, or `throttle < 0.05` for `>= 0.5 s`) in `MANUAL`/`ACRO`/`STAB` before onset while rate followed stick | Large stick deflection (`> 0.7`) near onset in assisted mode | `crash.pilot_input`: roll/pitch/yaw/throttle sticks, kill switch, rates |
| 8 | `offboard_command` | In `OFFBOARD` mode: `offboard_control_signal_lost` / stream gap `> 0.5 s` before onset, **OR** abrupt setpoint step (`position > 5 m`, `velocity > 5 m/s`, `attitude > 45 deg`, or `rate > 3 rad/s` in one sample) immediately preceding onset | Smaller offboard setpoint discontinuity or brief stream jitter (`0.25–0.5 s`) | `crash.offboard`: trajectory/attitude setpoints vs actual, offboard heartbeat |
| 9 | `control_instability` *(multicopter)* | Growing sign-reversing angular rate oscillation (`>= 3` zero-crossings of rate error with peak-to-peak `> 2.0 rad/s` and growing envelope) before onset while **opposing** motors bang both high (`>= 0.9`) and low (`<= 0.1`) | Sustained rate oscillation (`> 1.0 rad/s` peak-to-peak) or integrator windup near limit before onset | `crash.instability`: roll/pitch/yaw rate vs setpoint, integrators, motor outputs |

**Temporal downgrade rule:** any suspect whose `first_t` is `after_onset` (`> t_onset + 0.35 s`) is
automatically capped at `status = "secondary"` and its summary explicitly begins with
`"Observed {dt:+.2f} s after onset (likely consequence): ..."`.

**Ranking order:**
1. Status tier: `strong` > `possible` > `secondary` (then `ruled_out`, then `not_checked`).
2. Within a tier: `before_onset` / `at_onset` before `after_onset`, then higher `score`, then
   earlier `first_t`.

### 6. Model residual & per-rotor counterfactuals (`model_gap.py`)

Runs when `ctx.model is not None` and `ctx.vehicle.vehicle_class == "multicopter"` and an incident
was detected (or also checks for `model_divergence` trigger during onset detection!):

1. **Extract `crash_samples`:** build a `ModelSamples` on `[max(takeoff_t, t_onset - 12.0), min(in_air_end, t_event + 2.0)]`
   keeping saturated motors, low altitude, and span ends (dropping only non-finite values and large
   logging gaps `> 0.1 s`).
2. **Baseline check (pre-onset `[t_onset - 10.0, t_onset - 0.5]`):** run `fit.predict()` using the
   model file's coefficients (with per-flight trims estimated on the pre-onset baseline itself so a
   CG shift does not look like a motor failure!). Compute baseline RMS residual on each available
   channel (`x`, `y`, `yaw`, `z`).
   - *Honesty guard:* if the intact model already fails to predict the clean pre-onset baseline
     (e.g. wrong model file, baseline angular accel RMS `> 8 rad/s^2` or thrust bias `> 25%`),
     mark model counterfactual `"inconclusive: the supplied model does not match the pre-incident
     flight"` rather than blaming a rotor!
3. **Post-onset residual (`[t_onset, min(t_event + 1.5, end)]`):** compute intact normalized residual
   energy across the 4 channels:
   $$E(\text{variant}) = \sum_{ch \in \{x, y, \text{yaw}, z\}} \frac{\text{mean}((y_{ch} - \hat{y}_{ch})^2)}{\sigma_{ch,\text{base}}^2}$$
   where $\sigma_{ch,\text{base}}$ is the channel's pre-onset baseline RMS (floored at `0.5 rad/s^2`
   for rotation and `0.5 m/s^2` for `z` so near-zero noise in simulation doesn't blow up ratios).
4. **Per-rotor counterfactuals:** for each rotor $k \in \{0, \dots, N-1\}$ and fault factor
   $\alpha \in \{0.0, 0.5\}$ (complete loss and 50% loss), construct `u_cf = u.copy()`, set
   `u_cf[t >= t_fail, k] *= alpha` (searching a small grid of `t_fail` in
   `[t_onset - 0.5, t_onset + 0.5]` stepping `0.1 s`), call `fit.predict()`, and measure
   `reduction = 1.0 - E(k, alpha) / E(intact)`.
   - If the best rotor $k^*$ achieves `reduction >= 0.50` and beats the runner-up rotor by at least
     `0.15` (on a quad, opposing/adjacent ambiguities are also caught honestly: if two rotors score
     within `0.15`, report both as candidates rather than guessing!), record the counterfactual
     match, store derived signals `derived:crash.model.{x,y,yaw,z}.{measured,intact,counterfactual}`,
     and feed directly into `motor_failure`'s evidence and plot!

### 7. Results contract, findings, measures, CLI, and app

- **Results JSON (`results.crash`):**
  ```json
  {
    "detected": true,
    "severity": "crash",
    "t_onset": 42.30,
    "t_event": 43.10,
    "window": [32.30, 46.10],
    "triggers": [{"kind": "attitude_failure", "t": 43.10, "detail": "..."}],
    "timeline": [{"t": 41.80, "dt_onset": -0.50, "category": "hardware", "text": "..."}],
    "suspects": [
      {
        "key": "motor_failure",
        "title": "Motor / ESC / propulsion failure",
        "status": "strong",
        "rank": 1,
        "first_t": 42.30,
        "timing": "at_onset",
        "summary": "...",
        "plot": "crash.motor_failure",
        "metrics": {"pinned_motors": [1], "counterfactual_rotor": 2, "residual_reduction": 0.78}
      }
    ],
    "model_gap": {
      "checked": true,
      "baseline_ok": true,
      "residual_ratio": 9.4,
      "best_rotor": 2,
      "fault_factor": 0.0,
      "t_fail": 42.3,
      "residual_reduction": 0.78,
      "note": "..."
    }
  }
  ```
- **Findings (`job = "crash"`):**
  - Clean flight: single `pass` finding `crash.status` (`"No crash or loss of control detected"`),
    measure `crash.incident = 0`.
  - Incident detected:
    - `crash.onset` (`fail` for `crash`, `warning` for `incident`): names triggers, `t_onset`,
      `t_event`, points to `crash.overview` plot (attitude, rates, motors, vertical accel).
    - One finding per supported/possible/secondary suspect (`crash.suspect.<key>`): `fail` for
      `strong`, `warning` for `possible`, `info` for `secondary`; title prefixed with tier
      (e.g., `"Motor / ESC / propulsion failure (strong evidence)"`); clicks straight to that
      suspect's evidence plot zoomed to `[t_onset - 5, t_event + 2]`.
    - `crash.timeline` (`info`): summarizes the key pre-onset sequence on `crash.overview`.
    - `crash.ruled_out` (`info`): lists every suspect checked and ruled out, plus any suspects
      marked `not_checked` with their missing topics.
- **Catalogue measures (`selection = "flight"`):**
  - `crash.incident` (`""`): `0` clean, `1` failsafe/incident, `2` crash / loss of control
  - `crash.onset_s` (`"s"`): detected onset time (published only when an incident is detected)
  - `crash.suspect_count` (`"count"`): number of `strong` + `possible` suspects
  - `crash.model_residual_ratio` (`""`): post-onset / pre-onset intact model residual ratio (when
    `--model` ran with a valid baseline)
- **CLI:**
  - `spectra-flight analyze` runs the `crash` analyzer automatically (in `analyzers.ALL`). Whenever
    `results.crash["detected"]` is True, `format_summary` prints a compact **Crash investigation**
    section (onset, top ranked suspects, ruled-out list).
  - New subcommand `spectra-flight crash LOG [--model MODEL] [--vehicle VEHICLE] [--mass-kg KG] [--out DIR]`
    runs analysis (reusing the same engine pipeline) and prints the full structured crash report:
    onset & triggers, chronological pre-incident timeline, ranked suspects with evidence details,
    model counterfactual summary (if `--model`), ruled-out & not-checked lists. Exit codes match
    the rest of the CLI (`0` clean, `1` crash/incident detected when `--fail-on-incident` or via
    checks; wait—keep `crash` exit code `0` for a completed investigation report so inspecting a
    crash log in a terminal doesn't look like a CLI error, and let `analyze --checks` return `1`
    when a check fails, just like `validate` and `compare`!).
- **App (`FindingsPanel`):**
  - When rendering `job == "crash"`, preserve explicit investigation order: `crash.onset` first,
    then `crash.suspect.*` in `results.crash["suspects"]` rank order, then `crash.timeline`, then
    `crash.ruled_out`. No new docks or widgets needed—existing FindingsPanel, PlotPanel, and
    Timeline dock handle everything out of the box!

## Testing & proof plan

1. **Synthetic crash suite (`tests/engine/test_crash.py`):** build a lightweight rigid-body +
   PX4-topic synthetic crash fixture generator (reusing `tests/synth.py` and `test_model_fit.py`'s
   physics!) and verify every case:
   - Clean flight -> `detected == False`, `crash.status` `pass`, `crash.incident == 0`.
   - Benign failsafe that lands cleanly -> `severity == "incident"` (`warning`), not `"crash"`.
   - Each of the 9 suspects injected cleanly -> ranks #1 with `strong` evidence and accurate
     `t_onset`:
     1. Motor 2 complete loss (with and without `--model`; with `--model` proves rotor 2
        counterfactual cuts residual >= 50% and beats rotors 1/3/4 on both quad and octo).
     2. Battery voltage cliff / critical warning before brownout.
     3. EKF velocity/attitude innovation blowup + reset before tumble.
     4. GPS dropout + magnetometer disturbance in `POSCTL`.
     5. Severe vibration (> 70 m/s²) + accel clipping before divergence.
     6. RC loss triggering failsafe / termination.
     7. In-air kill switch (`e8a25ffb`-style) and full manual stick roll in `ACRO`.
     8. Offboard setpoint jump and offboard stream timeout in `OFFBOARD`.
     9. Growing rate oscillation with opposing motor banging (distinguished from single-motor
        failure!).
   - **Causality / consequence test:** motor failure causes tumble -> 1.5 s later GPS drops and
     impact spikes accel to 60 m/s² -> verify `motor_failure` ranks #1 (`at_onset`, `strong`)
     while `gps_mag` and `vibration_imu` are downgraded to `secondary` (`after_onset`)!
   - **Wrong model honesty test:** pass a mismatched model file -> `model_gap.baseline_ok == False`
     and does not fabricate a rotor blame.
   - **Missing topics test:** strip optional topics -> affected suspects report `not_checked`, never
     `ruled_out`, and the analyzer never crashes.
2. **Real & SITL regression checks (`tests/engine/test_crash_logs.py` / `test_sitl_logs.py`):**
   - All 6 normal public logs (`0e913883`, `34d336ff`, `47d788e6`, `5bb11f24`, `bf15f2d3`,
     `fe53b4ce`) and healthy SIH/Gazebo runs (`stock-1`, `gz-stock-1`, `gz-model-step`) produce
     **zero false crash alarms**.
   - Public log `e8a25ffb` detects the in-air kill-switch / flight-termination end and ranks
     `pilot_input` (kill switch) with zero fabricated hardware failure!
   - `bad_rate_gain` SIH log does not falsely report a crash (it stayed controlled and landed!).
3. **SITL failure-injection harness (`examples/sitl-gate/fly.py --pattern crash`):**
   - Add a `--pattern crash` mode (supporting `--failure motor|battery|gps|rc|kill` via PX4
     `COM_FLT_TEST` / MAVLink `MAV_CMD_INJECT_FAILURE` / kill switch) so live PX4 v1.15.4
     failure-injection logs can be flown and archived whenever Docker is running.
4. **CLI, Results round-trip, & App tests:**
   - `write_results` / `read_results` round-trip of `results.crash`.
   - `spectra-flight crash` CLI output formatting and exit codes.
   - `FindingsPanel` rank-preserving display for `job == "crash"` and click-to-plot navigation.
