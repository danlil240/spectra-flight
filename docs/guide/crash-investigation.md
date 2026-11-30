# Crash Investigation

`spectra-flight` investigates crashes, loss-of-control events, and in-flight failsafe incidents
offline from PX4 ULog files—correlating triggers, pre-incident timelines, nine standard failure
suspects, and (optionally) physical vehicle-model counterfactuals.

The tool never declares a single black-box cause or invents percentage probabilities. Instead,
it ranks candidate causes by transparent evidence tiers (`strong`, `possible`, `secondary`,
`ruled_out`, `not_checked`), separates leading anomalies from post-crash consequences, and links
every finding directly to its underlying signals and Spectra evidence plots.

---

## Quick start

### In the desktop app (`spectra-flight-app`)

Crash investigation runs automatically whenever you open a `.ulg` in `spectra-flight-app` (on
clean flights it shows a single `pass` finding: *"No crash or loss of control detected"*):

1. Open the flight via **File → Open...** (`Ctrl+O`) or drag and drop the `.ulg` onto the window.
2. *(Optional, multicopters)* Select your vehicle's model via **File → Model file...** to enable
   physical residual checks and per-rotor failure counterfactuals.
3. Expand the **Crash** group in the Findings panel. Findings are sorted in investigation order:
   **Onset** → **Ranked suspects** → **Pre-incident timeline** → **Ruled out / Not checked**.
   Clicking any suspect jumps the embedded Spectra plots straight to its evidence window.
4. Use **File → Export HTML report...** (`Ctrl+E`) to share a standalone offline incident report.

### Headless CLI (terminal / CI)

For a fast terminal-only crash report without launching the GUI:

```bash
# Fast crash-only report (loads only crash-relevant topics)
spectra-flight crash flight.ulg

# Add a validated vehicle model for physical residual and per-rotor failure counterfactuals
spectra-flight crash flight.ulg --model quad.model.yaml
```

---

## Two-stage onset detection & temporal causality

A naive crash detector anchors on PX4's failure detector or ground impact—which often occur 1–5
seconds *after* the actual fault began. `spectra-flight` separates two moments:

1. **Incident trigger (`t_event`):** the earliest hard event in air:
   - `attitude_failure` (`failure_detector_status` roll/pitch/motor bits or `fd_critical_failure`)
   - `freefall_or_impact` (sustained freefall, freefall before flight end, or impact spike > 45 m/s² near end)
   - `loss_of_control` (sustained attitude error > 35° or extreme tilt > 80° in controlled modes, or rate error > 3 rad/s)
   - `in_air_termination` (`TERMINATION` mode, or kill-switch / manual lockdown outside normal `COM_KILL_DISARM` touchdown disarm)
   - `model_divergence` (when `--model` is supplied and the intact physical model suddenly breaks down in flight)
   - `log_ends_in_air` (airborne span ends within 0.5 s of EOF)
   - `failsafe` (in-flight failsafe activation; classified as `incident` / `warning` if the vehicle stayed controlled and landed safely, or `crash` / `fail` if paired with any crash trigger above)
2. **Physical onset (`t_onset`):** walks backward up to 5 s before `t_event` to find the earliest
   sustained physical departure (motor saturation with unallocated torque, rate/attitude
   divergence, battery cliff, or model residual jump).

Every suspect's earliest anomaly (`first_t`) is timed against `t_onset`:
- **`before_onset`** (`<= t_onset - 0.15 s`) or **`at_onset`** (`<= t_onset + 0.35 s`): eligible
  for `strong` or `possible` ranking.
- **`after_onset`** (`> t_onset + 0.35 s`): automatically downgraded to **`secondary`** and
  labeled *"after onset (likely consequence)"*—so impact acceleration spikes or inverted-flight
  GPS loss never outrank the leading cause.

---

## The nine suspects

| Suspect | Key evidence checked | Scope |
|---|---|---|
| **Motor / ESC / propulsion failure** | PX4 `fd_motor` / `handled_motor_failure_mask`, asymmetric motor pinning (`>= 0.95`) with unallocated torque, and per-rotor model counterfactuals (`--model`) | Multicopter |
| **Battery sag / power loss** | `battery_status.warning >= 2`, `battery_unhealthy`, `fd_battery`, voltage drop `>= 20%` below cruise baseline or below `BAT1_CRIT_THR * BAT1_N_CELLS` | All frames |
| **Estimator divergence / reset** | `filter_fault_flags`, `attitude_invalid` / `local_velocity_invalid`, `vel`/`pos`/`hgt` innovation test ratios `> 2.0`, mid-air reset counters, dead reckoning | All frames |
| **GPS / magnetometer trouble** | `gps_data_stopped`, `fix_type < 3`, `eph > 5 m`, jamming/spoofing; `cs_mag_fault`, `stopping_mag_use`, `mag_test_ratio` / `hdg_test_ratio > 2.0`, `|B|` norm jump `> 30%` (weighted by flight mode) | All frames |
| **Excessive vibration / IMU clipping** | `accel_vibration_metric > 60 m/s²`, in-window accel/gyro clipping with `fs_bad_acc_clipping`, primary IMU failover, accel inconsistency | All frames |
| **RC / GCS link loss** | `rc.signal_lost` or `gcs_connection_lost` preceding a failsafe or failsafe mode switch | All frames |
| **Pilot input / kill-switch** | Mid-air kill-switch / manual lockdown, or full-deflection stick / throttle cut in `MANUAL`/`ACRO`/`STAB` | All frames |
| **Offboard command jump / stream loss** | Active only when `OFFBOARD` mode was flown near onset: `offboard_control_signal_lost`, heartbeat gap `> 0.5 s`, or abrupt position/velocity/rate setpoint jump | All frames |
| **Control oscillation / tuning instability** | Growing sign-reversing rate-error oscillations (`>= 4` reversals, `> 2 rad/s` peak-to-peak) with opposing motors banging 0..1 (distinguished from single-motor pinning) | Multicopter |

If a suspect's required topics were not logged, it is reported explicitly under **Not checked
(missing topics)**—never silently marked `ruled_out`.

---

## Physical model counterfactuals (`--model`)

When `--model vehicle.model.yaml` is passed for a multicopter log:

1. `spectra-flight` extracts unfiltered crash-window samples (preserving saturated motors, low
   altitude, and span ends that identification normally trims) and predicts angular acceleration
   and body-z specific force with the intact model.
2. **Honesty guard:** It first verifies that the intact model accurately predicts the clean
   pre-onset flight (`[t_onset - 10 s, t_onset - 0.5 s]`). If the supplied model does not match
   the pre-incident flight, counterfactual attribution is marked inconclusive rather than blaming
   a rotor.
3. **Per-rotor counterfactual search:** If the intact post-onset residual jumps `>= 2x`, the
   engine simulates complete (`0%`) and partial (`50%`) thrust loss on each rotor `1..N` across
   candidate failure times around `t_onset`. If removing rotor `k` cuts post-onset 4-channel
   residual energy by `>= 50%` and beats every other rotor by `>= 15%`, rotor `k` is pinpointed
   and plotted alongside the intact prediction. Ambiguous multi-rotor ties are reported honestly.

---

## CI checks & measures

Use `spectra-flight measures` to inspect all four flight-level crash measures for `--checks` YAML files:

| Measure | Meaning |
|---|---|
| `crash.incident` | `0` clean, `1` failsafe/incident, `2` crash / loss of control |
| `crash.onset_s` | Earliest physical onset time (s), published when an incident is detected |
| `crash.suspect_count` | Number of `strong` or `possible` candidate causes |
| `crash.model_residual_ratio` | Post-onset / pre-onset intact model residual ratio (with `--model`) |

---

## Reproducing failures in PX4 SITL

`examples/sitl-gate/fly.py` includes a `--pattern crash` mode (with `--failure motor|battery|gps|rc|kill`)
that establishes a 15 s clean hover baseline, enables `SYS_FAILURE_EN = 1` automatically for
fault-injection modes, and injects a known PX4 failure via MAVLink or mid-air kill switch:

```bash
FLY_ARGS="--pattern crash --failure motor" ./examples/sitl-gate/run_sitl.sh params/stock.params runs/crash-motor
spectra-flight crash runs/crash-motor/flight.ulg --model quad.model.yaml
```
