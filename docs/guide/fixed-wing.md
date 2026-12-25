# Fixed-wing flight analysis & aerodynamics

`spectra-flight` automatically detects fixed-wing PX4 ULogs (`vehicle_status.vehicle_type == 2`
or `CA_AIRFRAME == 1`) and adapts every analysis job — summary, tuning, commands, drag polar,
and crash investigation — to airplane physics.

---

## Quick start

### In the desktop app (`spectra-flight-app`)

1. Open any fixed-wing `.ulg` via **File → Open...** (`Ctrl+O`) or drag and drop onto the window.
   Summary, rate/attitude/TECS tuning, `FW_*` limits, mass-free glide polar, and stall/crash
   findings appear automatically with linked Spectra plots.
2. *(Optional)* Add mass and wing geometry via **File → Edit vehicle file...** (or **File →
   Vehicle file...** with a `plane.yaml`) to compute $C_{D0}$, induced drag factor $k$, and
   Oswald efficiency $e$.
3. Use **Tools → Assemble pre-flight model...**, **Tools → Identify vehicle model...**,
   **Tools → Validate model...**, **Tools → Trim & stability analysis...**, and **Tools →
   Export model to simulator...** to build, fit, validate, linearize, and export your airplane
   model to Gazebo, PX4 SIH, or MATLAB / Simulink.

### Headless CLI (CI & scripting)

```bash
# Analyze a fixed-wing ULog (summary, rate/attitude/TECS tuning, FW_* limits, glide polar, crash)
spectra-flight analyze plane.ulg

# Add mass and wing geometry to compute C_D0, induced drag factor k, and Oswald efficiency e
spectra-flight analyze plane.ulg --vehicle plane.yaml

# Investigate a fixed-wing crash or stall incident
spectra-flight crash plane.ulg
```

Example `plane.yaml`:

```yaml
vehicle: skywalker_1900
type: fixed_wing
mass_kg: 2.35
wing:
  area_m2: 0.42
  span_m: 1.90
```

All fields are optional. Without `plane.yaml`, `spectra-flight` still computes the complete
mass-free glide polar: maximum glide ratio $(L/D)_{\max}$, best-glide airspeed, minimum-sink
airspeed, and minimum sink rate.

---

## What runs on a fixed-wing log

### 1. Summary & airspeed health
- Logs maximum airspeed (`summary.max_airspeed_m_s`), minimum cruise airspeed
  (`summary.min_airspeed_m_s`, trimming the first/last 5 s takeoff/landing roll), and minimum
  stall margin (`summary.min_stall_margin_ratio`) against `FW_AIRSPD_STALL` (or `FW_AIRSPD_MIN`).
- Adds an **Airspeed [m/s]** panel to `summary.overview`.

### 2. Tuning & TECS
- **Rate & attitude loops:** tracking error and closed-loop step responses on roll, pitch, and
  yaw (multicopter NED hover velocity/position loops are skipped).
- **TECS energy control (`tecs_tuning`):** tracks `tecs_status` airspeed hold
  (`tecs.airspeed.tracking_error_rms`), altitude hold (`tecs.altitude.tracking_error_rms`),
  climb/sink hold (`tecs.height_rate.tracking_error_rms`), and throttle/pitch integrator windup.
- **Control surfaces & rate integrators:** monitors normalized `actuator_servos.control[0..7]`
  travel limits (`limits.servos.at_limit_fraction`), control-surface oscillation peaks
  (`oscillation.servos.peak_rms`), and `FW_RR_IMAX` / `FW_PR_IMAX` / `FW_YR_IMAX` integrators.
- **Gyro noise:** pre- and post-filter gyro PSDs (same as multicopter; requires
  `SDLOG_PROFILE` bit 8 for raw FIFO).

### 3. Commands & `FW_*` limits
- Evaluates bank angle against `FW_R_LIM`, pitch against `FW_P_LIM_MAX` / `FW_P_LIM_MIN`,
  airspeed against `FW_AIRSPD_MAX` and `FW_AIRSPD_MIN`, and climb/sink rate against
  `FW_T_CLMB_MAX` / `FW_T_SINK_MAX` in controlled modes (`POSCTL`, `AUTO_*`, `ALTCTL`, `STAB`).
- Measures TECS altitude and airspeed setpoint tracking with per-mode breakdown
  (`commands.altitude_error_rms_m`, `commands.airspeed_error_rms_m_s`).

### 4. Glide ratio & parabolic drag polar (`drag` job)
From steady, straight (bank $\le 15^\circ$), unpowered (throttle $\le 5\%$) glide segments
above 10 m AGL, `fixed_wing_drag` computes the total-energy sink rate:

$$v_{\text{sink,eq}}(t) = -\left(\dot{h}(t) + \frac{V(t)\,\dot{V}(t)}{g}\right)$$

normalizes to sea-level air density $\rho_0 = 1.225\ \mathrm{kg/m^3}$, and fits the two-term
speed polar $v_{\text{sink},e}(V_e) = a\, V_e^3 + b / V_e$ via non-negative least squares with
block-bootstrap 95% confidence intervals:

- **No vehicle file needed:** $(L/D)_{\max}$, best-glide speed $V_{bg}$, min-sink speed $V_{ms}$,
  and minimum sink rate $v_{\text{sink,min}}$.
- **With `mass_kg` and `wing.area_m2`:** zero-lift drag $C_{D0}$ and induced drag factor $k$
  ($C_D = C_{D0} + k\, C_L^2$).
- **With `wing.span_m`:** aspect ratio $AR$ and Oswald span efficiency factor $e$.
- **Powered fallback:** if the log has no unpowered glides but `plane.yaml` provides `mass_kg`
  and `propulsion.thrust_curve`, `spectra-flight` estimates a thrust-corrected polar and caps
  its quality grade at **C**.

**What to fly for a Grade A polar:** on a calm day, climb above 50 m, cut throttle completely,
and hold steady wings-level glides across at least three airspeeds spanning $\ge 8\ \mathrm{m/s}$
(for example near `FW_AIRSPD_MIN`, cruise, and fast glide) for at least 25 s total glide time.

### 5. Crash investigation
In addition to battery, estimator, GPS/mag, vibration, link loss, pilot input, and offboard
checks, fixed-wing logs run the **`stall_airspeed`** suspect:
- Flags airspeed drops below `FW_AIRSPD_STALL` (or `0.9 * FW_AIRSPD_MIN`) and pitot/airspeed
  sensor failures (`airspeed_validated.airspeed_source <= 0` or airspeed collapsing below 2 m/s
  while groundspeed stays $\ge 8\ \mathrm{m/s}$).
- Backtracks onset `t_onset` to the physical stall start before PX4's attitude failure detector
  trips, and downgrades post-impact airspeed drops to `secondary`.

---

## Fixed-wing model identification, validation & simulator export

```bash
# Or assemble a pre-flight fixed-wing model before first flight
spectra-flight preflight plane.yaml --out plane.preflight.model.yaml

# Fit a fixed-wing aerodynamic & rotational model across one or more logs (holding out 25%)
spectra-flight model flight1.ulg flight2.ulg --vehicle plane.yaml --holdout-every 4 --out plane.model.yaml

# Check cruise equilibrium trim, linearized (A, B), and longitudinal/lateral eigenmodes
spectra-flight stability plane.model.yaml --airspeed 18 --out plane.stability.json

# Score predictions on held-out spans or unseen flights (conditional or strict mode)
spectra-flight validate plane.model.yaml flight1.ulg unseen_flight.ulg --vehicle plane.yaml --mode strict

# Or inspect validation plots and findings inside analyze
spectra-flight analyze unseen_flight.ulg --model plane.model.yaml --vehicle plane.yaml

# Export to PX4 v1.15.4 Gazebo (gz_advanced_plane, airframe 4008), SIH (10041), or MATLAB / Simulink
spectra-flight export plane.model.yaml --to gazebo --out export-plane-gz/
spectra-flight export plane.model.yaml --to sih --out export-plane-sih/
spectra-flight export plane.model.yaml --to matlab --out export-plane-matlab/
```

### What the fixed-wing model identifies
- **Closed-loop 2SLS IV & gated `servo_lag`:** fits roll, pitch, and yaw using Cragg–Donald-gated
  two-stage least squares with delayed `vehicle_rates_setpoint` instruments and block-sum
  bootstrap intervals (falling back honestly to OLS with a diagnostic note when setpoints are
  absent or weak), plus gated first-order control-surface actuator lag (`servo_lag`). An
  identified `servo_lag` is also simulated: `dynamics.py`, trim, linearization and the MATLAB
  export add three surface states (16 states in place of 13). Supports
  modern PX4 `actuator_servos` (including single-channel aileron `CA_SV_CS*_TYPE=15`) as well as
  legacy PX4 v1.12 `actuator_controls_0`.
- **Without `plane.yaml`:** dynamic-pressure-scaled control effectiveness (`roll_ctrl_eff`,
  `pitch_ctrl_eff`, `yaw_ctrl_eff`), rate damping (`roll_damp`, `pitch_damp`, `yaw_damp`),
  static pitch stability (`pitch_alpha`, when angle-of-attack excitation is sufficient and
  non-collinear), and mass-free glide polar (`ld_max`, `v_bg`, `v_ms`).
- **Strict validation preserves aerodynamic trim:** when validating an unseen flight in
  `--mode strict`, `spectra-flight` carries over the model's frozen median aerodynamic trim
  (`model file (median)`, zero refitting on scored data) rather than erasing $C_{m0}$ / rigging
  trim to zero.
- **With `plane.yaml` (`mass_kg`, `wing.area_m2`, `wing.span_m`, `inertia_kg_m2`):** adds
  parabolic drag (`cd0`, `induced_k`, `oswald_e`), lift curve (`cl_0`, `cl_alpha`, plus
  `cl_q`, `cl_de` when excited), wind-aware air-relative sideslip & lateral-directional
  derivatives (`cd_beta`, `cy_beta`, `cy_dr`, `cl_beta`, `cl_r`, `cl_dr`, `cn_beta`, `cn_p`,
  `cn_da`), and primary rotational derivatives (`cl_da`, `cl_p`, `cm_de`, `cm_q`, `cm_alpha`,
  `cn_dr`, `cn_r`).
- **Airspeed-dependent pusher thrust:** when `plane.yaml` supplies a dynamic propeller catalog
  entry (`advance_curve`, e.g., from an APC `PER3_*.dat` file), `spectra-flight` carries
  `v_zero_thrust_m_s` into the fixed-wing model, 6-DOF dynamics, trim/stability solver, and
  MATLAB export so cruise thrust falls off realistically with airspeed instead of holding static
  $V = 0$ bench thrust.
- Any unexcited or underdetermined term is reported honestly as `not_determined` with a note
  naming the maneuver or `plane.yaml` field required. Similarly, `spectra-flight stability`
  reports lateral modes honestly and refuses to fabricate Dutch roll / spiral modes when sideslip
  derivatives are absent (`--require-lateral` exits non-zero in that case).

### Simulator exports & provenance manifests
- **Gazebo (`--to gazebo`):** generates a self-contained SDF 1.9 fixed-wing model
  (`model/<name>/model.sdf`, `model.config`, `vehicle.params`, `README.md`) with wing/tail
  `gz-sim-advanced-lift-drag-system` plugins (`CD0`, `CL0`, `CLa`, `aspect_ratio`, `eff`)—
  computing horizontal and vertical tail `CLa` from identified pitch/yaw stiffness (`cm_alpha`,
  `cn_beta`) and tail moment arms—revolute aileron/elevator/rudder joints driven by
  `JointPositionController` (`servo_0..3`), an airspeed sensor, and a propeller thruster.
- **SIH (`--to sih`):** writes PX4 v1.15.4 SIH fixed-wing parameters (`SYS_AUTOSTART 10041`,
  `SIH_VEHICLE_TYPE 1`, mass, inertia, mean rotational damping `SIH_KDW`, and `FW_AIRSPD_*`).
- **MATLAB / Simulink (`--to matlab`):** writes 6-DOF `%#codegen` dynamics with full 6-component
  aerodynamics, airspeed-dependent pusher thrust (`v_zero_thrust_m_s`), and pre-computed trim +
  linearized `p.linear` `(A, B)` state-space matrices, verified in GNU Octave to `< 1e-9`.
- All targets write `manifest.json` and `MANIFEST.md` listing every exported value, every
  nominal assumption, and every aerodynamic term dropped by the target simulator.

