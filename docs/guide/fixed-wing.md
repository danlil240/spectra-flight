# Fixed-wing flight analysis & aerodynamics

`spectra-flight` automatically detects fixed-wing PX4 ULogs (`vehicle_status.vehicle_type == 2`
or `CA_AIRFRAME == 1`) and adapts every analysis job — summary, tuning, commands, drag polar,
and crash investigation — to airplane physics.

---

## Quick start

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
