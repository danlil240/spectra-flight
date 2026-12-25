# VTOL flight analysis (hover / transition / cruise split)

`spectra-flight` automatically detects PX4 VTOL ULogs (`vehicle_status.is_vtol == 1`, `VT_TYPE`,
`CA_AIRFRAME` 2/3/4, or `MAV_TYPE` 19–25), identifies the VTOL architecture — **standard
(quadplane)**, **tiltrotor**, or **tailsitter** — and splits the flight into **hover**,
**transition**, and **cruise** phases before running phase-appropriate analyzers.

---

## Quick start

### In the desktop app (`spectra-flight-app`)

1. Open any VTOL `.ulg` via **File → Open...** (`Ctrl+O`) or drag and drop onto the window.
   The **Timeline** dock highlights hover, transition, and cruise phases, and the **Findings**
   panel splits hover (`hover.*`), transition, and cruise (`cruise.*`) results with linked
   Spectra plots (including rotated cruise plots for tailsitters).
2. *(Optional)* Add mass, reference areas, and wing geometry via **File → Edit vehicle file...**
   (or **File → Vehicle file...** with a `vtol.yaml`) to compute cruise $C_{D0}$/$k$/Oswald $e$
   and hover $C_d A$.
3. Use **Tools → Assemble pre-flight model...**, **Tools → Identify vehicle model...**,
   **Tools → Validate model...**, **Tools → Trim & stability analysis...**, and **Tools →
   Export model to simulator...** to build, fit, validate, linearize, and export a unified hover
   + cruise VTOL model to Gazebo, PX4 SIH, or MATLAB / Simulink (including component-based
   transition dynamics).

### Headless CLI (CI & scripting)

```bash
# Analyze a VTOL ULog (summary, hover MC tuning/drag, cruise FW tuning/TECS/polar, transitions, crash)
spectra-flight analyze vtol.ulg

# Add mass and wing geometry for cruise C_D0 / k / Oswald e and hover CdA
spectra-flight analyze vtol.ulg --vehicle vtol.yaml

# Investigate a VTOL crash, transition failure, cruise stall, or hover motor fault
spectra-flight crash vtol.ulg
```

Example `vtol.yaml`:

```yaml
vehicle: convergence_or_quadplane
type: vtol
mass_kg: 3.20
reference_area_m2:
  front: 0.06
  side: 0.08
wing:
  area_m2: 0.50
  span_m: 2.00
```

---

## How the phase split works

1. **Subtype detection (`VehicleInfo.vtol_type`):**
   Resolved from `vehicle_status.is_vtol_tailsitter`, `VT_TYPE` (`0` tailsitter, `1` tiltrotor,
   `2` standard), `CA_AIRFRAME` (`2` standard, `3` tiltrotor, `4` tailsitter), or `MAV_TYPE`.
2. **Phase segmentation (`FlightSegments.phases`):**
   Built from `vtol_vehicle_status.vehicle_vtol_state` (`hover`, `transition_to_fw`, `cruise`,
   `transition_to_mc`), clipped to in-air spans, with automatic fallback to
   `vehicle_status.vehicle_type` + `in_transition_mode` + `in_transition_to_fw` on stripped logs.
3. **Phase-scoped analysis:**
   - **Hover (`hover.*`):** runs the full multicopter suite — rate/attitude/velocity/position
     tracking & step response, motor & rate oscillation, motor/torque/`MC_*` integrator limits,
     gyro noise, `MPC_*` configured limits, position/velocity setpoint response, and EKF2 body +
     momentum drag fit. On standard VTOLs (quadplanes), forward-only pusher motors are masked so
     they never trigger false hover saturation warnings while failed lift motors stay visible.
   - **Cruise (`cruise.*`):** runs the full fixed-wing suite — rate & attitude tracking/step
     response, control-surface oscillation & travel limits, `FW_*` rate integrators, TECS
     airspeed/altitude/height-rate tuning, gyro noise, `FW_*` configured limits, TECS setpoint
     response, and energy-rate glide ratio / parabolic drag polar (checking all 12 motor outputs
     so quadplane pushers at index ≥ 4 are excluded from unpowered glides).
   - **Tailsitter 90° frame adapter:** PX4 logs tailsitter attitude, rates, setpoints, specific
     force, and unallocated torque in the hover body FRD frame. During cruise, `spectra-flight`
     rotates those signals by $+90^\circ$ pitch into the fixed-wing frame
     ($q_{\text{fw}} = q_{\text{mc}} \otimes q_y(+\pi/2)$, $\mathbf{v}_{\text{fw}} = (-v_z, v_y, v_x)$)
     so cruise bank/pitch limits, rate/attitude loops, glide polar, and crash onset run free of
     gimbal lock and export rotated `derived:cruise.ts.*` curves for the desktop app.
   - **Transitions (`vtol_transition`):** reports front and back transition counts, durations,
     aborted/failsafe transitions (`fixed_wing_system_failure`), front-transition handoff airspeed
     against `VT_ARSP_TRANS`, altitude loss/excursion, gimbal-lock-free lateral wing tilt on
     tailsitters, nacelle tilt progress (`tiltrotor_extra_controls`) on tiltrotors, and zoomed
     evidence plots.

---

## Checks & `when: phase == ...`

When no check file is given on a VTOL log, `spectra-flight` runs the built-in `checks_vtol.yaml`
set covering whole-flight health, transition quality, hover tuning/limits, and cruise
tuning/TECS/limits.

Custom check files can also filter any selectable measure by VTOL phase using `when`:

```yaml
vehicle: my_quadplane
checks:
  - name: Hover roll rate overshoot
    measure: hover.rate.roll.overshoot
    max: 0.25
  - name: Cruise TECS airspeed hold
    measure: cruise.tecs.airspeed.tracking_error_rms
    max: 2.0
  - name: No mode mismatch in cruise
    measure: commands.mode_mismatch_s
    when: phase == cruise
    max: 0
```

Supported phase tokens: `hover` (`mc`), `cruise` (`fw`), `transition_to_fw`, `transition_to_mc`,
and `transition` (both directions).

---

## Crash investigation

On VTOL logs, `crash_investigation`:
- Uses the tailsitter-rotated FW frame in cruise (and suppresses raw `tilt > 80°` during
  tailsitter pitch-over transitions) so healthy tailsitter flights never false-alarm.
- Evaluates `stall_airspeed` strictly on cruise spans (never blaming low airspeed during hover).
- Adds the **`vtol_transition_failure`** suspect covering `fixed_wing_system_failure`, aborted
  transitions, premature low-airspeed handoffs, and transition altitude loss.
- Records VTOL phase transitions in the pre-incident chronological timeline.

---

## Physical model identification, hold-out validation & simulator export

`spectra-flight` supports full unified VTOL modeling (`version: 3`, `type: vtol`) across
**standard (quadplane)**, **tiltrotor**, and **tailsitter** airframes:

```bash
# Or assemble a pre-flight VTOL model before first flight
spectra-flight preflight vtol.yaml --out vtol.preflight.model.yaml

# Fit hover MC propulsion/drag + cruise FW aero/polar across one or more VTOL logs
spectra-flight model vtol_1.ulg vtol_2.ulg --vehicle vtol.yaml --holdout-every 4 --out vtol.model.yaml

# Check hover or cruise trim, linearized (A, B), and eigenmodes (optional --tilt for tiltrotors)
spectra-flight stability vtol.model.yaml --airspeed 18 --tilt 1.0

# Score predictions on held-out hover & cruise blocks and/or unseen flights (conditional or strict)
spectra-flight validate vtol.model.yaml vtol_1.ulg vtol_test.ulg --vehicle vtol.yaml --mode strict

# Run single-log analysis with hold-out validation plots and findings
spectra-flight analyze vtol_test.ulg --vehicle vtol.yaml --model vtol.model.yaml

# Export to PX4 v1.15.4 Gazebo (gz_standard_vtol, 4004), SIH (10042/10043), or MATLAB / Simulink
spectra-flight export vtol.model.yaml --to gazebo --out export-vtol-gz/
spectra-flight export vtol.model.yaml --to sih --out export-vtol-sih/
spectra-flight export vtol.model.yaml --to matlab --vtol-model component --out export-vtol-matlab/
```

Key VTOL model behaviors:
- **Quadplane lift-rotor separation, ESC RPM hover ID & dynamic pusher thrust:** Horizontal pusher motors
  (`CA_ROTORi_AX ≈ 1, AZ ≈ 0`) are automatically separated from vertical lift rotors during hover
  identification and preserved in `geometry.pusher_indices` for Gazebo and MATLAB export. When
  `>= 50 Hz` `esc_status` telemetry is logged, hover motor delay/lag and $\omega^2$ thrust/torque
  regressors are identified directly from lift-rotor RPM while stopped lift rotors in cruise are
  ignored by `summary.esc_dropouts`. Cruise rotational identification uses Cragg–Donald-gated
  2SLS IV + gated `servo_lag`, and strict unseen-flight validation preserves the model's frozen
  median cruise aerodynamic trim without refitting on scored data. An identified `servo_lag`
  adds three surface states to the simulated and exported VTOL dynamics, and the hover rotors
  carry their transport delay `tau_d` and the optional hover terms (`tau_m_up`, `tau_m_down`,
  `yaw_inertia`) into the export. When
  `vtol.yaml` configures a dynamic pusher propeller (`advance_curve`), `pusher_v_zero_m_s` models
  airspeed-dependent pusher thrust roll-off during transition and cruise.
- **Cross-phase inertia transfer:** When `inertia_kg_m2` is not measured in `vtol.yaml`, hover
  lift-rotor identification determines rigid-body principal inertias (`inertia_xx/yy/zz`) and
  passes them into cruise dimensionless aerodynamic derivatives (`cl_da`, `cl_p`, `cm_de`, `cm_q`,
  `cm_alpha`, `cn_dr`, `cn_r`), automatically applying the tailsitter $I_{xx} \leftrightarrow I_{zz}$
  frame swap.
- **Per-phase hold-outs, strict validation & graceful partial flights:** `--holdout-every N` cuts
  20 s hold-out blocks within hover and cruise spans separately so both regimes validate (in
  either `conditional` or `strict` frozen-parameter mode). Hover-only or cruise-only VTOL flights
  identify the flown phase and mark unflown coefficients `not_determined`.
- **Native PX4 v1.15.4 & MATLAB / Simulink targets:**
  - **Gazebo (`--to gazebo`):** generates a self-contained `gz_standard_vtol` (`4004`) SDF with
    calibrated lift `MulticopterMotorModel` rotors, forward pusher thruster, 4
    `JointPositionController` control surfaces, 4 `AdvancedLiftDrag` wing/tail surfaces, airspeed
    sensor, `vehicle.params`, and provenance manifest (`MANIFEST.md` / `manifest.json`).
  - **SIH (`--to sih`):** selects `10042` (`SIH_VEHICLE_TYPE 2`) for tailsitters and `10043`
    (`SIH_VEHICLE_TYPE 3`) for standard/tiltrotor VTOLs, documenting hardcoded SIH airfoil tables
    and tiltrotor approximations honestly under `dropped`.
  - **MATLAB / Simulink (`--to matlab`):** supports both `--vtol-model blended` (default scalar
    hover/cruise blend) and `--vtol-model component` (continuous component-based transition
    dynamics combining momentum-theory rotor slipstream over wing/tail strips and post-stall
    flat-plate aerodynamics across **standard**, **tiltrotor**, and **tailsitter** airframes).
    All 6 `(architecture × model)` variants are verified in GNU Octave against Python
    `dynamics.py` to `< 1e-9` in CI.
