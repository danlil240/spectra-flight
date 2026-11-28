# Fixed-Wing Phase 2: Model Identification, Validation, and Simulator Export

**Date:** 2026-11-28  
**Branch:** `fixed-wing-model-export`  
**Status:** Approved for implementation

## Goal

Extend `spectra-flight`'s model-building (`analyze`, `model`), hold-out validation (`validate`, `analyze --model`), and simulator export (`export --to gazebo`, `export --to sih`) pipeline to fixed-wing aircraft while keeping 100% backwards compatibility with all existing v1/v2 multicopter model files, validation reports, exporters, and tests.

## Core Principles

1. **Identifiable from standard PX4 fixed-wing logs without extra hardware:**
   - Standard PX4 fixed-wing ULogs contain airspeed (`airspeed_validated` / `airspeed`), body rates, angular acceleration (`vehicle_angular_velocity.xyz_derivative`), normalized control surface commands (`actuator_servos.control[0..7]`), attitude, and velocity — **not** an angle-of-attack ($\alpha$) vane or static thrust stand.
   - The core rotational model therefore identifies dynamic-pressure-scaled reduced-form derivatives directly from flight data, and promotes them to dimensionless aerodynamic derivatives ($C_{l\delta_a}, C_{lp}, C_{m\delta_e}, C_{mq}, C_{m\alpha}, C_{n\delta_r}, C_{nr}, C_{L0}, C_{L\alpha}$) whenever `vehicle.yaml` supplies wing geometry (`area_m2`, `span_m`), `mass_kg`, and `inertia_kg_m2`.
2. **Honest uncertainty:**
   - Every undetermined or poorly excited coefficient is recorded with `value: null`, `grade: "none"`, `source: "not_determined"`, and an explicit `note` explaining what maneuver or `vehicle.yaml` field determines it.
   - `pitch_alpha` ($M_\alpha$) and lift-curve slope ($C_{L\alpha}$) are estimated from inertial-velocity body-frame $\alpha = \text{atan2}(w_b, u_b)$ only when $\alpha$ is sufficiently excited and well-conditioned; otherwise they are honestly `not_determined`.
3. **Zero multicopter regressions and zero schema breakage:**
   - `SCHEMA_VERSION = 1` in `results.py`.
   - `MODEL_VERSION = 2` and `MODEL_VERSIONS = (1, 2)` in `model_file.py`; version 2 adds `type: "fixed_wing"` alongside `type: "multicopter"`.
   - `VALIDATION_VERSION = 1` in `validation_file.py`; reuses the exact `AXES` and `REGIMES` schema.

## 1. Physics & Reduced-Form Identification

### Dynamic Pressure Scaling
At each sample with true airspeed $V$ (m/s) and air density $\rho$ (kg/m³, logged `air.rho` or ISA sea-level $1.225\ \text{kg/m}^3$), dynamic pressure is:

$$\bar{q} = \frac{1}{2} \rho V^2$$

### Rotational Dynamics (Roll, Pitch, Yaw)
In PX4 body FRD axes $(p, q, r)$ with normalized control surface commands $(\delta_a, \delta_e, \delta_r) \in [-1, 1]$:

$$\dot{p} = \bar{q} L_{\delta_a} \delta_a - \bar{q} L_p \frac{p}{V} + \bar{q} \tau_p$$
$$\dot{q} = \bar{q} M_{\delta_e} \delta_e - \bar{q} M_q \frac{q}{V} + \bar{q} M_\alpha \alpha + \bar{q} \tau_q$$
$$\dot{r} = \bar{q} N_{\delta_r} \delta_r - \bar{q} N_r \frac{r}{V} + \bar{q} \tau_r$$

- Control effectiveness ($L_{\delta_a}, M_{\delta_e}, N_{\delta_r}$, unit `rad/s^2/Pa`): non-zero sign preserved (reflecting actual servo polarity / `CA_SV_CS*_REV`).
- Rate damping ($L_p, M_q, N_r$, unit `m/(Pa*s^2)`): positive = dissipative damping (matching multicopter `damp_* > 0`). Non-positive estimates are refused as `not_determined`.
- Static pitch stability ($M_\alpha$, unit `rad/s^2/(Pa*rad)`): negative = statically stable. Included only when $\text{std}(\alpha) \ge 1.5^\circ$ and collinearity with $\delta_e$ is bounded (VIF $< 15$); otherwise the pitch axis falls back to the 2-term $(\delta_e, q/V)$ fit and marks `pitch_alpha` as `not_determined`.
- Per-flight trim $\tau_j$ scales with $\bar{q}$, stored in `flights[].trim_rad_s2` at reference dynamic pressure $\bar{q}_{\text{ref}} = \frac{1}{2}\rho_0 V_{\text{ref}}^2$ (with $V_{\text{ref}}$ stored in `flights[].v_ref`).
- Both $\dot{\omega}$ and the regressors are filtered with a matched zero-phase 2nd-order Butterworth low-pass filter (`8 Hz`) inside each contiguous valid stretch so sensor noise is attenuated without phase bias.

### Dimensionless Derivatives (with `vehicle.yaml`)
Given wing area $S$, span $b$, mean aerodynamic chord $\bar{c} = S/b$, mass $m$, and principal inertias $(I_{xx}, I_{yy}, I_{zz})$:

$$C_{l\delta_a} = \frac{L_{\delta_a} I_{xx}}{S b}, \quad C_{lp} = -\frac{2 L_p I_{xx}}{S b^2}$$
$$C_{m\delta_e} = \frac{M_{\delta_e} I_{yy}}{S \bar{c}}, \quad C_{mq} = -\frac{2 M_q I_{yy}}{S \bar{c}^2}, \quad C_{m\alpha} = \frac{M_\alpha I_{yy}}{S \bar{c}}$$
$$C_{n\delta_r} = \frac{N_{\delta_r} I_{zz}}{S b}, \quad C_{nr} = -\frac{2 N_r I_{zz}}{S b^2}$$

Lift curve ($C_{L0}, C_{L\alpha}$) is fitted from $C_L = -m a_{z,b} / (\bar{q} S) = C_{L0} + C_{L\alpha} \alpha$ when `mass_kg`, `wing.area_m2`, `specific_force.z`, and $\alpha$ excitation are available.

### Drag & Glide Polar
Reuses `engine/analyzers/drag/fixed_wing.py` directly on fitted logs (never held-out logs), populating `ld_max`, `v_bg`, `v_ms`, and — when `mass_kg` and `wing.area_m2` (and `wing.span_m`) are supplied — `cd0`, `induced_k`, and `oswald_e`.

### Uncertainty & Grading
Block bootstrap (1 s blocks, 50 resamples) gives 90% confidence intervals. Grading per identified rotational derivative:
- **A**: relative half-width $\le 10\%$, axis $R^2 \ge 0.70$, CI does not straddle 0.
- **B**: relative half-width $\le 25\%$, axis $R^2 \ge 0.45$, CI does not straddle 0.
- **C**: relative half-width $\le 50\%$, axis $R^2 \ge 0.20$, CI does not straddle 0.
- **none** (`not_determined`): fails above criteria or non-physical damping sign.

## 2. Model File Contract (`type: "fixed_wing"`, version 2)

- `geometry`: `{"source": "vehicle_file" | "log_parameters" | "none", "wing_area_m2": ..., "wing_span_m": ..., "mean_chord_m": ..., "aspect_ratio": ..., "airspd_trim_m_s": ...}`
- `coefficients` (`FW_COEFFICIENTS`, 22 ordered keys):
  `ld_max`, `v_bg`, `v_ms`, `cd0`, `induced_k`, `oswald_e`, `cl_0`, `cl_alpha`,
  `roll_ctrl_eff`, `roll_damp`, `pitch_ctrl_eff`, `pitch_damp`, `pitch_alpha`, `yaw_ctrl_eff`, `yaw_damp`,
  `cl_da`, `cl_p`, `cm_de`, `cm_q`, `cm_alpha`, `cn_dr`, `cn_r`,
  `mass`, `inertia_xx`, `inertia_yy`, `inertia_zz` (26 keys total).
- `excitation`: `{"roll": ..., "pitch": ..., "yaw": ..., "glide": ...}`

## 3. Hold-Out Validation

- `validation.score_log(ctx, model, log_sha256)` dispatches cleanly on `model.type`.
- `roll`, `pitch`, `yaw`: 1 s windows (`WINDOW_S = 1.0`, `WINDOW_STEP_S = 0.5`, `SETTLE_S = 0.5`), Level 1 angular acceleration normalized error and Level 2 time-varying-damping exact exponential rate integration error, graded with `GRADE_ERROR` (`A <= 0.1`, `B <= 0.2`, `C <= 0.3`) and capped at `C` when `in_sample`.
- `thrust`: reported as not scored ("fixed-wing model has no propulsion thrust model").
- `drag`: reconstructs sea-level equivalent speed polar $a = \frac{1}{2 (L/D)_{\max} V_{\text{bg}}^2}$, $b = \frac{V_{\text{bg}}^2}{2 (L/D)_{\max}}$ and scores sink-rate normalized RMS error against glide samples in the scored spans with `GRADE_DRAG_ERROR` (`A <= 0.2`, `B <= 0.4`, `C <= 0.7`).
- Multi-log `validate_logs` pools fixed-wing windows and drag sums identically to multicopter validation.

## 4. Simulator Export (`--to gazebo` & `--to sih`)

Shared `engine/export/fw_physical.py` resolves mass, wing geometry, rigid-body inertia, drag polar, lift curve, control derivatives, rate damping, and nominal thruster with full provenance (`values`, `assumed`, `dropped`).

- **Gazebo (`--to gazebo`):** Self-contained PX4 v1.15.4 Gazebo (`gz-garden`, `SYS_AUTOSTART 4008`) model: `model/<name>/model.sdf` (XML SDF 1.9 with `base_link`, x500 sensor suite + airspeed sensor, wing/tail `gz-sim-lift-drag-system` plugins, revolute aileron/elevator/rudder joints, propeller thruster), `model/<name>/model.config`, `vehicle.params`, and `README.md`.
- **SIH (`--to sih`):** PX4 v1.15.4 SIH fixed-wing `vehicle.params` (`SYS_AUTOSTART 10040`, `SIH_VEHICLE_TYPE 1`, `SIH_MASS`, `SIH_IXX/IYY/IZZ`, `SIH_T_MAX`, `SIH_KDV`, `SIH_KDW`, `FW_AIRSPD_*`), with explicit `dropped` notes documenting the fixed-wing aerodynamic tables hardcoded inside PX4 SIH.
