# VTOL Phase 2 — Physical Model Identification, Hold-out Validation, and Simulator Export

**Date:** 2026-11-29
**Status:** Implementing
**Covers:** PX4 VTOL vehicles — `standard` (quadplane), `tiltrotor`, and `tailsitter`

## 1. Goals

Extend `spectra-flight` so VTOL logs support the full physical-model workflow already proven on multicopters and fixed-wing aircraft:

1. **Single-log analysis (`analyze`):** Run both hover (`vehicle_model`) and cruise (`fw_vehicle_model`) identification on VTOL flights, namespaced cleanly under `hover.*` and `cruise.*`.
2. **Multi-log model identification (`spectra-flight model`):** Build a unified `version: 2`, `type: vtol` `ModelFile` combining hover multicopter propulsion/drag/rotational dynamics and cruise fixed-wing glide polar/lift/rotational aerodynamics, with cross-phase rigid-body inertia transfer (including the exact tailsitter $I_{xx} \leftrightarrow I_{zz}$ frame swap).
3. **Hold-out validation (`spectra-flight validate` and `analyze --model`):** Score VTOL models on held-out spans and unseen flights across both hover and cruise phases, pooling cleanly into the existing `ValidationReport` schema.
4. **Simulator export (`export --to gazebo` and `export --to sih`):** Export calibrated PX4 v1.15.4 VTOL simulation packages (Gazebo `gz_standard_vtol` / `4004` SDF + params; SIH `10042_sihsim_xvert` for tailsitter and `10043_sihsim_standard_vtol` for standard/tiltrotor) with full provenance (`manifest.json`, `MANIFEST.md`).

## 2. Hover Lift-Rotor Geometry & Frame Conventions

### Standard VTOL (Quadplane) Lift Rotors
On PX4 standard VTOL airframes (`VT_TYPE = 2`), `CA_ROTOR_COUNT` includes both vertical lift rotors (`CA_ROTORi_AZ ≈ -1`) and forward-pointing pusher motor(s) (`CA_ROTORi_AX ≈ +1`, `AZ ≈ 0`). Calling strict multicopter `rotor_geometry()` raises `GeometryError` on the 90°-tilted pusher.

`rotors.hover_rotor_geometry(params, data)` separates horizontal pushers (`|ax| > 0.5` and `|az| < 0.5`) from vertical lift rotors (`tilt <= 5°`), returning:
- `RotorGeometry` containing only the vertical lift rotors (overridden by `vehicle.yaml` `propulsion.rotor_positions_m` when provided),
- `lift_indices: tuple[int, ...]` — motor channel indices fed to `model_samples`,
- `pusher_indices: tuple[int, ...]` — preserved in `model.geometry` and used by Gazebo export.

Strict `rotor_geometry()` remains untouched for multicopters.

### Tailsitter Cruise Kinematics & Inertia Swap
PX4 logs tailsitter attitude, angular velocity, angular acceleration (`xyz_derivative`), specific force, and setpoints in the hover (MC) body FRD frame. In cruise, the wing FRD frame is rotated by $R_{B_{\text{mc}} B_{\text{fw}}} = R_y(+\pi/2)$:
- `tailsitter_fw_log()` rotates quaternions by $q_y(+\pi/2)$ and body vectors — including `vehicle_angular_velocity.xyz_derivative[0..2]` — by $R_y(-\pi/2): (v_x, v_y, v_z)_{\text{mc}} \mapsto (-v_z, v_y, v_x)_{\text{fw}}$.
- Rigid-body principal inertias stored in `ModelFile` are always in the **hover (MC) body FRD frame**. When transferring hover-identified inertias into cruise fixed-wing dimensionless derivatives ($C_{l\delta_a}, C_{lp}, C_{m\delta_e}, C_{mq}, C_{m\alpha}, C_{n\delta_r}, C_{nr}$) or exporting cruise aerodynamics:
  - Standard & tiltrotor: $(I_{xx,\text{fw}}, I_{yy,\text{fw}}, I_{zz,\text{fw}}) = (I_{xx,\text{mc}}, I_{yy,\text{mc}}, I_{zz,\text{mc}})$.
  - Tailsitter: $(I_{xx,\text{fw}}, I_{yy,\text{fw}}, I_{zz,\text{fw}}) = (I_{zz,\text{mc}}, I_{yy,\text{mc}}, I_{xx,\text{mc}})$.

## 3. Model File Schema (`type: vtol`, `version: 2`)

- `MODEL_TYPES = ("multicopter", "fixed_wing", "vtol")` — full v1/v2 backward compatibility.
- **Geometry:** `source`, `vtol_type`, `rotor_count`, `rotors`, `pusher_count`, `pusher_indices`, `wing_area_m2`, `wing_span_m`, `mean_chord_m`, `aspect_ratio`, `airspd_trim_m_s`.
- **Coefficients (`VTOL_COEFFICIENTS`):** Union of shared rigid-body (`mass`, `inertia_xx`, `inertia_yy`, `inertia_zz`, `torque_to_thrust`), hover MC propulsion/dynamics/drag (`thrust_per_kg`, `thrust_max`, `a`, `c`, `tau_d`, `tau_m`, `lag_total`, `eff_x/y/z`, `damp_x/y/z`, `mu_z`, `bcoef_x/y`, `mcoef`), and cruise FW aero/control (`ld_max`, `v_bg`, `v_ms`, `cd0`, `induced_k`, `oswald_e`, `cl_0`, `cl_alpha`, `roll_ctrl_eff`, `roll_damp`, `pitch_ctrl_eff`, `pitch_damp`, `pitch_alpha`, `yaw_ctrl_eff`, `yaw_damp`, `cl_da`, `cl_p`, `cm_de`, `cm_q`, `cm_alpha`, `cn_dr`, `cn_r`).
- **Excitation (`VTOL_EXCITATION_PARTS`):** `thrust`, `hover_roll`, `hover_pitch`, `hover_yaw`, `cruise_roll`, `cruise_pitch`, `cruise_yaw`, `glide`.
- **Per-flight entries:** Preserve standard `_FLIGHT_KEYS` plus optional `fw_v_ref_m_s` and `fw_trim_rad_s2` for cruise trims alongside hover `trim_rad_s2`.
- **Partial flights:** Hover-only or cruise-only VTOL logs are handled gracefully; undetermined phase coefficients are recorded honestly as `source: "not_determined"`, `grade: "none"`, `value: null`.

## 4. Hold-out Validation

- `--holdout-every N` cuts 20 s hold-out blocks independently within hover spans and cruise spans so both phases receive held-out validation windows.
- `score_log` dispatches `model.type == "vtol"` to `_score_vtol_log`:
  - Hover spans are scored with the MC hover predictor (roll, pitch, yaw, thrust, hover drag).
  - Cruise spans (tailsitter-rotated when applicable) are scored with the FW cruise predictor (roll, pitch, yaw, cruise glide polar).
  - Window sums on `roll`, `pitch`, and `yaw` pool cleanly across hover and cruise phases (with per-regime breakdowns: hover windows naturally populate `hover`/`manoeuvring` and cruise windows populate `fast`/`manoeuvring`).
  - `thrust` scores the hover propulsion channel; `drag` scores hover MC drag and/or cruise FW glide polar (reporting both when available).
- `analyzers/validation` includes `"vtol"` in `ANALYZER.vehicle_classes` so `spectra-flight analyze log.ulg --model vtol.model.yaml` works seamlessly.

## 5. Simulator Export

- **`vtol_physical.py`:** Resolves unified `VTOLPhysical` (`hover: Physical`, `cruise: FWPhysical`, `vtol_type`, `pusher_count`, `pusher_indices`, `v_trans_m_s`) sharing one consistent mass and rigid-body inertia (with tailsitter $I_{xx} \leftrightarrow I_{zz}$ mapping for `cruise.inertia`) and full provenance (`Exported` + `Note`).
- **Gazebo (`--to gazebo`):** Generates a PX4 v1.15.4 Gazebo Garden (`gz_standard_vtol`, `SYS_AUTOSTART 4004`) package with lift `MulticopterMotorModel` rotors, forward pusher thruster, 4 `JointPositionController` control surfaces, 4 calibrated `AdvancedLiftDrag` surfaces, full sensors + airspeed sensor, `vehicle.params`, `model.config`, and `README.md`. Tiltrotor/tailsitter exports document architectural approximations explicitly in `dropped`.
- **SIH (`--to sih`):** Generates PX4 v1.15.4 SIH `vehicle.params`:
  - Tailsitter -> `SYS_AUTOSTART 10042` (`SIH_VEHICLE_TYPE 2`).
  - Standard / tiltrotor / unknown -> `SYS_AUTOSTART 10043` (`SIH_VEHICLE_TYPE 3`).
  - Exports mass, inertias, thrust/torque/arm geometry, motor lag, rotational damping, `THR_MDL_FAC`, `FW_AIRSPD_*`, `VT_ARSP_TRANS`, with explicit `dropped` notes for hardcoded SIH airfoil tables.
