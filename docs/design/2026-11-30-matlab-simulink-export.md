# MATLAB & Simulink Exporter (`--to matlab`): Design

**Date:** 2026-11-30
**Status:** Implementing
**Covers:** Multicopter (`type: multicopter`), Fixed-wing (`type: fixed_wing`), and VTOL (`type: vtol`) models

## 1. Intent & Goals

Fulfil the MATLAB / Simulink export target from [design.md](design.md) ("MATLAB and Simulink: a parameter file plus a reference block for the dynamics") across all three supported vehicle classes:

1. **Parameter file (`<name>_params.m`):** Pure SI MATLAB/Octave function returning a structured parameter record `p` with units, source, and grade comments for every value.
2. **6-DOF dynamics function (`<name>_dynamics.m`):** `%#codegen`-compatible MATLAB function implementing the exact reduced-form rigid-body dynamics in NED / body-FRD frames without simulator approximations (exact thrust curve `a`, blended EKF2 drag, per-axis damping, fixed-wing polar & rotational derivatives, VTOL hover+cruise blend).
3. **Simulink reference block builder (`build_<name>_simulink.m`):** Programmatic Simulink model generator (R2020b+) that creates `<name>_simulink.slx` with a MATLAB Function block wrapping `<name>_dynamics`, state Integrator initialised at hover/cruise trim, and named input/output ports—avoiding version-locked binary `.slx` compatibility failures.
4. **Standalone smoke simulation (`simulate_<name>.m`) & `README.md`:** Runs an immediate `ode45` trim check in MATLAB or GNU Octave without requiring a Simulink license.
5. **Full provenance:** Registered as built-in target `"matlab"` in `export._BUILTIN`, writing `manifest.json` and `MANIFEST.md` with every exported value's source/grade, assumed nominal values, and explicitly dropped effects.

## 2. State, Input & Frame Conventions

- **Frames:** Ground frame NED; body frame FRD; unit quaternion `q = [w; x; y; z]` rotating body -> NED with Baumgarte norm stabilisation (`k_q = 10`).
- **State `x`:**
  - `x(1:3)`: `pos_ned` [m]
  - `x(4:6)`: `vel_ned` [m/s]
  - `x(7:10)`: `quat` `[w; x; y; z]`
  - `x(11:13)`: `omega` `[p; q; r]` [rad/s]
  - `x(14:13+N)` *(multicopter & VTOL)*: `u_mot` (first-order lagged lift-rotor ESC commands)
- **Inputs `u`:**
  - Multicopter: `u` (`N x 1`, ESC commands `0..1`)
  - Fixed-wing: `u = [da; de; dr; throttle]` (`[-1, 1]` surfaces, `[0, 1]` throttle)
  - VTOL: `u = [u_lift(1..N); da; de; dr; throttle_pusher; blend]` (`blend` in `[0, 1]`, `0 = hover`, `1 = cruise`)
- **Outputs:** `[xdot, accel_body, omega_dot]`, where `accel_body` is the IMU-measured specific force `F_ext / m` matching PX4's `vehicle_acceleration`.

## 3. Physical Resolvers & Provenance

Reuses the shared physical resolvers (`physical`, `fw_physical`, `vtol_physical`) so mass overrides (`--mass-kg`), nominal fallbacks, grade-C warnings, and tailsitter $I_{xx} \leftrightarrow I_{zz}$ swaps stay 100 % consistent with SIH and Gazebo exports.

### Preserved vs Dropped
- **Preserved (no simulator loss):** Multicopter thrust curve `a`, exact EKF2 blended `BCOEF_X/Y` + `MCOEF` + `mu_z`, per-axis rotational damping, fixed-wing parabolic drag polar & dynamic-pressure-scaled control/damping/pitch-alpha derivatives.
- **Explicitly listed in `dropped`:**
  - Pure transport delay `tau_d` folded into first-order motor lag `lag_s` (note on adding a Simulink Transport Delay block if needed).
  - Battery voltage sag dynamics (exponent `c` is exported in `p`, open-loop dynamics runs at nominal `V = V_ref`).
  - Fixed-wing stall nonlinearity and lateral side-force `C_Y(beta)`.
  - VTOL transition aerodynamics (linear hover/cruise blend), tiltrotor nacelle tilt dynamics, and tailsitter transition pitch-over kinematics.

## 4. Naming & Sanitization

Vehicle names (`options.name` or `model.vehicle`) are sanitized to valid MATLAB identifiers (`^[A-Za-z][A-Za-z0-9_]*$`, capped at 40 characters so `build_<name>_simulink` stays within MATLAB's 63-character `namelengthmax` limit).
