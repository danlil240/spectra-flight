# Fixed-wing flight analysis & aerodynamics (Phase 1): design

2026-11-28 · Branch `fixed-wing-analysis` (base `main` @ `03690f8`)

## Intent

Extend `spectra-flight`'s analysis engine to **fixed-wing aircraft** (planes, flying wings, V-tails — PX4 `vehicle_type == 2` / `CA_AIRFRAME == 1`) across every analysis job (`summary`, `tuning`, `commands`, `drag`, `crash`) without duplicating multicopter code or altering any existing multicopter output.

This is **Phase 1** of the Fixed-wing milestone from `docs/design/design.md`. Phase 2 (whole-aircraft aerodynamic derivative identification, hold-out validation, and fixed-wing simulator export) builds on these canonicals, glide polar, and synthetic plane fixtures next.

## Goals, non-goals, anti-goals

**Goals**
- Every fixed-wing ULog (PX4 v1.14–v1.16) produces full, vehicle-adapted findings across all five analysis jobs:
  1. **Summary:** max/min airspeed and stall margin against `FW_AIRSPD_STALL` / `FW_AIRSPD_MIN`, plus an airspeed panel on the overview plot.
  2. **Tuning:** rate & attitude loop tracking, step response, oscillation (body rates + control surfaces), gyro noise, actuator limits (control surfaces `actuator_servos`, throttle, `FW_*_IMAX` rate integrators, TECS integrators), and dedicated **TECS airspeed & altitude hold** tracking.
  3. **Commands:** fixed-wing configured limits (`FW_R_LIM`, `FW_P_LIM_MAX`, `FW_P_LIM_MIN`, `FW_AIRSPD_MAX`, `FW_AIRSPD_MIN`, `FW_T_CLMB_MAX`, `FW_T_SINK_MAX`) and TECS altitude/airspeed setpoint response.
  4. **Drag & aerodynamics:** energy-rate glide polar from unpowered glide segments — glide ratio $(L/D)_{\max}$, minimum sink rate $v_{\text{sink,min}}$, best glide speed $V_{bg}$, and min-sink speed $V_{ms}$ with **zero vehicle file data**; full parabolic drag polar ($C_{D0}$, induced factor $k$, and Oswald efficiency $e$) when `mass_kg`, `wing.area_m2`, and `wing.span_m` are provided in `vehicle.yaml`.
  5. **Crash investigation:** fixed-wing stall / airspeed-loss & pitot-sensor fault suspect (`stall_airspeed`) with temporal causality and evidence plots.
- Built-in default checks cover fixed-wing measures without affecting multicopter flights.
- Zero regressions on all existing multicopter unit, real-log, and SITL-log tests; `SCHEMA_VERSION = 1` unchanged.

**Non-goals (Phase 2)**
- Whole-aircraft stability/control derivative identification ($C_{L\alpha}, C_{m\alpha}, C_{mq}, C_{m\delta_e}, \dots$) and fixed-wing `ModelFile` export (Phase 2).
- VTOL phase splitting (hover / transition / cruise — next milestone after Fixed-wing).

**Anti-goals**
- Guessing mass, wing area, or span when missing from `vehicle.yaml` — always refuse $C_L/C_D$ and name the missing field while still reporting the mass-free glide polar.
- Treating multicopter NED hover velocity/position loops as fixed-wing tuning failures.

## Architecture & Approaches

**Chosen approach:** Reuse existing loop/spectrum/noise analyzers for shared physics (`("multicopter", "fixed_wing")`) while adding focused fixed-wing modules where the physics genuinely differs (`tuning/tecs.py`, `drag/fixed_wing.py`, fixed-wing branch in `commands/limits.py` and `commands/response.py`, and `stall_airspeed` suspect in `crash/suspects.py`).

Alternatives rejected:
- *Duplicate every analyzer under a `fixed_wing/` package:* doubles maintenance on identical rate/attitude/spectrum/noise math and fragments the measure catalogue.
- *Force fixed-wing planes through multicopter drag/velocity analyzers:* physically wrong (planes fly on wings and TECS energy loops, not rotor tilt drag and 3D hover velocity control).

## Detailed design

### 1. PX4 Fixed-wing Canonicals (`topic_map.py`)
Add PX4 v1.14–v1.16 public topics:
- Airspeed: `air.indicated_airspeed` (`airspeed_validated.indicated_airspeed_m_s`, fallback `airspeed.indicated_airspeed_m_s`), `air.calibrated_airspeed` (`airspeed_validated.calibrated_airspeed_m_s`), `air.airspeed_source` (`airspeed_validated.airspeed_source`). (`air.true_airspeed` and `air.rho` already exist.)
- TECS: `tecs.altitude_sp`, `tecs.altitude_filtered`, `tecs.height_rate_sp` (`tecs_status.height_rate_setpoint`), `tecs.height_rate`, `tecs.airspeed_sp` (`tecs_status.true_airspeed_sp`, fallback `tecs_status.equivalent_airspeed_sp`), `tecs.airspeed_filtered` (`tecs_status.true_airspeed_filtered`), `tecs.throttle_integ`, `tecs.pitch_integ`, `tecs.mode`.
- Control surfaces: `servos.output0..7` (`actuator_servos.control[0..7]`, normalized `[-1, 1]`).

### 2. Summary (`summary/flight.py`, `summary/__init__.py`)
- When airspeed is logged (`air.true_airspeed` or `air.indicated_airspeed`): add `max_airspeed` (`summary.max_airspeed_m_s`) and `min_airspeed` (`summary.min_airspeed_m_s`, measured in air away from the first/last 5 s takeoff/landing roll or above 5 m AGL) plus an `Airspeed [m/s]` panel on `summary.overview`.
- For `fixed_wing` (or whenever `FW_AIRSPD_STALL` / `FW_AIRSPD_MIN` is present alongside airspeed): compute `min_stall_margin` (`summary.min_stall_margin_ratio` = `min_airspeed / v_ref`, using `FW_AIRSPD_STALL` when > 0 else `FW_AIRSPD_MIN`).

### 3. Tuning (`tuning/`)
- **`tracking.py` & `step.py`:** `vehicle_classes = ("multicopter", "fixed_wing")`. Select loops by vehicle class: `fixed_wing` runs `("rate", "attitude")`; `multicopter` runs all four `("rate", "attitude", "velocity", "position")`.
- **`oscillation.py`:** `vehicle_classes = ("multicopter", "fixed_wing")`. Keep `rate.{roll,pitch,yaw}` for both; for `fixed_wing`, also inspect `servos.output0..7` (`oscillation.servos.peak_rms`, `oscillation.servos.peak_hz`) instead of multi-rotor `motors` (still skipping `motors` on fixed-wing unless multiple motors are present).
- **`noise.py`:** `vehicle_classes = ("multicopter", "fixed_wing")` unchanged (board-to-body gyro PSD is identical).
- **`limits.py`:** `vehicle_classes = ("multicopter", "fixed_wing")`.
  - Multicopter behavior unchanged (`motors`, `torque`, `MC_*_INT_LIM`).
  - Fixed-wing inspects normalized `actuator_servos.control[0..7]` (`|y| >= 0.98`, measure `limits.servos.at_limit_fraction`), throttle `actuator_motors.control[0]` (optional), `FW_RR_IMAX` / `FW_PR_IMAX` / `FW_YR_IMAX` rate integrators (`limits.integrator.{roll,pitch,yaw}.near_limit_fraction`), and `allocator.unallocated_torque0..2` when present.
- **`tuning/tecs.py` (new, `("fixed_wing",)`):**
  - Tracks TECS airspeed hold (`tecs.airspeed_sp` vs `tecs.airspeed_filtered`, `tecs.airspeed.tracking_error_rms`), altitude hold (`tecs.altitude_sp` vs `tecs.altitude_filtered`, `tecs.altitude.tracking_error_rms`), and height-rate hold (`tecs.height_rate_sp` vs `tecs.height_rate`, `tecs.height_rate.tracking_error_rms`), each with worst-10 s window + plot.
  - Checks TECS integrator windup (`tecs.throttle_integ` vs `>= 0.9` of `FW_T_I_GAIN_THR` / normalized `0.9`, `tecs.pitch_integ` vs `0.9` rad or `FW_T_I_GAIN_PIT` — using `|y| >= 0.9` normalized/rad saturation indicator `tecs.throttle_integ.near_limit_fraction`, `tecs.pitch_integ.near_limit_fraction`).

### 4. Commands (`commands/`)
- **`commands/limits.py`:** `vehicle_classes = ("multicopter", "fixed_wing")`.
  - Multicopter unchanged (`MPC_*`).
  - Fixed-wing evaluates controlled modes (`POSITION_MODES | {"ALTCTL", "STAB"}`):
    - Bank angle `|roll|` vs `FW_R_LIM` (`commands.limits.fw_roll_ratio`)
    - Pitch angle: `max(pitch / FW_P_LIM_MAX, (-pitch) / |FW_P_LIM_MIN|)` (`commands.limits.fw_pitch_ratio`)
    - Max airspeed vs `FW_AIRSPD_MAX` (`commands.limits.fw_airspeed_max_ratio`)
    - Min airspeed vs `FW_AIRSPD_MIN` in cruise above 5 m AGL (`commands.limits.fw_airspeed_min_ratio`, ratio < 1 means below min airspeed)
    - Climb rate vs `FW_T_CLMB_MAX` (`commands.limits.fw_climb_ratio`)
    - Sink rate vs `FW_T_SINK_MAX` (`commands.limits.fw_sink_ratio`)
- **`commands/response.py`:** `vehicle_classes = ("multicopter", "fixed_wing")`.
  - Multicopter unchanged.
  - Fixed-wing evaluates TECS altitude error (`tecs.altitude_sp` vs `tecs.altitude_filtered` -> `commands.altitude_error_rms_m`, `commands.altitude_error_max_m`) and TECS airspeed error (`tecs.airspeed_sp` vs `tecs.airspeed_filtered` -> `commands.airspeed_error_rms_m_s`, `commands.airspeed_error_max_m_s`), with per-mode breakdown and plots.

### 5. Fixed-wing Drag & Aerodynamics (`drag/fixed_wing.py`)
Registered in `drag.ANALYZERS` with `vehicle_classes = ("fixed_wing",)` and `selection = "flight"`.

1. **Glide sample selection:**
   - Requires valid airspeed (`air.true_airspeed`, or `air.indicated_airspeed * sqrt(rho0 / rho)` when true airspeed absent) and vertical velocity (`-velocity.z` or `tecs.height_rate`, fallback numerical derivative of `-position.z`).
   - Air density $\rho$: median/interpolated `air.rho` (default ISA `1.225 kg/m^3` noted in detail).
   - Unpowered glide mask: in air, altitude $\ge 10\text{ m}$ AGL (when `position.z` present), throttle (`motors.output0`, normalized `actuator_motors`) $\le 0.05$, bank angle $|\phi| \le 15^\circ$, airspeed $V \ge 5\text{ m/s}$, contiguous stretches $\ge 2.0\text{ s}$ (trimming 0.5 s at throttle-cut edges so prop spin-down settles).
   - **Powered fallback:** if unpowered glide time $< 6\text{ s}$ and `vehicle_data.thrust_curve` + `mass_kg` are available, estimate thrust $T(\text{throttle})$ from the curve and subtract excess specific power $T V / (m g)$ to form drag-equivalent sink rate, marking the result lower confidence (capped at grade C).
2. **Total-energy sink rate & equivalent sea-level polar:**
   - Smooth $V(t)$ gently (zero-phase Savitzky-Golay / Butterworth low-pass ~0.8 Hz) to compute $\dot{V}(t)$, then:
     $$v_{\text{sink,eq}}(t) = -\left(\dot{h}(t) + \frac{V(t)\,\dot{V}(t)}{g}\right)$$
   - Normalize to sea-level density $\rho_0 = 1.225\text{ kg/m}^3$:
     $$V_e = V \sqrt{\rho / \rho_0}, \qquad v_{\text{sink},e} = v_{\text{sink,eq}} \sqrt{\rho / \rho_0}$$
   - Drop non-positive $v_{\text{sink},e} \le 0.05\text{ m/s}$ (strong thermal lift / updrafts that would invert the drag sign).
3. **Speed polar fit (no vehicle file required):**
   - Fit $v_{\text{sink},e}(V_e) = a\, V_e^3 + b / V_e$ via constrained non-negative least squares (`scipy.optimize.nnls` on columns $[V_e^3, 1/V_e]$) + block bootstrap (50 draws over 1 s blocks) for 95% confidence intervals.
   - Derived glide performance (independent of mass and wing area):
     - Best glide speed $V_{bg} = (b / a)^{1/4}$, max glide ratio $(L/D)_{\max} = \frac{1}{2\sqrt{ab}}$
     - Min sink speed $V_{ms} = (b / (3a))^{1/4}$, min sink rate $v_{\text{sink,min}} = 4 (a b^3 / 27)^{1/4}$
4. **Aerodynamic drag polar (with `vehicle.yaml`):**
   - When `mass_kg` and `wing.area_m2` ($S$) are provided:
     - $C_{D0} = \frac{2 m g\, a}{\rho_0 S}$, induced drag factor $k = \frac{\rho_0 S\, b}{2 m g}$ (exact algebraic identity with $C_D = C_{D0} + k\, C_L^2$ under steady glide $L \approx W$!).
     - Also compute binned $(C_L, C_D)$ points for verification and plotting.
   - When `wing.span_m` ($b_{\text{span}}$) is also provided: $AR = b_{\text{span}}^2 / S$ and Oswald efficiency $e = \frac{1}{\pi \, AR \, k}$.
   - When `mass_kg` or `wing.area_m2` is absent, report the glide polar cleanly and state exactly which vehicle-file fields unlock $C_{D0}$, $k$, and $e$.
5. **Quality grades (`A`, `B`, `C`, `none`):**
   - Require $a > 0, b > 0$, glide time $\ge 6\text{ s}$, airspeed spread $\ge 3\text{ m/s}$, and RMS sink residual $\le 0.6\text{ m/s}$ for grade C; $\ge 15\text{ s}$, $\ge 5\text{ m/s}$, RMS $\le 0.35\text{ m/s}$ for B; $\ge 25\text{ s}$, $\ge 8\text{ m/s}$, RMS $\le 0.20\text{ m/s}$ for A. Powered-thrust estimates cap at C.
6. **Plots (`x="airspeed"`):**
   - `drag.fw.polar`: Panel 1 = Sink rate [m/s] (measured binned + fitted polar vs $V_e$); Panel 2 = Glide ratio L/D (measured binned + fitted vs $V_e$).

### 6. Crash Investigation (`crash/suspects.py`)
- Add `stall_airspeed` ("Stall / airspeed loss or pitot fault") suspect in `crash/suspects.py`:
  - Returns `not_checked` on non-fixed-wing vehicles (zero impact on multicopter crashes).
  - On `fixed_wing`, checks:
    - Airspeed dropping below `FW_AIRSPD_STALL` (or `0.90 * FW_AIRSPD_MIN` when `FW_AIRSPD_STALL` is unset) -> `strong`
    - Airspeed sensor invalid / drop (`airspeed_source <= 0` transition or sudden drop to `< 2 m/s` while groundspeed `>= 8 m/s`) -> `strong`
    - Low airspeed (`< FW_AIRSPD_MIN`) accompanied by high pitch (`> 15 deg`) or rapid sink (`> FW_T_SINK_MAX`) -> `possible`/`strong`
  - Uses `_finalize` temporal causality so post-crash airspeed drop after impact downgrades to `secondary`.

## Testing & Verification
- Add `fixed_wing_flight_log(...)` synthetic builder in `tests/synth_fw.py` generating physically exact fixed-wing ULog data (rate/attitude loops, TECS airspeed/altitude hold, normalized `actuator_servos`, throttle-off glides obeying an exact parabolic polar $C_D = C_{D0} + k C_L^2$ across multiple airspeeds, plus configurable stall/limit-breach faults).
- Dedicated unit & integration tests:
  - `tests/engine/test_fw_tuning_commands.py`: fixed-wing summary, tracking, step response, oscillation, noise, limits, TECS, commands limits & response, and default checks.
  - `tests/engine/test_fw_drag.py`: exact recovery of $(L/D)_{\max}$, $V_{bg}$, $V_{ms}$, $v_{\text{sink,min}}$ without vehicle file; exact recovery of $C_{D0}$, $k$, Oswald $e$ with `mass_kg` + `wing.area_m2` + `wing.span_m`; accelerating glide energy-rate correction; insufficient glide / missing airspeed refusal.
  - `tests/engine/test_fw_crash.py`: fixed-wing stall crash ranks `stall_airspeed` #1; pitot failure in air ranks `stall_airspeed` #1; post-crash airspeed drop downgrades to `secondary`; clean fixed-wing flight has `detected == False`.
- All heavy / full test suite runs execute on the i9-12900K (`192.168.0.74`).
