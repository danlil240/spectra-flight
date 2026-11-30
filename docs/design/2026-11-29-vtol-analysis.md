# VTOL flight analysis & hover/transition/cruise split (Phase 1): design

2026-11-29 · Daniel Lilintal

## Intent

Extend `spectra-flight`'s analysis engine to **PX4 VTOL aircraft** across all three PX4 VTOL architectures — **standard (quadplane)**, **tiltrotor**, and **tailsitter** — covering all five analysis jobs (`summary`, `tuning`, `commands`, `drag`, `crash`) by splitting each flight into **hover**, **transition**, and **cruise** phases before running phase-appropriate analyzers.

This is **Phase 1** of the VTOL milestone from `docs/design/design.md`. Phase 2 (per-phase VTOL physical model identification, hold-out validation, and simulator export) builds on these phase segments, tailsitter frame transforms, and synthetic VTOL fixtures next.

## Goals, non-goals, anti-goals

**Goals**
- Detect VTOL subtype (`standard`, `tiltrotor`, `tailsitter`, or `unknown`) from PX4 v1.14–v1.16 logs (`vehicle_status.is_vtol_tailsitter`, `VT_TYPE`, `CA_AIRFRAME`, `MAV_TYPE`).
- Segment every VTOL flight into in-air phase spans: `hover`, `transition_to_fw`, `cruise`, `transition_to_mc` from `vtol_vehicle_status.vehicle_vtol_state` (with `vehicle_status.vehicle_type` + `in_transition_mode` fallback).
- Run existing multicopter analyzers (`tuning/*`, `commands/limits`, `commands/response`, `drag_fit`) on **hover** spans and existing fixed-wing analyzers (`tuning/*` including `tecs`, `commands/limits`, `commands/response`, `drag/fixed_wing`) on **cruise** spans, without duplicating analyzer math or regressing any multicopter/fixed-wing test.
- Handle all three VTOL architectures accurately:
  - **Standard (quadplane):** mask idle forward pusher motor(s) during hover limit/oscillation checks while checking all 12 motor channels during cruise unpowered glide detection.
  - **Tiltrotor:** track collective nacelle tilt (`tiltrotor_extra_controls.collective_tilt_normalized_setpoint`) during transitions when logged.
  - **Tailsitter:** transform hover-frame attitude, attitude setpoint, angular rates, rate setpoints, specific force, raw gyro noise, and unallocated torque by $+90^\circ$ pitch into the wing FRD frame during cruise so fixed-wing loops, bank/pitch limits, glide polar, and crash onset operate gimbal-lock-free and in physically meaningful FW axes.
- Deliver a dedicated **VTOL transition quality analyzer** (`vtol_transition`): front & back transition counts and durations, aborted/failed transitions (`fixed_wing_system_failure` / transition-back-to-hover), front-transition handoff airspeed vs `VT_ARSP_TRANS`, altitude loss/excursion, attitude excursion, tiltrotor tilt progress, and zoomed evidence plots.
- Adapt whole-flight jobs for VTOL:
  - **Summary:** VTOL subtype, hover/transition/cruise time breakdown, transition counts, cruise-scoped min airspeed & stall margin, and tailsitter-aware tilt.
  - **Crash investigation:** tailsitter-safe onset tilt detection, cruise-scoped `stall_airspeed` suspect, new `vtol_transition_failure` suspect, and VTOL phase transitions in the crash timeline.
- Add `phase` to check `when` selection (`phase == hover`, `phase == cruise`, `phase == transition`), register `hover.*`, `cruise.*`, and `vtol.transition.*` measures in the catalogue, ship built-in `checks_vtol.yaml`, and display phase colors on `TimelineWidget`.
- Keep `SCHEMA_VERSION = 1` unchanged.

**Non-goals (Phase 2)**
- VTOL per-phase physical model identification (`vehicle_model` / `fw_vehicle_model`) and simulator export.
- Aerodynamic/transition dynamics fitting during transition (reported quantitatively, not fitted).

**Anti-goals**
- Running multicopter hover drag or `MPC_*` limits across fixed-wing cruise, or checking `FW_AIRSPD_MIN` / stall during hover.
- False-alarming on tailsitter 90° cruise pitch as a crash or bank-limit breach, or on an idle quadplane pusher motor as a hover saturation fault.

## Approaches

Chosen: **Approach A — Runner-level phase orchestration + tailsitter frame adapter.**

| Approach | What you get | What it costs |
|---|---|---|
| **A. Runner-level phase orchestration + frame adapter (chosen)** | Zero duplication of MC/FW math; existing analyzers honor `ctx.selection` unchanged; tailsitter rotation isolated in one testable adapter; `SCHEMA_VERSION = 1` intact | Namespacing helper for `hover.*`/`cruise.*` findings, plots, derived signals, and measures; larger measure catalogue |
| B. VTOL branching inside every analyzer | Local wording/plot control per analyzer | Repetitive VTOL/tailsitter loops across ~12 analyzer files; high regression risk on MC/FW paths |
| C. Nested per-phase sub-results (`results.vtol.hover/cruise`) | Unmodified finding IDs and MC/FW check files | Breaks flat `Results` contract across CLI, checks, `FindingsPanel`, and `compare` |

## Detailed design

### 1. PX4 VTOL Canonicals (`topic_map.py`)
- `vtol.state`: `vtol_vehicle_status.vehicle_vtol_state` (`0` undefined, `1` `transition_to_fw`, `2` `transition_to_mc`, `3` `hover`, `4` `cruise`).
- `vtol.fw_system_failure`: `vtol_vehicle_status.fixed_wing_system_failure`, fallback `vtol_vehicle_status.vtol_transition_failsafe`.
- `status.is_vtol_tailsitter`: `vehicle_status.is_vtol_tailsitter`.
- `status.in_transition_mode`: `vehicle_status.in_transition_mode`.
- `status.in_transition_to_fw`: `vehicle_status.in_transition_to_fw`.
- `tiltrotor.tilt`: `tiltrotor_extra_controls.collective_tilt_normalized_setpoint`.

### 2. VTOL Subtype Detection (`vehicle.py`)
Add `vtol_type: str | None = None` to `VehicleInfo`. When `is_vtol` is True:
1. `status.is_vtol_tailsitter` armed mode == 1 → `"tailsitter"`.
2. `VT_TYPE`: `0` → `"tailsitter"`, `1` → `"tiltrotor"`, `2` → `"standard"`.
3. `CA_AIRFRAME`: `2` → `"standard"`, `3` → `"tiltrotor"`, `4` → `"tailsitter"`.
4. `MAV_TYPE`: `19, 20, 23` → `"tailsitter"`, `21` → `"tiltrotor"`, `22` → `"standard"`.
5. Otherwise `"unknown"`.

### 3. Phase Segmentation (`segments.py`)
Add `phases: list[Segment]` to `FlightSegments` (kind `"phase"`, names `"hover"`, `"transition_to_fw"`, `"cruise"`, `"transition_to_mc"`, clipped to `in_air`, included in `all()`). Helper methods `in_phase(*names)` and `phase_spans(*names)`. Primary source: `vtol.state`; fallback when `is_vtol`: `status.vehicle_type` + `status.in_transition_mode` + `status.in_transition_to_fw`. Non-VTOL logs emit `phases = []`.

### 4. Tailsitter Frame & Hover Pusher Adapters (`analyzers/vtol/frames.py`)
- **Tailsitter FW view (`tailsitter_fw_log`):** PX4 logs tailsitter attitude, attitude setpoint, angular rates, rate setpoints, specific force, and unallocated torque in the hover (MC) body FRD frame (`+z` toward tail, `-z` out nose). In FW cruise the wing body FRD frame is rotated by $R_{B_{\text{mc}} B_{\text{fw}}} = R_y(+\pi/2)$:
  - $q_{\text{fw}} = q_{\text{mc}} \otimes q_y(+\pi/2)$, with $q_y(+\pi/2) = [\tfrac{\sqrt{2}}{2}, 0, \tfrac{\sqrt{2}}{2}, 0]$.
  - Body vectors transform as $\mathbf{v}_{\text{fw}} = R_y(-\pi/2)\,\mathbf{v}_{\text{mc}} = (-v_z,\; v_y,\; v_x)$.
  - `rate_ctrl_status` is left unrotated because PX4's `FixedwingRateControl` already publishes FW roll/pitch/yaw integrators.
  - `tuning/noise.py` applies the same `R_y(-pi/2)` body-frame rotation after `board_to_body(..., SENS_BOARD_ROT)` when `vtol_type == "tailsitter"` and `vehicle_class == "fixed_wing"`.
  - Rotated rate/setpoint signals used in cruise plots are exported as `derived:cruise.ts.*` so the Qt app plots exact FW-frame roll/pitch/yaw curves rather than raw MC-frame ULog channels.
- **Standard VTOL hover view (`standard_hover_log`):** Masks forward pusher motor channels (`CA_ROTOR{i}_AX > 0.5` and `|CA_ROTOR{i}_AZ| < 0.5`, or channels inactive `<= 0.01` throughout hover that become active `> 0.1` in cruise) so idle pusher motors never trigger false hover saturation warnings, while genuine dead lift motors remain visible.

### 5. Runner-Level Phase Dispatch (`analyzers/vtol/runner.py` & `base.py`)
When `ctx.vehicle.vehicle_class == "vtol"` and `ctx.selection is None`:
- **Whole-flight analyzers** run directly: `summary`, `crash_investigation`, `command_acks`, `requested_mode`, `offboard_stream`, `vtol_transition`.
- **Hover pass** (if `hover_spans` non-empty): runs MC phase analyzers (`loop_tracking`, `step_response`, `oscillation`, `limits`, `noise`, `configured_limits`, `setpoint_response`, `drag_fit`) on a context with `vehicle_class="multicopter"`, `selection=hover_spans`, and `standard_hover_log` (when `vtol_type == "standard"`). Outputs are namespaced with `hover`:
  - Finding ID: `<job>.hover.<rest>` (so `FindingsPanel` groups tuning under `Hover` / `Cruise` / `Transition`).
  - Finding & plot titles: `"[Hover] <title>"`.
  - Plot IDs: `hover.<id>`, derived keys: `hover.<key>`, measures: `hover.<measure>`.
- **Cruise pass** (if `cruise_spans` non-empty): runs FW phase analyzers (`loop_tracking`, `step_response`, `oscillation`, `limits`, `noise`, `tecs_tuning`, `configured_limits`, `setpoint_response`, `fw_drag_polar`) on a context with `vehicle_class="fixed_wing"`, `selection=cruise_spans`, and `tailsitter_fw_log` (when `vtol_type == "tailsitter"`). Outputs are namespaced with `cruise`.
- Unmatched analyzers (e.g., `vehicle_model`, `fw_vehicle_model` in Phase 1) remain in `not_applicable`.

### 6. VTOL Transition Analyzer (`analyzers/vtol/transition.py`)
Job: `"tuning"`, `vehicle_classes = ("vtol",)`, finding IDs `tuning.transition.*`.
- Inspects every `transition_to_fw` and `transition_to_mc` segment (and `vtol.fw_system_failure`).
- Computes:
  - `vtol.transition.front_count`, `vtol.transition.back_count`, `vtol.transition.aborted_count`
  - `vtol.transition.front_max_duration_s`, `vtol.transition.back_max_duration_s`
  - `vtol.transition.front_end_airspeed_ratio` (handoff airspeed / `VT_ARSP_TRANS`) and `vtol.transition.front_min_handoff_airspeed_m_s` (min CAS in final 0.5 s of transition + first 2 s of cruise)
  - `vtol.transition.front_max_alt_loss_m` and `vtol.transition.back_max_alt_excursion_m`
  - `vtol.transition.max_roll_deg` and `vtol.transition.max_pitch_deg` (tailsitter pitch sweep reported as range rather than error)
  - Tiltrotor collective tilt excursion when `tiltrotor.tilt` is logged
- Produces zoomed time-series evidence plots (`vtol.transition.front`, `vtol.transition.back`) showing airspeed, altitude, roll/pitch, and actuators/tilt.

### 7. Whole-Flight Adaptations, Checks, and UI
- **`summary/flight.py` & `summary/events.py`:** VTOL subtype & phase durations (`summary.vtol_hover_time_s`, `summary.vtol_transition_time_s`, `summary.vtol_cruise_time_s`), cruise-scoped `min_airspeed` & `min_stall_margin`, tailsitter-aware `max_tilt`, and VTOL phase timeline events.
- **`drag/fixed_wing.py`:** Scan all 12 motor outputs (`motors.output0..11`) so quadplane pushers at index >= 4 are never missed, and reference `ctx.segments.takeoff_t` for AGL altitude.
- **`crash/onset.py`, `crash/suspects.py`, `crash/timeline.py`:** Tailsitter-aware tilt guard during cruise & transitions; `vtol.fw_system_failure` trigger; cruise-scoped `stall_airspeed` suspect on VTOL; new `vtol_transition_failure` suspect; VTOL state transitions in crash timeline.
- **`check_selection.py` & `checks_vtol.yaml`:** Support `phase` clause (`hover`, `cruise`, `transition_to_fw`, `transition_to_mc`, aliases `mc`, `fw`, `transition`); register `hover.*` and `cruise.*` catalogue measures; ship `checks_vtol.yaml` covering health, hover tuning/limits, cruise tuning/TECS/limits, and transition quality.
- **`app/timeline.py` & `app/findings_panel.py`:** Paint phase-colored segments (`hover`, `transition`, `cruise`) on the timeline strip's air band and add `Hover`, `Cruise`, `Transition`, and `TECS` to `TUNING_GROUPS`.
