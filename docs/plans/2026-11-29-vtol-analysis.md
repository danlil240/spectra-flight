# VTOL flight analysis (Phase 1): implementation plan

2026-11-29 · Spec: [2026-11-29-vtol-analysis.md](../design/2026-11-29-vtol-analysis.md)

## Tasks

1. **PX4 VTOL canonicals, subtype detection, and phase segmentation**
   - `src/spectra_flight/engine/topic_map.py`: add `vtol.state`, `vtol.fw_system_failure`, `status.is_vtol_tailsitter`, `status.in_transition_mode`, `status.in_transition_to_fw`, `tiltrotor.tilt`, and `VTOL_STATES`.
   - `src/spectra_flight/engine/vehicle.py`: add `vtol_type: str | None = None` to `VehicleInfo`, resolve from `is_vtol_tailsitter`, `VT_TYPE`, `CA_AIRFRAME`, `MAV_TYPE`.
   - `src/spectra_flight/engine/segments.py`: add `phases: list[Segment]` to `FlightSegments`, `in_phase()`, `phase_spans()`, build from `vtol.state` with `vehicle_type` + `in_transition_mode` fallback; include `phases` in `all()`.
   - `src/spectra_flight/engine/analyzers/commands/_shared.py` & `commands/limits.py`: add `AUTO_VTOL_TAKEOFF` to `POSITION_MODES` and exclude it from `FW_CRUISE_MODES`.

2. **Tailsitter frame adapter, standard hover pusher mask, and VTOL phase runner**
   - `src/spectra_flight/engine/analyzers/vtol/frames.py`: implement `tailsitter_fw_log()` (`+90°` pitch quaternion + `R_y(-pi/2)` body vectors + derived plot helpers) and `standard_hover_log()` (mask forward pusher motor in hover).
   - `src/spectra_flight/engine/analyzers/vtol/runner.py`: implement phase-scoped execution (`hover` MC pass, `cruise` FW pass), output namespacing (`<job>.<phase>.<rest>`, `[Hover]`/`[Cruise]` titles, `derived:<phase>.*`, `<phase>.<measure>`), and `vtol_catalogue_measures()`.
   - `src/spectra_flight/engine/analyzers/tuning/noise.py`: apply tailsitter `R_y(-pi/2)` body rotation after `board_to_body` when `vtol_type == "tailsitter"` and `vehicle_class == "fixed_wing"`.
   - `src/spectra_flight/engine/analyzers/base.py` & `analyzers/__init__.py`: hook VTOL phase dispatch into `run_analyzers`, register `vtol_transition` analyzer, and include `hover.*` / `cruise.*` phase measures in `catalogue()`.

3. **VTOL transition quality analyzer & checks**
   - `src/spectra_flight/engine/analyzers/vtol/transition.py`: implement `vtol_transition` analyzer (front/back counts, durations, aborted/failsafe detection, handoff airspeed vs `VT_ARSP_TRANS`, altitude loss/excursion, attitude/tiltrotor tilt excursions, zoomed evidence plots).
   - `src/spectra_flight/engine/check_selection.py`: add `phase` to `SPAN_NAMES` with aliases (`mc`, `fw`, `transition`).
   - `src/spectra_flight/engine/checks_vtol.yaml` & `checks.py`: add built-in VTOL default checks (`_CLASS_DEFAULT_FILES["vtol"] = "checks_vtol.yaml"`).

4. **Whole-flight adaptations & UI polish**
   - `src/spectra_flight/engine/analyzers/summary/flight.py`, `summary/__init__.py`, `summary/events.py`: VTOL subtype & phase times, cruise-scoped airspeed/stall margin, tailsitter-aware max tilt, VTOL phase timeline events.
   - `src/spectra_flight/engine/analyzers/drag/fixed_wing.py`: scan `motors.output0..11`, reference `ctx.segments.takeoff_t` for AGL altitude.
   - `src/spectra_flight/engine/analyzers/crash/onset.py`, `crash/suspects.py`, `crash/timeline.py`, `crash/__init__.py`: tailsitter-safe tilt check, `vtol.fw_system_failure` trigger, cruise-scoped `stall_airspeed`, new `vtol_transition_failure` suspect, VTOL phase transitions in crash timeline.
   - `src/spectra_flight/app/timeline.py` & `app/findings_panel.py`: color-coded VTOL phase band on `TimelineStrip`; add `Hover`, `Cruise`, `Transition`, `TECS` to `TUNING_GROUPS`.

5. **Synthetic VTOL builder, comprehensive tests, and docs**
   - `tests/synth_vtol.py`: synthetic PX4 VTOL ULog builder supporting `vtol_type` in `("standard", "tiltrotor", "tailsitter")` with hover MC physics (drag, rate/attitude/pos/vel loops), realistic front/back transitions, cruise FW physics (TECS, servos, exact parabolic glides), and configurable faults (aborted transition, transition failsafe, low-airspeed cruise stall, hover motor failure).
   - `tests/engine/test_vtol_segments.py`: VTOL subtype detection, phase segmentation (primary + fallback), `when: phase == ...` check selection, tailsitter frame math invariants.
   - `tests/engine/test_vtol_analysis.py`: end-to-end tests for standard quadplane, tiltrotor, and tailsitter covering summary, hover/cruise tuning, hover/cruise commands, hover MC drag & cruise FW glide polar, transition quality, default VTOL checks, and CLI execution.
   - `tests/engine/test_vtol_crash.py`: tailsitter healthy cruise no-false-crash, transition failure suspect, cruise stall suspect vs hover non-stall, hover motor failure.
   - Update `docs/guide/vtol.md`, `docs/design/design.md`, and `README.md`.
   - Run full pytest suite across engine, CLI, and app tests.
