# Implementation Plan: Fixed-Wing Phase 2 (Model, Validation & Export)

**Design spec:** `docs/design/2026-11-28-fixed-wing-model-export.md`  
**Branch:** `fixed-wing-model-export` (off `main` @ `01ec199`)

## Task 1: Model File Schema & Fixed-Wing Model Identification
- **Files:**
  - Modify `src/spectra_flight/engine/model_file.py`: allow `type: "fixed_wing"` in version 2 with wing `geometry`, `FW_COEFFICIENTS`, and `FW_EXCITATION_PARTS`. Keep v1 and v2 multicopter behavior identical.
  - Create `src/spectra_flight/engine/analyzers/model/fixed_wing.py`: fixed-wing sample extraction (`fw_model_samples`, `within_fw`, `without_fw`), dynamic-pressure-scaled rotational fit + block bootstrap + grading + dimensionless derivative promotion + glide polar integration, and `ANALYZER` (`fw_vehicle_model`).
  - Modify `src/spectra_flight/engine/analyzers/model/__init__.py`: export `FW_ANALYZER` in `ANALYZERS`.
  - Modify `src/spectra_flight/engine/analyzers/model/build.py`: dispatch `build_model` on vehicle class (`multicopter` vs `fixed_wing`), supporting multi-log fits, `--holdout-every`, `--holdout-log`, and disagreement warnings for fixed-wing.
  - Modify `tests/synth_fw.py`: support physically exact rigid-body rotational dynamics (`xyz_derivative` + integrated rates obeying known $L_{\delta_a}, L_p, M_{\delta_e}, M_q, M_\alpha, N_{\delta_r}, N_r$ and control-surface doublets) without breaking any existing Phase 1 fixed-wing tests.
  - Update `tests/engine/test_model_file.py` (swap the old `"fixed_wing"` invalid-type test input to `"submarine"`) and add `tests/engine/test_fw_model.py`.

## Task 2: Fixed-Wing Hold-Out Validation
- **Files:**
  - Modify `src/spectra_flight/engine/validation.py`: dispatch `score_log` and `validate_logs` cleanly for `model.type == "fixed_wing"` (1 s window Level 1 + time-varying-damping Level 2 scoring for roll/pitch/yaw, glide polar sink-rate scoring for drag, honest not-scored thrust).
  - Modify `src/spectra_flight/engine/analyzers/validation/__init__.py`: extend `vehicle_classes` to `("multicopter", "fixed_wing")`, include fixed-wing canonicals, and handle fixed-wing coefficient mapping + findings/plots cleanly.
  - Add `tests/engine/test_fw_validation.py` covering holdout, new flight, in-sample cap, perturbed/wrong model degradation, pooled multi-log validation, `analyze --model`, and `spectra-flight validate` CLI.

## Task 3: Fixed-Wing Simulator Export (`--to gazebo` & `--to sih`) & Docs
- **Files:**
  - Create `src/spectra_flight/engine/export/fw_physical.py`: translate fixed-wing `ModelFile` + `ExportOptions` into physical SI quantities with full provenance, nominal assumptions, and rigid-body inertia validation.
  - Modify `src/spectra_flight/engine/export/gazebo.py`: dispatch `model.type == "fixed_wing"` to generate self-contained PX4 v1.15.4 Gazebo `gz_advanced_plane` (`model.sdf`, `model.config`, `vehicle.params`, `README.md`) + manifest provenance.
  - Modify `src/spectra_flight/engine/export/sih.py`: dispatch `model.type == "fixed_wing"` to generate PX4 v1.15.4 SIH fixed-wing `vehicle.params` (`SYS_AUTOSTART 10040`, `SIH_VEHICLE_TYPE 1`, inertia/mass/damping/airspeed) + manifest provenance.
  - Update `docs/guide/fixed-wing.md`, `docs/design/design.md`, and `README.md`.
  - Add `tests/engine/test_fw_export.py` covering Gazebo XML parsing, aerodynamic plugin values, SIH params, manifest provenance (`values`, `assumed`, `dropped`), missing-coefficient refusals, and `spectra-flight export` CLI.

## Task 4: Static Code Review & Remote i9-12900K Verification
- Run strictly read-only `research` (`pro`) static code review across `01ec199..HEAD`.
- Fix all Critical and Important findings and add regression tests.
- Sync to i9-12900K (`user@192.168.0.74`) and run `ruff check src tests` + full fixed-wing, model, validation, export, CLI, and multicopter regression suites.
- Update & push Obsidian vault `Projects/Spectra Flight.md` and present branch-finish menu.
