# VTOL Phase 2 Implementation Plan

1. **Rotor geometry & frame adapters**
   - `src/spectra_flight/engine/rotors.py`: add `hover_rotor_geometry(params, data)` filtering horizontal pushers (`|ax| > 0.5, |az| < 0.5`) while leaving `rotor_geometry()` untouched for multicopters.
   - `src/spectra_flight/engine/analyzers/vtol/frames.py`: rotate `vehicle_angular_velocity.xyz_derivative[0..2]` in `tailsitter_fw_log()`.
   - `src/spectra_flight/engine/analyzers/model/samples.py` & `model/__init__.py`: support `hover_rotor_geometry` and `lift_indices` when `ctx.vehicle.vtol_type is not None`.
   - `src/spectra_flight/engine/analyzers/vtol/runner.py`: add `"vehicle_model"` to `HOVER_ANALYZERS`, `"fw_vehicle_model"` to `CRUISE_ANALYZERS`, and namespace `part.model` under `hover.*` / `cruise.*` in `prefix_output()`.

2. **VTOL model schema & multi-log builder**
   - `src/spectra_flight/engine/model_file.py`: add `"vtol"` to `MODEL_TYPES`, define `VTOL_COEFFICIENTS`, `VTOL_EXCITATION_PARTS`, `_VTOL_GEOMETRY_KEYS`, `_vtol_geometry()`, and optional `fw_v_ref_m_s` / `fw_trim_rad_s2` flight keys.
   - `src/spectra_flight/engine/analyzers/model/fixed_wing.py`: accept optional `inertia_override` in `fw_coefficients()` so VTOL hover-identified inertias (with tailsitter $I_{xx} \leftrightarrow I_{zz}$ swap) populate dimensionless cruise derivatives automatically.
   - `src/spectra_flight/engine/analyzers/model/build.py`: add `_build_vtol_model()` combining hover MC + hover drag + cruise FW + cruise glide polar across single or multiple VTOL logs with per-phase hold-outs and graceful partial-phase degradation.

3. **Hold-out validation & CLI**
   - `src/spectra_flight/engine/validation.py`: add `_score_vtol_log()` scoring both hover (MC) and cruise (FW, tailsitter-rotated) phases and pooling cleanly across windows and logs.
   - `src/spectra_flight/engine/analyzers/validation/__init__.py`: add `"vtol"` to `ANALYZER.vehicle_classes` and handle `model.type == "vtol"`.
   - `src/spectra_flight/cli.py`: update `model` subcommand help text and ensure clean formatting for VTOL models.

4. **Gazebo & SIH VTOL exporters**
   - `src/spectra_flight/engine/export/vtol_physical.py`: unified `VTOLPhysical` resolver with shared mass/inertia, tailsitter swap, and full provenance.
   - `src/spectra_flight/engine/export/gazebo.py`: `_export_vtol()` producing valid PX4 v1.15.4 Gazebo `4004` SDF (lift rotors + pusher + `AdvancedLiftDrag` + `JointPositionController` + sensors + `vehicle.params` + `model.config` + `README.md`).
   - `src/spectra_flight/engine/export/sih.py`: `_export_vtol()` producing PX4 v1.15.4 SIH `10042` (tailsitter) / `10043` (standard/tiltrotor) `vehicle.params`.

5. **Synthetic VTOL physics & comprehensive test suite**
   - `tests/synth_vtol.py`: add physically exact hover rigid-body motor dynamics (`xyz_derivative`, `f_z`, `CA_ROTOR*_KM`, `THR_MDL_FAC`) and cruise dynamic-pressure-scaled FW servo rotational dynamics across `standard`, `tiltrotor`, and `tailsitter` (opt-in or default-compatible with Phase 1 tests!).
   - `tests/engine/test_vtol_model.py`, `tests/engine/test_vtol_validation.py`, `tests/engine/test_vtol_export.py`.
   - Update `docs/guide/vtol.md`, `docs/design/design.md`, and `README.md`.

6. **Remote verification on Intel i9-12900K (`192.168.0.74`)**
   - Sync modified/new files via tarball + `scp -i ~/.ssh/smf_lan`.
   - Run `ruff check src tests` and full VTOL + fixed-wing + multicopter model/validation/export/CLI test suites on `192.168.0.74`.
