# MATLAB & Simulink Exporter: Implementation Plan

1. **Core exporter (`src/spectra_flight/engine/export/matlab.py`)**
   - Identifier sanitizer (`_matlab_ident`) enforcing MATLAB naming & length limits.
   - Dispatch `export(model, options)` across `multicopter`, `fixed_wing`, and `vtol` via `physical`, `fw_physical`, and `vtol_physical`.
   - Generators for `<name>_params.m`, `<name>_dynamics.m` (`%#codegen`), `build_<name>_simulink.m`, `simulate_<name>.m`, and `README.md`, with complete `Exported` and `Note` (`assumed` / `dropped`) provenance.

2. **Registry, CLI & documentation**
   - Register `"matlab": "spectra_flight.engine.export.matlab:export"` in `src/spectra_flight/engine/export/__init__.py`.
   - Update CLI help text (if target names are listed) and update `docs/guide/export-and-replay.md`, `docs/design/design.md`, and `README.md`.

3. **Comprehensive test suite (`tests/engine/test_export_matlab.py`)**
   - Registry & lazy loading (`"matlab" in exporters()`, `write_export` manifest + `MANIFEST.md` round-trip).
   - Multicopter, fixed-wing, and VTOL (`standard`, `tiltrotor`, `tailsitter`) exports: parameter accuracy, balanced MATLAB syntax (`function`/`end`, `if`/`end`, brackets, `%#codegen`), `--mass-kg` & `--name` sanitization, hover/trim provenance, assumed & dropped notes, and error handling on invalid/incomplete models.
   - Physics cross-check: parse exported `<name>_params.m` values and verify exact match with `Physical`, `FWPhysical`, and `VTOLPhysical` (including tailsitter $I_{xx} \leftrightarrow I_{zz}$ swap and mixer sign conventions).
   - CLI `spectra-flight export ... --to matlab` integration test.

4. **Remote verification on Intel i9-12900K (`192.168.0.74`)**
   - Sync modified/new files to `C:\Users\user\projects\spectra-flight` and run `ruff check src tests` + export & CLI pytest suites remotely.
