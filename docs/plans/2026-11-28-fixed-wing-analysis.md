# Fixed-wing Flight Analysis & Aerodynamics (Phase 1) — Implementation Plan

Branch: `fixed-wing-analysis` (forked from `main` @ `03690f8`)
Spec: `docs/design/2026-11-28-fixed-wing-analysis.md`
Verification host: Intel i9-12900K (`user@192.168.0.74:C:\Users\user\projects\spectra-flight`) — zero local heavy runs.

## Tasks

### Task 1: Fixed-wing canonicals, summary airspeed/stall margin, and synthetic plane builder
- `src/spectra_flight/engine/topic_map.py`: add `air.indicated_airspeed`, `air.calibrated_airspeed`, `air.airspeed_source`, `tecs.*`, `servos.output0..7`.
- `src/spectra_flight/engine/analyzers/summary/flight.py` & `summary/__init__.py`: add `summary.max_airspeed_m_s`, `summary.min_airspeed_m_s`, `summary.min_stall_margin_ratio`, and overview airspeed panel when airspeed is present (no change to multicopter logs without airspeed).
- `tests/synth_fw.py`: create `fixed_wing_flight_log(...)` synthetic fixed-wing builder with exact parabolic glide polar, TECS loops, rate/attitude loops, servos, and optional fault knobs (stall, pitot loss, limit breach, servo saturation).
- Update `tests/engine/test_reader.py` (`fixed_wing_only` canonicals) and add unit tests in `tests/engine/test_fw_summary.py` (or `test_fw_tuning_commands.py`).

### Task 2: Fixed-wing tuning (shared loops + TECS + servo/FW limits)
- `src/spectra_flight/engine/analyzers/tuning/tracking.py` & `step.py`: support `("multicopter", "fixed_wing")`; restrict fixed-wing to `("rate", "attitude")` loops.
- `src/spectra_flight/engine/analyzers/tuning/oscillation.py`: support `("multicopter", "fixed_wing")`; inspect `servos.output0..7` on fixed-wing (`oscillation.servos.peak_rms`, `oscillation.servos.peak_hz`).
- `src/spectra_flight/engine/analyzers/tuning/noise.py`: support `("multicopter", "fixed_wing")`.
- `src/spectra_flight/engine/analyzers/tuning/limits.py`: support `("multicopter", "fixed_wing")`; add control surface saturation (`limits.servos.at_limit_fraction`) and `FW_{RR,PR,YR}_IMAX` rate integrators on fixed-wing.
- `src/spectra_flight/engine/analyzers/tuning/tecs.py` (new): `Analyzer("tecs_tuning", "tuning", ("fixed_wing",), ...)` for TECS airspeed/altitude/height-rate tracking and throttle/pitch integrator saturation. Register in `tuning/__init__.py`.

### Task 3: Fixed-wing commands (`FW_*` limits & TECS response) and default checks
- `src/spectra_flight/engine/analyzers/commands/limits.py`: support `("multicopter", "fixed_wing")`; add `FW_R_LIM`, `FW_P_LIM_MAX`/`FW_P_LIM_MIN`, `FW_AIRSPD_MAX`, `FW_AIRSPD_MIN`, `FW_T_CLMB_MAX`, `FW_T_SINK_MAX` checks (`commands.limits.fw_*_ratio`).
- `src/spectra_flight/engine/analyzers/commands/response.py`: support `("multicopter", "fixed_wing")`; evaluate TECS altitude & airspeed setpoint response (`commands.altitude_error_*`, `commands.airspeed_error_*`) for fixed-wing.
- `src/spectra_flight/engine/checks_default.yaml`: add built-in checks for fixed-wing limits, servo saturation, and TECS tracking.
- Tests: `tests/engine/test_fw_tuning_commands.py` covering Tasks 1–3 end-to-end.

### Task 4: Fixed-wing drag & aerodynamics (`drag/fixed_wing.py`)
- `src/spectra_flight/engine/analyzers/drag/fixed_wing.py` (new): energy-rate unpowered glide selection, sea-level density normalization, NNLS speed-polar fit $v_{\text{sink},e} = a V_e^3 + b / V_e$ + block-bootstrap 95% CIs, $(L/D)_{\max}$, $V_{bg}$, $V_{ms}$, $v_{\text{sink,min}}$, vehicle-file drag polar ($C_{D0}$, $k$, Oswald $e$), powered-glide fallback when `thrust_curve` is supplied, quality grades (A/B/C/none), and airspeed-axis polar plots.
- Register in `src/spectra_flight/engine/analyzers/drag/__init__.py` (`ANALYZERS = [ANALYZER, fixed_wing.ANALYZER]`).
- Tests: `tests/engine/test_fw_drag.py` verifying exact recovery with and without `vehicle.yaml`, accelerating glides, low-confidence powered glides, and honest refusal on missing airspeed / insufficient glide.

### Task 5: Fixed-wing stall/airspeed crash suspect, docs, and full 12900K verification
- `src/spectra_flight/engine/analyzers/crash/suspects.py` & `crash/__init__.py`: add `stall_airspeed` suspect (`not_checked` on non-fixed-wing) and add fixed-wing airspeed canonicals to `crash.CANONICALS`.
- `tests/engine/test_fw_crash.py`: stall crash, pitot loss, post-impact secondary downgrade, clean plane flight.
- `docs/guide/fixed-wing.md` (new), `README.md`, `docs/design/design.md`, and `tests/test_packaging.py` (add guide link check).
- Sync to i9-12900K, run `ruff check src tests` + full non-GUI non-slow test suite, fix any issues, and review.
