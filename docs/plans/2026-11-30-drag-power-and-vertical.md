# Multicopter Power Curve & Vertical Drag: Implementation Plan

1. **Power curve analyzer (`src/spectra_flight/engine/analyzers/drag/power.py`)**
   - Multi-pack battery power binning on `DragSamples` (`V > 2.0 V`, `I > 0 A`, rejecting SIH `-1 A`).
   - Steady, level sample selection + wind resolution (autopilot -> quick `fit_drag` -> ground speed fallback).
   - Momentum-theory fit $P(V) = P_0 + P_i \phi(V/v_h) + c_3 V^3$ with disk-loading or variable-projection $v_h$, bounded NNLS, moving-block bootstrap 95 % intervals, non-extrapolated $V_{\text{be}}$ and $V_{\text{br}}$, grade (A–C), finding, measures, and `x="airspeed"` plot (power [W] + specific energy [Wh/km]).

2. **Vertical drag analyzer (`src/spectra_flight/engine/analyzers/drag/vertical.py`)**
   - Lift-rotor motor command extraction (`hover_rotor_geometry` for VTOL, `rotor_geometry` for multicopter, `esc_command` inverse of `THR_MDL_FAC`, unsaturated bins, low horizontal speed `|u_xy| <= 3.5 m/s`).
   - Three-tier thrust source cascade (`--model` `ModelFile` -> `vehicle.yaml` `propulsion.thrust_curve` + `mass_kg` -> joint self-fit fallback).
   - Bounded least-squares fit of $(k_z, \mu_z)$ with moving-block bootstrap 95 % intervals, honest `BCOEF_Z` resolution, `CdA_z` / `Cd_z` (using `reference_area_m2.top`), grade capped at B/C, finding, measures, and `x="airspeed"` plot.

3. **Registry, VTOL hover integration, and documentation**
   - Export `power.ANALYZER` and `vertical.ANALYZER` in `src/spectra_flight/engine/analyzers/drag/__init__.py` (`ANALYZERS`).
   - Add `"power_curve"` and `"vertical_drag"` to `HOVER_ANALYZERS` in `src/spectra_flight/engine/analyzers/vtol/runner.py`.
   - Update `docs/guide/drag-and-model.md`, `docs/design/design.md`, and `README.md`.

4. **Synthetic fixtures & comprehensive test suite**
   - Add synthetic helpers to `tests/synth.py`: `power_curve_log(...)` (known momentum-theory $P_0, P_i, c_3, v_h$, optional multi-pack, optional wind, optional SIH `-1 A`) and `vertical_drag_log(...)` (known `bcoef_z`, `mu_z`, thrust curve, climbs & descents).
   - Add `tests/engine/test_drag_power.py` and `tests/engine/test_drag_vertical.py`, plus update `tests/engine/test_drag.py` catalogue measure assertions and add VTOL hover coverage.

5. **Remote verification on Intel i9-12900K (`192.168.0.74`)**
   - Sync modified/new files via tarball + `scp -i ~/.ssh/smf_lan` to `C:\Users\user\projects\spectra-flight`.
   - Run `ruff check src tests` and `pytest` remotely on `192.168.0.74`.
