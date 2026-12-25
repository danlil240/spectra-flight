# Drag, vehicle model & validation (multicopter)

`spectra-flight` fits two complementary physical models from PX4 multicopter logs:

1. **Horizontal drag (`analyze` job `drag`)** — EKF2's ballistic and momentum drag
   coefficients plus steady wind, proposing `param set` lines for wind estimation.
2. **Reduced-form rigid-body & propulsion model (`analyze` job `model` and
   `spectra-flight model`)** — thrust, thrust curve, motor delay/lag, control effectiveness,
   rate damping, and inertia, plus hold-out validation (`spectra-flight validate` /
   `analyze --model`).

## Vehicle data file (`File → Edit vehicle file...` / `--vehicle`)

Physical quantities not stored in a ULog live in one optional YAML file per vehicle. In
`spectra-flight-app`, create or edit it with **File → Edit vehicle file...** (guided form with
units and live validation) and choose it via **File → Vehicle file...**; set a single flight's
take-off mass with **File → Mass for this log...** (headless CLI: `--vehicle` / `--mass-kg`).

```yaml
vehicle: quad_x500
type: multicopter
mass_kg: 2.10
reference_area_m2: {front: 0.045, side: 0.050, top: 0.110}
propulsion:
  rotor_count: 4
  prop_diameter_m: 0.254   # sets minimum height above ground for drag/model samples
  rotor_positions_m: [[0.175, 0.175], [-0.175, -0.175], [0.175, -0.175], [-0.175, 0.175]]
  torque_to_thrust_m: 0.016
inertia_kg_m2: {xx: 0.021, yy: 0.022, zz: 0.040}   # optional: measured, checked against fit
```

Every field is optional; the engine computes everything the provided fields support and names
any missing field next to uncomputed values. `--mass-kg` overrides `mass_kg` for a single log.

- **Without the file:** drag ballistic/momentum coefficients, `T_max/m`, control
  effectiveness, lag, and damping (using the log's `CA_ROTORn_PX/PY` allocation geometry).
- **With `mass_kg`:** drag area `CdA`, drag force in N, `T_max` in N, and roll/pitch inertia.
- **With `reference_area_m2`:** drag coefficient `Cd` per axis.
- **With `rotor_positions_m`:** physical arm lengths (body FRD, metres, in PX4's rotor order);
  important when PX4's allocation parameters do not hold physical arms (for example, SIH
  allocates at ±1 m while flying 0.2 m arms).
- **With `torque_to_thrust_m` (κ):** yaw inertia `I_zz`.
- **With `inertia_kg_m2`:** cross-checked against identified inertia (warns if >20 % apart).
- **With standard COTS hardware (`propulsion.components`):** pick your motor, ESC, propeller, and
  battery from the offline catalog to automatically derive `prop_diameter_m`, `thrust_curve`, and
  `torque_to_thrust_m` with honest provenance — see the
  [Propulsion Hardware Catalog guide](propulsion-catalog.md).

---

## Drag (multicopter)

In `spectra-flight-app`, open the log (**File → Open...**) with your vehicle file selected
(**File → Vehicle file...**) and click any finding under **Drag** to inspect the fitted curves
and proposed EKF2 parameters. Headless CLI equivalent:

```bash
spectra-flight analyze LOG [--vehicle FILE] [--mass-kg KG]
```

Fits PX4 v1.15.4 EKF2's multirotor drag model (`drag_fusion.cpp`) to body x/y specific force
and 3D body airspeed: ballistic coefficients (`EKF2_BCOEF_X`, `EKF2_BCOEF_Y`, kg/m²), momentum
drag (`EKF2_MCOEF`, 1/s), one steady wind vector, and accelerometer biases jointly, with 95 %
confidence intervals.

### What to fly

Straight legs at several speeds, out and back on two perpendicular lines, at several headings
(or with sideways legs) so air moves along both body x and y, on a calm day, above 10 m.

- Grade A requires ≥8 m/s (95th percentile) along both body axes; below 3 m/s on either axis,
  that axis is not flown and drag is not measured.
- Without heading variety, steady wind cannot be separated from constant accelerometer bias:
  one offset per axis is solved instead and the grade is capped at C.
- A body axis flown too slowly to resolve quadratic drag (or whose interval lies above EKF2's
  upper limit of 200 kg/m²) is noted as unresolved and does not lower the grade.

### Cross-check and EKF2 proposals

- **Tilt cross-check:** compares fitted drag against `−g·R_bn[2, 0:2]` over ≥60 s of steady
  level flight (independent of the accelerometer). Warns if the 95 % interval excludes 0 and
  disagreement exceeds 20 %.
- **Proposed parameters (grade A or B):** printed ready to paste into the PX4 MAVLink shell
  (and stored in `results.json` under `proposals` and `proposal_notes`):

```text
Proposed parameters
# From the drag fit, grade B.
# EKF2_BCOEF_Y is its upper limit, 200: the body y drag was not resolved at the speeds flown (above 833 kg/m²).
param set EKF2_BCOEF_X 40
param set EKF2_BCOEF_Y 200
param set EKF2_MCOEF 0.15
param set EKF2_DRAG_CTRL 1
```

If drag fusion was already on and a flown parameter differs by more than 2× from the proposal,
the **EKF2 drag parameters** finding warns. At grade C nothing is proposed.

### Power curve (best endurance & best range)

When the log records valid positive battery current (`battery_status.current_a > 0`, summed
across all connected packs), `power_curve` bins steady, level electrical power (`V · I`)
against horizontal airspeed (using solved or autopilot wind, or falling back to ground speed
flagged at max grade C) and fits a momentum-theory curve:

$$P(V) = P_0 + P_i \cdot \phi(V / v_h) + c_3 V^3$$

where $v_h$ comes from disk loading when `mass_kg`, `prop_diameter_m`, and rotor count are
given, or is fitted otherwise. It reports **hover power** (`drag.power_hover_w`),
**best-endurance speed** (`drag.speed_best_endurance_ms`, minimum power), and **best-range
speed** (`drag.speed_best_range_ms`, minimum Wh/km) with 95 % block-bootstrap intervals and
plots over airspeed. Speeds whose true minimum lies above the speeds flown are reported as
unresolved rather than extrapolated. Simulators without battery current (such as PX4 SIH,
which logs `-1 A`) skip cleanly as not applicable.

### Vertical drag (climb & descent)

When a flight includes axial climbs and/or descents at low horizontal airspeed (`|u_xy| <=
3.5 m/s`, `p95(|w_z|) >= 1.5 m/s`), `vertical_drag` fits quadratic and linear body-z drag
(`drag.bcoef_z`, `drag.mu_z`, plus `drag.cda_z_m2` with `mass_kg` and `drag.cd_z` with
`reference_area_m2.top`). Thrust comes from a three-tier cascade:

1. An identified `--model` file (`thrust_per_kg`, `a`, `c`, and motor lag) — max grade **B**.
2. `vehicle.yaml`'s `propulsion.thrust_curve` + `mass_kg` — max grade **B**.
3. Joint self-fit fallback from `actuator_motors` — max grade **C**, noting thrust–drag
   coupling uncertainty.

Both `power_curve` and `vertical_drag` also run automatically on the hover phase of VTOL logs
under `hover.*`.

---

## Vehicle model (multicopter)

In `spectra-flight-app`, single-log model findings appear automatically under **Model** when you
open a log. To fit a full-rate, multi-log model file (with block or whole-log hold-outs), open
**Tools → Identify vehicle model...**, add your training logs, configure hold-outs, and click
**Identify model** (it can also load the resulting model straight into the main window).

Headless CLI equivalent:

```bash
spectra-flight analyze LOG [--vehicle FILE] [--mass-kg KG] [--fit accurate|fast]
spectra-flight model LOG [LOG ...] --out MODEL.yaml [--vehicle FILE] [--mass-kg KG]
                     [--holdout-every N] [--holdout-log LOG ...] [--refine-oe | --no-refine-oe] [--quiet]
spectra-flight preflight VEHICLE.yaml --out MODEL.yaml [--mass-kg KG]
spectra-flight stability MODEL.yaml [--airspeed M_S] [--wind N,E[,D]] [--out stability.json]
```

Identifies the multicopter's reduced-form dynamics from ESC commands (`actuator_motors` undone
through the logged `THR_MDL_FAC`), body angular velocity/acceleration, and body-z specific
force:

- **Thrust:** `thrust_per_kg` (`T_max/m`), thrust curve `a` in `f(u) = (1 − a)·u + a·u²`,
  battery voltage exponent `c`, and body-z drag `mu_z`. When collective command span is too
  narrow and `a` is held at the flown `THR_MDL_FAC` (rather than fitted from flight),
  `thrust_per_kg` is capped at grade **C** (note: `a held at flown THR_MDL_FAC`).
- **Motor response & ESC RPM telemetry (`esc_status`):** transport delay `tau_d`, first-order
  lag `tau_m`, and optional asymmetric spin-up / spin-down lags (`tau_m_up`, `tau_m_down`) when
  excited; always reported as `lag_total = tau_d + tau_m`, and split only when both 90 %
  intervals are narrower than 10 ms. When per-motor `esc_status` RPM telemetry is logged at
  ≥ 50 Hz (with real motor lag ≥ 3 ms, excluding zero-lag simulator command echoes), the engine
  directly identifies `tau_d`, `tau_m_up`/`tau_m_down`, and the `u → ω` curve (`omega_max_rad_s`
  and equivalent `a` via physically consistent $\omega^2$ curve matching), switches thrust and
  torque regressors to normalized $\omega^2$, and runs `summary.esc_dropouts` and
  `summary.esc_rpm_tracking` health checks. When the split is not resolved but `lag_total` is
  graded, the model file still keeps the fitted `tau_d` and `tau_m` with `grade: none` and
  `source: held` (only when `tau_m > 2 ms`). Validation, simulation and the exports then use the
  split the fit used. Without it they take `lag_total` as one first-order lag, and validation
  says so in `nuisance.tau_d.source`.
- **Roll, pitch, yaw & rotor spin-up reaction:** control effectiveness (`eff_x`, `eff_y`,
  `eff_z`), rate damping (`damp_x`, `damp_y`, `damp_z`), rigid-body cross-coupling
  (`ω × (I ω)` when inertia ratios are supported), gated angular-momentum rotor spin-up yaw
  inertia (`yaw_inertia = J_r ω_max / I_zz`, integrated without differentiation via
  $h = r - k_{\text{spin}} M_{\text{spin}}$ and carried into `dynamics.py` & MATLAB exports),
  and per-flight trims.
- **Speed stability:** the moment of the air flowing across the rotors, `speed_x` (roll per m/s
  of sideways speed) and `speed_y` (pitch per m/s of forward speed), in rad/s² per m/s. With the
  rotors above the centre of mass `speed_x` is negative and `speed_y` positive. Multicopters
  only; a VTOL's hover model leaves it out.
- **Physical values:** `thrust_max`, `inertia_xx`, `inertia_yy`, `inertia_zz` when `mass_kg`
  (and `torque_to_thrust_m` for `zz`) are supplied. The inertia depends on the thrust curve. When
  `a` is held instead of fitted, each inertia carries a note that it can be 25 % or more off, and
  so does the warning about a difference from the measured `inertia_kg_m2`.
- **Observability diagnostics:** each model fit inspects parameter collinearity / Fisher
  information and flags under-excited parameters honestly instead of silently extrapolating.

### Level-2 output-error refinement (default on; `--no-refine-oe`)

By default (`refine_oe=True`, checked in **Tools → Identify vehicle model...**, `--no-refine-oe`
to disable), `spectra-flight model` runs a fast decimated multiple-shooting nonlinear
output-error pass on top of the Level-1 IV/regression seed (skipped on `esc_rpm` fits). It
jointly refines effectiveness, damping, lag, thrust, speed stability, and trims by minimizing
rate roll-out error over multi-second windows—with an acceleration $R^2$ collapse guard
(retaining the Level-1 fit if any valid rotational channel drops below `0.15`) and physical bound
enforcement.

A second guard works per axis. Over multi-second open-loop windows the refinement can lower the
rate error by raising rotational damping, which hides a slow wind or trim drift and makes the
acceleration fit worse. When an axis's damping rose and its acceleration $R^2$ fell more than
`0.05` below the Level-1 value, that axis's damping, effectiveness, speed stability and trims
are moved back toward Level-1 until the drop is within `0.05`. The model's warnings name the
axis and both damping values. Expect a higher strict error on a held-out flight whose trim
differs from the fitted flights: the lower damping no longer absorbs that difference.

### Pre-flight assembly (`spectra-flight preflight`) & trim / stability (`spectra-flight stability`)

- **Before first flight:** `spectra-flight preflight VEHICLE.yaml --out preflight.model.yaml`
  (GUI: **Tools → Assemble pre-flight model...**) builds a valid `model.yaml` from `vehicle.yaml`
  geometry, mass, inertia, wing specs, and the propulsion catalog (`catalog_bench` /
  `catalog_derived`). Every coefficient is tagged with its pre-flight source and grade so you
  can check trim, eigenmodes, and Gazebo/MATLAB simulation before flying, then refine from real
  flight logs later.
- **Trim, linearization & modal analysis:** `spectra-flight stability MODEL.yaml` (GUI:
  **Tools → Trim & stability analysis...**) solves nonlinear 6-DOF equilibrium trim (at a chosen
  `--airspeed`, `--climb-deg`, `--turn-rate-deg-s`, `--heading-deg`, `--wind`, and `--rho`),
  computes the 3-parameter attitude-error linearized `(A, B)` matrices, checks controllability
  rank, and classifies longitudinal/lateral eigenmodes. The 9-state core (`A_core`, `B_core`)
  used for the controllability check takes motor and servo lags at their steady-state gain; the
  full `A` and `B` keep them as states.

Every coefficient carries a 90 % block-bootstrap interval, a grade (`A`, `B`, `C`, or `none`
from interval width and channel R²), and a source. Negative damping or negative body-z drag is
unphysical and grades `none`; negative effectiveness triggers a rotor-geometry warning.

In doublets the rate and the speed move together, so a speed stability and the damping beside it
are uncertain together. The engine keeps the share of it that the flight supports, and less from a
slow flight. The note gives the share when it is too uncertain to grade: the value then has grade
`none`, and stays in the model because the damping was fitted beside it. It is 0, and the fit is
made without it, when the flight does not show it, when the axis's fit explains none of the motion
(R² below 0), or when the damping could be graded only without it.

### Closed-loop bias and instrumental variables

In closed loop, PX4's rate controller feeds gyro noise into `actuator_motors`, biasing
ordinary least squares downward on effectiveness, damping, and lag. The engine therefore fits
roll, pitch, and yaw by two-stage least squares using delayed `vehicle_rates_setpoint`
(0.10–0.20 s) and its derivative as instruments. When rate setpoints are absent or weak
(Cragg–Donald first-stage F < 100, typical of gentle Position-mode flights without stick
doublets), that axis falls back to least squares, notes `closed-loop bias possible`, and caps
at grade C.

Least squares also reads the lag of those axes short, and the lag is shared by all channels. The
vertical acceleration is in no rate loop, so the thrust channel does not have this bias. When an
axis has no usable setpoints, the total lag is taken from the thrust channel alone if all of these
hold: its R² is at least 0.8, it shows a motor lag above 2 ms, its 90 % interval is at most 10 ms
wide, and the lag that all channels fit together is below that interval and at least 1 ms shorter
than the thrust channel's. All channels still place the split between
`tau_d` and `tau_m`, and one motor lag is fitted for speeding up and slowing down. The interval of
`lag_total` then holds both values, and its note gives them. A flight without hard climbs and
descents usually fails these conditions and keeps the shorter lag. Effectiveness and
damping keep their own closed-loop bias either way: log the setpoints to remove it.

### What it needs

- **High-rate logging (`SDLOG_PROFILE` bit 4 or 3):** `actuator_motors` and
  `vehicle_angular_velocity` at ≥100 Hz. At 10 Hz only the thrust balance is fitted.
- **Excitation:** stick doublets on roll, pitch, and yaw (Stabilized, Acro, or Offboard rates)
  and hard climbs/descents (`a` requires the summed command per rotor to span ≥0.4, else it is
  held at the flown `THR_MDL_FAC`).
- **Speed, for the speed stability:** flying sideways and forward and back at several m/s. Below
  0.1 m/s RMS of speed variation it is not fitted.

### `analyze` vs `spectra-flight model`

- **`analyze` (job `model`):** fits one log, all of it at the full rate (up to about a minute on a
  long flight), cross-checks the model's hover command against PX4's `hover_thrust_estimate`
  (warns over 10 % apart), and proposes `THR_MDL_FAC` and `MPC_THR_HOVER` at grade A or B.
  - **`--fit fast`** (app: **File → Fast model fit**) takes a few seconds instead: it fits at 100 Hz,
    and on at most the 240 s with the most motor activity. It is less accurate, above all in damping
    and yaw. The thrust finding says when it was used.
- **`spectra-flight model`:** fits one or more logs jointly (shared dynamics, per-flight trims)
  at full rate with no time limit, writes a version 3 YAML model file
  (`format: spectra-flight-model`, `version: 3`; versions 1 and 2 still read, without a speed
  stability), folds in drag coefficients when any log
  graded A or B, and warns when single-log fits disagree with the joint fit beyond both
  intervals.

```yaml
format: spectra-flight-model
version: 3
vehicle: sih_quadx_stock
type: multicopter
coefficients:
  thrust_per_kg: {value: 4.99279, interval: [4.97697, 5.00664], unit: m/s^2, grade: C, source: identified}
  lag_total: {value: 0.0501118, interval: [0.0483848, 0.0517048], unit: s, grade: C, source: identified}
  eff_z: {value: 3.35225, interval: [3.29699, 3.38805], unit: rad/s^2, grade: A, source: identified}
```

### Proven accuracy and unmodelled terms

On PX4 v1.15.4 SIH (`examples/sitl-gate`, `--pattern model`, stock and changed physics):
thrust per kg and effectiveness within 4 %, inertia within 4 %, damping within 8 %, delay plus
lag within 4 ms; `mu_z` reads 6–14 % low due to estimator vertical-velocity error. On Gazebo
`gz_x500`: thrust per kg within 0.3 %, roll/pitch/yaw effectiveness within 4 %, `a` within
0.02 of `1.0`, and lag `23.2–23.7 ms` (between 12.5 ms up and 25 ms down).

Not modelled (the `not_modelled` list of the model file): inflow, ground effect, gyroscopic
pitch/roll coupling, products of inertia, battery sag dynamics beyond `c`, and rotor aerodynamics
beyond the reduced form. The list follows the fit. "rotor inertia" is on it unless `yaw_inertia`
is identified, and "asymmetric motor response" is on it unless `tau_m_up` and `tau_m_down` are.

---

## Hold-out validation (multicopter)

In `spectra-flight-app`:
- **Single flight (with interactive plots):** choose **File → Model file...** to score the open
  log and inspect the **Validation** job's findings and measured-vs-predicted Spectra plots.
- **Pooled multi-log validation:** open **Tools → Validate model...**, pick the model YAML and
  evaluation logs, and view the pooled axis-by-regime table (also writes `MODEL.validation.json`
  beside the model so simulator exports record the validation grades).

Headless CLI equivalent:

```bash
spectra-flight model LOG [LOG ...] --out MODEL.yaml [--vehicle FILE] \
                     [--holdout-every N] [--holdout-log LOG ...] [--no-refine-oe]
spectra-flight validate MODEL.yaml LOG [LOG ...] [--vehicle FILE] \
                        [--mode conditional|strict] [--wind NORTH,EAST] [--out FILE] [--quiet]
spectra-flight analyze LOG --model MODEL.yaml [--vehicle FILE]
```

Before exporting or trusting a model, score it on data the fit did not see:

- `--holdout-every N` (`N >= 2`) leaves every Nth 20 s in-air block (plus 0.1 s guard on each
  side) out of the fit and records `holdout_s` in the model file.
- `--holdout-log LOG` (repeatable) keeps an entire log out of the fit (`fitted: false`).
- `validate` matches each log by SHA-256: held-out spans for a partially held-out log, the
  whole flight for an unseen log, or the whole flight marked **in-sample** (capped at grade C)
  for a fitted log with no hold-out. In-sample logs are excluded from the pooled table
  whenever any hold-out log is present.
- **`--mode conditional` vs `--mode strict`:** `conditional` (default) allows missing per-flight
  trims, reference voltage `V_ref`, or drag wind to be fitted on the scored flight (and reports
  every fitted quantity transparently). `strict` freezes all model parameters with zero refitting
  on scored data—the gold standard for unseen-flight generalization and regression benchmarks.
- **`--wind NORTH,EAST`:** supplies an independent ambient horizontal wind vector (NED, m/s) for
  air-relative velocity scoring in strict or conditional mode.

### Scoring and grades

Scored data is cut into overlapping 1 s windows (0.5 s step), labelled `aggressive`,
`climb or descent`, `forward`, `hover`, or `other`, and scored at two levels (plus multi-horizon
roll-out errors at **1 s, 2 s, 5 s, and 10 s** in `MODEL.validation.json`):

- **Level 1:** predicted vs measured angular acceleration and body-z specific force (matched
  filters).
- **Level 2:** model integrated from the window's starting rate over 1 s vs measured rate
  (roll, pitch, yaw).

| Grade | Roll, pitch, yaw (level 2 normalised) | Thrust bias | Drag (level 1 normalised) |
|---|---|---|---|
| A | ≤ 0.1 | ≤ 2 % | ≤ 0.2 |
| B | ≤ 0.2 | ≤ 5 % | ≤ 0.4 |
| C | ≤ 0.3 | ≤ 10 % | ≤ 0.7 |
| none | > 0.3 or not scored | > 10 % | > 0.7 |

Regimes with fewer than 10 windows report `too few windows` (ungraded). Quiet axes (pooled
rate change < 0.05 rad/s, or drag airspeed < 3 m/s) report `not excited` (ungraded). Missing
damping, lag, or `mu_z` is taken as `0` and explicitly noted. A missing speed stability is taken
as `0` without a note, so a model file of version 1 or 2 scores as it did before.

`validate` prints a pooled axis-by-regime table and writes `MODEL.validation.json` beside the
model (automatically picked up by `spectra-flight export`). `analyze --model` exposes the same
scores under job `validation`, plots measured vs predicted over time with scored spans marked,
and publishes `validation.*` measures (including `validation.in_sample`, so a check of `max: 0`
can require a genuine hold-out).
