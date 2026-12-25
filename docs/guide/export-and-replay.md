# Export, replay & compare (multicopter)

`spectra-flight` exports a model file to PX4 simulators and MATLAB / Simulink with a
full provenance manifest, builds setpoint replay plans from any flight log, and compares a real
log against its closed-loop simulated replay. All three workflows are built directly into the
desktop app under the **Tools** menu, and also run headlessly from the CLI. The engine itself
never starts Docker or a simulator;
[`examples/sitl-gate/`](../../examples/sitl-gate/README.md) runs real PX4 v1.15.4 in the loop.

### In the desktop app (`spectra-flight-app`)

- **Export a model:** **Tools → Export model to simulator...** — choose the model YAML, pick a
  target (`gazebo`, `matlab`, `sih`, or any installed plug-in), optionally select the VTOL MATLAB
  dynamics model (`blended` or `component`), choose an output folder, and review the generated
  files and provenance notes (with an **Open export folder** shortcut).
- **Create a replay plan:** **Tools → Create replay plan...** — select the real `.ulg` log,
  target simulator, segment length, and output folder to generate `plan.json` and
  `controller.params`.
- **Compare real vs simulated replay:** **Tools → Compare real vs simulated replay...** — select
  the real log, simulated replay log, and `plan.json` to inspect the segment-by-segment verdict.

### Headless CLI (CI & scripting)

```bash
spectra-flight export MODEL.yaml --to sih|gazebo|matlab --out EXPORT/ \
                      [--mass-kg KG] [--thr-mdl-fac F] [--name NAME] \
                      [--vtol-model blended|component] [--list] [--quiet]
spectra-flight replay-plan LOG --to sih|gazebo --out PLAN/ \
                           [--segment-s S] [--max-s S] [--quiet]
spectra-flight compare REAL.ulg SIM.ulg --plan PLAN/plan.json [--out FILE] [--quiet]
```

Exit codes for all three: `0` files written (`differs` in `compare` is a result, not a
non-zero exit code), `2` unusable input/model/target, `3` internal error.

---

## Exporting a model (`spectra-flight export`)

`export --list` prints every registered target (`gazebo`, `matlab`, `sih`, plus any installed third-party
plug-ins). Running `export` writes the simulator files alongside `manifest.json` and
`MANIFEST.md`, documenting:

- Every exported value, which model coefficients it came from, and their worst grade.
- Every assumption (nominal mass/κ, grade-C inputs, rotor mass split).
- Every physics term the target simulator cannot represent (with its magnitude).
- The model's hold-out validation grades when `MODEL.validation.json` sits beside `MODEL.yaml`
  (otherwise `not validated: no hold-out score for this model`).

Missing required coefficients (`thrust_per_kg`, `eff_x`, `eff_y`, `eff_z`, or `lag_total`),
unsupported rotor counts, or non-physical inertias fail cleanly with exit `2` and write
nothing.

### Nominal mass and κ

A rigid body's motion is invariant when mass, thrust, and inertia all scale together. If the
model has no mass (and `--mass-kg` is not passed), `export` uses a nominal **1.0 kg** (and
nominal **κ = 0.016 m** if missing) while preserving `T_max/m`, `T_max/I`, and `T_max·κ/I_zz`
exactly. The manifest states under `assumed`: *"1 kg taken as nominal; forces, torques and
energies in this simulation are not the vehicle's; motion is."* A measured inertia is never
mixed with a nominal mass.

### Built-in targets (PX4 v1.15.4)

**PX4 SIH (`--to sih`, quadrotors only — one rotor per quadrant):**
- Writes `vehicle.params` (`SIH_MASS`, `SIH_T_MAX`, `SIH_Q_MAX`, `SIH_L_ROLL`, `SIH_L_PITCH`,
  `SIH_IXX/IYY/IZZ`, `SIH_T_TAU` with Euler-step correction, `SIH_KDV`, `SIH_KDW`,
  `THR_MDL_FAC`, and `CA_ROTOR0..3_PX/PY` in SIH's fixed slot order).
- *Dropped:* transport delay as a delay (folded into `SIH_T_TAU`), per-axis rotational damping
  (collapsed to one `SIH_KDW`), speed-squared drag (`bcoef_*`), horizontal vs vertical drag
  difference (`mcoef` if determined, else `mu_z`), thrust curve beyond `THR_MDL_FAC`, battery
  voltage effect, non-rectangular rotor spread, speed stability (SIH has no moment from the air
  velocity).

**Gazebo (`--to gazebo`, gz-garden, multicopter 1–8 rotors, fixed-wing & VTOL):**
- Writes `model/<name>/model.sdf`, `model/<name>/model.config`, `vehicle.params`
  (`CA_ROTOR_COUNT`, `CA_ROTORn_PX/PY/KM`, `SIM_GZ_EC_FUNC/MIN/MAX`, `THR_MDL_FAC`,
  `FD_ESCS_EN 0`), and `README.md` with launch instructions (`PX4_SYS_AUTOSTART=4001`,
  `PX4_SIM_MODEL=gz_<name>`, `GZ_SIM_RESOURCE_PATH`).
- Converts PX4 body FRD positions `(x, y)` to Gazebo FLU `(x, −y)` once, splits rotor link
  mass/inertia off the base link so total mass and inertia match the model file, and refuses
  inertias that violate the rigid-body triangle inequality (which Gazebo cannot load).
- For fixed-wing models, computes horizontal and vertical tail `AdvancedLiftDrag` lift slopes
  (`CLa`) from identified pitch/yaw stiffness (`cm_alpha` / `cn_beta`) and tail moment arms
  instead of using fixed placeholder slopes, recording the exact mapping in `MANIFEST.md`.
- *Dropped (multicopter):* rotational damping (no term in `MulticopterMotorModel`), speed-squared
  drag and body-z drag (`rotorDragCoefficient` represents `mcoef` across the rotor plane only),
  separate spin-up/spin-down times when the model has one lag, transport delay as a delay (it is
  added to `timeConstantUp` and `timeConstantDown`), voltage effect, speed stability
  (no coefficient for it in the motor model), and thrust curve beyond `THR_MDL_FAC` (Gazebo idle
  speed taken as `0`). Assumes `maxRotVelocity` 1000 rad/s.

**MATLAB / Simulink (`--to matlab`, R2020b+ / GNU Octave, multicopter, fixed-wing & VTOL):**
- Writes `<name>_params.m` (15-significant-digit SI parameter struct `p` with provenance plus
  pre-computed equilibrium trim and linearized `p.linear.A`, `p.linear.B`, `p.linear.A_body`,
  `p.linear.B_body` matrices), `<name>_dynamics.m` (`%#codegen` 6-DOF rigid-body dynamics in NED /
  body FRD), `build_<name>_simulink.m` (programmatic Simulink `.slx` reference-model builder
  wiring a MATLAB Function block and state Integrator), `simulate_<name>.m` (5 s `ode45` trim
  check), and `README.md`.
- Preserves the exact thrust curve `a`, asymmetric motor lags (`tau_up`/`tau_down`), EKF2 blended
  body drag + momentum drag + vertical drag, per-axis rotational damping, rigid-body
  cross-coupling, multicopter speed stability (`p.speed_moment`, on the air velocity, so wind acts
  through it too), fixed-wing 6-component drag/lift/sideforce and roll/pitch/yaw rotational
  derivatives (including `C_Y(beta)` and airspeed-dependent pusher thrust via `v_zero_thrust_m_s`),
  and VTOL hover/cruise models (including the tailsitter 90° body-frame rotation).
- **VTOL dynamics mode (`--vtol-model`):** `blended` (default) uses a smooth scalar hover/cruise
  blend; `--vtol-model component` exports continuous component-based VTOL dynamics (momentum-theory
  rotor slipstream over wing/tail strips plus post-stall flat-plate aerodynamics across all three
  architectures: standard quadplane, tiltrotor, and tailsitter).
- **GNU Octave verification:** every exported MATLAB dynamics script and `p.linear` Jacobian is
  cross-checked against Python `dynamics.py` in CI (`pytest -m octave`) to `< 1e-9` absolute
  agreement.
- **Transport delay and servo lag:** when the model holds a delay `tau_d`, the export writes
  `p.tau_d`, the dynamics keep the pure motor lag, and `build_<name>_simulink.m` wires a
  Transport Delay block on the motor commands (for VTOL `p.hover.tau_d`, on the lift rotors only;
  surface, pusher and tilt commands are not delayed). A direct `ode45` call to `<name>_dynamics.m`
  expects an input that is already delayed by `p.tau_d`. `p.linear.A` and `p.linear.B` hold the
  motor lag without the delay, so add `tau_d` as an input delay in loop analysis. A model with
  asymmetric lag and no split in the file takes `tau_d = lag_total - (tau_m_up + tau_m_down) / 2`.
  When a fixed-wing or VTOL cruise model holds `servo_lag > 0`, the dynamics add three
  first-order surface states (`p.servo_lag_s`, 16 states for fixed-wing), and the linear model
  includes them.
- *Dropped:* battery discharge/voltage sag dynamics (exponent `c` is exported in `p`), servo
  rate limits and deadband, and fixed-wing post-stall nonlinearity in linear-aero fixed-wing
  mode. Without a `tau_d` in the model, the whole `lag_total` is one first-order `lag_s`.

### Example SIH export output

```text
$ spectra-flight export stock.model.yaml --to sih --out export-stock
Export: export-stock (PX4 v1.15.4 SIH)
Files
  export-stock/vehicle.params
  export-stock/manifest.json
  export-stock/MANIFEST.md

Assumed
  grade C: thrust_per_kg is graded C: it is exported, but the model holds it with little confidence
  ...
Dropped
  transport delay: folded into the lag: SIH_T_TAU carries lag_total 0.0501 s
  speed-squared drag: SIH has only drag linear in the velocity; the model determines none squared
  voltage effect: thrust is exported at the reference voltage; SIH has no battery voltage effect (c 0)
  per-axis damping: SIH has one rotational damping constant ...
```

### Custom exporter plug-ins

Exporters register via Python entry points under `spectra_flight.exporters`, so private or
custom simulator exporters can ship in a separate package that reads the public model file:

```toml
[project.entry-points."spectra_flight.exporters"]
my_sim = "my_pkg.exporter:export"
```

The callable takes `(model: ModelFile, options: ExportOptions) -> Export` (see
`spectra_flight.engine.export`).

---

## Replay plan (`spectra-flight replay-plan`)

Turns any multicopter log into closed-loop attitude replay segments:

- Keeps in-air stretches above **1 m** where attitude setpoints exist and no motor is
  saturated, cut into 15 s segments (`--segment-s`), keeping up to 300 s (`--max-s`) of the
  most active segments in time order.
- Writes `plan.json` (version 2: 50 Hz roll/pitch/yaw setpoints in degrees, yaw feed-forward
  rate `yaw_rate_deg_s`, collective thrust, and per-segment `min_height_m`) and
  `controller.params` (the log's attitude/rate loop gains and allocation geometry in the
  target's rotor order, with `MC_BAT_SCALE_EN 0`).
- Segments that dip below the fit's ground-effect floor (3 m by default) are still flown and
  compared on attitude and rates, and excluded from the thrust fit.

Fly a plan with real PX4 v1.15.4 using [`examples/sitl-gate/run_sitl.sh`](../../examples/sitl-gate/README.md#flying-a-replay):

```bash
# Stock simulator floor (SIH or Gazebo):
PLAN=plans/stock-1 examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params runs/same

# Exported model round trip (SIH or SIM=gz):
EXPORT=exports/stock PLAN=plans/stock-1 examples/sitl-gate/run_sitl.sh \
    examples/sitl-gate/params/stock.params runs/export
```

`fly.py --pattern replay` takes off to 60 m, aligns heading before each segment, streams
`SET_ATTITUDE_TARGET` with yaw feed-forward paced by the autopilot's clock (thrust open-loop,
no height controller), and cuts a segment short if altitude leaves 15–150 m.

---

## Comparing real vs simulated logs (`spectra-flight compare`)

Matches every segment in the simulated log by its setpoints, skips the first 2 s settling
transient, and compares roll, pitch, yaw, and 5 Hz low-passed body rates:

- **Verdict:** `agrees` when normalised RMS difference ≤ `0.3`, `differs` above `0.3`,
  `not compared` when the real signal moves less than `1°` or `0.05 rad/s` RMS.
- **Yaw feed-forward:** automatically verifies whether the simulated log carried the plan's
  `yaw_sp_move_rate`; if not (e.g., an older replay), yaw samples during yaw turns are left
  out and noted.
- **Vertical / thrust:** fits one pooled relative thrust error (`thrust_pct`, positive =
  simulated vehicle has more thrust) and vertical drag over segments that stayed above 3 m.
- **Tuning measures:** prints the tuning job's measures side by side over the compared spans.

```text
Signals over 127.2 s compared, from 2 s into each segment, the body rates low-passed at 5 Hz (agrees at a normalised difference of 0.3 or less)
  signal      RMS difference  normalised  verdict  note
  roll        0.231 deg       0.073       agrees
  pitch       0.17 deg        0.0279      agrees
  yaw         0.405 deg       0.0535      agrees
  roll_rate   0.0431 rad/s    0.242       agrees
  pitch_rate  0.0243 rad/s    0.141       agrees
  yaw_rate    0.018 rad/s     0.13        agrees

Vertical: change of vertical speed, simulated minus real, +0.135 m/s (down positive); thrust +0.2 % ...
```

### How far the closed loop is proven

- **PX4 SIH:** three same-vehicle replays agree on all six signals (roll rate 0.238–0.250,
  thrust +0.17 to +0.20 %); 1.6–2× inertia differs clearly on rates and yaw (0.46–0.78);
  +40 % thrust vehicle differs and reads +44.1 % thrust; exported stock fit lands on the floor
  (+0.39 % thrust).
- **Gazebo (`gz_x500`):** same-vehicle replays agree on all six signals (largest normalised
  error 0.169, thrust −0.22 to −0.16 %); exported fit agrees on all six signals on its thrust
  curve (thrust −0.06 %, yaw rate 2.6× floor because a model-pattern flight carries no rotor
  drag).
- **Real flights:** four public quadrotor logs replay cleanly on SIH with their own gains
  (every segment placed within 12 ms), proving the replay pipeline; no real vehicle has yet
  been replayed on a model of itself because none of the seven public test logs fits
  at grade B+ on all axes.

### Known limits of `compare`

- Per-segment verdicts can overlap between a right and wrong vehicle; trust the pooled verdict.
- Roll and pitch are ZYX Euler angles about each vehicle's own heading, so a large yaw error
  during steep pitch also reads as roll error.
- Large thrust differences over-read by ~10–12 % of their size (+44.1 % for +40 %, −10.9 %
  for −9.8 %); PX4's `hover_thrust_estimate` is shown for reference only and does not
  cross-check large thrust mismatches.
