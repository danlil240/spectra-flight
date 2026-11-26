# Validation and export, plan 2 of 3: export, replay and compare on SIH

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Turn a model file into a PX4 SIH parameter set with a manifest of what was assumed
and dropped, replay any log's attitude and thrust setpoints in simulation with real PX4, and
compare the simulated log with the real one. Prove it on SIH: the same vehicle agrees, a
changed vehicle differs, and the exported fit lands at the same-vehicle floor.

**Architecture:** The design's build-order steps 4 to 6. The engine gets three pure commands
and never starts a simulator.

- `engine/export/`: `physical.py` (the model's ratios as kilograms, newtons and kg·m²),
  `__init__.py` (the exporter interface, the registry over entry points, the manifest),
  `curve.py` (the simulation's `THR_MDL_FAC`), `sih.py`.
- `engine/replay.py`: a log to setpoint segments and the controller's parameters.
- `engine/compare.py`: a real log against its simulated replay.
- `examples/sitl-gate/`: `replay_lib.py` (pure helpers), `fly.py --pattern replay`,
  `run_sitl.sh` with `EXPORT` and `PLAN`.

Plan 3 adds the Gazebo target, the real flights, the app's "Model file…" item and the README.

**Tech Stack:** Python 3.10+, NumPy, SciPy, PyYAML, pyulog, `importlib.metadata`. SITL:
Docker, PX4 v1.15.4 SIH, MAVSDK 3.17.4, as `examples/sitl-gate` uses. Task 7 flies six
simulated flights by hand (about 10 minutes each), Task 5 one.

**Spec:** `docs/design/2026-11-25-validation-export-multicopter.md` (binding), sections
"Export", "Replay plan", "Flying a replay", "Compare" and "Proof". Requires plan 1
(`docs/plans/2026-11-25-validation-holdout.md`) merged: model file version 2, `validate`.

## Global Constraints

- **Code rules:** as plan 1. The engine never starts a simulator, Docker or a network
  connection. `fly.py` and `replay_lib.py` run inside the PX4 container, where
  `spectra_flight` is not installed: they import only the standard library and MAVSDK.
- **Exit codes:** 0 written; 2 for a file or option that cannot be used (also: a model that
  cannot be exported to that target); 3 internal error.
- **Targets:** PX4 `v1.15.4`. SIH is quadrotor only, one rotor per quadrant.
- **SIH's rotor slots** (`sih.cpp`, v1.15.4): slot 0 front right (+x, +y), 1 rear left
  (−x, −y), 2 front left (+x, −y), 3 rear right (−x, +y); spins +, +, −, −. `SIH_DT_S =
  0.004`.
- **Nominal values:** `NOMINAL_MASS_KG = 1.0`, `NOMINAL_KAPPA_M = 0.016`.
- **Required to export:** `thrust_per_kg`, `eff_x`, `eff_y`, `eff_z`, `lag_total`. Anything
  else missing is exported as 0 or nominal and listed under `assumed`.
- **Replay:** `REPLAY_HZ = 50.0`, `SEGMENT_S = 15.0`, `MAX_S = 300.0`; flown from
  `REPLAY_ALTITUDE_M = 60.0`, cut short outside 15 to 150 m; `REPLAY_SETTLE_S = 3.0` in Hold
  before each segment; the first `SKIP_S = 2.0` of each segment is flown and not compared.
- **Compare:** verdict `agrees` at a normalised difference of at most `AGREE = 0.3` (starting
  value; Task 7 sets it from the SIH floors and records it).
  2026-11-26, Task 7 (the [record](../design/2026-11-25-validation-export-multicopter-record.md)'s R-30 to R-36):
  `AGREE` 0.3 and `QUIET` (1°, 0.05 rad/s) kept, measured against the SIH floors; the body
  rates low-passed at `RATE_LOWPASS_HZ = 5.0` on both logs, the simulated stretch ending at what
  was flown; yaw absolute and wrapped, without the samples where the real log fed yaw forward
  (`YAW_FF_MIN_RAD_S = 0.01`, `YAW_FF_SETTLE_S = 2.0`); `thrust_pct` and `drag_1_s` one fit of
  the speed difference over all segments from `VERTICAL_SKIP_S = 0.5` s, per segment the
  thrust error at that drag.
  2026-11-26, final review (the record's R-37): where samples are left out, the real signal's
  RMS (the denominator, and `QUIET`'s test) is taken about the mean of each contiguous run of
  kept samples; on `stock-1` yaw is then "not compared" in every run.
- **Files written by the engine:** UTF-8, LF, POSIX paths inside them, atomic writes, fixed
  key order. Numbers at 6 significant figures.
- **Tests:** the task's own files while working; the full suite before the commits of Tasks
  2, 4 and 6.

## Review Focus

1. **A model with a nominal mass** exported and flown: every ratio is kept, and the manifest
   and stdout both say forces and torques are not the vehicle's. (Task 1, Task 3)
2. **A quadrotor that is not one-per-quadrant** (a plus layout, rotors on the axes): `export
   --to sih` and `replay-plan --to sih` exit 2 with "SIH needs one rotor in each quadrant",
   no file written. (Task 3, Task 4)
3. **A log with no replayable stretch** (Acro throughout, or under 2 s of attitude
   setpoints): `replay-plan` exits 2 naming the reason of each skipped stretch; it does not
   write a plan with no segments. (Task 4)
4. **A simulated log in which a segment was cut short or never flown** (the vehicle left the
   height band, or the flight ended early): `compare` reports it, compares the rest, and
   exits 0; with no segment placed it exits 2. (Task 6)
5. **A plan and a log that do not belong together** (`compare REAL SIM --plan` with a plan
   made from another log): exit 2 naming both `sha256` values. (Task 6)

---

### Task 1: Ratios to physical values

**Files:**
- Create: `src/spectra_flight/engine/export/__init__.py` (the dataclasses only, in this
  task), `src/spectra_flight/engine/export/physical.py`
- Test: `tests/engine/test_export_physical.py`

**Interfaces:**
- Produces, in `export/__init__.py`:

```python
class ExportError(ValueError): ...      # the model cannot be exported; names the coefficient

@dataclass(frozen=True)
class Exported:                 # one number that went out
    name: str; value: float; unit: str
    source: str                 # the coefficient(s) it came from, e.g. "thrust_per_kg, mass"
    grade: str                  # the worst grade among them; "n/a" for given values

@dataclass(frozen=True)
class Note:
    what: str                   # "mass", "per-axis damping", …
    text: str                   # one sentence: what was taken or lost, with its size
```

- Produces, in `physical.py`:

```python
@dataclass(frozen=True)
class Physical:
    mass_kg: float
    t_max_n: float                              # one rotor at full command
    rotors: tuple[tuple[float, float, int], ...]  # (x, y, spin) m, body FRD, the model's order
    inertia: tuple[float, float, float]         # kg m^2, xx yy zz
    kappa_m: float
    lag_s: float
    damping: tuple[float, float, float]         # N m s/rad, d_i * I_i; 0 where not determined
    mcoef: float | None; mu_z: float | None     # 1/s
    bcoef: tuple[float | None, float | None]    # kg/m^2
    a: float                                    # the vehicle's thrust curve shape
    flown_thr_mdl_fac: float | None             # the fitted flights' value when they agree to 0.01

def physical(model: ModelFile, mass_kg: float | None = None
             ) -> tuple[Physical, list[Exported], list[Note]]   # values, their provenance, assumed
```

  Rules (the spec's table): mass from the argument, else the model's `mass`, else
  `NOMINAL_MASS_KG` (assumed, with the sentence "forces, torques and energies in this
  simulation are not the vehicle's; motion is"). `t_max_n = thrust_per_kg · m`. Inertia: a
  model inertia whose source is `measured` is taken as it is; otherwise `I_xx = t_max_n /
  eff_x`, `I_yy = t_max_n / eff_y`, `I_zz = t_max_n · κ / eff_z`. κ from `torque_to_thrust`,
  else `NOMINAL_KAPPA_M` (assumed). Lag from `lag_total`. A required coefficient that is null
  raises `ExportError` with its name and the model file's own note. A coefficient graded C
  adds a `Note("grade C", …)` naming it. Geometry with source `log_parameters` adds a note
  that nobody vouched for the rotor positions. `a`: the model's `a` value (when its source is
  `log_parameter` that is the flown `THR_MDL_FAC`). `flown_thr_mdl_fac`: over the flights
  with `fitted: true` only (plan 1's final review added the key; a log held out whole did not
  shape the model, and its vehicle setting may differ); `None` when they disagree by more
  than 0.01 or none carries a value.

- [ ] **Step 1: Failing tests.**
  - `test_flown_factor_is_the_fitted_flights`: two fitted flights at 0.30 and 0.305 and a
    held-out one (`fitted: false`) at 0.0: `flown_thr_mdl_fac` 0.30 (to 0.01); with the
    fitted ones at 0.30 and 0.0: `None`.
  - `test_sih_truth_to_physical`: a model with `thrust_per_kg` 5.0, `mass` 1.0, `eff_x` and
    `eff_y` 200.0, `eff_z` 3.33333, `torque_to_thrust` 0.02, `lag_total` 0.047972, `damp_*`
    (1.0, 1.0, 0.833333), `mu_z` 1.0: `t_max_n` 5.0, inertia (0.025, 0.025, 0.03), damping
    (0.025, 0.025, 0.025), to 1e-5 relative; no assumed note.
  - **Review Focus 1**, `test_ratios_survive_a_nominal_mass`: the same model without `mass`
    and `torque_to_thrust`: `mass_kg` 1.0 and `kappa_m` 0.016 are in `assumed`; and for
    `mass_kg=2.5` given: `t_max_n / mass_kg`, `t_max_n / inertia[0]`, `t_max_n · kappa_m /
    inertia[2]` equal the model's `thrust_per_kg`, `eff_x`, `eff_z` to 1e-9.
  - `test_a_measured_inertia_is_kept`: `inertia_xx` with source `measured` 0.03 is exported
    as 0.03, and `Exported.source` says measured.
  - `test_a_missing_required_coefficient`: `eff_y` null raises `ExportError` whose text
    holds "eff_y" and the model file's note for it; likewise `lag_total`.
  - `test_missing_optional_parts_are_assumed`: damping and drag null: zeros and `None`, each
    in `assumed`.
  - `test_grade_c_and_unvouched_geometry_are_noted`.
- [ ] **Step 2: Run**; fail. **Step 3: Implement.** **Step 4: Run**; pass.
- [ ] **Step 5: Commit** `Export: the model's ratios as physical values`.

### Task 2: The exporter interface, the thrust curve rule, the manifest and `export`

**Files:**
- Modify: `src/spectra_flight/engine/export/__init__.py`, `src/spectra_flight/cli.py`,
  `pyproject.toml`
- Create: `src/spectra_flight/engine/export/curve.py`
- Test: `tests/engine/test_export.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: `physical`, `Exported`, `Note`, `ExportError` (Task 1); plan 1's
  `file_sha256` (`engine/model_file`) and `validation_path`, `read_validation`
  (`engine/validation_file`, which imports nothing of the scoring: import them from there,
  not from `engine/validation`).
- Produces:

```python
EXPORT_FORMAT, EXPORT_VERSION = "spectra-flight-export", 1
ENTRY_POINT_GROUP = "spectra_flight.exporters"

@dataclass(frozen=True)
class ExportOptions:
    mass_kg: float | None = None
    thr_mdl_fac: float | None = None      # the vehicle's flown THR_MDL_FAC, when given
    name: str | None = None               # the exported vehicle's name; default the model's

@dataclass(frozen=True)
class Export:
    target_version: str                   # "PX4 v1.15.4 SIH"
    files: dict[str, str]                 # relative POSIX path -> text
    values: list[Exported]
    assumed: list[Note]
    dropped: list[Note]

Exporter = Callable[[ModelFile, ExportOptions], Export]

def exporters() -> dict[str, Exporter]    # built-ins, then entry points of the group
def write_export(model: ModelFile, model_path: Path, target: str, options: ExportOptions,
                 out_dir: Path) -> Export  # the files, manifest.json and MANIFEST.md

# curve.py
def flown_factor(p: Physical, option: float | None) -> float
def sim_thr_mdl_fac(a: float, flown: float, rotor_curve: Callable[[np.ndarray], np.ndarray]
                    ) -> tuple[float, float]   # the simulation's THR_MDL_FAC, largest difference
```

  `exporters()`: a static table of this package's own (`{"sih": "spectra_flight.engine.
  export.sih:export"}`, loaded lazily) merged with `importlib.metadata.entry_points(group=
  ENTRY_POINT_GROUP)`; an entry point cannot replace a built-in name. `pyproject.toml`
  registers `sih` in that group too, as a private package would register its own.

  `flown_factor`: the option, else `p.flown_thr_mdl_fac`, else `p.a`.
  `sim_thr_mdl_fac`: with `f_x(u) = (1 − x)·u + x·u²` and its inverse on [0, 1] (as
  `samples.esc_command`), the vehicle's thrust against demand is `f_a(f_flown⁻¹(d))` and the
  simulation's `rotor_curve(f_s⁻¹(d))`; `s` in [0, 1] minimises the summed squared difference
  over `d = 0.05, 0.10, …, 1.00` (bounded scalar minimisation); the second value is the
  largest absolute difference over those points, as a fraction of full thrust.

  Manifest (`manifest.json`, and `MANIFEST.md` with the same content as headed lists):
  `format`, `version`, `created`, `engine_version`, `model` (the file name), `model_sha256`,
  `target`, `target_version`, `values`, `assumed`, `dropped`, `validation`. `validation` is
  `{"scope", "axes": {axis: {"grade", "error", "bias_pct", "windows", "note",
  "in_sample"}}}` (the pooled scores; `note` and `in_sample` as plan 1's final review made
  them, so a grade that is in-sample, capped or taken with a missing coefficient as 0 reads
  as that in the manifest, and `MANIFEST.md` prints "in-sample" beside such an axis) when
  `validation_path(model_path)` exists, reads, and names this model's `sha256`; otherwise
  `null`, and `MANIFEST.md` and stdout carry the line "not validated: no hold-out score for
  this model" (also when the file is of another `sha256`: "…: the validation file is of
  another model").
- CLI: `spectra-flight export MODEL --to NAME --out DIR [--mass-kg KG] [--thr-mdl-fac F]
  [--name NAME] [--quiet]` and `spectra-flight export --list`. stdout: the files written,
  then "Assumed" and "Dropped" lists, then the validation line. `--out` must not exist or be
  an empty directory, or hold only a previous export's files (a `manifest.json` of
  `EXPORT_FORMAT`); otherwise exit 2.

- [ ] **Step 1: Failing tests.**
  - `test_curve_rule`: with `rotor_curve = lambda u: u` (SIH): `(a, flown) = (0, 0)` →
    `(0.0, 0.0)`; `(0.3, 0.3)` → `s` 0 and difference under 1e-6; `(0.3, 0.0)` → `s` 0 and
    difference 0.075 (to 0.002). With `lambda u: u * u` (a quadratic rotor): `(1, 0)` →
    `(0.0, 0.0)`; `(0, 0)` → `s` 1.0 (to 0.01), difference under 0.005.
  - `test_registry`: `exporters()` has `"sih"`; a monkeypatched `entry_points` returning
    `sphera` adds it; one returning a second `sih` does not replace the built-in.
  - `test_manifest`: a fake exporter's `Export` is written: the files exist, `manifest.json`
    has the keys in the order above, `model_sha256` is the model file's, and `MANIFEST.md`
    names every assumed and dropped note.
  - `test_manifest_validation`: with `M.validation.json` of this model the manifest holds its
    grades, and an axis written with `in_sample: true` and a note keeps both (and reads
    "in-sample" in `MANIFEST.md`); with one of another `sha256`, and with none, `validation`
    is null and the "not validated" line is printed.
  - CLI: `--list` prints `sih`; an unknown `--to` exits 2 listing the targets; `--out` at a
    non-empty folder without a manifest exits 2; an `ExportError` exits 2 with its text.
- [ ] **Step 2: Run**; fail. **Step 3: Implement**; then
  `.venv/Scripts/python.exe -m pip install -e . --no-deps` so the entry point is registered.
- [ ] **Step 4: Run** both files, then the full suite.
- [ ] **Step 5: Commit** `Export: the exporter interface, the manifest and spectra-flight export`.

### Task 3: The SIH exporter

**Files:**
- Create: `src/spectra_flight/engine/export/sih.py`
- Test: `tests/engine/test_export_sih.py`

**Interfaces:**
- Consumes: `physical`, `flown_factor`, `sim_thr_mdl_fac`, `Export`, `ExportOptions`.
- Produces:
  - `SIH_DT_S = 0.004`; `SIH_SLOTS = ((1, 1), (-1, -1), (1, -1), (-1, 1))` (signs of x, y).
  - `sih_slots(rotors: Sequence[tuple[float, float]]) -> list[int]`: for each SIH slot, the
    index of the model's rotor in that quadrant; `ExportError("SIH needs one rotor in each
    quadrant …")` otherwise (also for a rotor count other than 4, naming the count).
  - `export(model: ModelFile, options: ExportOptions) -> Export` with one file,
    `vehicle.params`: comment lines (`#`) naming the model, its `sha256` is not known here so
    the header names the vehicle and target only, then `NAME VALUE` lines in this order:
    `SIH_MASS`, `SIH_T_MAX`, `SIH_Q_MAX`, `SIH_L_ROLL`, `SIH_L_PITCH`, `SIH_IXX`, `SIH_IYY`,
    `SIH_IZZ`, `SIH_T_TAU`, `SIH_KDV`, `SIH_KDW`, `THR_MDL_FAC`, `CA_ROTOR0_PX`,
    `CA_ROTOR0_PY`, … `CA_ROTOR3_PY`.

  Values: `SIH_Q_MAX = t_max_n · kappa_m`; `SIH_L_ROLL` the mean of `|y|` and `SIH_L_PITCH`
  the mean of `|x|` over the rotors; `SIH_T_TAU = SIH_DT_S / (1 − exp(−SIH_DT_S / lag_s))`
  (a lag under 1e-4 s is written as `SIH_DT_S`); `SIH_KDW` the mean of the damping values
  that are determined (0 when none); `SIH_KDV = mass · mcoef` when `mcoef` is determined,
  else `mass · mu_z` when that is, else 0; `THR_MDL_FAC` from `sim_thr_mdl_fac(p.a,
  flown_factor(p, options.thr_mdl_fac), lambda u: u)`; `CA_ROTORk_PX/PY` =
  `SIH_SLOTS[k]` times (`SIH_L_PITCH`, `SIH_L_ROLL`).

  `dropped` always names: the transport delay (folded into the lag; with the model's
  `tau_d` when the fit split it), speed-squared drag (with `bcoef_*` when determined), the
  voltage effect (with `c` when determined), the thrust curve (the largest difference from
  the curve rule, when above 0.005). And when they apply: per-axis damping (each axis's
  `KDW / I` against the model's), the drag not written (`mu_z` against `mcoef`, per cent),
  rotors off the rectangle (the spread of `|x|` and `|y|`).

- [ ] **Step 1: Failing tests.**
  - `test_sih_stock_truth_exports_the_stock_parameters`: the Task 1 truth model, rotors
    `[(0.2, 0.2, 1), (-0.2, -0.2, 1), (0.2, -0.2, -1), (-0.2, 0.2, -1)]`: `SIH_MASS` 1,
    `SIH_T_MAX` 5, `SIH_Q_MAX` 0.1, `SIH_L_ROLL` 0.2, `SIH_L_PITCH` 0.2, `SIH_IXX` 0.025,
    `SIH_IYY` 0.025, `SIH_IZZ` 0.03, `SIH_T_TAU` 0.05, `SIH_KDV` 1.0, `SIH_KDW` 0.025,
    `THR_MDL_FAC` 0, each to 1e-4 relative (absolute 1e-6 for zeros).
  - `test_sih_changed_truth`: thrust 7, inertia (0.04, 0.05, 0.06), `Q_MAX` 0.15, lag
    0.077980 → `SIH_T_MAX` 7, `SIH_IXX` 0.04, `SIH_IYY` 0.05, `SIH_IZZ` 0.06, `SIH_Q_MAX`
    0.15, `SIH_T_TAU` 0.08; `dropped` names per-axis damping with the three `KDW / I`.
  - `test_the_file_is_a_gate_parameter_file`: every non-comment line matches
    `^[A-Z][A-Z0-9_]* -?[0-9.]+(e-?[0-9]+)?$`; LF line ends.
  - `test_slots_follow_the_quadrants`: the model's rotors in another order give the same
    file; **Review Focus 2**: a plus layout `[(0.2, 0), (-0.2, 0), (0, 0.2), (0, -0.2)]` and
    an 8-rotor model each raise `ExportError` ("one rotor in each quadrant", "8 rotors").
  - `test_mu_z_fills_the_drag`: `mcoef` null, `mu_z` 1.0 → `SIH_KDV` 1.0 and a dropped note
    "body-z drag written for all directions"; both null → 0 and an assumed note.
  - **Review Focus 1**, `test_nominal_mass_is_said`: no mass: `SIH_MASS` 1.0 and the
    assumed note's sentence on forces and torques.
- [ ] **Step 2: Run**; fail. **Step 3: Implement.** **Step 4: Run** the export test files.
- [ ] **Step 5: Commit** `Export: PX4 SIH parameters from a model file`.

### Task 4: The replay plan

**Files:**
- Create: `src/spectra_flight/engine/replay.py`
- Modify: `src/spectra_flight/engine/topic_map.py` (canonical names for
  `vehicle_attitude_setpoint.q_d[0..3]` and `.thrust_body[2]`, where missing),
  `src/spectra_flight/cli.py`, `tests/synth.py` (`model_flight_log` logs
  `vehicle_attitude_setpoint` with `q_d` and `thrust_body` from its attitude loop, where it
  does not already)
- Test: `tests/engine/test_replay.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: `sih_slots` (Task 3); `file_sha256`; `rotor_geometry`.
- Produces:

```python
REPLAY_FORMAT, REPLAY_VERSION = "spectra-flight-replay", 1
REPLAY_HZ, SEGMENT_S, MAX_S, MIN_SEGMENT_S = 50.0, 15.0, 300.0, 4.0

class ReplayError(ValueError): ...

@dataclass(frozen=True)
class Segment:
    t0: float; t1: float                 # s, log time
    heading_deg: float                   # the vehicle's yaw at t0
    roll_deg: list[float]; pitch_deg: list[float]; yaw_deg: list[float]
    thrust: list[float]                  # 0..1; sample k is at t0 + k / REPLAY_HZ

@dataclass(frozen=True)
class Plan:
    log: str; sha256: str; target: str
    segments: list[Segment]
    skipped: list[dict]                  # {"t0", "t1", "reason"}

def plan_replay(ctx: AnalysisContext, log_name: str, sha256: str, target: str,
                segment_s: float = SEGMENT_S, max_s: float = MAX_S) -> Plan
def controller_params(params: Mapping[str, float], geometry: RotorGeometry, target: str
                      ) -> tuple[dict[str, float], list[str]]     # values in file order, notes
def write_plan(plan: Plan, controller: dict[str, float], notes: list[str], out_dir: Path) -> None
def read_plan(path: Path) -> Plan
```

  Replayable time: in the air; the attitude setpoint topic present with no gap over 0.2 s;
  not in `ACRO`; outside `samples._saturated_spans`. Each replayable stretch is cut into
  consecutive segments of `segment_s`; a remnant under `MIN_SEGMENT_S` is dropped. Over
  `max_s`: keep the segments with the largest summed variance of the three angle setpoints,
  in time order. Setpoints are held (previous sample) onto the 50 Hz grid; angles are the
  ZYX Euler angles of `q_d`; `thrust = clip(−thrust_body[2], 0, 1)`. No segment at all
  raises `ReplayError` listing the skipped stretches with their reasons.

  `controller_params`: `ALLOW` (exact names and `fnmatch` patterns): `MC_ROLL_P`,
  `MC_PITCH_P`, `MC_YAW_P`, `MC_YAW_WEIGHT`, `MC_ROLLRATE_*`, `MC_PITCHRATE_*`,
  `MC_YAWRATE_*`, `MC_RR_INT_LIM`, `MC_PR_INT_LIM`, `MC_YR_INT_LIM`, `MC_AIRMODE`,
  `IMU_GYRO_CUTOFF`, `IMU_DGYRO_CUTOFF`, `IMU_GYRO_NF0_*`, `IMU_GYRO_NF1_*`; the builder
  completes it against `param show` in the v1.15.4 container and lists in `NOT_IN_TARGET`
  the names v1.15.4 does not have. `MC_BAT_SCALE_EN` is written 0 with a note when the log
  has it at 1; `IMU_GYRO_DNF_EN` is written 0 with a note when it is not 0 (the simulators
  give no ESC speed or FFT to drive it). `CA_ROTORn_PX/PY`: for `sih`, the log's rotor in
  each SIH quadrant written to that slot (`sih_slots`; `ReplayError` otherwise), `KM` not
  written; for other targets, the log's own values with `KM`. Never `SIH_*`, `SIM_*` or
  `THR_MDL_FAC`.

  Files: `plan.json` (the dataclass, fixed key order) and `controller.params` (`NAME VALUE`
  lines, the notes as `#` comments at the top).
- CLI: `spectra-flight replay-plan LOG --to NAME --out DIR [--segment-s S] [--max-s S]
  [--vehicle FILE] [--quiet]`; stdout: the segments (start, length), the skipped stretches,
  the notes.

- [ ] **Step 1: Failing tests** on `model_flight_log()` and `quad_hover_log()`.
  - `test_segments_are_cut_from_the_setpoints`: every segment is 15 s (750 samples) or the
    stretch's remnant of at least 4 s, lies in the air, and `roll_deg[k]` equals the log's
    setpoint held at `t0 + k/50` to 1e-6 degrees; `thrust` is in [0, 1].
  - `test_max_s_keeps_the_most_active`: with `max_s=45` three segments remain, in time
    order, and they are the three with the most setpoint variance.
  - `test_controller_params_come_from_the_log`: the log's `MC_ROLLRATE_P` is in the file; no
    name starts with `SIH_`, `SIM_` or equals `THR_MDL_FAC`; a log with `MC_BAT_SCALE_EN` 1
    gives 0 and a note; a parameter in `NOT_IN_TARGET` is left out and noted.
  - `test_allocation_geometry_for_sih`: a log with `CA_ROTORn` at (±0.13, ±0.22) in an order
    other than SIH's gives `CA_ROTOR0_PX 0.13`, `CA_ROTOR0_PY 0.22`, `CA_ROTOR1_PX -0.13`, …
    in SIH's slots, and no `CA_ROTORn_KM`.
  - `test_plan_round_trip`: `read_plan` of the written file equals the plan; another
    `format` or `version` raises `ReplayError` naming the key.
  - **Review Focus 3**, `test_nothing_to_replay`: a flight in `ACRO` throughout raises
    `ReplayError` whose text holds "ACRO"; the CLI exits 2 and writes nothing.
  - **Review Focus 2**: a plus-layout quad with `--to sih` exits 2, "one rotor in each
    quadrant".
- [ ] **Step 2: Run**; fail. **Step 3: Implement.**
- [ ] **Step 4: Run** `tests/engine/test_replay.py tests/test_cli.py tests/engine/test_synth.py`,
  then the full suite (the synthetic flight gained a topic).
- [ ] **Step 5: Commit** `Replay: a log's setpoint segments and controller parameters`.

### Task 5: Flying a replay in the gate

**Files:**
- Create: `examples/sitl-gate/replay_lib.py`
- Modify: `examples/sitl-gate/fly.py`, `examples/sitl-gate/run_sitl.sh`,
  `examples/sitl-gate/README.md`
- Test: `tests/test_sitl_gate_scripts.py`

**Interfaces:**
- Consumes: `plan.json`, `controller.params` (Task 4); `vehicle.params` (Task 3).
- Produces, in `replay_lib.py` (standard library only; loaded in the tests by path):

```python
REPLAY_ALTITUDE_M, BAND_M, SETTLE_S = 60.0, (15.0, 150.0), 3.0
def load_plan(path: str) -> dict                       # checks format and version
def setpoint(segment: dict, t: float, hz: float) -> tuple[float, float, float, float]
    # roll, pitch, yaw (deg), thrust at t seconds into the segment: the held sample
def outside_band(height_m: float) -> bool
def merge_params(*texts: str) -> str                   # NAME VALUE lines, a later file wins,
                                                       # first-seen order, comments dropped
def flight_time_s(plan: dict) -> float                 # segments, settles and returns: the timeout
```

  Run as a script it serves `run_sitl.sh`, which has the host's Python as `$PYTHON`:
  `replay_lib.py merge FILE [FILE …]` prints the merged parameters and `replay_lib.py
  flight-time PLAN.json` prints the seconds.

- `fly.py --pattern replay --plan FILE`: take off to `REPLAY_ALTITUDE_M`; per segment: Hold;
  turn to `heading_deg`; `SETTLE_S`; `offboard.set_attitude` at the plan's rate through the
  samples (wall-clock paced, the sample chosen by elapsed time); `offboard.stop`, Hold;
  return to `REPLAY_ALTITUDE_M` over the takeoff point. A segment stops early when
  `outside_band`; `fly.log` gets one line per segment: `segment 3: flown 15.0 s` or
  `segment 3: cut short at 9.4 s, height 14.8 m`. Then return and land. Exit 1 on a MAVSDK
  error, as the other patterns.
- `run_sitl.sh`: `EXPORT=DIR` and `PLAN=DIR`. The applied parameters are
  `merge_params(PARAM_FILE, EXPORT/vehicle.params, PLAN/controller.params)`, written to
  `OUT_DIR/applied.params`, and `check_params.py` checks the log against that file. With
  `PLAN`: `plan.json` and `replay_lib.py` are copied in beside `fly.py`, the pattern is
  `replay`, `FLY_TIMEOUT` defaults to `flight_time_s` plus 300, and the final `analyze
  --checks` step is skipped: the exit code is 0 when the flight flew and the parameters
  applied, 2 and 4 as before. Without `EXPORT` and `PLAN` the script behaves as it does now.

- [ ] **Step 1: Failing tests** (`tests/test_sitl_gate_scripts.py`, no Docker).
  - `test_setpoint_holds_the_last_sample`: at `t = 0.039` with 50 Hz the sample is index 1;
    past the end it is the last.
  - `test_merge_params_later_wins`: `"A 1\nB 2\n"`, `"# c\nB 3\nC 4\n"` → `"A 1\nB 3\nC 4\n"`.
  - `test_outside_band`: 14.9 and 150.1 are outside; 15.0 and 150.0 are not.
  - `test_load_plan_checks_the_format`.
  - `test_fly_py_parses`: `ast.parse` of `fly.py`; `"replay"` is in its `PATTERNS`.
  - `test_run_sitl_syntax`: `sh -n examples/sitl-gate/run_sitl.sh` exits 0 (skipped where
    `sh` is not on the PATH).
- [ ] **Step 2: Run**; fail. **Step 3: Implement.**
- [ ] **Step 4: Run** the test file; then one real run, recorded in the task's report:
  `spectra-flight replay-plan spike/sitl-logs/stock-1/flight.ulg --to sih --out plans/stock-1`
  and `PLAN=plans/stock-1 ./run_sitl.sh params/stock.params runs/replay-smoke`; exit 0,
  `fly.log` shows every segment flown, and the log holds an Offboard span per segment. The
  existing gate still works: `./run_sitl.sh params/stock.params runs/stock-check` exits 0.
- [ ] **Step 5: Document** the replay pattern, `EXPORT` and `PLAN` in the README.
- [ ] **Step 6: Commit** `Replay: fly a plan in the SITL gate`.

### Task 6: Compare

**Files:**
- Create: `src/spectra_flight/engine/compare.py`
- Modify: `src/spectra_flight/cli.py`, `tests/synth.py`
- Test: `tests/engine/test_compare.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: `Plan`, `read_plan` (Task 4); `run_analyzers`, `tuning.ANALYZERS`;
  `AnalysisContext.selection`.
- Produces:

```python
COMPARISON_FORMAT, COMPARISON_VERSION = "spectra-flight-comparison", 1
SKIP_S, AGREE, MIN_COMPARED_S = 2.0, 0.3, 3.0
QUIET = {"angle_deg": 1.0, "rate_rad_s": 0.05}   # a real signal's RMS about its mean under
                                                 # this: "not compared"
SIGNALS = ("roll", "pitch", "yaw", "roll_rate", "pitch_rate", "yaw_rate")

class CompareError(ValueError): ...

@dataclass(frozen=True)
class Placed:
    index: int; t0_real: float; t0_sim: float | None
    flown_s: float                       # 0 when not placed
    note: str                            # "", "cut short at 9.4 s", "not found in the simulated log"

@dataclass(frozen=True)
class SignalComparison:
    rms_diff: float | None; normalised: float | None
    verdict: str                         # "agrees" | "differs" | "not compared"
    note: str

@dataclass(frozen=True)
class Comparison:
    real: dict; sim: dict; plan_sha256: str            # {"log", "sha256"} each
    segments: list[Placed]
    compared_s: float
    signals: dict[str, SignalComparison]               # SIGNALS, pooled over the segments
    per_segment: list[dict[str, SignalComparison]]
    vertical: dict       # {"dv_diff_m_s": mean over segments, "thrust_pct": …, "per_segment": […]}
    measures: list[dict] # {"name", "real", "sim", "difference", "spread"}

def place(plan: Plan, sim: AnalysisContext) -> list[Placed]
def compare_logs(real: AnalysisContext, real_sha256: str, sim: AnalysisContext,
                 sim_sha256: str, plan: Plan) -> Comparison
def write_comparison(c: Comparison, path: Path) -> None
def format_comparison(c: Comparison) -> list[str]
```

  `place`: within the simulated log's `OFFBOARD` spans, in order, each plan segment is
  matched to the next span by cross-correlating the span's roll and pitch attitude setpoints
  with the segment's (the shift within ±1 s with the highest correlation; under 0.9: "not
  found"); `flown_s` is the span's length, and a span shorter than the segment by more than
  0.5 s is "cut short at …".

  Per signal and segment, over `[SKIP_S, flown_s]` (segments with less than
  `MIN_COMPARED_S` left are not compared): the simulated signal is resampled onto the real
  one's times shifted by `t0_sim − t0_real`; yaw is taken relative to each log's value at
  `SKIP_S`, and unwrapped. `rms_diff` is the RMS of the difference; `normalised` is it over
  the RMS of the real signal about its mean; pooled values use the sums of squares over all
  compared samples. Verdict: "not compared" under `QUIET`; else "agrees" at `normalised ≤
  AGREE`.

  Vertical, per segment: `(Δv_z,sim − Δv_z,real)` between `SKIP_S` and the segment's end, and
  `thrust_pct = −100 · that / (g · seconds)` (positive: the simulated vehicle has more
  thrust).

  `measures`: the tuning analyzers run on each log with `selection` set to its compared
  spans; for every measure both give among `rate.*.tracking_error_rms`,
  `attitude.*.tracking_error_rms`, `rate.*.rise_time_s`, `rate.*.overshoot`,
  `rate.*.delay_s`: the two values, their difference, and `spread` = the larger of the two
  `_std` values where the measure has one.

  `compare_logs` raises `CompareError` when the plan's `sha256` is not the real log's
  (naming both), and when no segment is placed.
- `tests/synth.py`: `replay_pair(sim_overrides: dict | None = None, cut_short: int | None =
  None) -> tuple[FlightLog, FlightLog, Plan]`: a `model_flight_log()` as the real flight, its
  plan, and a simulated flight of the same synthetic vehicle (with `sim_overrides` on the
  vehicle's knobs) that, for each segment, hovers 5 s in HOLD and then tracks the segment's
  attitude and thrust setpoints in OFFBOARD with the same loops, logging its own
  `vehicle_attitude_setpoint`; `cut_short=k` ends segment k after 6 s.
- CLI: `spectra-flight compare REAL SIM --plan PLAN.json [--out FILE] [--quiet]`; default
  output `SIM.comparison.json` beside the simulated log; stdout: the segments, the signal
  table, the vertical line, the measures table.

- [ ] **Step 1: Failing tests.**
  - `test_the_same_vehicle_agrees`: `replay_pair()`: every segment placed with `t0_sim`
    within 0.05 s of the truth; roll, pitch and both rates "agree" with `normalised` under
    0.15; `thrust_pct` within ±1.
  - `test_a_changed_vehicle_differs`: `sim_overrides={"inertia": (0.05, 0.028, 0.045)}`
    (roll inertia doubled): `roll_rate` "differs"; `pitch_rate` "agrees".
  - `test_a_thrust_error_is_vertical`: `sim_overrides={"t_max_n": 5.25}`: `thrust_pct`
    between 4 and 6; roll and pitch still "agree".
  - `test_quiet_axes_are_not_compared`: yaw in a flight with no yaw setpoint change is "not
    compared".
  - `test_measures_side_by_side`: `rate.roll.tracking_error_rms` is listed with both values.
  - **Review Focus 4**, `test_a_cut_segment_is_reported`: `cut_short=1`: segment 1's note
    starts "cut short at 6", it is compared over 4 s, the others in full, exit 0; a simulated
    log with no Offboard span raises `CompareError` and the CLI exits 2.
  - **Review Focus 5**, `test_a_plan_of_another_log`: `CompareError` naming both hashes;
    exit 2.
  - `test_comparison_file`: the JSON has `format`, `version` and every signal; LF.
- [ ] **Step 2: Run**; fail. **Step 3: Implement.**
- [ ] **Step 4: Run** both files and `tests/engine/test_synth.py`, then the full suite.
- [ ] **Step 5: Commit** `Compare: a real log against its simulated replay`.

### Task 7: SIH floors, the round trip and the record

**Files:**
- Modify: `docs/design/2026-11-25-validation-export-multicopter-record.md`,
  `tests/engine/test_sitl_logs.py`, `src/spectra_flight/engine/compare.py` (`AGREE`, `QUIET`,
  if the runs move them), `examples/sitl-gate/README.md`, the spec (dated amendments)
- Test: `tests/engine/test_sitl_logs.py` (marker `sitllog`)

**Interfaces:**
- Consumes: every command of this plan; `stock.model.yaml` and `changed.model.yaml` of plan
  1's Task 8 (regenerated at plan 1's final review, so each flight has `fitted`; their
  `stock.model.validation.json` and `changed.model.validation.json` lie beside them);
  `spike/sitl-logs/stock-1`.

- [ ] **Step 1: Export and check the mapping on the fits.** `export stock.model.yaml --to sih`
  and `export changed.model.yaml --to sih`; record each `SIH_*` value against SIH's truth
  (stock: the airframe defaults; changed: `params/model-changed.params`). Expected within the
  model milestone's acceptance (thrust and inertia-from-effectiveness as its record's
  table); record what is outside and why.
- [ ] **Step 2: Fly six replays of `stock-1`'s plan** (`replay-plan stock-1 --to sih`), each
  into `spike/sitl-logs/<name>/`, and `compare` each with `stock-1` (2026-11-26: flown by the
  controller with `spike/sitl-logs/replay-batch.sh` while Tasks 5 and 6 were reviewed; no
  segment of any run was cut, `replay-changed` included: the record's R-32):
  - `replay-same-1`, `replay-same-2`: `PLAN` only, stock physics (the same-vehicle floor,
    twice, for its spread);
  - `replay-inertia`: `PLAN` with a new `params/inertia-changed.params` (`SIH_IXX 0.04`,
    `SIH_IYY 0.05`, `SIH_IZZ 0.06`, the rest stock): a vehicle that differs in rotation only,
    so every segment is flown in full and the rates can be compared;
  - `replay-changed`: `PLAN` with `params/model-changed.params` (thrust changed too);
  - `replay-export-stock`: `EXPORT` of the stock fit (the round trip);
  - `replay-export-changed`: `EXPORT` of the changed fit (a second "must catch", through the
    exporter).
  Record per run: segments flown and cut, every signal's `rms_diff` and `normalised`, the
  vertical line, the measures table.
- [ ] **Step 3: Set `AGREE` and `QUIET`** so that both same-vehicle runs agree on every
  compared signal and `replay-inertia` differs on the rates of the axes whose inertia
  changed (roll 0.04 against 0.025, pitch 0.05 against 0.025, yaw 0.06 against 0.03 kg·m²).
  If the floor and the changed runs overlap on a signal, record it as a limit and say which
  signals separate; do not pick a threshold between overlapping values. Note the thrust: the
  changed vehicle has 7 N against 5 N per rotor, so the replayed thrust climbs it out of the
  band; the record states how many segments were cut and that this is the expected result.
  2026-11-26 (the record's R-32, R-34): SIH's vertical drag holds the climb near 4 m/s and no
  segment was cut; yaw rate's axis is "not compared" on `stock-1` once the real flight's yaw
  feed-forward is left out, so the yaw axis is judged on the yaw angle. 2026-11-26, final
  review (the record's R-37): it is not; yaw is "not compared" too once its motion is taken
  about each kept run's mean, and the inertia run is caught by roll and pitch rate alone.
- [ ] **Step 4: Failing `sitllog` tests** with the recorded numbers as bounds.
  - `test_the_same_vehicle_is_the_floor`: both `replay-same` runs: every compared signal
    "agrees"; `thrust_pct` within the recorded band.
  - `test_a_changed_vehicle_is_caught`: `replay-inertia`: roll and pitch rate "differ" with
    every segment flown in full; `replay-changed`: its segments are cut short as recorded and
    `thrust_pct` is within the recorded band of +40.
  - `test_the_exported_fit_flies_like_the_vehicle`: `replay-export-stock`: every signal that
    agrees at the floor agrees here; its `normalised` values within the recorded margin of
    the floor's.
  - `test_the_exported_parameters_are_near_the_truth`: Step 1's values within the recorded
    bounds.
- [ ] **Step 5: Run** `pytest -m sitllog -q`, then the full suite.
- [ ] **Step 6: Extend the record** (the runs, the tables, the rulings, "Not done, and open")
  and the gate's README (the replay runs and their numbers). Amend the spec where a value
  changed.
- [ ] **Step 7: Commit** `Export: SIH floors, the round trip and the record`.

## After this plan

Plan 3 is written when Task 7's runs are in: it starts with a spike of `gz_x500` headless in
the container, and what that shows decides whether the Gazebo closed loop is in or recorded
as not done (the spec's fallback). It also holds the public-log search, the replays of the
public logs on the stock SIH vehicle, the app's "Model file…" item and the README.
