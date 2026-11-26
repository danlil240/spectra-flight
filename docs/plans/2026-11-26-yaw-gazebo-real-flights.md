# Validation and export, plan 3 of 3: yaw in the replay, Gazebo, real flights and the app

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Close the milestone. The replay carries the real flight's yaw feed-forward, so the yaw
axis is tested in closed loop; a low flight can be replayed; a model file exports to Gazebo and
is flown there; the public logs go through replay, and one real vehicle goes through fit,
validate, export, replay and compare; the app takes a model file; the README says what exists.

**Architecture:** The design's build-order steps 7 to 10, and the items plan 2's record left
open (its "Not done, and open", second list). The engine still never starts a simulator.

- `engine/replay.py`: plan format version 2 (per-sample yaw rate, the sample rate, the heights,
  the controller's notes); replayable above 1 m, not 3 m.
- `examples/sitl-gate/`: `fly.py` sends SET_ATTITUDE_TARGET itself through MAVSDK's
  `mavlink_direct`; `run_sitl.sh` gets `SIM=gz`.
- `engine/compare.py`: yaw compared whole when the replay carried the feed-forward; segments
  flown near the ground kept out of the thrust fit; a hover-thrust cross-check.
- `engine/export/gazebo.py`: an SDF model, its PX4 parameters and a README.
- `app/window_model.py`: "Model file..." beside "Vehicle file...".

**Tech Stack:** as plan 2. Gazebo is `gz-garden` in the pinned container
(`px4io/px4-dev-simulation-jammy`), PX4 v1.15.4 airframe 4001 (`gz_x500`). Tasks 4, 5, 7 and 8
fly simulated flights by hand: about 7, 2, 4 and 4 to 8 of them, 10 to 30 minutes each.

**Spec:** `docs/design/2026-11-25-validation-export-multicopter.md` (binding), sections "Export"
(Gazebo), "Replay plan", "Flying a replay", "Compare", "Proof" (Gazebo, Real flights) and "Build
order" 7 to 10. Its record, `docs/design/2026-11-25-validation-export-multicopter-record.md`,
holds the rulings R-22 to R-39 this plan builds on. Requires plan 2 merged (`main` at `75f5b39`
or later).

## Calls made in this plan

Each is Claude's call, made while writing the plan from the record's open questions. Daniel
reviews them with the plan; each task that builds one adds a dated line to the spec.

- **C-1, a flight is replayable above 1 m, and the thrust is judged above the fit's height.**
  R-26 took the fit's ground-effect rule (3 m) for the replay, which leaves four of the seven
  public logs with nothing to fly. A takeoff's thrust ramp and a touchdown end well under 1 m
  above the takeoff point, so the plan takes time above `REPLAY_MIN_HEIGHT_M = 1.0`. Each
  segment records its lowest height; `compare` keeps a segment that went under the fit's
  minimum height (`min_height`, 3 m by default) out of the thrust fit, because ground effect
  is in its thrust, and still compares its attitude and rates.
- **C-2, a log SIH cannot fly is not replayed on SIH.** The spec's Proof asks for a replay of
  every public log on the stock SIH vehicle. An 8-rotor log has no SIH allocation; it is
  replayed on Gazebo in Task 8 when Gazebo runs, and recorded as not replayed otherwise. The
  spec's sentence becomes "every public log SIH can fly".
- **C-3, plan format version 2 keeps degrees**: the yaw rate is `yaw_rate_deg_s`, beside
  `yaw_deg`. A version 1 plan still reads, as one with no yaw rate at 50 Hz.
- **C-4, the feed-forward goes out through `mavlink_direct`** (the record's option A of R-34).
  If the plugin cannot do it in the container, Task 2 stops and reports; the controller rules
  between a second MAVLink connection with pymavlink and leaving yaw as it is.
- **C-5, the thrust fit gets the real vehicle's own vertical drag**, the first candidate the
  record names for the 6 points the +40 % vehicle reads over. It is kept only if Task 4's runs
  read nearer the truth with it; otherwise it is reverted and the record says what it did.
- **C-6, hover thrust is reported beside `thrust_pct`, not judged**: a second reading of thrust
  per kg that needs no fit.
- **C-7, the search for public logs is Daniel's** (the spec marks it so). Task 8 uses what is
  in `spike/logs/candidates/` when it starts and takes the spec's fallback when that is empty.
- **C-8, not in this plan** (they stay in the record's open list): "not excited" and `QUIET`
  relative to each log's noise; one grade table per axis and regime; the bootstrap's edge on
  the delay; drag validation on SIH; `--max-s` ranking by yaw; per-segment verdicts; the
  synthetic pair at large thrust errors; a span under 2 s reading "not found". Each moves
  numbers plan 1 and 2 recorded, and none blocks a release.

## Global Constraints

- **Code rules, exit codes, files written by the engine:** as plan 2 (exit 0 written, 2 for a
  file or option that cannot be used, 3 internal error; UTF-8, LF, atomic writes, fixed key
  order, 6 significant figures). `fly.py` and `replay_lib.py` import only the standard library
  and MAVSDK.
- **Targets:** PX4 `v1.15.4`. `sih`: quadrotor, one rotor per quadrant. `gazebo`: any rotor
  count the model file allows, `gz-garden`, airframe 4001.
- **Replay:** `REPLAY_FORMAT = "spectra-flight-replay"`, `REPLAY_VERSION = 2`, `REPLAY_HZ =
  50.0`, `REPLAY_MIN_HEIGHT_M = 1.0`; `SEGMENT_S`, `MAX_S`, `MIN_SEGMENT_S`, the 60 m start, the
  15 to 150 m band, `SETTLE_S = 3.0` and `SKIP_S = 2.0` unchanged.
- **SET_ATTITUDE_TARGET:** `type_mask = 3` (body roll and pitch rate ignored; attitude, yaw rate
  and thrust used), `q` as w, x, y, z of the ZYX Euler angles, `body_yaw_rate` in rad/s,
  `thrust` 0 to 1. Offboard is entered with `MAV_CMD_DO_SET_MODE` (176), `param1 = 1`,
  `param2 = 6` (PX4's Offboard main mode), after `OFFBOARD_PRIME_S = 0.5` of setpoints.
- **Compare:** `AGREE = 0.3`, `QUIET` (1°, 0.05 rad/s), `RATE_LOWPASS_HZ = 5.0`,
  `YAW_FF_MIN_RAD_S = 0.01`, `YAW_FF_SETTLE_S = 2.0`, `VERTICAL_SKIP_S = 0.5` unchanged unless
  Task 4 or Task 7 records why one moved. `FF_CARRIED = 0.5`: the simulated log carried the
  plan's feed-forward when the RMS of their difference is at most this share of the plan's RMS.
- **Gazebo export:** `MAX_ROT_VELOCITY = 1000.0` rad/s, `ROTOR_MASS_KG = 0.016`, `GRAVITY =
  9.80665`; PX4 body axes are forward-right-down, Gazebo's forward-left-up: `(x, y)` becomes
  `(x, −y)`, and a spin of `+1` is `ccw`.
- **x500 truth** (PX4-gazebo-models at `d754381a`, derived in the spec's "What was checked
  first"; Task 5 reads the SDF in the container and corrects these): whole mass 2.064 kg,
  `T_max` 8.54858 N per rotor, `thrust_per_kg` 4.1418, whole inertia about 0.0236, 0.0236,
  0.0439 kg·m², κ 0.016 m, lag 0.0125 s up and 0.025 s down, `mcoef` about 0.120 1/s.
- **Kept runs:** every flight goes to `spike/sitl-logs/<name>/` (git-ignored), commands from the
  repository root. Plan 2's replays and plan move to `spike/sitl-logs/replay-v1/` and
  `spike/sitl-logs/plans-v1/` before Task 4 flies again; nothing there is deleted.
- **Tests:** the task's own files while working; the full suite before the commits of Tasks 1,
  3, 6 and 9. `sitllog` and `reallog` tests skip when their logs are absent.

## Review Focus

1. **A version 1 plan, and a replay flown before this plan**: both still read. `compare` on
   plan 2's kept runs gives what it gave (yaw "not compared", "22 % of the samples left out").
   (Task 1, Task 3)
2. **A plan that carries the yaw feed-forward, flown by a `fly.py` that did not send it** (an
   old script, or the message was refused): `compare` must see that the simulated log does not
   hold it and leave those samples out with the reason, not call yaw compared. (Task 3)
3. **A flight that never goes above 3 m**: it gets a plan, `compare` gives verdicts on attitude
   and rates, and the thrust line says no segment was high enough to judge it. It never prints
   a thrust error of 0. (Task 1, Task 3)
4. **A Gazebo export of a small or odd vehicle** (a 250 g quad, a hexarotor, a nominal mass):
   every link has positive mass and inertia, the whole model's mass and inertia are the model
   file's, and the SDF parses. (Task 6)
5. **An export folder or a simulator that does not match**: a Gazebo export written over an SIH
   export leaves no stale file; `run_sitl.sh` with an SIH export or plan under `SIM=gz` (or the
   other way round) exits 2 naming both. (Task 0, Task 5)

---

### Task 0: Shared helpers and the small open items

**Files:**
- Create: `src/spectra_flight/engine/filters.py`
- Modify: `src/spectra_flight/engine/formatting.py`, `engine/export/__init__.py`,
  `engine/export/sih.py`, `engine/replay.py`, `engine/compare.py`,
  `engine/analyzers/model/fit.py`, `engine/analyzers/model/samples.py`,
  `engine/analyzers/drag/samples.py`, `src/spectra_flight/cli.py`
- Test: `tests/engine/test_formatting.py`, `test_export.py`, `test_compare.py`, `tests/test_cli.py`

**Interfaces:**
- Produces:
  - `filters.lowpass`, `filters.zero_phase`: `fit._lowpass` and `fit._zero_phase` moved, bodies
    unchanged; `fit.py` imports them.
  - `replay.euler_deg`, `replay.held`, `replay.setpoints`, `drag.samples.stacked`,
    `model.samples.saturated_spans`: the same functions without the underscore.
  - `formatting.sig6(value: float) -> float` and `formatting.text6(value: float) -> str`
    (6 significant figures, never `-0`; `ValueError` for a number that is not finite). The five
    private copies call them and keep their own error type.
  - `manifest.json`: `"version": 2` and `"files"`, the sorted relative paths written.
    `write_export` removes the files a previous manifest lists that this export does not
    write, and nothing else in the folder. A version 1 manifest lists none: its
    `vehicle.params` is removed when the new export does not write one.
  - An exporter that fails to load raises `ExportError("the exporter 'NAME' could not be
    loaded: …")` (exit 2).
  - `compare`: a rate topic at 10 Hz or less, left unfiltered, adds the note "at N Hz: not
    low-passed" to that signal.

- [ ] **Step 1: Failing tests.**
  - `test_six_figures`: `text6(-0.0000001e-3)` is `"-1e-10"`, `text6(-0.0)` is `"0"`,
    `sig6(1234567.0)` is `1234570.0`, `text6(float("nan"))` raises `ValueError`.
  - `test_the_filters_did_not_change`: `compare_logs` on `replay_pair()` gives every pooled
    `normalised` equal to the value on `main` to 1e-12 (the values pinned in the test).
  - **Review Focus 5**, `test_a_reused_folder_keeps_no_stale_file`: an export that writes
    `a.txt` and `sub/b.txt`, then one into the same folder that writes `a.txt` only: `sub/b.txt`
    is gone, a file `notes.txt` the user put there stays, `manifest.json` lists `["a.txt"]`.
  - `test_an_exporter_that_cannot_load_exits_2` (CLI, an entry point whose module is missing).
  - `test_a_slow_rate_topic_is_noted`; `test_the_simulated_rate_filter_ends_at_what_was_flown`
    (R-36: a simulated rate that jumps 1 rad/s at the span's end leaves the span's last 0.1 s
    within 0.001 of the same signal without the jump);
    `test_a_segment_never_flown_with_later_ones_placed` (three segments, the second absent
    from the simulated log: it is "not found", the first and third are compared, exit 0).
- [ ] **Step 2: Run**; fail (the last may pass as built: it then pins the behaviour).
  **Step 3: Implement.** **Step 4: Run** the full suite.
- [ ] **Step 5: Commit** `Export: shared helpers, the manifest's files, the small open items`.

### Task 1: Plan format version 2 and low flights

**Files:**
- Modify: `src/spectra_flight/engine/replay.py`, `src/spectra_flight/cli.py`,
  `examples/sitl-gate/replay_lib.py`, the spec ("Replay plan": C-1, C-3)
- Test: `tests/engine/test_replay.py`, `tests/test_sitl_gate_scripts.py`, `tests/test_cli.py`

**Interfaces:**
- Produces, in `replay.py`:

```python
REPLAY_VERSION = 2
REPLAY_MIN_HEIGHT_M = 1.0

@dataclass(frozen=True)
class Segment:                       # as now, plus:
    yaw_rate_deg_s: list[float]      # the log's yaw_sp_move_rate, held; 0 where NaN or absent
    min_height_m: float | None       # its lowest height above the takeoff point; None: no height

@dataclass(frozen=True)
class Plan:                          # as now, plus:
    sample_hz: float                 # REPLAY_HZ
    fit_min_height_m: float          # min_height(ctx): under it a segment's thrust is not judged
    engine_version: str
    controller_notes: list[str]      # controller_params' notes (also comments in controller.params)
```

  `plan_replay` cuts at `REPLAY_MIN_HEIGHT_M` (the skip reason reads "below 1 m: taking off or
  landing") and adds the plan note "N of M segments go under 3 m: their thrust is not judged"
  when any does. `write_plan(plan, controller, out_dir)` takes the notes from the plan.
  `plan.json` key order: `format`, `version`, `engine_version`, `log`, `sha256`, `target`,
  `sample_hz`, `fit_min_height_m`, `segments` (each: `t0`, `t1`, `heading_deg`,
  `min_height_m`, `roll_deg`, `pitch_deg`, `yaw_deg`, `yaw_rate_deg_s`, `thrust`), `skipped`,
  `notes`, `controller_notes`. `read_plan` reads versions 1 and 2: a version 1 plan has
  `sample_hz` 50, zeros for the yaw rate, `min_height_m` and `fit_min_height_m` 3.0 (its
  segments were all above it), `engine_version` "" and no controller notes.
- Produces, in `replay_lib.py`: `PLAN_VERSIONS = (1, 2)`; `load_plan` fills the same defaults
  into a version 1 plan; `SAMPLE_KEYS = ("roll_deg", "pitch_deg", "yaw_deg", "thrust",
  "yaw_rate_deg_s")` and `setpoint` returns the five in that order; `REPLAY_HZ` is read from
  the plan (`plan["sample_hz"]`) and the module constant goes.

- [ ] **Step 1: Failing tests.**
  - `test_the_yaw_rate_is_the_logs_feed_forward`: a synthetic log with `yaw_sp_move_rate` 0.3
    rad/s from 12 to 15 s and NaN elsewhere: the segment's `yaw_rate_deg_s` is 17.1887 there and
    0 elsewhere; a log without the field gives zeros.
  - **Review Focus 3**, `test_a_low_flight_is_replayable`: a synthetic flight that hovers at
    2 m: one or more segments, each `min_height_m` between 1 and 3, `fit_min_height_m` 3.0, the
    note "go under 3 m"; the same flight at 0.8 m raises `ReplayError` ("below 1 m").
  - **Review Focus 1**, `test_a_version_1_plan_reads`: a version 1 file (the text kept in the
    test) reads with the defaults above; version 3 raises `ReplayError` naming the version.
  - `test_plan_file_round_trip`: written and read back equal, key order as listed, LF.
  - The gate's contract test, extended: `load_plan` of a written plan gives `sample_hz` 50 and
    `setpoint` the engine's five values; `load_plan` of the version 1 text gives a yaw rate of 0.
  - CLI: `replay-plan` prints the count of segments under the fit's height.
- [ ] **Step 2: Run**; fail. **Step 3: Implement.** **Step 4: Run** the full suite.
- [ ] **Step 5: Record** in the task's report `replay-plan --to sih` on the seven logs of
  `spike/logs` against the record's table (segments, seconds, exit code): `bf15f2d3`
  and `fe53b4ce` are expected to get a plan now; the three 8-rotor logs (`5bb11f24`,
  `e8a25ffb`, `34d336ff`) still exit 2.
- [ ] **Step 6: Commit** `Replay: plan version 2, the yaw rate, flights above 1 m`.

### Task 2: The yaw feed-forward in the flown replay

**Files:**
- Modify: `examples/sitl-gate/fly.py`, `examples/sitl-gate/replay_lib.py`,
  `examples/sitl-gate/README.md`, the spec ("Flying a replay": C-4)
- Test: `tests/test_sitl_gate_scripts.py`

**Interfaces:**
- Consumes: `load_plan`, `setpoint` (Task 1).
- Produces, in `replay_lib.py` (standard library only):

```python
OFFBOARD_PRIME_S = 0.5
def attitude_target(roll_deg: float, pitch_deg: float, yaw_deg: float, thrust: float,
                    yaw_rate_deg_s: float) -> dict
    # SET_ATTITUDE_TARGET's fields: time_boot_ms 0, type_mask 3, q [w, x, y, z],
    # body_roll_rate 0, body_pitch_rate 0, body_yaw_rate rad/s, thrust
def offboard_command() -> dict      # COMMAND_LONG's fields: command 176, param1 1, param2 6
```

- `fly.py`, the replay pattern only: `replay_segment` sends `attitude_target` of the held
  sample through `drone.mavlink_direct` at the plan's rate and never touches `drone.offboard`
  (its plugin re-sends its own last setpoint, without feed-forward). Entering: the first
  sample for `OFFBOARD_PRIME_S`, then `offboard_command`, then wait for `FlightMode.OFFBOARD`
  (5 s, else the flight fails); the segment's clock starts at the attitude timestamp then.
  Leaving: `drone.action.hold()`. A telemetry rate that cannot be set fails the flight (the
  pacing depends on it). Before writing, read the installed package in the container
  (`python3 -c "import mavsdk.mavlink_direct as m; help(m)"`) for the message class and the
  system and component ids it wants; that is the part this plan does not know.

- [ ] **Step 1: Failing tests** (no Docker).
  - `test_attitude_target`: yaw 90°, roll and pitch 0: `q` is (0.707107, 0, 0, 0.707107) to
    1e-6; roll 10°, pitch −5°, yaw 30° against SciPy's `Rotation.from_euler("ZYX", …)`;
    `type_mask` 3; a yaw rate of 57.2958°/s gives `body_yaw_rate` 1.0; the result is JSON.
  - `test_offboard_command`: 176, 1, 6.
  - `test_fly_py_parses`, extended: the replay functions do not name `drone.offboard`.
- [ ] **Step 2: Run**; fail. **Step 3: Implement.**
- [ ] **Step 4: One real run**, recorded in the report: move plan 2's `plans/` and `replay-*`
  to `plans-v1/` and `replay-v1/`; `spectra-flight replay-plan spike/sitl-logs/stock-1/flight.ulg
  --to sih --out spike/sitl-logs/plans/stock-1`; `PLAN=spike/sitl-logs/plans/stock-1
  examples/sitl-gate/run_sitl.sh examples/sitl-gate/params/stock.params
  spike/sitl-logs/replay-smoke`. Expected: exit 0, every segment flown within 0.05 s of its
  length, and in the simulated log `vehicle_attitude_setpoint.yaw_sp_move_rate` follows the
  plan's yaw rate inside each Offboard span (print the RMS of the difference against the
  plan's RMS; under 0.1). If the plugin cannot send the message or PX4 does not take it, stop
  and report (C-4). The gate's own flight still passes: `run_sitl.sh params/stock.params
  spike/sitl-logs/stock-check` exits 0.
- [ ] **Step 5: Document** in the gate's README. **Step 6: Commit** `Replay: the yaw
  feed-forward, sent as SET_ATTITUDE_TARGET`.

### Task 3: Compare with the feed-forward, low segments and hover thrust

**Files:**
- Modify: `src/spectra_flight/engine/compare.py`, `src/spectra_flight/cli.py`, `tests/synth.py`
  (`replay_pair`), the spec ("Compare": C-1, C-5, C-6)
- Test: `tests/engine/test_compare.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: `Plan` version 2 (Task 1); `filters` (Task 0).
- Produces:
  - `COMPARISON_VERSION = 2`; `comparison.json` gains `engine_version`, `plan_notes` (the
    plan's notes and controller notes), `yaw_feed_forward.replayed` (bool) and, in `vertical`,
    `hover_thrust_pct` and `left_out` (`[{"index", "reason"}]`).
  - `feed_forward_replayed(plan: Plan, sim: AnalysisContext, placed: list[Placed]) -> bool`:
    True when the plan's yaw rate exceeds `YAW_FF_MIN_RAD_S` somewhere in the placed segments
    and the simulated log's `attitude_setpoint.yaw_sp_move_rate`, read at the plan's sample
    times, differs from it by at most `FF_CARRIED` of the plan's RMS. Then no sample is left
    out of yaw and yaw rate. Otherwise R-34's rule holds as built, and when the plan carried a
    yaw rate the note adds "the simulated log does not hold the plan's yaw feed-forward".
  - The thrust fit takes only segments with `min_height_m` at or above `fit_min_height_m` (or
    with no height); the others are in `left_out` with "under 3 m: ground effect in its
    thrust". With none left `thrust_pct` and `drag_1_s` are null and the printed line reads
    "thrust: not judged, no segment stayed above 3 m".
  - `hover_thrust_pct = 100 · (h_real / h_sim − 1)`, each `h` the median of `hover_thrust`
    over the samples where `hover_thrust.valid` is 1 and the vehicle is in the air; null when
    either log lacks it. Positive: the simulated vehicle needs less thrust to hover. Printed
    beside the thrust line as "hover thrust +N %"; no verdict.
  - C-5: `_VerticalSpan` gains the real vertical speed `v`, and the forcing is `a_T = g −
    v̇_z,real − μ·v_z,real` inside the search over μ (ε stays linear at each μ).

- [ ] **Step 1: Failing tests.**
  - `test_a_replayed_feed_forward_is_compared`: `replay_pair` with a 0.3 rad/s turn over 3 s
    whose simulated side carries it: nothing left out, yaw and yaw rate "agree",
    `replayed` true.
  - **Review Focus 2**, `test_a_feed_forward_not_flown_is_left_out`: the same plan, the
    simulated log's `yaw_sp_move_rate` all NaN: 38 % of the samples left out as before, the
    note names the missing feed-forward, `replayed` false.
  - **Review Focus 1**, `test_a_version_1_plan_compares_as_before`: the existing
    `test_the_yaw_feed_forward_is_left_out`'s numbers, with a version 1 plan.
  - **Review Focus 3**, `test_low_segments_are_not_in_the_thrust_fit`: two segments, one with
    `min_height_m` 2.0 holding a +20 % thrust error and one at 30 m holding +5 %: `thrust_pct`
    within 4 to 6, `left_out` names the first; both low: `thrust_pct` null, the printed line
    as above, exit 0.
  - `test_hover_thrust_reads_the_ratio`: hover thrusts 0.50 and 0.45: +11.1 %; one log
    without the topic: null.
  - `test_the_thrust_fit_holds_the_real_vehicles_drag`: the constructed case of
    `test_the_thrust_fit_reads_the_speed_difference_itself` with the real vehicle swinging
    ±1.5 m/s: ε 0.4 read within 0.015 (it reads 0.355 without the term).
- [ ] **Step 2: Run**; fail. **Step 3: Implement.** **Step 4: Run** the full suite; the
  `sitllog` replay tests of plan 2 are expected to fail until Task 4 (their runs moved).
- [ ] **Step 5: Commit** `Compare: yaw with its feed-forward, low segments, hover thrust`.

### Task 4: The SIH replays again, with yaw

**Files:**
- Modify: `tests/engine/test_sitl_logs.py`, `spike/sitl-logs/replay-batch.sh` (not in git),
  the record, the spec, `examples/sitl-gate/README.md`, `engine/compare.py` (only if a
  threshold or C-5 moves)

**Interfaces:**
- Consumes: Tasks 1 to 3; `stock.model.yaml`, `changed.model.yaml`, `params/*.params`.

- [ ] **Step 1: Fly the seven replays of `stock-1`'s new plan** with `replay-batch.sh`:
  `replay-smoke` (Task 2's), `replay-same-1`, `replay-same-2`, `replay-inertia`,
  `replay-changed`, `replay-export-stock`, `replay-export-changed`; `compare` each.
- [ ] **Step 2: Record**, in the record's new part "Yaw, Gazebo and real flights": per run the
  table plan 2 kept (every signal's `rms_diff`, `normalised`, verdict; segments flown and cut;
  `thrust_pct`, `drag_1_s`, `hover_thrust_pct`), beside plan 2's values for roll, pitch and
  their rates. Say what moved and why (the plan starts at 1 m; the feed-forward).
- [ ] **Step 3: Read yaw.** The same vehicle must agree on yaw and yaw rate, and
  `replay-inertia` (yaw inertia 0.06 against 0.03) is expected to differ on yaw rate. If the
  floor and the inertia run overlap on a yaw signal, record it as a limit; do not move `AGREE`
  between overlapping values.
- [ ] **Step 4: Rule on C-5.** With the real vehicle's drag in the forcing, `replay-changed`
  (+40 % true) and `replay-export-changed` (+39.1 %): nearer than +46.2 and +41.4 %, and the
  same vehicle still within +1 %? Keep it then. Otherwise revert the forcing and its test and
  record both readings. Record `hover_thrust_pct` beside each either way.
- [ ] **Step 5: Update the `sitllog` tests** to the new runs with the recorded bounds (the
  rule of plan 2's tests: a tenth over the largest measured), yaw and yaw rate with verdicts
  now, and add **Review Focus 1**, `test_a_replay_flown_before_still_compares`:
  `replay-v1/replay-same-1` with `plans-v1/stock-1` gives yaw "not compared" and "22 % of the
  samples left out".
- [ ] **Step 6: Run** `pytest -m sitllog -q`, then the full suite.
- [ ] **Step 7: Commit** `Export record: the SIH replays with yaw`.

### Task 5: Gazebo in the gate, and the x500 truth run

**Files:**
- Modify: `examples/sitl-gate/run_sitl.sh`, `replay_lib.py`, `README.md`, the record
- Create: `examples/sitl-gate/params/gz-truth.params` (`SIM_GZ_EC_MIN1` to `4` at 0),
  `examples/sitl-gate/vehicles/gz-x500.yaml` (the SDF's whole mass, rotor positions and κ, in
  the form of `sih-stock.yaml`)
- Test: `tests/test_sitl_gate_scripts.py`

**Interfaces:**
- Produces:
  - `run_sitl.sh`: `SIM=sih` (default) or `gz`. `gz` starts `gz_x500` headless; with `EXPORT`
    of a Gazebo export it starts `gz_<name>` with the export's `model/` where PX4 v1.15.4
    looks for models (read `ROMFS/px4fmu_common/init.d-posix/px4-rc.simulator` in the build
    volume first: whether the resource path is enough or the folder must be copied beside
    PX4's own models decides this). An export or a plan whose target is not `SIM`'s exits 2
    naming both (**Review Focus 5**).
  - `replay_lib.py export-target DIR` prints `manifest.json`'s `target`, and `export-model
    DIR` the single folder name under `model/` (exit 2 when there is not exactly one).

- [ ] **Step 1: Spike, before any code.** In the container: `HEADLESS=1 make px4_sitl
  gz_x500`, then the gate's flight by hand. Record: does it run without a display, how long a
  10 minute flight takes, what had to be set. **If it does not run headless, stop**: record
  it, do Task 6 with its mapping tests only, skip Task 7 and the Gazebo steps of Task 8 (the
  spec's fallback), and say so in the record's "Not done, and open".
- [ ] **Step 2: Failing tests**: `test_replay_lib_reads_an_exports_target`;
  `test_run_sitl_refuses_the_wrong_simulator` (an SIH plan under `SIM=gz` and a Gazebo export
  under `SIM=sih`, with `docker` replaced by a stub that fails: exit 2 before it is called; skipped where
  `sh` is not on the PATH); `test_run_sitl_syntax`.
- [ ] **Step 3: Implement.** **Step 4: Run** the test file; then `SIM=gz run_sitl.sh
  params/stock.params spike/sitl-logs/gz-stock-1` (the gate's flight on the x500; the gate's
  checks were set on SIH, so record which pass and do not change them).
- [ ] **Step 5: The truth run.** `SIM=gz FLY_ARGS="--pattern model"
  VEHICLE=vehicles/gz-x500.yaml run_sitl.sh params/gz-truth.params spike/sitl-logs/gz-model`;
  `spectra-flight model … --holdout-every 5 --vehicle …` to `spike/sitl-logs/gz.model.yaml`;
  `validate` on its hold-out and on `gz-stock-1`. Record the fit against the SDF's values
  (read from the container's `x500_base/model.sdf`: masses, inertias, the rotor links' own):
  thrust per kg, effectiveness on three axes, lag (one value against 0.0125 up and 0.025
  down), `a` against 1, `mcoef` against the rotor drag's. If the ±15 % thrust steps do not
  determine `a`, add `--step` to the model pattern and fly it wider for this run. The
  acceptance for Gazebo is set from what this shows, and recorded.
- [ ] **Step 6: Commit** `Gate: Gazebo (SIM=gz) and the x500 truth run`.

### Task 6: The Gazebo exporter

**Files:**
- Create: `src/spectra_flight/engine/export/gazebo.py`,
  `src/spectra_flight/engine/export/gazebo_template.sdf` (the x500's sensors, copied)
- Modify: `engine/export/__init__.py` (`_BUILTIN`), `pyproject.toml` (the entry point), the
  spec ("Gazebo": the rotor mass rule, `KM`)
- Test: `tests/engine/test_export_gazebo.py`, `tests/engine/test_replay.py`

**Interfaces:**
- Consumes: `physical`, `flown_factor`, `sim_thr_mdl_fac`, `Export`, `ExportOptions`.
- Produces:

```python
TARGET_VERSION = "PX4 v1.15.4 Gazebo (gz-garden)"
def flu(x: float, y: float) -> tuple[float, float]            # (x, -y)
def rotor_mass_kg(p: Physical) -> float
    # min(ROTOR_MASS_KG, 0.01 m, 0.2 I_xx / Σy², 0.2 I_yy / Σx², 0.2 I_zz / Σ(x² + y²))
def export(model: ModelFile, options: ExportOptions) -> Export
```

  Files, with `<name>` from `options.name`, else the model's vehicle name, as lower-case
  letters, digits and `_`: `model/<name>/model.sdf`, `model/<name>/model.config`,
  `vehicle.params`, `README.md`.
  - **SDF:** a base link of mass `m − N·r` (`r = rotor_mass_kg`) and diagonal inertia `I −
    r·Σ` (the rotors as points at their arms, in the base's plane), a box for its collision
    and visual; per rotor a link of mass `r` at `flu(x, y)`, a revolute joint about z and a
    `MulticopterMotorModel` plugin: `turningDirection` `ccw` for spin +1, `maxRotVelocity`
    1000, `motorConstant = T_max / 1000²`, `momentConstant = κ`, `timeConstantUp` and `Down`
    the lag, `rotorDragCoefficient = m·mcoef / (N·ω_h)` with `ω_h = sqrt(m·g / (N ·
    motorConstant))` (0 when `mcoef` is not determined), `rollingMomentCoefficient` 0,
    `motorNumber` the model's rotor index. Sensors from the template.
  - **`vehicle.params`:** `CA_ROTOR_COUNT`; per rotor `CA_ROTORn_PX`, `_PY`, `_KM = spin · κ`;
    `SIM_GZ_EC_FUNCn = 100 + n`, `SIM_GZ_EC_MINn 0`, `SIM_GZ_EC_MAXn 1000` (n from 1);
    `THR_MDL_FAC` from `sim_thr_mdl_fac(p.a, flown_factor(p, options.thr_mdl_fac), lambda u:
    u**2)`.
  - **`assumed`:** `maxRotVelocity`, the rotor mass, a nominal mass or κ (from `physical`).
    **`dropped`:** rotational damping (with the model's values), `bcoef_*`, `mu_z`, separate
    spin-up and spin-down times, the delay as a delay, the voltage effect, the thrust curve
    beyond `THR_MDL_FAC` (its largest difference).

- [ ] **Step 1: Failing tests.**
  - `test_x500_truth_exports_the_x500`: a model with `thrust_per_kg` 4.14176, `mass` 2.064,
    `torque_to_thrust` 0.016, `eff_x` and `eff_y` `8.54858 / 0.0236077`, `eff_z` `8.54858 ·
    0.016 / 0.0438753`, `lag_total` 0.02, `mcoef` 0.12024, `a` 1, one fitted flight with `thr_mdl_fac` 0 (the
    truth run flies PX4's default), rotors (0.174, 0.174, +1),
    (−0.174, −0.174, +1), (0.174, −0.174, −1), (−0.174, 0.174, −1): `motorConstant`
    8.54858e-06, `momentConstant` 0.016, base mass 2.0, base inertia (0.02167, 0.02167, 0.04),
    `rotorDragCoefficient` 8.064e-05, each to 1e-3 relative; `THR_MDL_FAC` 0.
  - `test_the_frame_is_converted_once`: the four rotor links sit at (0.174, −0.174) `ccw`,
    (−0.174, 0.174) `ccw`, (0.174, 0.174) `cw`, (−0.174, −0.174) `cw`, the x500's own layout,
    in the model's rotor order.
  - **Review Focus 4**, `test_small_and_odd_vehicles`: a 0.25 kg quad with 0.06 m arms, a
    hexarotor and a model without mass: the SDF parses (`xml.etree`), every `<mass>` and
    inertia is positive, the links' masses sum to `m`, and base plus rotors gives the model's
    inertia to 1e-9.
  - `test_a_linear_vehicle_gets_a_curve_near_1`: `a` 0, flown 0: `THR_MDL_FAC` above 0.99
    (PX4's curve at 1 undoes the rotor's square exactly); `a` 0.3, flown 0: between 0 and 1,
    with the largest difference stated under `dropped` when it is over 0.005.
  - `test_what_gazebo_cannot_hold_is_said`; `test_the_files_are_named_for_the_vehicle`
    (a name with spaces and capitals; the manifest lists the four files).
  - In `test_replay.py`: `replay-plan --to gazebo` of an 8-rotor synthetic log writes
    `CA_ROTOR0` to `7` with the log's `KM`, in the log's order.
- [ ] **Step 2: Run**; fail. **Step 3: Implement.** **Step 4: Run** the full suite.
- [ ] **Step 5: Commit** `Export: a Gazebo model from a model file`.

### Task 7: Gazebo, closed loop

Skipped when Task 5's spike failed; the record says so.

**Files:**
- Modify: the record, the spec, `tests/engine/test_sitl_logs.py`, the gate's README

- [ ] **Step 1: Export and look.** `export spike/sitl-logs/gz.model.yaml --to gazebo`; record
  each SDF value against the x500's (Task 5's truth), as plan 2's Step 1 did for SIH.
- [ ] **Step 2: Fly four flights:** `gz-replay-same` (`SIM=gz`, `PLAN` of `gz-stock-1` made
  with `--to gazebo`: the same-vehicle floor on Gazebo); `gz-replay-export` (the same plan
  with `EXPORT`: the round trip); `gz-export-model` (`EXPORT`, the model pattern: fit it and
  put its coefficients beside `gz.model.yaml`'s); and `gz-replay-sih-plan` only if time
  allows: nothing depends on it.
- [ ] **Step 3: Record** the comparisons as Task 4's tables, and three answers: does `AGREE`
  0.3 hold on Gazebo's floor (its gyro noise and its lag differ from SIH's); does the export
  land on that floor; what the missing vertical drag does to `thrust_pct` (the spec's risk).
  Where the floor is over 0.3 on a signal, record it as the limit the spec's "Thresholds from
  one simulator" names; change no threshold on one Gazebo flight.
- [ ] **Step 4: `sitllog` tests** with the recorded bounds: `test_gazebo_same_vehicle`,
  `test_gazebo_export_flies_like_the_x500`, `test_gazebo_fit_is_near_the_sdf`.
- [ ] **Step 5: Commit** `Export record: Gazebo, the truth run and the round trip`.

### Task 8: Real flights

**Files:**
- Modify: the record, the spec (C-2), `tests/engine/test_replay.py` (marker `reallog`)

- [ ] **Step 1: The replay itself, on every public log SIH can fly.** `replay-plan --to sih`
  on the seven logs; fly each plan on the stock SIH vehicle (`PLAN` only) into
  `spike/sitl-logs/public-<id>/`; `compare`. Record per log: segments placed, flown and cut,
  the alignment, the yaw samples left out or not. This says nothing about those vehicles'
  models, and the record says so. If a log's own gains do not fly on the SIH vehicle (the
  flight fails or every segment is cut), record that as found, and fly the plan once more
  from a copy of its folder whose `controller.params` holds comments only.
- [ ] **Step 2: The candidates (Daniel's search, C-7).** For each log in
  `spike/logs/candidates/`: `spectra-flight model LOG` and one row in the record (vehicle,
  length, rates of `actuator_motors` and the angular velocity, the grade of thrust and each
  axis, why not when it fails). With none there, record that the search was not made.
- [ ] **Step 3: With a log at grade B or better on thrust and all three axes:** `model
  --holdout-every 4`, `validate`, `export --to sih` (nominal mass), `replay-plan`, fly,
  `compare`. Record the whole chain with its manifest's assumed and dropped lists, and whether
  the log flew with `MC_BAT_SCALE_EN` on (the replay writes it 0; what the replayed thrust
  means then is the record's open question).
- [ ] **Step 4: Without one:** the octorotor `34d336ff` (grade C): `model --holdout-every 4`,
  `validate`; and if Task 7 ran: `export --to gazebo`, `replay-plan --to gazebo`, fly with
  `SIM=gz EXPORT=… PLAN=…`, `compare`. The record states that the real-flight case rests on a
  grade C model of one vehicle.
- [ ] **Step 5: `reallog` test** `test_the_public_logs_plans`: per log the recorded exit code
  and segment count of `replay-plan --to sih` (and `--to gazebo` for the 8-rotor ones).
- [ ] **Step 6: Commit** `Export record: the public logs replayed, the real-flight case`.

### Task 9: The app's "Model file..." item

**Files:**
- Create: `src/spectra_flight/app/window_model.py`
- Modify: `src/spectra_flight/app/main_window.py`, `src/spectra_flight/app/worker.py`
- Test: `tests/app/test_main_window_model.py`, `tests/app/test_worker.py`

**Interfaces:**
- Produces:
  - `worker.cli_command(..., model: Path | None = None)` adds `--model PATH`;
    `cache_dir_for(..., model=None)` adds `-d<digest>` (`_file_digest(model, "model")`);
    `AnalysisWorker(..., model=None)`.
  - `window_model.ModelMixin`, in the shape of `VehicleMixin`: `_init_model()` (QSettings key
    `model_file`), `_build_model_menu(file_menu)` adding "Mo&del file..." and "No mode&l
    file" after the vehicle items, `model_file` (property), `set_model_file(path | None)`
    (stores it, enables "No model file", analyses the open log again), `_choose_model()` (a
    file dialog for `*.yaml *.yml`).
  - A model file the CLI refuses (exit 2: unreadable, or of another vehicle type) shows the
    CLI's message through the window's existing failure path; the choice stays, so "No model
    file" is one click away.

- [ ] **Step 1: Failing tests.**
  - `test_cli_command_with_a_model`; `test_the_cache_follows_the_model_file` (another file, and
    the same path with other content, each give another folder; no model gives today's).
  - `test_choosing_a_model_analyses_again`: `set_model_file` on a window with an open log
    starts a worker whose command holds `--model`; with no log open it only stores the path.
  - `test_the_model_file_is_remembered` (a second window reads it from QSettings);
    `test_no_model_file_clears_it`.
  - `test_a_refused_model_file_is_said`: the worker's command exits 2 with a message: the
    status shows it, `model_file` is still set, "No model file" is enabled.
  - `test_validation_findings_show_with_the_others`: results holding a `validation` job show
    its findings in the findings panel under that job (no new panel code is expected; the
    test pins it).
- [ ] **Step 2: Run**; fail. **Step 3: Implement.** **Step 4: Run** the full suite.
- [ ] **Step 5: Commit** `App: Model file... scores the open log against a model`.

### Task 10: README, the record and the design

**Files:**
- Modify: `README.md`, `docs/design/2026-11-25-validation-export-multicopter-record.md`,
  `docs/design/2026-11-25-validation-export-multicopter.md`, `docs/design/design.md`,
  `examples/sitl-gate/README.md`

- [ ] **Step 1: README.** "What works today" gains export, replay and compare and the app's
  model file; a section "Export, replay and compare (multicopter)" after "Validation": the
  three commands with one real output each (the SIH export of the stock fit with its
  manifest's assumed and dropped lists; `replay-plan` of `stock-1`; one `compare` table), what
  a nominal mass means, what each target drops, and the numbers the record gives for how far
  the closed loop was proven (SIH; Gazebo or "not run"; real flights as Task 8 found). "What
  does not work yet" loses export and compare and names what is still open from the record.
- [ ] **Step 2: The record.** Close "Yaw, Gazebo and real flights": what was built, the
  rulings (numbered on from R-40, C-1 to C-8 among them with what the runs showed), the tests,
  and "Not done, and open" rewritten: items this plan closed are removed, the rest stay with
  what was learned.
- [ ] **Step 3: The designs.** The spec: a dated line where a call or a run changed it (C-1 to
  C-6, the Gazebo acceptance). `design.md`, "Open questions": "Which export targets come
  first" is closed: SIH and Gazebo are built, Sphera and MATLAB/Simulink follow.
- [ ] **Step 4: Run** the full suite. **Step 5: Commit** `Export: README, the record closed,
  the design's export order`.

## After this plan

The milestone is done when Task 10 is committed; the design's next step is the first
multicopter release (pip install, documentation, a demo, a forum post). What this plan leaves
open on purpose is listed in C-8, and whatever Task 5's spike or Task 8's search could not do
is in the record's "Not done, and open".
