# Check selection and the SITL gate: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `when` and `min_duration_s` on checks (the hybrid reach), and a PX4 SIH run that
passes on stock parameters and fails on two deliberate bad changes.

**Architecture:** A new module `engine/check_selection.py` parses `when` and turns it into
time spans. `run_analyzers` evaluates checks without `when` exactly as today, then, per
distinct selection, reruns the analyzers whose measures the selected checks name, with
`AnalysisContext.selection` set; `_common.air` returns the selection. Each selected check gets
a finding of its own. The SITL example lives in `examples/sitl-gate/`.

**Tech Stack:** Python 3.10+, NumPy, PyYAML, pyulog; for the example only: Docker, PX4 SIH,
MAVSDK-Python.

**Spec:** `docs/design/2026-11-21-check-selection.md` (binding). It builds on the merged
`docs/design/2026-11-21-check-files.md` and `docs/design/2026-11-21-commands-job.md`, which
describe `engine/checks.py` and `engine/analyzers/commands/`.

## Global Constraints

- The engine never imports the app; canonical names go through `engine/topic_map.py`; ruff
  clean; no new package dependencies (MAVSDK only in `examples/sitl-gate/requirements.txt`);
  tools run through `.venv/Scripts/python.exe`; commit only the files a task names, never
  `git add -A`; `SCHEMA_VERSION` stays 1.
- A check file without `when` gives **identical** results to today: every existing test,
  `tests/engine/data/levels_public_logs.json` and `levels_synth.json` stay unchanged.
- Exit codes unchanged: 0, 1 (a finding at `fail`), 2 (usage, input or check-file error),
  3 (internal).
- Selection kinds on `MeasureInfo.selection`: `"flight"`, `"mode"`, `"sample"`, `"event"`.
  Declarations: `summary.*` flight; every tuning measure mode; `commands.position.*`,
  `commands.altitude_*`, `commands.velocity.*` sample; `commands.mode_mismatch_s`,
  `commands.mode_mismatch_count`, `commands.offboard.*`, `commands.limits.*` mode;
  `commands.sent_count`, `commands.rejected_count`, `commands.unanswered_count`,
  `commands.other_rejected_count`, `commands.ack_delay_max_s` event.
- `when` names: span `mode`, `in_air`; sample `speed_setpoint`, `speed`, `height_m`,
  `climb_setpoint`. Operators `== != < <= > >= in`; clauses joined by `and` only.
- Mode aliases: `POSITION`→`POSCTL`, `ALTITUDE`→`ALTCTL`, `STABILIZED`→`STAB`,
  `MISSION`→`AUTO_MISSION`, `HOLD` and `LOITER`→`AUTO_LOITER`, `RTL`→`AUTO_RTL`,
  `LAND`→`AUTO_LAND`, `TAKEOFF`→`AUTO_TAKEOFF`; every `topic_map.NAV_STATES` name as is.
- A selected check's finding id is `check.<slug of the check's name>` (the existing `_slug`);
  a whole-flight finding is never changed by a selected check.
- The full suite takes about 5 minutes: `.venv/Scripts/python.exe -m pytest -q`; public logs
  in `spike/logs/`.

## Review Focus

1. **A mode flown only briefly** (3 s of POSCTL): window-based measures come back missing; the
   check is "not measured" with the analyzer's own reason, nothing raises. Pinned in Task 2
   (`test_short_selection_is_not_measured_with_the_reason`).
2. **Two checks on one measure, one with `when` and one without**: the whole-flight finding
   keeps its own value and level; the selected one is a separate finding. Pinned in Task 2
   (`test_selected_check_leaves_the_whole_flight_finding_alone`).
3. **A `when` that matches nothing** (`mode == OFFBOARD` on a flight without it): not
   measured, never pass; `required: true` takes the check's level and exit 1. Pinned in
   Task 2 (`test_unmatched_selection`).
4. **A typo in a mode name or a sample clause on a tuning measure**: exit 2 naming the check
   and the clause. Pinned in Task 1 (`test_rejects`).
5. **A sample condition on a signal with NaN** (the velocity setpoint is NaN on an axis PX4
   does not control): NaN samples are not selected and do not raise. Pinned in Task 3
   (`test_nan_setpoint_is_not_selected`).

## Shared facts

- `engine/checks.py`: `Check(name, measure, max, min, level, required)`, `CheckSet(checks,
  source, vehicle)`, `parse_checks(text, source, known)`, `load_checks(path)`,
  `default_checks()`, `apply_checks(checks, findings, measures) -> dict` (the results file's
  `checks` block `{"file", "vehicle", "results": [rows]}`, rows `{"name", "measure", "value",
  "outcome", "finding"}`), `_NOT_YET = {"when", "min_duration_s"}` (rejected today),
  `NOT_MEASURED = "not measured"`, `OUTCOMES`.
- `engine/analyzers/base.py`: `MeasureInfo(name, unit, description)`, `Analyzer(..., measures)`,
  `run_analyzers(ctx, analyzers, checks=None)` applies the checks at its end.
  `engine/analyzers/__init__.py`: `catalogue(analyzers) -> {name: (MeasureInfo, job)}`.
- `Finding.measures: dict[str, float]` (measure → display factor) and `Finding.check`.
- Analyzers that pick their own spans: `commands/acks.py` (whole log), `commands/offboard.py`
  (`ctx.segments.in_mode("OFFBOARD")`). The rest use `_common.air(ctx)`.
- `tests/synth.quad_hover_log`: arm 5 s, takeoff 8 s, POSCTL, AUTO_MISSION from 60 s, land
  110 s, disarm 112 s. `rate_osc_hz`/`rate_osc_amp`: a roll oscillation 30 to 40 s (POSCTL).
  `commands=True`: OFFBOARD 80 to 100 s, external commands arm at 4.5 s, takeoff at 7.0 s,
  mission start at 59.8 s, each acked 10 ms later; the `MPC_*` limits in the parameters.
  `velocity_loop=True`: velocity setpoint steps (see `_velocity_profile`).

## File structure

```
src/spectra_flight/engine/
  check_selection.py           Tasks 1, 2, 3   Clause, parse_when, MODE_ALIASES, selection_spans
  checks.py                    Tasks 1, 2      when/min_duration_s in Check; selected evaluation
  analyzers/base.py            Tasks 1, 2      MeasureInfo.selection; AnalysisContext.selection; rerun
  analyzers/_common.py         Task 2          air() honours the selection; in_selection()
  analyzers/summary, tuning, commands/*.py   Task 1   selection kinds declared
  analyzers/commands/acks.py, offboard.py    Task 2   intersect with the selection
src/spectra_flight/cli.py      Task 2          the report shows the selection and selected seconds
README.md                      Task 2          "Check files": when, min_duration_s
tests/
  synth.py                     Task 3          hold_offset_m
  engine/test_check_selection.py   Tasks 1, 2, 3
examples/sitl-gate/            Task 4
tests/engine/test_sitl_logs.py Task 4
```

---

### Task 1: `when` in check files, and the selection kind of every measure

**Files:**
- Create: `src/spectra_flight/engine/check_selection.py`
- Modify: `src/spectra_flight/engine/checks.py`, `src/spectra_flight/engine/analyzers/base.py`, every analyzer module that declares `MeasureInfo`
- Test: `tests/engine/test_check_selection.py`

**Interfaces:**
- Produces:
  - `MeasureInfo.selection: str = "mode"` (new last field) and `SELECTIONS = ("flight", "mode", "sample", "event")` in `base.py`; the declarations in Global Constraints.
  - `@dataclass(frozen=True) class Clause: name: str; op: str; value: float | bool | str | tuple[str, ...]` (mode values are `NAV_STATES` names after aliasing).
  - `parse_when(text: str) -> tuple[Clause, ...]` — raises `ValueError` naming the bad token.
  - `MODE_ALIASES: dict[str, str]`, `SPAN_NAMES`, `SAMPLE_NAMES` (frozensets).
  - `Check` gains `when: tuple[Clause, ...] = ()`, `when_text: str = ""`, `min_duration_s: float = 0.0`. `_NOT_YET` goes. `_CHECK_KEYS` gains both keys.
  - Validation in `_parse_check`: `when` must be text and parse; any clause on a `flight` measure, a sample clause on a non-`sample` measure, or `in_air == false` on a non-`event` measure is a `CheckFileError` naming the check and the clause; `min_duration_s` a number ≥ 0, allowed only with `when`.

- [ ] **Step 1: Write the failing tests**

```python
def test_parse_when():
    assert parse_when("mode == POSITION and speed_setpoint < 0.2") == (
        Clause("mode", "==", "POSCTL"), Clause("speed_setpoint", "<", 0.2))
    assert parse_when("mode in [MISSION, HOLD]") == (
        Clause("mode", "in", ("AUTO_MISSION", "AUTO_LOITER")),)
    assert parse_when("in_air == false") == (Clause("in_air", "==", False),)

def test_every_measure_declares_a_valid_selection():
    kinds = {name: info.selection for name, (info, _job) in catalogue().items()}
    assert set(kinds.values()) <= set(SELECTIONS)
    assert kinds["summary.flight_time_s"] == "flight"
    assert kinds["rate.roll.overshoot"] == "mode"
    assert kinds["commands.position.horizontal_error_rms_m"] == "sample"
    assert kinds["commands.sent_count"] == "event"

def test_check_with_when_parses(): ...   # a check with when + min_duration_s 20 -> Check.when, when_text, min_duration_s
@pytest.mark.parametrize("item, words", [
    ({"when": "mode == POSITON"}, ["POSITON"]),                             # typo
    ({"when": "mode == POSCTL or mode == STAB"}, ["or"]),
    ({"when": "speed < 1"}, ["speed", "rate.roll.overshoot"]),             # sample clause on a mode measure
    ({"when": "in_air == false"}, ["in_air", "rate.roll.overshoot"]),      # ground on a mode measure
    ({"measure": "summary.flight_time_s", "when": "mode == POSCTL"}, ["summary.flight_time_s"]),
    ({"min_duration_s": 5}, ["min_duration_s", "when"]),                   # without when
    ({"when": "mode == POSCTL", "min_duration_s": -1}, ["min_duration_s"]),
    ({"when": 3}, ["when"]),
])
def test_rejects(item, words): ...   # base {"name": "x", "measure": "rate.roll.overshoot", "max": 1} updated by item; CheckFileError message contains every word
```

- [ ] **Step 2: Run them and see them fail.**
- [ ] **Step 3: Implement** `check_selection.py` (the parser only), the `MeasureInfo` field and every declaration, and the validation in `checks.py`. A `when` check is parsed and kept, but not yet evaluated: until Task 2, `apply_checks` treats a check with `when` as not measured with the reason "selection evaluated in Task 2" — Task 2 removes that line.
- [ ] **Step 4: Run the full suite** — pass; nothing else changes.
- [ ] **Step 5: Commit** — "Checks: the when clause and min_duration_s in check files".

### Task 2: Evaluate selected checks by rerunning analyzers on the selected spans

**Files:**
- Modify: `src/spectra_flight/engine/check_selection.py`, `checks.py`, `analyzers/base.py`, `analyzers/_common.py`, `analyzers/commands/acks.py`, `analyzers/commands/offboard.py`, `src/spectra_flight/cli.py`, `README.md`
- Test: `tests/engine/test_check_selection.py`, `tests/test_cli.py`

**Interfaces:**
- `AnalysisContext.selection: list[tuple[float, float]] | None = None` (last field).
- `_common.air(ctx)` returns `ctx.selection` when it is not None; `_common.in_selection(ctx, t) -> np.ndarray` (all True when None). `acks.py` keeps only commands and acks whose time passes `in_selection`; `offboard.py` intersects its OFFBOARD spans with the selection.
- `selection_spans(clauses: tuple[Clause, ...], ctx: AnalysisContext, kind: str) -> list[tuple[float, float]]` — span clauses in this task (sample clauses raise `NotImplementedError` until Task 3). For `mode` and `sample` kinds: mode spans from `ctx.segments.modes` intersected with the in-air spans. For `event`: mode spans from `status.nav_state` over the whole log; `in_air == true` intersects with the air, `in_air == false` subtracts it. Clauses intersect. Spans shorter than one `nav_state` sample period are dropped.
- In `run_analyzers`, after `apply_checks` on the whole-flight checks: group the checks with `when` by `(when, selection kind)`; per group compute the spans; if any time is selected, `run_analyzers(replace(ctx, selection=spans), needed, checks=CheckSet(()))` where `needed` are the analyzers that declare the group's measures; keep only its `measures`. Each selected check becomes a finding `check.<slug(name)>`: job from the catalogue; `value` the selected measure (times the carrier finding's display factor, as `apply_checks` does); `limit`/`limit_kind` from `Check.bound`; `level` from the outcome (`info` when not measured); `detail` `"<description> over <when_text>: <selected_s:.0f> s selected."`, or `"Not measured over <when_text>: <reason>."`; `window` the hull of the spans; `signals` and `plot` from the whole-flight finding that carries the measure; `check` the check's name; `measures={measure: factor}`. Not measured when no time is selected ("the flight never matched"), when the selected time is below `min_duration_s` ("<s:.1f> s selected, <min> s needed"), or when the rerun gave no value (the rerun's not-applicable reason for that analyzer, else "the flight gave no value"). The row in `checks.results` gains `"when"` and `"selected_s"` (None for whole-flight checks; whole-flight rows are otherwise unchanged).
- CLI report: a selected check's line shows `over <when_text> (<selected_s> s)`.
- README "Check files": the `when` table, `min_duration_s`, the selection kinds and how `spectra-flight measures` shows them (add a `selection` column to its output).

- [ ] **Step 1: Write the failing tests**

```python
def test_mode_selection_finds_the_oscillation_where_it_is():
    log = quad_hover_log(rate_osc_hz=12.0)               # burst 30-40 s, inside POSCTL (8-60 s)
    results = _run(log, [
        {"name": "Osc pos", "measure": "oscillation.roll.peak_rms", "max": 1e9, "when": "mode == POSCTL"},
        {"name": "Osc mis", "measure": "oscillation.roll.peak_rms", "max": 1e9, "when": "mode == MISSION"},
    ])
    pos, mis = _finding(results, "check.osc_pos"), _finding(results, "check.osc_mis")
    assert pos.value > 3 * (mis.value or 0.0)
    assert abs(_row(results, "Osc pos")["selected_s"] - 52.0) < 0.5

def test_selected_check_leaves_the_whole_flight_finding_alone(): ...  # same measure checked with and without when: tuning.oscillation.roll keeps the whole-flight value and the level the unselected check gives; the selected finding is separate
def test_unmatched_selection(): ...           # when mode == OFFBOARD (no commands knob): info, "never matched"; required -> its level; exit rule gives 1 for level fail
def test_min_duration_not_met(): ...          # POSCTL, min_duration_s 100 -> not measured, detail names 52.0 s and 100 s
def test_short_selection_is_not_measured_with_the_reason(): ...  # rate.roll.overshoot over a 3 s selection (monkeypatch selection_spans) -> not measured with the step analyzer's own reason, no exception
def test_event_selection_counts_ground_commands():
    results = _run(quad_hover_log(commands=True), [
        {"name": "Ground", "measure": "commands.sent_count", "max": 99, "when": "in_air == false"},
        {"name": "In pos", "measure": "commands.sent_count", "max": 99, "when": "mode == POSCTL"},
    ])
    assert _finding(results, "check.ground").value == 2   # arm 4.5 s, takeoff 7.0 s
    assert _finding(results, "check.in_pos").value == 1   # mission start 59.8 s
def test_offboard_measures_follow_the_selection(): ...  # commands=True; commands.offboard.time_s when mode == OFFBOARD ~ 20 s; when in_air == true and mode == POSCTL -> not measured (no offboard time in it)
def test_checks_without_when_are_unchanged(): ...       # results of a file with only whole-flight checks equal those before Task 2 (compare to a run with the rerun disabled)
```

`tests/test_cli.py`: `test_report_shows_the_selection`, `test_measures_lists_the_selection_kind`.

- [ ] **Step 2: Run them and see them fail.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run the full suite** — pass; the levels data files unchanged.
- [ ] **Step 5: Commit** — "Checks: evaluate when by rerunning analyzers on the selected spans".

### Task 3: Conditions on samples

**Files:**
- Modify: `src/spectra_flight/engine/check_selection.py`, `tests/synth.py`
- Test: `tests/engine/test_check_selection.py`

**Interfaces:**
- `selection_spans` handles sample clauses: `speed_setpoint` = hypot of `velocity_setpoint.x/y`; `speed` = hypot of `velocity.x/y`; `height_m` = −(`position.z` − its value at `ctx.segments.takeoff_t`, interpolated); `climb_setpoint` = −`velocity_setpoint.z`. Each is evaluated on its signal's own samples; NaN is not selected; a run of selected samples becomes the span from its first sample to its last plus one sample period, and a gap longer than 1.5 median sample periods ends a run. Sample-clause spans intersect with the span clauses' spans. A missing signal makes the selection empty with the reason "the log has no <canonical>", which the check reports as not measured.
- Synth knob `hold_offset_m: float = 0.0` (needs `commands=True`): during POSCTL, the measured north position is offset from the position setpoint by this much while the velocity setpoint is zero; nothing else changes.

- [ ] **Step 1: Write the failing tests**

```python
def test_hold_offset_is_the_rms_while_hovering():
    results = _run(quad_hover_log(commands=True, hold_offset_m=0.5), [{
        "name": "Hover hold", "measure": "commands.position.horizontal_error_rms_m",
        "max": 1.0, "when": "mode == POSITION and speed_setpoint < 0.2", "min_duration_s": 10}])
    assert abs(_finding(results, "check.hover_hold").value - 0.5) < 0.02

def test_sample_condition_selects_slow_setpoints_only(): ...  # velocity_loop=True: selected_s for "speed_setpoint < 0.2" < selected_s for mode == POSCTL alone, and every selected span's setpoint samples are < 0.2
def test_nan_setpoint_is_not_selected(): ...    # a flight whose velocity setpoint is NaN throughout: not measured, no exception
def test_height_condition(): ...                # height_m > 1 selects the air time minus the climb and descent below 1 m (within 0.5 s of the synth's own profile)
```

- [ ] **Step 2: Run them and see them fail.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run the full suite.**
- [ ] **Step 5: Commit** — "Checks: conditions on samples in when".

### Task 4: The SITL gate and the acceptance runs

**Files:**
- Create: `examples/sitl-gate/README.md`, `run_sitl.sh`, `fly.py`, `requirements.txt` (MAVSDK, pinned), `checks.yaml`, `params/stock.params`, `params/bad_rate_gain.params`, `params/weak_position_gain.params`, `github-workflow.yml` (copied by a vehicle repository into `.github/workflows/`; never run here)
- Create: `tests/engine/test_sitl_logs.py`; Modify: `pyproject.toml` (marker `sitllog`: needs logs from `examples/sitl-gate` in `SPECTRA_FLIGHT_SITL_LOGS`, default `spike/sitl-logs`; skipped when absent), `tests/conftest.py`, `.gitignore` (`spike/sitl-logs/`), `README.md` (one paragraph pointing at the example)

**Interfaces:**
- `run_sitl.sh [PARAM_FILE] [OUT_DIR]`: in the PX4 development container (start from `px4io/px4-dev-simulation-jammy` and PX4 `v1.15.4`; pin and record what was used), builds `px4_sitl` once into a named Docker volume, starts `make px4_sitl sihsim_quadx` headless with `SDLOG_PROFILE` 17 and the parameter file applied, runs `fly.py`, copies the newest `.ulg` to `OUT_DIR`, runs `spectra-flight analyze <log> --checks checks.yaml`, and exits with its exit code.
- `fly.py`: MAVSDK on `udpin://0.0.0.0:14540`: arm, take off to 10 m, 30 s in Position mode with centred sticks (manual control input at 20 Hz, then `start_position_control`), a four-waypoint mission at 8 m/s, 20 s of offboard velocity setpoints (a 2 m/s square), return, land. Exits non-zero on any MAVSDK error.
- `checks.yaml` (`defaults: extend`), at least: hover hold (`commands.position.horizontal_error_rms_m`, `when: mode == POSITION and speed_setpoint < 0.2`, `min_duration_s: 15`); mission tracking (`commands.position.horizontal_error_rms_m`, `when: mode == MISSION`); `oscillation.roll.peak_rms` and `oscillation.pitch.peak_rms`; `rate.roll.overshoot` and `rate.pitch.overshoot`; `commands.unanswered_count` with `required: true`. Limits from the stock runs (Step 2).
- Bad changes: `MC_ROLLRATE_P` and `MC_PITCHRATE_P` tripled; `MPC_XY_P` at a third of stock.

- [ ] **Step 1: Start Docker Desktop** (`"C:\Program Files\Docker\Docker\Docker Desktop.exe"`; wait until `docker version` answers) and run `run_sitl.sh params/stock.params spike/sitl-logs/stock-<n>` through WSL Ubuntu three times; run the first build in the background.
- [ ] **Step 2: Set the limits.** From the three stock runs and one run of each bad change, put each limit between the stock maximum and the bad value, at least 30 % above stock. If a bad change does not separate from stock on its intended measure, make the fault larger (tripled → quadrupled; a third → a fifth) before changing the check; record it.
- [ ] **Step 3: The acceptance runs.** Stock: exit 0. `bad_rate_gain`: exit 1 with a rate check failing. `weak_position_gain`: exit 1 with hover hold or mission tracking failing. Paste the three reports into this plan's Amendments.
- [ ] **Step 4: `sitllog` tests** on the kept logs: the example's check file gives exit 0, 1, 1 as above; pins to two decimals for the hover hold and mission tracking values and the offboard rate.
- [ ] **Step 5: Run the full suite** (sitllog included locally).
- [ ] **Step 6: Commit** — "Example: SITL gate on PX4 SIH; acceptance runs".

---

## Amendments made during execution

### Task 4: the SITL gate (2026-11-21)

**Versions.** PX4 `v1.15.4` (shallow clone; only the submodules `px4_sitl` uses, shallow);
container `px4io/px4-dev-simulation-jammy@sha256:ba6f790b63f8fec427aaf174a7cb6a89950c69083653e7f67543f49b9ce20928`
(built 2024-06-12; Docker 29.9.3); SIH `sihsim_quadx` (airframe 10040, 250 Hz, real time);
`mavsdk==3.17.4` (Python, gRPC API; `mavsdk` 4.x is the native binding with another API, so
the brief's API needs the 3.x line). Build volume `spectra-flight-px4-v1.15.4`.

**How it runs here.** Docker is not reachable inside WSL Ubuntu (Docker Desktop's WSL
integration is off for it; not changed), so `run_sitl.sh` ran in Git Bash on Windows against
Docker Desktop, with `SPECTRA_FLIGHT=.venv/Scripts/spectra-flight.exe` for the analysis. The
script is POSIX `sh`; container paths go through `env MSYS_NO_PATHCONV=1 docker`, files cross
by stdin/stdout, not bind mounts, so it also runs on Linux and WSL.

**Choices and deviations.**
- Parameters: PX4's SITL `rcS` sources the first `px4-rc.params` on the `PATH` after the
  airframe defaults and before the modules and the logger start; `run_sitl.sh` writes
  `param set SDLOG_PROFILE 17` and one `param set` per `NAME VALUE` line there. Each run
  deletes `rootfs/parameters*.bson`, `dataman` and `log/` first.
- `make px4_sitl sihsim_quadx` runs with `tail -f /dev/null` as stdin: with a closed stdin the
  PX4 shell spins on end of file (30 MB of prompts in 7 s).
- Clone: a recursive shallow clone fails the build (the NuttX submodule has no `nuttx-*` tag
  for `px_update_git_header.py`), and leaving the submodules to the build fetches them with
  full history (nlohmann_json alone took over 10 minutes). The script clones shallow and
  fetches the 8 submodules the build initialised, `--depth 1 --recursive`. Verified on a fresh
  volume: first run 10 minutes including the flight, exit 0.
- `fly.py`: Mission mode is refused (DENIED) for about a second after the upload in some runs
  (navigator still checking it); `start_mission` is tried up to 10 times, 1 s apart. That
  refusal shows as the built-in warning "Commands and acknowledgements: 1 rejected"; it is a
  warning, not a fail. `fly.py` ends with `os._exit` (MAVSDK's open streams kept the
  interpreter alive after an error) and runs under `timeout 900`. The centred sticks are sent
  at 20 Hz from before Position mode until the landing: without them PX4 v1.15 takes manual
  control as lost in Mission and Hold (`COM_RCL_EXCEPT` 0) and returns home.
- Exit code 4 from `run_sitl.sh` when the simulation or the flight fails (no log to check);
  0 to 3 are spectra-flight's.
- **Hover hold: `speed_setpoint < 1.0`, not `< 0.2`** (Ruling: closest working alternative
  that keeps the sample-level `when`). `speed_setpoint` reads
  `vehicle_local_position_setpoint.vx/vy`, which in Position mode is the position
  controller's output and includes `MPC_XY_P` times the position error. In the stock hovers it
  stays below 0.85 m/s but is above 0.2 m/s for 57 % of the hover: `< 0.2` selected 12.6 to
  13.4 s of the 30 (stock) and 14.8 s (weak gain), under `min_duration_s: 15`, so the check was
  "not measured" on every run, and what it did select were the samples with less than about
  0.2 m of error. `trajectory_setpoint.velocity` (what the flight task asks for) is exactly 0
  through the hover. At `< 1.0` the whole hover is selected (29.5 to 31.3 s) in all runs. Open
  question for the engine: map `speed_setpoint` to `trajectory_setpoint.velocity`.
- Ruling P3: `commands.unanswered_count` was 0 in all three stock runs (11 to 12 commands
  each, slowest acknowledgement 12 ms), so the `required: true` check stays.

**Values per run** (from `spectra-flight analyze` with the check file below):

| Measure | stock-1 | stock-2 | stock-3 | bad_rate_gain | weak_position_gain | Limit |
|---|---|---|---|---|---|---|
| Hover hold, m (`< 1.0`) | 0.417 | 0.409 | 0.406 | 0.412 | **0.835** | 0.6 |
| Hover hold selected, s | 30.4 | 29.5 | 31.3 | 31.3 | 30.7 | min 15 |
| Hover hold, m (`< 0.2`) | 0.137 (13.4 s) | 0.141 (12.6 s) | 0.132 (12.7 s) | 0.134 (13.4 s) | 0.304 (14.8 s) | - |
| Mission tracking, m | 0.973 | 1.017 | 0.968 | 0.957 | **2.161** | 1.5 |
| `rate.pitch.overshoot` | 0.068 | 0.068 | 0.106 | **0.338** | 0.045 | 0.20, required |
| `rate.roll.overshoot` | not measured | not measured | 0.041 | not measured | not measured | 0.20 |
| `oscillation.roll.peak_rms`, rad/s | 0 | 0 | 0 | 0 | 0 | 0.05 |
| `oscillation.pitch.peak_rms`, rad/s | 0 | 0 | 0 | 0 | 0 | 0.05 |
| `commands.unanswered_count` | 0 | 0 | 0 | 0 | 0 | 0, required |
| `commands.offboard.rate_hz` | 10.00 | 10.00 | 10.00 | 10.00 | 10.00 | - |

- Limits: hover 0.6 (stock max 0.417 x 1.3 = 0.54; weak 0.835); mission 1.5 (1.017 x 1.3 =
  1.32; weak 2.161); pitch overshoot 0.20 (0.106 x 1.3 = 0.14; bad 0.338). Roll overshoot takes
  the same 0.20: it is measured in one run of five (elsewhere "the step response first moves
  the wrong way ... the rate setpoint follows the measured attitude"), so it is not required.
- Fault sizes: the brief's (rate P 0.15 -> 0.45; `MPC_XY_P` 0.95 -> 0.32) separate on their
  intended measures, so they were not grown. Oscillation does not separate at any size tried:
  0 rad/s with the rate P gains tripled and, in one probe run (not kept as a fault), quadrupled
  (0.60; pitch overshoot 0.41). SIH shows no oscillation peak; the oscillation checks keep a
  0.05 rad/s limit for vehicles that do.
- Kept logs (`spike/sitl-logs/`, git-ignored): stock-1 to stock-3, bad_rate_gain,
  weak_position_gain (55 MB each). stock-1 and stock-2 were flown before the `start_mission`
  retry and `os._exit` were added (same flight profile; neither was refused); stock-3's first
  attempt was refused Mission mode and was flown again after the fix.

**Acceptance runs** (`run_sitl.sh` end to end, final files, about 3.5 minutes each):
`accept-stock` exit 0, `accept-bad_rate_gain` exit 1 (Pitch rate overshoot 32.9 % over 20 %),
`accept-weak_position_gain` exit 1 (Hover hold 0.885 m over 0.6 m; Mission tracking 2.055 m
over 1.5 m).

<details><summary>Stock: exit 0</summary>

```
Summary
  Vehicle class                       multicopter
  Firmware                            v1.15.4
  Hardware                            PX4_SITL
  Log duration                        201.9 s
  Flight time (in air)                158.2 s
  Airframe id                         10040
  Distance flown                      367.7 m
  Max horizontal speed                7.37 m/s
  Max altitude above takeoff          11.22 m
  Max tilt                            37.78 deg
  Battery used (charge)               0 mAh
  Battery used (capacity)             49.34 %
  Minimum battery voltage under load  15.3 V

Summary findings
  level  finding                             value          limit            window
  info   Minimum battery voltage under load  15.3 V                          64.1-74.1 s
  info   Estimator resets                    2 count                         40.1-50.1 s
  info   Parameters changed from default     51 params
  pass   Accelerometer clipping              0 count        <= 0 count       40.7-198.8 s
  pass   Data-link loss                      0 s            <= 0 s           40.7-198.8 s
  pass   Dropped log samples                 0 s            <= 0.5 s         40.7-198.8 s
  pass   GPS horizontal accuracy             0.9 m          <= 3 m           35.7-45.7 s
  pass   GPS fix type                        3              >= 3             35.7-45.7 s
  pass   GPS satellites                      10 satellites  >= 6 satellites  35.7-45.7 s
  pass   RC link loss                        0 s            <= 0 s           40.7-198.8 s
  pass   Vibration level                     1.945 m/s^2    <= 30 m/s^2      191.8-201.8 s

Tuning findings
  level    finding                       value         limit          window
  warning  Pitch rate tracking           0.1557 rad/s  <= 0.15 rad/s  159.7-169.7 s
  warning  Roll rate tracking            0.1861 rad/s  <= 0.15 rad/s  164.7-174.7 s
  info     Pitch attitude step response  7.652 %                      84.2-87.2 s
  info     Pitch attitude tracking       0.02831 rad                  159.7-169.7 s
  info     Roll attitude step response   6.442 %                      173.4-176.4 s
  info     Roll attitude tracking        0.0288 rad                   164.7-174.7 s
  info     Yaw attitude step response    23.6 %                       103.7-106.7 s
  info     Yaw attitude tracking         0.04552 rad                  99.7-109.7 s
  info     Motor command oscillation     0                            40.7-198.8 s
  info     Yaw rate oscillation          0 rad/s                      40.7-198.8 s
  info     Down position step response                                40.7-198.8 s
  info     Down position tracking        0.1505 m                     112.7-122.7 s
  info     East position step response                                40.7-198.8 s
  info     East position tracking        0.5299 m                     153.7-163.7 s
  info     North position step response                               40.7-198.8 s
  info     North position tracking       0.5222 m                     134.7-144.7 s
  info     Yaw rate step response                      <= 30 %        153.6-155.1 s
  info     Down velocity step response                                45.7-55.7 s
  info     Down velocity tracking        0.1035 m/s                   40.7-50.7 s
  info     East velocity step response   0 %                          145.7-155.7 s
  info     East velocity tracking        0.767 m/s                    137.7-147.7 s
  info     North velocity step response  3.871 %                      130.7-140.7 s
  info     North velocity tracking       0.6794 m/s                   121.7-131.7 s
  pass     Pitch rate integrator         0 %           <= 5 %         40.7-198.8 s
  pass     Roll rate integrator          0 %           <= 5 %         40.7-198.8 s
  pass     Yaw rate integrator           0 %           <= 5 %         40.7-198.8 s
  pass     Motors at their limits        0.1164 %      <= 5 %         193.8-198.8 s
  pass     Unallocated torque            0 %           <= 5 %         40.7-198.8 s
  pass     Pitch rate oscillation        0 rad/s       <= 0.05 rad/s  40.7-198.8 s
  pass     Roll rate oscillation         0 rad/s       <= 0.05 rad/s  40.7-198.8 s
  pass     Pitch rate step response      9.015 %       <= 20 %        159.6-161.1 s
  pass     Roll rate step response       3.568 %       <= 20 %        164.4-165.9 s
  pass     Yaw rate tracking             0.1316 rad/s  <= 0.15 rad/s  150.7-160.7 s

Commands findings
  level    finding                                    value        limit          window
  warning  Commands and acknowledgements              1 rejected   <= 0 rejected  79.3-89.3 s
  info     Altitude error                             0.1554 m                    175.4-185.4 s
  info     Horizontal acceleration against its limit  2.872 m/s^2                 115.7-125.7 s
  info     Horizontal position error                  0.7591 m                    133.6-143.6 s
  info     Horizontal velocity error                  1.007 m/s                   154.9-164.9 s
  info     Vertical velocity error                    0.1036 m/s                  35.7-45.7 s
  pass     Every command answered                     0 commands   <= 0 commands
  pass     Hover hold                                 0.4077 m     <= 0.6 m       54.0-85.3 s
  pass     Mission tracking                           0.974 m      <= 1.5 m       85.3-151.5 s
  pass     Climb rate against its limit               1.532 m/s    <= 3.3 m/s     44.0-54.0 s
  pass     Descent rate against its limit             1.16 m/s     <= 1.65 m/s    174.9-184.9 s
  pass     Speed against its limit                    7.37 m/s     <= 13.2 m/s    111.1-121.1 s
  pass     Tilt against its limit                     37.78 deg    <= 49.5 deg    142.6-152.6 s
  pass     Requested mode against actual mode         0 s          <= 0 s         40.7-198.8 s
  pass     Offboard setpoint stream                   0.148 s      <= 0.5 s       164.5-174.5 s

Not applicable: noise (no raw gyro at a useful rate: the log has no sensor_gyro_fifo and sensor_gyro is logged at 1 Hz (needs 400 Hz or more); log the raw gyro with SDLOG_PROFILE bit 8 (Raw FIFO high-rate IMU (Gyro), value 256))

Checks (examples\sitl-gate\checks.yaml, vehicle px4_sih_quadx)
  pass  Hover hold        commands.position.horizontal_error_rms_m  over mode == POSITION and speed_setpoint < 1.0 (31 s)
  pass  Mission tracking  commands.position.horizontal_error_rms_m  over mode == MISSION (66 s)
  28 passed, 3 warnings, 0 failed, 1 not measured
[run_sitl] spectra-flight exit 0
```
</details>

<details><summary>bad_rate_gain: exit 1</summary>

```
Summary
  Vehicle class                       multicopter
  Firmware                            v1.15.4
  Hardware                            PX4_SITL
  Log duration                        200.7 s
  Flight time (in air)                157 s
  Airframe id                         10040
  Distance flown                      367.7 m
  Max horizontal speed                7.37 m/s
  Max altitude above takeoff          11.32 m
  Max tilt                            37.36 deg
  Battery used (charge)               0 mAh
  Battery used (capacity)             47.54 %
  Minimum battery voltage under load  15.3 V

Summary findings
  level  finding                             value          limit            window
  info   Minimum battery voltage under load  15.3 V                          64.1-74.1 s
  info   Estimator resets                    2 count                         39.9-49.9 s
  info   Parameters changed from default     53 params
  pass   Accelerometer clipping              0 count        <= 0 count       40.7-197.7 s
  pass   Data-link loss                      0 s            <= 0 s           40.7-197.7 s
  pass   Dropped log samples                 0 s            <= 0.5 s         40.7-197.7 s
  pass   GPS horizontal accuracy             0.9 m          <= 3 m           35.7-45.7 s
  pass   GPS fix type                        3              >= 3             35.7-45.7 s
  pass   GPS satellites                      10 satellites  >= 6 satellites  35.7-45.7 s
  pass   RC link loss                        0 s            <= 0 s           40.7-197.7 s
  pass   Vibration level                     2.033 m/s^2    <= 30 m/s^2      190.9-200.7 s

Tuning findings
  level    finding                       value         limit          window
  fail     Pitch rate step response      32.89 %       <= 20 %        158.8-160.3 s
  warning  Roll rate tracking            0.1839 rad/s  <= 0.15 rad/s  163.7-173.7 s
  info     Pitch attitude step response  0 %                          83.4-86.4 s
  info     Pitch attitude tracking       0.0243 rad                   149.7-159.7 s
  info     Roll attitude step response   0 %                          172.7-175.7 s
  info     Roll attitude tracking        0.02784 rad                  163.7-173.7 s
  info     Yaw attitude step response    21.98 %                      102.9-105.9 s
  info     Yaw attitude tracking         0.04699 rad                  100.7-110.7 s
  info     Motor command oscillation     0                            40.7-197.7 s
  info     Yaw rate oscillation          0 rad/s                      40.7-197.7 s
  info     Down position step response                                40.7-197.7 s
  info     Down position tracking        0.1485 m                     72.7-82.7 s
  info     East position step response                                40.7-197.7 s
  info     East position tracking        0.5359 m                     152.7-162.7 s
  info     North position step response  0 %                          118.9-138.9 s
  info     North position tracking       0.5334 m                     133.7-143.7 s
  info     Roll rate step response                     <= 20 %        163.7-165.2 s
  info     Yaw rate step response                      <= 30 %        152.4-153.9 s
  info     Down velocity step response                                45.7-55.7 s
  info     Down velocity tracking        0.1053 m/s                   40.7-50.7 s
  info     East velocity step response   0 %                          113.2-123.2 s
  info     East velocity tracking        0.7807 m/s                   136.7-146.7 s
  info     North velocity step response  0 %                          128.2-138.2 s
  info     North velocity tracking       0.6858 m/s                   121.7-131.7 s
  pass     Pitch rate integrator         0 %           <= 5 %         40.7-197.7 s
  pass     Roll rate integrator          0 %           <= 5 %         40.7-197.7 s
  pass     Yaw rate integrator           0 %           <= 5 %         40.7-197.7 s
  pass     Motors at their limits        0.619 %       <= 5 %         192.7-197.7 s
  pass     Unallocated torque            0.3817 %      <= 5 %         154.1-159.1 s
  pass     Pitch rate oscillation        0 rad/s       <= 0.05 rad/s  40.7-197.7 s
  pass     Roll rate oscillation         0 rad/s       <= 0.05 rad/s  40.7-197.7 s
  pass     Pitch rate tracking           0.1225 rad/s  <= 0.15 rad/s  158.7-168.7 s
  pass     Yaw rate tracking             0.1361 rad/s  <= 0.15 rad/s  151.7-161.7 s

Commands findings
  level    finding                                    value        limit          window
  warning  Commands and acknowledgements              1 rejected   <= 0 rejected  78.3-88.3 s
  info     Altitude error                             0.152 m                     74.3-84.3 s
  info     Horizontal acceleration against its limit  2.839 m/s^2                 114.4-124.4 s
  info     Horizontal position error                  0.7705 m                    132.9-142.9 s
  info     Horizontal velocity error                  1.022 m/s                   153.9-163.9 s
  info     Vertical velocity error                    0.1054 m/s                  35.7-45.7 s
  pass     Every command answered                     0 commands   <= 0 commands
  pass     Hover hold                                 0.4233 m     <= 0.6 m       53.8-84.3 s
  pass     Mission tracking                           0.9803 m     <= 1.5 m       84.3-150.3 s
  pass     Climb rate against its limit               1.54 m/s     <= 3.3 m/s     44.0-54.0 s
  pass     Descent rate against its limit             1.236 m/s    <= 1.65 m/s    175.0-185.0 s
  pass     Speed against its limit                    7.37 m/s     <= 13.2 m/s    110.0-120.0 s
  pass     Tilt against its limit                     37.36 deg    <= 49.5 deg    125.6-135.6 s
  pass     Requested mode against actual mode         0 s          <= 0 s         40.7-197.7 s
  pass     Offboard setpoint stream                   0.212 s      <= 0.5 s       148.5-158.5 s

Not applicable: noise (no raw gyro at a useful rate: the log has no sensor_gyro_fifo and sensor_gyro is logged at 1 Hz (needs 400 Hz or more); log the raw gyro with SDLOG_PROFILE bit 8 (Raw FIFO high-rate IMU (Gyro), value 256))

Checks (examples\sitl-gate\checks.yaml, vehicle px4_sih_quadx)
  pass  Hover hold        commands.position.horizontal_error_rms_m  over mode == POSITION and speed_setpoint < 1.0 (31 s)
  pass  Mission tracking  commands.position.horizontal_error_rms_m  over mode == MISSION (66 s)
  27 passed, 2 warnings, 1 failed, 2 not measured
[run_sitl] spectra-flight exit 1
```
</details>

<details><summary>weak_position_gain: exit 1</summary>

```
Summary
  Vehicle class                       multicopter
  Firmware                            v1.15.4
  Hardware                            PX4_SITL
  Log duration                        221.6 s
  Flight time (in air)                177.9 s
  Airframe id                         10040
  Distance flown                      373.5 m
  Max horizontal speed                7.193 m/s
  Max altitude above takeoff          10.56 m
  Max tilt                            37.56 deg
  Battery used (charge)               0 mAh
  Battery used (capacity)             48.28 %
  Minimum battery voltage under load  15.3 V

Summary findings
  level  finding                             value          limit            window
  info   Minimum battery voltage under load  15.3 V                          64.1-74.1 s
  info   Estimator resets                    2 count                         40.1-50.1 s
  info   Parameters changed from default     52 params
  pass   Accelerometer clipping              0 count        <= 0 count       40.7-218.6 s
  pass   Data-link loss                      0 s            <= 0 s           40.7-218.6 s
  pass   Dropped log samples                 0 s            <= 0.5 s         40.7-218.6 s
  pass   GPS horizontal accuracy             0.9 m          <= 3 m           35.7-45.7 s
  pass   GPS fix type                        3              >= 3             35.7-45.7 s
  pass   GPS satellites                      10 satellites  >= 6 satellites  35.7-45.7 s
  pass   RC link loss                        0 s            <= 0 s           40.7-218.6 s
  pass   Vibration level                     2.297 m/s^2    <= 30 m/s^2      211.8-221.6 s

Tuning findings
  level    finding                       value         limit          window
  warning  Roll rate tracking            0.1857 rad/s  <= 0.15 rad/s  180.7-190.7 s
  warning  Yaw rate tracking             0.1817 rad/s  <= 0.15 rad/s  146.7-156.7 s
  info     Pitch attitude step response  7.064 %                      84.2-87.2 s
  info     Pitch attitude tracking       0.02683 rad                  175.7-185.7 s
  info     Roll attitude step response   7.328 %                      178.7-181.7 s
  info     Roll attitude tracking        0.0287 rad                   180.7-190.7 s
  info     Yaw attitude step response    49.68 %                      192.2-195.2 s
  info     Yaw attitude tracking         0.06474 rad                  147.7-157.7 s
  info     Motor command oscillation     0                            40.7-218.6 s
  info     Yaw rate oscillation          0 rad/s                      40.7-218.6 s
  info     Down position step response                                40.7-218.6 s
  info     Down position tracking        0.1514 m                     112.7-122.7 s
  info     East position step response                                104.1-124.1 s
  info     East position tracking        1.205 m                      121.7-131.7 s
  info     North position step response                               129.1-149.1 s
  info     North position tracking       1.034 m                      147.7-157.7 s
  info     Yaw rate step response                      <= 30 %        122.5-124.0 s
  info     Down velocity step response                                45.7-55.7 s
  info     Down velocity tracking        0.09771 m/s                  40.7-50.7 s
  info     East velocity step response                                160.7-170.7 s
  info     East velocity tracking        0.6837 m/s                   106.7-116.7 s
  info     North velocity step response                               130.7-140.7 s
  info     North velocity tracking       0.6402 m/s                   134.7-144.7 s
  pass     Pitch rate integrator         0 %           <= 5 %         40.7-218.6 s
  pass     Roll rate integrator          0 %           <= 5 %         40.7-218.6 s
  pass     Yaw rate integrator           0 %           <= 5 %         40.7-218.6 s
  pass     Motors at their limits        0.02924 %     <= 5 %         170.9-175.9 s
  pass     Unallocated torque            0 %           <= 5 %         40.7-218.6 s
  pass     Pitch rate oscillation        0 rad/s       <= 0.05 rad/s  40.7-218.6 s
  pass     Roll rate oscillation         0 rad/s       <= 0.05 rad/s  40.7-218.6 s
  pass     Pitch rate step response      4.946 %       <= 20 %        185.5-187.0 s
  pass     Pitch rate tracking           0.1393 rad/s  <= 0.15 rad/s  175.7-185.7 s
  pass     Roll rate step response       6.034 %       <= 20 %        180.6-182.1 s

Commands findings
  level    finding                                    value        limit          window
  fail     Hover hold                                 0.8847 m     <= 0.6 m       54.0-85.3 s
  fail     Mission tracking                           2.055 m      <= 1.5 m       85.3-167.5 s
  warning  Commands and acknowledgements              1 rejected   <= 0 rejected  79.3-89.3 s
  info     Altitude error                             0.1538 m                    192.7-202.7 s
  info     Horizontal acceleration against its limit  2.701 m/s^2                 115.9-125.9 s
  info     Horizontal position error                  1.596 m                     120.7-130.7 s
  info     Horizontal velocity error                  0.9224 m/s                  170.9-180.9 s
  info     Vertical velocity error                    0.09789 m/s                 35.7-45.7 s
  pass     Every command answered                     0 commands   <= 0 commands
  pass     Climb rate against its limit               1.537 m/s    <= 3.3 m/s     44.0-54.0 s
  pass     Descent rate against its limit             0.9881 m/s   <= 1.65 m/s    192.0-202.0 s
  pass     Speed against its limit                    7.193 m/s    <= 13.2 m/s    111.8-121.8 s
  pass     Tilt against its limit                     37.56 deg    <= 49.5 deg    154.1-164.1 s
  pass     Requested mode against actual mode         0 s          <= 0 s         40.7-218.6 s
  pass     Offboard setpoint stream                   0.148 s      <= 0.5 s       181.4-191.4 s

Not applicable: noise (no raw gyro at a useful rate: the log has no sensor_gyro_fifo and sensor_gyro is logged at 1 Hz (needs 400 Hz or more); log the raw gyro with SDLOG_PROFILE bit 8 (Raw FIFO high-rate IMU (Gyro), value 256))

Checks (examples\sitl-gate\checks.yaml, vehicle px4_sih_quadx)
  fail  Hover hold        commands.position.horizontal_error_rms_m  over mode == POSITION and speed_setpoint < 1.0 (31 s)
  fail  Mission tracking  commands.position.horizontal_error_rms_m  over mode == MISSION (82 s)
  26 passed, 3 warnings, 2 failed, 1 not measured
[run_sitl] spectra-flight exit 1
```
</details>

### Final review fixes (2026-11-21)

- Ruling F-2: a selected check's finding id is `check.<slug>` unless taken (two names with one
  slug, or a whole-flight check's `check.<slug of the measure>`); then `_2`, `_3`, ... in
  `finding.id` and the row's `finding`.
- Ruling F-1: `speed_setpoint` and `climb_setpoint` read the demand,
  `trajectory_setpoint.velocity` (canonicals `trajectory_setpoint.v{x,y,z}`, also declared by
  the setpoint-response analyzer so a filtered load keeps them), not
  `vehicle_local_position_setpoint`, whose velocity includes `MPC_XY_P` times the position
  error. No per-sample fallback; NaN is never selected, and a `when` that selects nothing
  because the demand's velocity is NaN there says "trajectory_setpoint velocity is not set
  there (position-only setpoints)". The synthetic log publishes its demand as
  `trajectory_setpoint` (the offboard stream's samples are positions only). The example's
  Hover hold is back to the brief's `speed_setpoint < 0.2`; it selects what `< 1.0` did on the
  old source, so the `sitllog` values are unchanged (stock-2 0.409 m over 29.5 s,
  weak_position_gain 0.835 m over 30.7 s).
- Ruling F-3: `run_sitl.sh` drops a trailing CR from each parameter line, requires a number as
  the value (exit 2 otherwise), and after copying the log runs `check_params.py` (pyulog),
  which compares the log's initial parameters with the file: exit 2 on any difference, before
  the analysis. `.gitattributes` keeps `*.sh` and `*.params` LF. `run_sitl.sh` now also needs
  a Python with pyulog (`python3`, `python`, or `PYTHON`).

## Deferred

Not fixed on this branch (Ruling F-4): the minors the ledger deferred and the final review
marked DEFER, one line each.

- Task 1: `min_duration_s: null` is accepted silently (it acts as 0, so the result is the same).
- Task 1: upper-case `OR`/`AND` give a mode-name error (still exit 2 naming the token; only the
  wording confuses).
- Task 1: `mode in [A,,B]` is accepted (the empty item is dropped; the result is unchanged).
- Task 1 (moot): the not-measured reason was only a comment (the placeholder is gone).
- Task 2 (moot): a `when` check with `required: true` exited 1 before Task 3 evaluated it.
- Task 2: `test_checks_without_when_are_unchanged` is nearly a tautology (the unchanged tests
  and the `levels_*.json` pins are the real guard).
- Task 2: a command just inside a span whose acknowledgement lands just outside counts as
  unanswered for that selection (`commands/acks.py`). Fix later: filter the commands by the
  selection but match them against every acknowledgement in the log; count rejections by
  the acknowledgement's time.
- Task 2: an event measure's mode spans start at the first `nav_state` sample.
- Task 2: a not-measured finding's detail repeats its title.
- Task 2: `_evaluate_selected` is not isolated the way analyzers are (an exception there is
  exit 3); a per-group `try/except` giving an `engine.check_selection.error` finding would
  harden it.
- Task 2: `check_selection` imports private `segments` helpers (`_intersect`, `_merge_short`,
  `_runs`).
- Task 3: the span rule's boundaries are not pinned (a unit test of `_sample_runs`: the exact
  span, the 1.5-period gap).
- Task 3: `speed` is weakly covered (`climb_setpoint` got a value check with the switch to
  `trajectory_setpoint`).
- Task 3: `height_m` on a flight without a takeoff says "the flight never matched", not why.
- Task 3: the lazy import of `sig` is repeated in `check_selection`.
- Task 4: `fly.py` reads MAVSDK's private `exc._result.result` (MAVSDK is pinned to 3.17.4).
- Task 4: a failure of the stick sender in `fly.py` surfaces only after the landing (the
  flight still fails, exit 4).
- Task 4: `Pitch rate overshoot` is `required: true`, so a stock run that misses a pitch step
  fails the gate (3 of 3 stock runs and both acceptance runs measured it; watch for flakes).
- Task 4: the build-time claims disagree (README about 7 minutes, `run_sitl.sh` 10 to 30, the
  report 10).
- Task 4: nothing guards the build volume against two runs at once (the flow is local, one
  run at a time).
- Final review: pre-1.14 logs name `trajectory_setpoint`'s velocity `vx`/`vy`/`vz`; the new
  canonicals have no second candidate for them, as `topic_map` is verified on 1.14+ only.
