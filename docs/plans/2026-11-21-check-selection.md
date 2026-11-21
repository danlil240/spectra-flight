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

## Deferred
