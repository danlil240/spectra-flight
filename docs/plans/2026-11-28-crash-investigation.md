# Crash Investigation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement the `crash` job (`job = "crash"`) end-to-end: two-stage onset detection, pre-incident timeline, 9 evidence-backed suspects with temporal causality and transparent ranking, physical model residual & per-rotor failure counterfactuals (`--model`), `spectra-flight crash` CLI command, ranked `FindingsPanel` display, SITL failure-injection pattern, and user guide.

**Architecture:** All crash analysis lives under `src/spectra_flight/engine/analyzers/crash/` (`onset.py`, `timeline.py`, `model_gap.py`, `suspects.py`, `__init__.py`), wired into `analyzers.ALL` with `job = "crash"` (already in `results.JOBS`) and an optional `results.crash` block (`SCHEMA_VERSION` stays `1`). All PX4 signal lookups go through `engine/topic_map.py`. Model counterfactuals reuse `model.fit.predict()` and `model.samples.esc_command` without duplicating rigid-body physics.

**Tech Stack:** Python >= 3.10, NumPy, SciPy, PyYAML, PySide6 (app only), pytest, ruff.

**Spec:** `docs/design/2026-11-28-crash-investigation.md`.

## Global Constraints

- Engine never imports the app; no new runtime dependencies; `ruff check src tests` clean.
- `SCHEMA_VERSION = 1` unchanged (`results.crash` is an optional field, `None` when absent).
- Zero false crash alarms on clean flights (synthetic, all 6 normal public logs, healthy SIH/Gazebo logs, `bad_rate_gain`).
- Public log `e8a25ffb` must detect its in-air kill-switch / flight-termination end and rank `pilot_input` without fabricating hardware failures.
- No fake probability percentages; use evidence tiers (`strong`, `possible`, `secondary`, `ruled_out`, `not_checked`).
- Missing topics yield `not_checked`, never `ruled_out`.

## Review Focus

1. **Consequence-as-cause inversion:** An anomaly that begins after `t_onset + 0.35 s` (e.g., impact accel spike or inverted-flight GPS loss following a motor failure) MUST be downgraded to `secondary` (`after_onset`) and NEVER outrank a leading `before_onset` / `at_onset` suspect (Tasks 2, 4).
2. **Unfiltered crash model samples & honesty guard:** `crash_samples` must keep saturated motors, span ends, and low altitude (unlike `model_samples()`), reuse `fit.predict()` for intact and per-rotor counterfactuals, and refuse to blame a rotor when the model fails the pre-onset baseline check (Task 3).
3. **Zero false positives on healthy flights & `e8a25ffb` EOF tolerance:** Fixing `segments.py`'s `END_TOLERANCE_S` must not break existing segment tests or cause false alarms on the 6 normal public logs or healthy SIH/Gazebo runs (including `bad_rate_gain`), while accurately flagging `e8a25ffb`'s kill-switch end (Tasks 1, 2, 5).
4. **Distinguishing single-motor failure from oscillation instability:** Opposing-motor banging with sign-reversing growing rate oscillation must rank `control_instability` ahead of `motor_failure`, while asymmetric motor pinning with monotone divergence ranks `motor_failure` #1 (Task 4).
5. **Backward compatibility & ranked UI display:** `read_results` still reads pre-crash JSON files cleanly (`crash=None`), `FindingsPanel` displays crash findings in investigation rank order (not alphabetical by id), and `README.md` uses absolute GitHub URLs passing `test_docs_and_readme_links` (Tasks 1, 6, 7).

---

### Task 1: Crash canonicals (`topic_map.py`), `segments.py` EOF tolerance, and `Results.crash`

**Files:**
- Modify: `src/spectra_flight/engine/topic_map.py`
- Modify: `src/spectra_flight/engine/segments.py`
- Modify: `src/spectra_flight/engine/results.py`
- Modify: `src/spectra_flight/engine/analyzers/base.py`
- Modify: `src/spectra_flight/engine/pipeline.py`
- Test: `tests/engine/test_topic_map.py`, `tests/engine/test_segments.py`, `tests/engine/test_results.py`

**Interfaces:**
- Produces canonical signal names in `topic_map.CANONICAL` covering `failure_detector.*`, `failsafe.*`, `allocator.*`, `estimator.*` (including both `mag_test_ratio` v1.15 and `hdg_test_ratio` v1.16), `gps.jamming_state`/`spoofing_state`, `mag.{x,y,z}`, `imu.gyro_clipping{0..2}`, `imu.inconsistency_*`, `estimator.instance_changed_count`, `battery.{warning,faults}`, `land.freefall`, `armed.manual_lockdown`, `switches.kill_switch`, `stick.throttle`, `status.disarming_reason`.
- Produces `END_TOLERANCE_S = 0.5` in `segments.py` for `ends_in_air`.
- Produces optional `crash: dict | None = None` on `Results` and `AnalyzerOutput`, merged in `_merge` (duplicate raises `ValueError`), propagated in `analyze_log`, validated as `dict` in `results._parse`.

- [ ] Write failing tests in `test_topic_map.py`, `test_segments.py`, `test_results.py`.
- [ ] Implement changes in `topic_map.py`, `segments.py`, `results.py`, `base.py`, `pipeline.py`.
- [ ] Run `ruff check src tests` and `pytest tests/engine/test_topic_map.py tests/engine/test_segments.py tests/engine/test_results.py -q`.
- [ ] Commit.

---

### Task 2: Two-stage onset detection (`onset.py`) and pre-incident timeline (`timeline.py`)

**Files:**
- Create: `src/spectra_flight/engine/analyzers/crash/onset.py`
- Create: `src/spectra_flight/engine/analyzers/crash/timeline.py`
- Test: `tests/engine/test_crash_onset.py`

**Interfaces:**
- `Trigger(kind: str, severity: str, t: float, detail: str)`
- `Onset(severity: str, t_onset: float, t_event: float, window: tuple[float, float], triggers: tuple[Trigger, ...], backtracked_from: str | None)`
- `detect_onset(ctx: AnalysisContext, model_divergence_t: float | None = None, model_divergence_detail: str = "") -> Onset | None`
- `TimelineEntry(t: float, dt_onset: float, category: str, text: str)`
- `build_timeline(ctx: AnalysisContext, onset: Onset) -> list[TimelineEntry]`

- [ ] Write failing unit tests in `tests/engine/test_crash_onset.py` covering every trigger, clean flight, benign failsafe vs crash, 5 s back-tracking from attitude failure to earlier saturation/rate divergence, and chronological timeline extraction.
- [ ] Implement `onset.py` and `timeline.py`.
- [ ] Run `ruff check src tests` and `pytest tests/engine/test_crash_onset.py -q`.
- [ ] Commit.

---

### Task 3: Physical model residual and per-rotor failure counterfactuals (`model_gap.py`)

**Files:**
- Create: `src/spectra_flight/engine/analyzers/crash/model_gap.py`
- Test: `tests/engine/test_crash_model_gap.py`

**Interfaces:**
- `ModelGap(checked: bool, baseline_ok: bool, residual_ratio: float | None, best_rotor: int | None, candidate_rotors: tuple[int, ...], fault_factor: float | None, t_fail: float | None, residual_reduction: float | None, note: str, derived: dict[str, Signal])`
- `crash_samples(ctx: AnalysisContext, t0: float, t1: float) -> tuple[ModelSamples, RotorGeometry] | None`
- `detect_model_divergence(ctx: AnalysisContext) -> tuple[float, str] | None`
- `analyze_model_gap(ctx: AnalysisContext, t_onset: float, t_event: float) -> ModelGap`

- [ ] Write failing tests in `tests/engine/test_crash_model_gap.py` (quadrotor rotor-2 complete loss, octorotor rotor-5 loss, 50% partial loss, wrong-model honesty guard, clean flight zero divergence).
- [ ] Implement `model_gap.py` reusing `model.samples.esc_command`, `rotor_geometry`, and `model.fit.predict()`.
- [ ] Run `ruff check src tests` and `pytest tests/engine/test_crash_model_gap.py -q`.
- [ ] Commit.

---

### Task 4: Nine suspects, temporal causality, and ranking (`suspects.py`)

**Files:**
- Create: `src/spectra_flight/engine/analyzers/crash/suspects.py`
- Test: `tests/engine/test_crash_suspects.py`

**Interfaces:**
- `Suspect(key, title, status, score, first_t, timing, summary, signals, plot_id, metrics)`
- `evaluate_suspects(ctx: AnalysisContext, onset: Onset, model_gap: ModelGap | None = None) -> tuple[list[Suspect], dict[str, PlotSpec]]`
- Covers all 9 suspects (`motor_failure`, `battery_sag`, `estimator_divergence`, `gps_mag`, `vibration_imu`, `link_loss`, `pilot_input`, `offboard_command`, `control_instability`), `after_onset` -> `secondary` downgrade, `not_checked` vs `ruled_out`, and deterministic ranking.

- [ ] Write failing tests in `tests/engine/test_crash_suspects.py` covering all 9 suspects, consequence-after-onset downgrade, oscillation vs single-motor-failure separation, and missing-topic `not_checked` handling.
- [ ] Implement `suspects.py`.
- [ ] Run `ruff check src tests` and `pytest tests/engine/test_crash_suspects.py -q`.
- [ ] Commit.

---

### Task 5: Crash analyzer (`crash/__init__.py`), pipeline registration, and real/SITL log verification

**Files:**
- Create: `src/spectra_flight/engine/analyzers/crash/__init__.py`
- Modify: `src/spectra_flight/engine/analyzers/__init__.py`
- Test: `tests/engine/test_crash.py`, `tests/engine/test_sitl_logs.py`

**Interfaces:**
- `ANALYZER = Analyzer("crash_investigation", "crash", ("*",), CANONICALS, run, MEASURES)` registered in `analyzers.ALL`.
- `MEASURES`: `crash.incident`, `crash.onset_s`, `crash.suspect_count`, `crash.model_residual_ratio` (all `selection="flight"`).
- Emits `crash.status` (`pass`) on clean flights; emits `crash.onset`, `crash.suspect.<key>` (for `strong`/`possible`/`secondary`), `crash.timeline`, `crash.ruled_out`, `crash.overview` + suspect `PlotSpec`s, timeline `events`, and `results.crash`.

- [ ] Write failing tests in `tests/engine/test_crash.py` (clean flight, full end-to-end synthetic crashes with and without `--model`, `reallog` zero false alarms on the 6 normal public logs + kill-switch detection on `e8a25ffb`, and `sitllog` zero false alarms on healthy SIH/Gazebo + `bad_rate_gain`).
- [ ] Implement `crash/__init__.py` and register in `analyzers/__init__.py`.
- [ ] Run `ruff check src tests`, `pytest tests/engine/test_crash.py tests/engine/test_checks.py tests/engine/test_pipeline.py -q`, plus `reallog` and `sitllog` checks.
- [ ] Commit.

---

### Task 6: CLI (`spectra-flight crash` + `analyze` summary) and App (`FindingsPanel` ranked display)

**Files:**
- Modify: `src/spectra_flight/cli.py`
- Modify: `src/spectra_flight/app/findings_panel.py`
- Test: `tests/test_cli.py`, `tests/app/test_findings_panel.py`

**Interfaces:**
- `spectra-flight crash LOG [--model MODEL] [--vehicle VEHICLE] [--mass-kg KG] [--out DIR]` -> prints onset, timeline, ranked suspects with evidence, model counterfactual, ruled-out & not-checked lists; exits 0 on completed report (2 on bad input, 3 on internal error).
- `format_summary` appends a compact **Crash investigation** block when `results.crash["detected"]` is True.
- `FindingsPanel` preserves rank order for `job == "crash"` (`crash.onset`, then `crash.suspect.*` in `results.crash["suspects"]` order, then `crash.timeline`, then `crash.ruled_out`).

- [ ] Write failing tests in `tests/test_cli.py` and `tests/app/test_findings_panel.py`.
- [ ] Implement `cli.py` and `findings_panel.py` updates.
- [ ] Run `ruff check src tests` and `pytest tests/test_cli.py tests/app/test_findings_panel.py -q`.
- [ ] Commit.

---

### Task 7: SITL failure-injection harness, user guide, `README.md`, and final verification

**Files:**
- Modify: `examples/sitl-gate/fly.py`, `examples/sitl-gate/README.md`
- Create: `docs/guide/crash-investigation.md`
- Modify: `README.md`, `docs/design/design.md`, `tests/test_packaging.py`

**Interfaces:**
- `examples/sitl-gate/fly.py --pattern crash --failure motor|battery|gps|rc|kill` using MAVLink `MAV_CMD_INJECT_FAILURE` / kill switch for reproducible PX4 v1.15.4 crash logs.
- User guide `docs/guide/crash-investigation.md` linked via full GitHub URL from `README.md`, verified by `tests/test_packaging.py`.

- [ ] Update `tests/test_packaging.py` to check `crash-investigation.md` and `examples/sitl-gate/fly.py` `--pattern crash`.
- [ ] Implement SITL `--pattern crash`, `docs/guide/crash-investigation.md`, `README.md` link/status update, and `docs/design/design.md` progress note.
- [ ] Run `ruff check src tests`, full CI pytest suite, `reallog`, `sitllog`, and whole-branch fresh code review.
- [ ] Commit.
