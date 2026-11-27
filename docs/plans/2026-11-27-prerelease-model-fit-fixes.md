# Pre-release fixes (model optimizer, bootstrap, and release blockers) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Fix the model-fit outer optimizer and block-bootstrap bugs in `engine/analyzers/model/fit.py` (making `stock-1`, `model-stock --holdout-every 4`, Gazebo model flights, and `34d336ff` produce stable, CPU-independent intervals) plus the two small release blockers in `test_worker.py` and `cli.py`.

**Architecture:** All numerical fixes live inside `src/spectra_flight/engine/analyzers/model/fit.py` (`_outer_fit` and `_bootstrap`) without changing the public `ModelFit` contract, the results schema, or the model file schema. Two tiny standalone fixes clean up `test_worker.py`'s dev-version assumption (which breaks once `0.1.0` drops `.dev0`) and `format_replay`'s duplicate under-3m line.

**Tech Stack:** Python >= 3.10, NumPy, SciPy (`scipy.optimize.minimize` with native `bounds`), pytest, ruff.

**Spec:** `docs/design/2026-11-27-first-release-multicopter.md` (Part A). Builds on `docs/design/2026-11-22-vehicle-model-multicopter.md` and `docs/design/2026-11-25-validation-export-multicopter-record.md`.

## Global Constraints

- Engine never imports the app; no new dependencies; `ruff check src tests` clean.
- Public contracts unchanged: `ModelFit` fields, `SCHEMA_VERSION = 1`, model file `version: 2`, `GRADE_ERROR`, `GRADE_BIAS_PCT`, and exit codes 0 / 1 / 2 / 3 stay untouched.
- Never weaken the `cut` safeguard (`_AT_REACH = 0.05`, widening to bounds when >5 % of resamples still hit the stencil edge after all passes) or loosen acceptance tolerances in `test_model_fit.py`, `test_model_fit_calibration.py`, or `test_sitl_logs.py`.
- All existing synthetic, `reallog`, `sitllog`, and slow calibration (`SPECTRA_FLIGHT_SLOW=1`) tests must pass.

## Review Focus

1. **Floating-point early exit on `3.0 * step`:** `(3.0 * step) / step` evaluating to `2.9999999999999996 < 3.0` must never terminate `_bootstrap` while `low | high` is still True (Task 2).
2. **True boundary optimum stays at the bound:** fixing `_outer_fit` to escape collapsed boundary planes must NOT pull a parameter off `0` when `0` is genuinely optimal (e.g., `volt_exp = -1.0` keeps `c = 0.0`, `intervals["c"] == (0.0, 0.0)`, `at_bound["c"]` set) (Task 1, Task 2).
3. **Zero-lag boundary interval never excludes `0`:** when `x_star["tau_m"] == 0.0` sits at the lower bound of a super-quadratic discrete-lag surface (`exp(-dt / tau_m)`), the 90 % interval must include `0.0` rather than fabricating `(9.7e-5, 9.9e-5)` (Task 2).
4. **Slow calibration holds:** fixing `_outer_fit` and `_bootstrap` must keep the quadratic surrogate accurate against exact Nelder-Mead (`corr > 0.99`, `std` within 15 %) and preserve Monte Carlo coverage across 20 noise seeds (Task 4).
5. **Non-dev version test safety:** bumping `__version__` to `"0.1.0"` must not break `tests/app/test_worker.py::test_engine_fingerprint_is_stable_and_only_for_dev_versions` (Task 3).

---

### Task 1: Bounded outer optimizer with boundary-escape polish (`_outer_fit`)

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/model/fit.py:124-131`, `src/spectra_flight/engine/analyzers/model/fit.py:689-721`
- Test: `tests/engine/test_model_fit.py`

**Interfaces:**
- Consumes: `_Problem.solve`, `_Problem.cost`, `_Problem.best_a`, `BOUNDS`, `_OUTER`, `_GRID`, `_SCALE`, `_clip` in `fit.py`.
- Produces: `_outer_fit(p: _Problem, x0: np.ndarray, free: list[int]) -> np.ndarray` (same signature; tighter `_XATOL = 1e-3`, `_FATOL = 1e-8`; SciPy bounded Nelder-Mead plus a single boundary-escape pass when any free heavy coordinate finishes on a bound).

- [ ] **Step 1: Write failing tests in `tests/engine/test_model_fit.py`**

Add two unit tests:
- `test_outer_fit_escapes_collapsed_boundary_plane`: construct a synthetic flight with `tau_d = 0.0`, `tau_m = 0.02`, `volt_exp = 0.0` (`duration_s = 120.0`), verify `_outer_fit` (and `fit_model(..., bootstrap=0)`) recovers `tau_m` within `0.005 s` of `0.02` and `lag_total` within `0.005 s`, and that no point on a small inward perturbation (`tau_m +/- 0.002`, `tau_d +/- 0.002`) has a cost lower than `p.cost(p.solve(x_star)) - 1e-6`.
- `test_outer_fit_keeps_genuine_boundary_optimum` (**Review Focus 2**): on `flight(volt_exp=-1.0, duration_s=120.0)`, `fit_model(..., bootstrap=0)` keeps `values["c"] == 0.0` and `values["tau_d"]`, `values["tau_m"]` within `0.005 s` of truth.

- [ ] **Step 2: Run targeted tests**

Run: `.venv\Scripts\python -m pytest tests/engine/test_model_fit.py -k "escapes_collapsed or genuine_boundary" -v`
Expected: verify new tests run (and note whether the first catches boundary stall or establishes the invariant).

- [ ] **Step 3: Update `_outer_fit` in `src/spectra_flight/engine/analyzers/model/fit.py`**

1. Tighten `_XATOL = 1e-3` and `_FATOL = 1e-8` (lines 126–127).
2. In `_outer_fit`:
   - Compute scaled bounds `bounds = [(BOUNDS[_OUTER[i]][0] / s, BOUNDS[_OUTER[i]][1] / s) for i, s in zip(heavy, scale, strict=True)]`.
   - Pass `bounds=bounds` to `minimize(cost, best, method="Nelder-Mead", bounds=bounds, options={..., "maxiter": 300 * len(heavy)})`, clipping the initial simplex vertices into `bounds`.
   - **Boundary-escape polish:** after the first Nelder-Mead finishes at `z_best`, check whether any coordinate `j` of `z_best` sits within `1e-9` of `bounds[j][0]` or `bounds[j][1]`. If so, build a fresh bounded simplex from `z_best` stepping inward by `0.5 * steps[j]` on any bound-clamped coordinate (and `+0.25 * steps[j]` clipped into `bounds` on interior coordinates) and run one more bounded Nelder-Mead pass (`maxiter = 150 * len(heavy)`), keeping whichever point has strictly lower cost.

- [ ] **Step 4: Run unit tests**

Run: `.venv\Scripts\python -m pytest tests/engine/test_model_fit.py -v`
Expected: all tests pass, including `test_a_coefficient_at_its_bound_in_every_resample_says_so` and the two new tests.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/analyzers/model/fit.py tests/engine/test_model_fit.py
git commit -m "Model fit: bounded Nelder-Mead with boundary-escape polish in _outer_fit"
```

---

### Task 2: Fix `_bootstrap` floating-point early exit, pass cap, and zero-lag boundary stencil

**Files:**
- Modify: `src/spectra_flight/engine/analyzers/model/fit.py:128-135`, `src/spectra_flight/engine/analyzers/model/fit.py:780-832`
- Test: `tests/engine/test_model_fit.py`

**Interfaces:**
- Consumes: `_outer_fit` (Task 1), `_stencil`, `_basis`, `_quadratic_minimum`, `BOUNDS`, `_OUTER`, `_STEP0`, `_STEP_MIN`, `_AT_REACH`.
- Produces: `_bootstrap(p: _Problem, x_star: np.ndarray, free: list[int], weights: np.ndarray, keys: list[str]) -> tuple[dict[str, np.ndarray], dict[str, tuple[bool, bool]]]` (same signature; `_STENCIL_PASSES = 5`; exact edge-growth check; discrete-lag step floor near `tau_m = 0`; monotone boundary clamp).

- [ ] **Step 1: Write failing tests in `tests/engine/test_model_fit.py`**

Add three unit tests:
- `test_bootstrap_never_exits_early_while_edge_flag_is_set` (**Review Focus 1**): monkeypatch `_STEP0["tau_d"]` to `0.0017314` (a float where `(3.0 * x) / x < 3.0` in IEEE 754 — assert `(3.0 * step0) / step0 < 3.0` in the test itself!) with `_STENCIL_PASSES = 5` and a small initial step on `default_flight`: verify `_bootstrap` takes another pass instead of stopping with `cut` set, returning `cut == {}`.
- `test_bootstrap_at_zero_tau_m_includes_zero_in_interval` (**Review Focus 3**): construct a synthetic flight with `tau_d = 0.02`, `tau_m = 0.0` (`duration_s = 120.0`), run `fit_model(..., bootstrap=60, seed=0)`: assert `fit.values["tau_m"] == pytest.approx(0.0, abs=0.002)`, `lo <= fit.values["tau_m"] <= hi`, and when `fit.values["tau_m"] == 0.0`, `fit.intervals["tau_m"][0] == 0.0` (never a fabricated positive lower bound).
- `test_bootstrap_cut_safeguard_still_fires_when_passes_exhausted`: confirm existing `test_resamples_cut_short_by_the_search_widen_the_interval_to_the_bound` still passes unchanged (`_STENCIL_PASSES = 1` still widens to bounds and sets `notes`).

- [ ] **Step 2: Run targeted tests to verify failure**

Run: `.venv\Scripts\python -m pytest tests/engine/test_model_fit.py -k "exits_early or zero_tau_m" -v`
Expected: at least `test_bootstrap_never_exits_early_while_edge_flag_is_set` and/or `test_bootstrap_at_zero_tau_m_includes_zero_in_interval` FAIL on current code.

- [ ] **Step 3: Implement the three fixes in `_bootstrap` (`src/spectra_flight/engine/analyzers/model/fit.py`)**

1. Set `_STENCIL_PASSES = 5` (line 130).
2. Compute `max_step = (upper - lower) / 2.0`.
3. **Discrete-lag step floor near `tau_m = 0`:** compute `dt_max = max((float(np.median(np.diff(f.t))) for f in p.flights if f.n > 1), default=0.0)`. If index `1` (`tau_m`) is in `free` at position `j_m` and `x_star[1] < dt_max`, raise `floor[j_m] = max(floor[j_m], 0.25 * dt_max)` so the stencil never collapses into the `exp(-dt / tau_m) ≈ 0` dead zone.
4. **Fix early exit (Review Focus 1):**
   ```python
   at_edge = low | high
   can_grow = at_edge & (step < max_step * (1.0 - 1e-9))
   wanted = np.clip(2.0 * opt[ok].std(axis=0) * step, floor, max_step)
   wanted = np.where(at_edge, np.minimum(np.maximum(wanted, 3.0 * step), max_step), wanted)
   settled = np.all((wanted >= step * (1.0 / 3.0 + 1e-6)) & (wanted <= step * (3.0 - 1e-6)))
   if attempt == _STENCIL_PASSES - 1 or (not np.any(can_grow) and settled):
       break
   step = wanted
   ```
5. **Monotone lower-boundary clamp (Review Focus 3):** right after computing `opt[ok]` on each pass, for each dimension `j` where `x_star[free[j]] <= lower[j] + 1e-12` (so `first[j] == 0.0` and stencil levels along `j` are `0, 1, 2`): reshape `costs[ok]` along the `3^d` grid (matching `itertools.product` order in `_stencil`), and for any resample `r` whose `0.0 < opt[r, j] < 1.0`, inspect the 3-point 1D slice `(c0, c1, c2)` along axis `j` at the nearest integer stencil coordinates of the other axes (`np.clip(np.round(opt[r, k] - first[k]), 0, 2)` for `k != j`). Whenever `c0 <= c1 <= c2` (strictly non-decreasing away from the lower bound, meaning the interior minimum is purely an artifact of fitting a parabola to a super-quadratic rise), set `opt[r, j] = 0.0`.

- [ ] **Step 4: Run unit tests**

Run: `.venv\Scripts\python -m pytest tests/engine/test_model_fit.py tests/engine/test_model_grade.py tests/engine/test_model.py -v`
Expected: all pass.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/engine/analyzers/model/fit.py tests/engine/test_model_fit.py
git commit -m "Model fit: fix bootstrap early-exit rounding, pass cap, and zero-lag boundary stencil"
```

---

### Task 3: Fix dev-version test assumption and duplicate `replay-plan` line

**Files:**
- Modify: `tests/app/test_worker.py:249-260`
- Modify: `src/spectra_flight/cli.py:613-637`
- Test: `tests/app/test_worker.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: `worker.engine_fingerprint`, `cli.format_replay`.
- Produces: `test_engine_fingerprint_is_stable_and_only_for_dev_versions` independent of the live `__version__` string; `format_replay` printing the under-3m note once (under `Notes`, not duplicated under `Segments`).

- [ ] **Step 1: Write / update failing tests**

1. In `tests/app/test_worker.py::test_engine_fingerprint_is_stable_and_only_for_dev_versions` (**Review Focus 5**): monkeypatch `worker_module.__version__` to `"0.1.0.dev0"` before computing `first`, assert `len(first) == 12`, then monkeypatch to `"0.1.0"` and assert `""`, restoring and clearing the cache in `finally`.
2. In `tests/test_cli.py`: locate the test around line 1096 (`test_replay_plan_...` asserting `"2 of 7 segments go under the fit's 3 m: their thrust is not judged"`). Update it to assert that `"segments go under"` appears **exactly once** in stdout (`text.count("segments go under") == 1`) under `Notes` (`"2 of 7 segments go under 3 m: their thrust is not judged"`).

- [ ] **Step 2: Run targeted tests**

Run: `.venv\Scripts\python -m pytest tests/app/test_worker.py::test_engine_fingerprint_is_stable_and_only_for_dev_versions tests/test_cli.py -k "replay_plan" -v`
Expected: `test_cli.py` FAILS because `"segments go under"` currently prints twice.

- [ ] **Step 3: Edit `src/spectra_flight/cli.py:613-637`**

In `format_replay`, remove the duplicate `under` calculation and the `lines += [f"  {under} of {len(plan.segments)} segments go under the fit's ..."]` line under `Segments` (keeping `plan.notes`, which already carries `"N of M segments go under 3 m: their thrust is not judged"` whenever `under > 0`). Update `format_replay`'s docstring accordingly.

- [ ] **Step 4: Run targeted tests**

Run: `.venv\Scripts\python -m pytest tests/app/test_worker.py tests/test_cli.py -v`
Expected: all pass.

- [ ] **Step 5: Commit**

```bash
git add src/spectra_flight/cli.py tests/app/test_worker.py tests/test_cli.py
git commit -m "CLI & tests: drop duplicate replay-plan height note; decouple fingerprint test from live version"
```

---

### Task 4: Full verification on SIH, Gazebo, public logs, and slow calibration + update record

**Files:**
- Modify: `tests/engine/test_sitl_logs.py` (add regression tests for `model-stock --holdout-every 4` and `gz-model-2` / `gz-export-model` determining lag; check if any pinned Gazebo bounds improve)
- Modify: `tests/engine/test_model.py` (add `reallog` assertion that `34d336ff`'s `lag_total` and `tau_m` values lie inside their own intervals)
- Modify: `docs/design/2026-11-25-validation-export-multicopter-record.md` (append a short dated closure note under "Open: the fit and validation" recording the fix and updated numbers)

**Interfaces:**
- Consumes: Tasks 1–3, kept logs in `spike/sitl-logs/` and `spike/logs/`.
- Produces: verified `sitllog`, `reallog`, unit, and slow calibration (`SPECTRA_FLIGHT_SLOW=1`) suites all passing, plus updated record numbers.

- [ ] **Step 1: Run the slow calibration suite (**Review Focus 4**)**

Run: `$env:SPECTRA_FLIGHT_SLOW="1"; .venv\Scripts\python -m pytest tests/engine/test_model_fit_calibration.py -v -s`
Expected: BOTH `test_the_quadratic_search_matches_nelder_mead_on_every_resample` and `test_intervals_against_a_monte_carlo_over_noise_seeds` PASS.

- [ ] **Step 2: Run the full suite including `sitllog` and `reallog`**

Run: `.venv\Scripts\python -m pytest -q`
Expected: check every `sitllog` and `reallog` test. Inspect the fitted models on `stock-1`, `model-stock --holdout-every 4`, `gz-model-2`, `gz-export-model`, and `34d336ff`.

- [ ] **Step 3: Add regression tests pinning the fixed cases**

1. In `tests/engine/test_sitl_logs.py`:
   - `test_model_stock_every_4_determines_the_lag`: `spectra-flight model model-stock --vehicle sih-stock.yaml --holdout-every 4` determines `lag_total` within `10 ms` of SIH's `47.97 ms` (no `"edge"` caveat in `note`).
   - `test_gazebo_model_runs_determine_the_lag`: both `gz-model-2` and `gz-export-model` determine `lag_total` (not `None`), with `gz-model-2` in `[0.012, 0.030] s` and `gz-export-model` within `10 ms` of the export's `23.15 ms`.
2. In `tests/engine/test_model.py` (marked `reallog`):
   - `test_public_octorotor_lag_lies_inside_its_interval`: on `34d336ff`, every finite coefficient with a finite interval satisfies `lo <= value <= hi` (with `1e-12` tolerance for floating rounding).
3. Update `docs/design/2026-11-25-validation-export-multicopter-record.md` under `"The bootstrap's edge on the delay"` with a `2026-11-27` closure note recording the three root causes and the new measured numbers.

- [ ] **Step 4: Run ruff and the full test suite**

Run: `.venv\Scripts\python -m ruff check src tests && .venv\Scripts\python -m pytest -q`
Expected: 0 ruff issues, all tests pass.

- [ ] **Step 5: Commit**

```bash
git add tests/engine/test_sitl_logs.py tests/engine/test_model.py docs/design/2026-11-25-validation-export-multicopter-record.md
git commit -m "Model fit: pin fixed bootstrap/optimizer cases on SIH, Gazebo, and public logs"
```
