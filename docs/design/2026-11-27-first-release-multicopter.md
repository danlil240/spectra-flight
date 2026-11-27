# First release, multicopter (`0.1.0`): design

2026-11-27. The next step in the [main design's](design.md) order of work, after
[validation and export](2026-11-25-validation-export-multicopter.md): "Install by pip,
documentation, a two minute demo video, a post on the PX4 forum." Daniel chose **"2 then 1"**
(fix the pre-release bug list first, then package and ship `0.1.0`) and handed the remaining
scope and design calls to Claude. Every call not already in the main design is Claude's.

## Intent

Put `spectra-flight 0.1.0` in the hands of external PX4 multicopter users so they can
`pip install` it, run it on their own ULogs, and tell us whether the tool is worth expanding
beyond a personal project ([design.md](design.md#L397)).

Before tagging `0.1.0`, close the one reliability defect that would undermine first impressions
on system identification: the model optimizer and block-bootstrap bugs in
`engine/analyzers/model/fit.py` that make `stock-1`'s grades machine-dependent across OpenBLAS
kernels, drop the motor lag on 2 of 3 Gazebo model flights and on `model-stock --holdout-every
4`, and let a fitted parameter fall outside its own 90 % interval (`34d336ff`).

## What was checked first

Read and probed on 2026-11-27 against `main` (`4c6b8a6`), `spike/sitl-logs`, `spike/logs`, and
the sibling Spectra repository (`../Spectra`):

- **Root causes of the model-fit bugs** (probed on `stock-1`, `model-stock --holdout-every 4`,
  `gz-model-2`, `gz-export-model`, and `34d336ff`):
  1. **Floating-point early exit in `_bootstrap` (`fit.py:819-822`).** When more than 5 % of
     resamples reach a stencil edge (`low | high`), `wanted` is set to `3.0 * step` and the
     loop tests `np.all((ratio > 1 / 3) & (ratio < 3))` with `ratio = wanted / step`. In IEEE
     754 arithmetic `(3.0 * x) / x` evaluates to `2.9999999999999996 < 3.0` for many floats,
     breaking out of the loop *while `low | high` is still True*. That single line caused both
     `model-stock --holdout-every 4` (broke on pass 1 with `high = 0.08`; pass 2 finishes with
     `high = 0.0`) and the Ryzen vs i9-12900K OpenBLAS divergence on `stock-1` (1-ULP rounding
     flipped `(3.0 * step) / step` across `3.0` on pass 1).
  2. **Boundary simplex collapse in `_outer_fit` (`fit.py:717`).** Nelder-Mead enforces bounds
     by clipping inside `cost` rather than passing SciPy's native `bounds=`. When vertices
     reflect into `tau_m < 0` or `c < 0`, clipping flattens them onto the `0` plane; because
     `exp(-dt / tau_m)` is flat to all orders at `tau_m = 0+`, the simplex collapses onto
     `tau_m = 0` and cannot escape. On `gz-model-2`, `_outer_fit` stopped at `(tau_d=17.6 ms,
     tau_m=0.0 ms, cost=7.09488)` when `(tau_d=7.9 ms, tau_m=12.0 ms)` has cost `7.03184`
     (0.063 lower). On `gz-export-model`, it stopped at `c = 0.0` (cost `6.23564`) when
     `c = 0.06` has cost `6.23335`. And `_XATOL = 0.01` (`0.1 ms` on `tau_d`) left `34d336ff`
     slightly off its own minimum.
  3. **Spurious interior vertex on a boundary-shifted stencil (`34d336ff`).** At `x_star['tau_m']
     = 0` (`dt = 3.7 ms`), `_STEP_MIN['tau_m'] = 0.2 ms` puts the 3 stencil points at
     `[0, 0.2, 0.4] ms` inside the `exp(-dt / tau_m)` dead zone (`dcost = 0, +1.05e-6,
     +8.94e-5`). Any quadratic through `(0, 0), (1, y1), (2, y2)` with `y2 > 4 * y1` has
     negative slope at `0` and places a fake minimum near `s = 0.5` (`0.098 ms`) for every
     resample, yielding an interval `(9.73e-5, 9.87e-5)` that excludes `val = 0.0`.
  4. **3-pass cap (`_STENCIL_PASSES = 3`).** Starting from `0.5 ms` on `tau_d`, 3 passes cannot
     always finish adapting when `tau_d` and `tau_m` trade off over >5 ms (`gz-model-2` and
     `gz-export-model` both converge cleanly by pass 4 with `low = high = 0`).
- **Spectra wheel readiness.** Sibling `../Spectra` is at `v0.4.2`, which already includes PR
  #197 (`fix-decimated-line-zoom`) and builds `libspectra_embed.so` into Linux wheels
  (`spectra/_lib/`). Windows and macOS wheels do not bundle the embed library yet. This matches
  `design.md`'s Linux-first constraint: `pip install "spectra-flight[app]"` can work out of the
  box on Ubuntu 22.04/24.04 by adding `spectra-plot>=0.4.2; sys_platform == 'linux'` to the
  `app` extra.
- **Packaging and release gaps.**
  - `pyproject.toml` and `src/spectra_flight/__init__.py` duplicate `version = "0.1.0.dev0"`.
  - `tests/app/test_worker.py::test_engine_fingerprint_is_stable_and_only_for_dev_versions`
    assumes the live `__version__` contains `"dev"` and will fail once bumped to `"0.1.0"`.
  - No `LICENSE` file in the repo root (MIT is declared in `pyproject.toml` only).
  - No `authors`, `classifiers`, `keywords`, or `[project.urls]` in `pyproject.toml`.
  - No `.github/workflows/` CI or PyPI release workflows.
  - `examples/sitl-gate/github-workflow.yml` still clones the repo instead of running
    `pip install spectra-flight`.
  - `README.md` is 859 lines / 55 KB of milestone reference text—too dense as a landing page
    and PyPI long description.
  - `cli.py:format_replay` prints the under-3m segment count twice (once under Segments, once
    in Notes).

## Goals

**Part A — Pre-release fixes** (merged and verified before bumping version):
- Fix `_outer_fit` and `_bootstrap` in `engine/analyzers/model/fit.py` so that:
  - `_outer_fit` uses true bounds and escapes flat boundaries (`gz-model-2` finds the interior
    lag minimum; `gz-export-model` finds `c`; `34d336ff` sits at its own minimum).
  - `_bootstrap` never breaks early while any edge flag (`low | high`) is set (unless the step
    is already at the bound half-width), converges across up to 5 passes, and never fabricates
    a non-zero interval excluding `0` on a strictly increasing boundary stencil at `tau_m = 0`.
  - `stock-1`, `model-stock --holdout-every 4`, `gz-model-2`, `gz-export-model`, and `34d336ff`
    all produce stable, honest intervals independent of CPU/OpenBLAS rounding, and the slow
    Monte Carlo calibration suite (`test_model_fit_calibration.py`) still passes.
- Fix the release-readiness test and CLI paper cuts discovered in recon:
  - `test_engine_fingerprint_is_stable_and_only_for_dev_versions` no longer fails on non-dev
    versions.
  - `replay-plan` prints the under-3m count once, not twice.

**Part B — First release (`0.1.0`)**:
- **Single-source packaging & clean `pip install`:** MIT `LICENSE`, Hatch dynamic version from
  `spectra_flight/__init__.py`, complete PyPI metadata, Linux `spectra-plot>=0.4.2` in the
  `app` extra, helpful `SpectraNotFound` message pointing Linux users to
  `pip install "spectra-flight[app]"`, verified wheel/sdist build and clean-venv install test
  covering packaged data files (`checks_default.yaml`, `gazebo_template.sdf`).
- **Automated CI and PyPI release workflows:** `.github/workflows/ci.yml` (lint, unit +
  offscreen app tests across Python 3.10 and 3.12 on Ubuntu and Windows, wheel build + smoke
  test) and `.github/workflows/release.yml` (tag `v*` -> test, build, `twine check`, PyPI
  Trusted Publishing, GitHub Release).
- **Clear user documentation:** concise landing-page `README.md` (~180–220 lines) suitable for
  both GitHub and PyPI, four focused user guides under `docs/guide/` preserving every technical
  detail currently in `README.md`, and `CHANGELOG.md` for `0.1.0`.
- **Launch kit:** shot-by-shot 2-minute demo script, draft PX4 Discuss forum post, and step-by-
  step publish checklist in `docs/release/0.1.0-demo-and-launch.md`.

## Non-goals

- **New analysis features:** drag power curve, vertical drag, crash investigation, fixed-wing,
  VTOL, HTML report, two-log comparison, Sphera or MATLAB/Simulink exporters.
- **Finding or flying a new real-flight closed-loop log.** That requires Daniel's flight or
  Flight Review search; `0.1.0` documents honestly that closed-loop export/replay is proven on
  simulated vehicles (SIH and Gazebo) and invites users to share high-rate logs.
- **Windows or macOS `spectra-plot` wheels.** Follows Spectra's own platform wheel support;
  the CLI works on Linux, Windows, and macOS, while `spectra-flight[app]` works out of the box
  on Linux and from a Spectra source checkout on Windows.
- **Changing `compare` thresholds, Euler-angle coupling, or the ~10 % thrust over-read.** Those
  move every recorded closed-loop number and do not block `0.1.0`.
- **Publishing to PyPI automatically during plan execution.** The agent prepares the workflows,
  verifies the built wheel locally, and stops before tagging/pushing `v0.1.0` so Daniel runs
  the final tag/publish and records the video.

## Anti-goals

- **Hiding a real model-fit failure behind looser tolerances or suppressed caveats.** The
  bootstrap fix must make the optimizer and stencil mathematically sound, never weaken the
  `cut` safeguard or widen acceptance bands to paper over a broken fit.
- **Shipping a broken wheel.** Missing package data (`checks_default.yaml`,
  `gazebo_template.sdf`), broken entry points (`spectra-flight`, `spectra-flight-app`,
  exporters), or a failing test suite once `.dev0` is dropped must be caught in CI and locally.
- **Overselling `0.1.0` in the README or forum post.** State plainly what is proven (SIH and
  Gazebo, multicopters only, Linux-first for the GUI) and what is not yet built.

## Constraints

- Engine never imports the app; ruff clean (`ruff check src tests`); no new runtime dependencies
  for the engine (`numpy`, `scipy`, `pyulog`, `pyyaml` only); Python >= 3.10.
- Existing public contracts stay unchanged: results `SCHEMA_VERSION = 1`, model file
  `version: 2`, validation `version: 1`, replay plan `version: 2`, comparison `version: 2`,
  exit codes 0 / 1 / 2 / 3.
- Employer and export limits from `design.md`: only public PX4 topics, public logs, and
  simulation data in docs, demo script, and forum post; MIT license.
- No private logs or `spike/` artifacts packaged into the wheel or sdist.

## Approaches

Three ways to shape the `0.1.0` milestone were weighed (Claude's calls, per Daniel's "2 then 1"
and "whatever u think"):

1. **Two sequential plans: targeted fit/bootstrap fix, then lean `0.1.0` release (chosen).**
   Plan 1 fixes the three root causes in `fit.py` plus the two tiny CLI/test blockers, verified
   against all synthetic, SIH, Gazebo, public-log, and slow calibration tests. Plan 2 handles
   packaging, CI/release workflows, docs split (`README.md` + `docs/guide/` + `CHANGELOG.md`),
   and the demo/forum launch kit. Clean separation: Part A is pure numerical engineering with
   its own verification gate; Part B is pure release engineering and docs.
2. **Release `0.1.0` immediately without touching `fit.py`.** Fastest, but leaves a known
   machine-dependent test failure (`stock-1` failing on non-AVX-512 CPUs) and broken lag fits
   on 2 of 3 Gazebo runs in the first public release. Rejected by Daniel ("2 then 1").
3. **Broad pre-release polish (fit + real-flight closed-loop + compare thrust/Euler + drag
   power curve).** Weeks of extra work before getting any external feedback, defeating
   `design.md`'s first-release checkpoint.

For the **documentation layout** in Part B:
- **Short landing `README.md` + `docs/guide/*.md` (chosen):** PyPI renders `README.md` verbatim
  as the package page. A 55 KB README buries install instructions and quick start under 800
  lines of validation tables. Moving the deep-dive sections into four focused guides under
  `docs/guide/` (with absolute GitHub links or clean relative links that work on GitHub and
  stay clear on PyPI) keeps all existing accuracy while giving first-time users a 2-minute
  on-ramp.
- **Keep one monolithic `README.md`:** Zero file moves, but poor first impression on GitHub and
  PyPI.

## Part A: Pre-release fixes (`fit.py` + small blockers)

### 1. Outer optimizer (`_outer_fit` in `engine/analyzers/model/fit.py`)
- Pass explicit `bounds` (in scaled coordinates `[(lo/s, hi/s), ...]`) directly to
  `scipy.optimize.minimize(..., method="Nelder-Mead", bounds=...)` instead of relying solely on
  `_clip` inside `cost` (keep `_clip` as a safety guard inside `point`).
- Tighten convergence tolerances from `_XATOL = 0.01`, `_FATOL = 1e-6` to `_XATOL = 1e-3`,
  `_FATOL = 1e-8` (and `maxiter = 300 * len(heavy)`), so `x_star` sits on its true optimum to
  ~0.01 ms rather than stopping 0.1 ms short.
- **Boundary-escape polish:** After Nelder-Mead finishes, if any free heavy coordinate sits at
  its lower or upper bound (within `1e-9`), run one short bounded Powell pass (or restart a
  fresh bounded Nelder-Mead simplex stepped inward by `0.5 * step` along every bound-clamped
  coordinate) from the current best, and keep the lower-cost point. This guarantees that a
  simplex collapsing onto `tau_m = 0` or `c = 0` (as observed on `gz-model-2` and
  `gz-export-model`) always escapes when an interior point has lower cost, while staying at the
  bound when the bound truly is optimal (as in `test_a_coefficient_at_its_bound_in_every_resample_says_so`).

### 2. Block bootstrap (`_bootstrap` in `engine/analyzers/model/fit.py`)
- **Fix the early-exit condition:** Raise `_STENCIL_PASSES` from `3` to `5`. Define
  `max_step = (upper - lower) / 2.0` and `at_edge = low | high`. Track whether any edge-hit
  dimension can still grow: `can_grow = at_edge & (step < max_step * (1.0 - 1e-9))`. Compute
  `wanted = np.clip(2.0 * opt[ok].std(axis=0) * step, floor, max_step)` and
  `wanted = np.where(at_edge, np.minimum(np.maximum(wanted, 3.0 * step), max_step), wanted)`.
  Break early ONLY when `not np.any(can_grow)` AND
  `np.all((wanted >= step * (1.0 / 3.0 + 1e-6)) & (wanted <= step * (3.0 - 1e-6)))` (or
  `attempt == _STENCIL_PASSES - 1`). Never compare `(3.0 * step) / step < 3.0`.
- **Respect the discrete-lag dead zone at `tau_m = 0`:** Compute `dt_max = max(float(np.median(np.diff(f.t))) for f in p.flights if f.n > 1)` (default `0.0`). When `tau_m` is free and `x_star[1] < dt_max`, floor `tau_m`'s bootstrap stencil step at `max(_STEP_MIN["tau_m"], 0.25 * dt_max)` so the stencil never sits entirely inside the `exp(-dt / tau_m) ≈ 0` flat zone.
- **No fabricated interior vertex on a strictly monotone boundary stencil:** When fitting the
  quadratic surrogate for a resample `r` where coordinate `j` has `first[j] == 0.0` (meaning
  `x_star[i]` is at the lower bound `lower[j]`, so stencil levels along axis `j` are
  `0, 1, 2`), check the resample's exact stencil costs along the boundary slice at the other
  coordinates' nearest stencil point (or compare the surrogate's cost at `opt_r` against `opt_r`
  with coordinate `j` snapped to `0.0` when `0 < opt_r[j] < 1.0` and the 1D stencil values
  satisfy `c(0) <= c(1) < c(2)` with `c(2) - c(1) > 3 * (c(1) - c(0))`). Even simpler and
  completely general: for any coordinate `j` where `x_star[i] == lower[j]` (so `lo[j] == 0.0`
  and `first[j] == 0.0`), if the fitted quadratic has `0 < opt[r, j] < 0.5` purely because
  `c(s_j=0) <= c(s_j=1) < c(s_j=2)` (super-quadratic rise from a flat boundary), clamp
  `opt[r, j] = 0.0` when the 1D marginal costs at the other coordinates' rounded optimum are
  monotonically non-decreasing (`c(0) <= c(1) <= c(2)`). This keeps genuine interior optima
  (where `c(1) < c(0)`) untouched while guaranteeing that a parameter truly optimal at `0`
  (like `34d336ff`'s `tau_m = 0`) has `0.0` inside its interval.
- **Verification & record update:** Re-run `pytest` (unit + `reallog` + `sitllog`) AND
  `SPECTRA_FLIGHT_SLOW=1 pytest tests/engine/test_model_fit_calibration.py`. Update any
  pinned `sitllog` assertions that were previously pinned around the broken behavior (e.g.,
  `gz-model-2` / `gz-export-model` now determining lag, `model-stock --holdout-every 4`
  determining lag), and append a dated closure note to
  `docs/design/2026-11-25-validation-export-multicopter-record.md`.

### 3. Two small pre-release fixes
- `tests/app/test_worker.py`: in `test_engine_fingerprint_is_stable_and_only_for_dev_versions`,
  monkeypatch `worker_module.__version__` to `"0.1.0.dev0"` before asserting the 12-char hex
  fingerprint, then to `"1.2.3"` before asserting `""`.
- `src/spectra_flight/cli.py`: in `format_replay`, remove the duplicate `"N of M segments go
  under ..."` line under `Segments` (keep it once under `Notes`, where `plan.notes` already
  carries it).

## Part B: First release (`0.1.0`)

### 1. Packaging (`pyproject.toml`, `LICENSE`, `spectra_loader.py`)
- Add root `LICENSE` (standard MIT text, `Copyright (c) 2026 Daniel Lilintal`).
- In `pyproject.toml`:
  - `dynamic = ["version"]` with `[tool.hatch.version] path = "src/spectra_flight/__init__.py"`.
  - Add `authors`, `keywords`, `classifiers`, and `[project.urls]` (`Homepage`, `Repository`,
    `Issues`, `Documentation`, `Changelog`).
  - Update `app` optional dependency to:
    ```toml
    app = [
        "PySide6>=6.6",
        "flatbuffers",
        "spectra-plot>=0.4.2; sys_platform == 'linux'",
    ]
    ```
  - Add `sdist` include/exclude rules (`[tool.hatch.build.targets.sdist]`) so `spike/`,
    `graphify-out/`, `*.ulg`, and stray local files are never bundled into the source tarball
    (`include = ["src/", "tests/", "examples/", "docs/guide/", "README.md", "LICENSE",
    "CHANGELOG.md", "pyproject.toml"]`).
  - Verify `[tool.hatch.build.targets.wheel]` bundles `checks_default.yaml` and
    `gazebo_template.sdf` (Hatch includes all files under `src/spectra_flight` by default;
    verify with a test and `python -m build`).
- In `src/spectra_flight/app/spectra_loader.py`: update the `SpectraNotFound` message so it
  tells Linux users `pip install "spectra-flight[app]"` first, and mentions `SPECTRA_ROOT` /
  `SPECTRA_EMBED_LIB` for source checkouts (Windows/macOS or development).
- Update `examples/sitl-gate/github-workflow.yml` to `pip install spectra-flight` (removing the
  now-obsolete "not on PyPI" comment and second checkout step).
- Bump `src/spectra_flight/__init__.py` `__version__ = "0.1.0"` as the final code step of Plan
  2 once all tests pass.

### 2. CI and Release GitHub Actions
- `.github/workflows/ci.yml`:
  - Triggers: `push` to `main`, `pull_request`.
  - Job `lint`: `ubuntu-24.04`, Python 3.12, `ruff check src tests`.
  - Job `test`: matrix `ubuntu-24.04` (Python 3.10, 3.12) + `windows-latest` (Python 3.12);
    installs `.[app,dev]` (with `QT_QPA_PLATFORM=offscreen` on Linux, `xvfb-run` not needed for
    non-GUI tests; on Linux with `spectra-plot` wheel installed, verify whether headless Vulkan
    or offscreen Qt skips `gui` cleanly—run `pytest -m "not gui"` on CI runners without a GPU
    so CI is deterministic and fast).
  - Job `package`: builds sdist + wheel with `python -m build`, runs `twine check dist/*`,
    installs the built wheel into a fresh venv outside the repo, and runs `spectra-flight
    --version`, `spectra-flight measures`, and `spectra-flight export --list`.
- `.github/workflows/release.yml`:
  - Trigger: `push` tag `v*`.
  - Verifies the git tag matches `spectra_flight.__version__` (`v0.1.0` == `0.1.0`).
  - Runs lint + tests + `python -m build` + `twine check dist/*`.
  - Publishes to PyPI via `pypa/gh-action-pypi-publish@release/v1` (Trusted Publishing,
    `permissions: id-token: write`).
  - Creates a GitHub Release attaching the sdist and wheel, using the matching section of
    `CHANGELOG.md`.

### 3. Documentation restructuring
- **`README.md` (~180–220 lines):**
  - Title, 2-sentence pitch, badges (CI, PyPI, Python 3.10+, MIT).
  - What it does (bullet list of the 5 multicopter workflows: summary & tuning, YAML check
    files & CI gate, drag & EKF2 proposals, physical vehicle model + hold-out validation,
    PX4 SIH & Gazebo export + closed-loop replay).
  - Quick start: `pip install spectra-flight` (CLI, all OSes) and
    `pip install "spectra-flight[app]"` (desktop app, Linux out of the box; Windows/macOS from
    Spectra source). Three concrete copy-paste commands (`analyze`, `spectra-flight-app`,
    `model -> validate -> export`).
  - Links to the four guides in `docs/guide/`:
    - [Getting started & logging](docs/guide/getting-started.md) (install, `SDLOG_PROFILE`,
      CLI commands, exit codes, desktop app walkthrough)
    - [Check files & CI gates](docs/guide/checks-and-ci.md) (YAML format, `when` clauses,
      `min_duration_s`, `examples/pipeline`, `examples/sitl-gate`)
    - [Drag & vehicle model](docs/guide/drag-and-model.md) (vehicle data file, EKF2 drag fit,
      multicopter physical model, closed-loop IV, hold-out validation)
    - [Export, replay & compare](docs/guide/export-and-replay.md) (SIH & Gazebo exports,
      manifests, nominal mass, `replay-plan`, `compare`, custom exporter plug-ins)
  - Honest "Current status & known limits" section (multicopters only; closed-loop proven on
    SIH and Gazebo, real-flight closed-loop pending a high-rate quadrotor log; next up: crash
    investigation, fixed-wing, VTOL).
  - Development setup + MIT license link.
  - Note: PyPI does not resolve relative Markdown links to repo files, so `README.md` uses full
    GitHub URLs (`https://github.com/danlil240/spectra-flight/blob/main/...`) for links to
    `docs/guide/...` and `examples/...` so every link works on both GitHub and PyPI.
- **`CHANGELOG.md`:** Keep a Changelog format with `[0.1.0] - 2026-11-27` summarizing every
  capability shipped in the first release.

### 4. Demo script, PX4 forum post & launch checklist
- **`docs/release/0.1.0-demo-and-launch.md`:**
  - **2-minute demo video script** (timed 0:00 to 2:00, exact commands, exact windows/zooms,
    narration beats, using only public/SITL logs—no private data):
    - 0:00–0:20: Problem & CLI `spectra-flight analyze` + YAML check failing a bad gain.
    - 0:20–0:55: Desktop app (`spectra-flight-app`) — findings list, click finding -> Spectra
      plots jump to window, smooth linked zoom on high-rate log, timeline & signal browser.
    - 0:55–1:30: Drag EKF2 proposals + `spectra-flight model` + hold-out `validate` grades.
    - 1:30–2:00: `spectra-flight export --to gazebo` manifest + `compare` real vs simulated
      replay, closing with `pip install spectra-flight`.
  - **PX4 Discuss forum post draft** (plain engineering tone matching Daniel's writing style:
    what problem it solves, 2-min demo link placeholder, `pip install`, what's proven vs what's
    not yet built, explicit ask for high-rate multicopter logs and feedback).
  - **Manual launch checklist** (configure PyPI Trusted Publisher for `danlil240/spectra-flight`,
    TestPyPI dry-run check, verify Linux install in a clean Ubuntu Docker container or VM,
    record 2-min demo, `git tag -a v0.1.0`, push tag, post to PX4 Discuss).

## Left to the builder

- Exact wording of the four user guides (migrated faithfully from current `README.md`, with no
  technical detail silently dropped).
- Exact Powell / bounded-Nelder-Mead restart parameters in `_outer_fit` as long as all unit,
  `sitllog`, `reallog`, and `SPECTRA_FLIGHT_SLOW=1` calibration tests pass within the existing
  time budget.
- Exact GitHub Actions step details (caching pip, artifact names) within the standard PyPA
  Trusted Publishing pattern.
