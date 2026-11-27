# First release, multicopter (`0.1.0`) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Package `spectra-flight 0.1.0` for clean `pip install` (CLI everywhere, desktop app out of the box on Linux via `spectra-plot>=0.4.2`), add GitHub Actions CI and PyPI Trusted Publishing workflows, restructure user documentation (`README.md`, `docs/guide/`, `CHANGELOG.md`), and prepare the 2-minute demo script and PX4 forum launch post.

**Architecture:** Packaging uses Hatchling with dynamic versioning from `src/spectra_flight/__init__.py` as the single source of truth, strict sdist includes so `spike/` and local artifacts never leak into releases, and a platform-marked `spectra-plot>=0.4.2` dependency in the `[app]` extra for Linux. Documentation splits the 55 KB `README.md` into a concise landing page (with full GitHub links so PyPI renders cleanly) plus four focused user guides under `docs/guide/`.

**Tech Stack:** Python >= 3.10, Hatchling, `build`, `twine`, GitHub Actions, PyPI Trusted Publishing (`pypa/gh-action-pypi-publish@release/v1`), pytest, ruff.

**Spec:** `docs/design/2026-11-27-first-release-multicopter.md` (Part B). Requires Plan 1 (`docs/plans/2026-11-27-prerelease-model-fit-fixes.md`) merged on `main`.

## Global Constraints

- Engine never imports the app; no new runtime dependencies for the engine (`numpy`, `scipy`, `pyulog`, `pyyaml` only); Python >= 3.10.
- `ruff check src tests` clean; all existing unit, app, `reallog`, and `sitllog` tests pass.
- No private logs, employer data, or `spike/` artifacts packaged in the wheel or sdist, or referenced in user docs, demo script, or forum post.
- License is MIT (`Copyright (c) 2026 Daniel Lilintal`).
- Do **not** tag, push tags, or upload to PyPI during execution of this plan; leave the repo verified and ready for Daniel's final tag/publish step.

## Review Focus

1. **Packaged data files work from an installed wheel outside the repo:** `checks_default.yaml` and `gazebo_template.sdf` must be present in the built wheel and loadable when running `spectra-flight` from an unrelated working directory (`tmp_path`) (Task 1, Task 5).
2. **Sdist hygiene:** `spike/`, `graphify-out/`, `.claude/`, `.superpowers/`, `*.ulg`, and stray root `*.txt` files must NOT appear inside the built `.tar.gz` sdist (Task 1, Task 5).
3. **Version single source of truth:** `pyproject.toml`, `spectra_flight.__version__`, `spectra-flight --version`, and the built wheel's `METADATA` must all agree on `0.1.0`, and `test_worker.py` must pass at `0.1.0` (no `"dev"` in version) (Task 1, Task 5).
4. **Helpful `SpectraNotFound` guidance across platforms:** on Linux without `spectra-plot`, the error recommends `pip install "spectra-flight[app]"`; on Windows/macOS or source setups it still lists `SPECTRA_ROOT`, `SPECTRA_EMBED_LIB`, and every searched path (Task 1).
5. **Broken links or stale install instructions on PyPI/GitHub:** every link in `README.md` uses a valid full GitHub URL (so PyPI doesn't break relative paths), every guide in `docs/guide/` exists and covers its migrated topics without losing technical accuracy, and `examples/sitl-gate/github-workflow.yml` uses `pip install spectra-flight` (Task 3, Task 4).

---

### Task 1: Packaging metadata, `LICENSE`, Hatch dynamic version, and `spectra_loader` message

**Files:**
- Create: `LICENSE`
- Modify: `pyproject.toml`
- Modify: `src/spectra_flight/app/spectra_loader.py:53-75`
- Modify: `examples/sitl-gate/github-workflow.yml`
- Test: `tests/app/test_spectra_loader.py`, `tests/test_packaging.py` (new)

**Interfaces:**
- Consumes: `spectra_flight.__version__` (`src/spectra_flight/__init__.py`).
- Produces:
  - Root MIT `LICENSE` file.
  - `pyproject.toml` with `dynamic = ["version"]`, `[tool.hatch.version] path = "src/spectra_flight/__init__.py"`, `license = { text = "MIT" }` (with root `LICENSE` packaged in both wheel and sdist), `authors`, `keywords`, `classifiers`, `[project.urls]`, `app = ["PySide6>=6.6", "flatbuffers", "spectra-plot>=0.4.2; sys_platform == 'linux'"]`, and `[tool.hatch.build.targets.sdist]` explicit `include` list.
  - Updated `SpectraNotFound` message in `spectra_loader.py` mentioning `pip install "spectra-flight[app]"` (Linux) alongside `SPECTRA_ROOT` and `SPECTRA_EMBED_LIB`.

- [ ] **Step 1: Write failing tests**

1. Create `tests/test_packaging.py` with:
   - `test_license_and_pyproject_metadata`: parses `pyproject.toml` via `tomllib`, asserts `LICENSE` exists and contains `"MIT License"` and `"Daniel Lilintal"`; asserts `"version"` in `project["dynamic"]`, `tool.hatch.version.path == "src/spectra_flight/__init__.py"`, `project["urls"]["Repository"] == "https://github.com/danlil240/spectra-flight"`, `"spectra-plot>=0.4.2; sys_platform == 'linux'"` in `project["optional-dependencies"]["app"]`, and `sdist` `include` excludes `spike`.
   - `test_packaged_data_files_load_via_importlib_resources` (**Review Focus 1**): verifies `importlib.resources.files("spectra_flight.engine").joinpath("checks_default.yaml").is_file()` and `importlib.resources.files("spectra_flight.engine.export").joinpath("gazebo_template.sdf").is_file()`.
   - `test_sitl_gate_workflow_uses_pip_install`: reads `examples/sitl-gate/github-workflow.yml` and asserts `"pip install spectra-flight"` is present and `"danlil240/spectra-flight"` clone step is removed.
2. Extend `tests/app/test_spectra_loader.py::test_missing_spectra_lists_every_place_and_how_to_fix` (**Review Focus 4**): assert `'pip install "spectra-flight[app]"'` (or `spectra-flight[app]`) appears in the `SpectraNotFound` message alongside `SPECTRA_ROOT` and `importable 'spectra'`.

- [ ] **Step 2: Run targeted tests to verify failure**

Run: `.venv\Scripts\python -m pytest tests/test_packaging.py tests/app/test_spectra_loader.py -v`
Expected: FAIL on missing `LICENSE`, missing metadata, old workflow, and missing `spectra-flight[app]` hint.

- [ ] **Step 3: Implement packaging files and `spectra_loader.py` update**

1. Create `LICENSE` with standard MIT license text (`Copyright (c) 2026 Daniel Lilintal`).
2. Update `pyproject.toml`:
   - Replace `version = "0.1.0.dev0"` with `dynamic = ["version"]` and add:
     ```toml
     [tool.hatch.version]
     path = "src/spectra_flight/__init__.py"
     ```
   - Keep `license = { text = "MIT" }` (Hatchling bundles root `LICENSE` into `dist-info/licenses/` automatically and `sdist.include` keeps it in the tarball, passing `twine check` across all versions), and add `authors = [{ name = "Daniel Lilintal" }]`, `keywords = ["px4", "ulog", "drone", "multicopter", "flight-analysis", "system-identification", "gazebo", "pid-tuning"]`, classifiers (`Development Status :: 3 - Alpha`, `Intended Audience :: Developers`, `Intended Audience :: Science/Research`, `License :: OSI Approved :: MIT License`, `Programming Language :: Python :: 3`, `Programming Language :: Python :: 3.10`, `3.11`, `3.12`, `3.13`, `Topic :: Scientific/Engineering`).
   - Add `[project.urls]` (`Homepage`, `Repository`, `Issues`, `Documentation`, `Changelog`).
   - Update `app` extra to `["PySide6>=6.6", "flatbuffers", "spectra-plot>=0.4.2; sys_platform == 'linux'"]` (keep a brief comment noting Linux wheels bundle `libspectra_embed.so`, while Windows/macOS use `SPECTRA_ROOT`).
   - Add `[tool.hatch.build.targets.sdist]` with `include = ["src/", "tests/", "examples/", "docs/guide/", "README.md", "LICENSE", "CHANGELOG.md", "pyproject.toml"]` (**Review Focus 2**).
3. Update `SpectraNotFound` message in `src/spectra_flight/app/spectra_loader.py` to mention `On Linux: pip install "spectra-flight[app]". On Windows/macOS or from source: set SPECTRA_ROOT ... (and optionally SPECTRA_EMBED_LIB ...)`.
4. Update `examples/sitl-gate/github-workflow.yml` to `run: pip install spectra-flight` (removing the obsolete comment and second checkout step).

- [ ] **Step 4: Run tests and ruff**

Run: `.venv\Scripts\python -m ruff check src tests && .venv\Scripts\python -m pytest tests/test_packaging.py tests/app/test_spectra_loader.py -v`
Expected: all pass, 0 ruff issues.

- [ ] **Step 5: Commit**

```bash
git add LICENSE pyproject.toml src/spectra_flight/app/spectra_loader.py examples/sitl-gate/github-workflow.yml tests/test_packaging.py tests/app/test_spectra_loader.py
git commit -m "Packaging: MIT LICENSE, Hatch dynamic version, PyPI metadata, Linux spectra-plot extra"
```

---

### Task 2: GitHub Actions CI and PyPI Release workflows

**Files:**
- Create: `.github/workflows/ci.yml`
- Create: `.github/workflows/release.yml`
- Test: `tests/test_packaging.py`

**Interfaces:**
- Consumes: `pyproject.toml`, `CHANGELOG.md` (Task 3), `src/spectra_flight/__init__.py`.
- Produces:
  - `.github/workflows/ci.yml`: lint (`ruff check src tests`), test matrix (`ubuntu-24.04` Python 3.10 & 3.12, `windows-latest` Python 3.12, `pytest -m "not gui and not reallog and not sitllog and not slow"` with `QT_QPA_PLATFORM=offscreen`), and package build + `twine check` + clean-venv wheel smoke test (`spectra-flight --version`, `spectra-flight measures`, `spectra-flight export --list`).
  - `.github/workflows/release.yml`: triggered on `v*` tags; validates tag matches `spectra_flight.__version__`, runs lint + unit tests + `python -m build` + `twine check dist/*`, publishes via `pypa/gh-action-pypi-publish@release/v1` with `id-token: write`, and creates a GitHub Release with `softprops/action-gh-release@v2` attaching `dist/*`.

- [ ] **Step 1: Write failing test in `tests/test_packaging.py`**

Add `test_github_workflows_are_valid_yaml`: loads `.github/workflows/ci.yml` and `.github/workflows/release.yml` with `yaml.safe_load`, verifies `ci.yml` has `lint`, `test`, and `package` jobs (running `ruff`, `pytest`, `build`, `twine check`), and `release.yml` triggers on `v*` tags, checks tag vs `__version__`, sets `id-token: write`, and uses `pypa/gh-action-pypi-publish`.

- [ ] **Step 2: Run targeted test to verify failure**

Run: `.venv\Scripts\python -m pytest tests/test_packaging.py::test_github_workflows_are_valid_yaml -v`
Expected: FAIL (`FileNotFoundError`).

- [ ] **Step 3: Write `.github/workflows/ci.yml` and `.github/workflows/release.yml`**

1. `.github/workflows/ci.yml`:
   - `on: [push (branches: [main]), pull_request]`
   - `lint`: `ubuntu-24.04`, Python `3.12`, `pip install ruff`, `ruff check src tests`.
   - `test`: `strategy.matrix.include`: `(ubuntu-24.04, 3.10)`, `(ubuntu-24.04, 3.12)`, `(windows-latest, 3.12)`. On Ubuntu install system `libegl1 libgl1 libxkbcommon0 libdbus-1-3` if PySide6 offscreen needs them (`QT_QPA_PLATFORM=offscreen`), install `.[app,dev]` (on Windows install `.[dev]` + `PySide6>=6.6` `flatbuffers`, which is `.[app,dev]` since `spectra-plot` has the `sys_platform == 'linux'` marker!). Run `pytest -m "not gui and not reallog and not sitllog and not slow"`.
   - `package`: `ubuntu-24.04`, Python `3.12`, `pip install build twine`, `python -m build`, `twine check dist/*`, create `/tmp/smoke-venv`, install `dist/*.whl`, run `spectra-flight --version`, `spectra-flight measures`, and `spectra-flight export --list` from `/tmp` (outside the repo).
2. `.github/workflows/release.yml`:
   - `on: push: tags: ["v*"]`
   - `build-and-check`: verify `${GITHUB_REF_NAME#v}` equals `python -c "import spectra_flight; print(spectra_flight.__version__)"`, run `ruff check src tests`, `pytest -m "not gui and not reallog and not sitllog and not slow"`, `python -m build`, `twine check dist/*`, upload `dist/` artifact.
   - `publish-pypi`: `needs: build-and-check`, `environment: pypi`, `permissions: id-token: write`, download `dist/`, `pypa/gh-action-pypi-publish@release/v1`.
   - `github-release`: `needs: publish-pypi`, `permissions: contents: write`, download `dist/`, extract the tag's section from `CHANGELOG.md`, create GitHub Release with `softprops/action-gh-release@v2` and attach `dist/*`.

- [ ] **Step 4: Run test**

Run: `.venv\Scripts\python -m pytest tests/test_packaging.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add .github/workflows/ci.yml .github/workflows/release.yml tests/test_packaging.py
git commit -m "CI: add lint/test/package workflow and Trusted Publishing release workflow"
```

---

### Task 3: User documentation restructuring (`README.md`, `docs/guide/`, `CHANGELOG.md`)

**Files:**
- Create: `docs/guide/getting-started.md`
- Create: `docs/guide/checks-and-ci.md`
- Create: `docs/guide/drag-and-model.md`
- Create: `docs/guide/export-and-replay.md`
- Create: `CHANGELOG.md`
- Modify: `README.md`
- Test: `tests/test_packaging.py`

**Interfaces:**
- Consumes: current `README.md` (859 lines of verified technical documentation).
- Produces:
  - Concise landing-page `README.md` (150–250 lines) suitable for both GitHub and PyPI, with full GitHub URLs (`https://github.com/danlil240/spectra-flight/blob/main/...`) to all four guides and `examples/`.
  - Four complete user guides under `docs/guide/` preserving every technical detail, CLI synopsis, YAML example, table, and known caveat from the old `README.md`.
  - `CHANGELOG.md` with `[0.1.0]` entry.

- [ ] **Step 1: Write failing documentation check in `tests/test_packaging.py` (**Review Focus 5**)**

Add `test_docs_and_readme_links`:
- Asserts `CHANGELOG.md` exists and has a `## [0.1.0]` heading.
- Asserts all four guides exist under `docs/guide/` (`getting-started.md`, `checks-and-ci.md`, `drag-and-model.md`, `export-and-replay.md`) and each is non-empty (>500 bytes).
- Reads `README.md`: asserts line count is between 100 and 260 lines, asserts `pip install spectra-flight` and `pip install "spectra-flight[app]"` are present, asserts every `https://github.com/danlil240/spectra-flight/blob/main/<relpath>` link points to a file that actually exists in the repo, and asserts no relative Markdown links `[text](docs/...)` or `[text](examples/...)` remain in `README.md` (since PyPI does not resolve relative repo links).

- [ ] **Step 2: Run targeted test to verify failure**

Run: `.venv\Scripts\python -m pytest tests/test_packaging.py::test_docs_and_readme_links -v`
Expected: FAIL.

- [ ] **Step 3: Write the four guides, `CHANGELOG.md`, and concise `README.md`**

1. `docs/guide/getting-started.md`: install (CLI on Linux/Windows/macOS; desktop app out of the box on Linux via `spectra-plot>=0.4.2`, from Spectra source on Windows/macOS), PX4 logging setup (`SDLOG_PROFILE` 17 / 273, stick inputs, dropouts), full CLI command synopsis & exit codes (0/1/2/3), and desktop app walkthrough (`spectra-flight-app`, File menu items, caching, Spectra loader env vars).
2. `docs/guide/checks-and-ci.md`: YAML check files, built-in default checks, `when` clause table and selection kinds (`flight`, `mode`, `sample`, `event`), `min_duration_s`, `required: true`, and gating CI pipelines (`examples/pipeline` and `examples/sitl-gate`).
3. `docs/guide/drag-and-model.md`: vehicle data file YAML & fields, multicopter drag fit (EKF2 BCOEF/MCOEF, wind separation, grades, tilt cross-check, `param set` proposals), multicopter vehicle model (reduced-form physics, closed-loop instrumental variables, high-rate requirements, `analyze` vs `spectra-flight model`, model file v2, SIH proof & limits), and hold-out validation (`--holdout-every`, `--holdout-log`, `spectra-flight validate`, `analyze --model`, grade table, SIH validation limits).
4. `docs/guide/export-and-replay.md`: `spectra-flight export` (SIH and Gazebo targets, manifest, nominal mass, what each target drops, custom exporter plug-ins via `spectra_flight.exporters` entry point), `spectra-flight replay-plan`, flying replays with `examples/sitl-gate`, `spectra-flight compare`, and honest closed-loop proof status (SIH, Gazebo, real flights).
5. `CHANGELOG.md`: Keep a Changelog format with `## [0.1.0] - 2026-11-27` covering engine & CLI, multicopter analyzers (summary, tuning, commands, drag, vehicle model, validation), exporters & replay/compare (SIH, Gazebo, plug-in registry), desktop Qt 6 + Spectra app, and known limitations.
6. Rewrite `README.md` (~180–220 lines) as the crisp GitHub/PyPI landing page linking to the four guides via full GitHub URLs, with quick start, platform support table, example CLI snippet, honest status/limits, development setup, and MIT license.

- [ ] **Step 4: Run test**

Run: `.venv\Scripts\python -m pytest tests/test_packaging.py -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add README.md CHANGELOG.md docs/guide/ tests/test_packaging.py
git commit -m "Docs: concise landing README, four user guides under docs/guide/, and CHANGELOG"
```

---

### Task 4: Demo video script, PX4 forum post draft, and release launch checklist

**Files:**
- Create: `docs/release/0.1.0-demo-and-launch.md`

**Interfaces:**
- Consumes: `README.md`, `docs/guide/*`, public logs / SIH runs (no private or employer logs).
- Produces: `docs/release/0.1.0-demo-and-launch.md` containing:
  1. Timed 2-minute demo script (0:00–2:00) with exact terminal commands, desktop app clicks/zooms, and spoken beats using public/SITL logs only.
  2. Ready-to-post PX4 Discuss announcement draft (plain engineering voice, honest scope & known limits, explicit call for high-rate multicopter logs and feedback).
  3. Step-by-step manual publish checklist for Daniel (PyPI Trusted Publisher configuration for `danlil240/spectra-flight` / `release.yml` / environment `pypi`, optional TestPyPI dry run, clean Ubuntu Docker `pip install "spectra-flight[app]"` check, record 2-min demo, `git tag -a v0.1.0 -m "spectra-flight 0.1.0"`, `git push origin v0.1.0`, post on PX4 Discuss).

- [ ] **Step 1: Write `docs/release/0.1.0-demo-and-launch.md`**

Keep every command copy-pasteable and verified against the current CLI flags (`analyze`, `spectra-flight-app`, `model`, `validate`, `export`, `compare`). Double-check zero private/employer terms or logs appear anywhere.

- [ ] **Step 2: Commit**

```bash
git add docs/release/0.1.0-demo-and-launch.md
git commit -m "Release: 2-minute demo script, PX4 forum draft, and 0.1.0 publish checklist"
```

---

### Task 5: Bump version to `0.1.0` and verify clean-venv wheel + sdist build end-to-end

**Files:**
- Modify: `src/spectra_flight/__init__.py` (`"0.1.0.dev0"` -> `"0.1.0"`)
- Modify: `docs/design/design.md` (short dated line noting `0.1.0` prepared)

**Interfaces:**
- Consumes: Tasks 1–4.
- Produces: release-ready `0.1.0` commit on `main`, locally verified wheel and sdist (cleaned up from `dist/` before commit; `dist/` is git-ignored).

- [ ] **Step 1: Bump version in `src/spectra_flight/__init__.py`**

Change `__version__ = "0.1.0.dev0"` to `__version__ = "0.1.0"`.

- [ ] **Step 2: Run ruff and the full test suite (**Review Focus 3**)**

Run: `.venv\Scripts\python -m ruff check src tests && .venv\Scripts\python -m pytest -q`
Expected: 0 ruff issues; every test passes at `0.1.0` (including `test_worker.py`, `test_packaging.py`, `reallog`, `sitllog`, and `gui`).

- [ ] **Step 3: Build sdist and wheel, run `twine check`, and inspect archive contents (**Review Focus 1, 2**)**

Run (installing `build` and `twine` in a temporary venv or `.venv` dev check without touching `pyproject.toml`):
1. `python -m build` -> produces `dist/spectra_flight-0.1.0-py3-none-any.whl` and `dist/spectra_flight-0.1.0.tar.gz`.
2. `twine check dist/*` -> `PASSED` for both archives (verifies PyPI README Markdown rendering and metadata!).
3. Inspect sdist entries (`tar -tzf dist/spectra_flight-0.1.0.tar.gz`): assert NO `spike/`, `graphify-out/`, `.claude/`, `.superpowers/`, `*.ulg`, or stray root `*.txt` files are present, and `LICENSE`, `README.md`, `CHANGELOG.md`, `docs/guide/*`, `src/.../checks_default.yaml`, `src/.../gazebo_template.sdf` ARE present.
4. Inspect wheel entries (`zipfile` listing): assert `checks_default.yaml` and `gazebo_template.sdf` are present and `METADATA` contains `Version: 0.1.0`.

- [ ] **Step 4: Clean-venv wheel smoke test outside the repo (**Review Focus 1, 3**)**

Create a fresh temporary venv (e.g. under `$env:TEMP\sf-smoke`), `pip install dist/spectra_flight-0.1.0-py3-none-any.whl`, `cd $env:TEMP`, and run:
- `spectra-flight --version` -> prints `spectra-flight 0.1.0` (exit 0)
- `spectra-flight measures` -> prints measure table (exit 0)
- `spectra-flight export --list` -> prints `gazebo` and `sih` (exit 0)
- `spectra-flight analyze <synthetic or sample log>` -> runs default checks (`checks_default.yaml` loaded from wheel) and exits 0 or 1 cleanly.
Remove the temporary venv afterward.

- [ ] **Step 5: Update `docs/design/design.md` and commit**

Add one dated line under "Order of work" noting `0.1.0` packaging, CI/release workflows, user guides, and launch kit are complete (awaiting Daniel's tag/publish and demo recording).

```bash
git add src/spectra_flight/__init__.py docs/design/design.md
git commit -m "Release: bump version to 0.1.0 and verify wheel/sdist"
```
