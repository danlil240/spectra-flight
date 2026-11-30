# Two-Log Comparison (`spectra-flight diff`): Implementation Plan

1. **Diff engine (`src/spectra_flight/engine/diff.py`)**
   - `DiffError(ValueError)` and dataclasses `ParamDiff`, `CheckDiff`, `MeasureDiff`, `FindingDiff`, `FlightDiff`.
   - `diff_params(baseline_params, candidate_params)` with float32-tolerant equality (`1e-6` abs/rel).
   - `diff_results(baseline, candidate, *, baseline_params=None, candidate_params=None) -> FlightDiff`.
   - `diff_files(baseline_path, candidate_path, *, checks=None, vehicle_data=None, analyzers=None) -> FlightDiff` supporting `.results.json` and `.ulg` inputs seamlessly.
   - `format_diff(diff, *, job=None, changed_only=False) -> list[str]`.
   - `write_diff_json(diff, out_path)` (`format: "spectra-flight-diff"`, `version: 1`).
   - `render_diff_html(diff)` & `write_diff_html(diff, out_path)` (standalone offline HTML5 diff report with strict escaping).

2. **CLI integration & docs**
   - Wire `spectra-flight diff` subcommand in `src/spectra_flight/cli.py`.
   - Update `docs/guide/getting-started.md`, `docs/guide/checks-and-ci.md`, `docs/design/design.md`, and `README.md`.

3. **Comprehensive tests (`tests/engine/test_diff.py`)**
   - Parameter diff (changed, added, removed, float32 tolerance).
   - Check regression / improvement / unchanged / `not_measured` classification.
   - Measure delta and percentage change (including zero-baseline and one-sided measures).
   - `diff_files` on `.results.json` vs `.results.json` and `.ulg` vs `.ulg` (mocked synthetic logs with altered gains/params).
   - JSON output schema and offline HTML diff rendering + XSS escaping.
   - CLI `spectra-flight diff` with `--job`, `--changed-only`, `--out`, `--html`, `--fail-on-regression` (exit 0 vs exit 1), and missing file exit 2.

4. **Remote verification on Intel i9-12900K (`192.168.0.74`)**
   - Sync modified/new files to `C:\Users\user\projects\spectra-flight` and run `ruff check src tests` + `test_diff.py`, `test_report.py`, and CLI tests remotely.
