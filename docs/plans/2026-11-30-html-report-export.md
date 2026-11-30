# HTML Report Export: Implementation Plan

1. **HTML report engine (`src/spectra_flight/engine/report.py`)**
   - `ReportError(ValueError)` for unreadable/invalid inputs.
   - Peak-preserving min/max decimation (`_decimate`) and pure-SVG stacked plot renderer (`_render_plot_svg`) supporting all `PANEL_X` axes, shaded finding windows, gridlines, ticks, legends, and missing-signal notices.
   - SVG flight timeline bar (`_render_timeline_svg`) for `mode`, `in_air`, `phase`, and `abnormal_end` segments.
   - `render_html(results, derived=None, log=None, *, include_plots=True) -> str`: self-contained offline HTML5 document with strict `html.escape`, level filter controls, summary grid, findings grouped by job, checks table, `param set` proposals, crash panel, model/validation tables, SVG plots, events table, and not-applicable details.
   - `write_html_report(results_path, out_path=None, *, log_path=None, include_plots=True) -> Path` and `default_report_path(results_path) -> Path`.

2. **CLI integration & docs**
   - Add `report` subcommand and `analyze --html` option in `src/spectra_flight/cli.py`.
   - Update `docs/guide/getting-started.md`, `docs/design/design.md`, and `README.md`.

3. **Comprehensive tests (`tests/engine/test_report.py`)**
   - Decimation peak preservation & SVG rendering across all 4 `PANEL_X` types (`time`, `lag`, `frequency`, `airspeed`).
   - Full HTML rendering from synthetic multicopter (`analyze_log`), crash (`crash` block), model/validation (`model` & `validation` blocks), and VTOL logs.
   - Derived-only rendering (without `.ulg` on disk) vs raw + derived rendering (with `FlightLog`).
   - HTML escaping / XSS safety check on malicious log messages and titles.
   - CLI `spectra-flight report` (default `--out`, custom `--out`, `--no-plots`, `--quiet`, malformed file exit 2) and `spectra-flight analyze --html` integration tests.

4. **Remote verification on Intel i9-12900K (`192.168.0.74`)**
   - Sync modified/new files to `C:\Users\user\projects\spectra-flight` and run `ruff check src tests` + `test_report.py`, `test_results.py`, and `test_cli.py` remotely.
