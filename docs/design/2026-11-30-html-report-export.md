# Offline HTML Report Export (`spectra-flight report` & `analyze --html`): Design

**Date:** 2026-11-30
**Status:** Implementing
**Covers:** All vehicle types (`multicopter`, `fixed_wing`, `vtol`, etc.) — built directly on the versioned `.results.json` + `.derived.npz` contract

## 1. Intent & Goals

Provide a single-file, fully offline HTML flight report that anyone can open in a browser, attach to a CI build, or share with teammates without installing Python, Qt, or Spectra:

1. **Contract-first:** Reads any `schema_version == 1` `.results.json` (and its sibling `.derived.npz`) via `read_results` / `read_derived`, optionally loading referenced raw topics from the `.ulg` log when available on disk or passed via `--log`.
2. **Zero external dependencies:** Pure Python standard library + NumPy. No external CDNs, remote fonts, or third-party plotting libraries.
3. **Complete evidence:** Displays header metadata & overall verdict badge, flight summary cards, SVG mode/phase timeline, findings grouped by job (failures first) with client-side level filters, checks table, copyable `param set` proposals, crash investigation panel, vehicle model & validation tables, and embedded vector SVG plots.
4. **Fast & compact:** Min/max bucket decimation (`<= 600` points per series) preserves every spike and oscillation peak in crisp vector SVGs while keeping file sizes small even on high-rate logs.
5. **Safe & print-friendly:** Strict HTML escaping on all log/finding strings (zero XSS on untrusted ULogs) and `@media print` rules for clean PDF export.

## 2. CLI Surface

- **Standalone subcommand:**
  ```bash
  spectra-flight report RESULTS.results.json [--out FILE.html] [--log FILE.ulg] [--no-plots] [--quiet]
  ```
  - Default `--out`: `<stem>.html` beside `RESULTS.results.json` (replacing `.results.json` suffix if present).
  - `--log`: optional `.ulg` file to resolve raw topic signals for plot panels (if omitted, automatically uses `results.log["path"]` when that path exists on disk).
  - `--no-plots`: omits SVG plot rendering for ultra-fast summary-only reports.
  - Exit codes: `0` written, `2` missing/malformed results or log file, `3` internal error.
- **One-step `analyze` flag:**
  ```bash
  spectra-flight analyze flight.ulg --html [...]
  ```
  Writes `<stem>.html` beside `<stem>.results.json` using the already-loaded `FlightLog` and derived signals in memory (zero second ULog parse).

## 3. SVG Plot Rendering

For each `PlotSpec` in `results.plots`:
- Renders stacked SVG panels matching `PlotPanel.x` (`"time"`, `"lag"`, `"frequency"`, `"airspeed"`).
- Uses peak-preserving min/max decimation per horizontal pixel bucket when a series exceeds 600 finite points.
- Shades `PlotSpec.window` lightly on `"time"` panels when it is a strict sub-range of the panel's time span.
- Draws clean gridlines, formatted tick labels, y-axis label, x-axis label, and colour-coded legend.
- If a panel references raw topic signals and no `.ulg` log was loaded, renders any available derived curves and states cleanly which raw signals were omitted.
