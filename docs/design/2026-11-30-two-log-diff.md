# General Two-Log Comparison (`spectra-flight diff`): Design

**Date:** 2026-11-30
**Status:** Implementing
**Covers:** All vehicle types — compares any two flights (`.ulg` or `.results.json`)

## 1. Intent & Goals

Fulfil the two remaining comparison items in [design.md](design.md):
- *"Parameters changed from default, and parameters changed since the previous log of the same vehicle."*
- *"Comparing two logs is a later step: the same checks on both, with the difference per measure."*

`spectra-flight diff BASELINE CANDIDATE` answers "what changed between flight A and flight B?" after a gain tweak, firmware update, or hardware modification:

1. **Flexible inputs:** Accepts two `.results.json` files (instant, zero re-parsing), two `.ulg` files (runs the same analyzers and checks on both), or a mix of `.results.json` and `.ulg`.
2. **PX4 parameter diff:** When both inputs are `.ulg` logs, lists every PX4 parameter whose value changed (or was added/removed) between baseline and candidate, so tuning or performance shifts immediately link to the parameter changes that caused them.
3. **Check-by-check regression classification:** Classifies every check into `regressed`, `improved`, `unchanged`, or `changed` (e.g., `not_measured` transitions), plus finding-level shifts.
4. **Full measure catalogue diff:** Computes `baseline`, `candidate`, `delta = candidate - baseline`, and `pct_change` for every measure present in either flight, annotated with its job and unit from `catalogue()`.
5. **Outputs & CI gating:** Clean terminal table (filterable by `--job` and `--changed-only`), optional versioned JSON (`--out diff.json`, `format: "spectra-flight-diff"`, `version: 1`), optional standalone offline HTML diff report (`--html diff.html`), and `--fail-on-regression` (exit `1` when any check regresses).

## 2. Regression Rules

Check outcome severity order: `pass (0) < info (1) < warning (2) < fail (3)`.
- Higher severity in candidate -> `regressed`.
- Lower severity in candidate -> `improved`.
- Same outcome -> `unchanged`.
- `not_measured` / absent -> `fail` counts as `regressed`; `fail` -> `not_measured` / absent counts as `improved`; other transitions involving `not_measured` count as `changed`.

## 3. CLI Surface

```bash
spectra-flight diff BASELINE CANDIDATE [--checks FILE] [--vehicle FILE] [--mass-kg KG]
                    [--job JOB] [--changed-only] [--out FILE.json] [--html FILE.html]
                    [--fail-on-regression] [--quiet]
```
Exit codes: `0` diff written/printed (and no regression if `--fail-on-regression`), `1` check regression with `--fail-on-regression`, `2` input/usage error, `3` internal error.
