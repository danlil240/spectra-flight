"""Benchmark comparison over every case and suite (review finding I).

compare_benchmarks compared only the synthetic summary: a real-flight or SITL regression, a case
that stopped running and a metric that came back empty all passed. Now every case's metrics are
compared, a metric or case missing from a suite that ran is a regression, and a suite the
candidate did not run is reported as not run (not passed, not failed).
"""

from __future__ import annotations

import dataclasses

from spectra_flight.engine.benchmark import (
    BenchmarkCase,
    BenchmarkResult,
    compare_benchmarks,
    format_comparison_markdown,
)

_SUMMARY = {"roll_error_strict_pct": 12.0, "motor_lag_error_ms": 2.0, "ci_coverage_pct": 88.0}


def _result(commit: str, cases: list[BenchmarkCase], suites=("synthetic", "sitl", "real"),
            summary=None) -> BenchmarkResult:
    return BenchmarkResult(engine_version="0.2.4", created="2026-12-16T00:00:00Z",
                           git_commit=commit, suites=list(suites),
                           summary=dict(_SUMMARY if summary is None else summary), cases=cases)


_CASES = [
    BenchmarkCase("synthetic:standard_excited", "synthetic",
                  {"roll_error_strict_pct": 10.0, "r2_x": 0.95}),
    BenchmarkCase("sitl:gazebo_x500", "sitl",
                  {"roll_error_strict_pct": 102.0, "lag_total_ms": 23.5}),
    BenchmarkCase("real:eschmann_holdout_65", "real",
                  {"roll_error_strict_pct": 71.0, "pitch_error_strict_pct": 54.0,
                   "thrust_bias_strict_pct": 2.0}),
]


def _with(cases, name, **metrics):
    return [dataclasses.replace(c, metrics={**c.metrics, **metrics}) if c.name == name else c
            for c in cases]


def _rows(cmp, case, metric):
    return [r for r in cmp.rows if r.case == case and r.metric == metric]


def test_identical_results_have_no_regression():
    cmp = compare_benchmarks(_result("a", _CASES), _result("b", _CASES))
    assert not cmp.has_regressions
    assert not cmp.not_run_suites
    # every case's metrics are compared, not only the summary
    assert len(_rows(cmp, "real:eschmann_holdout_65", "pitch_error_strict_pct")) == 1


def test_a_real_flight_regression_is_flagged_with_the_summary_unchanged():
    worse = _with(_CASES, "real:eschmann_holdout_65", roll_error_strict_pct=95.0)
    cmp = compare_benchmarks(_result("a", _CASES), _result("b", worse))
    assert cmp.has_regressions
    (row,) = _rows(cmp, "real:eschmann_holdout_65", "roll_error_strict_pct")
    assert row.regressed and row.status == "regression"
    assert row.delta == 24.0


def test_a_sitl_delay_that_drifts_is_flagged_either_way():
    for lag in (35.0, 12.0):
        drifted = _with(_CASES, "sitl:gazebo_x500", lag_total_ms=lag)
        cmp = compare_benchmarks(_result("a", _CASES), _result("b", drifted))
        (row,) = _rows(cmp, "sitl:gazebo_x500", "lag_total_ms")
        assert row.regressed, lag
    small = _with(_CASES, "sitl:gazebo_x500", lag_total_ms=25.0)
    assert not compare_benchmarks(_result("a", _CASES), _result("b", small)).has_regressions


def test_a_metric_that_comes_back_empty_is_a_regression():
    empty = _with(_CASES, "real:eschmann_holdout_65", pitch_error_strict_pct=None)
    cmp = compare_benchmarks(_result("a", _CASES), _result("b", empty))
    (row,) = _rows(cmp, "real:eschmann_holdout_65", "pitch_error_strict_pct")
    assert row.regressed and row.status == "missing"
    assert cmp.has_regressions


def test_a_summary_metric_that_disappears_is_a_regression():
    summary = {k: v for k, v in _SUMMARY.items() if k != "ci_coverage_pct"}
    cmp = compare_benchmarks(_result("a", _CASES), _result("b", _CASES, summary=summary))
    (row,) = _rows(cmp, None, "ci_coverage_pct")
    assert row.regressed and row.status == "missing"


def test_a_case_missing_from_a_suite_that_ran_is_a_regression():
    fewer = [c for c in _CASES if c.name != "real:eschmann_holdout_65"]
    cmp = compare_benchmarks(_result("a", _CASES), _result("b", fewer))
    assert cmp.has_regressions
    rows = [r for r in cmp.rows if r.case == "real:eschmann_holdout_65"]
    assert rows and all(r.status == "missing" and r.regressed for r in rows)


def test_a_suite_the_candidate_did_not_run_is_reported_not_run():
    synthetic_only = [c for c in _CASES if c.suite == "synthetic"]
    cmp = compare_benchmarks(_result("a", _CASES),
                             _result("b", synthetic_only, suites=("synthetic",)))
    assert not cmp.has_regressions
    assert cmp.not_run_suites == ["real", "sitl"]
    rows = [r for r in cmp.rows if r.case is not None and not r.case.startswith("synthetic")]
    assert rows and all(r.status == "not run" and not r.regressed for r in rows)
    md = format_comparison_markdown(cmp)
    assert "not run" in md.lower() and "real" in md and "sitl" in md


def test_a_new_case_or_metric_is_not_a_regression():
    more = [*_CASES, BenchmarkCase("real:public_0e913883", "real", {"roll_error_strict_pct": 80.0})]
    more = _with(more, "sitl:gazebo_x500", tau_m_ms=18.0)
    cmp = compare_benchmarks(_result("a", _CASES), _result("b", more))
    assert not cmp.has_regressions
    (row,) = _rows(cmp, "real:public_0e913883", "roll_error_strict_pct")
    assert row.status == "new"


def test_the_markdown_lists_each_cases_rows():
    worse = _with(_CASES, "real:eschmann_holdout_65", roll_error_strict_pct=95.0)
    md = format_comparison_markdown(compare_benchmarks(_result("a", _CASES),
                                                       _result("b", worse)))
    line = next(ln for ln in md.splitlines()
                if "real:eschmann_holdout_65" in ln and "roll_error_strict_pct" in ln)
    assert "REGRESSION" in line


def test_a_horizon_error_is_lower_is_better_like_its_axis_error():
    base = _with(_CASES, "sitl:gazebo_x500", roll_h5s_strict_pct=90.0, yaw_h10s_conditional_pct=9.0)
    better = _with(base, "sitl:gazebo_x500", roll_h5s_strict_pct=60.0)
    worse = _with(base, "sitl:gazebo_x500", yaw_h10s_conditional_pct=14.0)
    assert not compare_benchmarks(_result("a", base), _result("b", better)).has_regressions
    cmp = compare_benchmarks(_result("a", base), _result("b", worse))
    (row,) = _rows(cmp, "sitl:gazebo_x500", "yaw_h10s_conditional_pct")
    assert row.regressed and row.unit == "%" and row.direction == "lower"
