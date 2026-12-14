"""Mission 5 tests: numerical regression benchmark suite, JSON persistence,
baseline-vs-candidate comparison table, regression flagging, and CLI script.
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path

import pytest

from spectra_flight.engine.benchmark import (
    BENCHMARK_FORMAT,
    BENCHMARK_VERSION,
    BenchmarkCase,
    BenchmarkResult,
    compare_benchmarks,
    format_benchmark_markdown,
    format_comparison_markdown,
    read_benchmark,
    run_benchmarks,
    write_benchmark,
)


def test_synthetic_benchmark_runs_and_reports_core_metrics():
    """Synthetic ground-truth benchmark produces all required summary metrics and cases."""
    result = run_benchmarks(suites=("synthetic",), seeds=(1, 2, 3), bootstrap=30)
    assert result.format == BENCHMARK_FORMAT
    assert result.version == BENCHMARK_VERSION

    case_names = {c.name for c in result.cases}
    assert "synthetic:standard_excited" in case_names
    assert "synthetic:short_60s" in case_names
    assert "synthetic:multiflight_quiet_excited" in case_names
    assert "synthetic:multiflight_diff_delay" in case_names

    s = result.summary
    for key in (
        "roll_error_strict_pct",
        "pitch_error_strict_pct",
        "yaw_error_strict_pct",
        "roll_error_conditional_pct",
        "pitch_error_conditional_pct",
        "yaw_error_conditional_pct",
        "thrust_bias_pct",
        "motor_lag_error_ms",
        "damping_bias_pct",
        "ci_coverage_pct",
    ):
        assert key in s, f"missing summary metric {key}: {sorted(s)}"
        assert s[key] is not None and math.isfinite(s[key]), (key, s[key])

    # Sanity bounds on ground-truth synthetic recovery
    assert abs(s["motor_lag_error_ms"]) < 12.0, s
    assert abs(s["damping_bias_pct"]) < 15.0, s
    assert s["ci_coverage_pct"] >= 60.0, s
    assert s["roll_error_strict_pct"] < 35.0, s
    assert s["pitch_error_strict_pct"] < 35.0, s


def test_benchmark_json_round_trip(tmp_path: Path):
    """BenchmarkResult serializes atomically to JSON and deserializes identically."""
    original = BenchmarkResult(
        engine_version="0.2.3",
        created="2026-12-15T00:00:00Z",
        git_commit="abc1234",
        suites=["synthetic"],
        summary={
            "roll_error_strict_pct": 12.5,
            "pitch_error_strict_pct": 13.1,
            "yaw_error_strict_pct": 18.0,
            "roll_error_conditional_pct": 10.2,
            "pitch_error_conditional_pct": 11.0,
            "yaw_error_conditional_pct": 16.5,
            "thrust_bias_pct": 0.4,
            "motor_lag_error_ms": 2.1,
            "damping_bias_pct": -1.8,
            "ci_coverage_pct": 88.5,
        },
        cases=[
            BenchmarkCase(
                name="synthetic:standard_excited",
                suite="synthetic",
                metrics={"motor_lag_error_ms": 2.1, "damping_bias_pct": -1.8},
                notes=["ground truth"],
            )
        ],
    )
    out_path = tmp_path / "bench.json"
    write_benchmark(original, out_path)
    loaded = read_benchmark(out_path)
    assert loaded.format == BENCHMARK_FORMAT
    assert loaded.version == BENCHMARK_VERSION
    assert loaded.git_commit == "abc1234"
    assert loaded.summary == pytest.approx(original.summary)
    assert len(loaded.cases) == 1
    assert loaded.cases[0].name == "synthetic:standard_excited"
    assert loaded.cases[0].metrics == pytest.approx(original.cases[0].metrics)


def test_compare_benchmarks_formats_table_and_flags_regressions():
    """compare_benchmarks computes deltas, flags regressions, and renders a Markdown table."""
    base = BenchmarkResult(
        engine_version="0.2.3",
        created="2026-12-14T00:00:00Z",
        git_commit="base001",
        suites=["synthetic"],
        summary={
            "roll_error_strict_pct": 12.0,
            "pitch_error_strict_pct": 12.5,
            "yaw_error_strict_pct": 16.0,
            "thrust_bias_pct": 0.5,
            "motor_lag_error_ms": 2.0,
            "damping_bias_pct": -2.0,
            "ci_coverage_pct": 88.0,
        },
        cases=[],
    )
    improved = BenchmarkResult(
        engine_version="0.2.4",
        created="2026-12-15T00:00:00Z",
        git_commit="cand002",
        suites=["synthetic"],
        summary={
            "roll_error_strict_pct": 10.0,
            "pitch_error_strict_pct": 11.0,
            "yaw_error_strict_pct": 14.5,
            "thrust_bias_pct": 0.3,
            "motor_lag_error_ms": 1.5,
            "damping_bias_pct": -1.0,
            "ci_coverage_pct": 90.0,
        },
        cases=[],
    )
    regressed = BenchmarkResult(
        engine_version="0.2.4",
        created="2026-12-15T00:00:00Z",
        git_commit="bad003",
        suites=["synthetic"],
        summary={
            "roll_error_strict_pct": 25.0,
            "pitch_error_strict_pct": 12.5,
            "yaw_error_strict_pct": 16.0,
            "thrust_bias_pct": 0.5,
            "motor_lag_error_ms": 18.0,
            "damping_bias_pct": -15.0,
            "ci_coverage_pct": 60.0,
        },
        cases=[],
    )

    cmp_ok = compare_benchmarks(base, improved)
    assert not cmp_ok.has_regressions
    md_ok = format_comparison_markdown(cmp_ok)
    assert "| Metric | Baseline | Candidate | Change | Status |" in md_ok
    assert "roll_error_strict_pct" in md_ok

    cmp_bad = compare_benchmarks(base, regressed)
    assert cmp_bad.has_regressions
    bad_names = {r.metric for r in cmp_bad.rows if r.regressed}
    assert "roll_error_strict_pct" in bad_names
    assert "motor_lag_error_ms" in bad_names
    assert "damping_bias_pct" in bad_names
    assert "ci_coverage_pct" in bad_names

    md_report = format_benchmark_markdown(improved)
    assert "Benchmark Summary" in md_report
    assert "cand002" in md_report


def test_benchmark_cli_script_writes_json_and_markdown(tmp_path: Path):
    """scripts/benchmark_regression.py runs synthetic suite, writes JSON + MD, and compares."""
    repo_root = Path(__file__).resolve().parents[2]
    script = repo_root / "scripts" / "benchmark_regression.py"
    assert script.is_file(), f"missing script {script}"

    out_json = tmp_path / "out.json"
    out_md = tmp_path / "out.md"
    proc = subprocess.run(
        [
            sys.executable,
            str(script),
            "--suites",
            "synthetic",
            "--seeds",
            "1,2",
            "--bootstrap",
            "20",
            "--out",
            str(out_json),
            "--markdown",
            str(out_md),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr + proc.stdout
    assert out_json.is_file()
    assert out_md.is_file()
    loaded = read_benchmark(out_json)
    assert loaded.format == BENCHMARK_FORMAT
    assert "Benchmark Summary" in out_md.read_text(encoding="utf-8")
