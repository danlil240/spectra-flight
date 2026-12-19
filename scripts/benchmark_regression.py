#!/usr/bin/env python3
"""Run Spectra Flight numerical regression benchmarks and optionally compare against a baseline.

Examples:
    python scripts/benchmark_regression.py --suites synthetic --out bench.json --markdown bench.md
    python scripts/benchmark_regression.py --suites synthetic sitl real \\
        --sitl-dir ~/data/spectra-flight/spike/sitl-logs \\
        --public-logs-dir ~/data/spectra-flight/spike/logs \\
        --eschmann-dir ~/scratch/spectra-flight-eschmann-20261213/logs \\
        --baseline baseline.json --fail-on-regression
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from spectra_flight.engine.benchmark import (
    compare_benchmarks,
    format_benchmark_markdown,
    format_comparison_markdown,
    read_benchmark,
    run_benchmarks,
    write_benchmark,
)


def _parse_seeds(text: str) -> tuple[int, ...]:
    parts = [p.strip() for p in text.split(",") if p.strip()]
    if not parts:
        raise argparse.ArgumentTypeError("seeds must be a non-empty comma-separated list of ints")
    return tuple(int(p) for p in parts)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Spectra Flight regression benchmark runner")
    parser.add_argument(
        "--suites",
        nargs="+",
        choices=("synthetic", "sitl", "real"),
        default=["synthetic"],
        help="Benchmark suites to execute (default: synthetic)",
    )
    parser.add_argument(
        "--seeds",
        type=_parse_seeds,
        default=(1, 2, 3, 4, 5),
        help="Comma-separated synthetic seeds for short-flight & CI coverage (default: 1,2,3,4,5)",
    )
    parser.add_argument(
        "--bootstrap",
        type=int,
        default=40,
        help="Bootstrap resamples per synthetic fit (default: 40)",
    )
    parser.add_argument("--sitl-dir", type=Path, default=None, help="Directory with SITL logs")
    parser.add_argument(
        "--public-logs-dir", type=Path, default=None, help="Directory with public PX4 .ulg logs"
    )
    parser.add_argument(
        "--eschmann-dir", type=Path, default=None, help="Directory with Eschmann 2024 .ulg logs"
    )
    parser.add_argument(
        "--fw-logs-dir",
        type=Path,
        default=None,
        help="Directory with fixed-wing .ulg logs (e.g. ETH standardplane_model.ulg)",
    )
    parser.add_argument(
        "--gz-vehicle-file",
        type=Path,
        default=None,
        help=(
            "Optional vehicle YAML for sitl:gazebo_x500 "
            "(defaults to examples/sitl-gate/vehicles/gz-x500.yaml when present)"
        ),
    )
    parser.add_argument("--out", type=Path, default=None, help="Output JSON path")
    parser.add_argument("--markdown", type=Path, default=None, help="Output Markdown summary path")
    parser.add_argument(
        "--baseline", type=Path, default=None, help="Baseline JSON to compare against"
    )
    parser.add_argument(
        "--fail-on-regression",
        action="store_true",
        help="Exit with code 1 if any compared metric regresses beyond tolerance",
    )
    args = parser.parse_args(argv)

    result = run_benchmarks(
        suites=args.suites,
        seeds=args.seeds,
        bootstrap=args.bootstrap,
        sitl_dir=args.sitl_dir,
        public_logs_dir=args.public_logs_dir,
        eschmann_dir=args.eschmann_dir,
        fw_logs_dir=args.fw_logs_dir,
        gz_vehicle_file=args.gz_vehicle_file,
    )

    if args.out is not None:
        write_benchmark(result, args.out)

    md_parts = [format_benchmark_markdown(result)]
    exit_code = 0

    if args.baseline is not None:
        base = read_benchmark(args.baseline)
        cmp = compare_benchmarks(base, result)
        md_parts.insert(0, format_comparison_markdown(cmp))
        if args.fail_on_regression and cmp.has_regressions:
            exit_code = 1

    full_md = "\n".join(md_parts)
    if args.markdown is not None:
        args.markdown.parent.mkdir(parents=True, exist_ok=True)
        args.markdown.write_text(full_md, encoding="utf-8")
    else:
        print(full_md)

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
