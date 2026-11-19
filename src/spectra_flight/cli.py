"""The spectra-flight command: analyze a PX4 log and write the results file."""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from pathlib import Path

from spectra_flight import __version__
from spectra_flight.engine.analyzers import ALL
from spectra_flight.engine.pipeline import InputError, analyze
from spectra_flight.engine.results import JOBS, Finding, Results, read_results

EXIT_OK, EXIT_FAIL, EXIT_USAGE, EXIT_INTERNAL = 0, 1, 2, 3


def _write(text: str, stream=None) -> None:
    """Write a line to a stream; characters its encoding cannot hold become '?', never an error."""
    stream = stream or sys.stdout
    encoding = getattr(stream, "encoding", None) or "ascii"
    stream.write(text.encode(encoding, errors="replace").decode(encoding, errors="replace") + "\n")
    stream.flush()


def _number(value: float) -> str:
    if float(value).is_integer() and abs(value) < 1e9:
        return str(int(value))
    return f"{value:.4g}"


def _scalar(value: float | str) -> str:
    return value if isinstance(value, str) else _number(value)


def _value(f: Finding) -> str:
    if f.value is None:
        return ""
    return f"{_number(f.value)} {f.unit}".strip()


def _limit(f: Finding) -> str:
    if f.limit is None:
        return ""
    sign = {"max": "<= ", "min": ">= "}.get(f.limit_kind or "", "")
    return f"{sign}{_number(f.limit)} {f.unit}".strip()


def _window(f: Finding) -> str:
    return "" if f.window is None else f"{f.window[0]:.1f}-{f.window[1]:.1f} s"


def _table(rows: list[tuple[str, ...]]) -> list[str]:
    widths = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
    return [
        "  ".join(cell.ljust(w) for cell, w in zip(r, widths, strict=True)).rstrip() for r in rows
    ]


def format_results(results: Results, json_path: Path) -> list[str]:
    """The plain-text report: summary block, then findings grouped by job."""
    lines = [f"Results: {json_path}", ""]
    if results.summary:
        lines.append("Summary")
        rows = [
            (e["label"], f"{_scalar(e['value'])} {e.get('unit', '')}".strip())
            for e in results.summary.values()
        ]
        lines += ["  " + line for line in _table(rows)]
        lines.append("")
    for job in JOBS:
        found = [f for f in results.findings if f.job == job]
        if not found:
            continue
        lines.append(f"{job.capitalize()} findings")
        rows = [("level", "finding", "value", "limit", "window")]
        rows += [(f.level, f.title, _value(f), _limit(f), _window(f)) for f in found]
        lines += ["  " + line for line in _table(rows)]
        lines.append("")
    for item in results.not_applicable:
        lines.append(f"Not applicable: {item['analyzer']} ({item['reason']})")
    return lines


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="spectra-flight",
        description="PX4 flight log analysis",
        epilog="exit codes: 0 no failing finding; 1 at least one finding of level fail; "
        "2 usage or input error (missing or unreadable log); 3 internal error",
    )
    parser.add_argument("--version", action="version", version=f"spectra-flight {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("analyze", help="analyze a ULog file and write its results file")
    run.add_argument("log", type=Path, help="path to the .ulg file")
    run.add_argument("--out", type=Path, help="output folder (default: the log's folder)")
    mode = run.add_mutually_exclusive_group()
    mode.add_argument("--quiet", action="store_true", help="print only the results path")
    mode.add_argument(
        "--progress-json",
        action="store_true",
        help="print one JSON object per line: progress, then {'done': path}",
    )
    return parser


def _analyze(args: argparse.Namespace) -> int:
    def progress(stage: str, fraction: float) -> None:
        if args.progress_json:
            _write(json.dumps({"stage": stage, "fraction": round(fraction, 4)}))

    try:
        out_dir = args.out
        if out_dir is not None:
            out_dir.mkdir(parents=True, exist_ok=True)
        json_path = analyze(args.log, out_dir, analyzers=ALL, progress=progress)
        results = read_results(json_path)
    except (OSError, InputError) as exc:
        _write(f"spectra-flight: error: {exc}", sys.stderr)
        return EXIT_USAGE
    except Exception as exc:  # anything else is a bug; keep it apart from "a finding failed"
        _write(f"spectra-flight: internal error: {type(exc).__name__}: {exc}", sys.stderr)
        return EXIT_INTERNAL

    if args.progress_json:
        _write(json.dumps({"done": str(json_path)}))
    elif args.quiet:
        _write(str(json_path))
    else:
        for line in format_results(results, json_path):
            _write(line)
    return EXIT_FAIL if results.worst_level() == "fail" else EXIT_OK


def main(argv: Sequence[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    return _analyze(args)


if __name__ == "__main__":
    sys.exit(main())
